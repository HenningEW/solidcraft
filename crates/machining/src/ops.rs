//! 2.5D operations: contour, pocket, and adaptive clearing. Each one turns
//! planar geometry and cutting data into a [`Toolpath`]: it validates the
//! input, prepares regions, runs the planner (one plan per region and depth
//! level, see [`planner`]), and checks the result with [`verify`] before
//! returning it.

use cad_values::{Region2, Vec3};
use solidcraft_geom::prelude::*;

use crate::offset::{Shape, offset_regions};
use crate::params::{AdaptiveParams, ContourParams, Cut, PocketParams, Side, check_leave, check_ramp, check_tolerance, mills, raise_floor};
use crate::path::{Move, Toolpath};
use crate::planner;
use crate::planner::translate::Clamp;
use crate::tool::Tool;
use crate::{Result, invalid};

/// What the link pass knows about where the tool centre may go: the region it works in.
type Allowed<'a> = Option<&'a dyn Fn(cad_values::Vec2) -> bool>;

fn finish(moves: Vec<Move>, cut: &Cut, empty_why: &str, allowed: Allowed<'_>, radius: f64, in_stock: Allowed<'_>) -> Result<Toolpath> {
    let cuts_any = moves.iter().any(|m| matches!(m, Move::Feed { .. } | Move::Arc { .. }));
    if !cuts_any {
        return invalid(empty_why);
    }
    let path = Toolpath { moves: crate::link::apply(moves, cut, allowed, radius, in_stock) };
    crate::check::verify_linked(&path, &cut.heights, cut.link.lift > 0.0 && !cut.link.lift_feed)?;
    Ok(path)
}

/// Follows the boundaries of `regions` on the chosen side, one loop after
/// the other, each down through every depth pass before the next. Runs on
/// the planner's exact profile passes: walls come out as exact lines and
/// arcs for line-and-arc boundaries, with a ramp along the wall when a ramp
/// angle is set.
pub fn contour(regions: &[Region2], tool: &Tool, params: &ContourParams, cut: &Cut) -> Result<Toolpath> {
    contour_notes(regions, tool, params, cut).map(|c| c.path)
}

/// A toolpath and what the planner wants the user to know about it (a lead made smaller or
/// left out because it did not fit).
#[derive(Clone, Debug, PartialEq)]
pub struct Planned {
    pub path: Toolpath,
    pub warnings: Vec<String>,
}

/// What side passes do not look at.
pub(crate) const SIDE_PASSES_SEE: &str = "side passes only look at the picked contour, and the outermost one goes down straight and may slot: use them only on stock already roughed to about one step, and check that nothing else stands there";

/// [`contour`] with the planner's warnings.
pub fn contour_notes(regions: &[Region2], tool: &Tool, params: &ContourParams, cut: &Cut) -> Result<Planned> {
    tool.validate()?;
    mills(tool)?;
    cut.validate()?;
    check_leave(params.stock_to_leave)?;
    check_ramp(params.ramp_angle)?;
    check_tolerance(params.tolerance)?;
    let cut = &raise_floor(cut, params.stock_to_leave_axial)?;
    if regions.is_empty() {
        return invalid("the operation has no regions");
    }
    let regions = fit_arcs(regions, params.tolerance);
    let mut moves: Vec<Move> = Vec::new();
    let mut pos: Option<Vec3> = None;
    let mut warnings = Vec::new();
    let side_passes = params.options.side_passes;
    side_passes.validate(tool, params.side == Side::On)?;
    // The passes are written with their own ways down, straight ones: a ramp asked for must not turn into them.
    if side_passes.active() && params.ramp_angle > 0.0 {
        return invalid("a ramp cannot be used together with side or spring passes: set the ramp angle to 0 and use a lead-in");
    }
    let all = if side_passes.count > 1 { Some(Shape::from_regions(&regions, params.tolerance)?) } else { None };
    if all.is_some() {
        warnings.push(SIDE_PASSES_SEE.to_owned());
    }
    for region in &regions {
        planner::contour_region(region, params, tool, cut, &mut moves, &mut pos, &mut warnings, all.as_ref())?;
    }
    // Where a link may go: on the tool's side of the part, the tool radius and the stock to leave away from it.
    let link_shape = if cut.link.active() && params.options.compensation == crate::params::Compensation::Tool && params.side != Side::On {
        Shape::from_regions(&regions, params.tolerance).ok()
    } else {
        None
    };
    let d_min = tool.radius() + params.stock_to_leave - 2.0 * params.tolerance - 1e-6;
    let want_inside = params.side == Side::Inside;
    let allowed = |q: cad_values::Vec2| link_shape.as_ref().is_none_or(|s| s.dist(q) >= d_min && s.inside(q, s.dist(q).max(1e-6)) == want_inside);
    let oracle: Allowed<'_> = if link_shape.is_some() { Some(&allowed) } else { None };
    // With the controller compensating, the program holds the part contour, not the tool's path: no
    // link is rewritten then.
    let mut link_cut = *cut;
    if params.options.compensation == crate::params::Compensation::Control {
        link_cut.link = Default::default();
    }
    Ok(Planned { path: finish(moves, &link_cut, "the tool does not fit the profile", oracle, tool.radius(), None)?, warnings })
}

/// Clears `regions` (holes are islands): the planner's clearing planner
/// splits each pocket around narrow passages and orders the areas, keeps
/// the engagement constant, and a finishing wall pass cleans the walls to
/// the exact offset.
pub fn pocket(regions: &[Region2], tool: &Tool, params: &PocketParams, cut: &Cut) -> Result<Toolpath> {
    pocket_in(regions, None, tool, params, cut)
}

/// Clears the stock around the parts (outside roughing, with the pocket's finishing wall pass):
/// the region is the stock outline minus `parts`, which are the bosses that stay. See
/// [`adaptive_outside`].
pub fn pocket_outside(parts: &[Region2], stock: &Region2, tool: &Tool, params: &PocketParams, cut: &Cut) -> Result<Toolpath> {
    pocket_in(parts, Some(stock), tool, params, cut)
}

fn pocket_in(regions: &[Region2], stock: Option<&Region2>, tool: &Tool, params: &PocketParams, cut: &Cut) -> Result<Toolpath> {
    tool.validate()?;
    mills(tool)?;
    cut.validate()?;
    check_leave(params.stock_to_leave)?;
    check_ramp(params.ramp_angle)?;
    check_tolerance(params.tolerance)?;
    let cut = &raise_floor(cut, params.stock_to_leave_axial)?;
    // A pass closer than a micron to the previous one explodes the
    // offsetting stack's numerics for nothing machinable.
    if !(params.stepover >= 1.0e-3) || !(params.stepover <= tool.diameter) {
        return invalid("the stepover must be between 1 micron and the tool diameter");
    }
    if regions.is_empty() {
        return invalid("the operation has no regions");
    }
    // The stock to leave comes off the walls before the planner saw the
    // pocket (the crate's own offsetting, as preparer); a region that
    // vanishes was too narrow for the tool and the stock.
    with_margins(
        stock.is_some(),
        |margin| {
            let prepared = prepare(regions, stock, tool, margin, params.stock_to_leave, params.tolerance)?;
            clear_prepared(&prepared, stock, tool, params.stepover, params.ramp_angle, true, params.climb, params.tolerance, cut)
        },
        || match stock {
            Some(stock) => ring_roughing(regions, stock, tool, params.stepover, params.stock_to_leave, params.climb, params.tolerance, cut),
            None => invalid("not outside roughing"),
        },
    )
}

/// Clears each region (holes are islands) with constant-engagement passes,
/// one depth level after the other, region by region.
pub fn adaptive(regions: &[Region2], tool: &Tool, params: &AdaptiveParams, cut: &Cut) -> Result<Toolpath> {
    adaptive_in(regions, None, tool, params, cut)
}

/// Adaptive outside roughing: clears the stock around `parts` (the bosses that stay, at the
/// depth of the cut) from the boundary of `stock` inwards to the parts' outer contours, the tool
/// centre a radius (plus the stock to leave) away from them. The stock is open on its sides: the
/// tool may leave it by more than its radius, so every pass starts and ends in the air or in a
/// channel it has cut, and a part's holes are not touched (they are inside the part).
pub fn adaptive_outside(parts: &[Region2], stock: &Region2, tool: &Tool, params: &AdaptiveParams, cut: &Cut) -> Result<Toolpath> {
    adaptive_in(parts, Some(stock), tool, params, cut)
}

fn adaptive_in(regions: &[Region2], stock: Option<&Region2>, tool: &Tool, params: &AdaptiveParams, cut: &Cut) -> Result<Toolpath> {
    tool.validate()?;
    mills(tool)?;
    cut.validate()?;
    if regions.is_empty() {
        return invalid("the operation has no regions");
    }
    // A pass closer than a micron to the previous one explodes the
    // offsetting stack's numerics for nothing machinable.
    if !(params.stepover >= 1.0e-3) || !(params.stepover <= tool.diameter) {
        return invalid("the stepover must be between 1 micron and the tool diameter");
    }
    if !params.stock_to_leave.is_finite() || !(0.0..=crate::params::MAX_COORD).contains(&params.stock_to_leave) {
        return invalid("the stock to leave must be 0 or more");
    }
    if !params.tolerance.is_finite() || !(1e-6..=1.0).contains(&params.tolerance) {
        return invalid("the tolerance must be above 0 and at most 1 mm");
    }
    let cut = &raise_floor(cut, params.stock_to_leave_axial)?;
    // The stock to leave comes off the walls before the planner saw the
    // pocket (the crate's own offsetting, as preparer). A region that
    // vanishes was too narrow for the tool and the stock; an island grows
    // by the same amount.
    with_margins(
        stock.is_some(),
        |margin| {
            let prepared = prepare(regions, stock, tool, margin, params.stock_to_leave, params.tolerance)?;
            // Roughing keeps the planner's own entries; only the pocket operation exposes a ramp angle today.
            clear_prepared(&prepared, stock, tool, params.stepover, 0.0, false, params.climb, params.tolerance, cut)
        },
        || match stock {
            Some(stock) => ring_roughing(regions, stock, tool, params.stepover, params.stock_to_leave, params.climb, params.tolerance, cut),
            None => invalid("not outside roughing"),
        },
    )
}

/// How far outside roughing grows the stock outline, in tool radii, in the order tried: the clearing
/// engine now and then cannot continue on one ring and does on a slightly different one, so a
/// failed plan is retried with the next margin. Pockets are planned once (`None` margin).
const OUTSIDE_MARGINS: [f64; 5] = [2.0, 2.5, 3.0, 1.5, 1.25];

fn with_margins(outside: bool, mut plan: impl FnMut(f64) -> Result<Toolpath>, rings: impl FnOnce() -> Result<Toolpath>) -> Result<Toolpath> {
    if !outside {
        return plan(0.0);
    }
    let mut last = None;
    for margin in OUTSIDE_MARGINS {
        match plan(margin) {
            Ok(path) => return Ok(path),
            Err(e @ crate::CamError::Invalid(_)) => last = Some(e),
            Err(e) => return Err(e),
        }
    }
    // The clearing engine cannot plan a ring this thin (or this awkward): parallel rings round the part do.
    rings().map_err(|e| if matches!(e, crate::CamError::Invalid(_)) { last.unwrap_or(e) } else { e })
}

/// Outside roughing as parallel rings round the parts, outermost first, each down through every depth
/// level: the clearing for an allowance the planner has no room to work in. The rings are the parts'
/// outlines grown by the tool radius, the stock to leave and a multiple of the stepover, as far out as
/// the stock reaches; the innermost one is the wall pass. Entries come from the open side (see
/// [`crate::link::apply`]).
#[allow(clippy::too_many_arguments)]
fn ring_roughing(
    parts: &[Region2],
    stock: &Region2,
    tool: &Tool,
    stepover: f64,
    leave: f64,
    climb: bool,
    tolerance: f64,
    cut: &Cut,
) -> Result<Toolpath> {
    let r = tool.radius();
    let outlines: Vec<Region2> = fit_arcs(parts, tolerance).into_iter().map(|p| Region2 { outer: p.outer, holes: Vec::new() }).collect();
    let part = Shape::from_regions(&outlines, tolerance)?;
    let stock_shape = Shape::from_regions(std::slice::from_ref(stock), tolerance)?;
    // How far the stock reaches from the parts: the farthest point of its outline.
    let reach = stock.outer.polyline(0.25).iter().map(|p| part.dist(*p)).fold(0.0_f64, f64::max);
    let first = r + leave;
    let last = first.max(reach - r + 1e-3);
    let n = (((last - first) / stepover) - 1e-9).ceil().max(0.0) as usize;
    if n > 10_000 {
        return Err(crate::CamError::TooLarge("more than 10000 rings".into()));
    }
    let mut rings: Vec<Vec<Vec<crate::piece::Piece>>> = Vec::new();
    for k in (0..=n).rev() {
        let d = if n == 0 { first } else { first + (last - first) * k as f64 / n as f64 };
        let loops = part.offset(-d)?;
        // Climb: the part stays on the right of the travel.
        rings.push(if climb { loops.iter().map(|l| crate::offset::reversed(l)).collect() } else { loops });
    }
    let h = &cut.heights;
    let mut moves: Vec<Move> = Vec::new();
    for z in cut.levels()? {
        for ring in &rings {
            for lp in ring {
                let Some(start) = lp.first().map(|p| p.start()) else { continue };
                match moves.last().and_then(Move::target) {
                    None => {
                        moves.push(Move::Rapid { to: start.extend(h.clearance) });
                        moves.push(Move::Rapid { to: start.extend(h.retract) });
                    }
                    Some(at) => {
                        if at.z < h.retract {
                            moves.push(Move::Rapid { to: Vec3::new(at.x, at.y, h.retract) });
                        }
                        moves.push(Move::Rapid { to: start.extend(h.retract) });
                    }
                }
                moves.push(Move::Feed { to: start.extend(z), feed: cut.feeds.plunge });
                moves.extend(crate::chain::level_moves(lp, z, cut.feeds.cut));
            }
        }
        if moves.len() > crate::path::MAX_MOVES {
            return Err(crate::CamError::TooLarge(format!("the toolpath has more than {} moves", crate::path::MAX_MOVES)));
        }
    }
    let ring_region = outside_ring(parts, stock, tool, 2.0, leave, tolerance)?;
    let region_shape = Shape::from_regions(&ring_region, tolerance)?;
    let allowed = |q: cad_values::Vec2| region_shape.clear(q, r);
    let touches = |q: cad_values::Vec2| stock_shape.dist(q) < 0.95 * r || stock_shape.inside(q, r);
    finish(moves, cut, "the tool does not fit around the part", Some(&allowed), r, Some(&touches))
}

/// The regions the planner clears: the pockets with the stock to leave taken off their walls, or
/// (outside roughing) the ring between the parts and the open stock boundary.
fn prepare(regions: &[Region2], stock: Option<&Region2>, tool: &Tool, margin: f64, leave: f64, tolerance: f64) -> Result<Vec<Region2>> {
    let regions = fit_arcs(regions, tolerance);
    let prepared = match stock {
        None => prepare_stock(&regions, leave, tolerance)?,
        Some(stock) => outside_ring(&regions, stock, tool, margin, leave, tolerance)?,
    };
    if prepared.is_empty() {
        return invalid(if stock.is_some() {
            "the tool does not fit around the part"
        } else {
            "the tool does not fit the pocket with that stock to leave"
        });
    }
    Ok(prepared)
}

/// The region of outside roughing: the stock outline grown by `margin` tool radii (two: the tool
/// centre leaves the stock by a radius, and every pass can run in the air beside it), minus the parts'
/// outer contours grown by the stock to leave. A part's holes are inside the part, not islands.
pub(crate) fn outside_ring(parts: &[Region2], stock: &Region2, tool: &Tool, margin: f64, leave: f64, tolerance: f64) -> Result<Vec<Region2>> {
    let stock = fit_arcs(std::slice::from_ref(stock), tolerance);
    let grown = offset_regions(&[Region2 { outer: stock[0].outer.clone(), holes: Vec::new() }], -margin * tool.radius(), tolerance)?;
    let mut islands = Vec::new();
    for part in parts {
        let outline = Region2 { outer: part.outer.clone(), holes: Vec::new() };
        islands.extend(if leave > 0.0 { offset_regions(&[outline], -leave, tolerance)? } else { vec![outline.outer] });
    }
    let mut out = Vec::new();
    for outer in grown {
        let inside: Vec<cad_values::Loop2> =
            islands.iter().filter(|island| island.polyline(0.05).first().is_some_and(|p| outer.contains(*p))).cloned().collect();
        if inside.len() != islands.len() {
            return invalid("a part lies outside the stock");
        }
        out.push(Region2 { outer, holes: inside });
    }
    Ok(out)
}

#[allow(clippy::too_many_arguments)]
fn clear_prepared(
    prepared: &[Region2],
    stock: Option<&Region2>,
    tool: &Tool,
    stepover: f64,
    ramp_angle: f64,
    finishing: bool,
    climb: bool,
    tolerance: f64,
    cut: &Cut,
) -> Result<Toolpath> {
    let r = tool.radius();
    let mut moves: Vec<Move> = Vec::new();
    let mut pos: Option<Vec3> = None;
    for region in prepared {
        // The oracle the translator clamps against: the prepared region has
        // the stock to leave baked in, so the tool center stays a radius
        // from it.
        let shape = Shape::from_regions(std::slice::from_ref(region), tolerance)?;
        planner::clearing_region(
            region,
            tool,
            stepover,
            ramp_angle,
            finishing,
            climb,
            tolerance,
            cut,
            &Clamp::Region { shape, keep_out: r },
            &mut moves,
            &mut pos,
            stock.is_none(),
        )?;
    }
    // Links may go anywhere in the regions the tool works in.
    let link_shape = if cut.link.active() || stock.is_some() { Shape::from_regions(prepared, tolerance).ok() } else { None };
    let allowed = |q: cad_values::Vec2| link_shape.as_ref().is_none_or(|s| s.clear(q, r));
    let oracle: Allowed<'_> = if link_shape.is_some() { Some(&allowed) } else { None };
    // Outside roughing: where the tool centre still touches the stock (the tool is in the air beyond).
    let stock_shape = match stock {
        Some(stock) => Some(Shape::from_regions(std::slice::from_ref(stock), tolerance)?),
        None => None,
    };
    let touches = |q: cad_values::Vec2| stock_shape.as_ref().is_some_and(|s| s.dist(q) < 0.95 * r || s.inside(q, r));
    let in_stock: Allowed<'_> = if stock_shape.is_some() { Some(&touches) } else { None };
    finish(moves, cut, "the tool does not fit the pocket", oracle, r, in_stock)
}

/// Sketch profiles arrive as fitted splines; the exact offsetting and the
/// arc output need lines and arcs, so every free-form segment is fitted by
/// them within the operation's tolerance first. A region with a segment
/// that cannot be fitted stays as it is and is followed as a line chain.
pub(crate) fn fit_arcs(regions: &[Region2], tolerance: f64) -> Vec<Region2> {
    regions
        .iter()
        .map(|region| Region2 {
            outer: region.outer.fit_arcs(tolerance).unwrap_or_else(|| region.outer.clone()),
            holes: region.holes.iter().map(|h| h.fit_arcs(tolerance).unwrap_or_else(|| h.clone())).collect(),
        })
        .collect()
}

/// The boundaries of `regions` moved by `stock` into the material (the
/// crate's own offsetting, preparing for the planner): outers shrink by
/// `stock`, islands grow, and each island stays with the outer it sits in.
/// A region whose outer vanished is dropped.
pub(crate) fn prepare_stock(regions: &[Region2], stock: f64, tolerance: f64) -> Result<Vec<Region2>> {
    if stock <= 0.0 {
        return Ok(regions.to_vec());
    }
    let mut out = Vec::new();
    for region in regions {
        let outers = offset_regions(&[Region2 { outer: region.outer.clone(), holes: Vec::new() }], stock, tolerance)?;
        let mut islands = Vec::new();
        for hole in &region.holes {
            islands.extend(offset_regions(&[Region2 { outer: hole.clone(), holes: Vec::new() }], -stock, tolerance)?);
        }
        for outer in outers {
            let inside: Vec<cad_values::Loop2> =
                islands.iter().filter(|island| island.polyline(0.05).first().is_some_and(|p| outer.contains(*p))).cloned().collect();
            out.push(Region2 { outer, holes: inside });
        }
    }
    Ok(out)
}
