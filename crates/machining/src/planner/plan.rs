//! Per-depth-level plan builders and runners: the only place that talks to
//! the planner's planning stack. Each call plans one region at one depth
//! and returns the planner's raw motion commands for the translator.

use cad_values::{Region2, Vec3};
use raygeo::cnc::execution::run::run_plan;
use raygeo::cnc::plan::clearing::{ClearingWorkplanOptions, plan_clearing};
use raygeo::cnc::plan::plan::{Plan, PlanStep};
use raygeo::error::RaygeoError;
use raygeo::geo::geometry::Geometry;
use raygeo::ops::assembly::adaptive::TravelMode;
use raygeo::ops::assembly::profile::{ProfileKind, ProfileRampSpec, ProfileSpec};
use raygeo::ops::container::Ops;
use raygeo::ops::part::part::Part;
use raygeo::ops::types::CutDirection;

use crate::Result;
use crate::lead::{LeadSetup, plan_run, split_runs, tool_side};
use crate::offset::Shape;
use crate::params::{Compensation, ContourParams, LeadKind, Side};
use crate::passes::{run_keeps, write_level};
use crate::path::Move;
use crate::planner::geometry::{loop_geometry, loop_group, region_polygons};
use crate::planner::translate::{self, Clamp};
use crate::tool::Tool;
use crate::{CamError, invalid};
use cad_geom::det::DetMath;
use cad_values::Vec2;

fn engine_failed(what: &str, e: impl std::fmt::Display) -> CamError {
    CamError::Invalid(format!("the {what} failed: {e}"))
}

/// The walking direction that reproduces the operation's climb convention
/// for `side`: the engine's CCW walks a loop as stored (the wall on the
/// left of an inner loop, on the right of an outer one), which is the
/// convention the region offsetting built.
pub(crate) fn direction(side: Side, climb: bool) -> CutDirection {
    let ccw_is_climb = side != Side::Outside;
    match (climb, ccw_is_climb) {
        (true, true) | (false, false) => CutDirection::Ccw,
        (true, false) | (false, true) => CutDirection::Cw,
    }
}

/// One depth level of a wall profile: the tool-center loop derived from
/// `geometry` — the exact line-and-arc offset for curve-true input — walked
/// once at `z`, preceded by a ramp along the loop when `ramp_angle` is
/// above zero. `wall_margin` and `stock` fold into the offset; a profile on
/// the boundary passes `wall_margin: -tool_radius` and `stock: 0`.
pub(crate) fn profile_level(
    geometry: &Geometry,
    kind: ProfileKind,
    tool: &Tool,
    wall_margin: f64,
    stock_to_leave: f64,
    ramp_angle: f64,
    tolerance: f64,
    direction: CutDirection,
    cut: &crate::params::Cut,
    z: f64,
) -> Result<Ops> {
    let part = Part::new(Some(geometry.clone()), (0.0, 0.0));
    let (boundary, islands) = part.extract_boundary();
    let Some(boundary) = boundary else {
        return invalid("the tool does not fit the profile");
    };
    // The planning engine works from a material top at Z 0 (its entries and finishing passes start there), so
    // it is given the heights relative to the top of the cut; `translate::append` puts the top back.
    let top = cut.heights.top;
    let mut plan = Plan::new(boundary, islands, cut.heights.clearance - top);
    // The stock to leave goes to the engine as part of the wall margin, which is the same offset. Named as
    // stock, the engine takes the pass for a roughing pass, measures the engagement against its own trail
    // and leaves stretches of the loop out.
    let wall_margin = wall_margin + stock_to_leave;
    // The operation's feeds ride on the plan's cut state: descents come out
    // at the plunge feed, cuts at the cut feed.
    plan.cut_state.feed_rate = Some(cut.feeds.cut.round() as i32);
    plan.cut_state.plunge_feed = Some(cut.feeds.plunge.round() as i32);
    // The ramps go first: the descent walks the loop at the angle, and the
    // profile pass enters in the channel it cut.
    if ramp_angle > 0.0 {
        let mut ramp = ProfileRampSpec::for_tool(kind, tool.radius(), ramp_angle, cut.heights.clearance - top, z - top);
        ramp.wall_margin = wall_margin;
        ramp.cut_direction = direction;
        ramp.tolerance = tolerance;
        plan.steps.push(PlanStep { face_id: String::new(), spec: std::sync::Arc::new(ramp), region_boundary: None });
    }
    let mut spec = ProfileSpec::for_tool(kind, tool.radius(), z - top, cut.heights.clearance - top);
    spec.wall_margin = wall_margin;
    spec.cut_direction = direction;
    spec.tolerance = tolerance;
    plan.steps.push(PlanStep { face_id: String::new(), spec: std::sync::Arc::new(spec), region_boundary: None });
    let output = run_plan(&plan, &part).map_err(|e| match e {
        RaygeoError::Cancelled => engine_failed("profiling engine", "it was cancelled"),
        other => engine_failed("profiling engine", other),
    })?;
    Ok(output.ops)
}

/// How the clearing engine is tried on one depth level, in this order: the engine does not walk every pocket
/// in both directions (a slot-like pocket, 2.7 to 3.4 times the tool diameter wide, at half the diameter
/// stepover is walked counter-clockwise only as long as it survives the engine's own wrong-side check, while
/// the clockwise walk of the same pocket gets through), so a level that fails is planned again as the mirror
/// image of the pocket, walked the opposite way round (which is the same cut direction once the path is
/// mirrored back), and then with a slightly smaller stepover (more overlap, never less).
const CLEARING_TRIES: [(f64, bool); 4] = [(1.0, false), (1.0, true), (0.92, false), (0.92, true)];

/// One depth level of clearing — pocket roughing with a finishing wall pass
/// when `finishing`, adaptive clearing when not: regions split around
/// narrow passages, ordered, entered and linked by the engine's clearing
/// planner, in the requested cut direction. `ramp_angle` (radians) caps
/// how steeply the entries and the finishing pass descend into material.
/// Returns the planner's commands and whether they are in the mirror image of the
/// region (Y negated, see [`CLEARING_TRIES`]), which [`translate::append`] takes back.
#[allow(clippy::too_many_arguments)]
pub(crate) fn clearing_level(
    boundary: &[raygeo::geo::types::Point],
    islands: &[Vec<raygeo::geo::types::Point>],
    size: (f64, f64),
    tool: &Tool,
    step_over: f64,
    ramp_angle: f64,
    finishing: bool,
    direction: CutDirection,
    cut: &crate::params::Cut,
    z: f64,
    retry: bool,
) -> Result<(Ops, bool)> {
    let mirror_all = |polygon: &[raygeo::geo::types::Point]| -> Vec<raygeo::geo::types::Point> {
        // Mirrored in Y; the vertices reversed so the winding stays the one the engine was given.
        polygon.iter().rev().map(|p| raygeo::geo::types::Point::new(p.x, -p.y)).collect()
    };
    let mirrored_boundary = mirror_all(boundary);
    let mirrored_islands: Vec<Vec<raygeo::geo::types::Point>> = islands.iter().map(|i| mirror_all(i)).collect();
    let mut first: Option<CamError> = None;
    // Only a pocket without stock outside is planned again: outside roughing has its own retries (margins, rings).
    for (factor, mirrored) in CLEARING_TRIES.into_iter().take(if retry { CLEARING_TRIES.len() } else { 1 }) {
        let (b, i, d) = if mirrored {
            let flipped = match direction {
                CutDirection::Ccw => CutDirection::Cw,
                CutDirection::Cw => CutDirection::Ccw,
            };
            (&mirrored_boundary[..], &mirrored_islands[..], flipped)
        } else {
            (boundary, islands, direction)
        };
        match clearing_attempt(b, i, size, tool, step_over * factor, ramp_angle, finishing, d, cut, z) {
            Ok(ops) => return Ok((ops, mirrored)),
            // A cancelled run is not tried again.
            Err(Attempt::Cancelled(e)) => return Err(e),
            Err(Attempt::Failed(e)) => first = first.or(Some(e)),
        }
    }
    Err(first.unwrap_or_else(|| CamError::Invalid("the clearing engine failed".into())))
}

/// Why one try of the clearing engine ended without a path.
enum Attempt {
    Cancelled(CamError),
    Failed(CamError),
}

#[allow(clippy::too_many_arguments)]
fn clearing_attempt(
    boundary: &[raygeo::geo::types::Point],
    islands: &[Vec<raygeo::geo::types::Point>],
    size: (f64, f64),
    tool: &Tool,
    step_over: f64,
    ramp_angle: f64,
    finishing: bool,
    direction: CutDirection,
    cut: &crate::params::Cut,
    z: f64,
) -> std::result::Result<Ops, Attempt> {
    let part = Part::from_polygons(&raygeo::geo::types::Polygon::from(boundary.to_vec()), islands, size);
    // The tuning scales are the constructor's (a fifth-of-a-radius step
    // length and safe margin, a third-of-a-radius plunge pitch, the
    // planner's angular and area tuning); step-over, depth, finishing, the
    // entry-angle cap and the direction come from the operation.
    let mut options = ClearingWorkplanOptions::for_tool(tool.radius(), step_over, z - cut.heights.top, cut.heights.clearance - cut.heights.top);
    options.finishing = finishing;
    options.max_entry_angle_deg = ramp_angle.to_degrees();
    options.cut_direction = direction;
    // The operation's feeds ride on the plan's cut state, and travels keep
    // to the SafeZ shape: this crate judges a path from the path alone.
    options.travel_mode = TravelMode::SafeZ;
    options.feed_rate = Some(cut.feeds.cut);
    options.plunge_feed = Some(cut.feeds.plunge);
    let plan = plan_clearing(&part, "", &options).map_err(|e| match e {
        RaygeoError::Cancelled => Attempt::Cancelled(engine_failed("clearing planner", "it was cancelled")),
        other => Attempt::Failed(engine_failed("clearing planner", other)),
    })?;
    if plan.steps.is_empty() {
        return Ok(Ops::new());
    }
    let output = run_plan(&plan, &part).map_err(|e| match e {
        RaygeoError::Cancelled => Attempt::Cancelled(engine_failed("clearing engine", "it was cancelled")),
        other => Attempt::Failed(engine_failed("clearing engine", other)),
    })?;
    Ok(output.ops)
}

/// The flattened boundary and islands of one region, wound for the clearing
/// planners, with the part size they span.
pub(crate) fn clearing_input(region: &Region2, tolerance: f64) -> (Vec<raygeo::geo::types::Point>, Vec<Vec<raygeo::geo::types::Point>>, (f64, f64)) {
    let (boundary, islands) = region_polygons(region, tolerance);
    let size = polygon_size(&boundary);
    (boundary, islands, size)
}

/// Every depth level of one contour region: the curve-true geometry for the
/// exact profile passes, one plan per level, the moves appended checked.
/// The profile engine walks the exact offset itself, so the translator
/// clamps nothing and roll-corner arcs survive as arcs. With leads, an
/// overlap or compensation in the controller the cutting runs are taken
/// from the plan and rewritten with their approach and departure (see
/// [`crate::lead`]); the plain path is left as the planner wrote it.
#[allow(clippy::too_many_arguments)]
pub(crate) fn contour_region(
    region: &Region2,
    params: &ContourParams,
    tool: &Tool,
    cut: &crate::params::Cut,
    moves: &mut Vec<Move>,
    pos: &mut Option<Vec3>,
    notes: &mut Vec<String>,
    // All picked regions, where side passes must keep clear of the others too.
    all: Option<&Shape>,
) -> Result<()> {
    let direction = direction(params.side, params.climb);
    let clamp = Clamp::Exact;
    let o = &params.options;
    let control = o.compensation == Compensation::Control;
    let on = params.side == Side::On;
    // With the controller compensating the program holds the part contour (plus the stock to
    // leave): the margin takes the tool radius back out of the offset.
    let plan_tool = tool;
    let base_margin = if control { -plan_tool.radius() } else { 0.0 };
    let set_cut = cut;
    let multi = o.side_passes.active();
    let leads_on = o.lead_in.kind != LeadKind::None || o.lead_out.kind != LeadKind::None || o.overlap > 1e-9 || control || multi;
    let shape = if leads_on { Some(Shape::from_regions(std::slice::from_ref(region), params.tolerance)?) } else { None };
    let d_min = if control {
        params.stock_to_leave
    } else if on {
        0.0
    } else {
        tool.radius() + params.stock_to_leave
    };
    let eps = 2.0 * params.tolerance + 1e-6;
    let want_inside = params.side != Side::Outside;
    let on_tool_side = |q: Vec2| shape.as_ref().is_none_or(|s| s.inside(q, s.dist(q).max(1e-6)) == want_inside);
    let keep = |q: Vec2| all.is_none_or(|s| s.dist(q) >= d_min - eps && s.inside(q, s.dist(q).max(1e-6)) == want_inside);
    let allowed = |q: Vec2| on_tool_side(q) && shape.as_ref().is_none_or(|s| s.dist(q) >= d_min - eps) && keep(q);
    let tool_score = |q: Vec2| shape.as_ref().map_or(0.0, |s| if on_tool_side(q) { 1.0e3 } else { 0.0 } + s.dist(q));
    let setup = LeadSetup {
        lead_in: o.lead_in,
        lead_out: o.lead_out,
        overlap: o.overlap,
        radius: tool.radius(),
        control: control.then_some(tool.number),
        cut: set_cut,
        allowed: &allowed,
    };
    if leads_on {
        setup.validate()?;
    }
    let mut run_group =
        |geometry: Geometry, kind: ProfileKind, wall_margin: f64, stock: f64, moves: &mut Vec<Move>, pos: &mut Option<Vec3>| -> Result<()> {
            for z in cut.levels()? {
                if multi {
                    let offsets = o.side_passes.offsets();
                    let mut passes = Vec::with_capacity(offsets.len());
                    for (k, extra) in offsets.iter().enumerate() {
                        let last = k + 1 == offsets.len();
                        let ops = match profile_level(
                            &geometry,
                            kind,
                            plan_tool,
                            wall_margin,
                            stock + extra,
                            params.ramp_angle,
                            params.tolerance,
                            direction,
                            cut,
                            z,
                        ) {
                            Ok(ops) => ops,
                            Err(_) if !last => {
                                note_once(notes, SKIPPED_PASS);
                                continue;
                            }
                            Err(e) => return Err(e),
                        };
                        let (mut chunk, mut at) = (Vec::new(), None);
                        translate::append(&ops, cut, &mut chunk, &mut at, &clamp, false)?;
                        let mut runs = split_runs(&chunk);
                        if !last {
                            let planned = runs.len();
                            runs.retain(|(start, run)| run_keeps(*start, run, 0.25 * tool.radius(), &keep));
                            if runs.len() < planned || runs.is_empty() {
                                note_once(notes, SKIPPED_PASS);
                            }
                            if runs.is_empty() {
                                continue;
                            }
                        } else if runs.is_empty() {
                            return invalid("the tool does not fit the profile");
                        }
                        passes.push(runs);
                    }
                    write_level(&setup, &o.side_passes, &passes, &tool_score, params.climb, pos, moves, notes)?;
                    check_limit(moves)?;
                    continue;
                }
                let ops = profile_level(&geometry, kind, plan_tool, wall_margin, stock, params.ramp_angle, params.tolerance, direction, cut, z)?;
                if !leads_on {
                    translate::append(&ops, cut, moves, pos, &clamp, false)?;
                } else {
                    let (mut chunk, mut at) = (Vec::new(), None);
                    translate::append(&ops, cut, &mut chunk, &mut at, &clamp, false)?;
                    for (start, run) in split_runs(&chunk) {
                        let closed = run.last().and_then(Move::target).is_some_and(|e| (e.x - start.x).det_hypot(e.y - start.y) < 1e-3);
                        let left = tool_side(start, &run, &tool_score, params.climb)?;
                        plan_run(&setup, pos, moves, start, &run, closed, left, notes)?;
                    }
                }
                check_limit(moves)?;
            }
            Ok(())
        };

    match params.side {
        Side::Inside | Side::On => {
            // The tool inside the opening: the inset boundary and the
            // grown islands in one pass group. On the boundary, the
            // offset is zero: the engine folds tool radius and stock
            // into its offset, so they cancel out here.
            let geometry = loop_group(region, params.tolerance);
            run_group(
                geometry,
                ProfileKind::Inner,
                if on { -plan_tool.radius() } else { base_margin },
                if on { 0.0 } else { params.stock_to_leave },
                moves,
                pos,
            )?;
        }
        Side::Outside => {
            // The regions are the part: profile around the outside, then
            // around each hole's wall (the tool inside the opening).
            run_group(loop_geometry(&region.outer, params.tolerance), ProfileKind::Outer, base_margin, params.stock_to_leave, moves, pos)?;
            for hole in &region.holes {
                run_group(loop_geometry(hole, params.tolerance), ProfileKind::Inner, base_margin, params.stock_to_leave, moves, pos)?;
            }
        }
    }
    Ok(())
}

/// Said when a side pass is left out.
pub(crate) const SKIPPED_PASS: &str = "a side pass did not fit beside the contour and was left out: the next one takes more, check the path";

pub(crate) fn note_once(notes: &mut Vec<String>, text: &str) {
    if !notes.iter().any(|n| n == text) {
        notes.push(text.to_owned());
    }
}

/// Every depth level of one clearing region (pocket roughing when
/// `finishing`, adaptive clearing when not), the translator clamping every
/// move into the exact tool-center region `clamp` was built for.
#[allow(clippy::too_many_arguments)]
pub(crate) fn clearing_region(
    region: &Region2,
    tool: &Tool,
    stepover: f64,
    ramp_angle: f64,
    finishing: bool,
    climb: bool,
    tolerance: f64,
    cut: &crate::params::Cut,
    clamp: &Clamp,
    moves: &mut Vec<Move>,
    pos: &mut Option<Vec3>,
    retry: bool,
) -> Result<()> {
    let direction = direction(Side::Inside, climb);
    let (boundary, islands, size) = clearing_input(region, tolerance);
    if boundary.len() < 3 {
        return invalid("the tool does not fit the pocket");
    }
    for z in cut.levels()? {
        let (ops, mirrored) = clearing_level(&boundary, &islands, size, tool, stepover, ramp_angle, finishing, direction, cut, z, retry)?;
        translate::append(&ops, cut, moves, pos, clamp, mirrored)?;
        check_limit(moves)?;
    }
    Ok(())
}

/// Most moves in one operation.
fn check_limit(moves: &[Move]) -> Result<()> {
    if moves.len() > crate::path::MAX_MOVES {
        return Err(CamError::TooLarge(format!("the toolpath has more than {} moves", crate::path::MAX_MOVES)));
    }
    Ok(())
}

/// The polygon's width and height, for the engine's part record.
fn polygon_size(polygon: &[raygeo::geo::types::Point]) -> (f64, f64) {
    let (mut min, mut max) =
        (raygeo::geo::types::Point::new(f64::INFINITY, f64::INFINITY), raygeo::geo::types::Point::new(f64::NEG_INFINITY, f64::NEG_INFINITY));
    for p in polygon {
        min = raygeo::geo::types::Point::new(min.x.min(p.x), min.y.min(p.y));
        max = raygeo::geo::types::Point::new(max.x.max(p.x), max.y.max(p.y));
    }
    ((max.x - min.x).max(0.0), (max.y - min.y).max(0.0))
}
