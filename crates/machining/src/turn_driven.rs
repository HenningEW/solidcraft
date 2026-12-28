//! Driven (live) tools on a lathe: drilling and milling on the end face and on the cylinder of a workpiece the
//! C axis holds still or positions, with the tool turning in its turret station.
//!
//! # What the paths mean
//!
//! * **Face** ([`DrivenMode::Face`]): the tool stands parallel to the axis in front of the end face. The path is
//!   Cartesian in the face plane, `(x, y, z)` in the work coordinates, with Z along the axis out of the face (a lathe's
//!   Z points away from the chuck, so it points out of the face away from the chuck). So a face operation is a
//!   2.5D milling operation with the face at `z = 0` (the local height), and the milling planners of this crate
//!   (`drill`, `contour`, `pocket`) plan it as it is; only the height is placed at the face of the stock afterwards.
//!   The control turns the Cartesian moves into X and C moves (Haas `G112`); a path must not cross the axis.
//! * **Lateral** ([`DrivenMode::Lateral`]): the tool stands along a radius. The path is `(radius, C angle in degrees, Z)`:
//!   the cylinder unrolled, a straight line in `(C, Z)` is what the control interpolates and a straight line on the
//!   unrolled surface. The radial depth is the X position. A radial drill is a Z-up drill in the radial direction, so
//!   `drill` plans it too: one hole at a time, the height of the plan becomes the radius.
//!
//! The feeds are mm per minute (a live tool is fed per minute), no canned cycle is used (every hole is written as single moves).
//! The tool's own spindle speed is the operation's spindle speed. Machines and tools are checked: the tool must be a driven
//! tool, the machine must have driven tools and a C axis, and a Y offset needs a Y axis.
//!
//! # What is not planned
//!
//! The holder of a driven tool and the turret are not checked against the workpiece, the sub-spindle is not considered,
//! and nothing here knows the chuck jaws: the stretch of Z that is free to cut and the stock's radius are the limits.

use cad_geom::det;
use cad_values::{Loop2, Region2, Vec2, Vec3};

use crate::cycle::CycleKind;
use crate::machine::Machine;
use crate::params::{ContourOptions, ContourParams, Cut, DepthMode, DrillHole, DrillParams, Feeds, Heights, Lead, PocketParams, Side};
use crate::path::{Move, Toolpath};
use crate::program::{DrivenMode, DrivenWork};
use crate::tool::Tool;
use crate::turn_plan::Section;
use crate::turn_profile::Rect;
use crate::{CamError, Result, invalid};

/// Most holes or points in one operation.
pub const MOST_POINTS: usize = 10_000;

/// The stock, the workholding and the machine a driven operation works with.
#[derive(Clone, Debug)]
pub struct DrivenBase<'a> {
    /// The stock's half section.
    pub stock: Rect,
    /// The stretch of Z that is free to cut (not held); `None`: all of the stock.
    pub free_z: Option<(f64, f64)>,
    /// The chuck holds the end of the stock with the greater Z (the free end is then the one with the least Z).
    pub chuck_at_max_z: bool,
    pub tool: &'a Tool,
    /// The machine of the setup; driven tools are refused without one that has them.
    pub machine: Option<&'a Machine>,
}

/// What a driven operation is asked, besides its shape.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DrivenCommon {
    /// Speed of the tool's spindle (rev/min); `None`: the tool's, else worked out from its cutting speed.
    pub speed: Option<f64>,
    /// Cutting feed (mm/min); `None`: the tool's.
    pub feed: Option<f64>,
    /// Feed of the plunge (mm/min); `None`: the tool's, else half the cutting feed.
    pub plunge_feed: Option<f64>,
    /// How far above the work (the face or the surface) the tool travels between cuts (mm).
    pub clearance: f64,
    /// Where rapid motion towards the work stops and feed begins, above it (mm).
    pub retract: f64,
}

impl Default for DrivenCommon {
    fn default() -> DrivenCommon {
        DrivenCommon { speed: None, feed: None, plunge_feed: None, clearance: 5.0, retract: 2.0 }
    }
}

/// A planned driven operation.
#[derive(Clone, Debug)]
pub struct DrivenPlan {
    pub path: Toolpath,
    pub work: DrivenWork,
    /// The speed of the tool's spindle (rev/min).
    pub rpm: f64,
    /// The cutting feed used (mm/min).
    pub feed: f64,
    pub warnings: Vec<String>,
    /// Time at feed (minutes).
    pub minutes: f64,
    /// Holes drilled (drilling operations).
    pub holes: usize,
}

/// What the machine and the tool must have for a driven operation; the error says what is missing.
///
/// # Errors
/// A tool that is not driven (or turns), a setup without a machine, a machine without driven tools or without a C axis,
/// or a Y offset without a Y axis.
pub fn permit(tool: &Tool, machine: Option<&Machine>, y_offset: f64) -> Result<()> {
    if tool.kind.turns() {
        return invalid(format!("tool {} is a {}: a driven operation needs a mill or a drill", tool.number, tool.kind.label()));
    }
    if !tool.driven {
        return invalid(format!(
            "tool {} is not a driven tool: define it with `driven: true` (a live tool in a turret station), a tool of the spindle line does not turn here",
            tool.number
        ));
    }
    let Some(m) = machine else {
        return invalid("the setup has no machine: driven tools need a lathe with driven tools and a C axis (set the setup's machine)");
    };
    if !m.technologies.turning {
        return invalid(format!("machine `{}` cannot turn: its technologies do not include turning", m.name));
    }
    if !m.lathe.driven_tools {
        return invalid(format!("machine `{}` has no driven tools", m.name));
    }
    if !m.has_c() {
        return invalid(format!("machine `{}` has no C axis: a driven tool needs it to position or interpolate the workpiece", m.name));
    }
    if y_offset != 0.0 && !m.lathe.y_axis {
        return invalid(format!(
            "machine `{}` has no Y axis: a Y offset ({y_offset} mm) is not possible (drill and mill on the centre line, or use a machine with a Y axis)",
            m.name
        ));
    }
    Ok(())
}

/// A driven tool's speed against what the machine's driven tools can do (not the main spindle's limit).
///
/// # Errors
/// A speed above [`Machine::milling_rpm_limit`].
pub fn check_speed(rpm: f64, machine: Option<&Machine>) -> Result<()> {
    if let Some(max) = machine.and_then(Machine::milling_rpm_limit)
        && rpm > max
    {
        return invalid(format!(
            "the driven tool would run at {rpm:.0} rev/min, above the {max:.0} rev/min the machine's driven tools reach: lower the speed"
        ));
    }
    Ok(())
}

/// The spindle speed, the cutting feed and the plunge feed of the operation.
fn data(tool: &Tool, c: &DrivenCommon) -> Result<(f64, f64, f64)> {
    let ok = |v: f64, most: f64| v.is_finite() && v > 0.0 && v <= most;
    let rpm = match (c.speed, tool.spindle_rpm, tool.cutting_speed) {
        (Some(n), ..) | (None, Some(n), _) => n,
        (None, None, Some(vc)) if ok(vc, 1.0e5) => 1000.0 * vc / (std::f64::consts::PI * tool.diameter),
        _ => return invalid(format!("tool {}: give the spindle speed (`speed`), or the tool a spindle speed or a cutting speed", tool.number)),
    };
    if !ok(rpm, 1.0e5) {
        return invalid("the speed of a driven tool must be above 0 and at most 100000 rev/min");
    }
    let feed = match (c.feed, tool.feed, tool.feed_per_tooth) {
        (Some(f), ..) | (None, Some(f), _) => f,
        (None, None, Some(fz)) => fz * f64::from(tool.flutes.max(1)) * rpm,
        _ => return invalid(format!("tool {}: give the feed (mm/min, `feed`), or the tool a feed or a feed per tooth", tool.number)),
    };
    if !ok(feed, 1.0e5) {
        return invalid("the feed must be above 0 and at most 100000 mm/min");
    }
    let plunge = c.plunge_feed.or(tool.plunge_feed).unwrap_or(0.5 * feed);
    if !ok(plunge, 1.0e5) {
        return invalid("the plunge feed must be above 0 and at most 100000 mm/min");
    }
    if !(c.clearance.is_finite() && c.retract.is_finite() && c.retract >= 0.0 && c.clearance >= c.retract && c.clearance <= 1.0e4) {
        return invalid("the clearance must be at least the retract distance, and both 0 or more");
    }
    Ok((rpm, feed, plunge))
}

/// The end face the tool works on: its Z, and the sign that points into the material along Z.
fn face_of(base: &DrivenBase) -> (f64, f64) {
    if base.chuck_at_max_z { (base.stock.z0, 1.0) } else { (base.stock.z1, -1.0) }
}

/// Places a plan made in the local height (the face at 0, up out of the material) at the stock's face.
fn place(path: &Toolpath, z_face: f64, into: f64) -> Toolpath {
    let map = |to: Vec3| Vec3::new(to.x, to.y, z_face - into * to.z);
    Toolpath {
        moves: path
            .moves
            .iter()
            .map(|m| match *m {
                Move::Rapid { to } => Move::Rapid { to: map(to) },
                Move::Feed { to, feed } => Move::Feed { to: map(to), feed },
                Move::Arc { to, center, ccw, feed } => Move::Arc { to: map(to), center, ccw, feed },
                other => other,
            })
            .collect(),
    }
}

fn check_stock(base: &DrivenBase) -> Result<()> {
    if !base.stock.is_valid() {
        return invalid("the stock is not valid");
    }
    Ok(())
}

/// The lowest Z (or the one nearest the held end) a cut reaches must stay in the free stretch.
fn check_free(base: &DrivenBase, z_from: f64, z_to: f64, what: &str) -> Result<()> {
    let (lo, hi) = (z_from.min(z_to), z_from.max(z_to));
    let (a, b) = base.free_z.unwrap_or((base.stock.z0, base.stock.z1));
    if lo < a - 1e-6 || hi > b + 1e-6 {
        return Err(CamError::Unsafe(format!(
            "{what} reaches Z {lo:.3} to {hi:.3}, outside the free stretch {a:.3} to {b:.3} (the chuck holds the rest)"
        )));
    }
    Ok(())
}

fn finite_all(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite() && v.abs() <= 1.0e6)
}

fn hypot(x: f64, y: f64) -> f64 {
    det::sqrt(x * x + y * y)
}

fn minutes_of(path: &Toolpath) -> f64 {
    path.stats().cut_minutes
}

// ---------------------------------------------------------------------------------------------
// Face

/// The holes of a face drilling.
#[derive(Clone, Debug, PartialEq)]
pub struct FaceDrillParams {
    pub common: DrivenCommon,
    /// The hole centres `(x, y)` in the work coordinates of the face.
    pub holes: Vec<[f64; 2]>,
    /// Depth of the full diameter below the face (mm); the point goes deeper.
    pub depth: f64,
    /// Depth of one peck (mm); `None`: one stroke.
    pub peck: Option<f64>,
    /// Dwell at the bottom (seconds).
    pub dwell: f64,
}

/// The holes of a bolt circle: `count` holes on the circle of diameter `pcd` about `(cx, cy)`, the first at `start` degrees.
///
/// # Errors
/// A count of 0 or more than [`MOST_POINTS`], numbers that are not finite.
pub fn bolt_circle(count: usize, pcd: f64, start: f64, center: [f64; 2]) -> Result<Vec<[f64; 2]>> {
    if !(1..=MOST_POINTS).contains(&count) || !finite_all(&[pcd, start, center[0], center[1]]) || pcd < 0.0 {
        return invalid("a bolt circle needs a count from 1 to 10000 and a diameter of 0 or more");
    }
    Ok((0..count)
        .map(|i| {
            let a = (start + 360.0 * i as f64 / count as f64).to_radians();
            [center[0] + 0.5 * pcd * det::cos(a), center[1] + 0.5 * pcd * det::sin(a)]
        })
        .collect())
}

/// Plans drilling holes in the end face.
///
/// # Errors
/// A tool or a machine that cannot (see [`permit`]), holes outside the stock, a hole into the held end, numbers out of range.
pub fn plan_face_drill(base: &DrivenBase, p: &FaceDrillParams) -> Result<DrivenPlan> {
    check_stock(base)?;
    permit(base.tool, base.machine, 0.0)?;
    let (rpm, feed, plunge) = data(base.tool, &p.common)?;
    if !(p.depth > 0.0 && p.depth <= 1.0e4) || !p.dwell.is_finite() || p.dwell < 0.0 || p.peck.is_some_and(|k| !(k > 0.0 && k <= 1.0e4)) {
        return invalid("the depth and the peck must be above 0, the dwell 0 or more");
    }
    if p.holes.is_empty() || p.holes.len() > MOST_POINTS {
        return invalid("a face drilling needs 1 to 10000 holes");
    }
    let tr = base.tool.radius();
    let s = &base.stock;
    for h in &p.holes {
        if !finite_all(h) {
            return invalid("a hole position is not a finite number");
        }
        let r = hypot(h[0], h[1]);
        if r + tr > s.r1 + 1e-6 {
            return Err(CamError::Unsafe(format!(
                "the hole at X{:.3} Y{:.3} reaches beyond the stock's radius {:.3} mm (its centre is {r:.3} mm from the axis, the drill's radius {tr:.3} mm)",
                h[0], h[1], s.r1
            )));
        }
        if s.r0 > 0.0 && r - tr < s.r0 - 1e-6 {
            return Err(CamError::Unsafe(format!("the hole at X{:.3} Y{:.3} reaches into the stock's bore (radius {:.3} mm)", h[0], h[1], s.r0)));
        }
    }
    let (z_face, into) = face_of(base);
    let holes: Vec<DrillHole> = p.holes.iter().map(|h| DrillHole { x: h[0], y: h[1], top: 0.0, bottom: -p.depth, through: false }).collect();
    let cycle = if p.peck.is_some() {
        CycleKind::Peck
    } else if p.dwell > 0.0 {
        CycleKind::Dwell
    } else {
        CycleKind::Drill
    };
    let params = DrillParams {
        cycle,
        depth: DepthMode::FullDiameter,
        peck: p.peck.unwrap_or(0.0),
        chip_retract: 0.0,
        dwell: p.dwell,
        rpm,
        order: false,
        return_to_r: false,
        expanded: true,
    };
    let cut = Cut {
        heights: Heights { clearance: p.common.clearance, retract: p.common.retract, top: 0.0, bottom: -p.depth },
        feeds: Feeds { cut: feed, plunge },
        stepdown: p.depth,
        link: Default::default(),
    };
    let (local, _cycles) = crate::drill::drill(&holes, base.tool, &params, &cut)?;
    // The tip reaches below the full-diameter depth by its point: the lowest the plan goes.
    let lowest = local.moves.iter().filter_map(Move::target).map(|t| t.z).fold(0.0_f64, f64::min);
    let tip = z_face - into * lowest;
    check_free(base, z_face, tip, "the drill")?;
    let path = place(&local, z_face, into);
    let mut warnings = Vec::new();
    if let Some(w) = crate::drill::tool_warning(base.tool, cycle) {
        warnings.push(w.to_owned());
    }
    let minutes = minutes_of(&path);
    Ok(DrivenPlan {
        path,
        work: DrivenWork { mode: DrivenMode::Face, y_offset: 0.0, diameter: 2.0 * s.r1 },
        rpm,
        feed,
        warnings,
        minutes,
        holes: p.holes.len(),
    })
}

/// The shape a face milling works on, in the work coordinates of the face.
#[derive(Clone, Debug, PartialEq)]
pub enum FaceShape {
    Circle {
        center: [f64; 2],
        diameter: f64,
    },
    /// A rectangle turned by `angle` degrees about its centre.
    Rectangle {
        center: [f64; 2],
        width: f64,
        height: f64,
        angle: f64,
    },
    /// A closed polygon of straight edges.
    Polygon(Vec<[f64; 2]>),
}

impl FaceShape {
    fn region(&self) -> Result<Region2> {
        let v = |p: [f64; 2]| Vec2::new(p[0], p[1]);
        let outer = match self {
            FaceShape::Circle { center, diameter } => {
                if !(finite_all(center) && *diameter > 0.0 && *diameter <= 1.0e5) {
                    return invalid("the circle needs a centre and a diameter above 0");
                }
                Loop2::circle(v(*center), 0.5 * diameter)
            }
            FaceShape::Rectangle { center, width, height, angle } => {
                if !(finite_all(center) && finite_all(&[*angle]) && *width > 0.0 && *height > 0.0 && *width <= 1.0e5 && *height <= 1.0e5) {
                    return invalid("the rectangle needs a centre, a width and a height above 0");
                }
                let (c, s) = (det::cos(angle.to_radians()), det::sin(angle.to_radians()));
                let corner = |sx: f64, sy: f64| {
                    let (x, y) = (0.5 * width * sx, 0.5 * height * sy);
                    Vec2::new(center[0] + x * c - y * s, center[1] + x * s + y * c)
                };
                Loop2::polygon(&[corner(-1.0, -1.0), corner(1.0, -1.0), corner(1.0, 1.0), corner(-1.0, 1.0)])
            }
            FaceShape::Polygon(points) => {
                if points.len() < 3 || points.len() > MOST_POINTS || !points.iter().all(|p| finite_all(p)) {
                    return invalid("a polygon needs 3 to 10000 corners that are finite numbers");
                }
                Loop2::polygon(&points.iter().map(|p| v(*p)).collect::<Vec<_>>())
            }
        };
        Ok(Region2 { outer, holes: Vec::new() })
    }

    /// The farthest the shape reaches from the axis.
    fn reach(&self) -> f64 {
        match self {
            FaceShape::Circle { center, diameter } => hypot(center[0], center[1]) + 0.5 * diameter,
            FaceShape::Rectangle { center, width, height, .. } => hypot(center[0], center[1]) + 0.5 * hypot(*width, *height),
            FaceShape::Polygon(points) => points.iter().map(|p| hypot(p[0], p[1])).fold(0.0, f64::max),
        }
    }
}

/// A milling on the end face: a pocket or a contour of a shape.
#[derive(Clone, Debug, PartialEq)]
pub struct FaceMillParams {
    pub common: DrivenCommon,
    pub shape: FaceShape,
    /// Clear the whole shape (a pocket), else follow its edge.
    pub pocket: bool,
    /// Where the tool runs on the edge of the shape (not for a pocket, which is always inside).
    pub side: Side,
    /// Depth below the face (mm).
    pub depth: f64,
    /// Most depth of one pass (mm); `None`: all at once.
    pub stepdown: Option<f64>,
    /// Distance between the passes of a pocket (mm); `None`: 0.4 of the tool's diameter.
    pub stepover: Option<f64>,
    pub climb: bool,
    /// Material left on the wall (mm).
    pub allowance: f64,
    pub lead_in: Lead,
    pub lead_out: Lead,
    /// Feeds along the contour of the shape; empty: one feed.
    pub sections: Vec<Section>,
}

/// Whether a path (cuts and rapids: the control converts both) comes within `limit` of the axis.
fn crosses_axis(path: &Toolpath, limit: f64) -> Option<Vec3> {
    let mut at: Option<Vec3> = None;
    for m in &path.moves {
        let Some(to) = m.target() else { continue };
        if let (Some(a), true) = (at, matches!(m, Move::Feed { .. } | Move::Rapid { .. } | Move::Arc { .. })) {
            let (dx, dy) = (to.x - a.x, to.y - a.y);
            let l2 = dx * dx + dy * dy;
            if l2 > 1e-12 {
                let t = (-(a.x * dx + a.y * dy) / l2).clamp(0.0, 1.0);
                if hypot(a.x + t * dx, a.y + t * dy) < limit {
                    return Some(Vec3::new(a.x + t * dx, a.y + t * dy, to.z));
                }
            }
        }
        at = Some(to);
    }
    None
}

/// Plans milling a pocket or a contour in the end face.
///
/// # Errors
/// A tool or a machine that cannot, a shape beyond the stock, a path through the axis, a cut into the held end, numbers out of range.
pub fn plan_face_mill(base: &DrivenBase, p: &FaceMillParams) -> Result<DrivenPlan> {
    check_stock(base)?;
    permit(base.tool, base.machine, 0.0)?;
    let (rpm, feed, plunge) = data(base.tool, &p.common)?;
    if !(p.depth > 0.0 && p.depth <= 1.0e4)
        || !(p.allowance.is_finite() && p.allowance >= 0.0)
        || p.stepdown.is_some_and(|k| !(k > 0.0 && k <= 1.0e4))
        || p.stepover.is_some_and(|k| !(k > 0.0 && k <= 1.0e4))
    {
        return invalid("the depth, the stepdown and the stepover must be above 0, the allowance 0 or more");
    }
    let tr = base.tool.radius();
    let s = &base.stock;
    let reach = p.shape.reach();
    if (p.pocket || p.side == Side::Inside) && reach > s.r1 + 1e-6 {
        return Err(CamError::Unsafe(format!("the shape reaches {reach:.3} mm from the axis, beyond the stock's radius {:.3} mm", s.r1)));
    }
    let (z_face, into) = face_of(base);
    check_free(base, z_face, z_face - into * -p.depth, "the cut")?;
    let regions = [p.shape.region()?];
    let stepdown = p.stepdown.unwrap_or(p.depth);
    let cut = Cut {
        heights: Heights { clearance: p.common.clearance, retract: p.common.retract, top: 0.0, bottom: -p.depth },
        feeds: Feeds { cut: feed, plunge },
        stepdown,
        link: Default::default(),
    };
    let mut warnings = Vec::new();
    let local = if p.pocket {
        let params = PocketParams {
            stepover: p.stepover.unwrap_or(0.4 * base.tool.diameter).min(base.tool.diameter),
            climb: p.climb,
            stock_to_leave: p.allowance,
            stock_to_leave_axial: 0.0,
            tolerance: 0.01,
            ramp_angle: 0.0,
        };
        crate::ops::pocket(&regions, base.tool, &params, &cut)?
    } else {
        let params = ContourParams {
            side: p.side,
            climb: p.climb,
            stock_to_leave: p.allowance,
            stock_to_leave_axial: 0.0,
            tolerance: 0.01,
            ramp_angle: 0.0,
            options: ContourOptions { lead_in: p.lead_in, lead_out: p.lead_out, ..ContourOptions::default() },
        };
        let planned = crate::ops::contour_notes(&regions, base.tool, &params, &cut)?;
        warnings.extend(planned.warnings);
        planned.path
    };
    if local.moves.is_empty() {
        return invalid("the operation has no path: the tool may be too big for the shape");
    }
    if let Some(at) = crosses_axis(&local, 0.05) {
        return Err(CamError::Unsafe(format!(
            "the path crosses the spindle axis near X{:.3} Y{:.3}: the control's Cartesian-to-polar conversion cannot cross the centre (move the shape off the axis, or split it into two operations on either side)",
            at.x, at.y
        )));
    }
    let local = if p.sections.is_empty() || p.pocket {
        if !p.sections.is_empty() {
            warnings.push("sections set the feed along a contour: a pocket has none, they are not used".into());
        }
        local
    } else {
        let contour = crate::section_feed::ContourRef::from_regions(&regions, 0.01)?;
        let mut feeds: Vec<f64> = local
            .moves
            .iter()
            .filter_map(|m| match *m {
                Move::Feed { feed, .. } | Move::Arc { feed, .. } => Some(feed),
                _ => None,
            })
            .filter(|f| (f - plunge).abs() > 1e-6 || (plunge - feed).abs() < 1e-6)
            .collect();
        feeds.sort_by(f64::total_cmp);
        feeds.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        let (path, applied) = crate::section_feed::apply(&local, &contour, &p.sections, &feeds)?;
        for i in &applied.unused {
            warnings.push(format!("section {i} holds no cutting move: it changes nothing"));
        }
        path
    };
    let _ = tr;
    let path = place(&local, z_face, into);
    let minutes = minutes_of(&path);
    Ok(DrivenPlan { path, work: DrivenWork { mode: DrivenMode::Face, y_offset: 0.0, diameter: 2.0 * s.r1 }, rpm, feed, warnings, minutes, holes: 0 })
}

// ---------------------------------------------------------------------------------------------
// Lateral

/// The surface radius at the tool's line for a Y offset: where the line `y = y_offset` meets the stock's cylinder.
fn surface_x(r: f64, y_offset: f64) -> Result<f64> {
    if !y_offset.is_finite() || y_offset.abs() >= r {
        return invalid(format!("the Y offset {y_offset} mm must be less than the stock's radius {r:.3} mm"));
    }
    Ok(det::sqrt(r * r - y_offset * y_offset))
}

/// Holes drilled along a radius.
#[derive(Clone, Debug, PartialEq)]
pub struct LateralDrillParams {
    pub common: DrivenCommon,
    /// Where `(z, c)`: the position along the axis and the C angle (degrees) of each hole.
    pub holes: Vec<[f64; 2]>,
    /// Depth below the surface along the tool (mm); the point goes deeper.
    pub depth: f64,
    pub peck: Option<f64>,
    pub dwell: f64,
    /// The tool's line is this far off the axis along Y (mm); needs a Y axis.
    pub y_offset: f64,
}

/// Plans drilling radial holes in the cylinder.
///
/// # Errors
/// A tool or a machine that cannot, a hole in the held stretch, one deeper than the axis, numbers out of range.
pub fn plan_lateral_drill(base: &DrivenBase, p: &LateralDrillParams) -> Result<DrivenPlan> {
    check_stock(base)?;
    permit(base.tool, base.machine, p.y_offset)?;
    let (rpm, feed, plunge) = data(base.tool, &p.common)?;
    if !(p.depth > 0.0 && p.depth <= 1.0e4) || !p.dwell.is_finite() || p.dwell < 0.0 || p.peck.is_some_and(|k| !(k > 0.0 && k <= 1.0e4)) {
        return invalid("the depth and the peck must be above 0, the dwell 0 or more");
    }
    if p.holes.is_empty() || p.holes.len() > MOST_POINTS || !p.holes.iter().all(|h| finite_all(h) && h[1].abs() <= 3600.0) {
        return invalid("a lateral drilling needs 1 to 10000 holes with a Z and a C angle (within ±3600 degrees)");
    }
    let s = &base.stock;
    let tr = base.tool.radius();
    let x_surf = surface_x(s.r1, p.y_offset)?;
    // How deep the tip goes along the tool's line: not beyond the axis plane through the line (a through hole of a solid bar is refused).
    let cycle = if p.peck.is_some() {
        CycleKind::Peck
    } else if p.dwell > 0.0 {
        CycleKind::Dwell
    } else {
        CycleKind::Drill
    };
    let params = DrillParams {
        cycle,
        depth: DepthMode::FullDiameter,
        peck: p.peck.unwrap_or(0.0),
        chip_retract: 0.0,
        dwell: p.dwell,
        rpm,
        order: false,
        return_to_r: false,
        expanded: true,
    };
    let cut = Cut {
        heights: Heights { clearance: p.common.clearance, retract: p.common.retract, top: 0.0, bottom: -p.depth },
        feeds: Feeds { cut: feed, plunge },
        stepdown: p.depth,
        link: Default::default(),
    };
    let mut moves: Vec<Move> = Vec::new();
    for h in &p.holes {
        check_free(base, h[0] - tr, h[0] + tr, &format!("the hole at Z{:.3}", h[0]))?;
        let hole = [DrillHole { x: 0.0, y: 0.0, top: 0.0, bottom: -p.depth, through: false }];
        let (local, _) = crate::drill::drill(&hole, base.tool, &params, &cut)?;
        let lowest = local.moves.iter().filter_map(Move::target).map(|t| t.z).fold(0.0_f64, f64::min);
        if x_surf + lowest < 0.0 {
            return Err(CamError::Unsafe(format!(
                "the hole at Z{:.3} reaches {:.3} mm deep with its point, past the axis ({x_surf:.3} mm below the surface)",
                h[0], -lowest
            )));
        }
        if s.r0 > 0.0 && x_surf + lowest < s.r0 {
            return Err(CamError::Unsafe(format!("the hole at Z{:.3} breaks into the stock's bore (radius {:.3} mm)", h[0], s.r0)));
        }
        for m in &local.moves {
            let map = |to: Vec3| Vec3::new(x_surf + to.z, h[1], h[0]);
            moves.push(match *m {
                Move::Rapid { to } => Move::Rapid { to: map(to) },
                Move::Feed { to, feed } => Move::Feed { to: map(to), feed },
                other => other,
            });
        }
    }
    let path = Toolpath { moves };
    let mut warnings = Vec::new();
    if let Some(w) = crate::drill::tool_warning(base.tool, cycle) {
        warnings.push(w.to_owned());
    }
    let minutes = minutes_of(&path);
    Ok(DrivenPlan {
        path,
        work: DrivenWork { mode: DrivenMode::Lateral, y_offset: p.y_offset, diameter: 2.0 * s.r1 },
        rpm,
        feed,
        warnings,
        minutes,
        holes: p.holes.len(),
    })
}

/// A groove or contour milled on the unrolled cylinder.
#[derive(Clone, Debug, PartialEq)]
pub struct LateralMillParams {
    pub common: DrivenCommon,
    /// The tool's centre line on the unrolled surface as `(z, c)` points: the position along the axis and the C angle in degrees. Straight
    /// between the points (the control interpolates C and Z at once), so the points must be close enough where the line is to follow a curve.
    pub points: Vec<[f64; 2]>,
    /// Depth below the surface (mm), along the tool.
    pub depth: f64,
    pub stepdown: Option<f64>,
    pub y_offset: f64,
}

/// Plans milling a groove or a contour in the cylinder, level by level, the direction turned at every level.
///
/// # Errors
/// A tool or a machine that cannot, a groove in the held stretch, a cut past the axis, numbers out of range.
pub fn plan_lateral_mill(base: &DrivenBase, p: &LateralMillParams) -> Result<DrivenPlan> {
    check_stock(base)?;
    permit(base.tool, base.machine, p.y_offset)?;
    let (rpm, feed, plunge) = data(base.tool, &p.common)?;
    if !(p.depth > 0.0 && p.depth <= 1.0e4) || p.stepdown.is_some_and(|k| !(k > 0.0 && k <= 1.0e4)) {
        return invalid("the depth and the stepdown must be above 0");
    }
    if p.points.len() < 2 || p.points.len() > MOST_POINTS || !p.points.iter().all(|h| finite_all(h) && h[1].abs() <= 3600.0) {
        return invalid("a lateral milling needs 2 to 10000 points with a Z and a C angle (within ±3600 degrees)");
    }
    let s = &base.stock;
    let tr = base.tool.radius();
    let x_surf = surface_x(s.r1, p.y_offset)?;
    let x_bottom = x_surf - p.depth;
    if x_bottom < 0.0 {
        return Err(CamError::Unsafe(format!("the cut is {:.3} mm deep, past the axis ({x_surf:.3} mm below the surface)", p.depth)));
    }
    if s.r0 > 0.0 && x_bottom < s.r0 {
        return Err(CamError::Unsafe(format!("the cut breaks into the stock's bore (radius {:.3} mm)", s.r0)));
    }
    let (zmin, zmax) = p.points.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, q| (a.0.min(q[0]), a.1.max(q[0])));
    check_free(base, zmin - tr, zmax + tr, "the tool")?;
    let step = p.stepdown.unwrap_or(p.depth);
    let levels = ((p.depth / step) - 1e-9).ceil().max(1.0) as usize;
    let (x_clear, x_ret) = (x_surf + p.common.clearance, x_surf + p.common.retract);
    let at = |x: f64, q: [f64; 2]| Vec3::new(x, q[1], q[0]);
    let mut moves = vec![Move::Rapid { to: at(x_clear, p.points[0]) }, Move::Rapid { to: at(x_ret, p.points[0]) }];
    for k in 1..=levels {
        let x = (x_surf - p.depth * k as f64 / levels as f64).max(x_bottom);
        let forward = k % 2 == 1;
        let order: Vec<[f64; 2]> = if forward { p.points.clone() } else { p.points.iter().rev().copied().collect() };
        moves.push(Move::Feed { to: at(x, order[0]), feed: plunge });
        for q in &order[1..] {
            moves.push(Move::Feed { to: at(x, *q), feed });
        }
        if k < levels {
            // The next level starts where this one ends: down on the spot.
            continue;
        }
        let last = order[order.len() - 1];
        moves.push(Move::Rapid { to: at(x_ret, last) });
        moves.push(Move::Rapid { to: at(x_clear, last) });
    }
    let path = Toolpath { moves };
    let minutes = minutes_of(&path);
    Ok(DrivenPlan {
        path,
        work: DrivenWork { mode: DrivenMode::Lateral, y_offset: p.y_offset, diameter: 2.0 * s.r1 },
        rpm,
        feed,
        warnings: Vec::new(),
        minutes,
        holes: 0,
    })
}
