//! Drilling, tapping and boring: one canned cycle per hole, ordered nearest first. The toolpath
//! holds the plain moves of every cycle and [`Cycle`] marks which moves belong to which hole, so
//! a post that knows canned cycles writes those and any other writes the plain moves.

use cad_values::Vec3;

use crate::check::verify;
use crate::cycle::{Cycle, CycleKind, expand};
use crate::params::{Cut, DepthMode, DrillHole, DrillParams, Heights};
use crate::path::{Move, Toolpath};
use crate::tool::{Tool, ToolKind};
use crate::{Result, invalid};
use cad_geom::det::DetMath;

/// Most holes in one operation.
const MAX_HOLES: usize = 100_000;

/// Whether `tool` can run `cycle`, and what is wrong when it cannot.
pub fn check_tool(tool: &Tool, cycle: CycleKind) -> Result<()> {
    match (tool.kind, cycle) {
        (ToolKind::Tap, CycleKind::Tap) => {
            if tool.pitch.is_none() {
                return invalid("a tap needs a thread pitch");
            }
            Ok(())
        }
        (ToolKind::Tap, _) => invalid("a tap can only run the tapping cycle"),
        (_, CycleKind::Tap) => invalid("the tapping cycle needs a tap"),
        (ToolKind::Drill, _) => Ok(()),
        (ToolKind::SpotDrill | ToolKind::ChamferMill, CycleKind::Drill | CycleKind::Dwell) => Ok(()),
        (ToolKind::SpotDrill | ToolKind::ChamferMill, _) => invalid(format!("a {} can only run the drill and dwell cycles", tool.kind.label())),
        (ToolKind::FlatEndmill | ToolKind::BullEndmill | ToolKind::BallEndmill, CycleKind::Drill | CycleKind::Dwell | CycleKind::Bore) => Ok(()),
        (ToolKind::FlatEndmill | ToolKind::BullEndmill | ToolKind::BallEndmill, _) => {
            invalid("an end mill can only run the drill, dwell and bore cycles: it does not clear chips from a deep hole")
        }
        (ToolKind::FaceMill, _) => invalid("a face mill cannot drill"),
        (ToolKind::ThreadMill, _) => invalid("a thread mill cannot drill"),
        (ToolKind::Probe, _) => invalid("a touch probe cannot drill: it measures only"),
        (ToolKind::TurningTool | ToolKind::GroovingTool | ToolKind::PartingTool | ToolKind::ThreadTurningTool, _) => {
            invalid("a turning tool cannot drill: use a drill in the spindle")
        }
    }
}

/// A warning about a legal but doubtful tool for the cycle (`None`: fine).
pub fn tool_warning(tool: &Tool, cycle: CycleKind) -> Option<&'static str> {
    match tool.kind {
        ToolKind::FlatEndmill | ToolKind::BullEndmill | ToolKind::BallEndmill => {
            Some("an end mill is no drill: it has no centring point, so the hole may wander; spot it first")
        }
        ToolKind::ChamferMill | ToolKind::SpotDrill if cycle == CycleKind::Drill || cycle == CycleKind::Dwell => None,
        _ => None,
    }
}

/// Axial length of the tool's point (mm): the cone that does not cut the full diameter.
pub fn tip_length(tool: &Tool) -> f64 {
    let angle = match tool.kind {
        ToolKind::Drill => tool.tip_angle.unwrap_or(118.0),
        ToolKind::SpotDrill => tool.tip_angle.unwrap_or(90.0),
        ToolKind::ChamferMill => tool.tip_angle.unwrap_or(90.0),
        _ => return 0.0,
    };
    let flat = if tool.kind == ToolKind::ChamferMill { tool.tip_diameter.unwrap_or(0.0) } else { 0.0 };
    ((tool.diameter - flat) * 0.5 / (angle.to_radians() * 0.5).det_tan()).max(0.0)
}

/// Z the tool tip goes to in `hole`.
pub fn hole_depth(hole: &DrillHole, tool: &Tool, mode: DepthMode) -> f64 {
    let tip = tip_length(tool);
    match mode {
        DepthMode::Bottom => hole.bottom,
        DepthMode::FullDiameter => hole.bottom - tip,
        DepthMode::Through { breakthrough } => hole.bottom - tip - if hole.through { breakthrough.max(0.0) } else { 0.0 },
        DepthMode::Depth { depth } => hole.top - depth,
    }
}

/// The holes in the order they are drilled: nearest first, starting at the setup's zero.
fn nearest_first(holes: &[DrillHole]) -> Vec<DrillHole> {
    let mut left: Vec<DrillHole> = holes.to_vec();
    let mut out = Vec::with_capacity(left.len());
    let (mut x, mut y) = (0.0_f64, 0.0_f64);
    while !left.is_empty() {
        let mut best = 0;
        let mut best_d = f64::INFINITY;
        for (i, h) in left.iter().enumerate() {
            let d = (h.x - x).det_hypot(h.y - y);
            if d < best_d - 1e-9 {
                best = i;
                best_d = d;
            }
        }
        let h = left.remove(best);
        (x, y) = (h.x, h.y);
        out.push(h);
    }
    out
}

/// The drilling path through `holes`: a rapid to the first hole at the clearance level, then one
/// cycle per hole. Heights: the clearance level, and the R plane as `retract - top` above each
/// hole's own top. Returns the toolpath and its cycles.
pub fn drill(holes: &[DrillHole], tool: &Tool, params: &DrillParams, cut: &Cut) -> Result<(Toolpath, Vec<Cycle>)> {
    tool.validate()?;
    check_tool(tool, params.cycle)?;
    cut.heights.validate()?;
    cut.feeds.validate()?;
    if holes.is_empty() {
        return invalid("the operation has no holes");
    }
    if holes.len() > MAX_HOLES {
        return Err(crate::CamError::TooLarge(format!("more than {MAX_HOLES} holes")));
    }
    let finite = |v: f64| v.is_finite() && v.abs() <= 1.0e6;
    if holes.iter().any(|h| ![h.x, h.y, h.top, h.bottom].into_iter().all(finite)) {
        return invalid("a hole has a coordinate that is not a finite number");
    }
    let pecking = matches!(params.cycle, CycleKind::Peck | CycleKind::ChipBreak);
    if pecking && !(params.peck > 0.0 && params.peck.is_finite()) {
        return invalid("the peck depth must be above 0");
    }
    if !(params.chip_retract >= 0.0 && params.chip_retract.is_finite()) || !(params.dwell >= 0.0 && params.dwell.is_finite()) {
        return invalid("the chip-break lift and the dwell must be 0 or more");
    }
    let tapping = params.cycle == CycleKind::Tap;
    let pitch = tool.pitch.filter(|_| tapping);
    let feed = match pitch {
        Some(p) => {
            if !(params.rpm > 0.0 && params.rpm.is_finite()) {
                return invalid("tapping needs the spindle speed");
            }
            p * params.rpm
        }
        None => cut.feeds.cut,
    };
    if !(feed > 0.0 && feed <= 1.0e6) {
        return invalid("the feed must be above 0");
    }
    if let DepthMode::Through { breakthrough } = params.depth
        && !(0.0..=1.0e3).contains(&breakthrough)
    {
        return invalid("the breakthrough must be between 0 and 1000 mm");
    }
    if let DepthMode::Depth { depth } = params.depth
        && !(depth > 0.0 && depth <= 1.0e6)
    {
        return invalid("the depth must be above 0");
    }
    let mut list: Vec<DrillHole> = Vec::with_capacity(holes.len());
    for h in holes {
        if !list.iter().any(|o| (o.x - h.x).abs() < 1e-6 && (o.y - h.y).abs() < 1e-6 && (o.top - h.top).abs() < 1e-6) {
            list.push(*h);
        }
    }
    let list = if params.order { nearest_first(&list) } else { list };
    let rise = cut.heights.retract - cut.heights.top;
    let mut cycles: Vec<Cycle> = Vec::with_capacity(list.len());
    let mut moves: Vec<Move> = Vec::new();
    let mut lowest = f64::INFINITY;
    let mut clearance = cut.heights.clearance;
    for (i, h) in list.iter().enumerate() {
        let z = hole_depth(h, tool, params.depth);
        let r = h.top + rise;
        if !(z < r) || !finite(z) {
            return invalid(format!("hole {} at X{:.3} Y{:.3} has no depth to drill", i + 1, h.x, h.y));
        }
        clearance = clearance.max(r);
        lowest = lowest.min(z);
        cycles.push(Cycle {
            kind: params.cycle,
            x: h.x,
            y: h.y,
            clearance: 0.0,
            retract: r,
            top: h.top,
            bottom: z,
            peck: if pecking { params.peck } else { 0.0 },
            chip_retract: params.chip_retract,
            dwell: if matches!(params.cycle, CycleKind::Dwell) || tapping { params.dwell } else { 0.0 },
            feed,
            pitch,
            return_to_r: params.return_to_r,
            first_move: 0,
            move_count: 0,
            expanded: params.expanded,
        });
    }
    let mut pos: Option<Vec3> = None;
    for c in &mut cycles {
        c.clearance = clearance;
    }
    if let Some(first) = cycles.first() {
        let to = Vec3::new(first.x, first.y, clearance);
        moves.push(Move::Rapid { to });
        pos = Some(to);
    }
    for c in &mut cycles {
        let part = expand(c, pos);
        c.first_move = moves.len();
        c.move_count = part.len();
        if let Some(p) = part.iter().rev().find_map(Move::target) {
            pos = Some(p);
        }
        moves.extend(part);
    }
    let path = Toolpath { moves };
    // Each hole's R plane may sit below the shared retract level (holes lower than the highest):
    // the checks run with the lowest R plane as the retract height.
    let low_r = cycles.iter().map(|c| c.retract).fold(f64::INFINITY, f64::min);
    verify(&path, &Heights { clearance, retract: low_r, top: lowest, bottom: lowest })?;
    Ok((path, cycles))
}
