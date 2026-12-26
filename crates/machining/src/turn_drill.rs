//! Drilling along the turning axis on a lathe: a drill, a spot (centre) drill or a deep-hole drill in
//! the turret goes along `X = 0` into the front face of the stock, at one fixed spindle speed, with the
//! feed in mm per revolution.
//!
//! The strokes are single moves, not a canned cycle (a post may write a cycle from them later): a
//! centre drill or a drill in one stroke, a deep-hole drill in pecks. After each peck the tool either
//! backs off by `chip_retract` to break the chip (a chip-breaking peck), or, with no `chip_retract`,
//! goes all the way out to the start (a full-retract peck, which clears chips from a deep hole).
//!
//! The drill goes towards the chuck: with the chuck at the greater Z that is the greater Z (the plane's
//! x runs towards the chuck, as in the other turning operations).

use crate::drill::tip_length;
use crate::tool::ToolKind;
use crate::turn_pen::{Base, Pen, Spin, note, plan_of};
use crate::turn_plan::TurnPlan;
use crate::turn_tool::TurnCutting;
use crate::{Result, invalid};

/// What a drill kind does.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DrillKind {
    /// A short spot or centre drilling, one stroke with a short dwell.
    Centre,
    /// One stroke.
    #[default]
    Drill,
    /// Pecks.
    Deep,
}

#[derive(Clone, Debug)]
pub struct DrillParams {
    pub kind: DrillKind,
    /// Depth of the full diameter below the start face (mm); the point goes deeper by its own length.
    pub depth: f64,
    /// Z of the face the hole starts in; `None`: the front of the stock.
    pub z: Option<f64>,
    /// Depth of a peck (`Deep`; `None`: one diameter).
    pub peck: Option<f64>,
    /// Back-off of a chip-breaking peck; `None`: a full retract.
    pub chip_retract: Option<f64>,
    /// Dwell at the bottom (seconds).
    pub dwell: Option<f64>,
    pub feed: Option<f64>,
    /// Cutting speed (m/min) from which the spindle speed follows; `None`: the tool's.
    pub speed: Option<f64>,
    pub clearance: f64,
}

impl DrillParams {
    pub fn new(depth: f64) -> DrillParams {
        DrillParams { kind: DrillKind::Drill, depth, z: None, peck: None, chip_retract: None, dwell: None, feed: None, speed: None, clearance: 2.0 }
    }
}

#[derive(Clone, Debug)]
pub struct DrillRequest<'a> {
    pub base: Base<'a>,
    pub params: DrillParams,
}

/// The spindle speed (rev/min) and the feed (mm/rev) a drill runs at.
fn drill_data(base: &Base, p: &DrillParams) -> Result<(f64, f64, Vec<String>)> {
    let tool = base.tool;
    let mut notes = Vec::new();
    let preset = base.material.and_then(|m| tool.preset_for(m, false)).and_then(|i| tool.presets.get(i));
    let d = tool.diameter;
    let speed = p.speed.or_else(|| preset.and_then(|q| q.cutting_speed)).or(tool.cutting_speed);
    let mut rpm = match (speed, preset.and_then(|q| q.spindle_rpm).or(tool.spindle_rpm)) {
        (Some(v), _) => 1000.0 * v / (std::f64::consts::PI * d),
        (None, Some(n)) => n,
        (None, None) => return invalid(format!("tool {} has no cutting speed or spindle speed: enter one, or give `speed`", tool.number)),
    };
    if !(rpm > 0.0 && rpm.is_finite()) {
        return invalid("the cutting speed must be above 0");
    }
    if let Some(max) = base.machine.and_then(|m| m.max_spindle_rpm)
        && rpm > max
    {
        notes.push(format!("the spindle speed {rpm:.0} rev/min is limited to the machine's {max:.0}"));
        rpm = max;
    }
    let per_tooth = preset.and_then(|q| q.feed_per_tooth).or(tool.feed_per_tooth);
    let feed = match (p.feed, per_tooth, preset.and_then(|q| q.feed).or(tool.feed)) {
        (Some(f), _, _) => f,
        (None, Some(fz), _) => fz * f64::from(tool.flutes.max(1)),
        (None, None, Some(fm)) => fm / rpm,
        (None, None, None) => return invalid(format!("tool {} has no feed: enter a feed per tooth or a feed, or give `feed`", tool.number)),
    };
    if !(feed > 0.0 && feed.is_finite()) {
        return invalid("the feed per revolution must be above 0");
    }
    Ok((rpm, feed, notes))
}

/// Plans a hole drilled along the axis.
///
/// # Errors
/// A tool that is no drill, hollow stock, a hole that would reach into the held end, numbers that are not allowed.
pub fn plan_drill(req: &DrillRequest) -> Result<TurnPlan> {
    let p = &req.params;
    let base = &req.base;
    let tool = base.tool;
    if !matches!(tool.kind, ToolKind::Drill | ToolKind::SpotDrill) {
        return invalid(format!("tool {} is a {}: drilling needs a drill or a centre drill", tool.number, tool.kind.label()));
    }
    if !(p.depth > 0.0 && p.depth.is_finite() && p.depth <= 1.0e4)
        || !(p.clearance >= 0.0 && p.clearance <= 1.0e4)
        || [p.peck, p.chip_retract, p.dwell].iter().flatten().any(|v| !v.is_finite() || *v < 0.0 || *v > 1.0e4)
    {
        return invalid("the depth must be above 0, the clearance, peck, chip retract and dwell 0 or more");
    }
    if !base.stock.is_valid() {
        return invalid("the stock is not valid");
    }
    if base.stock.r0 > 0.0 {
        return invalid("drilling along the axis needs solid stock: the stock has a hole already (bore it instead)");
    }
    if !(tool.diameter > 0.0 && tool.diameter <= 2.0 * base.stock.r1 + 1e-9) {
        return invalid("the drill is wider than the stock");
    }
    let (rpm, feed, mut warnings) = drill_data(base, p)?;
    let cz = if base.chuck_at_max_z { 1.0 } else { -1.0 };
    let (sx, win) = base.x_ranges(cz);
    // x of the start face and of the front of the stock.
    let x0 = p.z.map_or(sx.0, |z| cz * z);
    if !(x0 >= sx.0 - 1e-9 && x0 <= sx.1) {
        return invalid("the hole starts outside the stock");
    }
    let tip = tip_length(tool);
    let travel = p.depth + tip;
    if x0 + travel > win.1 + 1e-9 {
        return Err(crate::CamError::Unsafe(format!(
            "the hole, {:.2} mm deep with its {:.2} mm point, would reach into the held end (or beyond the end) of the stock",
            p.depth, tip
        )));
    }
    if base.free_z.is_none() {
        note(&mut warnings, "the setup has no workholding: the hole's end is not checked against the chuck");
    }
    let cut = TurnCutting {
        speed: std::f64::consts::PI * tool.diameter * rpm / 1000.0,
        feed,
        feed_limit: None,
        css: false,
        rpm_limit: Some(rpm),
        notes: Vec::new(),
    };
    let z = |x: f64| cz * x;
    let r_safe = base.stock.r1 + p.clearance;
    let x_in = x0 - p.clearance;
    let mut pen = Pen::new(&cut, Spin::Fixed(rpm));
    pen.rapid(r_safe, z(x_in));
    pen.rapid(0.0, z(x_in));
    let mut levels = Vec::new();
    match p.kind {
        DrillKind::Centre | DrillKind::Drill => {
            pen.feed(0.0, z(x0 + travel), feed);
            levels.push(travel);
        }
        DrillKind::Deep => {
            let peck = p.peck.unwrap_or(tool.diameter).max(0.1).min(travel);
            let mut depth = 0.0;
            // The first peck starts at the face; the tool comes down at feed from just above it.
            pen.rapid(0.0, z(x0 - 0.5_f64.min(p.clearance)));
            while depth < travel - 1e-9 {
                let next = (depth + peck).min(travel);
                pen.feed(0.0, z(x0 + next), feed);
                levels.push(next);
                if next >= travel - 1e-9 {
                    break;
                }
                match p.chip_retract {
                    Some(c) if c > 0.0 => {
                        pen.rapid(0.0, z(x0 + next - c));
                        pen.rapid(0.0, z(x0 + next - 0.2));
                    }
                    _ => {
                        pen.rapid(0.0, z(x_in));
                        pen.rapid(0.0, z(x0 + next - 0.5));
                    }
                }
                depth = next;
            }
        }
    }
    let dwell = p.dwell.unwrap_or(if p.kind == DrillKind::Centre { 0.5 } else { 0.0 });
    pen.dwell(dwell);
    pen.rapid(0.0, z(x_in));
    pen.rapid(r_safe, z(x_in));
    note(&mut warnings, format!("spindle speed {rpm:.0} rev/min (fixed), feed {feed:.3} mm/rev, point {tip:.2} mm"));
    let runs = levels.len().max(1);
    Ok(plan_of(pen, cut, warnings, p.depth, levels, runs, travel))
}
