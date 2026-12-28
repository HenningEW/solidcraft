//! Thread turning, on the outside or in a bore.
//!
//! Every pass is one straight [`Move::Thread`] with the lead (pitch times starts) in mm per revolution,
//! at one fixed spindle speed (a thread is never cut at constant surface speed). The tool comes in
//! radially (or along the flank) at the start of each pass, which begins `run_in` before the thread
//! and ends `run_out` after it, and goes out at the end.
//!
//! * **Depth** of the thread: from the profile of the tool (ISO metric and unified: `0.6134 P` outside,
//!   `0.5413 P` in a bore, those of [`crate::thread::minor_external`] and
//!   [`crate::thread::minor_internal`]; Whitworth `0.6403 P`); other profiles need `depth`.
//! * **Passes**: the depth after pass `i` of `n` is `depth * sqrt(i / n)` (degressive: the chip area
//!   stays about the same); `n` is given, or `ceil(3 + 3 P)` between 4 and 16 (a rule of thumb).
//!   Then the spring passes repeat the full depth.
//! * **Infeed** `flank`: every pass starts displaced along Z by `(depth - depth_i) * tan(a)` against
//!   the direction of travel, `a` being half the flank angle less a reserve, so one flank cuts; the
//!   last pass stands at the thread's place. `radial` goes straight in.
//! * **Starts**: start `k` of a multi-start thread is displaced by `k * pitch` towards the front.
//!
//! The thread is cut towards the chuck from `z` over `length`; the first pass begins `run_in` earlier.

use crate::thread::{iso_coarse_pitch, minor_external, minor_internal};
use crate::tool::ToolKind;
use crate::turn_geom::{Frame, PartPlane, signed_dist};
use crate::turn_pen::{Base, Pen, Spin, edge_tool, note, plan_of};
use crate::turn_plan::TurnPlan;
use crate::turn_profile::ProfileSeg;
use crate::turn_tool::{TurnCutting, TurnSide};
use crate::turning::ThreadProfile;
use crate::{Result, invalid};

/// How the thread tool is fed in.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Infeed {
    Radial,
    #[default]
    Flank,
}

#[derive(Clone, Debug)]
pub struct ThreadParams {
    pub side: TurnSide,
    /// The nominal (major) diameter (mm).
    pub diameter: f64,
    /// The pitch (mm); `None`: the tool's, else the ISO coarse pitch of the diameter.
    pub pitch: Option<f64>,
    /// Z where the thread begins at full depth, and its length towards the chuck; `None`: the front of the stock.
    pub z: Option<f64>,
    pub length: f64,
    pub starts: u32,
    pub depth: Option<f64>,
    pub infeed: Infeed,
    /// Radians less than half the flank angle that the flank infeed takes (default 1 degree).
    pub flank_reserve: f64,
    pub passes: u32,
    pub spring_passes: u32,
    pub run_in: Option<f64>,
    pub run_out: Option<f64>,
    /// Spindle speed (rev/min); `None`: from the tool's cutting speed.
    pub rpm: Option<f64>,
    pub clearance: f64,
}

impl ThreadParams {
    pub fn new(side: TurnSide, diameter: f64, length: f64) -> ThreadParams {
        ThreadParams {
            side,
            diameter,
            pitch: None,
            z: None,
            length,
            starts: 1,
            depth: None,
            infeed: Infeed::Flank,
            flank_reserve: 1.0_f64.to_radians(),
            passes: 0,
            spring_passes: 1,
            run_in: None,
            run_out: None,
            rpm: None,
            clearance: 2.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct ThreadRequest<'a> {
    /// The part's profile, to keep the run-out off a shoulder; `None`: not checked.
    pub part: Option<&'a [Vec<ProfileSeg>]>,
    pub base: Base<'a>,
    pub params: ThreadParams,
}

/// The depth after each of `n` passes: `depth * sqrt(i / n)`.
pub fn pass_depths(depth: f64, n: u32) -> Vec<f64> {
    (1..=n).map(|i| depth * cad_geom::det::sqrt(f64::from(i) / f64::from(n.max(1)))).collect()
}

/// The depth of an ISO or unified thread of `pitch` (mm), outside or in a bore.
pub fn iso_depth(pitch: f64, internal: bool) -> f64 {
    if internal { 0.5 * (pitch * 1.082_532) } else { 0.5 * (pitch * 1.226_869) }
}

/// Plans a thread.
///
/// # Errors
/// A tool that is no thread tool, a side the tool cannot work, a pitch or depth that is not known, a
/// thread that would run into the held end or the shoulder behind it.
pub fn plan_thread(req: &ThreadRequest) -> Result<TurnPlan> {
    let p = &req.params;
    let base = &req.base;
    let tool = base.tool;
    let et = edge_tool(tool, &[ToolKind::ThreadTurningTool], "thread turning", false)?;
    let internal = p.side == TurnSide::Inside;
    if internal != et.internal {
        return invalid(format!(
            "tool {} is {}: {}",
            tool.number,
            if et.internal { "an internal thread tool (boring bar)" } else { "an external thread tool" },
            if internal { "set the holder to `internal`" } else { "it does not cut an outside thread" }
        ));
    }
    if !(p.diameter > 0.0 && p.diameter <= 1.0e4)
        || !(p.length > 0.0 && p.length <= 1.0e4)
        || !(p.clearance >= 0.0 && p.clearance <= 1.0e4)
        || p.starts > 8
        || p.passes > 200
        || p.spring_passes > 20
        || !(p.flank_reserve >= 0.0 && p.flank_reserve < 1.0)
        || [p.pitch, p.depth, p.run_in, p.run_out, p.rpm].iter().flatten().any(|v| !v.is_finite() || *v < 0.0 || *v > 1.0e5)
    {
        return invalid(
            "the diameter and the length must be above 0; the starts at most 8, the passes at most 200 and the spring passes at most 20; the other numbers 0 or more",
        );
    }
    if !base.stock.is_valid() {
        return invalid("the stock is not valid");
    }
    let profile = tool.turning.as_ref().and_then(|t| t.thread_profile).unwrap_or(ThreadProfile::IsoMetric);
    let Some(flank) = profile.angle() else {
        return invalid(format!("tool {}: the thread profile has no single flank angle: this infeed is not worked out for it", tool.number));
    };
    let mut warnings: Vec<String> = Vec::new();
    let pitch = match p.pitch.filter(|v| *v > 0.0).or(tool.pitch).or_else(|| iso_coarse_pitch(p.diameter)) {
        Some(v) if v > 0.0 => v,
        _ => return invalid("the pitch is unknown: give `pitch` (the diameter is no standard metric size and the tool has no pitch)"),
    };
    if let Some(tp) = tool.pitch
        && p.pitch.is_some_and(|v| (v - tp).abs() > 1e-6)
    {
        note(&mut warnings, format!("the tool's pitch is {tp} mm, the thread's {pitch} mm: check the insert"));
    }
    let depth = match p.depth.filter(|v| *v > 0.0) {
        Some(v) => v,
        None => match profile {
            ThreadProfile::IsoMetric | ThreadProfile::Unified => iso_depth(pitch, internal),
            ThreadProfile::Whitworth => 0.640_327 * pitch,
            _ => return invalid("the depth of this thread profile is not worked out: give `depth`"),
        },
    };
    if depth >= 0.5 * p.diameter {
        return invalid("the thread is deeper than its radius");
    }
    let starts = p.starts.max(1);
    let lead = pitch * f64::from(starts);
    // The spindle speed: fixed, limited by the machine's top speed and by its top feed.
    let mut rpm = match (p.rpm.filter(|v| *v > 0.0), tool.cutting_speed.or(tool.spindle_rpm.map(|n| n * std::f64::consts::PI * p.diameter / 1000.0)))
    {
        (Some(n), _) => n,
        (None, Some(v)) => 1000.0 * v / (std::f64::consts::PI * p.diameter),
        (None, None) => return invalid(format!("tool {} has no cutting speed: enter one, or give `rpm`", tool.number)),
    };
    if let Some(max) = base.machine.and_then(|m| m.max_spindle_rpm)
        && rpm > max
    {
        note(&mut warnings, format!("the spindle speed {rpm:.0} rev/min is limited to the machine's {max:.0}"));
        rpm = max;
    }
    if let Some(max_feed) = base.machine.and_then(|m| m.max_feed)
        && rpm * lead > max_feed + 1e-9
    {
        let slower = max_feed / lead;
        note(
            &mut warnings,
            format!(
                "{rpm:.0} rev/min with a lead of {lead} mm is {:.0} mm/min, above the machine's {max_feed:.0}: the spindle speed is lowered to {slower:.0} rev/min",
                rpm * lead
            ),
        );
        rpm = slower;
    }
    if base.machine.is_some_and(|m| m.lathe.constant_surface_speed) {
        note(&mut warnings, "the machine cuts at constant surface speed; the thread is cut at one fixed spindle speed");
    }
    let n = if p.passes > 0 { p.passes } else { (3.0 + 3.0 * pitch).ceil().clamp(4.0, 16.0) as u32 };
    let depths = pass_depths(depth, n);
    let frame = Frame::new(p.side, base.chuck_at_max_z);
    let cz = frame.cz;
    let (sx, win) = base.x_ranges(cz);
    let xs0 = p.z.map_or(sx.0, |z| cz * z);
    let run_in = p.run_in.unwrap_or(2.0 * pitch);
    let mut run_out = p.run_out.unwrap_or(pitch);
    let tan_a = if p.infeed == Infeed::Flank { cad_geom::det::tan((0.5 * flank).to_radians() - p.flank_reserve) } else { 0.0 };
    // The radii of the passes: the tip, from the major diameter inwards (outside) or the bore outwards.
    let r_major = 0.5 * p.diameter;
    let r_pass = |d: f64| if internal { r_major - depth + d } else { r_major - d };
    let r_clear = if internal { (r_major - depth - p.clearance).max(0.2) } else { r_major + p.clearance };
    let x_end_thread = xs0 + p.length;
    // The shoulder behind the thread: where the run-out may go.
    if let Some(loops) = req.part {
        let part = PartPlane::new(&frame, loops);
        if let Ok(shape) = part.shape() {
            let r_probe = if internal { r_major - depth - 0.05 } else { r_major + 0.05 };
            let y = frame.s * r_probe;
            let mut x = x_end_thread - p.length.min(5.0);
            let mut hit = None;
            while x <= x_end_thread + run_out + 1e-9 {
                if signed_dist(&shape, cad_values::Vec2::new(x, y)) < 1e-6 {
                    hit = Some(x);
                    break;
                }
                x += 0.1;
            }
            if let Some(xh) = hit {
                let room = xh - x_end_thread;
                if room < 0.3 {
                    return Err(crate::CamError::Unsafe(format!(
                        "the thread ends at a shoulder (at Z {:.3}) with no room for the tool to run out: end the thread earlier or cut an undercut",
                        cz * xh
                    )));
                }
                if room < run_out + 0.1 {
                    run_out = room - 0.1;
                    note(&mut warnings, format!("the run-out is cut to {run_out:.2} mm: the shoulder is {room:.2} mm behind the thread"));
                }
            }
        }
    }
    let k_front = f64::from(starts - 1) * pitch;
    let x_last = x_end_thread + run_out;
    if x_last + 1e-9 > win.1 && base.free_z.is_some() {
        return Err(crate::CamError::Unsafe("the thread's run-out reaches into the held end of the stock".into()));
    }
    if x_last > sx.1 + 1e-9 {
        note(&mut warnings, "the run-out of the thread goes past the end of the stock");
    }
    if xs0 - k_front - run_in < sx.0 - 1e-9 - 50.0 {
        note(&mut warnings, "the thread starts far in front of the stock");
    }
    if p.length < 2.0 * pitch {
        note(&mut warnings, "the thread is shorter than two pitches");
    }
    let cut = TurnCutting {
        speed: std::f64::consts::PI * p.diameter * rpm / 1000.0,
        feed: lead,
        feed_limit: None,
        css: false,
        rpm_limit: Some(rpm),
        notes: Vec::new(),
    };
    let mut pen = Pen::new(&cut, Spin::Fixed(rpm));
    let z = |x: f64| cz * x;
    let mut levels = depths.clone();
    for _ in 0..p.spring_passes {
        levels.push(depth);
    }
    let mut runs = 0;
    for k in 0..starts {
        let xs = xs0 - f64::from(k) * pitch;
        for &d in &levels {
            let shift = -(depth - d) * tan_a;
            let x_in = xs + shift - run_in;
            let x_out = xs + shift + p.length + run_out;
            pen.rapid(r_clear, z(x_in));
            pen.rapid(r_pass(d), z(x_in));
            pen.thread(r_pass(d), z(x_out), lead);
            pen.rapid(r_clear, z(x_out));
            runs += 1;
        }
    }
    note(
        &mut warnings,
        format!(
            "pitch {pitch} mm x {starts} start(s): lead {lead} mm, {n} passes + {} spring, depth {depth:.3} mm, fixed {rpm:.0} rev/min",
            p.spring_passes
        ),
    );
    let length = p.length;
    Ok(plan_of(pen, cut, warnings, depth, levels, runs, length))
}

/// The bore diameter (mm) an internal metric thread of `diameter` and `pitch` is cut from (the minor diameter D1).
pub fn bore_for(diameter: f64, pitch: f64) -> f64 {
    minor_internal(diameter, pitch)
}

/// The outside diameter (mm) of the core of an external metric thread (the minor diameter d3).
pub fn core_of(diameter: f64, pitch: f64) -> f64 {
    minor_external(diameter, pitch)
}
