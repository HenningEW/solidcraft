//! Thread milling: helical interpolation of internal and external ISO metric threads.
//!
//! The tool path is the path of the lowest point of the cutter on its axis. Every contact with the
//! thread lies on one helix of the thread's pitch: radial passes and stacked multi-tooth positions
//! start at the same angle, and stacks are a whole number of pitches apart. The cutter gets into
//! the material only along a tangential arc that rises or falls with that helix, and leaves it the
//! same way.
//!
//! Practice followed (published application guides):
//! - cutter no larger than about 70 % of the thread diameter inside (Sandvik Coromant, "Thread
//!   milling application tips"; ISCAR Threading Handbook),
//! - roll-in with a quarter pitch of Z for each 90° of turn, two or more radial passes, feed
//!   programmed for the tool centre, climb milling preferred (Sandvik Coromant, same page),
//! - a 180° lead-in, repeat (spring) passes, several teeth (Autodesk HSM "Thread"; Mastercam 2025
//!   "Gradual lead in/out for thread mill").
//!
//! Metric thread geometry is ISO 68-1 with the coarse pitches of ISO 261.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use cad_values::{Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::check::verify;
use crate::ops::Planned;
use crate::params::{Cut, Heights};
use crate::path::{MAX_MOVES, Move, Toolpath};
use crate::tool::{Tool, ToolKind};
use crate::{CamError, Result, invalid};
use cad_geom::det::DetMath;

/// Most threads in one operation.
const MAX_TARGETS: usize = 10_000;
/// Most turns of one helix.
const MAX_TURNS: f64 = 1000.0;
/// Arcs an external lead is made of.
const LEAD_PIECES: u32 = 6;
/// Room kept between a cutter and the wall of a bore it goes into (mm, on the radius).
const BORE_ROOM: f64 = 0.1;

/// The ISO 261 coarse threads: nominal diameter and pitch (mm).
pub const ISO_COARSE: &[(f64, f64)] = &[
    (1.6, 0.35),
    (2.0, 0.4),
    (2.5, 0.45),
    (3.0, 0.5),
    (4.0, 0.7),
    (5.0, 0.8),
    (6.0, 1.0),
    (8.0, 1.25),
    (10.0, 1.5),
    (12.0, 1.75),
    (14.0, 2.0),
    (16.0, 2.0),
    (18.0, 2.5),
    (20.0, 2.5),
    (22.0, 2.5),
    (24.0, 3.0),
    (27.0, 3.0),
    (30.0, 3.5),
    (33.0, 3.5),
    (36.0, 4.0),
    (39.0, 4.0),
    (42.0, 4.5),
    (45.0, 4.5),
    (48.0, 5.0),
    (52.0, 5.0),
    (56.0, 5.5),
    (60.0, 5.5),
    (64.0, 6.0),
];

/// The coarse pitch of the nominal diameter `major` (mm), if it is a standard size.
pub fn iso_coarse_pitch(major: f64) -> Option<f64> {
    ISO_COARSE.iter().find(|(d, _)| (d - major).abs() < 1e-6).map(|(_, p)| *p)
}

/// Minor diameter D1 of an internal metric thread (ISO 68-1).
pub fn minor_internal(major: f64, pitch: f64) -> f64 {
    major - 1.082_532 * pitch
}

/// Minor diameter d3 of an external metric thread (ISO 68-1).
pub fn minor_external(major: f64, pitch: f64) -> f64 {
    major - 1.226_869 * pitch
}

/// How the threads of an operation are cut.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThreadParams {
    /// In a bore (else on a boss).
    pub internal: bool,
    pub climb: bool,
    /// Radial passes to the full depth, each taking about the same chip area.
    pub passes: u32,
    /// Repeats of the last pass, against tool deflection.
    pub spring_passes: u32,
    /// Added to the radial depth (mm): above 0 cuts deeper, to make up for wear or deflection.
    pub allowance: f64,
    /// How far outside the boss an external thread's lead-in starts (mm).
    pub lead_clearance: f64,
}

/// One thread: a bore or a boss along the tool axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThreadTarget {
    pub x: f64,
    pub y: f64,
    /// Z of the end of the bore or boss the thread starts from.
    pub top: f64,
    /// Z of the other end (the floor of a blind bore, the shoulder under a boss).
    pub bottom: f64,
    /// The other end is open.
    pub through: bool,
    /// Radius of the bore or boss as it is now.
    pub radius: f64,
    /// Nominal (major) diameter of the thread.
    pub major: f64,
    pub pitch: f64,
    pub left_hand: bool,
    /// Length of thread from the top; `None`: as far as the bore or boss allows.
    pub length: Option<f64>,
}

/// Teeth one above the other on the cutter: 1 for a single-point mill. The tool has to say so: a
/// count guessed from the flute length could step the cutter past thread it never cuts. Several
/// teeth need their pitch.
pub fn teeth_of(tool: &Tool) -> Result<u32> {
    let Some(teeth) = tool.thread_teeth.filter(|n| *n >= 1) else {
        return invalid("the thread mill does not say how many teeth it has: set `thread_teeth` (1 for a single point)");
    };
    if teeth > 1 && tool.pitch.is_none() {
        return invalid(format!("this thread mill has {teeth} teeth: set their `pitch`"));
    }
    Ok(teeth)
}

fn polar(angle: f64, radius: f64) -> Vec2 {
    Vec2::from_angle(angle) * radius
}

/// The arcs into (`entry`) or out of the contact point at angle `contact` on the orbit, as
/// `(end point from the axis, centre from the axis, z)`, and the point from the axis where an
/// entry starts. `z` is the helix height at the contact.
struct Lead {
    start: Vec2,
    start_z: f64,
    arcs: Vec<(Vec2, Vec2, f64)>,
}

#[derive(Clone, Copy)]
struct Orbit {
    internal: bool,
    /// +1 counter-clockwise, -1 clockwise.
    turn: f64,
    /// +1 the helix rises along the travel, -1 it falls.
    rise: f64,
    pitch: f64,
    /// Radius of the tool centre's orbit.
    radius: f64,
    /// Distance from the axis at which an external lead starts.
    outer: f64,
}

impl Orbit {
    fn z_at(&self, z: f64, angle_past_contact: f64) -> f64 {
        z + self.rise * self.pitch * angle_past_contact / TAU
    }

    /// Radius of the lead arc.
    fn lead_radius(&self) -> f64 {
        if self.internal { self.radius * 0.5 } else { self.radius + self.lead_offset() }
    }

    /// How far past the axis the centre of an external lead arc lies.
    fn lead_offset(&self) -> f64 {
        let r = self.radius;
        (-r + (2.0 * self.outer * self.outer - r * r).max(0.0).sqrt()) * 0.5
    }

    fn lead(&self, contact: f64, z: f64, entry: bool) -> Lead {
        let rho = self.lead_radius();
        // An internal lead is a half circle from or to the axis: the angle about the axis runs a
        // quarter turn, evenly, so one arc with a quarter pitch follows the thread exactly.
        let (centre, sweep, pieces) =
            if self.internal { (polar(contact, self.radius * 0.5), PI, 1) } else { (polar(contact, -self.lead_offset()), FRAC_PI_2, LEAD_PIECES) };
        let from = if entry { contact - self.turn * sweep } else { contact };
        let node = |k: u32| centre + polar(from + self.turn * sweep * f64::from(k) / f64::from(pieces), rho);
        // How far about the axis a point of the lead is from the contact.
        let about = |p: Vec2, k: u32| {
            if self.internal {
                FRAC_PI_2 * if entry { 1.0 - f64::from(k) } else { f64::from(k) }
            } else {
                let toward = polar(contact, 1.0);
                toward.cross(p).det_atan2(toward.dot(p)).abs()
            }
        };
        let height = |p: Vec2, k: u32| self.z_at(z, if entry { -about(p, k) } else { about(p, k) });
        let start = node(0);
        let arcs = (1..=pieces).map(|k| (node(k), centre, height(node(k), k))).collect();
        Lead { start, start_z: height(start, 0), arcs }
    }
}

struct Writer {
    moves: Vec<Move>,
    axis: Vec2,
}

impl Writer {
    fn at(&self, p: Vec2, z: f64) -> Vec3 {
        (self.axis + p).extend(z)
    }

    fn last(&self) -> Option<Vec3> {
        self.moves.iter().rev().find_map(Move::target)
    }

    fn rapid(&mut self, to: Vec3) {
        if self.last().is_none_or(|at| at.dist(to) > 1e-9) {
            self.moves.push(Move::Rapid { to });
        }
    }

    fn arc(&mut self, to: Vec2, z: f64, centre: Vec2, ccw: bool, feed: f64) {
        let to = self.at(to, z);
        self.moves.push(Move::Arc { to, center: self.axis + centre, ccw, feed });
    }
}

fn check_target(t: &ThreadTarget) -> Result<()> {
    let finite = |v: f64| v.is_finite() && v.abs() <= 1.0e6;
    if ![t.x, t.y, t.top, t.bottom, t.radius, t.major, t.pitch].into_iter().all(finite) || !(t.top > t.bottom) || !(t.radius > 0.0) {
        return invalid("a thread has a measure that is not a usable number");
    }
    if !(t.pitch >= 0.05) || !(t.pitch <= 50.0) || !(minor_external(t.major, t.pitch) > 0.0) || !(t.major <= 1000.0) {
        return invalid(format!("M{:.3} x {:.3} is not a usable thread size", t.major, t.pitch));
    }
    if t.length.is_some_and(|l| !(l > 0.0) || !(l <= 1.0e6)) {
        return invalid("the thread length must be above 0");
    }
    Ok(())
}

/// The thread milling path through `targets`, one after the other. Heights: the clearance level,
/// and the retract plane `retract - top` above each thread's own top (higher when a lead needs
/// it). `cut.feeds.cut` is the feed at the cutting edge; the tool centre is fed slower inside and
/// faster outside.
pub fn thread_mill(targets: &[ThreadTarget], tool: &Tool, params: &ThreadParams, cut: &Cut) -> Result<Planned> {
    tool.validate()?;
    if tool.kind != ToolKind::ThreadMill {
        return invalid(format!("thread milling needs a thread mill, not a {}", tool.kind.label()));
    }
    cut.heights.validate()?;
    cut.feeds.validate()?;
    if targets.is_empty() {
        return invalid("the operation has no threads");
    }
    if targets.len() > MAX_TARGETS {
        return Err(CamError::TooLarge(format!("more than {MAX_TARGETS} threads")));
    }
    if !(1..=20).contains(&params.passes) || params.spring_passes > 10 {
        return invalid("a thread takes 1 to 20 radial passes and at most 10 spring passes");
    }
    if !params.allowance.is_finite() || params.allowance.abs() > 1.0 {
        return invalid("the radial allowance must be at most 1 mm either way");
    }
    if !(params.lead_clearance >= 0.1) || !(params.lead_clearance <= 100.0) {
        return invalid("the lead clearance must be 0.1 to 100 mm");
    }
    let teeth = teeth_of(tool)?;
    let r_tool = tool.radius();
    let turn = if params.internal == params.climb { 1.0 } else { -1.0 };
    let ccw = turn > 0.0;
    let rise = cut.heights.retract - cut.heights.top;
    let mut warnings: Vec<String> = Vec::new();
    let warn = |warnings: &mut Vec<String>, text: String| {
        if !warnings.contains(&text) {
            warnings.push(text);
        }
    };
    let mut w = Writer { moves: Vec::new(), axis: Vec2::new(0.0, 0.0) };
    let mut clearance = cut.heights.clearance;
    for t in targets {
        clearance = clearance.max(t.top + rise).max(t.top + 1.5 * t.pitch + 0.5);
    }
    let (mut low_retract, mut lowest) = (f64::INFINITY, f64::INFINITY);

    for t in targets {
        check_target(t)?;
        let p = t.pitch;
        if teeth > 1 && !tool.pitch.is_some_and(|own| (own - p).abs() < 1e-4) {
            return invalid(format!("this thread mill has {teeth} teeth at {:?} mm pitch: it cannot cut a {p} mm pitch", tool.pitch.unwrap_or(0.0)));
        }
        // Radial depth from the wall as it is to the root of the thread.
        let (full, thread_depth) = if params.internal {
            (t.major * 0.5 + params.allowance - t.radius, (t.major - minor_internal(t.major, p)) * 0.5)
        } else {
            (t.radius - (minor_external(t.major, p) * 0.5 - params.allowance), (t.major - minor_external(t.major, p)) * 0.5)
        };
        if !(full > 1e-3) {
            return invalid(format!(
                "there is nothing to cut: the {} is already at the thread's diameter",
                if params.internal { "bore" } else { "boss" }
            ));
        }
        if full > 1.5 * thread_depth + params.allowance.abs() {
            let wanted = if params.internal { minor_internal(t.major, p) } else { t.major };
            return invalid(format!(
                "a {:.3} mm {} is too {} for an M{} x {p} thread (it should be about {wanted:.3} mm)",
                t.radius * 2.0,
                if params.internal { "bore" } else { "boss" },
                if params.internal { "small" } else { "large" },
                t.major
            ));
        }
        if params.internal {
            if r_tool + BORE_ROOM > t.radius {
                return invalid(format!("the {:.3} mm thread mill does not fit the {:.3} mm bore", tool.diameter, t.radius * 2.0));
            }
            if tool.diameter > 0.7 * t.major {
                warn(
                    &mut warnings,
                    format!("the {:.1} mm cutter is more than 70 % of M{}: the thread's profile gets distorted", tool.diameter, t.major),
                );
            }
        }
        if let Some(neck) = tool.neck_diameter {
            let orbit = if params.internal { t.major * 0.5 + params.allowance - r_tool } else { t.radius - full + r_tool };
            let clash = if params.internal { orbit + neck * 0.5 > t.radius + 1e-6 } else { orbit - neck * 0.5 < t.radius - 1e-6 };
            if clash {
                return invalid("the neck of the thread mill is too thick: it would touch the crests of the thread");
            }
        }

        let z_lo = match t.length {
            Some(l) => t.top - l,
            None if t.through => t.bottom,
            None => t.bottom + 0.4 * p + 0.1,
        };
        let z_hi = t.top + 0.5 * p;
        let h = z_hi - z_lo;
        if !(h >= p) || !(h / p <= MAX_TURNS) {
            return invalid(format!("the thread is too short or too long for a {p} mm pitch"));
        }
        // Tip heights of the positions along the thread, and the turns made at each.
        let (mut offsets, turns) = if teeth == 1 {
            (vec![0.0], h / p)
        } else {
            let n = f64::from(teeth);
            let last = (h / p - n - 1e-9).ceil().max(0.0);
            let mut offsets = Vec::new();
            let mut k = 0.0;
            while k < last && offsets.len() < 1000 {
                offsets.push(k);
                k += n;
            }
            offsets.push(last);
            (offsets, 1.0)
        };
        let hand = if t.left_hand { -1.0 } else { 1.0 };
        let dir = turn * hand;
        if dir < 0.0 {
            offsets.reverse();
        }
        let span = turns * p;
        let retract = (t.top + rise).max(z_hi + p + 0.5);
        low_retract = low_retract.min(retract);
        w.axis = Vec2::new(t.x, t.y);
        let home = w.at(Vec2::new(0.0, 0.0), clearance);
        if let Some(at) = w.last() {
            w.rapid(Vec3::new(at.x, at.y, clearance));
        }
        w.rapid(home);
        let mut deepest = f64::INFINITY;

        let radial = (1..=params.passes)
            .map(|i| full * (f64::from(i) / f64::from(params.passes)).sqrt())
            .chain(std::iter::repeat_n(full, params.spring_passes as usize));
        for depth in radial {
            // The radius the cutting edge reaches.
            let edge = if params.internal { t.radius + depth } else { t.radius - depth };
            let radius = if params.internal { edge - r_tool } else { edge + r_tool };
            if !(radius > 0.01) || !(edge > 0.0) {
                return invalid("the thread mill does not fit this thread");
            }
            let orbit = Orbit { internal: params.internal, turn, rise: dir, pitch: p, radius, outer: t.radius + r_tool + params.lead_clearance };
            let rho = orbit.lead_radius();
            let lead_edge = if params.internal { rho + r_tool } else { rho - r_tool };
            if !(lead_edge > 0.0) || !(rho > 0.0) {
                return invalid("the thread mill does not fit this thread");
            }
            let feed = cut.feeds.cut * radius / edge;
            let lead_feed = feed.min(cut.feeds.cut * rho / lead_edge);
            for &offset in &offsets {
                let tip = z_lo + offset * p;
                let z0 = if dir > 0.0 { tip } else { tip + span };
                let entry = orbit.lead(0.0, z0, true);
                let start = w.at(entry.start, retract);
                if !params.internal && w.last().is_some_and(|at| at.z > retract + 1e-9) {
                    w.rapid(Vec3::new(start.x, start.y, clearance));
                }
                w.rapid(start);
                w.moves.push(Move::Feed { to: w.at(entry.start, entry.start_z), feed: cut.feeds.plunge });
                deepest = deepest.min(entry.start_z);
                for &(to, centre, z) in &entry.arcs {
                    w.arc(to, z, centre, ccw, lead_feed);
                }
                let total = turns * TAU;
                let mut angle = 0.0;
                let mut z = z0;
                while angle < total - 1e-6 {
                    let next = if total - angle <= FRAC_PI_2 + 1e-6 { total } else { angle + FRAC_PI_2 };
                    z = orbit.z_at(z0, next);
                    w.arc(polar(turn * next, radius), z, Vec2::new(0.0, 0.0), ccw, feed);
                    angle = next;
                }
                let exit = orbit.lead(turn * total, z, false);
                let mut end = (exit.start, z);
                for &(to, centre, z) in &exit.arcs {
                    w.arc(to, z, centre, ccw, lead_feed);
                    end = (to, z);
                }
                deepest = deepest.min(z0).min(z).min(end.1);
                w.rapid(w.at(end.0, retract));
                if w.moves.len() > MAX_MOVES {
                    return Err(CamError::TooLarge(format!("the toolpath has more than {MAX_MOVES} moves")));
                }
            }
        }
        lowest = lowest.min(deepest);
        if !t.through && deepest < t.bottom - 1e-6 {
            return invalid(format!(
                "the thread is too long: the tool would go {:.3} mm below the end of the {}",
                t.bottom - deepest,
                if params.internal { "bore" } else { "boss" }
            ));
        }
        let reach = tool.neck_length.unwrap_or(tool.flute_length);
        if t.top - deepest > reach + 1e-6 {
            return invalid(format!(
                "the thread needs a reach of {:.3} mm: the tool has {reach:.3} mm (its neck length, else its flute length)",
                t.top - deepest
            ));
        }
    }

    let path = Toolpath { moves: w.moves };
    verify(&path, &Heights { clearance, retract: low_retract, top: lowest, bottom: lowest })?;
    Ok(Planned { path, warnings })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::Feeds;
    use crate::path::arc_sweep;

    fn mill(diameter: f64) -> Tool {
        let mut t = Tool::new(1, ToolKind::ThreadMill, diameter, 1.5);
        t.neck_length = Some(30.0);
        t.thread_teeth = Some(1);
        t
    }

    fn cut() -> Cut {
        Cut {
            heights: Heights { clearance: 10.0, retract: 2.0, top: 0.0, bottom: 0.0 },
            feeds: Feeds { cut: 400.0, plunge: 200.0 },
            stepdown: 1.0,
            link: Default::default(),
        }
    }

    fn params(internal: bool, climb: bool) -> ThreadParams {
        ThreadParams { internal, climb, passes: 2, spring_passes: 0, allowance: 0.0, lead_clearance: 1.0 }
    }

    fn target(internal: bool, left_hand: bool) -> ThreadTarget {
        let radius = if internal { 8.5 / 2.0 } else { 5.0 };
        ThreadTarget { x: 20.0, y: 10.0, top: 0.0, bottom: -20.0, through: false, radius, major: 10.0, pitch: 1.5, left_hand, length: Some(12.0) }
    }

    /// The helix arcs (centred on the axis): (from, to, ccw).
    fn helix(path: &Toolpath) -> Vec<(Vec3, Vec3, bool)> {
        let mut at = Vec3::new(0.0, 0.0, 0.0);
        let mut out = Vec::new();
        for m in &path.moves {
            if let Move::Arc { to, center, ccw, .. } = *m
                && center.dist(Vec2::new(20.0, 10.0)) < 1e-9
            {
                out.push((at, to, ccw));
            }
            at = m.target().unwrap_or(at);
        }
        out
    }

    #[test]
    fn minor_diameters_follow_iso() {
        assert!((minor_internal(10.0, 1.5) - 8.376).abs() < 1e-3);
        assert!((minor_external(10.0, 1.5) - 8.160).abs() < 1e-3);
        assert_eq!(iso_coarse_pitch(8.0), Some(1.25));
    }

    #[test]
    fn helix_radius_pitch_and_direction_for_all_hands() {
        for internal in [true, false] {
            for climb in [true, false] {
                for left in [true, false] {
                    let made = thread_mill(&[target(internal, left)], &mill(6.0), &params(internal, climb), &cut()).unwrap();
                    let arcs = helix(&made.path);
                    let final_radius = if internal { 5.0 - 3.0 } else { minor_external(10.0, 1.5) / 2.0 + 3.0 };
                    let mut widest: f64 = if internal { 0.0 } else { f64::INFINITY };
                    for (from, to, ccw) in arcs {
                        assert_eq!(ccw, internal == climb);
                        let sweep = arc_sweep(from, to, Vec2::new(20.0, 10.0), ccw);
                        // One pitch of height per turn, rising counter-clockwise for a right hand.
                        let per_turn = (to.z - from.z) / (sweep / TAU);
                        assert!((per_turn - if left { -1.5 } else { 1.5 }).abs() < 1e-6, "{per_turn}");
                        let r = Vec2::new(to.x, to.y).dist(Vec2::new(20.0, 10.0));
                        widest = if internal { widest.max(r) } else { widest.min(r) };
                    }
                    assert!((widest - final_radius).abs() < 1e-6, "{widest} {final_radius}");
                }
            }
        }
    }

    #[test]
    fn leads_are_tangential_and_nothing_gouges() {
        for internal in [true, false] {
            let made = thread_mill(&[target(internal, false)], &mill(6.0), &params(internal, true), &cut()).unwrap();
            let mut at = Vec3::new(0.0, 0.0, 0.0);
            let mut heading: Option<Vec2> = None;
            for m in &made.path.moves {
                if let Move::Arc { to, center, ccw, .. } = *m {
                    let tangent = |p: Vec3| {
                        let r = Vec2::new(p.x, p.y) - center;
                        let t = Vec2::new(-r.y, r.x) * (1.0 / r.len());
                        if ccw { t } else { t * -1.0 }
                    };
                    if let Some(before) = heading {
                        assert!(before.dot(tangent(at)) > 1.0 - 1e-6, "a kink between arcs");
                    }
                    heading = Some(tangent(to));
                    // The cutting edge never passes the root of the thread.
                    let reach = Vec2::new(to.x, to.y).dist(Vec2::new(20.0, 10.0));
                    if internal {
                        assert!(reach + 3.0 <= 5.0 + 1e-6);
                    } else {
                        assert!(reach - 3.0 >= minor_external(10.0, 1.5) / 2.0 - 1e-6);
                    }
                } else {
                    heading = None;
                }
                at = m.target().unwrap_or(at);
            }
        }
    }

    #[test]
    fn several_teeth_cut_in_one_turn_stacked_by_whole_pitches() {
        let mut tool = Tool::new(1, ToolKind::ThreadMill, 6.0, 6.0);
        tool.pitch = Some(1.5);
        tool.neck_length = Some(20.0);
        tool.thread_teeth = Some(4);
        assert_eq!(teeth_of(&tool).unwrap(), 4);
        let made = thread_mill(&[target(true, false)], &tool, &params(true, true), &cut()).unwrap();
        // 12.75 mm of thread and 6 mm of teeth: three positions, one turn each, for two radial passes.
        assert_eq!(helix(&made.path).len(), 3 * 4 * 2);
        let other = ThreadTarget { pitch: 1.0, radius: 4.5, ..target(true, false) };
        assert!(thread_mill(&[other], &tool, &params(true, true), &cut()).is_err());
    }

    #[test]
    fn the_teeth_are_never_guessed_and_several_need_their_pitch() {
        let mut tool = mill(6.0);
        tool.flute_length = 6.0;
        tool.pitch = Some(1.5);
        tool.thread_teeth = None;
        let err = thread_mill(&[target(true, false)], &tool, &params(true, true), &cut()).unwrap_err().to_string();
        assert!(err.contains("thread_teeth"), "{err}");
        (tool.thread_teeth, tool.pitch) = (Some(4), None);
        assert!(teeth_of(&tool).is_err());
        assert!(thread_mill(&[target(true, false)], &tool, &params(true, true), &cut()).is_err());
    }

    #[test]
    fn a_tool_that_does_not_fit_or_reach_is_refused() {
        assert!(thread_mill(&[target(true, false)], &mill(8.5), &params(true, true), &cut()).is_err());
        let deep = ThreadTarget { length: Some(20.0), ..target(true, false) };
        assert!(thread_mill(&[deep], &mill(6.0), &params(true, true), &cut()).is_err());
        let mut short = mill(6.0);
        short.neck_length = None;
        assert!(thread_mill(&[target(true, false)], &short, &params(true, true), &cut()).is_err());
    }
}
