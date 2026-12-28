//! Lead-in and lead-out moves of a contour. A lead is a straight line or a quarter circle at the
//! cutting depth, in the plane, tangent to the contour where it meets it, so the tool enters and
//! leaves the wall without a mark. It lies on the side the tool is on, never across the
//! contour: an arc that does not fit there is made smaller (and the program says so) or left out.
//!
//! Everything here works on one run of cutting moves (one loop or chain at one depth) and writes
//! the whole way of the tool: down to the lead start, the lead-in, the run, the overlap past the
//! start of a closed contour, the lead-out and up again. With the controller compensating
//! ([`crate::Compensation::Control`]) the compensation is switched on at the first lead-in move
//! and off at the last lead-out move, and both are straight lines at least a tool radius long,
//! as controllers want them.

use cad_values::{Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::params::{Cut, Lead, LeadKind};
use crate::path::{CompMode, Move, arc_sweep};
use crate::{CamError, Result, invalid};

/// Smallest lead (mm) an arc or line is shrunk to before it is given up.
const MIN_LEAD: f64 = 0.05;
/// Shrink factors tried, largest first.
const SCALES: [f64; 8] = [1.0, 0.8, 0.6, 0.45, 0.3, 0.2, 0.1, 0.05];

/// What the leads of one operation are, and how a point of a lead is judged.
pub(crate) struct LeadSetup<'a> {
    pub lead_in: Lead,
    pub lead_out: Lead,
    pub overlap: f64,
    /// Radius of the tool (mm).
    pub radius: f64,
    /// The controller compensates, with this offset number.
    pub control: Option<u32>,
    pub cut: &'a Cut,
    /// Whether the tool may be at this point (XY of a programmed point) on a lead.
    pub allowed: &'a dyn Fn(Vec2) -> bool,
}

impl LeadSetup<'_> {
    /// Whether anything but the plain path is asked for. Closed contours also take an overlap.
    pub fn active(&self) -> bool {
        self.lead_in.kind != LeadKind::None || self.lead_out.kind != LeadKind::None || self.overlap > 1e-9 || self.control.is_some()
    }

    /// The refusals that do not depend on the geometry.
    pub fn validate(&self) -> Result<()> {
        for lead in [self.lead_in, self.lead_out] {
            let sizes = [lead.size, lead.extension, self.overlap];
            if !sizes.iter().all(|v| v.is_finite() && (0.0..=1.0e4).contains(v)) {
                return invalid("a lead's size, its extension and the overlap must be 0 or more");
            }
            if lead.kind != LeadKind::None && !(lead.size > 1e-6) {
                return invalid("a lead needs a size above 0");
            }
        }
        if self.control.is_some() {
            for (what, lead) in [("lead-in", self.lead_in), ("lead-out", self.lead_out)] {
                if lead.kind == LeadKind::None {
                    return invalid(format!(
                        "compensation in the controller needs a {what}: it is switched {} during it",
                        if what == "lead-in" { "on" } else { "off" }
                    ));
                }
                if lead.size + 1e-9 < self.radius {
                    return invalid(format!(
                        "the {what} must be at least the tool radius ({:.3} mm) with compensation in the controller",
                        self.radius
                    ));
                }
            }
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) enum Step {
    Line(Vec2),
    Arc { to: Vec2, center: Vec2, ccw: bool },
}

/// A lead: where it starts and the steps from there.
#[derive(Clone, Debug)]
pub(crate) struct Shape {
    pub(crate) start: Vec2,
    pub(crate) steps: Vec<Step>,
}

impl Shape {
    /// Points along the lead for the side test.
    fn samples(&self) -> Vec<Vec2> {
        let mut out = vec![self.start];
        let mut at = self.start;
        for step in &self.steps {
            match *step {
                Step::Line(to) => {
                    for k in 1..=8 {
                        out.push(at.lerp(to, f64::from(k) / 8.0));
                    }
                    at = to;
                }
                Step::Arc { to, center, ccw } => {
                    let start = at - center;
                    let sweep = arc_sweep(at.extend(0.0), to.extend(0.0), center, ccw);
                    for k in 1..=24 {
                        out.push(center + Vec2::from_angle(start.angle() + sweep * f64::from(k) / 24.0) * start.len());
                    }
                    at = to;
                }
            }
        }
        out
    }

    pub(crate) fn end(&self) -> Vec2 {
        self.steps.last().map_or(self.start, |s| match *s {
            Step::Line(to) | Step::Arc { to, .. } => to,
        })
    }
}

/// The lead-in that ends at `point` going along `t`, `n` the unit vector to the tool's side.
pub(crate) fn lead_in_shape(lead: Lead, scale: f64, point: Vec2, t: Vec2, n: Vec2, left: bool, control: bool, radius: f64) -> Shape {
    let size = lead.size * scale;
    match lead.kind {
        LeadKind::Arc => {
            let ext = if control { (lead.extension * scale).max(radius) } else { lead.extension * scale };
            let first = point - t * size + n * size;
            let mut steps = Vec::new();
            let start = if ext > 1e-9 {
                steps.push(Step::Line(first));
                first + n * ext
            } else {
                first
            };
            steps.push(Step::Arc { to: point, center: point + n * size, ccw: left });
            Shape { start, steps }
        }
        // With the controller compensating, a line along the contour would start on it: the
        // line comes in at a slant from a tool radius away.
        _ => Shape { start: point - t * size + if control { n * radius } else { Vec2::default() }, steps: vec![Step::Line(point)] },
    }
}

/// The lead-out that leaves `point` along `t`.
pub(crate) fn lead_out_shape(lead: Lead, scale: f64, point: Vec2, t: Vec2, n: Vec2, left: bool, control: bool, radius: f64) -> Shape {
    let size = lead.size * scale;
    match lead.kind {
        LeadKind::Arc => {
            let ext = if control { (lead.extension * scale).max(radius) } else { lead.extension * scale };
            let end = point + t * size + n * size;
            let mut steps = vec![Step::Arc { to: end, center: point + n * size, ccw: left }];
            if ext > 1e-9 {
                steps.push(Step::Line(end + n * ext));
            }
            Shape { start: point, steps }
        }
        _ => Shape { start: point, steps: vec![Step::Line(point + t * size + if control { n * radius } else { Vec2::default() })] },
    }
}

fn fits(shape: &Shape, allowed: &dyn Fn(Vec2) -> bool) -> bool {
    shape.samples().iter().all(|p| allowed(*p))
}

/// The lead as large as fits: `Ok(Some((shape, scale)))`; `Ok(None)` when none fits and the
/// plain move is the way out; an error when the controller compensates (it cannot do without).
pub(crate) fn fit_lead(
    name: &str,
    lead: Lead,
    control: bool,
    radius: f64,
    allowed: &dyn Fn(Vec2) -> bool,
    make: impl Fn(f64) -> Shape,
    notes: &mut Vec<String>,
) -> Result<Option<Shape>> {
    if lead.kind == LeadKind::None {
        return Ok(None);
    }
    let floor = if control { radius.max(MIN_LEAD) } else { MIN_LEAD };
    for scale in SCALES {
        if lead.size * scale + 1e-9 < floor.min(lead.size) {
            continue;
        }
        let shape = make(scale);
        if fits(&shape, allowed) {
            if scale < 1.0 {
                notes.push(format!("the {name} did not fit and was made smaller: {:.3} mm instead of {:.3} mm", lead.size * scale, lead.size));
            }
            return Ok(Some(shape));
        }
    }
    if control {
        return invalid(format!(
            "the {name} does not fit on the tool's side of the contour: make it smaller (at least the tool radius) or pick another place"
        ));
    }
    notes.push(format!("the {name} does not fit on the tool's side of the contour and was left out: the tool goes straight onto the wall"));
    Ok(None)
}

fn finite_dir(v: Vec2) -> Result<Vec2> {
    match v.normalized() {
        Some(d) if d.is_finite() => Ok(d),
        _ => invalid("a contour move has no length"),
    }
}

/// Direction of travel at the start of `m` from `from`.
fn tangent_start(from: Vec3, m: &Move) -> Result<Vec2> {
    match *m {
        Move::Feed { to, .. } => finite_dir(Vec2::new(to.x - from.x, to.y - from.y)),
        Move::Arc { center, ccw, .. } => {
            let radial = Vec2::new(from.x, from.y) - center;
            finite_dir(if ccw { radial.perp() } else { -radial.perp() })
        }
        _ => invalid("a contour run holds only cutting moves"),
    }
}

/// Direction of travel at the end of `m`.
fn tangent_end(from: Vec3, m: &Move) -> Result<Vec2> {
    match *m {
        Move::Arc { to, center, ccw, .. } => {
            let radial = Vec2::new(to.x, to.y) - center;
            finite_dir(if ccw { radial.perp() } else { -radial.perp() })
        }
        _ => tangent_start(from, m),
    }
}

fn xy(p: Vec3) -> Vec2 {
    Vec2::new(p.x, p.y)
}

/// The first `length` mm of `run` again, at depth `z`: what a closed contour is cut past its start.
pub(crate) fn prefix(start: Vec3, run: &[Move], length: f64, z: f64) -> Vec<Move> {
    let mut out = Vec::new();
    let mut at = start;
    let mut done = 0.0;
    for m in run {
        let (to, len) = match *m {
            Move::Feed { to, .. } => (to, xy(at).dist(xy(to))),
            Move::Arc { to, center, ccw, .. } => (to, (xy(at) - center).len() * arc_sweep(at, to, center, ccw).abs()),
            _ => break,
        };
        if done + len <= length + 1e-9 {
            out.push(match *m {
                Move::Feed { to, feed } => Move::Feed { to: Vec3::new(to.x, to.y, z), feed },
                Move::Arc { to, center, ccw, feed } => Move::Arc { to: Vec3::new(to.x, to.y, z), center, ccw, feed },
                other => other,
            });
            done += len;
            at = to;
            continue;
        }
        let f = ((length - done) / len).clamp(0.0, 1.0);
        if f * len > 1e-6 {
            match *m {
                Move::Feed { feed, .. } => out.push(Move::Feed { to: Vec3::new(at.x + (to.x - at.x) * f, at.y + (to.y - at.y) * f, z), feed }),
                Move::Arc { center, ccw, feed, .. } => {
                    let radial = xy(at) - center;
                    let sweep = arc_sweep(at, to, center, ccw) * f;
                    let q = center + Vec2::from_angle(radial.angle() + sweep) * radial.len();
                    out.push(Move::Arc { to: Vec3::new(q.x, q.y, z), center, ccw, feed });
                }
                _ => {}
            }
        }
        break;
    }
    out
}

/// A closed run at constant depth, started in the middle of its longest straight move (or of its
/// first arc when it has none): a lead meets the wall best away from a corner, where a tangent
/// lead on the inside of the contour has room.
pub(crate) fn rotate_to_middle(start: Vec3, run: &[Move]) -> Option<(Vec3, Vec<Move>)> {
    let z = start.z;
    let mut at = start;
    let mut best: Option<(usize, f64)> = None;
    for (i, m) in run.iter().enumerate() {
        let len = match *m {
            Move::Feed { to, .. } => xy(at).dist(xy(to)),
            Move::Arc { to, center, ccw, .. } => 0.5 * (xy(at) - center).len() * arc_sweep(at, to, center, ccw).abs() * 1e-3,
            _ => return None,
        };
        let to = m.target()?;
        if (to.z - z).abs() > 1e-9 {
            return None;
        }
        if best.is_none_or(|(_, b)| len > b) {
            best = Some((i, len));
        }
        at = to;
    }
    let (k, _) = best?;
    let mut from = start;
    for m in run.iter().take(k) {
        from = m.target()?;
    }
    let m = *run.get(k)?;
    let (mid, first, second) = match m {
        Move::Feed { to, feed } => {
            let mid = Vec3::new((from.x + to.x) * 0.5, (from.y + to.y) * 0.5, z);
            (mid, Move::Feed { to: mid, feed }, Move::Feed { to, feed })
        }
        Move::Arc { to, center, ccw, feed } => {
            let radial = xy(from) - center;
            let q = center + Vec2::from_angle(radial.angle() + arc_sweep(from, to, center, ccw) * 0.5) * radial.len();
            let mid = Vec3::new(q.x, q.y, z);
            (mid, Move::Arc { to: mid, center, ccw, feed }, Move::Arc { to, center, ccw, feed })
        }
        _ => return None,
    };
    let mut out = vec![second];
    out.extend(run.iter().skip(k + 1).copied());
    out.extend(run.iter().take(k).copied());
    out.push(first);
    Some((mid, out))
}

/// Total XY length of the cutting moves of `run`.
pub(crate) fn run_length(start: Vec3, run: &[Move]) -> f64 {
    let mut at = start;
    let mut total = 0.0;
    for m in run {
        match *m {
            Move::Feed { to, .. } => {
                total += xy(at).dist(xy(to));
                at = to;
            }
            Move::Arc { to, center, ccw, .. } => {
                total += (xy(at) - center).len() * arc_sweep(at, to, center, ccw).abs();
                at = to;
            }
            _ => {}
        }
    }
    total
}

/// Whether the tool is on the left of the direction of travel at the start of `run`: the side
/// where `tool_side` scores higher for a point a little off the path (`fallback_left` when they
/// score the same).
pub(crate) fn tool_side(start: Vec3, run: &[Move], tool_side: &dyn Fn(Vec2) -> f64, fallback_left: bool) -> Result<bool> {
    let Some(first) = run.first() else { return invalid("a contour run has no moves") };
    let t = tangent_start(start, first)?;
    let (l, r) = (tool_side(xy(start) + t.perp() * 0.05), tool_side(xy(start) - t.perp() * 0.05));
    Ok(if (l - r).abs() < 1e-9 { fallback_left } else { l > r })
}

fn step_move(step: Step, z: f64, feed: f64) -> Move {
    match step {
        Step::Line(to) => Move::Feed { to: to.extend(z), feed },
        Step::Arc { to, center, ccw } => Move::Arc { to: to.extend(z), center, ccw, feed },
    }
}

/// Appends the whole way of the tool for one run: down at the lead start, the lead-in, `run`
/// (cutting moves from `start`), the overlap past the start of a closed run, the lead-out, and
/// up to the retract height. `left`: the tool is on the left of the direction of travel.
/// `pos` is where the tool is before (and after).
pub(crate) fn plan_run(
    set: &LeadSetup,
    pos: &mut Option<Vec3>,
    out: &mut Vec<Move>,
    start: Vec3,
    run: &[Move],
    closed: bool,
    left: bool,
    notes: &mut Vec<String>,
) -> Result<()> {
    // Closed runs with a lead-in start where the lead has room.
    let rotated = if closed && set.lead_in.kind != LeadKind::None { rotate_to_middle(start, run) } else { None };
    let (start, run) = match &rotated {
        Some((s, r)) => (*s, r.as_slice()),
        None => (start, run),
    };
    let (Some(first), Some(last)) = (run.first(), run.last()) else { return invalid("a contour run has no moves") };
    let h = &set.cut.heights;
    let control = set.control.is_some();
    let t0 = tangent_start(start, first)?;
    let mut prev = start;
    for m in run.iter().take(run.len().saturating_sub(1)) {
        if let Some(to) = m.target() {
            prev = to;
        }
    }
    let end = last.target().unwrap_or(start);
    let mut t1 = tangent_end(prev, last)?;
    let z_end = end.z;

    // The overlap past the start of a closed contour.
    let mut over: Vec<Move> = Vec::new();
    if closed && set.overlap > 1e-9 {
        let total = run_length(start, run);
        over = prefix(start, run, set.overlap.min(total * 0.98), z_end);
        if let Some(l) = over.last() {
            let mut before = end;
            for m in over.iter().take(over.len().saturating_sub(1)) {
                if let Some(to) = m.target() {
                    before = to;
                }
            }
            t1 = tangent_end(before, l)?;
        }
    }
    let out_point = xy(over.iter().rev().find_map(Move::target).unwrap_or(end));

    let side = |t: Vec2| if left { t.perp() } else { -t.perp() };
    let (n0, n1) = (side(t0), side(t1));
    let leave = set.lead_out.kind;
    let entry = fit_lead(
        "lead-in",
        set.lead_in,
        control,
        set.radius,
        set.allowed,
        |scale| lead_in_shape(set.lead_in, scale, xy(start), t0, n0, left, control, set.radius),
        notes,
    )?;
    let exit = if leave == LeadKind::None {
        None
    } else {
        fit_lead(
            "lead-out",
            set.lead_out,
            control,
            set.radius,
            set.allowed,
            |scale| lead_out_shape(set.lead_out, scale, out_point, t1, n1, left, control, set.radius),
            notes,
        )?
    };

    // Down to where the first move starts.
    let (cut_feed, plunge) = (set.cut.feeds.cut, set.cut.feeds.plunge);
    let at = entry.as_ref().map_or(xy(start), |s| s.start);
    match *pos {
        None => {
            out.push(Move::Rapid { to: at.extend(h.clearance) });
            out.push(Move::Rapid { to: at.extend(h.retract) });
        }
        Some(p) => {
            let lift = p.z.max(h.retract);
            if xy(p).dist(at) > 1e-9 {
                if p.z < h.retract - 1e-9 {
                    out.push(Move::Rapid { to: Vec3::new(p.x, p.y, h.retract) });
                }
                out.push(Move::Rapid { to: at.extend(lift) });
                if lift > h.retract + 1e-9 {
                    out.push(Move::Rapid { to: at.extend(h.retract) });
                }
            } else if p.z > h.retract + 1e-9 {
                out.push(Move::Rapid { to: at.extend(h.retract) });
            }
        }
    }
    out.push(Move::Feed { to: at.extend(start.z), feed: plunge });

    if let (Some(shape), Some(d)) = (&entry, set.control) {
        out.push(Move::Compensate { mode: if left { CompMode::Left } else { CompMode::Right }, d });
        let _ = shape;
    }
    if let Some(shape) = &entry {
        for step in &shape.steps {
            out.push(step_move(*step, start.z, cut_feed));
        }
    }
    out.extend(run.iter().copied());
    out.extend(over);
    let mut last_xy = out_point;
    if let Some(shape) = &exit {
        let n = shape.steps.len();
        for (k, step) in shape.steps.iter().enumerate() {
            if control && k + 1 == n {
                out.push(Move::Compensate { mode: CompMode::Off, d: 0 });
            }
            out.push(step_move(*step, z_end, cut_feed));
        }
        last_xy = shape.end();
    } else if control {
        return Err(CamError::Invalid("compensation in the controller needs a lead-out".into()));
    }
    out.push(Move::Rapid { to: last_xy.extend(h.retract.max(z_end)) });
    *pos = Some(last_xy.extend(h.retract.max(z_end)));
    Ok(())
}

/// The runs of cutting moves in a path the translator wrote for one depth level: each is the
/// position the tool had before it and its moves; plunges, rises and travel between them are
/// left out (the lead planner writes its own).
pub(crate) fn split_runs(chunk: &[Move]) -> Vec<(Vec3, Vec<Move>)> {
    let mut runs: Vec<(Vec3, Vec<Move>)> = Vec::new();
    let mut open = false;
    let mut at: Option<Vec3> = None;
    for m in chunk {
        let cutting = match (*m, at) {
            (Move::Arc { .. }, _) => true,
            (Move::Feed { to, .. }, Some(p)) => xy(p).dist(xy(to)) > 1e-9,
            _ => false,
        };
        if cutting {
            if !open {
                if let Some(p) = at {
                    runs.push((p, Vec::new()));
                    open = true;
                }
            }
            if let Some((_, moves)) = runs.last_mut() {
                moves.push(*m);
            }
        } else if m.target().is_some() {
            open = false;
        }
        if let Some(to) = m.target() {
            at = Some(to);
        }
    }
    runs
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::{Feeds, Heights};

    fn cut() -> Cut {
        Cut {
            heights: Heights { clearance: 10.0, retract: 2.0, top: 0.0, bottom: -1.0 },
            feeds: Feeds { cut: 600.0, plunge: 200.0 },
            stepdown: 1.0,
            link: Default::default(),
        }
    }

    #[test]
    fn arc_lead_in_is_tangent_and_on_the_tool_side() {
        let set_cut = cut();
        let allowed = |_: Vec2| true;
        let set = LeadSetup {
            lead_in: Lead { kind: LeadKind::Arc, size: 3.0, extension: 0.0 },
            lead_out: Lead::default(),
            overlap: 0.0,
            radius: 3.0,
            control: None,
            cut: &set_cut,
            allowed: &allowed,
        };
        // A straight cut along +X at y = 0, the tool on the left (+Y).
        let start = Vec3::new(0.0, 0.0, -1.0);
        let run = [Move::Feed { to: Vec3::new(10.0, 0.0, -1.0), feed: 600.0 }];
        let (mut pos, mut out, mut notes) = (None, Vec::new(), Vec::new());
        plan_run(&set, &mut pos, &mut out, start, &run, false, true, &mut notes).unwrap();
        // The arc ends at the start, coming from y = 3 and x = -3, centre (0, 3), ccw.
        let arc = out.iter().find_map(|m| if let Move::Arc { to, center, ccw, .. } = m { Some((*to, *center, *ccw)) } else { None });
        let (to, center, ccw) = arc.unwrap();
        assert!(ccw && center.dist(Vec2::new(0.0, 3.0)) < 1e-9 && Vec2::new(to.x, to.y).dist(Vec2::new(0.0, 0.0)) < 1e-9);
        // The plunge is at the lead start, not on the wall.
        let plunge = out.iter().find_map(|m| if let Move::Feed { to, feed } = m { (*feed == 200.0).then_some(*to) } else { None }).unwrap();
        assert!(Vec2::new(plunge.x, plunge.y).dist(Vec2::new(-3.0, 3.0)) < 1e-9);
        // Tangent continuity: the radius to the arc's end is square to the first cut move.
        let radial = Vec2::new(to.x, to.y) - center;
        assert!(radial.dot(Vec2::new(1.0, 0.0)).abs() < 1e-9);
        // Every point of the lead is on the left of the cut line.
        let samples = lead_in_shape(set.lead_in, 1.0, Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0), true, false, 3.0).samples();
        assert!(samples.iter().all(|p| p.y >= -1e-9));
        assert!(notes.is_empty());
    }

    #[test]
    fn a_lead_that_does_not_fit_is_shrunk_or_dropped() {
        let set_cut = cut();
        // Only the half plane y >= 0 and x >= -1.0 is free.
        let allowed = |p: Vec2| p.y >= -1e-9 && p.x >= -1.0;
        let set = LeadSetup {
            lead_in: Lead { kind: LeadKind::Arc, size: 3.0, extension: 0.0 },
            lead_out: Lead::default(),
            overlap: 0.0,
            radius: 1.0,
            control: None,
            cut: &set_cut,
            allowed: &allowed,
        };
        let start = Vec3::new(0.0, 0.0, -1.0);
        let run = [Move::Feed { to: Vec3::new(10.0, 0.0, -1.0), feed: 600.0 }];
        let (mut pos, mut out, mut notes) = (None, Vec::new(), Vec::new());
        plan_run(&set, &mut pos, &mut out, start, &run, false, true, &mut notes).unwrap();
        assert_eq!(notes.len(), 1, "{notes:?}");
        assert!(notes[0].contains("smaller"));
        let plunge = out.iter().find_map(|m| if let Move::Feed { to, feed } = m { (*feed == 200.0).then_some(*to) } else { None }).unwrap();
        assert!(plunge.x >= -1.0 - 1e-9 && plunge.y > 0.0);
    }

    #[test]
    fn control_compensation_wraps_the_leads_and_refuses_small_ones() {
        let set_cut = cut();
        let allowed = |_: Vec2| true;
        let mut set = LeadSetup {
            lead_in: Lead { kind: LeadKind::Arc, size: 4.0, extension: 0.0 },
            lead_out: Lead { kind: LeadKind::Linear, size: 4.0, extension: 0.0 },
            overlap: 0.0,
            radius: 3.0,
            control: Some(7),
            cut: &set_cut,
            allowed: &allowed,
        };
        assert!(set.validate().is_ok());
        let start = Vec3::new(0.0, 0.0, -1.0);
        let run = [Move::Feed { to: Vec3::new(10.0, 0.0, -1.0), feed: 600.0 }];
        let (mut pos, mut out, mut notes) = (None, Vec::new(), Vec::new());
        plan_run(&set, &mut pos, &mut out, start, &run, false, true, &mut notes).unwrap();
        let comp: Vec<CompMode> = out.iter().filter_map(|m| if let Move::Compensate { mode, .. } = m { Some(*mode) } else { None }).collect();
        assert_eq!(comp, vec![CompMode::Left, CompMode::Off]);
        // The first move after switching on is a straight line, and so is the one that switches off.
        let on = out.iter().position(|m| matches!(m, Move::Compensate { mode: CompMode::Left, .. })).unwrap();
        assert!(matches!(out[on + 1], Move::Feed { .. }));
        let off = out.iter().position(|m| matches!(m, Move::Compensate { mode: CompMode::Off, .. })).unwrap();
        assert!(matches!(out[off + 1], Move::Feed { .. }));
        set.lead_in.size = 2.0;
        assert!(set.validate().is_err());
        set.lead_in.size = 4.0;
        set.lead_out.kind = LeadKind::None;
        assert!(set.validate().is_err());
    }
}
