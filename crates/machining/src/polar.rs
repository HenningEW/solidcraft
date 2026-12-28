//! Polar output: the path of a plane square to the turning axis, as a radial axis and a rotary one.
//!
//! A tool that stands parallel to the axis of a turned workpiece reaches a point `(x, y)` of the end face
//! when the radial axis is at `r = hypot(x, y)` and the rotary axis (C) at `atan2(y, x)`. This turns a
//! Cartesian path into moves whose coordinates are `(radius, C in degrees, Z)`, the way the path of a
//! cylinder is given (see [`crate::DrivenMode::Polar`]). Nothing here knows how a control writes it: the
//! post gets the moves and the name of the mode.
//!
//! A straight line of the plane is not a straight line in `(r, C)`: the control interpolates the two axes
//! linearly, so a long line is cut into pieces until each piece, run linearly in `(r, C)`, stays within the
//! tolerance of the true line. Arcs are cut into chords first (at most a quarter turn each), then handled
//! like lines. Rapids are treated like cuts: a rapid that sweeps round the axis would otherwise swing the tool
//! through the work. The angle is continued across a half turn and never wraps (it may run past 360 degrees
//! where the path goes round), so no move spins the long way round.
//!
//! The angle is not defined on the axis, and near it the rotary axis would have to spin without end: a move
//! that comes closer than the clearance is refused, except one that starts or ends exactly on the axis (a
//! radial move, or a hole drilled on the axis, where only Z changes).

use cad_geom::det;
use cad_values::{Vec2, Vec3};

use crate::path::{MAX_MOVES, Move, Toolpath, arc_sweep};
use crate::{CamError, Result, invalid};

/// A point nearer the axis than this lies on it (mm).
const ON_AXIS: f64 = 1.0e-6;
/// Deepest halving of one line before the tolerance is given up as unreachable.
const MAX_DEPTH: u32 = 24;
/// Most pieces one arc is cut into.
const MAX_ARC_PIECES: usize = 100_000;

/// What the conversion is asked.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PolarSpec {
    /// How far the written path may be from the true one (mm).
    pub tolerance: f64,
    /// Moves closer to the axis than this are refused (mm).
    pub axis_clearance: f64,
    /// The angle (degrees) the rotary axis stands at before the path; the first angle is continued from it. `None`: the first point's own.
    pub start_angle: Option<f64>,
    /// The travel of the rotary axis (degrees); `None`: it turns without end.
    pub range: Option<(f64, f64)>,
}

impl PolarSpec {
    /// A spec with `tolerance`, the usual clearance from the axis, no start angle and an endless axis.
    pub fn new(tolerance: f64) -> PolarSpec {
        PolarSpec { tolerance, axis_clearance: 0.05, start_angle: None, range: None }
    }

    fn check(&self) -> Result<()> {
        let ok = |v: f64, lo: f64, hi: f64| v.is_finite() && v >= lo && v <= hi;
        if !ok(self.tolerance, 1.0e-6, 10.0) || !ok(self.axis_clearance, 1.0e-6, 100.0) {
            return invalid("the polar tolerance is 0.000001 to 10 mm and the clearance from the axis 0.000001 to 100 mm");
        }
        if self.start_angle.is_some_and(|a| !ok(a, -1.0e6, 1.0e6)) {
            return invalid("the start angle of the rotary axis must be a finite number of degrees");
        }
        if self.range.is_some_and(|(a, b)| !(ok(a, -1.0e6, 1.0e6) && ok(b, -1.0e6, 1.0e6) && a <= b)) {
            return invalid("the travel of the rotary axis is a least and a greatest angle in degrees");
        }
        Ok(())
    }
}

/// A path in polar coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct PolarPath {
    /// The moves with `x` the radius, `y` the C angle in degrees and `z` as it was.
    pub path: Toolpath,
    /// The angle of the first move.
    pub first_angle: Option<f64>,
    /// The least and the greatest angle the path reaches.
    pub lowest_angle: f64,
    pub highest_angle: f64,
}

#[derive(Clone, Copy)]
enum Kind {
    Rapid,
    Feed(f64),
}

impl Kind {
    fn make(self, to: Vec3) -> Move {
        match self {
            Kind::Rapid => Move::Rapid { to },
            Kind::Feed(feed) => Move::Feed { to, feed },
        }
    }
}

/// `a` as an angle in (-180, 180] degrees.
fn wrap180(a: f64) -> f64 {
    let mut x = a % 360.0;
    if x > 180.0 {
        x -= 360.0;
    } else if x <= -180.0 {
        x += 360.0;
    }
    x
}

fn angle_deg(x: f64, y: f64) -> f64 {
    det::atan2(y, x).to_degrees()
}

fn radius(x: f64, y: f64) -> f64 {
    det::hypot(x, y)
}

/// Whether the straight move `from` to `to` (X, Y, Z in the plane) keeps off the axis: it comes no closer than `clearance`, or it starts
/// or ends on the axis (then it is radial, or only Z changes there). Used for the Cartesian output of a face too (a control's polar mode
/// cannot go through the centre either).
pub(crate) fn check_segment(from: [f64; 3], to: [f64; 3], clearance: f64) -> Result<()> {
    if radius(from[0], from[1]) < ON_AXIS || radius(to[0], to[1]) < ON_AXIS {
        return Ok(());
    }
    let (dx, dy) = (to[0] - from[0], to[1] - from[1]);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 0.0 { (-(from[0] * dx + from[1] * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
    let d = radius(from[0] + t * dx, from[1] + t * dy);
    if d < clearance {
        return Err(CamError::Unsafe(format!(
            "a move comes within {d:.3} mm of the turning axis (from X{:.3} Y{:.3} to X{:.3} Y{:.3}): the angle of the rotary axis is not defined there and the control cannot interpolate through the centre; keep the path {clearance:.3} mm or more from the axis (or machine it in two halves)",
            from[0], from[1], to[0], to[1]
        )));
    }
    Ok(())
}

/// The points after `from` that follow the arc to `to` about `center` in chords whose sagitta is at most `tol` and whose sweep is at most a
/// quarter turn; the last is `to` itself. A helix changes Z in proportion.
pub(crate) fn arc_points(from: Vec3, to: Vec3, center: Vec2, ccw: bool, tol: f64) -> Result<Vec<Vec3>> {
    let (r0, r1) = (radius(from.x - center.x, from.y - center.y), radius(to.x - center.x, to.y - center.y));
    if !(r0.is_finite() && r1.is_finite()) || r0 < 1.0e-9 {
        return invalid("an arc needs a centre away from its start");
    }
    let sweep = arc_sweep(from, to, center, ccw);
    let a0 = det::atan2(from.y - center.y, from.x - center.x);
    // The largest sweep whose chord leaves the arc by `tol` or less: the sagitta r (1 - cos(sweep / 2)).
    let step = if tol < r0 { (2.0 * det::acos(1.0 - tol / r0)).min(std::f64::consts::FRAC_PI_2) } else { std::f64::consts::FRAC_PI_2 };
    let n = ((sweep.abs() / step.max(1.0e-6)).ceil() as usize).clamp(1, MAX_ARC_PIECES);
    let mut out = Vec::with_capacity(n);
    for k in 1..n {
        let u = k as f64 / n as f64;
        let (s, c) = det::sin_cos(a0 + sweep * u);
        let r = r0 + (r1 - r0) * u;
        out.push(Vec3::new(center.x + r * c, center.y + r * s, from.z + (to.z - from.z) * u));
    }
    out.push(to);
    Ok(out)
}

/// A straight line of the plane with the angle known along it.
struct Line {
    from: [f64; 3],
    to: [f64; 3],
    /// The angle the machine stands at where the line starts, and the line's own angle there (they differ by whole turns).
    c0: f64,
    phi0: f64,
}

impl Line {
    fn at(&self, t: f64) -> [f64; 3] {
        [0, 1, 2].map(|i| self.from[i] + (self.to[i] - self.from[i]) * t)
    }

    /// `(radius, continued angle)` at `t`. A straight line that misses the axis sweeps less than half a turn, so the nearest branch is right.
    fn polar(&self, t: f64) -> (f64, f64) {
        let p = self.at(t);
        (radius(p[0], p[1]), self.c0 + wrap180(angle_deg(p[0], p[1]) - self.phi0))
    }
}

/// Whether running `(r, C)` linearly between `t0` and `t1` keeps within `tol` of the line (checked at a quarter, a half and three quarters).
fn within(line: &Line, t0: f64, t1: f64, tol: f64) -> bool {
    let (ra, ca) = line.polar(t0);
    let (rb, cb) = line.polar(t1);
    [0.25, 0.5, 0.75].into_iter().all(|k| {
        let p = line.at(t0 + (t1 - t0) * k);
        let (r, c) = (ra + (rb - ra) * k, ca + (cb - ca) * k);
        let (s, co) = det::sin_cos(c.to_radians());
        radius(r * co - p[0], r * s - p[1]) <= tol
    })
}

/// The parameters of the vertices after `t0`, up to `t1`.
fn split(line: &Line, t0: f64, t1: f64, tol: f64, depth: u32, out: &mut Vec<f64>) -> Result<()> {
    if out.len() > MAX_MOVES {
        return Err(CamError::TooLarge("a path in polar coordinates has more than 2000000 moves".into()));
    }
    if within(line, t0, t1, tol) {
        out.push(t1);
        return Ok(());
    }
    if depth >= MAX_DEPTH {
        return Err(CamError::Unsafe("a move near the turning axis cannot be written in radius and angle within the tolerance".into()));
    }
    let mid = 0.5 * (t0 + t1);
    split(line, t0, mid, tol, depth + 1, out)?;
    split(line, mid, t1, tol, depth + 1, out)
}

struct Walker<'a> {
    spec: &'a PolarSpec,
    out: Vec<Move>,
    /// Where the tool is in the plane (X, Y, Z) and the angle the rotary axis stands at.
    pos: Option<[f64; 3]>,
    c: Option<f64>,
    first: Option<f64>,
    lo: f64,
    hi: f64,
}

impl Walker<'_> {
    fn push(&mut self, kind: Kind, r: f64, c: f64, z: f64) -> Result<()> {
        if self.out.len() >= MAX_MOVES {
            return Err(CamError::TooLarge("a path in polar coordinates has more than 2000000 moves".into()));
        }
        if let Some((a, b)) = self.spec.range
            && (c < a - 1.0e-9 || c > b + 1.0e-9)
        {
            return Err(CamError::Unsafe(format!(
                "the rotary axis would have to go to {c:.3} degrees, outside its travel of {a:.1} to {b:.1} degrees"
            )));
        }
        self.first.get_or_insert(c);
        self.lo = self.lo.min(c);
        self.hi = self.hi.max(c);
        self.out.push(kind.make(Vec3::new(r, c, z)));
        self.c = Some(c);
        Ok(())
    }

    /// The first point of the path: the angle is continued from the one the axis stands at.
    fn start(&mut self, kind: Kind, to: [f64; 3]) -> Result<()> {
        let r = radius(to[0], to[1]);
        let c = if r < ON_AXIS {
            self.c.unwrap_or(0.0)
        } else {
            let phi = angle_deg(to[0], to[1]);
            self.c.map_or(phi, |c0| c0 + wrap180(phi - c0))
        };
        self.push(kind, r, c, to[2])?;
        self.pos = Some(to);
        Ok(())
    }

    fn line(&mut self, kind: Kind, to: [f64; 3]) -> Result<()> {
        let Some(from) = self.pos else { return self.start(kind, to) };
        let c0 = self.c.unwrap_or(0.0);
        let (r0, r1) = (radius(from[0], from[1]), radius(to[0], to[1]));
        let (on0, on1) = (r0 < ON_AXIS, r1 < ON_AXIS);
        if on0 && on1 {
            // Only Z changes: the angle stays.
            self.push(kind, 0.0, c0, to[2])?;
        } else {
            check_segment(from, to, self.spec.axis_clearance)?;
            if on0 {
                // Leaving the axis: turn on the spot to the line's angle, then run out along the radius.
                let c1 = c0 + wrap180(angle_deg(to[0], to[1]) - c0);
                if (c1 - c0).abs() > 1.0e-9 {
                    self.push(kind, 0.0, c1, from[2])?;
                }
                self.push(kind, r1, c1, to[2])?;
            } else if on1 {
                self.push(kind, 0.0, c0, to[2])?;
            } else {
                let line = Line { from, to, c0, phi0: angle_deg(from[0], from[1]) };
                let mut ts = Vec::new();
                split(&line, 0.0, 1.0, 0.5 * self.spec.tolerance, 0, &mut ts)?;
                for t in ts {
                    let (r, c) = line.polar(t);
                    let p = line.at(t);
                    self.push(kind, r, c, p[2])?;
                }
                // The last vertex is the target: exact, not the sum of the steps.
                if let Some(Move::Rapid { to: v } | Move::Feed { to: v, .. }) = self.out.last_mut() {
                    v.z = to[2];
                }
            }
        }
        self.pos = Some(to);
        Ok(())
    }

    fn arc(&mut self, to: Vec3, center: Vec2, ccw: bool, feed: f64) -> Result<()> {
        let Some(from) = self.pos else { return invalid("an arc before the first positioning move") };
        for p in arc_points(Vec3::new(from[0], from[1], from[2]), to, center, ccw, 0.5 * self.spec.tolerance)? {
            self.line(Kind::Feed(feed), [p.x, p.y, p.z])?;
        }
        Ok(())
    }
}

fn finite3(v: Vec3) -> Result<[f64; 3]> {
    if [v.x, v.y, v.z].iter().all(|c| c.is_finite() && c.abs() <= 1.0e9) {
        Ok([v.x, v.y, v.z])
    } else {
        Err(CamError::Unsafe("a coordinate is not a finite number".into()))
    }
}

fn feed_of(feed: f64) -> Result<f64> {
    if feed > 0.0 && feed.is_finite() { Ok(feed) } else { Err(CamError::Unsafe("a feed is not above 0".into())) }
}

/// The path (X, Y, Z of a plane square to the turning axis, relative to the axis) as `(radius, C degrees, Z)` moves.
///
/// Dwells and speed changes stay where they are. Arcs become lines. The angle continues across half turns.
///
/// # Errors
/// A move that passes the axis closer than the clearance, an angle outside the rotary axis' travel, a compensation or a
/// turning move (they have no place in a polar path), numbers that are not finite.
pub fn to_polar(path: &Toolpath, spec: &PolarSpec) -> Result<PolarPath> {
    spec.check()?;
    let mut w = Walker { spec, out: Vec::new(), pos: None, c: spec.start_angle, first: None, lo: f64::INFINITY, hi: f64::NEG_INFINITY };
    for m in &path.moves {
        match *m {
            Move::Rapid { to } => w.line(Kind::Rapid, finite3(to)?)?,
            Move::Feed { to, feed } => w.line(Kind::Feed(feed_of(feed)?), finite3(to)?)?,
            Move::Arc { to, center, ccw, feed } => {
                finite3(to)?;
                if !(center.x.abs() <= 1.0e9 && center.y.abs() <= 1.0e9) {
                    return Err(CamError::Unsafe("an arc centre is not a finite number".into()));
                }
                w.arc(to, center, ccw, feed_of(feed)?)?;
            }
            Move::Dwell { .. } | Move::Spindle { .. } => w.out.push(*m),
            Move::Compensate { .. } => {
                return invalid("the control's cutter compensation cannot be used on a path in polar coordinates: compensate in SolidCraft");
            }
            Move::ArcXz { .. } | Move::Thread { .. } => return invalid("a turning move has no place in a path of the end face"),
        }
    }
    let (lo, hi) = if w.first.is_some() { (w.lo, w.hi) } else { (0.0, 0.0) };
    Ok(PolarPath { path: Toolpath { moves: w.out }, first_angle: w.first, lowest_angle: lo, highest_angle: hi })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn path(moves: Vec<Move>) -> Toolpath {
        Toolpath { moves }
    }

    /// The point of the plane a `(radius, angle)` move stands for.
    fn cart(m: &Move) -> (f64, f64) {
        let to = m.target().unwrap();
        let (s, c) = det::sin_cos(to.y.to_radians());
        (to.x * c, to.x * s)
    }

    /// The distance of `p` from the segment `a`-`b`.
    fn dist_to_segment(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let l2 = dx * dx + dy * dy;
        let t = if l2 > 0.0 { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
        det::hypot(a.0 + t * dx - p.0, a.1 + t * dy - p.1)
    }

    /// The largest distance between what the converted path runs (each piece linear in radius and angle, as the control interpolates it)
    /// and the original polyline, sampled densely: the definition of the tolerance, independent of how the pieces were found.
    fn worst_deviation(original: &[(f64, f64)], converted: &Toolpath) -> f64 {
        let mut worst = 0.0_f64;
        let mut prev: Option<Vec3> = None;
        for m in &converted.moves {
            let Some(to) = m.target() else { continue };
            if let (Some(a), true) = (prev, matches!(m, Move::Feed { .. } | Move::Rapid { .. })) {
                for k in 0..=40 {
                    let u = f64::from(k) / 40.0;
                    let (r, c) = (a.x + (to.x - a.x) * u, a.y + (to.y - a.y) * u);
                    let (sn, cs) = det::sin_cos(c.to_radians());
                    let p = (r * cs, r * sn);
                    let d = original.windows(2).map(|w| dist_to_segment(p, w[0], w[1])).fold(f64::INFINITY, f64::min);
                    worst = worst.max(d);
                }
            }
            prev = Some(to);
        }
        worst
    }

    /// The line x = 10 from y = 0 to y = 10 goes from r 10, angle 0 to r 14.1421, angle 45. Its middle (10, 5) is at r 11.18, 26.565 degrees,
    /// while the linear middle of the two ends is r 12.07, 22.5 degrees, which is the point (11.15, 4.62): 0.41 mm off. So it is split, and every
    /// piece stays within the tolerance (here 0.01 mm), the ends and the vertices are exact.
    #[test]
    fn a_line_is_split_until_the_pieces_run_within_the_tolerance() {
        let p = path(vec![Move::Rapid { to: at(10.0, 0.0, 5.0) }, Move::Feed { to: at(10.0, 10.0, 5.0), feed: 300.0 }]);
        let out = to_polar(&p, &PolarSpec::new(0.01)).unwrap();
        assert!(out.path.moves.len() > 3, "{:?}", out.path.moves.len());
        let first = out.path.moves[0].target().unwrap();
        assert!((first.x - 10.0).abs() < 1e-9 && first.y.abs() < 1e-9 && (first.z - 5.0).abs() < 1e-12);
        let last = out.path.moves.last().unwrap().target().unwrap();
        assert!((last.x - 200.0_f64.sqrt()).abs() < 1e-9 && (last.y - 45.0).abs() < 1e-9, "{last:?}");
        for m in &out.path.moves[1..] {
            assert!(matches!(m, Move::Feed { feed, .. } if *feed == 300.0), "every piece keeps the feed: {m:?}");
            let (x, _) = cart(m);
            assert!((x - 10.0).abs() < 1e-9, "the vertices lie on the line: {x}");
        }
        assert!(worst_deviation(&[(10.0, 0.0), (10.0, 10.0)], &out.path) <= 0.01 + 1e-9);
        // A looser tolerance needs fewer pieces.
        let loose = to_polar(&p, &PolarSpec::new(0.5)).unwrap();
        assert!(loose.path.moves.len() < out.path.moves.len());
        assert!(worst_deviation(&[(10.0, 0.0), (10.0, 10.0)], &loose.path) <= 0.5 + 1e-9);
    }

    /// The angle is continued: (-10, 1) is at 174.2894 degrees, (-10, -1) at -174.2894 = 185.7106, not 174 and then a jump of -348.
    #[test]
    fn the_angle_runs_past_a_half_turn_and_never_wraps() {
        let p = path(vec![Move::Rapid { to: at(-10.0, 1.0, 0.0) }, Move::Feed { to: at(-10.0, -1.0, 0.0), feed: 100.0 }]);
        let out = to_polar(&p, &PolarSpec::new(0.01)).unwrap();
        let angles: Vec<f64> = out.path.moves.iter().map(|m| m.target().unwrap().y).collect();
        assert!((angles[0] - 174.2894).abs() < 1e-3, "{angles:?}");
        assert!((angles.last().unwrap() - 185.7106).abs() < 1e-3, "{angles:?}");
        assert!(angles.windows(2).all(|w| w[1] >= w[0]), "{angles:?}");
        assert!((out.highest_angle - 185.7106).abs() < 1e-3 && (out.lowest_angle - 174.2894).abs() < 1e-3);
        // Continued from the angle the axis stands at: the first point at 0 degrees with the axis at 350 is 360, not 0.
        let from = path(vec![Move::Rapid { to: at(10.0, 0.0, 0.0) }]);
        let spec = PolarSpec { start_angle: Some(350.0), ..PolarSpec::new(0.01) };
        assert!((to_polar(&from, &spec).unwrap().first_angle.unwrap() - 360.0).abs() < 1e-9);
    }

    /// A half circle of radius 5 about the axis, then the other half: the angle goes to 180 and on to 360 (a second half turn the same way).
    #[test]
    fn a_circle_round_the_axis_stays_at_its_radius_and_the_angle_counts_on() {
        let p = path(vec![
            Move::Rapid { to: at(5.0, 0.0, 0.0) },
            Move::Arc { to: at(-5.0, 0.0, 0.0), center: Vec2::new(0.0, 0.0), ccw: true, feed: 200.0 },
            Move::Arc { to: at(5.0, 0.0, 0.0), center: Vec2::new(0.0, 0.0), ccw: true, feed: 200.0 },
        ]);
        let out = to_polar(&p, &PolarSpec::new(0.01)).unwrap();
        let moves = &out.path.moves;
        assert!(moves.len() > 20);
        let angles: Vec<f64> = moves.iter().map(|m| m.target().unwrap().y).collect();
        assert!(angles.windows(2).all(|w| w[1] >= w[0] - 1e-12), "monotone: {angles:?}");
        assert!((angles.last().unwrap() - 360.0).abs() < 1e-9, "{:?}", angles.last());
        assert!(angles.iter().any(|a| (a - 180.0).abs() < 1e-9), "the half-way vertex is at 180");
        for m in moves {
            let r = m.target().unwrap().x;
            assert!(r > 5.0 - 0.01 && r < 5.0 + 1e-9, "the radius stays: {r}");
        }
        // Clockwise the other way round: -360.
        let cw = path(vec![
            Move::Rapid { to: at(5.0, 0.0, 0.0) },
            Move::Arc { to: at(-5.0, 0.0, 0.0), center: Vec2::new(0.0, 0.0), ccw: false, feed: 200.0 },
        ]);
        let last = to_polar(&cw, &PolarSpec::new(0.01)).unwrap().path.moves.last().unwrap().target().unwrap();
        assert!((last.y + 180.0).abs() < 1e-9, "{last:?}");
    }

    /// A rectangle off the axis, round the corners: whatever the pieces, the converted path stays within the tolerance of the rectangle.
    #[test]
    fn a_rectangle_off_the_axis_stays_within_the_tolerance() {
        let corners = [(20.0, -5.0), (30.0, -5.0), (30.0, 5.0), (20.0, 5.0), (20.0, -5.0)];
        let mut moves = vec![Move::Rapid { to: at(20.0, -5.0, 3.0) }];
        moves.extend(corners[1..].iter().map(|c| Move::Feed { to: at(c.0, c.1, 3.0), feed: 400.0 }));
        let out = to_polar(&path(moves), &PolarSpec::new(0.005)).unwrap();
        assert!(worst_deviation(&corners, &out.path) <= 0.005 + 1e-9);
        // The first and last points are the corner, exactly.
        let (a, b) = (cart(&out.path.moves[0]), cart(out.path.moves.last().unwrap()));
        assert!((a.0 - 20.0).abs() < 1e-9 && (a.1 + 5.0).abs() < 1e-9 && (b.0 - 20.0).abs() < 1e-9 && (b.1 + 5.0).abs() < 1e-9, "{a:?} {b:?}");
    }

    /// Through the centre is refused (the angle flips by half a turn); to it and from it along a radius is the way a hole on the axis is reached;
    /// a move that only changes Z on the axis keeps the angle; leaving the axis turns on the spot first.
    #[test]
    fn the_axis_is_passed_never_but_reached_and_left_along_a_radius() {
        let through = path(vec![Move::Rapid { to: at(-5.0, 0.0, 0.0) }, Move::Feed { to: at(5.0, 0.0, 0.0), feed: 100.0 }]);
        let e = to_polar(&through, &PolarSpec::new(0.01)).unwrap_err().to_string();
        assert!(e.contains("axis"), "{e}");
        let near = path(vec![Move::Rapid { to: at(-5.0, 0.03, 0.0) }, Move::Feed { to: at(5.0, 0.03, 0.0), feed: 100.0 }]);
        assert!(to_polar(&near, &PolarSpec::new(0.01)).is_err(), "0.03 mm from the axis is closer than the clearance");
        let drill = path(vec![
            Move::Rapid { to: at(10.0, 0.0, 20.0) },
            Move::Rapid { to: at(0.0, 0.0, 20.0) },
            Move::Feed { to: at(0.0, 0.0, 5.0), feed: 50.0 },
            Move::Rapid { to: at(0.0, 0.0, 20.0) },
            Move::Rapid { to: at(0.0, 10.0, 20.0) },
        ]);
        let out = to_polar(&drill, &PolarSpec::new(0.01)).unwrap();
        let got: Vec<(f64, f64, f64)> = out.path.moves.iter().map(|m| m.target().unwrap()).map(|t| (t.x, t.y, t.z)).collect();
        assert_eq!(got, vec![(10.0, 0.0, 20.0), (0.0, 0.0, 20.0), (0.0, 0.0, 5.0), (0.0, 0.0, 20.0), (0.0, 90.0, 20.0), (10.0, 90.0, 20.0)]);
        assert!(matches!(out.path.moves[2], Move::Feed { feed, .. } if feed == 50.0) && matches!(out.path.moves[4], Move::Rapid { .. }));
    }

    /// The rotary axis' travel is checked: a path that needs 180 degrees on an axis that goes to 90 is refused with the angle named.
    #[test]
    fn a_limited_rotary_axis_refuses_what_it_cannot_reach() {
        let p = path(vec![
            Move::Rapid { to: at(10.0, 0.0, 0.0) },
            Move::Feed { to: at(0.0, 10.0, 0.0), feed: 100.0 },
            Move::Feed { to: at(-10.0, 0.5, 0.0), feed: 100.0 },
        ]);
        let limited = PolarSpec { range: Some((-90.0, 90.0)), ..PolarSpec::new(0.01) };
        let e = to_polar(&p, &limited).unwrap_err().to_string();
        assert!(e.contains("degrees") && e.contains("travel"), "{e}");
        assert!(to_polar(&p, &PolarSpec { range: Some((-10.0, 200.0)), ..PolarSpec::new(0.01) }).is_ok());
    }

    #[test]
    fn dwells_and_speeds_stay_and_what_has_no_place_here_is_refused() {
        let p = path(vec![
            Move::Rapid { to: at(10.0, 0.0, 5.0) },
            Move::Spindle { rpm: 2000.0 },
            Move::Dwell { seconds: 0.5 },
            Move::Feed { to: at(10.0, 0.0, 0.0), feed: 60.0 },
        ]);
        let out = to_polar(&p, &PolarSpec::new(0.01)).unwrap();
        assert_eq!(out.path.moves.len(), 4);
        assert!(
            matches!(out.path.moves[1], Move::Spindle { rpm } if rpm == 2000.0)
                && matches!(out.path.moves[2], Move::Dwell { seconds } if seconds == 0.5)
        );
        let comp = path(vec![Move::Rapid { to: at(10.0, 0.0, 5.0) }, Move::Compensate { mode: crate::path::CompMode::Left, d: 1 }]);
        assert!(to_polar(&comp, &PolarSpec::new(0.01)).is_err());
        let turn = path(vec![Move::Rapid { to: at(10.0, 0.0, 5.0) }, Move::Thread { to: at(10.0, 0.0, 0.0), lead: 1.0 }]);
        assert!(to_polar(&turn, &PolarSpec::new(0.01)).is_err());
        assert_eq!(to_polar(&Toolpath::default(), &PolarSpec::new(0.01)).unwrap().first_angle, None);
    }

    #[test]
    fn hostile_input_is_an_error_never_a_panic() {
        let spec = PolarSpec::new(0.01);
        for bad in [f64::NAN, f64::INFINITY, 1.0e300] {
            let p = path(vec![Move::Rapid { to: at(bad, 0.0, 0.0) }]);
            assert!(to_polar(&p, &spec).is_err(), "{bad}");
            let p = path(vec![Move::Rapid { to: at(10.0, 0.0, 0.0) }, Move::Feed { to: at(10.0, 5.0, bad), feed: 10.0 }]);
            assert!(to_polar(&p, &spec).is_err(), "{bad}");
            let p = path(vec![
                Move::Rapid { to: at(10.0, 0.0, 0.0) },
                Move::Arc { to: at(0.0, 10.0, 0.0), center: Vec2::new(bad, 0.0), ccw: true, feed: 10.0 },
            ]);
            assert!(to_polar(&p, &spec).is_err(), "{bad}");
        }
        for feed in [0.0, -1.0, f64::NAN] {
            let p = path(vec![Move::Rapid { to: at(10.0, 0.0, 0.0) }, Move::Feed { to: at(10.0, 5.0, 0.0), feed }]);
            assert!(to_polar(&p, &spec).is_err(), "{feed}");
        }
        for tol in [0.0, -1.0, f64::NAN, 1.0e6] {
            assert!(to_polar(&Toolpath::default(), &PolarSpec::new(tol)).is_err(), "{tol}");
        }
        let arc_first = path(vec![Move::Arc { to: at(0.0, 10.0, 0.0), center: Vec2::new(0.0, 0.0), ccw: true, feed: 10.0 }]);
        assert!(to_polar(&arc_first, &spec).is_err());
    }
}
