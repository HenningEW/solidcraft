//! The limit of an operation: an area the tool must not leave. Every path an operation makes is
//! trimmed against it in one place, whatever the operation is, so the operations need no limit logic of
//! their own.
//!
//! Where the tool may stand depends on the tool's position to the limit:
//!
//! * `Inside`: the whole tool stays inside, the tool centre is at least a tool radius from the edge;
//! * `Center`: the tool centre stays inside, it may run on the edge;
//! * `Beyond`: the tool may go over the edge until it only just touches the area: the centre may be a
//!   tool radius outside.
//!
//! An edge can be marked open: it is no limit, the path runs over it. A point that breaks the rule is
//! allowed after all when the boundary piece nearest to it is open (a U-slot reaches out of the part
//! through its open end).
//!
//! A cut that leaves the area is cut at the edge (found by bisection, 40 steps), the tool rises to the
//! retract height and comes back at the next place inside, there it goes down at the plunge feed. Rapids
//! and settings (spindle) stay as they are.

use cad_values::{Region2, Seg2, Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::offset::Shape;
use crate::params::MAX_COORD;
use crate::path::{MAX_MOVES, Move, Toolpath, arc_sweep};
use crate::piece::Piece;
use crate::{Result, invalid};
use cad_geom::det::DetMath;

/// A point this much inside the rule still counts as keeping it (mm).
const SLACK: f64 = 1e-6;
/// Samples of a move are at most this far apart (mm); a narrower excursion is not seen.
const SAMPLE: f64 = 0.5;
/// How close the middle of a boundary piece must be to an open edge to be part of it (mm).
const OPEN_TOL: f64 = 0.02;

/// Where the tool may stand in relation to the edge of the limit.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ToolPosition {
    /// The whole tool stays inside.
    #[default]
    Inside,
    /// The tool centre stays inside.
    Center,
    /// The tool may go over the edge until it only touches the area.
    Beyond,
}

/// The area and what is asked of the tool in relation to it.
#[derive(Clone, Debug, Default)]
pub struct Limit {
    /// The outlines, work XY: one region per picked face or profile. Only the outer loops count.
    pub regions: Vec<Region2>,
    pub position: ToolPosition,
    /// Edges that are no limit: the path runs over them.
    pub open: Vec<Seg2>,
}

/// A limit worked out for one tool.
pub struct Gate {
    shape: Shape,
    /// How far inside the edge the tool centre must be (negative: it may be outside).
    need: f64,
    open: Vec<Piece>,
}

impl Limit {
    /// Prepares the limit for a tool of `radius`.
    pub fn gate(&self, radius: f64) -> Result<Gate> {
        if !(radius >= 0.0) || !radius.is_finite() {
            return invalid("the tool radius must be 0 or more");
        }
        let regions: Vec<Region2> = self.regions.iter().map(|r| Region2 { outer: r.outer.clone(), holes: Vec::new() }).collect();
        if regions.is_empty() {
            return invalid("the limit has no area");
        }
        let shape = Shape::from_regions(&regions, 0.01)?;
        let need = match self.position {
            ToolPosition::Inside => radius,
            ToolPosition::Center => 0.0,
            ToolPosition::Beyond => -radius,
        };
        let marks: Vec<Piece> = self.open.iter().filter_map(open_piece).collect();
        let open = shape.all_pieces().into_iter().filter(|piece| marks.iter().any(|m| m.dist(piece.point_at(0.5)) <= OPEN_TOL)).collect();
        Ok(Gate { shape, need, open })
    }
}

fn open_piece(seg: &Seg2) -> Option<Piece> {
    match *seg {
        Seg2::Line { a, b } => Some(Piece::Line { a, b }),
        Seg2::Arc { center, radius, start, sweep } => Some(Piece::Arc { c: center, r: radius, a0: start, sweep }),
        _ => None,
    }
}

impl Gate {
    /// Whether the tool centre may stand at `p`.
    pub fn allows(&self, p: Vec2) -> bool {
        let Some((d, piece)) = self.shape.nearest_piece(p) else { return false };
        let signed = if self.shape.inside(p, d.max(0.01)) { d } else { -d };
        signed >= self.need - SLACK || self.open.contains(&piece)
    }
}

/// What trimming did.
#[derive(Clone, Debug, PartialEq)]
pub struct Trimmed {
    pub path: Toolpath,
    /// Pieces of cutting moves that were left out.
    pub cut_off: usize,
    /// Times the tool came back down after leaving the area.
    pub returns: usize,
}

/// One cutting move as a curve in the parameter 0..1.
struct Curve {
    from: Vec3,
    to: Vec3,
    arc: Option<(Vec2, f64, f64, f64)>,
}

impl Curve {
    fn of(from: Vec3, m: &Move) -> Option<Curve> {
        match *m {
            Move::Feed { to, .. } => Some(Curve { from, to, arc: None }),
            Move::Arc { to, center, ccw, .. } => {
                let sweep = arc_sweep(from, to, center, ccw);
                let radial = Vec2::new(from.x, from.y) - center;
                Some(Curve { from, to, arc: Some((center, radial.len(), radial.angle(), sweep)) })
            }
            _ => None,
        }
    }

    fn at(&self, t: f64) -> Vec3 {
        let z = self.from.z + (self.to.z - self.from.z) * t;
        match self.arc {
            None => Vec3::new(self.from.x + (self.to.x - self.from.x) * t, self.from.y + (self.to.y - self.from.y) * t, z),
            Some((c, r, a0, sweep)) => {
                if t <= 0.0 {
                    return self.from;
                }
                if t >= 1.0 {
                    return self.to;
                }
                let q = c + Vec2::from_angle(a0 + sweep * t) * r;
                Vec3::new(q.x, q.y, z)
            }
        }
    }

    fn length(&self) -> f64 {
        match self.arc {
            None => self.from.dist(self.to),
            Some((_, r, _, sweep)) => (r * sweep.abs()).det_hypot(self.to.z - self.from.z),
        }
    }

    /// The move between `t0` and `t1`.
    fn part(&self, m: &Move, t1: f64) -> Move {
        let to = self.at(t1);
        match *m {
            Move::Arc { center, ccw, feed, .. } => Move::Arc { to, center, ccw, feed },
            Move::Feed { feed, .. } => Move::Feed { to, feed },
            other => other,
        }
    }
}

/// The parameter ranges of a move and whether the tool may be there.
fn ranges(gate: &Gate, curve: &Curve) -> Vec<(f64, f64, bool)> {
    let n = ((curve.length() / SAMPLE).ceil() as usize).clamp(1, 2048);
    let ok = |t: f64| {
        let p = curve.at(t);
        gate.allows(Vec2::new(p.x, p.y))
    };
    let mut out: Vec<(f64, f64, bool)> = Vec::new();
    let mut start = 0.0;
    let mut state = ok(0.0);
    let mut last = 0.0;
    for k in 1..=n {
        let t = k as f64 / n as f64;
        let now = ok(t);
        if now != state {
            let (mut lo, mut hi) = (last, t);
            for _ in 0..40 {
                let mid = 0.5 * (lo + hi);
                if ok(mid) == state {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            // Each piece ends on its own side of the edge.
            out.push((start, if state { lo } else { hi }, state));
            start = if state { hi } else { lo };
            state = now;
        }
        last = t;
    }
    out.push((start, 1.0, state));
    out
}

/// The path with every cut that leaves the limit cut off. Fails when nothing is left to cut.
/// `retract` is where the tool rises to between two places, `plunge` the feed of the way back down.
pub fn trim(path: &Toolpath, radius: f64, limit: &Limit, retract: f64, plunge: f64) -> Result<Trimmed> {
    if !(plunge > 0.0) || !retract.is_finite() || retract.abs() > MAX_COORD {
        return invalid("the limit needs a plunge feed above 0 and a retract height");
    }
    if path.moves.iter().any(|m| matches!(m, Move::Compensate { .. })) {
        return invalid("a limit cannot trim a path the control compensates (the path is not the tool centre)");
    }
    let gate = limit.gate(radius)?;
    let mut out: Vec<Move> = Vec::with_capacity(path.moves.len());
    let (mut at, mut tool): (Option<Vec3>, Option<Vec3>) = (None, None);
    let mut lifted = false;
    let (mut cut_off, mut returns, mut kept, mut cut_before) = (0usize, 0usize, 0usize, false);
    for m in &path.moves {
        match *m {
            Move::Rapid { to } => {
                if out.is_empty() || !lifted {
                    out.push(*m);
                    tool = Some(to);
                }
                at = Some(to);
            }
            Move::ArcXz { .. } | Move::Thread { .. } => return invalid("a limit cannot trim a turning path"),
            Move::Feed { to, .. } | Move::Arc { to, .. } => {
                let Some(from) = at else {
                    out.push(*m);
                    tool = Some(to);
                    at = Some(to);
                    continue;
                };
                let Some(curve) = Curve::of(from, m) else { continue };
                for (t0, t1, allowed) in ranges(&gate, &curve) {
                    if !allowed {
                        cut_off += 1;
                        if let Some(t) = tool.filter(|_| !lifted) {
                            let top = retract.max(t.z);
                            if t.z < top - 1e-9 {
                                out.push(Move::Rapid { to: Vec3::new(t.x, t.y, top) });
                            }
                            tool = Some(Vec3::new(t.x, t.y, top));
                            lifted = true;
                        }
                        continue;
                    }
                    let (a, b) = (curve.at(t0), curve.at(t1));
                    if a.dist(b) < 1e-9 {
                        continue;
                    }
                    let here = tool.is_some_and(|t| t.dist(a) < 1e-6);
                    if !here {
                        if let Some(t) = tool.filter(|_| !lifted) {
                            let top = retract.max(t.z);
                            if t.z < top - 1e-9 {
                                out.push(Move::Rapid { to: Vec3::new(t.x, t.y, top) });
                            }
                        }
                        let top = retract.max(a.z);
                        out.push(Move::Rapid { to: Vec3::new(a.x, a.y, top) });
                        if a.z < top - 1e-9 {
                            out.push(Move::Feed { to: a, feed: plunge });
                        }
                        if cut_before {
                            returns += 1;
                        }
                    }
                    lifted = false;
                    out.push(curve.part(m, t1));
                    tool = Some(b);
                    kept += 1;
                    cut_before = true;
                }
                at = Some(to);
            }
            Move::Dwell { .. } | Move::Spindle { .. } | Move::Compensate { .. } => out.push(*m),
        }
        if out.len() > MAX_MOVES {
            return Err(crate::CamError::TooLarge(format!("the toolpath has more than {MAX_MOVES} moves")));
        }
    }
    if kept == 0 && path.moves.iter().any(|m| matches!(m, Move::Feed { .. } | Move::Arc { .. })) {
        return invalid("the limit leaves nothing to cut: the whole path is outside it");
    }
    Ok(Trimmed { path: Toolpath { moves: out }, cut_off, returns })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square() -> Region2 {
        let pts = [Vec2::new(0.0, 0.0), Vec2::new(40.0, 0.0), Vec2::new(40.0, 30.0), Vec2::new(0.0, 30.0)];
        Region2 { outer: cad_values::Loop2::polygon(&pts), holes: Vec::new() }
    }

    fn line(x0: f64, x1: f64, y: f64) -> Toolpath {
        Toolpath {
            moves: vec![
                Move::Rapid { to: Vec3::new(x0, y, 10.0) },
                Move::Feed { to: Vec3::new(x0, y, -1.0), feed: 100.0 },
                Move::Feed { to: Vec3::new(x1, y, -1.0), feed: 500.0 },
            ],
        }
    }

    /// Length and X range of the cutting moves at depth -1.
    fn cutting(t: &Trimmed) -> (f64, f64, f64) {
        let mut pos = Vec3::new(0.0, 0.0, 0.0);
        let (mut len, mut lo, mut hi) = (0.0_f64, f64::MAX, f64::MIN);
        for m in &t.path.moves {
            if let Move::Feed { to, .. } = *m
                && (to.z + 1.0).abs() < 1e-9
                && (pos.z + 1.0).abs() < 1e-9
            {
                len += pos.dist(to);
                lo = lo.min(pos.x.min(to.x));
                hi = hi.max(pos.x.max(to.x));
            }
            if let Some(p) = m.target() {
                pos = p;
            }
        }
        (len, lo, hi)
    }

    fn limit(position: ToolPosition, open: Vec<Seg2>) -> Limit {
        Limit { regions: vec![square()], position, open }
    }

    #[test]
    fn the_tool_position_decides_how_far_the_centre_goes() {
        // A 6 mm tool (radius 3) on the line y = 15 through the square 0..40.
        for (position, lo, hi) in [(ToolPosition::Inside, 3.0, 37.0), (ToolPosition::Center, 0.0, 40.0), (ToolPosition::Beyond, -3.0, 43.0)] {
            let t = trim(&line(-10.0, 50.0, 15.0), 3.0, &limit(position, Vec::new()), 5.0, 100.0).unwrap();
            let (len, a, b) = cutting(&t);
            assert!((a - lo).abs() < 1e-5 && (b - hi).abs() < 1e-5 && (len - (hi - lo)).abs() < 1e-5, "{position:?}: {a} {b} {len}");
        }
    }

    #[test]
    fn an_open_edge_is_no_limit() {
        // The right edge x = 40 is open: the cut runs on to the end of the line, the left edge still holds.
        let open = vec![Seg2::Line { a: Vec2::new(40.0, 0.0), b: Vec2::new(40.0, 30.0) }];
        let t = trim(&line(-10.0, 60.0, 15.0), 3.0, &limit(ToolPosition::Inside, open), 5.0, 100.0).unwrap();
        let (len, a, b) = cutting(&t);
        assert!((a - 3.0).abs() < 1e-5 && (b - 60.0).abs() < 1e-5 && (len - 57.0).abs() < 1e-5, "{a} {b} {len}");
    }

    #[test]
    fn a_path_on_the_edge_survives() {
        let t = trim(&line(5.0, 35.0, 0.0), 3.0, &limit(ToolPosition::Center, Vec::new()), 5.0, 100.0).unwrap();
        assert_eq!(t.cut_off, 0);
        assert!((cutting(&t).0 - 30.0).abs() < 1e-9);
    }

    #[test]
    fn a_cut_that_leaves_comes_back_with_a_lift_and_a_plunge() {
        // Starts outside at x = -10, comes in at x = 3 (inside rule): rapid to the retract height above the entry, a plunge there.
        let t = trim(&line(-10.0, 20.0, 15.0), 3.0, &limit(ToolPosition::Inside, Vec::new()), 5.0, 100.0).unwrap();
        // Move 0 is the first rapid (kept), the plunge at x = -10 is cut off. The edge is found within SLACK (1e-6) of x = 3.
        let (Move::Rapid { to: up }, Move::Feed { to: down, feed }) = (t.path.moves[1], t.path.moves[2]) else { panic!("{:?}", t.path.moves) };
        assert!(
            (up.x - 3.0).abs() < 1e-5 && (up.y - 15.0).abs() < 1e-9 && (up.z - 5.0).abs() < 1e-9,
            "the rapid goes to the retract height 5, not the clearance 10: {up:?}"
        );
        assert!((down.x - up.x).abs() < 1e-12 && (down.z + 1.0).abs() < 1e-9 && feed == 100.0, "{down:?}");
        assert_eq!(t.returns, 0, "the first way down is no return");
    }

    #[test]
    fn an_arc_is_cut_at_the_edge_and_keeps_its_height() {
        // Arc about (40, 15), radius 10, from (50, 15) counter-clockwise 180 degrees to (30, 15), Z from 0 to -2.
        // The centre may run on x <= 40: from the top of the circle (90 degrees, z = -1) to the end.
        let arc = Toolpath {
            moves: vec![
                Move::Rapid { to: Vec3::new(50.0, 15.0, 10.0) },
                Move::Feed { to: Vec3::new(50.0, 15.0, 0.0), feed: 50.0 },
                Move::Arc { to: Vec3::new(30.0, 15.0, -2.0), center: Vec2::new(40.0, 15.0), ccw: true, feed: 300.0 },
            ],
        };
        let t = trim(&arc, 3.0, &limit(ToolPosition::Center, Vec::new()), 5.0, 100.0).unwrap();
        let last = t.path.moves.last().copied().unwrap();
        assert_eq!(last, Move::Arc { to: Vec3::new(30.0, 15.0, -2.0), center: Vec2::new(40.0, 15.0), ccw: true, feed: 300.0 });
        let entry = t.path.moves.iter().rev().find_map(|m| if let Move::Feed { to, .. } = m { Some(*to) } else { None }).unwrap();
        assert!((entry.x - 40.0).abs() < 1e-5 && (entry.y - 25.0).abs() < 1e-5 && (entry.z + 1.0).abs() < 1e-6, "{entry:?}");
    }

    #[test]
    fn a_boss_foot_in_the_face_does_not_limit() {
        // A hole loop in the picked face (the foot of a boss) is ignored: only the outer loop counts.
        let mut region = square();
        region.holes.push(cad_values::Loop2::circle(Vec2::new(20.0, 15.0), 5.0));
        let l = Limit { regions: vec![region], position: ToolPosition::Center, open: Vec::new() };
        let t = trim(&line(0.0, 40.0, 15.0), 3.0, &l, 5.0, 100.0).unwrap();
        assert!((cutting(&t).0 - 40.0).abs() < 1e-9);
    }

    #[test]
    fn nothing_left_is_an_error_and_a_compensated_path_is_refused() {
        assert!(trim(&line(100.0, 120.0, 15.0), 3.0, &limit(ToolPosition::Inside, Vec::new()), 5.0, 100.0).is_err());
        let mut p = line(5.0, 20.0, 15.0);
        p.moves.push(Move::Compensate { mode: crate::CompMode::Left, d: 1 });
        assert!(trim(&p, 3.0, &limit(ToolPosition::Inside, Vec::new()), 5.0, 100.0).is_err());
    }
}
