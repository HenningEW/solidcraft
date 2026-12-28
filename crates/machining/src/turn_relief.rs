//! Where the insert cannot follow the contour (see [`crate::turn_tool`] for the wedge and its
//! limits), and the path that keeps the insert free of it.
//!
//! Along a path in order `T` every point has the slope `psi` of its tangent. The wedge reaches it
//! when `psi_min <= psi <= psi_max`. Outside that there are two kinds of violation:
//!
//! * **A**, `psi > psi_max`: the surface ahead (in order `T`) rises more steeply than the leading
//!   edge leans. The insert would run into it.
//! * **B**, `psi < psi_min`: the surface behind falls away more steeply than the trailing edge:
//!   the trailing edge would run into it.
//!
//! A span of violations is replaced, in the `follow` modes, by a straight line at the limit angle,
//! which is where the wedge's edge touches the contour's corner:
//!
//! * for **B** the line leaves the start of the span (where the contour begins to fall too steeply)
//!   at the angle `psi_min` and ends where it meets the path again, after the span;
//! * for **A** the line runs into the end of the span (the top of the steep wall) at the angle
//!   `psi_max` and starts where it meets the path before the span.
//!
//! The material between the line and the contour is left (rest material, reported). Both lines are
//! tangent to the path they leave (at the point where the slope reaches the limit), so with a nose
//! radius the line is exactly the locus of the nose centre while the edge slides along the corner.
//!
//! Example (derived, see the tests): a Ø40 to Ø25 step falling 90° towards the chuck, a D insert (55°)
//! in a 93° holder, right hand: `psi_min = -32°`, so the tool leaves the corner on a line falling
//! `tan 32° = 0.625`: it reaches the Ø25 level `7.5 / tan 32° = 12.00 mm` further on; with the 3° offset
//! `7.5 / tan 29° = 13.53 mm`. A shoulder rising 90° has `psi = 90° <= 93° - 3°`: no violation.

use cad_geom::det;
use cad_values::Vec2;

use crate::turn_geom::{EPS, El, tangent_angle};
use crate::turn_tool::{ANGLE_SLACK, Wedge};

/// How a violation of the wedge's limits is handled.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Relief {
    /// The path is left as it is; the violation is reported with its amount.
    Ignore,
    /// The path is limited so the wedge does not touch the contour.
    Follow,
    /// As `Follow`, with a margin angle: the wedge is wider by the offset on both sides.
    #[default]
    FollowOffset,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// The surface ahead is too steep.
    Ahead,
    /// The surface behind falls too steeply.
    Behind,
}

/// One span of the path the wedge cannot follow.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReliefNote {
    pub kind: Kind,
    /// The largest amount (degrees) the slope is beyond the limit.
    pub amount: f64,
    /// Length along the chain where the span starts and ends.
    pub s0: f64,
    pub s1: f64,
    /// A point of the span (the plane).
    pub at: Vec2,
    /// Length of the line that replaces the span (0 where the path was left alone).
    pub line: f64,
}

const BIG: f64 = 1.0e5;

fn norm(a: f64) -> f64 {
    let t = std::f64::consts::TAU;
    let r = (a + std::f64::consts::PI).rem_euclid(t) - std::f64::consts::PI;
    if r <= -std::f64::consts::PI + 1e-12 { std::f64::consts::PI } else { r }
}

fn violation(psi: f64, pmax: f64, pmin: f64) -> Option<(Kind, f64)> {
    let psi = norm(psi);
    if psi > pmax + ANGLE_SLACK {
        Some((Kind::Ahead, psi - pmax))
    } else if psi < pmin - ANGLE_SLACK {
        Some((Kind::Behind, pmin - psi))
    } else {
        None
    }
}

#[derive(Clone, Copy, Debug)]
struct Part {
    k: usize,
    t0: f64,
    t1: f64,
    kind: Kind,
    amount: f64,
}

/// The parts of `el` beyond the limits.
fn parts(k: usize, el: &El, pmax: f64, pmin: f64) -> Vec<Part> {
    let piece = &el.piece;
    let psi0 = tangent_angle(piece, 0.0);
    let dpsi = match *piece {
        crate::piece::Piece::Arc { sweep, .. } => sweep,
        crate::piece::Piece::Line { .. } => 0.0,
    };
    let mut cuts = vec![0.0, 1.0];
    if dpsi.abs() > 1e-12 {
        for b in [pmax, pmin] {
            for m in -3..=3 {
                let t = (b + f64::from(m) * std::f64::consts::TAU - psi0) / dpsi;
                if t > 1e-9 && t < 1.0 - 1e-9 {
                    cuts.push(t);
                }
            }
        }
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
    let mut out = Vec::new();
    for w in cuts.windows(2) {
        let mid = 0.5 * (w[0] + w[1]);
        if let Some((kind, _)) = violation(psi0 + dpsi * mid, pmax, pmin) {
            // The largest amount of the part is at one of its ends.
            let amount = [w[0], w[1]]
                .iter()
                .filter_map(|t| {
                    // Evaluate just inside the part so a limit crossing counts as inside.
                    let t = w[0] + (w[1] - w[0]) * if *t == w[0] { 1e-6 } else { 1.0 - 1e-6 };
                    violation(psi0 + dpsi * t, pmax, pmin).map(|(_, a)| a)
                })
                .fold(0.0, f64::max);
            out.push(Part { k, t0: w[0], t1: w[1], kind, amount });
        }
    }
    out
}

/// A span with where it starts and where it ends.
#[derive(Clone, Copy, Debug)]
struct Span {
    kind: Kind,
    amount: f64,
    k0: usize,
    t0: f64,
    k1: usize,
    t1: f64,
}

fn build_spans(run: &[El], pmax: f64, pmin: f64) -> Vec<Span> {
    let mut out: Vec<Span> = Vec::new();
    for (k, el) in run.iter().enumerate() {
        for p in parts(k, el, pmax, pmin) {
            if let Some(last) = out.last_mut() {
                let adjacent = last.kind == p.kind
                    && ((last.k1 == p.k && (last.t1 - p.t0).abs() < 1e-9) || (last.k1 + 1 == p.k && last.t1 > 1.0 - 1e-9 && p.t0 < 1e-9));
                if adjacent {
                    last.k1 = p.k;
                    last.t1 = p.t1;
                    last.amount = last.amount.max(p.amount);
                    continue;
                }
            }
            out.push(Span { kind: p.kind, amount: p.amount, k0: p.k, t0: p.t0, k1: p.k, t1: p.t1 });
        }
    }
    out
}

fn point(run: &[El], k: usize, t: f64) -> Vec2 {
    run[k].piece.point_at(t)
}

fn s_at(run: &[El], k: usize, t: f64) -> f64 {
    run[k].s0 + (run[k].s1 - run[k].s0) * t
}

/// Pushes the part of the run from `(k0, t0)` to `(k1, t1)`.
fn emit(out: &mut Vec<El>, run: &[El], from: (usize, f64), to: (usize, f64)) {
    let (k0, t0) = from;
    let (k1, t1) = to;
    if k0 > k1 || (k0 == k1 && t0 >= t1) {
        return;
    }
    let mut push = |el: El| {
        if el.piece.length() > EPS {
            out.push(el);
        }
    };
    if k0 == k1 {
        push(run[k0].sub(t0, t1));
        return;
    }
    push(run[k0].sub(t0, 1.0));
    for el in &run[k0 + 1..k1] {
        push(*el);
    }
    push(run[k1].sub(0.0, t1));
}

/// The first place a ray from `origin` along `dir` meets one of `elements`: `(distance, index, parameter on the piece)`.
fn first_hit<'a>(
    origin: Vec2,
    dir: Vec2,
    elements: impl Iterator<Item = (usize, &'a El)>,
    accept: &dyn Fn(usize, f64) -> bool,
) -> Option<(f64, usize, f64)> {
    let ray = crate::piece::Piece::Line { a: origin, b: origin + dir * BIG };
    let mut best: Option<(f64, usize, f64)> = None;
    for (i, el) in elements {
        let mut hits = Vec::new();
        ray.intersections(&el.piece, &mut hits);
        for (t_ray, u) in hits {
            let tau = t_ray * BIG;
            if tau > 1e-6 && accept(i, u) && best.is_none_or(|(b, _, _)| tau < b) {
                best = Some((tau, i, u));
            }
        }
    }
    best
}

fn unit(angle: f64) -> Vec2 {
    Vec2::new(det::cos(angle), det::sin(angle))
}

fn line_el(a: Vec2, b: Vec2, s0: f64, s1: f64) -> El {
    El { piece: crate::piece::Piece::Line { a, b }, s0, s1 }
}

/// The path for the wedge: `run` itself with the violations reported, in the `Ignore` mode; in the
/// `Follow` modes with every span the wedge cannot follow replaced by the line at the limit angle.
/// `offset` (radians) is the extra margin of `FollowOffset`.
pub(crate) fn relieve(run: &[El], wedge: &Wedge, mode: Relief, offset: f64) -> (Vec<El>, Vec<ReliefNote>) {
    let margin = if mode == Relief::FollowOffset { offset.max(0.0) } else { 0.0 };
    let (pmax, pmin) = wedge.limits(margin);
    let spans = build_spans(run, pmax, pmin);
    let note_of = |sp: &Span, line: f64| ReliefNote {
        kind: sp.kind,
        amount: sp.amount.to_degrees(),
        s0: s_at(run, sp.k0, sp.t0),
        s1: s_at(run, sp.k1, sp.t1),
        at: point(run, sp.k0, sp.t0),
        line,
    };
    if spans.is_empty() || mode == Relief::Ignore || run.is_empty() {
        return (run.to_vec(), spans.iter().map(|s| note_of(s, 0.0)).collect());
    }
    let (ymin, last_end) = {
        let mut y = f64::INFINITY;
        for el in run {
            y = y.min(el.piece.start().y).min(el.piece.end().y);
        }
        (y, run[run.len() - 1].piece.end())
    };
    let (u_min, u_max) = (unit(pmin), unit(pmax));
    let mut out: Vec<El> = Vec::new();
    let mut notes = Vec::new();
    let mut cursor = (0usize, 0.0f64);
    for sp in &spans {
        // Spans inside what was already replaced are gone.
        if (sp.k1, sp.t1) <= cursor && (sp.k0, sp.t0) < cursor {
            continue;
        }
        match sp.kind {
            Kind::Behind => {
                let from = if (sp.k0, sp.t0) >= cursor { (sp.k0, sp.t0) } else { cursor };
                emit(&mut out, run, cursor, from);
                let p = point(run, from.0, from.1);
                let s_from = s_at(run, from.0, from.1);
                let after = (sp.k1, sp.t1);
                let hit = first_hit(p, u_min, run.iter().enumerate().skip(sp.k1), &|i, u| i > after.0 || u >= after.1 - 1e-9);
                match hit {
                    Some((tau, i, u)) => {
                        let h = p + u_min * tau;
                        out.push(line_el(p, h, s_from, s_at(run, i, u)));
                        cursor = (i, u);
                        notes.push(note_of(sp, tau));
                    }
                    None => {
                        // No way back to the path: the line runs on to the end of the run.
                        if u_min.x > 1e-9 && last_end.x > p.x {
                            let tau = (last_end.x - p.x) / u_min.x;
                            out.push(line_el(p, p + u_min * tau, s_from, run[run.len() - 1].s1));
                            notes.push(note_of(sp, tau));
                        } else {
                            notes.push(note_of(sp, 0.0));
                        }
                        cursor = (run.len() - 1, 1.0);
                    }
                }
            }
            Kind::Ahead => {
                emit(&mut out, run, cursor, (sp.k0, sp.t0));
                let q = point(run, sp.k1, sp.t1);
                let s_q = s_at(run, sp.k1, sp.t1);
                let back = Vec2::new(-u_max.x, -u_max.y);
                let lim = out.len();
                let hit = first_hit(q, back, out.iter().enumerate(), &|_, _| true);
                match hit {
                    Some((tau, i, u)) if i < lim => {
                        let h = q + back * tau;
                        out.truncate(i + 1);
                        if let Some(el) = out.last_mut() {
                            *el = el.sub(0.0, u);
                        }
                        out.retain(|e| e.piece.length() > EPS);
                        let s_h = out.last().map_or(0.0, |e| e.s1);
                        out.push(line_el(h, q, s_h, s_q));
                        notes.push(note_of(sp, tau));
                    }
                    _ => {
                        // Nothing before it to meet: the line comes down to the lowest level of the run.
                        if u_max.y > 1e-9 && q.y > ymin {
                            let tau = (q.y - ymin) / u_max.y;
                            let h = q + back * tau;
                            out.clear();
                            out.push(line_el(h, q, run[0].s0, s_q));
                            notes.push(note_of(sp, tau));
                        } else {
                            notes.push(note_of(sp, 0.0));
                        }
                    }
                }
                cursor = (sp.k1, sp.t1);
            }
        }
    }
    emit(&mut out, run, cursor, (run.len() - 1, 1.0));
    (out, notes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::piece::Piece;
    use crate::turn_tool::{TurnSide, turn_tool};
    use crate::turning::Hand;
    use solidcraft_geom::prelude::*;

    fn el(a: (f64, f64), b: (f64, f64), s0: f64) -> El {
        let (a, b) = (Vec2::new(a.0, a.1), Vec2::new(b.0, b.1));
        El { piece: Piece::Line { a, b }, s0, s1: s0 + a.dist(b) }
    }

    fn wedge(code: &str, kappa: f64, hand: Hand) -> Wedge {
        turn_tool(&crate::turn_tool::tests::tool_with(code, kappa, hand), TurnSide::Outside).unwrap().wedge
    }

    /// The path of the nose (sharp) over a Ø40 collar that falls 90° to a Ø25 neck, in the plane
    /// (x towards the chuck, y the radius): the collar's top y = 20 until x = 10, the wall down to 12.5,
    /// the neck to x = 40.
    fn falling_step() -> Vec<El> {
        vec![el((0.0, 20.0), (10.0, 20.0), 0.0), el((10.0, 20.0), (10.0, 12.5), 10.0), el((10.0, 12.5), (40.0, 12.5), 17.5)]
    }

    #[test]
    fn a_wall_falling_90_degrees_is_cut_off_by_a_line_at_the_trailing_edge_angle() {
        let w = wedge("DNMG150408", 93.0, Hand::Right);
        // follow: psi_min = -32°: the line leaves the corner (10, 20) falling tan 32°, and meets y = 12.5 at
        // x = 10 + 7.5 / tan 32° = 22.002 (12.00 mm along x).
        let (path, notes) = relieve(&falling_step(), &w, Relief::FollowOffset, 3f64.to_radians());
        let _ = &notes;
        let (path0, notes0) = relieve(&falling_step(), &w, Relief::Follow, 0.0);
        assert_eq!(notes0.len(), 1, "{notes0:?}");
        assert_eq!(notes0[0].kind, Kind::Behind);
        assert!((notes0[0].amount - 58.0).abs() < 1e-6, "{}", notes0[0].amount);
        let run = 7.5 / det::tan(32f64.to_radians());
        assert!((run - 12.0).abs() < 0.01);
        let line = path0
            .iter()
            .find(|e| (e.piece.start().x - 10.0).abs() < 1e-9 && (e.piece.start().y - 20.0).abs() < 1e-9 && e.piece.end().y < 20.0)
            .unwrap();
        assert!((line.piece.end().x - (10.0 + run)).abs() < 1e-6 && (line.piece.end().y - 12.5).abs() < 1e-6, "{line:?}");
        // The neck goes on from where the line meets it.
        assert!(path0.last().unwrap().piece.end().dist(Vec2::new(40.0, 12.5)) < 1e-9);
        // follow_offset (29°): 7.5 / tan 29° = 13.53 mm.
        let line3 = path.iter().find(|e| (e.piece.start().x - 10.0).abs() < 1e-9 && e.piece.end().y < 20.0).unwrap();
        assert!((line3.piece.end().x - (10.0 + 7.5 / det::tan(29f64.to_radians()))).abs() < 1e-6, "{line3:?}");
        assert!((7.5 / det::tan(29f64.to_radians()) - 13.53).abs() < 0.01);
        // The line is the reported span's replacement.
        assert!((notes0[0].line - 7.5 / det::sin(32f64.to_radians())).abs() < 1e-6, "{}", notes0[0].line);
    }

    #[test]
    fn ignore_leaves_the_path_and_reports_the_amount() {
        let w = wedge("DNMG150408", 93.0, Hand::Right);
        let (path, notes) = relieve(&falling_step(), &w, Relief::Ignore, 3f64.to_radians());
        assert_eq!(path, falling_step());
        assert_eq!(notes.len(), 1);
        // The wall at -90° is 58° beyond -32°.
        assert!((notes[0].amount - 58.0).abs() < 1e-6);
        assert_eq!(notes[0].line, 0.0);
    }

    #[test]
    fn the_left_hand_tool_reaches_the_falling_wall_and_the_right_hand_tool_the_rising_one() {
        let right = wedge("DNMG150408", 93.0, Hand::Right);
        let left = wedge("DNMG150408", 93.0, Hand::Left);
        let falling = falling_step();
        // psi = -90 with the 3° margin: the left hand tool has psi_min = -93 + 3 = -90 exactly.
        assert!(relieve(&falling, &left, Relief::FollowOffset, 3f64.to_radians()).1.is_empty());
        assert!(!relieve(&falling, &right, Relief::FollowOffset, 3f64.to_radians()).1.is_empty());
        // The mirror image: a neck that rises 90° to a collar (psi = +90).
        let rising = vec![el((0.0, 12.5), (10.0, 12.5), 0.0), el((10.0, 12.5), (10.0, 20.0), 10.0), el((10.0, 20.0), (40.0, 20.0), 17.5)];
        assert!(relieve(&rising, &right, Relief::FollowOffset, 3f64.to_radians()).1.is_empty(), "90° <= 93° - 3°");
        let (_, n) = relieve(&rising, &left, Relief::FollowOffset, 3f64.to_radians());
        assert_eq!(n[0].kind, Kind::Ahead);
    }

    #[test]
    fn a_rising_wall_steeper_than_the_leading_edge_is_cut_by_a_line_that_ends_at_its_top() {
        // kappa 87: psi_max = 87°; the wall at 90° rises ahead. The line runs into the top (10, 20)
        // backwards at 87° and meets the neck (y = 12.5) 7.5 / tan 87° = 0.393 before the wall.
        let w = wedge("DNMG150408", 87.0, Hand::Right);
        let rising = vec![el((0.0, 12.5), (10.0, 12.5), 0.0), el((10.0, 12.5), (10.0, 20.0), 10.0), el((10.0, 20.0), (40.0, 20.0), 17.5)];
        let (path, notes) = relieve(&rising, &w, Relief::Follow, 0.0);
        assert_eq!(notes.len(), 1);
        assert_eq!(notes[0].kind, Kind::Ahead);
        assert!((notes[0].amount - 3.0).abs() < 1e-6);
        let x0 = 10.0 - 7.5 / det::tan(87f64.to_radians());
        let line = path.iter().find(|e| (e.piece.end().x - 10.0).abs() < 1e-9 && (e.piece.end().y - 20.0).abs() < 1e-9).unwrap();
        assert!((line.piece.start().x - x0).abs() < 1e-6 && (line.piece.start().y - 12.5).abs() < 1e-6, "{line:?}");
        // The neck before it is cut short at the line.
        assert!((path[0].piece.end().x - x0).abs() < 1e-6, "{path:?}");
    }

    #[test]
    fn a_groove_with_two_steep_flanks_gets_two_lines_that_meet() {
        // A V groove with walls falling then rising at 90°: tool 93°/55°, follow: the falling flank's line
        // (from the left corner, -32°) meets the rising flank, which is not violating (psi 90 <= 93).
        let w = wedge("DNMG150408", 93.0, Hand::Right);
        let groove = vec![
            el((0.0, 20.0), (10.0, 20.0), 0.0),
            el((10.0, 20.0), (10.0, 12.5), 10.0),
            el((10.0, 12.5), (30.0, 12.5), 17.5),
            el((30.0, 12.5), (30.0, 20.0), 37.5),
            el((30.0, 20.0), (40.0, 20.0), 45.0),
        ];
        let (path, notes) = relieve(&groove, &w, Relief::Follow, 0.0);
        assert_eq!(notes.len(), 1);
        let run = 7.5 / det::tan(32f64.to_radians());
        // The line reaches the floor at x = 22, the floor runs on to the rising wall.
        assert!(path.iter().any(|e| (e.piece.end().x - (10.0 + run)).abs() < 1e-6 && (e.piece.end().y - 12.5).abs() < 1e-6));
        assert!(path.last().unwrap().piece.end().dist(Vec2::new(40.0, 20.0)) < 1e-9);
        for pair in path.windows(2) {
            assert!(pair[0].piece.end().dist(pair[1].piece.start()) < 1e-6, "{pair:?}");
        }
    }

    #[test]
    fn an_arc_is_split_where_its_slope_reaches_the_limit() {
        // A convex corner rounded with radius 1 (nose): the tangent turns from 0 to -90° over the
        // quarter arc; the slope -32° is reached after 32° of its sweep.
        let w = wedge("DNMG150408", 93.0, Hand::Right);
        let c = Vec2::new(10.0, 19.0);
        let arc = El { piece: Piece::Arc { c, r: 1.0, a0: std::f64::consts::FRAC_PI_2, sweep: -std::f64::consts::FRAC_PI_2 }, s0: 10.0, s1: 11.5708 };
        let run = vec![el((0.0, 20.0), (10.0, 20.0), 0.0), arc, el((11.0, 19.0), (11.0, 12.5), 11.5708)];
        let (path, notes) = relieve(&run, &w, Relief::Follow, 0.0);
        assert_eq!(notes.len(), 1);
        // The arc is kept for its first 32°, then the line leaves it tangentially.
        let kept = path.iter().find(|e| matches!(e.piece, Piece::Arc { .. })).unwrap();
        if let Piece::Arc { sweep, .. } = kept.piece {
            assert!((sweep.abs() - 32f64.to_radians()).abs() < 1e-9, "{sweep}");
        }
        let line = path.iter().find(|e| matches!(e.piece, Piece::Line { .. }) && e.piece.start().x > 10.0).unwrap();
        let d = line.piece.end() - line.piece.start();
        assert!((d.angle() + 32f64.to_radians()).abs() < 1e-9);
        assert!(line.piece.start().dist(kept.piece.end()) < 1e-9);
    }
}
