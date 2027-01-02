//! Chords on a curve become arcs: the roughing path comes from offset outlines as short straight pieces, and
//! the controller would drive every corner between them. A run of feed moves at one depth and one feed whose
//! points lie on one circle (within a small part of the tolerance) is written as arcs instead: the true curve
//! between the points, not the chords, fewer blocks, no corners. The points themselves are kept, so the path
//! still goes through every place the planner proved clear; only the way between two of them bends.

use cad_values::{Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::load::Limits;
use crate::path::{Move, Toolpath};
use cad_geom::det::DetMath;

/// The largest radius (mm) written as an arc: a flatter curve stays straight pieces.
const MOST_RADIUS: f64 = 500.0;
/// The smallest radius (mm).
const LEAST_RADIUS: f64 = 0.2;
/// The widest sweep of one arc (radians): well under half a turn.
const MOST_SWEEP: f64 = 3.0;

/// The circle through three points: (centre, radius).
fn circle(a: Vec2, b: Vec2, c: Vec2) -> Option<(Vec2, f64)> {
    let d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    if d.abs() < 1e-12 {
        return None;
    }
    let (sa, sb, sc) = (a.x * a.x + a.y * a.y, b.x * b.x + b.y * b.y, c.x * c.x + c.y * c.y);
    let ux = (sa * (b.y - c.y) + sb * (c.y - a.y) + sc * (a.y - b.y)) / d;
    let uy = (sa * (c.x - b.x) + sb * (a.x - c.x) + sc * (b.x - a.x)) / d;
    let centre = Vec2::new(ux, uy);
    Some((centre, centre.dist(a)))
}

/// Whether `pts[from..=to]` lie on one circle within `tol` and go round it one way for less than [`MOST_SWEEP`]:
/// the circle's centre, radius and sense (`ccw`).
fn fits(pts: &[Vec2], from: usize, to: usize, tol: f64, bulge: f64) -> Option<(Vec2, f64, bool)> {
    let (centre, radius) = circle(pts[from], pts[(from + to) / 2], pts[to])?;
    if !(LEAST_RADIUS..=MOST_RADIUS).contains(&radius) || !radius.is_finite() {
        return None;
    }
    if pts[from..=to].iter().any(|p| (p.dist(centre) - radius).abs() > tol) {
        return None;
    }
    // The arc may bend away from a chord by `bulge` at most: three points always lie on some circle, and only a curve that
    // the points really sample (chords with a small sagitta) is worth one.
    let sagitta = |a: Vec2, b: Vec2| radius - (radius * radius - 0.25 * a.dist(b) * a.dist(b)).max(0.0).sqrt();
    if (from..to).any(|k| sagitta(pts[k], pts[k + 1]) > bulge) {
        return None;
    }
    // Every step goes round the same way, and the whole is a short arc.
    let turn = |a: Vec2, b: Vec2| (a - centre).cross(b - centre);
    let ccw = turn(pts[from], pts[from + 1]) > 0.0;
    let mut sweep = 0.0;
    for k in from..to {
        let (u, v) = (pts[k] - centre, pts[k + 1] - centre);
        if (u.cross(v) > 0.0) != ccw {
            return None;
        }
        sweep += u.cross(v).abs().det_atan2(u.dot(v));
    }
    (sweep < MOST_SWEEP).then_some((centre, radius, ccw))
}

/// Replaces runs of chords on one circle by arcs (`tol`: how far a point may lie off its circle, `bulge`: how far the arc may bend away from a chord, mm). An arc goes at
/// the feed of its chords, or slower where the axes cannot hold that on a circle of its radius.
pub(crate) fn fit_arcs(path: &mut Toolpath, tol: f64, bulge: f64, limits: &Limits) {
    let moves = std::mem::take(&mut path.moves);
    let mut out: Vec<Move> = Vec::with_capacity(moves.len());
    let mut pos: Option<Vec3> = None;
    let mut i = 0;
    let level = |a: Vec3, b: Vec3| (a.z - b.z).abs() < 1e-9 && a.dist(b) > 1e-6;
    while i < moves.len() {
        let (Some(from), Move::Feed { to, feed }) = (pos, moves[i]) else {
            out.push(moves[i]);
            pos = moves[i].target().or(pos);
            i += 1;
            continue;
        };
        if !level(from, to) {
            out.push(moves[i]);
            pos = Some(to);
            i += 1;
            continue;
        }
        // The run of chords at this depth and feed.
        let mut pts = vec![Vec2::new(from.x, from.y), Vec2::new(to.x, to.y)];
        let mut end = i + 1;
        let mut last = to;
        while let Some(Move::Feed { to: next, feed: f }) = moves.get(end).copied() {
            if (f - feed).abs() > 1e-9 || !level(last, next) {
                break;
            }
            pts.push(Vec2::new(next.x, next.y));
            last = next;
            end += 1;
        }
        let z = from.z;
        let mut s = 0;
        while s + 1 < pts.len() {
            // The farthest point on one circle with the points from `s`.
            let mut best: Option<(usize, Vec2, f64, bool)> = None;
            for e in s + 2..pts.len() {
                match fits(&pts, s, e, tol, bulge) {
                    Some((c, r, ccw)) => best = Some((e, c, r, ccw)),
                    None => break,
                }
            }
            match best {
                Some((e, centre, radius, ccw)) => {
                    out.push(Move::Arc { to: pts[e].extend(z), center: centre, ccw, feed: feed.min(limits.on_circle(radius)) });
                    s = e;
                }
                None => {
                    out.push(Move::Feed { to: pts[s + 1].extend(z), feed });
                    s += 1;
                }
            }
        }
        pos = Some(last);
        i = end;
    }
    path.moves = out;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn circle_path(n: usize, r: f64, sweep: f64) -> Toolpath {
        let at = |k: usize| {
            let a = sweep * k as f64 / n as f64;
            Vec3::new(10.0 + r * a.det_cos(), 5.0 + r * a.det_sin(), -3.0)
        };
        let mut moves = vec![Move::Rapid { to: at(0) }];
        moves.extend((1..=n).map(|k| Move::Feed { to: at(k), feed: 1000.0 }));
        Toolpath { moves }
    }

    #[test]
    fn chords_on_a_circle_become_arcs_through_the_same_points() {
        let mut path = circle_path(40, 8.0, 4.0);
        let before = path.clone();
        fit_arcs(&mut path, 0.003, 0.02, &Limits::default());
        let arcs = path.moves.iter().filter(|m| matches!(m, Move::Arc { .. })).count();
        assert!((1..=3).contains(&arcs) && path.moves.len() <= 4, "{} moves, {arcs} arcs", path.moves.len());
        // It ends where it ended, at the same depth, and every arc keeps its radius from its centre.
        assert_eq!(path.moves.last().and_then(Move::target), before.moves.last().and_then(Move::target));
        let mut at = path.moves.first().and_then(Move::target);
        for m in &path.moves {
            if let (Move::Arc { to, center, .. }, Some(from)) = (m, at) {
                let (r0, r1) = (Vec2::new(from.x, from.y).dist(*center), Vec2::new(to.x, to.y).dist(*center));
                assert!((r0 - 8.0).abs() < 0.003 && (r1 - 8.0).abs() < 0.003 && (to.z + 3.0).abs() < 1e-12, "{r0} {r1}");
            }
            at = m.target().or(at);
        }
    }

    #[test]
    fn corners_other_feeds_and_other_depths_stay_as_they_are() {
        let mut square = Toolpath {
            moves: vec![
                Move::Rapid { to: Vec3::new(0.0, 0.0, 0.0) },
                Move::Feed { to: Vec3::new(5.0, 0.0, 0.0), feed: 500.0 },
                Move::Feed { to: Vec3::new(5.0, 5.0, 0.0), feed: 500.0 },
                Move::Feed { to: Vec3::new(0.0, 5.0, 0.0), feed: 500.0 },
            ],
        };
        let keep = square.clone();
        fit_arcs(&mut square, 0.003, 0.02, &Limits::default());
        assert_eq!(square, keep);
        // A circle whose feed changes halfway is two runs; a circle on a slope (Z changes) is left alone.
        let mut two = circle_path(40, 8.0, 3.0);
        for m in two.moves.iter_mut().skip(21) {
            if let Move::Feed { feed, .. } = m {
                *feed = 800.0;
            }
        }
        fit_arcs(&mut two, 0.003, 0.02, &Limits::default());
        let feeds: Vec<f64> = two.moves.iter().filter_map(|m| if let Move::Arc { feed, .. } = m { Some(*feed) } else { None }).collect();
        assert!(feeds.contains(&1000.0) && feeds.contains(&800.0), "{feeds:?}");
        let mut helix = circle_path(40, 8.0, 3.0);
        for (k, m) in helix.moves.iter_mut().enumerate() {
            if let Move::Feed { to, .. } = m {
                to.z -= 0.01 * k as f64;
            }
        }
        let keep = helix.clone();
        fit_arcs(&mut helix, 0.003, 0.02, &Limits::default());
        assert_eq!(helix, keep);
        // The axes cannot hold the feed on a small circle: the arc goes slower.
        let mut small = circle_path(24, 1.0, 3.0);
        fit_arcs(&mut small, 0.003, 0.02, &Limits { acceleration: Some(100.0), ..Limits::default() });
        let slowest = small.moves.iter().filter_map(|m| if let Move::Arc { feed, .. } = m { Some(*feed) } else { None }).fold(f64::INFINITY, f64::min);
        assert!(slowest <= (100.0_f64 * 1.0).sqrt() * 60.0 + 1e-9, "{slowest}");
    }

    /// Three points lie on some circle, but a few long chords are no sample of a curve: they stay straight.
    #[test]
    fn a_few_long_chords_are_not_bent_into_an_arc() {
        let mut path = Toolpath {
            moves: vec![
                Move::Rapid { to: Vec3::new(19.356, 6.514, -11.0) },
                Move::Feed { to: Vec3::new(19.7, 5.8, -11.0), feed: 1800.0 },
                Move::Feed { to: Vec3::new(19.86, 5.18, -11.0), feed: 1800.0 },
            ],
        };
        let keep = path.clone();
        fit_arcs(&mut path, 0.003, 0.02, &Limits::default());
        assert_eq!(path, keep);
    }

    /// The arc bulges away from its chords by their sagitta: with a small bulge only chords that follow the circle closely
    /// (`L²/8R` within it) are joined, so the arc never leaves the polyline by more than that, toward the part or away.
    #[test]
    fn an_arc_leaves_its_chords_by_the_bulge_at_most() {
        // R = 9: a chord of 0.5 mm has a sagitta of 0.0035 mm, one of 1.2 mm of 0.02 mm.
        let fine = |n: usize, sweep: f64| circle_path(n, 9.0, sweep);
        let mut short = fine(36, 2.0);
        fit_arcs(&mut short, 0.003, 0.004, &Limits::default());
        assert!(short.moves.iter().any(|m| matches!(m, Move::Arc { .. })), "{:?}", short.moves.len());
        let mut long = fine(15, 2.0);
        fit_arcs(&mut long, 0.003, 0.004, &Limits::default());
        assert!(!long.moves.iter().any(|m| matches!(m, Move::Arc { .. })), "{:?}", long.moves.len());
    }
}
