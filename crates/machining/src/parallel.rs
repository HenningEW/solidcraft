//! Clearing an open level in loops that run parallel to the stock's outline, from the outside in: the first
//! loop only grazes the stock, every next one lies one stepover further in. A loop that would run into a
//! part (or into the room its walls need) follows the wall instead, so the loops wrap round the parts the
//! way a pocket's offsets wrap round an island, and the last pass runs along every wall. What is left in
//! narrow places is for the planner that comes after.
//!
//! The cutter's centre lives in `ground` at least `r` from its walls. The loop of step `k` is the boundary
//! of (the stock's outline moved in by `k` stepovers) minus (the room the walls take): its stretches along
//! the outline, joined by the stretches of the walls' room that lie within.

use cad_values::{Region2, Vec2};
use solidcraft_geom::prelude::*;

use crate::Result;
use crate::load::Stock;
use crate::offset::Shape;
use crate::params::Cut;
use crate::path::{Move, Toolpath};
use crate::piece::Piece;

/// Most loops of one level.
const MAX_LOOPS: usize = 4000;
/// Most points of one level (about 40 m of path).
const MAX_POINTS: usize = 400_000;

/// The loops for one level: `outline` is the stock seen from above, `ground` the room the cutter's centre
/// lives in (its walls are the parts, the centre keeps `r` away from them), `ae` the stepover. `None` when
/// there is no loop at all.
pub(crate) fn from_outside(outline: &Region2, ground: &Shape, stock: &Stock, r: f64, ae: f64, climb: bool, tolerance: f64, cut: &Cut) -> Result<Option<Toolpath>> {
    let edge = Shape::from_regions(&[Region2 { outer: outline.outer.clone(), holes: Vec::new() }], tolerance)?;
    let step = (0.15 * r).clamp(0.05, 1.0);
    let free = |p: Vec2| signed(ground, p) >= r - 1e-3;
    let mut moves: Vec<Move> = Vec::new();
    let mut at: Option<Vec2> = None;
    let mut points = 0usize;
    // What the loops have left standing.
    let mut left = stock.clone();
    for k in 0..MAX_LOOPS {
        // The first loop only touches the stock (the cutter comes down in the air), the next one bites one stepover.
        let d = k as f64 * ae - r;
        let loops = edge.offset(d)?;
        if loops.is_empty() {
            break;
        }
        let mut runs: Vec<Vec<Vec2>> = Vec::new();
        let mut closed: Vec<Vec<Vec2>> = Vec::new();
        for lp in &loops {
            let pushed = pushed_loop(&sample(lp, step / 4.0), &free, step, ae, r);
            split(&pushed, &|p| p.is_some(), &mut runs, &mut closed);
        }
        // Closed loops first as they come, then the stretches the walls broke them into.
        let mut all: Vec<(Vec<Vec2>, bool)> = closed.into_iter().map(|c| (c, true)).chain(runs.into_iter().map(|c| (c, false))).collect();
        while !all.is_empty() {
            let pick = at.map_or(0, |p| all.iter().enumerate().min_by(|a, b| near(&a.1.0, p).total_cmp(&near(&b.1.0, p))).map_or(0, |(i, _)| i));
            let (pts, whole) = all.swap_remove(pick);
            points += emit(pts, whole, climb, &mut at, &mut moves, cut, &mut left, &free, r, ae);
        }
        if points > MAX_POINTS {
            return Err(crate::CamError::TooLarge("the loops of the level have too many points".into()));
        }
    }
    // Last, along the walls where the loops left only a thin rim standing.
    let walls: Vec<Vec<Vec2>> = ground.offset(r)?.iter().map(|lp| sample(lp, step)).filter(|w| w.first().is_some_and(|p| signed(&edge, *p) >= 0.0)).collect();
    let mut closed: Vec<Vec<Vec2>> = Vec::new();
    let mut runs: Vec<Vec<Vec2>> = Vec::new();
    for wall in &walls {
        let rim: Vec<Option<Vec2>> = wall.iter().map(|p| (!left.touches(*p, (r - 2.5 * ae).max(0.0))).then_some(*p)).collect();
        split(&rim, &|p| p.is_some(), &mut runs, &mut closed);
    }
    let mut all: Vec<(Vec<Vec2>, bool)> = closed.into_iter().map(|c| (c, true)).chain(runs.into_iter().map(|c| (c, false))).collect();
    while !all.is_empty() {
        let pick = at.map_or(0, |p| all.iter().enumerate().min_by(|a, b| near(&a.1.0, p).total_cmp(&near(&b.1.0, p))).map_or(0, |(i, _)| i));
        let (pts, whole) = all.swap_remove(pick);
        points += emit(pts, whole, climb, &mut at, &mut moves, cut, &mut left, &free, r, ae);
    }
    Ok(if moves.is_empty() { None } else { Some(Toolpath { moves }) })
}

/// The loop's points; where it runs into a wall, the stretch is moved out of it towards the outside of the
/// stock (the cutter then runs round the wall's side that faces the cleared ground). `None` where that
/// is no way. Thinned to `step`.
fn pushed_loop(pts: &[Vec2], free: &dyn Fn(Vec2) -> bool, step: f64, ae: f64, r: f64) -> Vec<Option<Vec2>> {
    let n = pts.len();
    let dirs: Vec<Vec2> = (0..n)
        .map(|i| {
            let tangent = (pts[(i + 1) % n] - pts[(i + n - 1) % n]).normalized().unwrap_or_default();
            // The material is on the left of the loop: the outside is on its right.
            Vec2::new(tangent.y, -tangent.x)
        })
        .collect();
    let way = |p: Vec2, dir: Vec2| -> Option<f64> {
        let unit = 0.25 * ae.max(0.05);
        let mut s = 0.0;
        // Beyond three radii the wall is not a bump on the way but the other side of a body: no way round.
        while s < 3.0 * r {
            s += unit;
            if free(p + dir * s) {
                let (mut lo, mut hi) = (s - unit, s);
                for _ in 0..12 {
                    let mid = 0.5 * (lo + hi);
                    if free(p + dir * mid) {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                return Some(hi);
            }
        }
        None
    };
    let blocked: Vec<bool> = pts.iter().map(|p| !free(*p)).collect();
    let mut out: Vec<Option<Vec2>> = pts.iter().zip(&blocked).map(|(p, b)| (!b).then_some(*p)).collect();
    if let Some(first_free) = blocked.iter().position(|b| !b) {
        let mut i = 0;
        while i < n {
            let at = (first_free + i) % n;
            if !blocked[at] {
                i += 1;
                continue;
            }
            let mut stretch = Vec::new();
            while i < n && blocked[(first_free + i) % n] {
                stretch.push((first_free + i) % n);
                i += 1;
            }
            // Out towards the stock's edge, round the wall's side that faces the cleared ground.
            let outward: Option<Vec<f64>> = stretch.iter().map(|&j| way(pts[j], dirs[j])).collect();
            if let Some(ds) = outward {
                for (&j, d) in stretch.iter().zip(ds) {
                    out[j] = Some(pts[j] + dirs[j] * d);
                }
            }
        }
    }
    // A chord between two points that stand on the wall follows the wall (the points of a steep stretch
    // are far apart); one that cuts across it is a break, and the cutter lifts there.
    let mut refined: Vec<Option<Vec2>> = Vec::with_capacity(out.len());
    for i in 0..n {
        refined.push(out[i]);
        let (Some(a), Some(b)) = (out[i], out[(i + 1) % n]) else { continue };
        if a.dist(b) > 2.0 * step && !(1..8).all(|k| free(a.lerp(b, f64::from(k) / 8.0))) {
            match along_wall(a, b, free, step, r) {
                Some(mid) => refined.extend(mid.into_iter().map(Some)),
                None => refined.push(None),
            }
        }
    }
    let out = refined;
    // Thin: points closer than half a step to the one before go (the corners of a wall stay).
    let mut thin: Vec<Option<Vec2>> = Vec::with_capacity(out.len() / 2);
    let mut last: Option<Vec2> = None;
    for (i, p) in out.iter().enumerate() {
        match p {
            Some(q) if last.is_some_and(|l| l.dist(*q) < 0.5 * step) && i + 1 < out.len() && out[i + 1].is_some() => {}
            Some(q) => {
                thin.push(Some(*q));
                last = Some(*q);
            }
            None => {
                thin.push(None);
                last = None;
            }
        }
    }
    thin
}

/// Splits the closed loop `pts` into the runs where `keep` holds; a loop that keeps all of it goes to `whole`.
fn split(pts: &[Option<Vec2>], keep: &dyn Fn(&Option<Vec2>) -> bool, runs: &mut Vec<Vec<Vec2>>, whole: &mut Vec<Vec<Vec2>>) {
    let Some(gap) = pts.iter().position(|p| !keep(p)) else {
        whole.push(pts.iter().flatten().copied().collect());
        return;
    };
    let n = pts.len();
    let mut run: Vec<Vec2> = Vec::new();
    for i in 1..=n {
        match pts[(gap + i) % n] {
            Some(p) => run.push(p),
            None if !run.is_empty() => runs.push(std::mem::take(&mut run)),
            None => {}
        }
    }
    if !run.is_empty() {
        runs.push(run);
    }
}

/// Writes one loop (`whole`) or stretch of a loop as moves at the depth: the cutter comes down in the air
/// at the first, steps in from where it is at the others (the planning afterwards lifts it where a link is long).
#[allow(clippy::too_many_arguments)]
fn emit(pts: Vec<Vec2>, whole: bool, climb: bool, at: &mut Option<Vec2>, moves: &mut Vec<Move>, cut: &Cut, left: &mut Stock, free: &dyn Fn(Vec2) -> bool, r: f64, ae: f64) -> usize {
    let z = cut.heights.bottom;
    let mut pts = pts;
    pts.dedup_by(|a, b| a.dist(*b) < 1e-4);
    if pts.len() < 3 {
        return 0;
    }
    // Climb milling keeps the material on the right.
    if climb {
        pts.reverse();
    }
    if let Some(p) = *at {
        if whole {
            let first = pts.iter().enumerate().min_by(|a, b| a.1.dist(p).total_cmp(&b.1.dist(p))).map_or(0, |(i, _)| i);
            pts.rotate_left(first);
        } else if pts[0].dist(p) > pts[pts.len() - 1].dist(p) {
            pts.reverse();
        }
    }
    let start = pts[0];
    match *at {
        None => {
            moves.push(Move::Rapid { to: start.extend(cut.heights.clearance) });
            moves.push(Move::Feed { to: start.extend(z), feed: cut.feeds.plunge });
        }
        Some(_) if whole => moves.push(Move::Feed { to: start.extend(z), feed: cut.feeds.cut }),
        // A stretch somewhere else, reached at depth over ground the loops have cleared.
        Some(p) if clear_link(p, start, left, free, r, 3.0 * ae) => moves.push(Move::Feed { to: start.extend(z), feed: cut.feeds.cut }),
        Some(p) => {
            // Up, over and down.
            moves.push(Move::Rapid { to: p.extend(cut.heights.retract) });
            moves.push(Move::Rapid { to: start.extend(cut.heights.retract) });
            moves.push(Move::Feed { to: start.extend(z), feed: cut.feeds.plunge });
        }
    }
    let n = pts.len();
    for p in &pts {
        left.cut(*p, r);
    }
    moves.extend(pts[1..].iter().map(|p| Move::Feed { to: p.extend(z), feed: cut.feeds.cut }));
    if whole {
        moves.push(Move::Feed { to: start.extend(z), feed: cut.feeds.cut });
        *at = Some(start);
    } else {
        *at = pts.last().copied();
    }
    n
}

/// How far the loop is from `p`.
fn near(pts: &[Vec2], p: Vec2) -> f64 {
    pts.iter().map(|q| q.dist(p)).fold(f64::INFINITY, f64::min)
}

/// The loop as points at most `step` apart.
fn sample(lp: &[Piece], step: f64) -> Vec<Vec2> {
    let mut out = Vec::new();
    for piece in lp {
        let n = ((piece.length() / step).ceil() as usize).clamp(1, 100_000);
        out.extend((0..n).map(|i| piece.point_at(i as f64 / n as f64)));
    }
    out
}

/// Positive inside the shape, negative outside: the distance to its boundary.
fn signed(shape: &Shape, p: Vec2) -> f64 {
    let d = shape.dist(p);
    if shape.inside(p, d.max(1e-3)) { d } else { -d }
}

/// Points on the wall between `a` and `b` (both standing on it): the middle of the chord is brought back to the
/// wall along the chord's normal, until the pieces are at most `step` long. `None` where that finds no wall.
fn along_wall(a: Vec2, b: Vec2, free: &dyn Fn(Vec2) -> bool, step: f64, r: f64) -> Option<Vec<Vec2>> {
    fn go(a: Vec2, b: Vec2, free: &dyn Fn(Vec2) -> bool, step: f64, r: f64, depth: usize, out: &mut Vec<Vec2>) -> bool {
        if a.dist(b) <= 1.5 * step || depth > 10 {
            return true;
        }
        let chord = (b - a).normalized().unwrap_or_default();
        let normal = Vec2::new(-chord.y, chord.x);
        let mid = a.lerp(b, 0.5);
        // The wall bulges to one side of the chord: look for the point where the free ground begins.
        let reach = 0.5 * a.dist(b).min(3.0 * r);
        for sign in [1.0, -1.0] {
            let (mut lo, mut hi) = (0.0, reach);
            let (p_lo, p_hi) = (mid + normal * (sign * lo), mid + normal * (sign * hi));
            if free(p_lo) == free(p_hi) {
                continue;
            }
            for _ in 0..16 {
                let m = 0.5 * (lo + hi);
                if free(mid + normal * (sign * m)) == free(p_lo) {
                    lo = m;
                } else {
                    hi = m;
                }
            }
            let on = mid + normal * (sign * 0.5 * (lo + hi));
            // Walk the free side of the boundary point.
            let on = if free(on) { on } else { mid + normal * (sign * (0.5 * (lo + hi) + 1e-3)) };
            let mut left = Vec::new();
            let mut right = Vec::new();
            if go(a, on, free, step, r, depth + 1, &mut left) && go(on, b, free, step, r, depth + 1, &mut right) {
                out.extend(left);
                out.push(on);
                out.extend(right);
                return true;
            }
            return false;
        }
        false
    }
    let mut out = Vec::new();
    go(a, b, free, step, r, 0, &mut out).then_some(out)
}

/// Whether the cutter can go from `a` to `b` at depth without meeting material or a wall: the last `tail`
/// of the way may meet material (that is the cut it steps into).
fn clear_link(a: Vec2, b: Vec2, left: &Stock, free: &dyn Fn(Vec2) -> bool, r: f64, tail: f64) -> bool {
    let len = a.dist(b);
    let n = ((len / (0.2 * r)).ceil() as usize).clamp(1, 10_000);
    (0..=n).all(|i| {
        let q = a.lerp(b, i as f64 / n as f64);
        free(q) && (len - len * i as f64 / n as f64 <= tail || !left.touches(q, 0.98 * r))
    })
}
