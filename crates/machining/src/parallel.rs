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
use cad_geom::det::DetMath;

/// Most loops of one level.
const MAX_LOOPS: usize = 4000;
/// Most points of one level (about 40 m of path).
const MAX_POINTS: usize = 400_000;

/// The loops for one level: `outline` is the stock seen from above, `ground` the room the cutter's centre
/// lives in (its walls are the parts, the centre keeps `r` away from them), `ae` the stepover. `None` when
/// there is no loop at all.
pub(crate) fn from_outside(
    outline: &Region2,
    ground: &Shape,
    walls: &Shape,
    stock: &Stock,
    r: f64,
    ae: f64,
    _angle: f64,
    climb: bool,
    tolerance: f64,
    cut: &Cut,
) -> Result<Option<(Toolpath, Vec<bool>)>> {
    let edge = Shape::from_regions(&[Region2 { outer: outline.outer.clone(), holes: Vec::new() }], tolerance)?;
    let step = (0.15 * r).clamp(0.05, 1.0);
    let free = |p: Vec2| signed(ground, p) >= r - 1e-3;
    let bounds = ground.bounds();
    let mut moves: Vec<Move> = Vec::new();
    // Which moves go from one area to another (the others are part of a loop, or of the way into it).
    let mut between: Vec<bool> = Vec::new();
    let mut at: Option<Vec2> = None;
    // What the loops have left standing.
    let mut left = stock.clone();
    // The loops of every step, from the outside in: the level line of what is both `k` stepovers inside the
    // stock's outline and free for the cutter's centre. Where the steps break through between two parts, the
    // loop falls into one for each side by itself.
    let rings = step_loops(&edge, ground, r, ae, step)?;
    if rings.iter().flatten().map(Vec::len).sum::<usize>() > MAX_POINTS {
        return Err(crate::CamError::TooLarge(
            "the loops of the level have too many points (a bigger cutter, a wider stepover or a smaller area keeps them down)".into(),
        ));
    }
    let mut points = 0usize;
    for chain in chains(rings, ae) {
        for mut path in spiral(chain, climb, at, &free, r, ae) {
            keep_off(&mut path, ground, r);
            points += emit(path, Run::Spiral, climb, &mut at, &mut moves, &mut between, cut, &mut left, &free, r, ae, bounds);
        }
    }
    // What stands where the loops could not go on (between two parts, say): the loops of that rest's own edge, from
    // the edge inwards, handled like the loops of the stock's outline.
    for _round in 0..4 {
        let Some(rest) = left.shape(0.5 * ae.min(r))? else { break };
        let mut rings: Vec<Vec<Vec<Vec2>>> = Vec::new();
        let mut stretches: Vec<Vec<Vec2>> = Vec::new();
        for j in 0..MAX_LOOPS {
            let loops = rest.offset(j as f64 * ae - (r - ae))?;
            if loops.is_empty() {
                break;
            }
            let (closed, runs) = loops_of(loops, &free, step, ae, r);
            let has_material = |run: &Vec<Vec2>| run.iter().any(|p| left.touches(*p, 0.98 * r));
            points += closed.iter().chain(&runs).map(Vec::len).sum::<usize>();
            rings.push(closed.into_iter().filter(has_material).collect());
            stretches.extend(runs.into_iter().filter(has_material));
            if points > MAX_POINTS {
                return Err(crate::CamError::TooLarge(
                    "the loops of the level have too many points (a bigger cutter, a wider stepover or a smaller area keeps them down)".into(),
                ));
            }
        }
        let mut cut_any = false;
        // One area after the other: the nearest chain of loops next, all of it at once.
        let mut all = chains(rings, ae);
        while !all.is_empty() {
            let pick = at.map_or(0, |p| all.iter().enumerate().min_by(|a, b| near(&a.1[0], p).total_cmp(&near(&b.1[0], p))).map_or(0, |(i, _)| i));
            for mut path in spiral(all.remove(pick), climb, at, &free, r, ae) {
                keep_off(&mut path, ground, r);
                cut_any |= emit(path, Run::Spiral, climb, &mut at, &mut moves, &mut between, cut, &mut left, &free, r, ae, bounds) > 0;
            }
        }
        while !stretches.is_empty() {
            let pick = at.map_or(0, |p| stretches.iter().enumerate().min_by(|a, b| near(a.1, p).total_cmp(&near(b.1, p))).map_or(0, |(i, _)| i));
            let pts = stretches.swap_remove(pick);
            if pts.iter().any(|p| left.touches(*p, 0.98 * r)) {
                cut_any |= emit(pts, Run::Open, climb, &mut at, &mut moves, &mut between, cut, &mut left, &free, r, ae, bounds) > 0;
            }
        }
        if !cut_any {
            break;
        }
    }
    // Last, along the walls where the loops left only a thin rim standing.
    let walls: Vec<Vec<Vec2>> =
        walls.offset(r)?.iter().map(|lp| sample(lp, step)).filter(|w| w.first().is_some_and(|p| signed(&edge, *p) >= -1.5 * r)).collect();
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
        let kind = if whole { Run::Loop } else { Run::Open };
        let _ = emit(pts, kind, climb, &mut at, &mut moves, &mut between, cut, &mut left, &free, r, ae, bounds);
    }
    #[cfg(test)]
    if std::env::var_os("CAM_LEFT").is_some() {
        println!("  übrig nach den Bahnen (z {:.1}):", cut.heights.bottom);
        for yy in (0..60).rev() {
            let row: String = (0..90)
                .map(|xx| {
                    let p = Vec2::new(f64::from(xx) - 8.0, f64::from(yy) - 6.0);
                    if left.touches(p, 0.4) {
                        '#'
                    } else if free(p) {
                        '.'
                    } else {
                        ' '
                    }
                })
                .collect();
            println!("  {row}");
        }
    }
    between.resize(moves.len(), false);
    Ok(if moves.is_empty() { None } else { Some((Toolpath { moves }, between)) })
}

/// Moves every point nearer to the walls of `ground` than the cutter's radius straight out to it.
fn keep_off(path: &mut [Vec2], ground: &Shape, r: f64) {
    let h = 1e-4 * r;
    for p in path {
        for _ in 0..4 {
            let d = signed(ground, *p);
            if d >= r - 1e-4 {
                break;
            }
            let slope = Vec2::new(signed(ground, *p + Vec2::new(h, 0.0)) - d, signed(ground, *p + Vec2::new(0.0, h)) - d);
            let Some(out) = slope.normalized() else { break };
            *p += out * (r - d);
        }
    }
}

/// Most nodes of the grid the step loops are read from.
const MAX_NODES: f64 = 600_000.0;

/// The loops of every step from the outside in: the boundary of everything at least `k * ae - r` inside the
/// stock's outline `edge`, together with the room the parts take. So a loop runs round a part on the side the
/// loops before have cleared, never behind it through full material. A loop that only goes round a part, nowhere
/// along the step itself, is left out (the last pass runs along the walls).
fn step_loops(edge: &Shape, ground: &Shape, r: f64, ae: f64, step: f64) -> Result<Vec<Vec<Vec<Vec2>>>> {
    let (lo, hi) = edge.bounds();
    let pad = Vec2::new(r, r) * 2.0;
    let (lo, hi) = (lo - pad, hi + pad);
    let size = hi - lo;
    let h = (0.2 * ae).max(0.02 * r).max((size.x * size.y / MAX_NODES).sqrt()).max(1e-3);
    let (nx, ny) = ((size.x / h).ceil() as usize + 2, (size.y / h).ceil() as usize + 2);
    if nx.saturating_mul(ny) > 4 * MAX_NODES as usize {
        return Err(crate::CamError::TooLarge("the level is too long for the cutter".into()));
    }
    let node = |i: usize, j: usize| Vec2::new(lo.x + i as f64 * h, lo.y + j as f64 * h);
    let (mut inside, mut room) = (vec![f64::NEG_INFINITY; nx * ny], vec![f64::NEG_INFINITY; nx * ny]);
    for j in 0..ny {
        for i in 0..nx {
            let e = signed(edge, node(i, j));
            // Outside what the first loop reaches, the exact value does not matter.
            inside[j * nx + i] = e;
            room[j * nx + i] = if e > -r - 2.0 * h { signed(ground, node(i, j)) - r + 1e-4 } else { r };
        }
    }
    let mut rings = Vec::new();
    let mut field = vec![0.0; nx * ny];
    for k in 0..MAX_LOOPS {
        // The first loop only touches the stock (the cutter comes down in the air), the next one bites one stepover.
        let d = k as f64 * ae - r;
        let mut any = false;
        for ((f, e), g) in field.iter_mut().zip(&inside).zip(&room) {
            *f = (e - d).max(-*g);
            // Done once nothing free is left inside the step.
            any |= *e > d && *g > 0.0;
        }
        if !any {
            break;
        }
        let lines: Vec<Vec<Vec2>> = level_lines(&field, nx, ny, &node, 0.0)
            .into_iter()
            .filter(|(line, closed)| *closed && line.iter().any(|p| signed(edge, *p) - d < 2.0 * h))
            .map(|(line, _)| line)
            .collect();
        rings.push(lines);
    }
    // A big level with a small cutter would need more points than one level may have: the loops are then
    // sampled coarser, up to `COARSEST` times the usual step, instead of refusing the level. Coarser sampling only
    // cuts the corners of a loop a little short (it leaves material, it never takes any); the walls are followed
    // at the usual step in the last pass.
    let length: f64 = rings.iter().flatten().map(|line| line.iter().zip(line.iter().cycle().skip(1)).map(|(a, b)| a.dist(*b)).sum::<f64>()).sum();
    let step = coarser_step(step, length);
    Ok(rings.into_iter().map(|lines| lines.into_iter().map(|line| resample(&line, true, step)).filter(|line| line.len() >= 8).collect()).collect())
}

/// How many times coarser than the usual step the loops of a level may be sampled to stay within `MAX_POINTS`.
const COARSEST: f64 = 4.0;

/// The step that gets `length` of loops into `MAX_POINTS` (with some room for the work after), never finer than
/// `step` and never more than `COARSEST` times it.
fn coarser_step(step: f64, length: f64) -> f64 {
    let wanted = length / (0.8 * MAX_POINTS as f64);
    if wanted.is_finite() { wanted.clamp(step, COARSEST * step) } else { step }
}

fn level_lines(g: &[f64], nx: usize, ny: usize, node: &dyn Fn(usize, usize) -> Vec2, level: f64) -> Vec<(Vec<Vec2>, bool)> {
    use std::collections::HashMap;
    struct Seg {
        a: u64,
        b: u64,
        pa: Vec2,
        pb: Vec2,
    }
    let mut segs: Vec<Seg> = Vec::new();
    for j in 0..ny - 1 {
        for i in 0..nx - 1 {
            let idx = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)];
            let v = idx.map(|(a, b)| g[b * nx + a]);
            if v.iter().any(|x| !x.is_finite()) {
                continue;
            }
            let hi_c = v.map(|x| x > level);
            let count = hi_c.iter().filter(|c| **c).count();
            if count == 0 || count == 4 {
                continue;
            }
            // Edges: 0 bottom (c0-c1), 1 right (c1-c2), 2 top (c3-c2), 3 left (c0-c3).
            let ends = [(0usize, 1usize), (1, 2), (3, 2), (0, 3)];
            let keys = [2 * (j * nx + i) as u64, 2 * (j * nx + i + 1) as u64 + 1, 2 * ((j + 1) * nx + i) as u64, 2 * (j * nx + i) as u64 + 1];
            let pos = |e: usize| -> Vec2 {
                let (u, w) = ends[e];
                let t = (level - v[u]) / (v[w] - v[u]);
                let (pu, pw) = (node(idx[u].0, idx[u].1), node(idx[w].0, idx[w].1));
                pu + (pw - pu) * t.clamp(0.0, 1.0)
            };
            let corner = |c: usize| node(idx[c].0, idx[c].1);
            let mut add = |ea: usize, eb: usize, reference: usize, want_left: bool| {
                let (mut pa, mut pb, mut ka, mut kb) = (pos(ea), pos(eb), keys[ea], keys[eb]);
                let d = pb - pa;
                let c = corner(reference) - pa;
                if (d.x * c.y - d.y * c.x > 0.0) != want_left {
                    std::mem::swap(&mut pa, &mut pb);
                    std::mem::swap(&mut ka, &mut kb);
                }
                segs.push(Seg { a: ka, b: kb, pa, pb });
            };
            // The two edges around corner k.
            let around = |k: usize| [(3usize, 0usize), (0, 1), (1, 2), (2, 3)][k];
            match count {
                1 => {
                    let k = (0..4).find(|c| hi_c[*c]).unwrap_or(0);
                    let (a, b) = around(k);
                    add(a, b, k, true);
                }
                3 => {
                    let k = (0..4).find(|c| !hi_c[*c]).unwrap_or(0);
                    let (a, b) = around(k);
                    add(a, b, k, false);
                }
                _ => {
                    if hi_c[0] == hi_c[2] {
                        // Saddle: the middle decides which corners belong together.
                        let middle = 0.25 * (v[0] + v[1] + v[2] + v[3]) > level;
                        for (k, &high) in hi_c.iter().enumerate() {
                            if high != middle {
                                let (a, b) = around(k);
                                add(a, b, k, high);
                            }
                        }
                    } else {
                        let cut: Vec<usize> = (0..4).filter(|e| hi_c[ends[*e].0] != hi_c[ends[*e].1]).collect();
                        if cut.len() == 2 {
                            let k = (0..4).find(|c| hi_c[*c]).unwrap_or(0);
                            add(cut[0], cut[1], k, true);
                        }
                    }
                }
            }
        }
    }
    let starts: HashMap<u64, usize> = segs.iter().enumerate().map(|(i, s)| (s.a, i)).collect();
    let has_in: std::collections::HashSet<u64> = segs.iter().map(|s| s.b).collect();
    let mut used = vec![false; segs.len()];
    let mut out: Vec<(Vec<Vec2>, bool)> = Vec::new();
    let trace = |first: usize, used: &mut Vec<bool>| -> (Vec<Vec2>, bool) {
        let mut line = vec![segs[first].pa];
        let mut k = first;
        loop {
            used[k] = true;
            line.push(segs[k].pb);
            match starts.get(&segs[k].b) {
                Some(next) if !used[*next] => k = *next,
                Some(next) => return (line, *next == first),
                None => return (line, false),
            }
        }
    };
    for i in 0..segs.len() {
        if !used[i] && !has_in.contains(&segs[i].a) {
            out.push(trace(i, &mut used));
        }
    }
    for i in 0..segs.len() {
        if !used[i] {
            let (mut line, closed) = trace(i, &mut used);
            if closed {
                line.pop();
            }
            out.push((line, closed));
        }
    }
    for (line, closed) in out.iter_mut() {
        if *closed && line.first() == line.last() {
            line.pop();
        }
    }
    out
}
fn resample(line: &[Vec2], closed: bool, step: f64) -> Vec<Vec2> {
    let n = line.len();
    if n < 2 {
        return line.to_vec();
    }
    let mut pts: Vec<Vec2> = line.to_vec();
    if closed {
        pts.push(line[0]);
    }
    let mut out = vec![pts[0]];
    let mut carry = 0.0;
    for w in pts.windows(2) {
        let len = w[0].dist(w[1]);
        let mut s = step - carry;
        while s <= len {
            out.push(w[0] + (w[1] - w[0]) * (s / len));
            s += step;
        }
        carry = len - (s - step);
    }
    if closed && out.len() > 1 && out[out.len() - 1].dist(out[0]) < 0.5 * step {
        out.pop();
    }
    out
}

/// The offset loops of one step as points: those that stay whole, and the stretches the walls broke others into.
fn loops_of(loops: Vec<Vec<Piece>>, free: &dyn Fn(Vec2) -> bool, step: f64, ae: f64, r: f64) -> (Vec<Vec<Vec2>>, Vec<Vec<Vec2>>) {
    let (mut runs, mut closed) = (Vec::new(), Vec::new());
    for lp in loops {
        let pushed = pushed_loop(&sample(&rounded(lp, 0.3 * r), step / 4.0), free, step, ae, r);
        split(&pushed, &|p| p.is_some(), &mut runs, &mut closed);
    }
    (closed, runs)
}

/// How far `p` is from the closed loop, and the nearest point on it with its segment.
fn onto(lp: &[Vec2], p: Vec2) -> (f64, Vec2, usize) {
    let n = lp.len();
    let mut best = (f64::INFINITY, p, 0);
    for i in 0..n {
        let (a, b) = (lp[i], lp[(i + 1) % n]);
        let d = b - a;
        let len2 = d.dot(d);
        let t = if len2 > 1e-18 { ((p - a).dot(d) / len2).clamp(0.0, 1.0) } else { 0.0 };
        let q = a + d * t;
        if p.dist(q) < best.0 {
            best = (p.dist(q), q, i);
        }
    }
    best
}

/// Whether the loop `a` runs beside `b` all the way round, at most `most` away.
fn beside(a: &[Vec2], b: &[Vec2], most: f64) -> bool {
    a.iter().step_by((a.len() / 96).max(1)).all(|p| onto(b, *p).0 <= most)
}

/// The loops of the steps (outermost first) joined into chains: each loop goes on from the one of the step before
/// that it runs beside. A chain ends where the loops split or end; the chains come in the order of their first loops.
fn chains(rings: Vec<Vec<Vec<Vec2>>>, ae: f64) -> Vec<Vec<Vec<Vec2>>> {
    let mut chains: Vec<(usize, Vec<Vec<Vec2>>)> = Vec::new();
    for (k, ring) in rings.into_iter().enumerate() {
        for lp in ring.into_iter().filter(|lp| lp.len() >= 8) {
            let onward = chains.iter_mut().find(|(last, chain)| *last + 1 == k && chain.last().is_some_and(|before| beside(&lp, before, 3.0 * ae)));
            match onward {
                Some((last, chain)) => {
                    *last = k;
                    chain.push(lp);
                }
                None => chains.push((k, vec![lp])),
            }
        }
    }
    chains.into_iter().map(|c| c.1).collect()
}

/// One path through a chain of loops without a step between them: along a loop up to a short stretch before its
/// start, then across to the next one while still going forward, so the material is taken at the planned width
/// all the time and the cutter never goes back. The last loop is closed. In the direction of cutting.
fn spiral(chain: Vec<Vec<Vec2>>, climb: bool, at: Option<Vec2>, free: &dyn Fn(Vec2) -> bool, r: f64, ae: f64) -> Vec<Vec<Vec2>> {
    let loops: Vec<Vec<Vec2>> = chain
        .into_iter()
        .map(|mut pts| {
            pts.dedup_by(|a, b| a.dist(*b) < 1e-4);
            // Climb milling keeps the material on the right.
            if climb {
                pts.reverse();
            }
            smooth(&mut pts, true, free, 0.6 * r);
            pts
        })
        .filter(|pts| pts.len() >= 8)
        .collect();
    let Some(first) = loops.first() else { return Vec::new() };
    // Start on a straight stretch near where the cutter is: the crossings are then square to the loops.
    let straight = straight_points(first, 1.2 * r);
    let from = at.unwrap_or(first[0]);
    let mut start = first
        .iter()
        .enumerate()
        .filter(|(i, _)| straight[*i])
        .min_by(|a, b| a.1.dist(from).total_cmp(&b.1.dist(from)))
        .map_or_else(|| onto(first, from).1, |(_, p)| *p);
    let cross = (2.0 * r).max(6.0 * ae);
    let mut paths: Vec<Vec<Vec2>> = Vec::new();
    let mut out: Vec<Vec2> = Vec::new();
    for (k, lp) in loops.iter().enumerate() {
        let next = loops.get(k + 1);
        // Where the loops part (one side of a break through, a tip that drew back), the start moves along the loop
        // to where the next one runs close by.
        if out.is_empty()
            && let Some(next) = next
            && !crossing(lp, next, start, cross, free, ae)
            && let Some(found) =
                lp.iter().copied().filter(|q| crossing(lp, next, *q, cross, free, ae)).min_by(|a, b| a.dist(start).total_cmp(&b.dist(start)))
        {
            start = found;
        }
        let way = round(lp, start);
        let total = way.last().map_or(0.0, |w| w.1);
        match next {
            Some(next) if crossing(lp, next, start, cross, free, ae) => {
                let span = cross.min(0.5 * total).max(1e-6);
                for (q, s) in &way {
                    let t = ((s - (total - span)) / span).clamp(0.0, 1.0);
                    out.push(if t > 0.0 { q.lerp(onto(next, *q).1, t * t * (3.0 - 2.0 * t)) } else { *q });
                }
                start = onto(next, start).1;
            }
            // No way across: this loop is closed, the next one is reached like any other.
            _ => {
                out.extend(way.iter().map(|w| w.0));
                paths.push(std::mem::take(&mut out));
                if let Some(next) = next {
                    start = onto(next, start).1;
                }
            }
        }
    }
    for path in &mut paths {
        path.dedup_by(|a, b| a.dist(*b) < 1e-3);
    }
    paths
}

/// The loop once round from the point on it nearest `start`, with the way gone at each point.
fn round(lp: &[Vec2], start: Vec2) -> Vec<(Vec2, f64)> {
    let n = lp.len();
    let (_, begin, seg) = onto(lp, start);
    let mut way = vec![(begin, 0.0)];
    for i in 1..=n + 1 {
        let q = if i <= n { lp[(seg + i) % n] } else { begin };
        let last = way[way.len() - 1];
        let step = last.0.dist(q);
        if step > 1e-6 {
            way.push((q, last.1 + step));
        }
    }
    way
}

/// Whether the loop `lp`, ending at `start`, can go across to `next` over its last `cross` of way: the next one
/// runs within a few stepovers all along there and every point between is free.
fn crossing(lp: &[Vec2], next: &[Vec2], start: Vec2, cross: f64, free: &dyn Fn(Vec2) -> bool, ae: f64) -> bool {
    let way = round(lp, start);
    let total = way.last().map_or(0.0, |w| w.1);
    let span = cross.min(0.5 * total);
    way.iter().filter(|w| w.1 >= total - span).all(|(q, _)| {
        let (far, on, _) = onto(next, *q);
        far <= 3.0 * ae && free(q.lerp(on, 0.5)) && free(on)
    })
}

/// What kind of way [`emit`] writes.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Run {
    /// A closed loop: it may start anywhere.
    Loop,
    /// A stretch with two ends: from the nearer one.
    Open,
    /// Already laid out in the direction of cutting.
    Spiral,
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

/// Writes one loop, stretch or spiral as moves at the depth: the cutter comes down in the air at the first and
/// steps in from where it is at the others, over ground that is clear and along a curve into the material; what it
/// cannot reach that way is left out.
#[allow(clippy::too_many_arguments)]
fn emit(
    pts: Vec<Vec2>,
    kind: Run,
    climb: bool,
    at: &mut Option<Vec2>,
    moves: &mut Vec<Move>,
    between: &mut Vec<bool>,
    cut: &Cut,
    left: &mut Stock,
    free: &dyn Fn(Vec2) -> bool,
    r: f64,
    ae: f64,
    bounds: (Vec2, Vec2),
) -> usize {
    let z = cut.heights.bottom;
    let mut pts = pts;
    pts.dedup_by(|a, b| a.dist(*b) < 1e-4);
    if pts.len() < 3 {
        return 0;
    }
    if kind != Run::Spiral {
        // Climb milling keeps the material on the right.
        if climb {
            pts.reverse();
        }
        if let Some(p) = *at {
            if kind == Run::Loop {
                // Start on a straight stretch: the step to the loop is then square to it, not a slant across a corner.
                let straight = straight_points(&pts, 1.2 * r);
                let nearest = pts.iter().enumerate().min_by(|a, b| a.1.dist(p).total_cmp(&b.1.dist(p)));
                let on_straight = pts.iter().enumerate().filter(|(i, _)| straight[*i]).min_by(|a, b| a.1.dist(p).total_cmp(&b.1.dist(p)));
                // Not far from the nearest point: a long link across the loops is worse than a slant.
                let first = match (on_straight, nearest) {
                    (Some(s), Some(n)) if s.1.dist(p) <= n.1.dist(p) + 1.5 * r => s.0,
                    (_, Some(n)) => n.0,
                    _ => 0,
                };
                pts.rotate_left(first);
            } else if pts[0].dist(p) > pts[pts.len() - 1].dist(p) {
                pts.reverse();
            }
        }
        smooth(&mut pts, kind == Run::Loop, free, 0.3 * r);
    }
    let start = pts[0];
    match *at {
        None => {
            moves.push(Move::Rapid { to: start.extend(cut.heights.clearance) });
            moves.push(Move::Feed { to: start.extend(z), feed: cut.feeds.plunge });
        }
        // Reached at depth over ground the loops have cleared: straight on, or round whatever stands in the way.
        Some(p) => {
            let tail = 2.0 * ae;
            // Into the material along a curve that ends tangent to the loop, not straight across it.
            let lead = lead_in(&pts, climb, left, free, r);
            let target = lead.first().copied().unwrap_or(start);
            between.resize(moves.len(), false);
            if clear_link(p, target, left, free, r, tail) {
                moves.push(Move::Feed { to: target.extend(z), feed: cut.feeds.cut });
            } else if let Some(way) = route(p, target, left, free, r, tail, bounds) {
                moves.extend(way.into_iter().map(|q| Move::Feed { to: q.extend(z), feed: cut.feeds.cut }));
                moves.push(Move::Feed { to: target.extend(z), feed: cut.feeds.cut });
            } else {
                // No way at depth: what is left is for the planner for rests (it knows how to come down).
                return 0;
            }
            between.resize(moves.len(), true);
            for q in lead.iter().skip(1) {
                left.cut(*q, r);
                moves.push(Move::Feed { to: q.extend(z), feed: cut.feeds.cut });
            }
            if !lead.is_empty() {
                moves.push(Move::Feed { to: start.extend(z), feed: cut.feeds.cut });
            }
        }
    }
    let n = pts.len();
    for p in &pts {
        left.cut(*p, r);
    }
    moves.extend(pts[1..].iter().map(|p| Move::Feed { to: p.extend(z), feed: cut.feeds.cut }));
    if kind == Run::Loop {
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

/// The loop with its convex corners rounded to at least `rho` (the loop is left as it is where it is too
/// narrow for that): a sharp corner would be a hard turn and a heavy cut for the cutter.
fn rounded(lp: Vec<Piece>, rho: f64) -> Vec<Piece> {
    let shape = Shape::from_loops(vec![lp.clone()]);
    let Ok(inner) = shape.offset(rho) else { return lp };
    if inner.is_empty() {
        return lp;
    }
    let Ok(back) = Shape::from_loops(inner).offset(-rho) else { return lp };
    match <[Vec<Piece>; 1]>::try_from(back) {
        Ok([one]) => one,
        Err(_) => lp,
    }
}

/// Which points of the closed loop lie on a straight stretch `span` either side of them.
fn straight_points(pts: &[Vec2], span: f64) -> Vec<bool> {
    let n = pts.len();
    let mut along = vec![0.0; n + 1];
    for i in 0..n {
        along[i + 1] = along[i] + pts[i].dist(pts[(i + 1) % n]);
    }
    let total = along[n];
    let at = |s: f64| -> Vec2 {
        let s = s.rem_euclid(total.max(1e-9));
        let i = along.partition_point(|a| *a <= s).clamp(1, n) - 1;
        let len = (along[i + 1] - along[i]).max(1e-12);
        pts[i].lerp(pts[(i + 1) % n], (s - along[i]) / len)
    };
    (0..n)
        .map(|i| {
            if total < 4.0 * span {
                return false;
            }
            let (back, ahead) = (at(along[i] - span), at(along[i] + span));
            let (a, b) = ((pts[i] - back).normalized().unwrap_or_default(), (ahead - pts[i]).normalized().unwrap_or_default());
            a.dot(b) > 0.999
        })
        .collect()
}

/// Rounds the corners of the points (a bend where a loop meets a wall) as far as the cutter's centre
/// stays on free ground: the points are averaged over a short stretch, twice; a point that would leave the
/// free ground stays where it was. The ends of an open run stay.
fn smooth(pts: &mut [Vec2], closed: bool, free: &dyn Fn(Vec2) -> bool, rho: f64) {
    let n = pts.len();
    if n < 8 || rho <= 0.0 {
        return;
    }
    let spacing = pts.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>() / (n - 1) as f64;
    let half = ((rho / spacing.max(1e-6)).round() as usize).clamp(1, n / 4);
    for _ in 0..2 {
        let old = pts.to_vec();
        for (i, point) in pts.iter_mut().enumerate() {
            if !closed && (i < half || i + half >= n) {
                continue;
            }
            let mut sum = Vec2::default();
            for k in 0..=2 * half {
                let j = if closed { (i + n + k - half) % n } else { i + k - half };
                sum += old[j];
            }
            let q = sum * (1.0 / (2 * half + 1) as f64);
            if free(q) {
                *point = q;
            }
        }
    }
}

/// A way at depth from `a` to `b` over ground that is free and cleared (the last `tail` may meet material, it
/// is the cut the way ends in): the shortest over a grid, straightened where the line is clear.
fn route(a: Vec2, b: Vec2, left: &Stock, free: &dyn Fn(Vec2) -> bool, r: f64, tail: f64, bounds: (Vec2, Vec2)) -> Option<Vec<Vec2>> {
    use std::cmp::Reverse;
    use std::collections::BinaryHeap;
    let h = 0.5 * r;
    let (lo, hi) = bounds;
    let (nx, ny) = (((hi.x - lo.x) / h).ceil() as usize + 1, ((hi.y - lo.y) / h).ceil() as usize + 1);
    if nx * ny > 250_000 || nx < 2 || ny < 2 {
        return None;
    }
    let centre = |i: usize, j: usize| Vec2::new(lo.x + i as f64 * h, lo.y + j as f64 * h);
    let cell_of =
        |p: Vec2| (((p.x - lo.x) / h).round().clamp(0.0, (nx - 1) as f64) as usize, ((p.y - lo.y) / h).round().clamp(0.0, (ny - 1) as f64) as usize);
    let (ca, cb) = (cell_of(a), cell_of(b));
    let passable = |i: usize, j: usize| {
        let c = centre(i, j);
        (i, j) == ca || c.dist(b) <= tail || (free(c) && !left.touches(c, 0.98 * r))
    };
    let mut best = vec![u64::MAX; nx * ny];
    let mut from = vec![usize::MAX; nx * ny];
    let mut heap = BinaryHeap::new();
    best[ca.1 * nx + ca.0] = 0;
    heap.push(Reverse((0u64, ca.0, ca.1)));
    while let Some(Reverse((cost, i, j))) = heap.pop() {
        if (i, j) == cb {
            break;
        }
        if cost > best[j * nx + i] {
            continue;
        }
        for (di, dj) in [(-1i64, -1i64), (0, -1), (1, -1), (-1, 0), (1, 0), (-1, 1), (0, 1), (1, 1)] {
            let (ni, nj) = (i as i64 + di, j as i64 + dj);
            if ni < 0 || nj < 0 || ni >= nx as i64 || nj >= ny as i64 {
                continue;
            }
            let (ni, nj) = (ni as usize, nj as usize);
            if !passable(ni, nj) {
                continue;
            }
            let step = if di != 0 && dj != 0 { 1414 } else { 1000 };
            let next = cost + step;
            if next < best[nj * nx + ni] {
                best[nj * nx + ni] = next;
                from[nj * nx + ni] = j * nx + i;
                heap.push(Reverse((next, ni, nj)));
            }
        }
    }
    if best[cb.1 * nx + cb.0] == u64::MAX {
        return None;
    }
    let mut cells = vec![cb];
    let mut at = cb.1 * nx + cb.0;
    while from[at] != usize::MAX {
        at = from[at];
        cells.push((at % nx, at / nx));
    }
    cells.reverse();
    let mut points: Vec<Vec2> = std::iter::once(a).chain(cells.iter().skip(1).map(|c| centre(c.0, c.1))).collect();
    // Straighten: from each point to the farthest one that can be reached in a line.
    let mut out = Vec::new();
    let mut i = 0;
    while i + 1 < points.len() {
        let mut k = points.len() - 1;
        while k > i + 1 && !clear_link(points[i], points[k], left, free, r, 0.0) {
            k -= 1;
        }
        out.push(points[k]);
        i = k;
    }
    points.clear();
    out.pop();
    Some(out)
}

/// The way into a loop that starts in material: a quarter-ish arc on the side of the air that ends at the start,
/// tangent to the loop, so the cutter takes hold gradually. Empty where the start is in the air anyway or no arc
/// fits.
fn lead_in(pts: &[Vec2], climb: bool, left: &Stock, free: &dyn Fn(Vec2) -> bool, r: f64) -> Vec<Vec2> {
    let start = pts[0];
    let Some(next) = pts.iter().find(|q| q.dist(start) > 0.05 * r) else { return Vec::new() };
    if !left.touches(start, 0.98 * r) {
        return Vec::new();
    }
    let Some(d) = (*next - start).normalized() else { return Vec::new() };
    let normal = Vec2::new(-d.y, d.x);
    let mut best: Vec<Vec2> = Vec::new();
    let mut best_hit = usize::MAX;
    for side in [if climb { 1.0 } else { -1.0 }, if climb { -1.0 } else { 1.0 }] {
        for rho in [r, 0.6 * r, 0.35 * r] {
            let arc: Vec<Vec2> = (0..=12)
                .rev()
                .map(|k| {
                    let phi = 1.2 * f64::from(k) / 12.0;
                    start - d * (rho * phi.det_sin()) + normal * (side * rho * (1.0 - phi.det_cos()))
                })
                .collect();
            if arc.iter().any(|q| !free(*q)) {
                continue;
            }
            // How much of it stands in material before the last third (that is the part meant to bite).
            let hit = arc.iter().take(8).filter(|q| left.touches(**q, 0.98 * r)).count();
            if hit < best_hit {
                best_hit = hit;
                best = arc;
            }
        }
    }
    best
}
