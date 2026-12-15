//! Linking: how the tool gets from the end of one cut to the start of the next. The planner
//! writes every link as a rise to the retract height, a rapid across and a plunge. With stay down
//! or a lift height set, this pass rewrites the links that are safe: a link that only crosses
//! ground the tool has already cleared (and stays inside the region the tool may be in) is made
//! at the cutting level at feed; otherwise it can be a small lift instead of the full rise. A
//! link that is not provably safe is left exactly as the planner wrote it.
//!
//! Terms: the clearance height is for moves between operations, the retract height for ordinary
//! links, the lift height (relative) for short links where staying down is not possible.

use std::collections::HashMap;

use cad_values::{Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::params::Cut;
use crate::path::Move;

/// Most samples along one link; a longer one is left alone.
const MAX_SAMPLES: usize = 4096;

/// Whether the tool centre may be at a point (inside the region it works in, and the right
/// distance from the part). `None`: no restriction.
pub(crate) type Allowed<'a> = Option<&'a dyn Fn(Vec2) -> bool>;

/// The points the tool has cut so far, with the depth, to answer "is the ground here cleared down
/// to this height".
struct Cleared {
    cell: f64,
    /// How far from a cut point (mm) the ground still counts as cleared.
    reach: f64,
    cells: HashMap<(i64, i64), Vec<(Vec2, f64)>>,
}

impl Cleared {
    fn new(radius: f64) -> Cleared {
        let reach = (0.2 * radius).max(0.02);
        Cleared { cell: reach, reach, cells: HashMap::new() }
    }

    fn key(&self, p: Vec2) -> (i64, i64) {
        ((p.x / self.cell).floor() as i64, (p.y / self.cell).floor() as i64)
    }

    fn add(&mut self, p: Vec2, z: f64) {
        let k = self.key(p);
        self.cells.entry(k).or_default().push((p, z));
    }

    /// Records the straight cut `a` to `b` (points spaced at most half the reach).
    fn add_cut(&mut self, a: Vec3, b: Vec3) {
        let (pa, pb) = (Vec2::new(a.x, a.y), Vec2::new(b.x, b.y));
        let n = ((pa.dist(pb) / (self.reach * 0.5)).ceil() as usize).clamp(1, 100_000);
        for i in 0..=n {
            let t = i as f64 / n as f64;
            self.add(pa.lerp(pb, t), a.z + (b.z - a.z) * t);
        }
    }

    /// Whether the ground at `p` has been cut down to `z` or deeper (within the reach).
    fn at(&self, p: Vec2, z: f64) -> bool {
        let (kx, ky) = self.key(p);
        (-1..=1).any(|dx| {
            (-1..=1).any(|dy| {
                self.cells
                    .get(&(kx + dx, ky + dy))
                    .is_some_and(|v| v.iter().any(|(q, qz)| *qz <= z + 1e-6 && q.dist(p) <= self.reach))
            })
        })
    }
}

struct Linker<'a> {
    cut: &'a Cut,
    allowed: Allowed<'a>,
    step: f64,
    cleared: Cleared,
}

impl Linker<'_> {
    /// Whether a straight move of the tool centre from `a` to `b` at height `h` crosses only
    /// ground that is clear: inside the allowed region, and either above the top of the material
    /// or cleared down to `h`.
    fn level_safe(&self, a: Vec2, b: Vec2, h: f64) -> bool {
        let n = (a.dist(b) / self.step).ceil() as usize;
        if n > MAX_SAMPLES {
            return false;
        }
        let above = h >= self.cut.heights.top - 1e-9;
        (0..=n.max(1)).all(|i| {
            let p = a.lerp(b, i as f64 / n.max(1) as f64);
            self.allowed.is_none_or(|ok| ok(p)) && (above || self.cleared.at(p, h))
        })
    }

    /// The nearest point beside the stock from which a straight cut reaches `p` through the region
    /// the tool may be in, with the tool standing in the air there (`touches` false); `None`: no
    /// direction is free.
    fn open_side(&self, p: Vec2, touches: &dyn Fn(Vec2) -> bool) -> Option<Vec2> {
        let reach = 1.0e4;
        let mut best: Option<(f64, Vec2)> = None;
        for k in 0..32 {
            let a = std::f64::consts::TAU * k as f64 / 32.0;
            let d = Vec2::new(a.cos(), a.sin());
            let limit = best.map_or(reach, |b| b.0);
            let (mut t, mut free) = (0.0, true);
            // March while the tool still touches the stock, inside the region it may be in.
            while t < limit && touches(p + d * t) {
                if self.allowed.is_some_and(|ok| !ok(p + d * t)) {
                    free = false;
                    break;
                }
                t += self.step;
            }
            if !free || t >= limit {
                continue;
            }
            // The first point past the stock edge: bisect between the last step and this one.
            let (mut lo, mut hi) = ((t - self.step).max(0.0), t);
            for _ in 0..24 {
                let mid = 0.5 * (lo + hi);
                if touches(p + d * mid) { lo = mid } else { hi = mid }
            }
            let e = p + d * hi;
            if hi < limit && self.allowed.is_none_or(|ok| ok(e)) {
                best = Some((hi, e));
            }
        }
        best.map(|b| b.1)
    }

    /// The moves that replace the link from `a` (where the last cut ended) to the plunge that
    /// ends at `b`; `None`: leave the planner's link.
    fn rewrite(&self, a: Vec3, b: Vec3) -> Option<Vec<Move>> {
        let link = &self.cut.link;
        let (pa, pb) = (Vec2::new(a.x, a.y), Vec2::new(b.x, b.y));
        let (feed, plunge) = (self.cut.feeds.cut, self.cut.feeds.plunge);
        let zl = a.z.max(b.z);
        let same_xy = pa.dist(pb) <= 1e-6;
        if link.stay_down {
            if same_xy && b.z <= a.z + 1e-9 {
                return Some(vec![Move::Feed { to: b, feed: plunge }]);
            }
            if self.level_safe(pa, pb, zl) {
                let mut out = Vec::new();
                if a.z < zl - 1e-9 {
                    out.push(Move::Feed { to: Vec3::new(a.x, a.y, zl), feed });
                }
                out.push(Move::Feed { to: Vec3::new(b.x, b.y, zl), feed });
                if b.z < zl - 1e-9 {
                    out.push(Move::Feed { to: b, feed: plunge });
                }
                return Some(out);
            }
        }
        if link.lift > 0.0 && !same_xy {
            // The lift above the cutting level; where that is still inside the layer being cut
            // (uncut around the next start), the floor of the level above, which the earlier
            // pass cleared.
            let heights = [zl + link.lift, zl + self.cut.stepdown];
            for (k, &h) in heights.iter().enumerate() {
                if k > 0 && h <= heights[0] + 1e-9 {
                    continue;
                }
                if h < self.cut.heights.retract - 1e-9 && self.level_safe(pa, pb, h) {
                    let up = Vec3::new(a.x, a.y, h);
                    let over = Vec3::new(b.x, b.y, h);
                    let mut out = Vec::new();
                    out.push(if link.lift_feed { Move::Feed { to: up, feed } } else { Move::Rapid { to: up } });
                    out.push(if link.lift_feed { Move::Feed { to: over, feed } } else { Move::Rapid { to: over } });
                    out.push(Move::Feed { to: b, feed: plunge });
                    return Some(out);
                }
            }
        }
        None
    }
}

/// Rewrites the links of `moves` that stay down or lift (as `cut.link` says); every other move
/// stays as it is.
///
/// With `in_stock` (outside roughing: whether a tool centre there still touches the stock) a plunge
/// into ground not cleared yet inside the stock is moved to the open side: the tool goes down in the
/// air beside the stock and cuts in from there, at the plunge's depth.
pub(crate) fn apply(moves: Vec<Move>, cut: &Cut, allowed: Allowed<'_>, radius: f64, in_stock: Allowed<'_>) -> Vec<Move> {
    if !cut.link.active() && in_stock.is_none() {
        return moves;
    }
    let mut linker = Linker { cut, allowed, step: (radius * 0.25).max(0.05), cleared: Cleared::new(radius) };
    let retract = cut.heights.retract;
    let mut out: Vec<Move> = Vec::with_capacity(moves.len());
    let mut pos: Option<Vec3> = None;
    let mut i = 0;
    while i < moves.len() {
        // A link: a rapid out of a cut, more rapids, then the vertical plunge that starts the next cut.
        if let (Move::Rapid { .. }, Some(a)) = (moves[i], pos) {
            if a.z < retract - 1e-9 {
                let mut j = i;
                let mut top = a;
                while let Some(Move::Rapid { to }) = moves.get(j) {
                    top = *to;
                    j += 1;
                }
                if let Some(Move::Feed { to: b, .. }) = moves.get(j) {
                    if (b.x - top.x).abs() <= 1e-9 && (b.y - top.y).abs() <= 1e-9 && b.z < top.z - 1e-9 {
                        if let Some(replacement) = linker.rewrite(a, *b) {
                            out.extend(replacement);
                            pos = Some(*b);
                            i = j + 1;
                            continue;
                        }
                    }
                }
            }
        }
        if let (Move::Feed { to, feed }, Some(from), Some(touches)) = (moves[i], pos, in_stock) {
            let vertical = (to.x - from.x).abs() <= 1e-9 && (to.y - from.y).abs() <= 1e-9 && to.z < from.z - 1e-9;
            let p = Vec2::new(to.x, to.y);
            if vertical && matches!(out.last(), Some(Move::Rapid { .. })) && touches(p) && !linker.cleared.at(p, to.z) {
                if let Some(e) = linker.open_side(p, touches) {
                    if let Some(Move::Rapid { to: last }) = out.last_mut() {
                        *last = Vec3::new(e.x, e.y, last.z);
                    }
                    out.push(Move::Feed { to: Vec3::new(e.x, e.y, to.z), feed });
                    out.push(Move::Feed { to, feed: cut.feeds.cut });
                    linker.cleared.add_cut(Vec3::new(e.x, e.y, to.z), to);
                    pos = Some(to);
                    i += 1;
                    continue;
                }
            }
        }
        match moves[i] {
            Move::Feed { to, .. } | Move::Arc { to, .. } => {
                if let Some(from) = pos {
                    match moves[i] {
                        Move::Arc { center, ccw, .. } => {
                            // The arc's chords stand for it.
                            let r = Vec2::new(from.x, from.y).dist(center);
                            let sweep = crate::path::arc_sweep(from, to, center, ccw);
                            let n = ((sweep.abs() * r / (linker.cleared.reach * 0.5)).ceil() as usize).clamp(1, 100_000);
                            let start = Vec2::new(from.x, from.y) - center;
                            let mut prev = from;
                            for k in 1..=n {
                                let t = k as f64 / n as f64;
                                let q = center + Vec2::from_angle(start.angle() + sweep * t) * r;
                                let next = Vec3::new(q.x, q.y, from.z + (to.z - from.z) * t);
                                linker.cleared.add_cut(prev, next);
                                prev = next;
                            }
                        }
                        _ => linker.cleared.add_cut(from, to),
                    }
                }
                pos = Some(to);
            }
            Move::Rapid { to } => pos = Some(to),
            _ => {}
        }
        out.push(moves[i]);
        i += 1;
    }
    out
}
