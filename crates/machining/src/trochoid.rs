//! Trochoidal clearing: loops along the centre line of a pocket, each as wide as the pocket is at that
//! place. How far one loop goes beyond the last follows from the engagement angle the cutter may have,
//! worked out exactly from the round areas already cleared. Only the part of a loop that cuts is
//! followed round; the way back crosses the cleared ground on a short D-shaped curve.
//!
//! Everything is planned for climb milling (loops counter-clockwise, the spindle clockwise); for
//! conventional milling the pocket is mirrored before and the path after.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use cad_values::{Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::entry::{Descent, Entry, EntryKind, helix_radius};
use crate::load::Stock;
use crate::offset::Shape;
use crate::params::Cut;
use crate::path::{MAX_MOVES, Move, Toolpath};
use crate::skeleton::Skeleton;
use crate::{CamError, Result, invalid};
use cad_geom::det::DetMath;

/// The smallest loop, in cutter radii: a channel has to be this much wider than the cutter each side.
pub(crate) const MIN_LOOP: f64 = 0.1;
/// Loops get this small where a corner closes in.
const LAST_LOOP: f64 = 0.005;
/// Directions a loop is looked at in.
const DIRS: usize = 72;
/// Points looked at on the front half of the rim.
const FRONT: usize = 48;
/// Longest piece of a loop written as one arc, so the feed can follow the load (radians).
const ARC: f64 = PI / 6.0;
/// A rim of material along the walls is taken off in up to this many passes beside each other; loops
/// are better for more.
const RIM_PASSES: f64 = 8.0;
/// Most loops at one depth.
const MAX_LOOPS: usize = 200_000;

/// A round area the cutter has cleared: the loop radius of its centre, not the cutter's edge.
#[derive(Clone, Copy, Debug)]
struct Disc {
    c: Vec2,
    rho: f64,
    /// The centre line node it belongs to.
    node: usize,
}

struct Tracer<'a> {
    shape: &'a Shape,
    skeleton: &'a Skeleton,
    r: f64,
    /// Largest engagement angle (radians).
    limit: f64,
    /// The material that stands before the first loop; without it everything does.
    material: Option<&'a Stock>,
    discs: Vec<Disc>,
    moves: Vec<Move>,
    at: Vec2,
    z: f64,
    /// The disc the cutter is in.
    here: usize,
}

/// The engagement angle of a cutter (radius `r`) whose centre is `q` from the middle of a cleared
/// circle of radius `cleared`, moving around it: half of the rim that stands outside.
fn angle_at(q: f64, cleared: f64, r: f64) -> f64 {
    if q + r <= cleared {
        0.0
    } else if q <= 1e-12 || q - r >= cleared {
        PI
    } else {
        ((cleared * cleared - q * q - r * r) / (2.0 * q * r)).clamp(-1.0, 1.0).det_acos()
    }
}

/// The loop radius at which the engagement in a circle cleared with loop radius `rho` is `limit`.
fn grown(rho: f64, r: f64, limit: f64) -> f64 {
    let cleared = rho + r;
    let s = r * limit.det_sin();
    (cleared * cleared - s * s).max(0.0).sqrt() - r * limit.det_cos()
}

impl Tracer<'_> {
    fn go(&mut self, to: Vec2) {
        if self.at.dist(to) > 1e-6 {
            self.moves.push(Move::Feed { to: to.extend(self.z), feed: 1.0 });
            self.at = to;
        }
    }

    /// Counter-clockwise about `c` by `sweep`, in pieces.
    fn turn(&mut self, c: Vec2, sweep: f64) {
        let start = self.at - c;
        if start.len() < 1e-6 || !(sweep > 1e-9) {
            return;
        }
        let n = (sweep / ARC).ceil().max(1.0) as usize;
        for k in 1..=n {
            let q = c + Vec2::from_angle(start.angle() + sweep * k as f64 / n as f64) * start.len();
            self.moves.push(Move::Arc { to: q.extend(self.z), center: c, ccw: true, feed: 1.0 });
            self.at = q;
        }
    }

    /// The cleared discs that matter most for a loop: the ones most like it.
    fn near(&self, c: Vec2, rho: f64) -> Vec<Disc> {
        let far = |d: &Disc| d.c.dist(c) + (d.rho - rho).abs();
        let mut near: Vec<Disc> = self.discs.iter().filter(|d| d.c.dist(c) < d.rho + rho + 2.0 * self.r).copied().collect();
        if near.len() > 16 {
            near.select_nth_unstable_by(15, |a, b| far(a).total_cmp(&far(b)));
            near.truncate(16);
        }
        near
    }

    /// At most this engagement at direction `k` of the loop: no cleared disc alone promises less.
    fn load(&self, near: &[Disc], c: Vec2, rho: f64, k: usize) -> f64 {
        let out = Vec2::from_angle(k as f64 * TAU / DIRS as f64);
        let p = c + out * rho;
        let bound = near
            .iter()
            .map(|d| {
                // The rim stands outside the cleared circle for `half` to both sides of the way out of
                // that circle; it cuts with its front half, ahead of the loop's own way out.
                let half = angle_at(p.dist(d.c), d.rho + self.r, self.r);
                let way = p - d.c;
                let lean = if way.len() > 1e-9 { way.dot(out.perp()).det_atan2(way.dot(out)) } else { 0.0 };
                ((lean + half).min(PI) - (lean - half).max(0.0)).max(0.0)
            })
            .fold(PI, f64::min);
        let Some(material) = self.material.filter(|_| bound > 0.0) else { return bound };
        // Only where material is left does the front half of the rim meet any.
        let hit = (0..FRONT)
            .filter(|i| {
                let q = p + Vec2::from_angle(out.angle() + (*i as f64 + 0.5) * PI / FRONT as f64) * (0.99 * self.r);
                material.at(q) && !near.iter().any(|d| q.dist(d.c) < d.rho + self.r)
            })
            .count();
        bound.min(hit as f64 * PI / FRONT as f64)
    }

    fn peak(&self, c: Vec2, rho: f64) -> f64 {
        let near = self.near(c, rho);
        (0..DIRS).map(|k| self.load(&near, c, rho, k)).fold(0.0, f64::max)
    }

    /// Where the cutter can go down without meeting material, and the radius that is free there: beside
    /// the stock, or in ground another cutter has cleared. With `any` also where it only just fits.
    fn open(&self, root: usize, any: bool) -> Option<(usize, f64)> {
        let material = self.material?;
        let least = self.r * if any { 1.02 } else { 1.1 };
        let nodes = &self.skeleton.nodes;
        let mut best: Option<(usize, f64)> = None;
        for (i, node) in nodes.iter().enumerate().filter(|(_, n)| n.room >= self.r * (1.0 + MIN_LOOP)) {
            let most = node.room.min(4.0 * self.r);
            if best.is_some_and(|b| most <= b.1) {
                continue;
            }
            let free = material.distance(node.p, most);
            if free > least && best.is_none_or(|b| free > b.1) && !self.skeleton.route(i, root).is_empty() {
                best = Some((i, free));
            }
        }
        best
    }

    /// Goes down at the root (or in a bore on the way to it) and opens the hole to its full loop in a
    /// spiral.
    fn enter(&mut self, root: usize, from: f64, cut: &Cut, entry: &Entry) -> Result<()> {
        let bore = self.open(root, matches!(entry.kind, EntryKind::Auto | EntryKind::Hole));
        if bore.is_none() && entry.kind == EntryKind::Hole {
            return invalid("there is no bore in the pocket that is wide and deep enough for this cutter");
        }
        let node = bore.map_or(root, |b| b.0);
        let (c, full) = (self.skeleton.nodes[node].p, self.skeleton.nodes[node].room - self.r);
        let h = &cut.heights;
        let start = (from + 0.2).min(h.retract);
        let feed = entry.feed.unwrap_or(cut.feeds.plunge);
        let way = Descent { c, r: self.r, from: start, z: self.z, room: full, feed };
        if bore.is_none() && matches!(entry.kind, EntryKind::Auto | EntryKind::Helix) && full < 0.1 * self.r {
            return Err(crate::CamError::NoRoom(c.x, c.y));
        }
        let half = helix_radius(self.r, full);
        self.at = match (bore, entry.kind) {
            (Some(_), _) | (None, EntryKind::Plunge) => c,
            (None, EntryKind::Ramp) => c + Vec2::new(half, 0.0),
            _ => way.start(entry),
        };
        if self.moves.is_empty() {
            self.moves.push(Move::Rapid { to: self.at.extend(h.clearance) });
        } else if let Some(p) = self.moves.iter().rev().find_map(Move::target) {
            self.moves.push(Move::Rapid { to: Vec3::new(p.x, p.y, h.retract) });
            self.moves.push(Move::Rapid { to: self.at.extend(h.retract) });
        }
        if self.moves.iter().rev().find_map(Move::target).is_some_and(|p| p.z > h.retract) {
            self.moves.push(Move::Rapid { to: self.at.extend(h.retract) });
        }
        let rho = if let Some((_, clear)) = bore {
            // In the air all the way.
            self.moves.push(Move::Feed { to: c.extend(self.z), feed: cut.feeds.cut });
            let rho = (clear - self.r).min(full);
            self.go(c + Vec2::new(rho, 0.0));
            rho
        } else {
            entry.speed(true, &mut self.moves);
            self.moves.push(Move::Feed { to: self.at.extend(start), feed: cut.feeds.cut });
            let rho = match entry.kind {
                EntryKind::Ramp => {
                    self.at = way.ramp(entry, Vec2::new(1.0, 0.0), half, &mut self.moves)?;
                    half
                }
                EntryKind::Plunge => {
                    way.plunge(&mut self.moves);
                    full.min(0.15 * self.r)
                }
                _ => {
                    self.at = way.wind(entry, &mut self.moves)?;
                    half
                }
            };
            entry.speed(false, &mut self.moves);
            if entry.kind == EntryKind::Plunge {
                self.go(c + Vec2::new(rho, 0.0));
            }
            rho
        };
        self.turn(c, TAU);
        let (mut before, mut now) = (rho, rho);
        while now < full - 1e-9 {
            let next = full.min(grown(before, self.r, self.limit)).min(now + 0.5 * (grown(now, self.r, self.limit) - now));
            if !(next > now + 1e-7) {
                return invalid("the engagement angle is too small for this cutter");
            }
            self.widen(c, now, next);
            (before, now) = (now, next);
            self.check()?;
        }
        self.turn(c, TAU);
        self.discs.push(Disc { c, rho: full, node });
        self.here = self.discs.len() - 1;
        if node != root {
            let way = self.skeleton.route(node, root);
            self.follow(&way)?;
        }
        Ok(())
    }

    /// Half a turn about `c` that opens the loop from radius `now` to `next`.
    fn widen(&mut self, c: Vec2, now: f64, next: f64) {
        let u = (self.at - c) * (1.0 / now.max(1e-12));
        let mid = c - u * ((next - now) * 0.5);
        self.turn(mid, PI);
    }

    fn check(&self) -> Result<()> {
        if self.moves.len() > MAX_MOVES || self.discs.len() > MAX_LOOPS {
            return Err(CamError::TooLarge("the pocket needs too many loops for this cutter and engagement".into()));
        }
        Ok(())
    }

    /// From where the cutter is to `to`, on cleared ground: across the last loop when it holds both
    /// (leaving and arriving in the direction of travel), along the centre line otherwise.
    fn travel(&mut self, to: Vec2, c: Vec2, rho: f64) {
        let last = self.discs[self.here];
        let inside = |d: &Disc, p: Vec2| p.dist(d.c) <= d.rho + 0.02 * self.r;
        if inside(&last, to) && inside(&last, self.at) {
            let round = 0.4 * rho.min(last.rho);
            let (out, back) = (self.at - last.c, to - c);
            if out.len() > round && back.len() > round && round > 0.02 * self.r {
                let c1 = last.c + out * (1.0 - round / out.len());
                let c2 = c + back * (1.0 - round / back.len());
                if c1.dist(c2) > 1e-3 {
                    // The line touches both rounds on their right: travel stays counter-clockwise.
                    let side = (c2 - c1).angle() - FRAC_PI_2;
                    let (s1, s2) = ((side - out.angle()).rem_euclid(TAU), (back.angle() - side).rem_euclid(TAU));
                    if s1 + s2 < 1.5 * PI {
                        self.turn(c1, s1);
                        self.go(c2 + Vec2::from_angle(side) * round);
                        self.turn(c2, s2);
                    }
                }
            }
            self.go(to);
            return;
        }
        let home =
            self.discs.iter().enumerate().filter(|(_, d)| inside(d, to)).min_by(|a, b| a.1.c.dist(c).total_cmp(&b.1.c.dist(c))).map(|(i, _)| i);
        let home = home.unwrap_or(self.here);
        let way = self.skeleton.route(last.node, self.discs[home].node);
        let points: Vec<Vec2> = way.iter().map(|i| self.skeleton.nodes[*i].p).collect();
        for p in crate::trochoid::thin(&points, 0.02 * self.r) {
            self.go(p);
        }
        self.go(to);
    }

    /// One loop of radius `rho` about `c`: only where it cuts.
    fn ring(&mut self, node: usize, c: Vec2, rho: f64) -> Result<()> {
        let near = self.near(c, rho);
        let cuts: Vec<bool> = (0..DIRS).map(|k| self.load(&near, c, rho, k) > 0.03).collect();
        let step = TAU / DIRS as f64;
        // The widest gap without a cut: the loop starts at its end.
        let mut gap = (0, 0);
        let mut run = 0;
        for i in 0..2 * DIRS {
            run = if cuts[i % DIRS] { 0 } else { run + 1 };
            if run > gap.0 {
                gap = (run.min(DIRS), i);
            }
        }
        if gap.0 >= DIRS {
            // Nothing left to cut here: cleared all the same.
            self.discs.push(Disc { c, rho, node });
            return Ok(());
        }
        if gap.0 < 4 {
            // It cuts all round: open the loop from where the cutter is, then go right round.
            let start = c + Vec2::from_angle((self.at - c).angle()) * rho;
            self.travel(start, c, rho);
            self.go(start);
            self.turn(c, TAU);
        } else {
            let first = (gap.1 as f64) * step;
            let sweep = (DIRS + 1 - gap.0) as f64 * step;
            let start = c + Vec2::from_angle(first) * rho;
            self.travel(start, c, rho);
            self.turn(c, sweep);
        }
        self.discs.push(Disc { c, rho, node });
        self.here = self.discs.len() - 1;
        self.check()
    }

    /// The centre line is found from samples and may end before the cutter touches both walls of a
    /// corner: goes on in the same direction until it does.
    fn reach_corner(&self, line: &mut Vec<(f64, Vec2, f64, usize)>) {
        let Some(&(s, p, rho, node)) = line.last() else { return };
        // The direction over the last bit, which must be closing in.
        let Some(before) = line.iter().rev().find(|l| s - l.0 > 0.1 * self.r) else { return };
        if rho >= before.2 - 1e-3 * self.r {
            return;
        }
        let u = (p - before.1) * (1.0 / p.dist(before.1).max(1e-12));
        let least = self.r * (1.0 + LAST_LOOP);
        let (mut on, mut hop) = (0.0, self.r);
        while hop > 1e-4 * self.r {
            if self.shape.clear(p + u * (on + hop), least) {
                on += hop;
            }
            hop *= 0.5;
        }
        // In short steps: the loops take their radius between them.
        for k in 1..=8 {
            let d = on * f64::from(k) / 8.0;
            let q = p + u * d;
            line.push((s + d, q, (self.shape.dist(q) - self.r).max(0.0), node));
        }
    }

    /// Along one run of the centre line, loop by loop.
    fn follow(&mut self, run: &[usize]) -> Result<()> {
        // Arc length along the run, with the loop radius at every node.
        let nodes = &self.skeleton.nodes;
        let mut line: Vec<(f64, Vec2, f64, usize)> = Vec::with_capacity(run.len());
        for &i in run {
            let s = line.last().map_or(0.0, |l: &(f64, Vec2, f64, usize)| l.0 + l.1.dist(nodes[i].p));
            line.push((s, nodes[i].p, (nodes[i].room - self.r).max(0.0), i));
        }
        self.reach_corner(&mut line);
        let Some(end) = line.last().map(|l| l.0) else { return Ok(()) };
        let place = |s: f64| {
            let k = line.partition_point(|l| l.0 < s).clamp(1, line.len().max(2) - 1);
            let (Some(a), Some(b)) = (line.get(k - 1), line.get(k)) else { return line[0] };
            let t = if b.0 > a.0 { ((s - a.0) / (b.0 - a.0)).clamp(0.0, 1.0) } else { 1.0 };
            (s, a.1.lerp(b.1, t), a.2 + (b.2 - a.2) * t, if t < 0.5 { a.3 } else { b.3 })
        };
        let tiny = 0.001 * self.r;
        let mut s = 0.0;
        while s < end - 1e-9 {
            // As far as the loop may go at the allowed engagement.
            let ok = |t: &Self, s: f64| {
                let (_, c, rho, _) = place(s);
                t.peak(c, rho) <= t.limit
            };
            let mut reach = s;
            // In material partly gone a loop may meet nothing although there was something on the way.
            let mut hop = if self.material.is_some() { 0.5 } else { 2.0 } * self.r;
            while hop > tiny {
                let to = (reach + hop).min(end);
                if to > reach && ok(self, to) {
                    reach = to;
                }
                hop *= 0.5;
            }
            if reach > s + tiny || (reach >= end && reach > s) {
                let (_, c, rho, node) = place(reach);
                self.ring(node, c, rho)?;
                s = reach;
                continue;
            }
            // The pocket opens up faster than that: step on a little and open the loop there ring by ring.
            s = (s + 0.3 * self.r).min(end);
            let (_, c, rho, node) = place(s);
            let mut rings = 0;
            loop {
                let (mut lo, mut hi) = (0.0, rho);
                if self.peak(c, rho) <= self.limit {
                    lo = rho;
                } else {
                    for _ in 0..24 {
                        let mid = 0.5 * (lo + hi);
                        if self.peak(c, mid) <= self.limit { lo = mid } else { hi = mid }
                    }
                }
                rings += 1;
                if (lo < rho && lo < 0.001 * self.r) || rings > 10_000 {
                    return invalid("the pocket opens too abruptly for loops along its centre line");
                }
                self.ring(node, c, lo)?;
                if lo >= rho - 1e-6 {
                    break;
                }
            }
        }
        Ok(())
    }
}

/// When the centre line nowhere runs through free ground: the widest free place the cutter fits in (a drilled
/// bore) becomes part of it, joined straight to its nearest point.
fn reach_bore(skeleton: &mut Skeleton, shape: &Shape, material: &Stock, r: f64) {
    let wide = r * (1.0 + MIN_LOOP);
    if skeleton.nodes.iter().any(|n| n.room >= wide && !material.at(n.p) && material.distance(n.p, 1.1 * r) > 1.02 * r) {
        return;
    }
    let (min, max) = shape.bounds();
    let step = (0.1 * r).max(((max.x - min.x) * (max.y - min.y) / 1.0e6).max(0.0).sqrt());
    let (nx, ny) = (((max.x - min.x) / step) as usize, ((max.y - min.y) / step) as usize);
    let mut best: Option<(Vec2, f64)> = None;
    for k in 0..nx.saturating_mul(ny).min(2_000_000) {
        let p = min + Vec2::new(((k % nx) as f64 + 0.5) * step, ((k / nx) as f64 + 0.5) * step);
        if material.at(p) || material.touches(p, r) {
            continue;
        }
        let free = material.distance(p, 4.0 * r);
        if free > 1.02 * r && best.is_none_or(|b| free > b.1) && shape.clear(p, wide) {
            best = Some((p, free));
        }
    }
    let Some((at, _)) = best else { return };
    let mut near: Vec<usize> = (0..skeleton.nodes.len()).filter(|i| skeleton.nodes[*i].room >= wide).collect();
    near.sort_by(|a, b| skeleton.nodes[*a].p.dist(at).total_cmp(&skeleton.nodes[*b].p.dist(at)));
    for end in near.into_iter().take(200) {
        let to = skeleton.nodes[end].p;
        let n = (at.dist(to) / (0.2 * r)).ceil().max(1.0) as usize;
        let line: Vec<Vec2> = (0..n).map(|k| at.lerp(to, k as f64 / n as f64)).collect();
        if n < 5_000 && line.iter().all(|p| shape.clear(*p, wide)) {
            // From the centre line out to the bore, every node leading back to the one before.
            let mut parent = end;
            for p in line.into_iter().rev() {
                skeleton.nodes.push(crate::skeleton::Node { p, room: shape.dist(p), parent });
                parent = skeleton.nodes.len() - 1;
            }
            return;
        }
    }
}

/// `points` without the ones within `tol` of a straight way.
pub(crate) fn thin(points: &[Vec2], tol: f64) -> Vec<Vec2> {
    let mut out = Vec::new();
    let mut from = 0;
    while from + 1 < points.len() {
        let mut to = from + 1;
        while to + 1 < points.len() && to - from < 400 {
            let (a, b) = (points[from].extend(0.0), points[to + 1].extend(0.0));
            if points[from + 1..=to].iter().any(|p| p.extend(0.0).dist_to_segment(a, b) > tol) {
                break;
            }
            to += 1;
        }
        out.push(points[to]);
        from = to;
    }
    out
}

/// Clears `shape` (the pocket with the stock to leave already off its walls) at every depth of `cut`,
/// the engagement never planned above `limit` (radians), and runs along the walls at the end. The feeds
/// of the level moves are left at 1: the load decides them.
pub(crate) fn clear(shape: &Shape, r: f64, limit: f64, cut: &Cut, entry: &Entry, material: Option<&Stock>) -> Result<Vec<Move>> {
    let spacing = r / 6.0;
    let mut skeleton = Skeleton::new(shape, r * (1.0 + LAST_LOOP), spacing)?;
    if let Some(material) = material {
        reach_bore(&mut skeleton, shape, material, r);
    }
    let skeleton = skeleton;
    let wide = |part: &&crate::skeleton::Part| skeleton.nodes[part.root].room >= r * (1.0 + MIN_LOOP);
    let mut t =
        Tracer { shape, skeleton: &skeleton, r, limit, material, discs: Vec::new(), moves: Vec::new(), at: Vec2::new(0.0, 0.0), z: 0.0, here: 0 };
    let walls = shape.offset(r)?;
    if material.is_some() && t.walls_do(cut)? {
        return Ok(t.moves);
    }
    if !skeleton.parts.iter().any(|p| wide(&p)) {
        return invalid(format!(
            "the channel is too narrow for loops: it has to be at least {:.2} mm wide for this cutter",
            2.0 * r * (1.0 + MIN_LOOP)
        ));
    }
    let mut above = cut.heights.top;
    for z in cut.levels()? {
        t.z = z;
        t.discs.clear();
        for part in skeleton.parts.iter().filter(wide) {
            // A part the loops have already covered needs no way in.
            let root = skeleton.nodes[part.root];
            if t.discs.iter().any(|d| d.c.dist(root.p) + root.room - r <= d.rho + 0.02 * r) && part.runs.len() <= 1 {
                continue;
            }
            t.enter(part.root, above, cut, entry)?;
            for run in &part.runs {
                t.follow(run)?;
            }
        }
        for wall in &walls {
            t.wall(wall, cut)?;
        }
        t.check()?;
        above = z;
    }
    Ok(t.moves)
}

impl Tracer<'_> {
    /// Where only a rim stands along the walls, thin enough for a few passes: those passes alone, from the
    /// outside in. `false` when they ask too much of the cutter or leave ground standing.
    fn walls_do(&mut self, cut: &Cut) -> Result<bool> {
        let Some(material) = self.material else { return Ok(false) };
        let levels = cut.levels()?;
        let [z] = levels.as_slice() else { return Ok(false) };
        self.z = *z;
        let mut left = material.clone();
        let mut heavy = false;
        let wide = self.r * (1.0 - self.limit.det_cos());
        let mut depth = 0.0_f64;
        left.keep(|p| {
            depth = depth.max(self.shape.dist(p));
            true
        });
        let passes = (depth / wide - 0.01).ceil().max(1.0);
        if passes > RIM_PASSES {
            return Ok(false);
        }
        let wide = depth / passes;
        let mut walls = Vec::new();
        for k in (0..passes as usize).rev() {
            walls.extend(self.shape.offset(self.r + wide * k as f64)?);
        }
        for wall in &walls {
            let mut near = left.clone();
            near.keep(|p| wall.iter().any(|w| w.dist(p) < self.r));
            if near.area() < 1e-3 * self.r * self.r {
                continue;
            }
            heavy |= !self.wall_in_air(wall, &mut left, self.limit * 1.1, cut)?;
            if heavy {
                break;
            }
        }
        if !heavy {
            // What lies further from the walls than the cutter reaches needs more than this.
            left.keep(|p| self.shape.dist(p) >= 0.98 * self.r);
            heavy = left.area() > 0.02 * self.r * self.r;
        }
        if heavy {
            self.moves.clear();
        }
        Ok(!heavy && !self.moves.is_empty())
    }

    /// One pass along `wall` in the material `left`, started and ended where the cutter stands free;
    /// `false` (and nothing done) when there is no such place or the cutter would stand deeper in the
    /// material than `most`.
    fn wall_in_air(&mut self, wall: &[crate::piece::Piece], left: &mut Stock, most: f64, cut: &Cut) -> Result<bool> {
        let mut best: Option<(f64, usize, f64, Vec2)> = None;
        for (i, piece) in wall.iter().enumerate().take(400) {
            for t in [0.5, 0.25, 0.75] {
                let (w, way) = (piece.point_at(t), piece.tangent_at(t));
                for k in 0..=20 {
                    let d = 0.25 * self.r * f64::from(k);
                    if best.is_some_and(|b| d >= b.0) {
                        break;
                    }
                    for u in (0..24).map(|a| Vec2::from_angle(f64::from(a) * TAU / 24.0)) {
                        let q = w + u * d;
                        // Coming in along the wall is gentler than square to it.
                        let cost = d * (2.0 + u.dot(way));
                        if best.is_some_and(|b| cost >= b.0) || left.touches(q, 1.02 * self.r) {
                            continue;
                        }
                        let n = (d / (0.2 * self.r)).ceil().max(1.0) as usize;
                        if (1..=n).all(|j| self.shape.clear(w + u * (d * j as f64 / n as f64), self.r * 0.9999)) {
                            best = Some((cost, i, t, q));
                        }
                    }
                }
            }
        }
        let Some((_, i, t, from)) = best else { return Ok(false) };
        let before = (self.moves.len(), self.at);
        self.along(wall, (i, t), from, cut);
        let path = Toolpath { moves: self.moves[before.0..].to_vec() };
        let (angles, _) = crate::load::measure_in(&path, left, self.r, &[self.z])?;
        // The way in (three moves and the one to the wall) is short: its load lowers its feed only.
        if angles.iter().skip(4).flatten().any(|a| *a > most) {
            self.moves.truncate(before.0);
            self.at = before.1;
            return Ok(false);
        }
        for piece in wall {
            let n = (piece.length() / (0.05 * self.r)).ceil().clamp(1.0, 1.0e5) as usize;
            for k in 0..=n {
                left.cut(piece.point_at(k as f64 / n as f64), self.r);
            }
        }
        Ok(true)
    }

    /// Along a wall, for what the loops left between them: from the cleared ground beside its start.
    fn wall(&mut self, wall: &[crate::piece::Piece], cut: &Cut) -> Result<()> {
        // Starts in the middle of the longest straight or arc, away from the corners.
        let Some(i) = (0..wall.len()).max_by(|a, b| wall[*a].length().total_cmp(&wall[*b].length())) else { return Ok(()) };
        let start = wall[i].point_at(0.5);
        let near = self.discs.iter().min_by(|a, b| (start.dist(a.c) - a.rho).total_cmp(&(start.dist(b.c) - b.rho))).copied();
        if let Some(d) = near.filter(|d| start.dist(d.c) <= d.rho + 0.3 * self.r) {
            self.along(wall, (i, 0.5), d.c, cut);
            return Ok(());
        }
        // A wall the loops never came near: a channel that was left out, or only a thin rim stood there.
        let Some(material) = self.material else { return Ok(()) };
        let mut left = material.clone();
        for d in &self.discs {
            left.cut(d.c, d.rho + self.r);
        }
        self.wall_in_air(wall, &mut left, self.limit * 1.1, cut)?;
        Ok(())
    }

    /// Down at `from`, to the place `at` (piece, share of it) of `wall`, once around, and back.
    fn along(&mut self, wall: &[crate::piece::Piece], at: (usize, f64), from: Vec2, cut: &Cut) {
        let (i, t) = at;
        let h = &cut.heights;
        if self.moves.is_empty() {
            self.moves.push(Move::Rapid { to: from.extend(h.clearance) });
        } else {
            self.moves.push(Move::Rapid { to: self.at.extend(h.retract) });
        }
        self.moves.push(Move::Rapid { to: from.extend(h.retract) });
        self.moves.push(Move::Feed { to: from.extend(self.z), feed: cut.feeds.plunge });
        self.at = from;
        self.go(wall[i].point_at(t));
        let mut line = vec![wall[i].sub(t, 1.0)];
        line.extend(wall[i + 1..].iter().chain(&wall[..i]).copied());
        line.push(wall[i].sub(0.0, t));
        for piece in line {
            let n = match piece {
                crate::piece::Piece::Line { .. } => piece.length() / (0.5 * self.r),
                crate::piece::Piece::Arc { sweep, .. } => sweep.abs() / ARC,
            };
            let n = (n.ceil() as usize).clamp(1, 100_000);
            for k in 1..=n {
                let to = piece.point_at(k as f64 / n as f64).extend(self.z);
                self.moves.push(match piece {
                    crate::piece::Piece::Line { .. } => Move::Feed { to, feed: 1.0 },
                    crate::piece::Piece::Arc { c, sweep, .. } => Move::Arc { to, center: c, ccw: sweep > 0.0, feed: 1.0 },
                });
            }
        }
        self.go(from);
        self.at = from;
    }
}
