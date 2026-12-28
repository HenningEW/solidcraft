//! Thinning a roughing path for controls with a short lookahead.
//!
//! A control reads only so many blocks ahead (200 to 400 are common). When the blocks are so
//! short that this window does not span the distance the axes need to brake from the feed, the
//! control slows down below the programmed feed. [`thin_path`] replaces runs of short level cutting
//! moves with fewer lines and arcs that stay within a tolerance of the original path.
//!
//! How it works, per run of level cutting moves (same height, same feed; everything else, from
//! rapids to plunges, is copied untouched):
//!
//! 1. The run is cut into the fewest lines and arcs (greedy, longest first) that stay within half
//!    the tolerance of the original, so the path stays smooth. Chords of an arc become one G2/G3.
//! 2. Where a piece is still shorter than the least length the window needs, neighbouring pieces
//!    are merged further, up to the full tolerance measured from the ORIGINAL path (never from the
//!    result of step 1, so the errors do not add up).
//! 3. Windows of `lookahead` consecutive pieces that still span less than the braking distance
//!    are counted in [`Thinned::short_of_lookahead`] so the caller can warn.
//!
//! Every accepted piece is checked against the original in both directions (each point of one
//! path is within tolerance of the other), which keeps the start and end points exactly.

use std::f64::consts::{PI, TAU};

use cad_geom::det;
use cad_values::{Vec2, Vec3};

use crate::path::Move;

/// What the machine and the operation allow.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThinLimits {
    /// Blocks the control reads ahead; zero: not known, the braking distance asks nothing.
    pub lookahead: u32,
    /// How fast the axes speed up (m/s²); zero or less: not known, only step 1 runs.
    pub acceleration: f64,
    /// Blocks per second the control gets through; zero or less: not known, nothing is forced.
    /// Segments are then at least the feed (mm/s) over this long.
    pub block_rate: f64,
    /// The cutting feed (mm/min); no run is assumed faster.
    pub feed: f64,
    /// How far the result may be from the original path (mm).
    pub tolerance: f64,
}

/// The thinned moves and what thinning did.
#[derive(Clone, Debug, PartialEq)]
pub struct Thinned {
    pub moves: Vec<Move>,
    /// Moves before and after.
    pub before: usize,
    pub after: usize,
    /// The largest distance of an accepted replacement from the original (mm).
    pub max_deviation: f64,
    /// Windows of `lookahead` consecutive moves that still span less than the braking distance.
    pub short_of_lookahead: usize,
}

type P = (f64, f64);

fn dist(a: P, b: P) -> f64 {
    det::hypot(a.0 - b.0, a.1 - b.1)
}

/// Samples of the original run (a polyline that follows its arcs within `chord` mm) and the
/// sample index of every move end.
struct Run {
    pts: Vec<P>,
    /// `verts[k]` is the sample index where move `k - 1` ends (`verts[0]` = 0, the start).
    verts: Vec<usize>,
    z: Vec<f64>,
    /// The feed of every original move.
    feeds: Vec<f64>,
}

/// A candidate replacement for the samples from one vertex to another.
#[derive(Clone, Copy)]
enum Kind {
    /// An original move, copied unchanged.
    Orig,
    Line,
    Arc {
        center: P,
        ccw: bool,
    },
}

#[derive(Clone, Copy)]
struct Piece {
    from: usize,
    to: usize,
    kind: Kind,
    /// Length along the piece (mm).
    len: f64,
}

fn sample_arc(out: &mut Vec<P>, from: P, to: P, center: P, ccw: bool, chord: f64) {
    let r = dist(from, center);
    let a0 = det::atan2(from.1 - center.1, from.0 - center.0);
    let a1 = det::atan2(to.1 - center.1, to.0 - center.0);
    let raw = (a1 - a0).rem_euclid(TAU);
    let sweep = if dist(from, to) < 1e-9 {
        0.0
    } else if ccw {
        raw
    } else {
        raw - TAU
    };
    let step = if r > chord { 2.0 * det::acos((1.0 - chord / r).clamp(-1.0, 1.0)) } else { PI / 2.0 };
    let n = ((sweep.abs() / step.max(1e-6)).ceil() as usize).clamp(1, 20_000);
    for i in 1..n {
        let a = a0 + sweep * (i as f64 / n as f64);
        out.push((center.0 + r * det::cos(a), center.1 + r * det::sin(a)));
    }
    out.push(to);
}

fn arc_len(r: f64, sweep: f64) -> f64 {
    r * sweep.abs()
}

/// The largest distance of the samples `a..=b` from the straight line through the two ends, or
/// `None` when one is farther than `tol`. Every point of the line is then also near the samples:
/// the position along the line changes continuously from one end to the other.
fn fit_line(pts: &[P], a: usize, b: usize, tol: f64) -> Option<f64> {
    let (pa, pb) = (pts[a], pts[b]);
    let len = dist(pa, pb);
    if len < 1e-9 {
        return None;
    }
    let (dx, dy) = ((pb.0 - pa.0) / len, (pb.1 - pa.1) / len);
    let mut worst = 0.0f64;
    for &p in &pts[a..=b] {
        let (rx, ry) = (p.0 - pa.0, p.1 - pa.1);
        let t = rx * dx + ry * dy;
        let d = if t < 0.0 {
            dist(p, pa)
        } else if t > len {
            dist(p, pb)
        } else {
            (rx * dy - ry * dx).abs()
        };
        // `!(d <= tol)`: a NaN point is not within the tolerance either, the run is left as it is.
        if !(d <= tol) {
            return None;
        }
        worst = worst.max(d);
    }
    Some(worst)
}

/// An arc through the two ends and a sample in between that the samples `a..=b` follow within `tol`.
fn fit_arc(pts: &[P], a: usize, b: usize, tol: f64) -> Option<(P, bool, f64, f64)> {
    if b < a + 2 {
        return None;
    }
    let (pa, pb, pm) = (pts[a], pts[b], pts[(a + b) / 2]);
    let (bx, by, cx, cy) = (pb.0 - pa.0, pb.1 - pa.1, pm.0 - pa.0, pm.1 - pa.1);
    let det = 2.0 * (bx * cy - by * cx);
    if det.abs() < 1e-12 || dist(pa, pb) < 1e-6 {
        return None;
    }
    let (b2, c2) = (bx * bx + by * by, cx * cx + cy * cy);
    let center = (pa.0 + (cy * b2 - by * c2) / det, pa.1 + (bx * c2 - cx * b2) / det);
    let r = dist(center, pa);
    if !(r.is_finite() && r >= 10.0 * tol.max(1e-6) && r <= 1.0e5) {
        return None;
    }
    let ang = |p: P| det::atan2(p.1 - center.1, p.0 - center.0);
    let (th_a, th_b, th_m) = (ang(pa), ang(pb), ang(pm));
    let ccw_sweep = (th_b - th_a).rem_euclid(TAU);
    let ccw = (th_m - th_a).rem_euclid(TAU) < ccw_sweep;
    let sweep = if ccw { ccw_sweep } else { TAU - ccw_sweep };
    if !(1e-6..=350f64.to_radians()).contains(&sweep) {
        return None;
    }
    let dir = if ccw { 1.0 } else { -1.0 };
    let eps = tol / r;
    let mut worst = 0.0f64;
    let mut unwrapped = 0.0;
    let mut prev_angle = th_a;
    for k in a..=b {
        let p = pts[k];
        let d = dist(p, center);
        let off = (d - r).abs();
        if !(off <= tol) {
            return None;
        }
        worst = worst.max(off);
        let th = ang(p);
        let mut step = th - prev_angle;
        while step > PI {
            step -= TAU;
        }
        while step < -PI {
            step += TAU;
        }
        unwrapped += step;
        prev_angle = th;
        let along = unwrapped * dir;
        if along < -eps || along > sweep + eps {
            return None;
        }
        // The edge to the next sample is straight: at its nearest point to the centre it dips
        // inside the circle.
        if k < b {
            let q = pts[k + 1];
            let (ex, ey) = (q.0 - p.0, q.1 - p.1);
            let l2 = ex * ex + ey * ey;
            if l2 > 1e-18 {
                let t = (((center.0 - p.0) * ex + (center.1 - p.1) * ey) / l2).clamp(0.0, 1.0);
                let near = dist((p.0 + ex * t, p.1 + ey * t), center);
                if (r - near) > tol {
                    return None;
                }
                worst = worst.max((r - near).max(0.0));
            }
        }
    }
    // The samples must wind exactly once from one end to the other: then every angle of the arc
    // has a sample within `tol` radially.
    if (unwrapped * dir - sweep).abs() > 0.05 {
        return None;
    }
    Some((center, ccw, sweep, worst))
}

/// A line or an arc over the samples of vertices `from..to`; `None` when neither fits.
fn fit(run: &Run, from: usize, to: usize, tol: f64) -> Option<(Piece, f64)> {
    let (a, b) = (run.verts[from], run.verts[to]);
    if let Some(dev) = fit_line(&run.pts, a, b, tol) {
        return Some((Piece { from, to, kind: Kind::Line, len: dist(run.pts[a], run.pts[b]) }, dev));
    }
    let (center, ccw, sweep, dev) = fit_arc(&run.pts, a, b, tol)?;
    let r = dist(center, run.pts[a]);
    Some((Piece { from, to, kind: Kind::Arc { center, ccw }, len: arc_len(r, sweep) }, dev))
}

/// The longest replacement that starts at vertex `at` and ends at one of `ends` (increasing
/// vertex numbers), found by doubling the reach and then bisecting. `None`: not even the first.
fn farthest(run: &Run, at: usize, ends: &[usize], tol: f64) -> Option<(Piece, f64)> {
    let try_at = |i: usize| fit(run, at, ends[i], tol);
    let mut best: Option<(usize, (Piece, f64))> = None;
    let mut step = 1usize;
    let mut fail = ends.len();
    let mut i = 0usize;
    while i < ends.len() {
        match try_at(i) {
            Some(f) => best = Some((i, f)),
            None => {
                fail = i;
                break;
            }
        }
        i += step;
        step *= 2;
    }
    let (mut lo, mut found) = match best {
        Some((i, f)) => (i, f),
        None => return None,
    };
    let mut hi = fail.min(ends.len());
    while hi > lo + 1 {
        let mid = (lo + hi) / 2;
        match try_at(mid) {
            Some(f) => {
                lo = mid;
                found = f;
            }
            None => hi = mid,
        }
    }
    Some(found)
}

fn piece_move(run: &Run, orig: &[Move], p: &Piece) -> Move {
    // The slowest feed of what the piece replaces: roughing feeds follow the load, so a merged
    // piece never runs faster than any of its parts did.
    let feed = run.feeds[p.from..p.to].iter().copied().fold(f64::INFINITY, f64::min);
    let end = run.pts[run.verts[p.to]];
    let to = Vec3::new(end.0, end.1, run.z[p.to]);
    match p.kind {
        Kind::Orig => orig[p.from],
        Kind::Line => Move::Feed { to, feed },
        Kind::Arc { center, ccw } => Move::Arc { to, center: Vec2::new(center.0, center.1), ccw, feed },
    }
}

/// Thins one run of `orig` (level cutting moves from `start`, feeds within a few percent of each
/// other). Returns the moves and the worst deviation.
fn thin_run(start: Vec3, orig: &[Move], limits: &ThinLimits, tol: f64) -> (Vec<Move>, f64) {
    let feeds: Vec<f64> = orig.iter().map(|m| level_feed(m, Vec3::new(f64::NAN, f64::NAN, f64::NAN)).unwrap_or(0.0)).collect();
    let feed = feeds.iter().copied().fold(0.0, f64::max);
    let mut run = Run { pts: vec![(start.x, start.y)], verts: vec![0], z: vec![start.z], feeds };
    let mut at = (start.x, start.y);
    // Sampling error of the arcs is part of the budget: 5 % of the tolerance.
    let chord = tol * 0.05;
    for m in orig {
        match *m {
            Move::Feed { to, .. } => run.pts.push((to.x, to.y)),
            Move::Arc { to, center, ccw, .. } => sample_arc(&mut run.pts, at, (to.x, to.y), (center.x, center.y), ccw, chord),
            _ => {}
        }
        if let Some(to) = m.target() {
            at = (to.x, to.y);
            run.verts.push(run.pts.len() - 1);
            run.z.push(to.z);
        }
    }
    let n = orig.len();
    let fit_tol = tol * 0.9;
    let v = (if feed > 0.0 { feed } else { limits.feed }).max(0.0) / 60.0;
    let braking = if limits.acceleration > 0.0 { v * v / (2.0 * limits.acceleration * 1000.0) } else { 0.0 };
    let by_rate = if limits.block_rate > 0.0 && limits.block_rate.is_finite() { v / limits.block_rate } else { 0.0 };
    // No lookahead given (zero): the braking distance asks nothing.
    let by_window = if limits.lookahead > 0 { braking / f64::from(limits.lookahead) } else { 0.0 };
    let min_len = by_window.max(by_rate);
    let min_len = if min_len.is_finite() { min_len } else { 0.0 };
    // Step 1: smooth, half of the usable tolerance when step 2 can still use the rest.
    let tol1 = if min_len > 0.0 { fit_tol * 0.5 } else { fit_tol };
    let all: Vec<usize> = (1..=n).collect();
    let mut worst = 0.0f64;
    let mut pieces: Vec<Piece> = Vec::new();
    let mut i = 0;
    while i < n {
        let orig_piece = |k: usize| Piece { from: k, to: k + 1, kind: Kind::Orig, len: piece_len(&run, orig, k) };
        match farthest(&run, i, &all[i..], tol1) {
            Some((p, dev)) if p.to > i + 1 => {
                worst = worst.max(dev);
                pieces.push(p);
                i = p.to;
            }
            _ => {
                pieces.push(orig_piece(i));
                i += 1;
            }
        }
    }
    // Step 2: merge pieces that are still too short, up to the full tolerance.
    if min_len > 0.0 {
        let bounds: Vec<usize> = pieces.iter().map(|p| p.to).collect();
        let mut merged: Vec<Piece> = Vec::new();
        let mut k = 0;
        while k < pieces.len() {
            let p = pieces[k];
            if p.len >= min_len || k + 1 >= pieces.len() {
                merged.push(p);
                k += 1;
                continue;
            }
            match farthest(&run, p.from, &bounds[k + 1..], fit_tol) {
                Some((q, dev)) => {
                    worst = worst.max(dev);
                    merged.push(q);
                    k = bounds.iter().position(|&b| b == q.to).map_or(pieces.len(), |j| j + 1);
                }
                None => {
                    merged.push(p);
                    k += 1;
                }
            }
        }
        pieces = merged;
    }
    (pieces.iter().map(|p| piece_move(&run, orig, p)).collect(), worst)
}

fn piece_len(run: &Run, orig: &[Move], k: usize) -> f64 {
    let (a, b) = (run.pts[run.verts[k]], run.pts[run.verts[k + 1]]);
    match orig[k] {
        Move::Arc { center, ccw, .. } => {
            let c = (center.x, center.y);
            let raw = (det::atan2(b.1 - c.1, b.0 - c.0) - det::atan2(a.1 - c.1, a.0 - c.0)).rem_euclid(TAU);
            let sweep = if dist(a, b) < 1e-9 {
                0.0
            } else if ccw {
                raw
            } else {
                TAU - raw
            };
            arc_len(dist(a, c), sweep)
        }
        _ => dist(a, b),
    }
}

/// Whether `m` is a level cutting move from `from`; its feed.
fn level_feed(m: &Move, from: Vec3) -> Option<f64> {
    match *m {
        Move::Feed { to, feed } | Move::Arc { to, feed, .. } if feed > 0.0 && ((to.z - from.z).abs() <= 1e-9 || from.z.is_nan()) => Some(feed),
        _ => None,
    }
}

/// Windows of `lookahead` consecutive cutting blocks (any feed moves; rapids and dwells end a
/// stretch, spindle and compensation lines are no motion) that span less than the distance the
/// axes need to brake from the fastest feed in the window. Non-overlapping windows.
fn short_windows(moves: &[Move], start: Vec3, limits: &ThinLimits) -> usize {
    if limits.acceleration <= 0.0 || !limits.acceleration.is_finite() {
        return 0;
    }
    if limits.lookahead == 0 {
        return 0;
    }
    let n = limits.lookahead as usize;
    let mut count = 0;
    let mut pos = start;
    // (length, feed) of the blocks of the current stretch of cutting moves.
    let mut blocks: Vec<(f64, f64)> = Vec::new();
    let mut flush = |blocks: &mut Vec<(f64, f64)>| {
        for w in blocks.chunks_exact(n) {
            let v = w.iter().map(|b| b.1).fold(0.0, f64::max) / 60.0;
            let braking = v * v / (2.0 * limits.acceleration * 1000.0);
            if w.iter().map(|b| b.0).sum::<f64>() < braking {
                count += 1;
            }
        }
        blocks.clear();
    };
    for m in moves {
        match *m {
            Move::Feed { to, feed } => {
                blocks.push((det::hypot(det::hypot(pos.x - to.x, pos.y - to.y), pos.z - to.z), feed));
                pos = to;
            }
            Move::Arc { to, center, ccw, feed } => {
                let r = det::hypot(pos.x - center.x, pos.y - center.y);
                blocks.push((det::hypot(r * crate::path::arc_sweep(pos, to, center, ccw), to.z - pos.z), feed));
                pos = to;
            }
            Move::Rapid { to } => {
                flush(&mut blocks);
                pos = to;
            }
            Move::ArcXz { to, .. } | Move::Thread { to, .. } => {
                flush(&mut blocks);
                pos = to;
            }
            Move::Dwell { .. } => flush(&mut blocks),
            Move::Compensate { .. } | Move::Spindle { .. } => {}
        }
    }
    flush(&mut blocks);
    count
}

/// Thins `moves` (starting where the tool is at `start`) as described in the module notes.
/// Rapids, plunges and ramps (moves that change height), dwells, compensation and spindle changes
/// are copied unchanged and end a run; the tool's end point of every run stays exactly.
pub fn thin_path(moves: &[Move], start: Vec3, limits: &ThinLimits) -> Thinned {
    let tol = if limits.tolerance.is_finite() { limits.tolerance } else { 0.0 };
    let mut out = Vec::with_capacity(moves.len());
    let mut worst = 0.0f64;
    let mut pos = start;
    let mut i = 0;
    while i < moves.len() {
        let Some(feed) = level_feed(&moves[i], pos).filter(|_| tol > 0.0) else {
            out.push(moves[i]);
            if let Some(to) = moves[i].target() {
                pos = to;
            }
            i += 1;
            continue;
        };
        let (z, run_start) = (pos.z, pos);
        let (mut lo, mut hi) = (feed, feed);
        let mut j = i;
        let mut at = pos;
        while j < moves.len() {
            match (level_feed(&moves[j], at), moves[j].target()) {
                // Roughing feeds follow the load; moves whose feeds are within 5 % are one class.
                (Some(f), Some(to)) if hi.max(f) <= lo.min(f) * 1.05 && (to.z - z).abs() <= 1e-9 => {
                    (lo, hi) = (lo.min(f), hi.max(f));
                    at = to;
                    j += 1;
                }
                _ => break,
            }
        }
        if j - i < 2 {
            out.push(moves[i]);
            pos = moves[i].target().unwrap_or(pos);
            i += 1;
            continue;
        }
        let (thin, dev) = thin_run(run_start, &moves[i..j], limits, tol);
        worst = worst.max(dev);
        out.extend(thin);
        pos = at;
        i = j;
    }
    let short = short_windows(&out, start, limits);
    Thinned { before: moves.len(), after: out.len(), moves: out, max_deviation: worst, short_of_lookahead: short }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    /// The path as dense points (arcs sampled finely).
    fn dense(moves: &[Move], start: Vec3) -> Vec<P> {
        let mut pts = vec![(start.x, start.y)];
        let mut at = (start.x, start.y);
        for m in moves {
            match *m {
                Move::Feed { to, .. } | Move::Rapid { to } => pts.push((to.x, to.y)),
                Move::Arc { to, center, ccw, .. } => sample_arc(&mut pts, at, (to.x, to.y), (center.x, center.y), ccw, 1e-4),
                _ => {}
            }
            if let Some(to) = m.target() {
                at = (to.x, to.y);
            }
        }
        pts
    }

    fn seg_dist(p: P, a: P, b: P) -> f64 {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let l2 = dx * dx + dy * dy;
        let t = if l2 < 1e-18 { 0.0 } else { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0) };
        dist(p, (a.0 + dx * t, a.1 + dy * t))
    }

    fn to_poly(pts: &[P], p: P) -> f64 {
        pts.windows(2).map(|w| seg_dist(p, w[0], w[1])).fold(f64::INFINITY, f64::min)
    }

    /// Both-ways distance between two paths, resampled every ~0.05 mm.
    fn hausdorff(a: &[Move], b: &[Move], start: Vec3) -> f64 {
        let (pa, pb) = (dense(a, start), dense(b, start));
        let resample = |pts: &[P]| {
            let mut out = Vec::new();
            for w in pts.windows(2) {
                let n = (dist(w[0], w[1]) / 0.05).ceil().max(1.0) as usize;
                for k in 0..n {
                    let t = k as f64 / n as f64;
                    out.push((w[0].0 + (w[1].0 - w[0].0) * t, w[0].1 + (w[1].1 - w[0].1) * t));
                }
            }
            out.extend(pts.last().copied());
            out
        };
        let d = |from: &[P], to: &[P]| resample(from).iter().map(|&p| to_poly(to, p)).fold(0.0, f64::max);
        d(&pa, &pb).max(d(&pb, &pa))
    }

    fn limits(tol: f64) -> ThinLimits {
        ThinLimits { lookahead: 200, acceleration: 2.0, block_rate: 0.0, feed: 3000.0, tolerance: tol }
    }

    fn circle_chords(r: f64, turns: f64, n: usize, z: f64, feed: f64) -> (Vec3, Vec<Move>) {
        let at = |i: usize| {
            let a = TAU * turns * i as f64 / n as f64;
            v(r * det::cos(a), r * det::sin(a), z)
        };
        (at(0), (1..=n).map(|i| Move::Feed { to: at(i), feed }).collect())
    }

    #[test]
    fn spiral_of_chords_becomes_a_handful_of_arcs() {
        let (start, moves) = circle_chords(20.0, 2.0, 3000, -2.0, 3000.0);
        let t = thin_path(&moves, start, &limits(0.03));
        assert_eq!(t.before, 3000);
        assert!(t.after <= 12, "{} moves", t.after);
        assert!(t.moves.iter().filter(|m| matches!(m, Move::Arc { .. })).count() >= t.after - 2);
        assert!(hausdorff(&moves, &t.moves, start) <= 0.03 + 1e-9);
        assert_eq!(t.moves.last().and_then(Move::target), moves.last().and_then(Move::target));
        assert!(t.max_deviation <= 0.03);
    }

    #[test]
    fn growing_spiral_stays_in_tolerance() {
        let n = 3000;
        let at = |i: usize| {
            let a = TAU * 3.0 * i as f64 / n as f64;
            let r = 5.0 + 0.4 * a / TAU;
            v(r * det::cos(a), r * det::sin(a), -1.0)
        };
        let moves: Vec<Move> = (1..=n).map(|i| Move::Feed { to: at(i), feed: 2000.0 }).collect();
        let t = thin_path(&moves, at(0), &limits(0.02));
        assert!(t.after < 200, "{} moves", t.after);
        assert!(hausdorff(&moves, &t.moves, at(0)) <= 0.02 + 1e-9);
    }

    #[test]
    fn zigzag_noise_within_tolerance_becomes_a_line_and_stays_close() {
        let n = 500;
        let pt = |i: usize| v(i as f64 * 0.2, if i.is_multiple_of(2) { 0.004 } else { -0.004 }, 0.0);
        let moves: Vec<Move> = (1..=n).map(|i| Move::Feed { to: pt(i), feed: 1500.0 }).collect();
        let t = thin_path(&moves, pt(0), &limits(0.02));
        assert!(t.after <= 3, "{}", t.after);
        assert!(hausdorff(&moves, &t.moves, pt(0)) <= 0.02);
        assert_eq!(t.moves.last().and_then(Move::target), moves.last().and_then(Move::target));
    }

    #[test]
    fn corners_and_few_points_are_kept() {
        let moves = vec![
            Move::Feed { to: v(10.0, 0.0, 0.0), feed: 1000.0 },
            Move::Feed { to: v(10.0, 10.0, 0.0), feed: 1000.0 },
            Move::Feed { to: v(0.0, 10.0, 0.0), feed: 1000.0 },
        ];
        let t = thin_path(&moves, v(0.0, 0.0, 0.0), &limits(0.03));
        assert_eq!(t.moves, moves);
        assert_eq!(t.max_deviation, 0.0);
        let one = [moves[0]];
        assert_eq!(thin_path(&one, v(0.0, 0.0, 0.0), &limits(0.03)).moves, one);
        assert_eq!(thin_path(&[], v(0.0, 0.0, 0.0), &limits(0.03)).moves, Vec::<Move>::new());
    }

    #[test]
    fn never_touches_rapids_plunges_or_other_feeds() {
        let (start, mut moves) = circle_chords(20.0, 0.5, 400, 0.0, 3000.0);
        let end = moves.last().and_then(Move::target).unwrap_or(start);
        let down = v(end.x, end.y, -1.0);
        moves.insert(0, Move::Rapid { to: v(start.x, start.y, 5.0) });
        let tail = [
            Move::Feed { to: down, feed: 400.0 },
            Move::Dwell { seconds: 1.0 },
            Move::Spindle { rpm: 8000.0 },
            Move::Feed { to: v(down.x + 1.0, down.y, -1.0), feed: 3000.0 },
            Move::Feed { to: v(down.x + 2.0, down.y, -1.0), feed: 3000.0 },
            Move::Feed { to: v(down.x + 3.0, down.y + 0.001, -1.0), feed: 3000.0 },
            Move::Rapid { to: v(0.0, 0.0, 5.0) },
        ];
        moves.extend(tail);
        let t = thin_path(&moves, v(start.x, start.y, 5.0), &limits(0.03));
        for m in &moves {
            if matches!(m, Move::Rapid { .. } | Move::Dwell { .. } | Move::Spindle { .. }) || matches!(m, Move::Feed { feed, .. } if *feed == 400.0) {
                assert!(t.moves.contains(m), "{m:?} lost");
            }
        }
        assert!(t.after <= t.before);
        let ends: Vec<_> = t.moves.iter().filter_map(Move::target).collect();
        assert!(ends.iter().all(|p| p.z == 5.0 || p.z == 0.0 || p.z == -1.0));
        // Cutting at z = 0 stays at z = 0.
        assert!(t.moves.iter().filter(|m| matches!(m, Move::Arc { .. })).all(|m| m.target().is_some_and(|p| p.z == 0.0 || p.z == -1.0)));
    }

    #[test]
    fn idempotent_within_tolerance_and_never_more_moves() {
        let (start, moves) = circle_chords(15.0, 1.3, 2000, -1.0, 2500.0);
        let l = limits(0.03);
        let once = thin_path(&moves, start, &l);
        let twice = thin_path(&once.moves, start, &l);
        assert!(twice.after <= once.after);
        assert!(hausdorff(&once.moves, &twice.moves, start) <= 0.03 + 1e-9);
    }

    #[test]
    fn window_that_cannot_reach_braking_distance_is_counted() {
        // 40 mm/s... feed 6000 mm/min = 100 mm/s; a = 0.5 m/s²: braking 10 mm; lookahead 100 needs 0.1 mm each.
        // Corner every 0.05 mm (zigzag larger than tolerance) cannot be merged.
        let n = 400;
        let pt = |i: usize| v(i as f64 * 0.05, if i.is_multiple_of(2) { 0.04 } else { 0.0 }, 0.0);
        let moves: Vec<Move> = (1..=n).map(|i| Move::Feed { to: pt(i), feed: 6000.0 }).collect();
        let l = ThinLimits { lookahead: 100, acceleration: 0.5, block_rate: 0.0, feed: 6000.0, tolerance: 0.01 };
        let t = thin_path(&moves, pt(0), &l);
        assert_eq!(t.after, t.before);
        assert_eq!(t.short_of_lookahead, 4);
        // Relaxed machine: no windows short.
        let easy = ThinLimits { acceleration: 50.0, ..l };
        assert_eq!(thin_path(&moves, pt(0), &easy).short_of_lookahead, 0);
    }

    #[test]
    fn step_two_merges_more_when_the_window_needs_it() {
        // A slow wave of 0.012 mm amplitude: half tolerance (0.005) breaks it into pieces,
        // the full tolerance 0.02 merges it further when pieces are too short.
        let n = 2000;
        let pt = |i: usize| v(i as f64 * 0.02, 0.012 * det::sin(i as f64 * 0.02 * 0.5), 0.0);
        let moves: Vec<Move> = (1..=n).map(|i| Move::Feed { to: pt(i), feed: 6000.0 }).collect();
        let relaxed = ThinLimits { lookahead: 100, acceleration: 1000.0, block_rate: 0.0, feed: 6000.0, tolerance: 0.02 };
        let tight = ThinLimits { acceleration: 0.5, ..relaxed };
        let a = thin_path(&moves, pt(0), &relaxed);
        let b = thin_path(&moves, pt(0), &tight);
        assert!(b.after <= a.after, "{} vs {}", b.after, a.after);
        assert!(hausdorff(&moves, &b.moves, pt(0)) <= 0.02 + 1e-9);
        assert!(hausdorff(&moves, &a.moves, pt(0)) <= 0.02 + 1e-9);
    }

    #[test]
    fn random_walks_stay_within_tolerance_and_never_grow() {
        let mut seed = 12345u64;
        let mut rnd = move || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 33) as f64 / (1u64 << 31) as f64
        };
        for case in 0..30 {
            let n = 50 + (rnd() * 400.0) as usize;
            let (mut x, mut y, mut a) = (0.0f64, 0.0f64, 0.0f64);
            let step = 0.02 + rnd() * 0.3;
            let bend = rnd() * 0.05;
            let start = v(0.0, 0.0, -1.0);
            let mut moves = Vec::new();
            for _ in 0..n {
                a += (rnd() - 0.5) * bend + if rnd() < 0.02 { (rnd() - 0.5) * 3.0 } else { 0.0 };
                x += step * det::cos(a);
                y += step * det::sin(a);
                // Feeds follow the load a little: within the 5 % class.
                moves.push(Move::Feed { to: v(x, y, -1.0), feed: 1000.0 * (1.0 + 0.04 * rnd()) });
            }
            let tol = 0.01 + rnd() * 0.05;
            let t = thin_path(&moves, start, &limits(tol));
            assert!(t.after <= t.before, "case {case}");
            assert!(hausdorff(&moves, &t.moves, start) <= tol + 1e-6, "case {case}: {}", hausdorff(&moves, &t.moves, start));
            assert_eq!(t.moves.last().and_then(Move::target), moves.last().and_then(Move::target));
            // Never faster than planned: a piece runs at most at the slowest feed of the moves it replaces.
            let ends: Vec<(f64, f64)> = moves.iter().filter_map(Move::target).map(|p| (p.x, p.y)).collect();
            let feed_of = |m: &Move| match *m {
                Move::Feed { feed, .. } | Move::Arc { feed, .. } => feed,
                _ => f64::NAN,
            };
            let mut prev = 0usize;
            for m in &t.moves {
                let end = m.target().map(|p| (p.x, p.y)).and_then(|e| ends.iter().position(|&o| o == e)).expect("a piece ends at an original point");
                let parts = moves[prev..=end].iter().map(feed_of).fold(f64::INFINITY, f64::min);
                assert!(feed_of(m) <= parts + 1e-9, "case {case}: piece {} faster than its parts {parts}", feed_of(m));
                prev = end + 1;
            }
        }
    }

    #[test]
    fn block_rate_sets_a_least_segment_length_within_the_tolerance() {
        // 21200 mm/min = 353.3 mm/s at 1000 blocks/s: 0.353 mm. A wave of 0.012 mm amplitude, 0.02 mm steps.
        let pt = |i: usize| v(i as f64 * 0.02, 0.012 * det::sin(i as f64 * 0.02 * 0.5), 0.0);
        let moves: Vec<Move> = (1..=3000).map(|i| Move::Feed { to: pt(i), feed: 21200.0 }).collect();
        let free = ThinLimits { lookahead: 200, acceleration: 0.0, block_rate: 0.0, feed: 21200.0, tolerance: 0.02 };
        let rated = ThinLimits { block_rate: 1000.0, ..free };
        let (a, b) = (thin_path(&moves, pt(0), &free), thin_path(&moves, pt(0), &rated));
        assert!(a.after < 300 && b.after < 300, "{} {}", a.after, b.after);
        assert!(hausdorff(&moves, &b.moves, pt(0)) <= 0.02 + 1e-9);
        // Straight lines far longer than the least length are untouched by the rate.
        let line: Vec<Move> = (1..=200).map(|i| Move::Feed { to: v(i as f64, 0.0, 0.0), feed: 21200.0 }).collect();
        let t = thin_path(&line, v(0.0, 0.0, 0.0), &rated);
        assert_eq!(t.after, 1);
        // Corners 0.1 mm apart cannot merge within the tolerance: the least length is not reached, nothing deviates.
        let zig: Vec<Move> =
            (1..=100).map(|i| Move::Feed { to: v(i as f64 * 0.1, if i % 2 == 0 { 0.1 } else { 0.0 }, 0.0), feed: 21200.0 }).collect();
        let z = thin_path(&zig, v(0.0, 0.0, 0.0), &rated);
        assert_eq!(z.moves, zig);
        // Without a rate nothing is forced: same as before.
        assert_eq!(thin_path(&moves, pt(0), &ThinLimits { block_rate: -1.0, ..free }).moves, a.moves);
        for bad in [f64::NAN, f64::INFINITY, 1e-300, 1e300] {
            let _ = thin_path(&moves, pt(0), &ThinLimits { block_rate: bad, ..rated });
        }
    }

    #[test]
    fn block_rate_alone_thins_without_a_lookahead() {
        // Haas: 1000 blocks/s at 21200 mm/min -> least length 0.353 mm; Mach3: 300 blocks/s.
        let pt = |i: usize| v(i as f64 * 0.02, 0.012 * det::sin(i as f64 * 0.02 * 0.5), 0.0);
        let moves: Vec<Move> = (1..=3000).map(|i| Move::Feed { to: pt(i), feed: 21200.0 }).collect();
        let base = ThinLimits { lookahead: 0, acceleration: 0.0, block_rate: 1000.0, feed: 21200.0, tolerance: 0.02 };
        let t = thin_path(&moves, pt(0), &base);
        assert!(t.after < moves.len() / 10, "{}", t.after);
        assert_eq!(t.short_of_lookahead, 0);
        assert!(hausdorff(&moves, &t.moves, pt(0)) <= 0.02 + 1e-9);
        // Pieces are at least 0.353 mm except where a corner stops the merging; here the wave is smooth.
        let mut at = pt(0);
        let mut short = 0;
        for m in &t.moves {
            if let Some(to) = m.target() {
                if det::hypot(at.x - to.x, at.y - to.y) < 0.35 {
                    short += 1;
                }
                at = to;
            }
        }
        assert!(short <= 1, "{short} pieces under 0.353 mm");
        // A slower control (300 blocks/s) asks for less.
        let slow = thin_path(&moves, pt(0), &ThinLimits { block_rate: 300.0, ..base });
        assert!(slow.after >= t.after);
        // Neither given: nothing is asked, only the smooth step runs (and never more moves).
        let none = thin_path(&moves, pt(0), &ThinLimits { block_rate: 0.0, ..base });
        assert!(none.after <= moves.len());
    }

    /// Length of every piece: a line's chord, an arc's length.
    fn piece_lengths(moves: &[Move], start: Vec3) -> Vec<f64> {
        let mut at = start;
        let mut out = Vec::new();
        for m in moves {
            match *m {
                Move::Feed { to, .. } => out.push(det::hypot(to.x - at.x, to.y - at.y)),
                Move::Arc { to, center, ccw, .. } => {
                    let r = det::hypot(at.x - center.x, at.y - center.y);
                    out.push((r * crate::path::arc_sweep(at, to, center, ccw)).abs());
                }
                _ => {}
            }
            if let Some(to) = m.target() {
                at = to;
            }
        }
        out
    }

    #[test]
    fn step_two_makes_every_piece_at_least_the_least_length_within_the_tolerance() {
        // A zigzag of 0.006 mm either side of the line, one corner per sample (0.02 mm): within the
        // tolerance as a whole, but a line through two of its corners misses the others by 0.012 mm,
        // more than the half tolerance of step 1 and less than the full tolerance. On top of it a slow
        // wave (20 mm period, 0.03 mm amplitude) that the tolerance cannot span in one line.
        let pt = |i: usize| {
            let x = i as f64 * 0.02;
            v(x, if i.is_multiple_of(2) { 0.006 } else { -0.006 } + 0.03 * det::sin(TAU * x / 20.0), 0.0)
        };
        let moves: Vec<Move> = (1..=3000).map(|i| Move::Feed { to: pt(i), feed: 21200.0 }).collect();
        let tol = 0.02;
        // 21200 mm/min at 1000 blocks/s: 0.353 mm; 6600 mm/min: 0.11 mm.
        for (feed, least) in [(21200.0, 0.353), (6600.0, 0.11)] {
            let moves: Vec<Move> = moves.iter().map(|m| if let Move::Feed { to, .. } = *m { Move::Feed { to, feed } } else { *m }).collect();
            // Without a least length the whole tolerance goes into step 1 and would smooth the ripple;
            // the baseline is what step 1 alone leaves: half the tolerance.
            let free = ThinLimits { lookahead: 0, acceleration: 0.0, block_rate: 0.0, feed, tolerance: tol * 0.5 };
            let rated = ThinLimits { block_rate: 1000.0, tolerance: tol, ..free };
            let (a, b) = (thin_path(&moves, pt(0), &free), thin_path(&moves, pt(0), &rated));
            let short = |t: &Thinned| piece_lengths(&t.moves, pt(0)).iter().rev().skip(1).filter(|l| **l < least - 1e-9).count();
            // Without a least length step 1 leaves many short pieces: the test sees the difference.
            assert!(short(&a) >= 5, "feed {feed}: only {} short pieces without a rate", short(&a));
            assert_eq!(short(&b), 0, "feed {feed}: {:?}", piece_lengths(&b.moves, pt(0)));
            assert!(b.after < a.after, "feed {feed}: {} vs {}", b.after, a.after);
            assert!(hausdorff(&moves, &b.moves, pt(0)) <= tol + 1e-9, "feed {feed}");
            assert!(b.max_deviation <= tol, "feed {feed}");
            assert_eq!(b.moves.last().and_then(Move::target), moves.last().and_then(Move::target));
        }
    }

    #[test]
    fn a_nan_point_in_the_middle_is_kept_and_nothing_panics() {
        let n = 100;
        for nan_in_x in [true, false] {
            let moves: Vec<Move> = (1..=n)
                .map(|i| {
                    let (x, y) = if i == 50 { if nan_in_x { (f64::NAN, 0.0) } else { (50.0 * 0.1, f64::NAN) } } else { (i as f64 * 0.1, 0.0) };
                    Move::Feed { to: v(x, y, 0.0), feed: 1000.0 }
                })
                .collect();
            for limits in [limits(0.03), ThinLimits { lookahead: 0, acceleration: 0.0, block_rate: 1000.0, feed: 1000.0, tolerance: 0.03 }] {
                let t = thin_path(&moves, v(0.0, 0.0, 0.0), &limits);
                let has_nan = t.moves.iter().filter_map(Move::target).any(|p| p.x.is_nan() || p.y.is_nan());
                assert!(has_nan, "the NaN point vanished (x: {nan_in_x})");
                // The straight parts either side still thin.
                assert!(t.after < t.before, "{} moves", t.after);
            }
        }
    }

    #[test]
    fn hostile_numbers_do_not_panic() {
        let moves = vec![Move::Feed { to: v(f64::NAN, 0.0, 0.0), feed: 100.0 }, Move::Feed { to: v(1.0, f64::INFINITY, 0.0), feed: 100.0 }];
        for tol in [f64::NAN, -1.0, 0.0, 1e300] {
            let _ = thin_path(
                &moves,
                v(0.0, 0.0, 0.0),
                &ThinLimits { lookahead: 0, acceleration: f64::NAN, block_rate: 0.0, feed: f64::NAN, tolerance: tol },
            );
        }
    }
}
