//! Contours along chains of picked edges: lines and arcs end to end, open or closed. The tool
//! runs on the left or right of the chain's direction (or on it); the path is the chain moved
//! by the tool radius and the stock to leave on that side, with arcs kept as arcs.

use cad_values::{Seg2, Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::lead::{LeadSetup, plan_run};
use crate::ops::{Planned, SIDE_PASSES_SEE};
use crate::params::{Compensation, ContourParams, Cut, PathSide, check_leave, check_tolerance, mills, raise_floor};
use crate::passes::{run_keeps, write_level};
use crate::path::{Move, Toolpath};
use crate::piece::{Piece, turn};
use crate::planner::{SKIPPED_PASS, note_once};
use crate::tool::Tool;
use crate::{CamError, Result, invalid};

/// A picked arc is tighter than the tool on the tool's side.
const TIGHT_ARC: &str = "an arc on the tool's side is tighter than the tool: the path does not follow it and the tool leaves material in that corner (a smaller tool clears it)";
/// Most pieces of one chain.
const MAX_PIECES: usize = 20_000;
/// How far apart the ends of joined edges may be (mm).
const JOIN: f64 = 1e-3;

/// Edges joined end to end: the segments in the direction of travel, and whether the end meets
/// the start.
#[derive(Clone, Debug)]
pub struct Chain {
    pub segs: Vec<Seg2>,
    pub closed: bool,
}

impl Chain {
    /// Joins `edges` end to end into chains. The first edge keeps its direction; later ones are
    /// turned round where that makes them follow on. Edges that meet nothing are chains of their own.
    pub fn join(edges: &[Seg2]) -> Result<Vec<Chain>> {
        if edges.is_empty() || edges.len() > MAX_PIECES {
            return invalid(format!("a contour needs 1 to {MAX_PIECES} edges"));
        }
        let mut used = vec![false; edges.len()];
        let mut chains = Vec::new();
        for first in 0..edges.len() {
            if used.get(first).copied().unwrap_or(true) {
                continue;
            }
            let Some(seed) = edges.get(first).copied() else { continue };
            if let Some(u) = used.get_mut(first) {
                *u = true;
            }
            let mut segs = vec![seed];
            // Forward from the end, then backward from the start.
            for forward in [true, false] {
                while let Some(edge) = (if forward { segs.last() } else { segs.first() }).copied() {
                    let tip = if forward { edge.end() } else { edge.start() };
                    if forward && segs.len() > 1 && tip.dist(segs.first().map_or(tip, |s| s.start())) <= JOIN {
                        break;
                    }
                    let found = edges.iter().zip(&used).enumerate().filter(|(_, (_, taken))| !**taken).find_map(|(i, (e, _))| {
                        let (s, t) = (e.start(), e.end());
                        if forward {
                            if s.dist(tip) <= JOIN {
                                Some((i, *e))
                            } else if t.dist(tip) <= JOIN {
                                Some((i, e.reversed()))
                            } else {
                                None
                            }
                        } else if t.dist(tip) <= JOIN {
                            Some((i, *e))
                        } else if s.dist(tip) <= JOIN {
                            Some((i, e.reversed()))
                        } else {
                            None
                        }
                    });
                    let Some((i, seg)) = found else { break };
                    if let Some(u) = used.get_mut(i) {
                        *u = true;
                    }
                    if forward {
                        segs.push(seg);
                    } else {
                        segs.insert(0, seg);
                    }
                }
            }
            let closed = match (segs.first(), segs.last()) {
                (Some(a), Some(b)) => b.end().dist(a.start()) <= JOIN,
                _ => false,
            };
            chains.push(Chain { segs, closed });
        }
        Ok(chains)
    }
}

pub(crate) fn pieces_of(chain: &Chain, tol: f64) -> Result<Vec<Piece>> {
    let mut out = Vec::new();
    for seg in &chain.segs {
        match *seg {
            Seg2::Line { a, b } => {
                if a.dist(b) > 1e-9 {
                    out.push(Piece::Line { a, b });
                }
            }
            Seg2::Arc { center, radius, start, sweep } => {
                if radius > 1e-9 && sweep.abs() > 1e-12 {
                    out.push(Piece::Arc { c: center, r: radius, a0: start, sweep });
                }
            }
            _ => {
                for w in seg.polyline(tol).windows(2) {
                    if let [a, b] = *w
                        && a.dist(b) > 1e-9
                    {
                        out.push(Piece::Line { a, b });
                    }
                }
            }
        }
        if out.len() > MAX_PIECES {
            return Err(CamError::TooLarge(format!("a chain has more than {MAX_PIECES} segments")));
        }
    }
    if out.is_empty() || !out.iter().all(Piece::is_finite) {
        return invalid("a picked chain of edges is empty or not finite");
    }
    Ok(out)
}

/// `pieces` moved to the left by `d` (to the right when negative), joined into one chain: convex
/// corners are rolled round with an arc, concave ones trimmed where the offsets cross. An error
/// when the result would cut into the chain (the tool does not fit).
pub(crate) fn offset_chain(pieces: &[Piece], d: f64, closed: bool) -> Result<Vec<Piece>> {
    offset_chain_counted(pieces, d, closed).map(|(path, _)| path)
}

/// [`offset_chain`], and how many arcs were too tight for the tool on that side. Such an arc (radius
/// at most the tool's) cannot be followed: the tool reaches no deeper into that corner than the
/// two walls beside the arc let it, so the arc is left out and its neighbours meet where their
/// offsets cross, as a CAM system leaves the rest in a corner the cutter is too large for. An arc
/// whose radius equals the tool's is not counted: the path is the same, nothing is left.
pub(crate) fn offset_chain_counted(all: &[Piece], d: f64, closed: bool) -> Result<(Vec<Piece>, usize)> {
    if d.abs() < 1e-9 {
        return Ok((all.to_vec(), 0));
    }
    let mut skipped = 0usize;
    let mut kept: Vec<Piece> = Vec::with_capacity(all.len());
    for p in all {
        if let Piece::Arc { r, sweep, .. } = *p {
            let r2 = r - d * sweep.signum();
            if !(r2 > 1e-9) {
                if r2 < -1e-6 {
                    skipped += 1;
                }
                continue;
            }
        }
        kept.push(*p);
    }
    if kept.is_empty() {
        return invalid("the tool is larger than the radius of every picked arc on that side: nothing is left to follow");
    }
    let pieces: &[Piece] = &kept;
    let n = pieces.len();
    let mut raw = Vec::with_capacity(n);
    for p in pieces {
        raw.push(match *p {
            Piece::Line { a, b } => {
                let shift = p.tangent_at(0.0).perp() * d;
                Piece::Line { a: a + shift, b: b + shift }
            }
            Piece::Arc { c, r, a0, sweep } => Piece::Arc { c, r: r - d * sweep.signum(), a0, sweep },
        });
    }
    let mut lo = vec![0.0_f64; n];
    let mut hi = vec![1.0_f64; n];
    let mut rolls: Vec<Option<Piece>> = vec![None; n];
    let corners = if closed { n } else { n.saturating_sub(1) };
    for i in 0..corners {
        let j = (i + 1) % n;
        let (Some(a), Some(b), Some(ra), Some(rb)) = (pieces.get(i), pieces.get(j), raw.get(i), raw.get(j)) else { continue };
        let dir = a.tangent_at(1.0);
        let bend = turn(dir, b.tangent_at(0.0));
        if bend.abs() <= 1e-9 {
            continue;
        }
        if bend * d < 0.0 {
            if let Some(slot) = rolls.get_mut(i) {
                *slot = Some(Piece::Arc { c: a.end(), r: d.abs(), a0: (dir.perp() * d.signum()).angle(), sweep: bend });
            }
        } else {
            let mut hits = Vec::new();
            ra.intersections(rb, &mut hits);
            // The crossing nearest the end of the first piece.
            if let Some(&(t, u)) = hits.iter().max_by(|x, y| x.0.total_cmp(&y.0)) {
                if let Some(h) = hi.get_mut(i) {
                    *h = h.min(t);
                }
                if let Some(l) = lo.get_mut(j) {
                    *l = l.max(u);
                }
            }
        }
    }
    let mut out: Vec<Piece> = Vec::new();
    let push = |out: &mut Vec<Piece>, piece: Piece| {
        if let Some(last) = out.last() {
            let (e, s) = (last.end(), piece.start());
            if e.dist(s) > 1e-7 {
                out.push(Piece::Line { a: e, b: s });
            }
        }
        out.push(piece);
    };
    for i in 0..n {
        let (Some(r), Some(&l), Some(&h)) = (raw.get(i), lo.get(i), hi.get(i)) else { continue };
        if h - l > 1e-9 {
            push(&mut out, r.sub(l, h));
        }
        if let Some(Some(roll)) = rolls.get(i) {
            push(&mut out, *roll);
        }
    }
    if out.is_empty() {
        return invalid("the tool does not fit the picked edges");
    }
    // The result must keep the tool's distance from the chain everywhere.
    let need = d.abs() - 1e-4 * d.abs().max(1.0);
    for piece in &out {
        for k in 0..=6 {
            let p = piece.point_at(f64::from(k) / 6.0);
            let nearest = all.iter().map(|q| q.dist(p)).fold(f64::INFINITY, f64::min);
            if nearest < need {
                return invalid("the tool does not fit along the picked edges on that side: the path would cut into them");
            }
        }
    }
    Ok((out, skipped))
}

pub(crate) fn level_moves(pieces: &[Piece], z: f64, feed: f64) -> Vec<Move> {
    let mut moves = Vec::new();
    for piece in pieces {
        match *piece {
            Piece::Line { b, .. } => moves.push(Move::Feed { to: b.extend(z), feed }),
            Piece::Arc { c, r, a0, sweep } => {
                let n = ((sweep.abs() / std::f64::consts::FRAC_PI_2).ceil() as usize).clamp(1, 64);
                for k in 1..=n {
                    let q = c + Vec2::from_angle(a0 + sweep * k as f64 / n as f64) * r;
                    moves.push(Move::Arc { to: q.extend(z), center: c, ccw: sweep > 0.0, feed });
                }
            }
        }
    }
    moves
}

/// A contour along `chains`, each one down through every depth pass. The tool is on the side
/// `params.options.path_side` says, looking along the chain.
pub fn contour_chains(chains: &[Chain], tool: &Tool, params: &ContourParams, cut: &Cut) -> Result<Planned> {
    tool.validate()?;
    mills(tool)?;
    cut.validate()?;
    check_leave(params.stock_to_leave)?;
    check_tolerance(params.tolerance)?;
    let cut = &raise_floor(cut, params.stock_to_leave_axial)?;
    if chains.is_empty() {
        return invalid("the operation has no edges");
    }
    let o = &params.options;
    let control = o.compensation == Compensation::Control;
    if control && o.path_side == PathSide::On {
        return invalid("compensation in the controller needs a side of the edges: left or right");
    }
    let left = o.path_side != PathSide::Right;
    let on = o.path_side == PathSide::On;
    let d_off = if on {
        0.0
    } else if control {
        params.stock_to_leave
    } else {
        tool.radius() + params.stock_to_leave
    };
    let signed = if left { d_off } else { -d_off };
    let eps = 2.0 * params.tolerance + 1e-6;
    let mut moves: Vec<Move> = Vec::new();
    let mut pos: Option<Vec3> = None;
    let mut warnings = Vec::new();
    let side_passes = o.side_passes;
    side_passes.validate(tool, on)?;
    // Every picked chain: an outer pass of one must not cut into another.
    let others =
        if side_passes.count > 1 { chains.iter().map(|c| pieces_of(c, params.tolerance)).collect::<Result<Vec<_>>>()?.concat() } else { Vec::new() };
    if side_passes.count > 1 {
        warnings.push(SIDE_PASSES_SEE.to_owned());
    }
    for chain in chains {
        let pieces = pieces_of(chain, params.tolerance)?;
        let (path, tight) = offset_chain_counted(&pieces, signed, chain.closed)?;
        if tight > 0 {
            note_once(&mut warnings, TIGHT_ARC);
        }
        let Some(first) = path.first() else { continue };
        let start_xy = first.start();
        let allowed = |q: Vec2| pieces.iter().map(|p| p.dist(q)).fold(f64::INFINITY, f64::min) >= d_off - eps;
        let setup = LeadSetup {
            lead_in: o.lead_in,
            lead_out: o.lead_out,
            overlap: o.overlap,
            radius: tool.radius(),
            control: control.then_some(tool.number),
            cut,
            allowed: &allowed,
        };
        if setup.active() {
            setup.validate()?;
        }
        let closed = chain.closed && path.last().is_some_and(|l| l.end().dist(start_xy) < 1e-3);
        for z in cut.levels()? {
            if side_passes.active() {
                let offsets = side_passes.offsets();
                let mut passes = Vec::with_capacity(offsets.len());
                for (k, extra) in offsets.iter().enumerate() {
                    let outer;
                    let pass = if k + 1 == offsets.len() {
                        &path
                    } else {
                        let d = d_off + extra;
                        let keep = |q: Vec2| others.iter().map(|p| p.dist(q)).fold(f64::INFINITY, f64::min) >= d_off - eps;
                        let fits = offset_chain(&pieces, if left { d } else { -d }, chain.closed).ok().filter(|p| {
                            p.first().is_some_and(|f| run_keeps(f.start().extend(z), &level_moves(p, z, cut.feeds.cut), 0.25 * tool.radius(), &keep))
                        });
                        let Some(fits) = fits else {
                            note_once(&mut warnings, SKIPPED_PASS);
                            continue;
                        };
                        outer = fits;
                        &outer
                    };
                    let Some(first) = pass.first() else { continue };
                    passes.push(vec![(first.start().extend(z), level_moves(pass, z, cut.feeds.cut))]);
                }
                let score = |q: Vec2| {
                    // Larger on the tool's side of the nearest piece.
                    let nearest = pieces.iter().min_by(|a, b| a.dist(q).total_cmp(&b.dist(q)));
                    nearest.map_or(0.0, |p| {
                        let beside = match *p {
                            Piece::Line { a, b } => (b - a).cross(q - a),
                            Piece::Arc { c, r, sweep, .. } => (r - q.dist(c)) * sweep.signum(),
                        };
                        if (beside > 0.0) == left { 1.0 } else { 0.0 }
                    })
                };
                write_level(&setup, &side_passes, &passes, &score, left, &mut pos, &mut moves, &mut warnings)?;
                if moves.len() > crate::path::MAX_MOVES {
                    return Err(CamError::TooLarge(format!("the toolpath has more than {} moves", crate::path::MAX_MOVES)));
                }
                continue;
            }
            let run = level_moves(&path, z, cut.feeds.cut);
            plan_run(&setup, &mut pos, &mut moves, start_xy.extend(z), &run, closed, left, &mut warnings)?;
            if moves.len() > crate::path::MAX_MOVES {
                return Err(CamError::TooLarge(format!("the toolpath has more than {} moves", crate::path::MAX_MOVES)));
            }
        }
        if params.ramp_angle > 0.0 && !warnings.iter().any(|w| w.contains("ramp")) {
            warnings.push("the ramp angle is not used along picked edges: the tool goes down at the start of the lead-in".into());
        }
    }
    let moves = crate::link::apply(moves, cut, None, tool.radius(), None);
    let path = Toolpath { moves };
    crate::check::verify_linked(&path, &cut.heights, cut.link.lift > 0.0 && !cut.link.lift_feed)?;
    Ok(Planned { path, warnings })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(a: (f64, f64), b: (f64, f64)) -> Piece {
        Piece::Line { a: Vec2::new(a.0, a.1), b: Vec2::new(b.0, b.1) }
    }

    #[test]
    fn left_offset_of_an_open_polyline_rolls_convex_and_trims_concave_corners() {
        // Along +X, then up +Y: a left turn. The left side is the inside of the corner: trimmed.
        let pieces = [line((0.0, 0.0), (10.0, 0.0)), line((10.0, 0.0), (10.0, 10.0))];
        let left = offset_chain(&pieces, 2.0, false).unwrap();
        assert_eq!(left.len(), 2);
        assert!(left[0].end().dist(Vec2::new(8.0, 2.0)) < 1e-9);
        // The right side is the outside of the corner: rolled with an arc of the offset radius.
        let right = offset_chain(&pieces, -2.0, false).unwrap();
        assert_eq!(right.len(), 3);
        assert!(matches!(right[1], Piece::Arc { r, .. } if (r - 2.0).abs() < 1e-9));
        assert!(right.windows(2).all(|w| w[0].end().dist(w[1].start()) < 1e-9));
    }

    #[test]
    fn a_tool_larger_than_an_inside_arc_meets_the_walls_in_a_corner_instead_of_failing() {
        // A 20 x 20 square, counter-clockwise, its corner at (20, 0) rounded with radius 2 (centre (18, 2)).
        let arc = Piece::Arc { c: Vec2::new(18.0, 2.0), r: 2.0, a0: -std::f64::consts::FRAC_PI_2, sweep: std::f64::consts::FRAC_PI_2 };
        let pieces =
            [line((0.0, 0.0), (18.0, 0.0)), arc, line((20.0, 2.0), (20.0, 20.0)), line((20.0, 20.0), (0.0, 20.0)), line((0.0, 20.0), (0.0, 0.0))];
        // Tool radius 3 on the left (inside): the path meets at (17, 3), 3 from both walls.
        let (path, tight) = offset_chain_counted(&pieces, 3.0, true).unwrap();
        assert_eq!(tight, 1);
        assert!(path.iter().any(|p| p.start().dist(Vec2::new(17.0, 3.0)) < 1e-9));
        // The same tool outside rolls round the arc at radius 5; a tool of exactly the arc's radius
        // inside follows it at radius 0 without counting it as tight.
        assert_eq!(offset_chain_counted(&pieces, -3.0, true).unwrap().1, 0);
        let (flush, tight) = offset_chain_counted(&pieces, 2.0, true).unwrap();
        assert_eq!(tight, 0);
        assert!(flush.iter().any(|p| p.start().dist(Vec2::new(18.0, 2.0)) < 1e-9));
        // Nothing but a too-tight arc: nothing to follow.
        assert!(offset_chain_counted(&[arc], 3.0, false).is_err());
    }
}
