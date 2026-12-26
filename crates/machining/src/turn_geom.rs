//! The geometry of a turning operation in the machining plane (see [`crate::turn_tool`] for the
//! plane): the part's half section turned so that the material lies below the contour, the chain of
//! the contour an operation works on, and the path of the nose centre as the exact offset of that chain
//! (lines and arcs), with for each piece the place on the chain it comes from.
//!
//! The chain runs in the order `T` of the contour: the air on its left, so along a cylinder it runs
//! towards the chuck (`+x`), up a wall that faces the front and down one that faces the chuck. Lengths
//! along it, `s`, start at its first point and do not depend on the direction an operation travels.

use cad_values::Vec2;
use solidcraft_geom::prelude::*;

use crate::offset::Shape;
use crate::piece::{Piece, wrap};
use crate::turn_profile::{Kind, ProfileSeg, Role};
use crate::turn_tool::TurnSide;
use crate::{Result, invalid};

/// Two points closer than this are one (mm).
pub(crate) const EPS: f64 = 1e-7;

/// The map from the machine's `(r, z)` to the machining plane `(x, y)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Frame {
    /// `+1` outside, `-1` inside.
    pub(crate) s: f64,
    /// `-1` when the chuck is at the stock end with the least Z, `+1` otherwise.
    pub(crate) cz: f64,
}

impl Frame {
    pub(crate) fn new(side: TurnSide, chuck_at_max_z: bool) -> Frame {
        Frame { s: if side == TurnSide::Outside { 1.0 } else { -1.0 }, cz: if chuck_at_max_z { 1.0 } else { -1.0 } }
    }

    pub(crate) fn to_plane(&self, r: f64, z: f64) -> Vec2 {
        Vec2::new(self.cz * z, self.s * r)
    }

    /// `(r, z)` of a point of the plane.
    pub(crate) fn to_machine(&self, p: Vec2) -> (f64, f64) {
        (self.s * p.y, self.cz * p.x)
    }

    /// Whether the map turns counter-clockwise loops into clockwise ones.
    pub(crate) fn flips(&self) -> bool {
        self.s * self.cz > 0.0
    }
}

/// The chain of the contour an operation follows.
#[derive(Clone, Debug)]
pub(crate) struct Chain {
    /// The pieces in order `T`, every one ending where the next starts.
    pub(crate) pieces: Vec<Piece>,
    /// Length along the chain at the start of every piece, and the total at the end.
    pub(crate) cum: Vec<f64>,
    pub(crate) roles: Vec<Role>,
}

impl Chain {
    pub(crate) fn length(&self) -> f64 {
        self.cum.last().copied().unwrap_or(0.0)
    }

    /// Drops the pieces at the end that lie in the held end of the stock (`x >= limit`): a face there is the
    /// clamped end, not a contour to cut.
    pub(crate) fn trim_held(&mut self, limit: f64) {
        while self.pieces.len() > 1 && self.pieces.last().is_some_and(|p| p.start().x >= limit - 1e-6 && p.end().x >= limit - 1e-6) {
            self.pieces.pop();
            self.roles.pop();
            self.cum.pop();
        }
    }

    /// The point at length `s` (clamped).
    pub(crate) fn point_at(&self, s: f64) -> Option<Vec2> {
        let j = self.piece_at(s)?;
        let len = self.pieces[j].length();
        let t = if len > 0.0 { ((s - self.cum[j]) / len).clamp(0.0, 1.0) } else { 0.0 };
        Some(self.pieces[j].point_at(t))
    }

    /// The index of the piece that holds length `s`.
    pub(crate) fn piece_at(&self, s: f64) -> Option<usize> {
        if self.pieces.is_empty() {
            return None;
        }
        let j = self.cum.iter().skip(1).position(|c| s <= *c + 1e-12).unwrap_or(self.pieces.len() - 1);
        Some(j.min(self.pieces.len() - 1))
    }
}

/// The part: its loops in the plane (material on the left, so counter-clockwise outside) with the role
/// of every piece.
#[derive(Clone, Debug)]
pub(crate) struct PartPlane {
    pub(crate) loops: Vec<Vec<(Piece, Role)>>,
}

fn seg_piece(frame: &Frame, seg: &ProfileSeg) -> Piece {
    let a = frame.to_plane(seg.from[0], seg.from[1]);
    let b = frame.to_plane(seg.to[0], seg.to[1]);
    match (seg.kind, seg.centre, seg.radius, seg.sweep) {
        (Kind::Arc, Some(c), Some(r), Some(sweep)) => {
            let c = frame.to_plane(c[0], c[1]);
            let sweep = if frame.flips() { -sweep } else { sweep };
            Piece::Arc { c, r, a0: (a - c).angle(), sweep }
        }
        _ => Piece::Line { a, b },
    }
}

impl PartPlane {
    /// The profile loops of `turn_profile` in the plane.
    pub(crate) fn new(frame: &Frame, loops: &[Vec<ProfileSeg>]) -> PartPlane {
        let loops = loops
            .iter()
            .map(|lp| {
                let mut pieces: Vec<(Piece, Role)> = lp.iter().map(|s| (seg_piece(frame, s), s.role)).collect();
                if frame.flips() {
                    pieces = pieces.into_iter().rev().map(|(p, r)| (p.reversed(), r)).collect();
                }
                pieces
            })
            .collect();
        PartPlane { loops }
    }

    /// The part grown by an allowance that differs along and across the axis: every piece moves away
    /// from the material by `|nx| * axial + |ny| * radial` (`n` the normal of the piece, at the middle
    /// of an arc), so a cylinder takes the radial, a plane face the axial, a slope the share of both.
    /// Neighbours are joined at the meeting of their shifted lines (arcs: by a short bridge).
    pub(crate) fn with_allowance(&self, radial: f64, axial: f64) -> PartPlane {
        let loops = self
            .loops
            .iter()
            .map(|lp| {
                let shifted: Vec<(Piece, Role)> = lp.iter().filter_map(|(p, r)| shift_piece(p, radial, axial).map(|q| (q, *r))).collect();
                join_pieces(&shifted)
            })
            .collect();
        PartPlane { loops }
    }

    pub(crate) fn shape(&self) -> Result<Shape> {
        if self.loops.is_empty() {
            return invalid("the part has no profile to turn");
        }
        Ok(Shape::from_loops(self.loops.iter().map(|lp| lp.iter().map(|(p, _)| *p).collect()).collect()))
    }

    /// The default chain of `side`: the longest run of the pieces that face that side (and the
    /// faces between them), in order `T`. `from` and `to` pick pieces of it (indices, inclusive).
    ///
    /// # Errors
    /// A part without a wall on that side, or a selection outside the chain.
    pub(crate) fn chain(&self, side: TurnSide, range: Option<(usize, usize)>) -> Result<Chain> {
        let primary = if side == TurnSide::Outside { Role::Outer } else { Role::Inner };
        let allowed = |r: Role| r == primary || r == Role::Face;
        let mut best: Option<(f64, Vec<(Piece, Role)>)> = None;
        for lp in &self.loops {
            let n = lp.len();
            if n == 0 {
                continue;
            }
            // Start just after a piece that is not allowed, so a run is never cut at the loop's start.
            let start = lp.iter().position(|(_, r)| !allowed(*r)).map_or(0, |i| (i + 1) % n);
            let mut run: Vec<(Piece, Role)> = Vec::new();
            let flush = |run: &mut Vec<(Piece, Role)>, best: &mut Option<(f64, Vec<(Piece, Role)>)>| {
                if run.iter().any(|(_, r)| *r == primary) {
                    let len: f64 = run.iter().map(|(p, _)| p.length()).sum();
                    if best.as_ref().is_none_or(|(b, _)| len > *b) {
                        *best = Some((len, std::mem::take(run)));
                    }
                }
                run.clear();
            };
            for k in 0..n {
                let (p, r) = lp[(start + k) % n];
                if allowed(r) {
                    run.push((p, r));
                } else {
                    flush(&mut run, &mut best);
                }
            }
            flush(&mut run, &mut best);
        }
        let Some((_, mut run)) = best else {
            return invalid(format!("the part has no {} wall to turn", if side == TurnSide::Outside { "outer" } else { "inner" }));
        };
        // A bore is entered from its end: the face that runs out to the outside is no part of it.
        if side == TurnSide::Inside {
            while run.first().is_some_and(|(_, r)| *r == Role::Face) {
                run.remove(0);
            }
            while run.last().is_some_and(|(_, r)| *r == Role::Face) {
                run.pop();
            }
        }
        // Order T is the reverse of the loop's.
        run.reverse();
        let mut pieces: Vec<Piece> = run.iter().map(|(p, _)| p.reversed()).collect();
        let mut roles: Vec<Role> = run.iter().map(|(_, r)| *r).collect();
        if let Some((a, b)) = range {
            if a > b || b >= pieces.len() {
                return invalid(format!("the contour has {} pieces: from {a} to {b} is no selection of them", pieces.len()));
            }
            pieces = pieces[a..=b].to_vec();
            roles = roles[a..=b].to_vec();
        }
        pieces.retain(|p| p.length() > EPS);
        roles.truncate(pieces.len());
        let mut cum = vec![0.0];
        for p in &pieces {
            cum.push(cum.last().copied().unwrap_or(0.0) + p.length());
        }
        if pieces.is_empty() {
            return invalid("the contour has no length");
        }
        Ok(Chain { pieces, cum, roles })
    }
}

/// The piece moved to the air side by its share of the allowances; `None` when it shrinks to nothing.
fn shift_piece(p: &Piece, radial: f64, axial: f64) -> Option<Piece> {
    match *p {
        Piece::Line { a, b } => {
            let d = (b - a).normalized()?;
            // The loop keeps the material on its left: the air is on the right.
            let n = Vec2::new(d.y, -d.x);
            let t = n.x.abs() * axial + n.y.abs() * radial;
            Some(Piece::Line { a: a + n * t, b: b + n * t })
        }
        Piece::Arc { c, r, a0, sweep } => {
            let mid = Vec2::from_angle(a0 + 0.5 * sweep);
            // Outward from the material: away from the centre for a counter-clockwise arc, towards it otherwise.
            let out = if sweep > 0.0 { mid } else { -mid };
            let t = out.x.abs() * axial + out.y.abs() * radial;
            let r2 = if sweep > 0.0 { r + t } else { r - t };
            (r2 > 1e-9).then_some(Piece::Arc { c, r: r2, a0, sweep })
        }
    }
}

/// Joins consecutive pieces of a closed loop where their ends do not meet.
fn join_pieces(pieces: &[(Piece, Role)]) -> Vec<(Piece, Role)> {
    let n = pieces.len();
    let mut ends: Vec<(Piece, Role)> = pieces.to_vec();
    // Lines first meet their neighbour line at the crossing of the two straight lines.
    for i in 0..n {
        let j = (i + 1) % n;
        if let (Piece::Line { a: a1, b: b1 }, Piece::Line { a: a2, b: b2 }) = (ends[i].0, ends[j].0) {
            let (d1, d2) = (b1 - a1, b2 - a2);
            let den = d1.cross(d2);
            if den.abs() > 1e-9 * d1.len() * d2.len() {
                let t = (a2 - a1).cross(d2) / den;
                let x = a1 + d1 * t;
                // A miter that runs away (a very sharp corner) is left to the bridge.
                if x.dist(b1) < 10.0 && x.dist(a2) < 10.0 {
                    ends[i].0 = Piece::Line { a: a1, b: x };
                    ends[j].0 = Piece::Line { a: x, b: b2 };
                }
            }
        }
    }
    let mut out: Vec<(Piece, Role)> = Vec::new();
    for i in 0..n {
        let j = (i + 1) % n;
        let (p, role) = ends[i];
        // A line the joining turned round is gone.
        if let Piece::Line { a, b } = p
            && let Piece::Line { a: oa, b: ob } = pieces[i].0
            && (b - a).dot(ob - oa) <= 0.0
        {
            continue;
        }
        out.push((p, role));
        let next = ends[j].0.start();
        if p.end().dist(next) > 1e-7 && n > 1 {
            out.push((Piece::Line { a: p.end(), b: next }, role));
        }
    }
    out
}

/// One piece of a path with the length along the chain it belongs to at its start and end.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct El {
    pub(crate) piece: Piece,
    pub(crate) s0: f64,
    pub(crate) s1: f64,
}

impl El {
    /// The part between the parameters `t0` and `t1`.
    pub(crate) fn sub(&self, t0: f64, t1: f64) -> El {
        El { piece: self.piece.sub(t0, t1), s0: self.s0 + (self.s1 - self.s0) * t0, s1: self.s0 + (self.s1 - self.s0) * t1 }
    }

    pub(crate) fn reversed(&self) -> El {
        El { piece: self.piece.reversed(), s0: self.s1, s1: self.s0 }
    }
}

/// The parameter of the foot of `q` on `piece` (not clamped).
pub(crate) fn foot(piece: &Piece, q: Vec2) -> f64 {
    match *piece {
        Piece::Line { a, b } => {
            let d = b - a;
            let l2 = d.len2();
            if l2 > 0.0 { (q - a).dot(d) / l2 } else { 0.0 }
        }
        Piece::Arc { c, a0, sweep, .. } => {
            let ang = (q - c).angle();
            let delta = if sweep > 0.0 { wrap(ang - a0) } else { wrap(a0 - ang) };
            let t = delta / sweep.abs().max(1e-12);
            // Just before the start the angle wraps to nearly a full turn.
            if delta > std::f64::consts::TAU - 1e-9 { 0.0 } else { t }
        }
    }
}

/// Distance of `q` to the pieces and whether `q` is inside the material.
pub(crate) fn signed_dist(shape: &Shape, q: Vec2) -> f64 {
    let d = shape.dist(q);
    if shape.inside(q, d.max(1e-6)) { -d } else { d }
}

fn same(a: Vec2, b: Vec2) -> bool {
    a.dist(b) < 1e-5
}

/// The path of the nose centre `d` mm away from the chain on the air side, as runs of pieces in
/// order `T` (a run breaks where the offset of the chain is cut by something else), with the chain
/// length of each. `d = 0` is the chain itself.
///
/// # Errors
/// An offset that fails (see [`Shape::offset`]).
pub(crate) fn offset_runs(shape: &Shape, chain: &Chain, d: f64) -> Result<Vec<Vec<El>>> {
    if !(d > 1e-9) {
        let run = chain.pieces.iter().enumerate().map(|(j, p)| El { piece: *p, s0: chain.cum[j], s1: chain.cum[j + 1] }).collect();
        return Ok(vec![run]);
    }
    let loops = shape.offset(-d)?;
    let n = chain.pieces.len();
    let mut runs = Vec::new();
    for lp in loops {
        // Order T.
        let pieces: Vec<Piece> = lp.iter().rev().map(Piece::reversed).collect();
        let classified: Vec<Option<El>> = pieces.iter().map(|p| classify(chain, p, d, n)).collect();
        let m = classified.len();
        let start = classified.iter().position(Option::is_none).map_or(0, |i| (i + 1) % m.max(1));
        let mut run: Vec<El> = Vec::new();
        for k in 0..m {
            match classified[(start + k) % m] {
                Some(el) => run.push(el),
                None => {
                    if !run.is_empty() {
                        runs.push(std::mem::take(&mut run));
                    }
                }
            }
        }
        if !run.is_empty() {
            runs.push(run);
        }
    }
    // The runs in the order of the chain.
    runs.sort_by(|a, b| a[0].s0.total_cmp(&b[0].s0));
    Ok(runs)
}

fn classify(chain: &Chain, piece: &Piece, d: f64, n: usize) -> Option<El> {
    if piece.length() < 1e-9 {
        return None;
    }
    // An arc round a vertex between two pieces of the chain.
    if let Piece::Arc { c, r, .. } = *piece
        && (r - d).abs() < 1e-6
    {
        for v in 1..n {
            if same(chain.pieces[v].start(), c) {
                return Some(El { piece: *piece, s0: chain.cum[v], s1: chain.cum[v] });
            }
        }
        // A round about an end of the chain does not belong to it.
        if same(chain.pieces[0].start(), c) || same(chain.pieces[n - 1].end(), c) {
            return None;
        }
    }
    let m = piece.point_at(0.5);
    let mut best: Option<(f64, usize)> = None;
    for (j, p) in chain.pieces.iter().enumerate() {
        let gap = (p.dist(m) - d).abs();
        let t = foot(p, m);
        if gap < 1e-5 && t > 1e-9 && t < 1.0 - 1e-9 && best.is_none_or(|(g, _)| gap < g) {
            best = Some((gap, j));
        }
    }
    let (_, j) = best?;
    let src = &chain.pieces[j];
    let len = src.length();
    let ta = foot(src, piece.start()).clamp(0.0, 1.0);
    let tb = foot(src, piece.end()).clamp(0.0, 1.0);
    Some(El { piece: *piece, s0: chain.cum[j] + ta * len, s1: chain.cum[j] + tb * len })
}

/// The tangent direction (radians) of `piece` at `t`.
pub(crate) fn tangent_angle(piece: &Piece, t: f64) -> f64 {
    piece.tangent_at(t).angle()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::turn_profile::{Kind, ProfileSeg};

    fn line(role: Role, from: [f64; 2], to: [f64; 2]) -> ProfileSeg {
        ProfileSeg { kind: Kind::Line, role, from, to, centre: None, radius: None, sweep: None }
    }

    /// A stepped shaft Ø40 x 30 behind a Ø25 x 20 end, zero at the Ø25 end face, the part towards -Z;
    /// the loop runs with the material on its left (counter-clockwise in (r, z)).
    pub(crate) fn shaft_loop() -> Vec<ProfileSeg> {
        vec![
            line(Role::Face, [0.0, -50.0], [20.0, -50.0]),
            line(Role::Outer, [20.0, -50.0], [20.0, -20.0]),
            line(Role::Face, [20.0, -20.0], [12.5, -20.0]),
            line(Role::Outer, [12.5, -20.0], [12.5, 0.0]),
            line(Role::Face, [12.5, 0.0], [0.0, 0.0]),
            line(Role::Axis, [0.0, 0.0], [0.0, -50.0]),
        ]
    }

    #[test]
    fn the_outer_chain_runs_from_the_front_face_to_the_chuck_and_its_length_is_that_of_the_contour() {
        let frame = Frame::new(TurnSide::Outside, false);
        let part = PartPlane::new(&frame, &[shaft_loop()]);
        let chain = part.chain(TurnSide::Outside, None).unwrap();
        // Front face 12.5, Ø25 20, shoulder 7.5, Ø40 30, back face 20.
        assert!((chain.length() - (12.5 + 20.0 + 7.5 + 30.0 + 20.0)).abs() < 1e-9, "{}", chain.length());
        // Order T: the air on the left; it starts on the axis side of the front face and runs +x = -z.
        let start = chain.pieces[0].start();
        assert!(start.dist(Vec2::new(0.0, 0.0)) < 1e-9, "{start:?}");
        assert!(chain.pieces[1].end().dist(Vec2::new(20.0, 12.5)) < 1e-9);
        assert_eq!(chain.cum.len(), chain.pieces.len() + 1);
        let sub = part.chain(TurnSide::Outside, Some((1, 2))).unwrap();
        assert!((sub.length() - 27.5).abs() < 1e-9);
        assert!(part.chain(TurnSide::Outside, Some((3, 2))).is_err());
        assert!(part.chain(TurnSide::Inside, None).is_err());
    }

    #[test]
    fn the_offset_of_the_chain_is_the_chain_moved_by_the_distance_with_arcs_at_the_convex_corners() {
        let frame = Frame::new(TurnSide::Outside, false);
        let part = PartPlane::new(&frame, &[shaft_loop()]);
        let shape = part.shape().unwrap();
        let chain = part.chain(TurnSide::Outside, Some((1, 3))).unwrap();
        let runs = offset_runs(&shape, &chain, 0.8).unwrap();
        assert_eq!(runs.len(), 1, "{runs:?}");
        let run = &runs[0];
        // The cylinder Ø25 gives y = 12.5 + 0.8 along x from 0 to 19.2 (the shoulder's offset trims it); the Ø40
        // wall's offset at y = 20.8.
        let cyl = run.iter().find(|e| matches!(e.piece, Piece::Line { a, b } if (a.y - 13.3).abs() < 1e-9 && (b.y - 13.3).abs() < 1e-9)).unwrap();
        assert!((cyl.piece.start().x - 0.0).abs() < 1e-6 && (cyl.piece.end().x - 19.2).abs() < 1e-6, "{cyl:?}");
        // The convex corner of the front face and the Ø25 cylinder is rounded with radius 0.8.
        assert!(run.iter().any(|e| matches!(e.piece, Piece::Arc { r, .. } if (r - 0.8).abs() < 1e-9)));
        // The offset starts and ends on the chain's lengths.
        assert!((run.first().unwrap().s0 - 0.0).abs() < 1e-6, "{}", run.first().unwrap().s0);
        assert!((run.last().unwrap().s1 - chain.length()).abs() < 1e-6, "{} {}", run.last().unwrap().s1, chain.length());
        for w in run.windows(2) {
            assert!(w[0].piece.end().dist(w[1].piece.start()) < 1e-6);
        }
    }
}
