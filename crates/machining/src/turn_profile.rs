//! The half section of a turned part: the part (and its stock) cut by a plane through the turning
//! axis, in the plane's own coordinates `(r, z)` with `r >= 0` the distance from the axis and `z`
//! along it.
//!
//! The kernel gives the section of every face exactly, as lines and arcs ([`Section`]); this module
//! joins them into closed loops (lines and arcs, never a polyline), closes the loop along the axis
//! where the part is solid on it, and says for each piece whether it is an outer contour, an
//! inner contour (a bore), a face (square to the axis) or the axis itself. Nothing here reads a
//! mesh or the kernel: the caller says, with `inside`, whether a point on the axis is in the part.

use std::f64::consts::{PI, TAU};

use cad_values::Vec2;
use solidcraft_geom::prelude::*;

use crate::piece::{Piece, wrap};
use crate::{Result, invalid};

/// Two points closer than this are one (mm).
pub const WELD: f64 = 1e-4;
/// Most pieces of one section.
const MAX_PIECES: usize = 50_000;
/// A normal with a radial part below this lies along the axis.
const AXIAL: f64 = 1e-6;

/// One piece of a face's section by the plane, as the kernel gives it, in `(r, z)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Section {
    Line {
        a: [f64; 2],
        b: [f64; 2],
    },
    /// Counter-clockwise from `start` to `end` about `centre`; the same point twice is a whole circle.
    Arc {
        centre: [f64; 2],
        start: [f64; 2],
        end: [f64; 2],
    },
    Circle {
        centre: [f64; 2],
        radius: f64,
    },
}

/// What a piece of the profile is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// A wall facing away from the axis: the outside of the part.
    Outer,
    /// A wall facing the axis: a bore or an inner contour.
    Inner,
    /// A face square to the axis (a shoulder, an end face): its normal runs along the axis.
    Face,
    /// The axis itself, where the part is solid on it. Not a contour.
    Axis,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Line,
    Arc,
}

/// One line or arc of a loop, in the direction of travel (material on the left, so a loop runs
/// counter-clockwise in the `(r, z)` plane).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProfileSeg {
    pub kind: Kind,
    pub role: Role,
    pub from: [f64; 2],
    pub to: [f64; 2],
    /// An arc's centre and radius; its signed sweep (radians, positive counter-clockwise).
    pub centre: Option<[f64; 2]>,
    pub radius: Option<f64>,
    pub sweep: Option<f64>,
}

impl ProfileSeg {
    fn piece(&self) -> Piece {
        match (self.kind, self.centre, self.radius, self.sweep) {
            (Kind::Arc, Some(c), Some(r), Some(sweep)) => {
                let c = Vec2::new(c[0], c[1]);
                let from = Vec2::new(self.from[0], self.from[1]);
                Piece::Arc { c, r, a0: (from - c).angle(), sweep }
            }
            _ => Piece::Line { a: Vec2::new(self.from[0], self.from[1]), b: Vec2::new(self.to[0], self.to[1]) },
        }
    }

    /// Length of the piece (mm).
    pub fn length(&self) -> f64 {
        self.piece().length()
    }
}

/// An axis-aligned rectangle in `(r, z)`: the half section of a cylinder or a tube.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rect {
    pub r0: f64,
    pub r1: f64,
    pub z0: f64,
    pub z1: f64,
}

impl Rect {
    pub fn is_valid(&self) -> bool {
        [self.r0, self.r1, self.z0, self.z1].iter().all(|v| v.is_finite()) && self.r0 >= 0.0 && self.r1 > self.r0 && self.z1 > self.z0
    }
}

/// How big a profile is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dimensions {
    pub outer_diameter: f64,
    pub length: f64,
    pub z_min: f64,
    pub z_max: f64,
    /// The smallest bore: the least diameter of a wall facing the axis that does not reach it
    /// (a drill point or the floor of a blind hole is no bore wall). `None` without a bore.
    pub min_inner_diameter: Option<f64>,
}

fn arc_has(a0: f64, sweep: f64, angle: f64) -> bool {
    if sweep >= 0.0 { wrap(angle - a0) <= sweep } else { wrap(a0 - angle) <= -sweep }
}

/// The least and greatest `(r, z)` of a piece, arcs through their extremes.
fn extent(p: &Piece) -> ([f64; 2], [f64; 2]) {
    match *p {
        Piece::Line { a, b } => ([a.x.min(b.x), a.y.min(b.y)], [a.x.max(b.x), a.y.max(b.y)]),
        Piece::Arc { c, r, a0, sweep } => {
            let (s, e) = (p.start(), p.end());
            let mut lo = [s.x.min(e.x), s.y.min(e.y)];
            let mut hi = [s.x.max(e.x), s.y.max(e.y)];
            if arc_has(a0, sweep, 0.0) {
                hi[0] = hi[0].max(c.x + r);
            }
            if arc_has(a0, sweep, PI) {
                lo[0] = lo[0].min(c.x - r);
            }
            if arc_has(a0, sweep, PI / 2.0) {
                hi[1] = hi[1].max(c.y + r);
            }
            if arc_has(a0, sweep, -PI / 2.0) {
                lo[1] = lo[1].min(c.y - r);
            }
            (lo, hi)
        }
    }
}

/// The size of the loops (the axis pieces count for nothing).
pub fn dimensions(loops: &[Vec<ProfileSeg>]) -> Option<Dimensions> {
    let (mut r_max, mut z_min, mut z_max) = (f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    let mut inner = f64::INFINITY;
    for seg in loops.iter().flatten().filter(|s| s.role != Role::Axis) {
        let (lo, hi) = extent(&seg.piece());
        r_max = r_max.max(hi[0]);
        z_min = z_min.min(lo[1]);
        z_max = z_max.max(hi[1]);
        if seg.role == Role::Inner && lo[0] > WELD && seg.from[0] > WELD && seg.to[0] > WELD {
            inner = inner.min(lo[0]);
        }
    }
    (r_max.is_finite() && z_min.is_finite() && z_max.is_finite()).then(|| Dimensions {
        outer_diameter: 2.0 * r_max,
        length: z_max - z_min,
        z_min,
        z_max,
        min_inner_diameter: inner.is_finite().then_some(2.0 * inner),
    })
}

/// The part of `piece` with `r >= 0`, an arc over a half turn split in two first.
fn clip(piece: Piece, out: &mut Vec<Piece>) {
    match piece {
        Piece::Line { a, b } => {
            let (ra, rb) = (a.x, b.x);
            if (ra <= WELD && rb <= WELD) || a.dist(b) < WELD {
                return;
            }
            if ra >= -WELD && rb >= -WELD {
                out.push(piece);
                return;
            }
            // Crossing the axis: keep the side with r > 0.
            let t = ra / (ra - rb);
            let cut = a.lerp(b, t);
            let cut = Vec2::new(0.0, cut.y);
            out.push(if ra > rb { Piece::Line { a, b: cut } } else { Piece::Line { a: cut, b } });
        }
        Piece::Arc { c, r, a0, sweep } => {
            if !(r > WELD) || sweep.abs() < 1e-12 {
                return;
            }
            if sweep.abs() > PI + 1e-9 {
                let half = sweep / 2.0;
                clip(Piece::Arc { c, r, a0, sweep: half }, out);
                clip(Piece::Arc { c, r, a0: a0 + half, sweep: half }, out);
                return;
            }
            // Where the circle meets the axis: cos(angle) = -c.x / r.
            let ratio = -c.x / r;
            let mut cuts = vec![0.0];
            if ratio.abs() < 1.0 {
                let base = cad_geom::det::acos(ratio);
                for angle in [base, -base] {
                    let t = if sweep >= 0.0 { wrap(angle - a0) / sweep } else { wrap(a0 - angle) / -sweep };
                    if t > 1e-9 && t < 1.0 - 1e-9 {
                        cuts.push(t);
                    }
                }
            }
            cuts.push(1.0);
            cuts.sort_by(f64::total_cmp);
            for pair in cuts.windows(2) {
                let (t0, t1) = (pair[0], pair[1]);
                let part = Piece::Arc { c, r, a0: a0 + sweep * t0, sweep: sweep * (t1 - t0) };
                let mid = part.point_at(0.5);
                if mid.x > 0.0 && part.length() >= WELD {
                    out.push(part);
                }
            }
        }
    }
}

fn pieces_of(sections: &[Section]) -> Result<Vec<Piece>> {
    if sections.len() > MAX_PIECES {
        return invalid(format!("a section has at most {MAX_PIECES} pieces"));
    }
    let mut out = Vec::new();
    for section in sections {
        match *section {
            Section::Line { a, b } => clip(Piece::Line { a: Vec2::new(a[0], a[1]), b: Vec2::new(b[0], b[1]) }, &mut out),
            Section::Arc { centre, start, end } => {
                let c = Vec2::new(centre[0], centre[1]);
                let (s, e) = (Vec2::new(start[0], start[1]), Vec2::new(end[0], end[1]));
                let r = 0.5 * (s.dist(c) + e.dist(c));
                let a0 = (s - c).angle();
                let mut sweep = wrap((e - c).angle() - a0);
                if s.dist(e) < WELD || sweep < 1e-12 {
                    sweep = TAU;
                }
                clip(Piece::Arc { c, r, a0, sweep }, &mut out);
            }
            Section::Circle { centre, radius } => {
                clip(Piece::Arc { c: Vec2::new(centre[0], centre[1]), r: radius, a0: 0.0, sweep: TAU }, &mut out);
            }
        }
    }
    if out.iter().any(|p| !p.is_finite()) {
        return invalid("a section piece is not a finite number");
    }
    Ok(out)
}

struct Edge {
    piece: Piece,
    a: usize,
    b: usize,
    axis: bool,
}

fn node(nodes: &mut Vec<Vec2>, p: Vec2) -> usize {
    let p = if p.x < WELD { Vec2::new(0.0, p.y) } else { p };
    match nodes.iter().position(|n| n.dist(p) <= WELD) {
        Some(i) => i,
        None => {
            nodes.push(p);
            nodes.len() - 1
        }
    }
}

fn seg_of(piece: Piece, role: Role) -> ProfileSeg {
    let (from, to) = (piece.start(), piece.end());
    match piece {
        Piece::Line { .. } => {
            ProfileSeg { kind: Kind::Line, role, from: [from.x, from.y], to: [to.x, to.y], centre: None, radius: None, sweep: None }
        }
        Piece::Arc { c, r, sweep, .. } => ProfileSeg {
            kind: Kind::Arc,
            role,
            from: [from.x, from.y],
            to: [to.x, to.y],
            centre: Some([c.x, c.y]),
            radius: Some(r),
            sweep: Some(sweep),
        },
    }
}

/// What a piece is, from the side the air is on: material lies to its left.
fn role_of(piece: &Piece) -> Role {
    let t = piece.tangent_at(0.5);
    // The normal out of the material, to the right of the direction of travel.
    let normal_r = t.y;
    if normal_r.abs() < AXIAL {
        Role::Face
    } else if normal_r > 0.0 {
        Role::Outer
    } else {
        Role::Inner
    }
}

/// Joins the sections of a part's faces into closed loops. `inside` says whether a point on the
/// axis is in the material. Every loop runs counter-clockwise (material on the left), starts at
/// its lowest point, and the loops are ordered from the one reaching the widest.
///
/// # Errors
/// A section that is not finite or too large, or one that does not close: a piece whose end
/// meets no other piece (the faces do not make a solid of revolution about the axis).
pub fn loops(sections: &[Section], inside: &dyn Fn([f64; 2]) -> bool) -> Result<Vec<Vec<ProfileSeg>>> {
    let pieces = pieces_of(sections)?;
    let mut nodes: Vec<Vec2> = Vec::new();
    let mut edges: Vec<Edge> = Vec::new();
    for piece in pieces {
        let (a, b) = (node(&mut nodes, piece.start()), node(&mut nodes, piece.end()));
        if a == b {
            continue;
        }
        // The same piece twice (the section of a face seen from both sides) is one.
        let twin = edges.iter().any(|e| (e.a == a && e.b == b || e.a == b && e.b == a) && (e.piece.point_at(0.5).dist(piece.point_at(0.5)) < WELD));
        if !twin {
            edges.push(Edge { piece, a, b, axis: false });
        }
    }
    // The axis: where the part is solid on it, between the points the profile meets it.
    let mut on_axis: Vec<usize> = (0..nodes.len()).filter(|&i| nodes.get(i).is_some_and(|n| n.x == 0.0)).collect();
    on_axis.sort_by(|&i, &j| {
        let (zi, zj) = (nodes.get(i).map_or(0.0, |n| n.y), nodes.get(j).map_or(0.0, |n| n.y));
        zi.total_cmp(&zj)
    });
    for pair in on_axis.windows(2) {
        let (Some(&i), Some(&j)) = (pair.first(), pair.get(1)) else { continue };
        let (Some(a), Some(b)) = (nodes.get(i).copied(), nodes.get(j).copied()) else { continue };
        if b.y - a.y > WELD && inside([0.0, 0.5 * (a.y + b.y)]) {
            edges.push(Edge { piece: Piece::Line { a, b }, a: i, b: j, axis: true });
        }
    }
    let mut at: Vec<Vec<usize>> = vec![Vec::new(); nodes.len()];
    for (k, e) in edges.iter().enumerate() {
        if let Some(v) = at.get_mut(e.a) {
            v.push(k);
        }
        if let Some(v) = at.get_mut(e.b) {
            v.push(k);
        }
    }
    for (i, v) in at.iter().enumerate() {
        if v.len() != 2 {
            let n = nodes.get(i).copied().unwrap_or_default();
            return invalid(format!("the section does not close at r {:.3}, z {:.3}: {} pieces meet there", n.x, n.y, v.len()));
        }
    }
    let mut used = vec![false; edges.len()];
    let mut result: Vec<Vec<(Piece, bool)>> = Vec::new();
    for first in 0..edges.len() {
        if used.get(first).copied().unwrap_or(true) {
            continue;
        }
        let mut walk: Vec<(Piece, bool)> = Vec::new();
        let mut k = first;
        // Walk each edge from `from` to the other end.
        let Some(start) = edges.get(first) else { continue };
        let mut from = start.a;
        while let Some(e) = edges.get(k) {
            if let Some(u) = used.get_mut(k) {
                *u = true;
            }
            let (piece, to) = if e.a == from { (e.piece, e.b) } else { (e.piece.reversed(), e.a) };
            walk.push((piece, e.axis));
            from = to;
            let next = at.get(from).and_then(|v| v.iter().copied().find(|&n| n != k));
            match next {
                Some(n) if !used.get(n).copied().unwrap_or(true) => k = n,
                _ => break,
            }
        }
        if walk.len() >= 2 {
            result.push(walk);
        }
    }
    let mut out: Vec<Vec<ProfileSeg>> = Vec::new();
    for mut walk in result {
        let area: f64 = walk.iter().map(|(p, _)| p.area_term()).sum();
        if area < 0.0 {
            walk = walk.into_iter().rev().map(|(p, axis)| (p.reversed(), axis)).collect();
        }
        let mut segs: Vec<ProfileSeg> = walk.iter().map(|(p, axis)| seg_of(*p, if *axis { Role::Axis } else { role_of(p) })).collect();
        // Start at the lowest, then innermost, corner.
        let low = (0..segs.len())
            .min_by(|&i, &j| {
                let key = |k: usize| segs.get(k).map_or([0.0, 0.0], |s| [s.from[1], s.from[0]]);
                let (a, b) = (key(i), key(j));
                a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1]))
            })
            .unwrap_or(0);
        segs.rotate_left(low);
        out.push(segs);
    }
    let reach = |l: &Vec<ProfileSeg>| dimensions(std::slice::from_ref(l)).map_or(0.0, |d| d.outer_diameter);
    out.sort_by(|a, b| reach(b).total_cmp(&reach(a)));
    Ok(out)
}

/// The loop of a rectangle in the half plane: counter-clockwise from its lowest inner corner.
/// With `r0 = 0` the inner side is the axis.
pub fn rect_loop(rect: &Rect) -> Vec<ProfileSeg> {
    let Rect { r0, r1, z0, z1 } = *rect;
    let line = |from: [f64; 2], to: [f64; 2], role: Role| ProfileSeg { kind: Kind::Line, role, from, to, centre: None, radius: None, sweep: None };
    vec![
        line([r0, z0], [r1, z0], Role::Face),
        line([r1, z0], [r1, z1], Role::Outer),
        line([r1, z1], [r0, z1], Role::Face),
        line([r0, z1], [r0, z0], if r0 > 0.0 { Role::Inner } else { Role::Axis }),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(a: [f64; 2], b: [f64; 2]) -> Section {
        Section::Line { a, b }
    }

    fn solid(_p: [f64; 2]) -> bool {
        true
    }

    fn near(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    /// A stepped shaft Ø40 x 30 and Ø25 x 20, a 2 x 45° chamfer on the Ø40 edge, an R3 round on
    /// the Ø25 end and a Ø10 bore 12 deep, zero at the Ø25 end face (z up towards the Ø40 part).
    fn shaft() -> Vec<Section> {
        // From the axis at the bottom face, round the outline, back to the axis at the bottom of the bore.
        vec![
            // End face of the Ø25 end: from the round (r 9.5) to the bore edge (r 5), seen as a line over the axis.
            line([-9.5, 0.0], [9.5, 0.0]),
            // The R3 round, centre (9.5, 3): from (9.5, 0) to (12.5, 3).
            Section::Arc { centre: [9.5, 3.0], start: [9.5, 0.0], end: [12.5, 3.0] },
            line([12.5, 3.0], [12.5, 20.0]),
            // The shoulder to Ø36 (the chamfer's start), then the chamfer to Ø40 at z 22.
            line([12.5, 20.0], [18.0, 20.0]),
            line([18.0, 20.0], [20.0, 22.0]),
            line([20.0, 22.0], [20.0, 50.0]),
            line([20.0, 50.0], [-20.0, 50.0]),
        ]
    }

    #[test]
    fn a_stepped_shaft_closes_along_the_axis() {
        let l = loops(&shaft(), &solid).unwrap();
        assert_eq!(l.len(), 1);
        let loop0 = &l[0];
        // Bottom face, round, Ø25 wall, shoulder, chamfer, Ø40 wall, top face, axis.
        assert_eq!(loop0.len(), 8, "{loop0:?}");
        let roles: Vec<Role> = loop0.iter().map(|s| s.role).collect();
        assert_eq!(roles, [Role::Face, Role::Outer, Role::Outer, Role::Face, Role::Outer, Role::Outer, Role::Face, Role::Axis]);
        // Counter-clockwise from the lowest corner on the axis.
        assert_eq!(loop0[0].from, [0.0, 0.0]);
        assert_eq!(loop0[0].to, [9.5, 0.0]);
        // The round stays an arc: centre (9.5, 3), radius 3, a quarter turn counter-clockwise.
        let round = &loop0[1];
        assert_eq!(round.kind, Kind::Arc);
        assert!(near(round.radius.unwrap(), 3.0) && near(round.sweep.unwrap(), PI / 2.0));
        assert_eq!(round.centre, Some([9.5, 3.0]));
        // The axis runs back down from the top.
        assert_eq!((loop0[7].from, loop0[7].to), ([0.0, 50.0], [0.0, 0.0]));
        let d = dimensions(&l).unwrap();
        assert!(near(d.outer_diameter, 40.0) && near(d.length, 50.0) && near(d.z_min, 0.0) && near(d.z_max, 50.0));
        assert_eq!(d.min_inner_diameter, None);
    }

    #[test]
    fn a_bore_is_an_inner_contour_and_a_blind_floor_is_no_bore() {
        let mut s = shaft();
        // A Ø10 bore 12 deep from the bottom face with a flat floor: the bottom face now runs
        // from the round to the bore, the bore wall up, the floor in to the axis.
        s[0] = line([-9.5, 0.0], [-5.0, 0.0]);
        s.push(line([5.0, 0.0], [9.5, 0.0]));
        s.push(line([5.0, 0.0], [5.0, 12.0]));
        s.push(line([5.0, 12.0], [-5.0, 12.0]));
        // Inside the part on the axis: from z 12 up to the top.
        let inside = |p: [f64; 2]| p[1] > 12.0;
        let l = loops(&s, &inside).unwrap();
        assert_eq!(l.len(), 1, "{l:?}");
        let inner: Vec<&ProfileSeg> = l[0].iter().filter(|g| g.role == Role::Inner).collect();
        assert_eq!(inner.len(), 1);
        assert_eq!((inner[0].from, inner[0].to), ([5.0, 12.0], [5.0, 0.0]));
        let d = dimensions(&l).unwrap();
        assert_eq!(d.min_inner_diameter, Some(10.0));
        // The floor and the bottom ring are faces, the axis is only above the floor.
        assert_eq!(l[0].iter().filter(|g| g.role == Role::Axis).count(), 1);
    }

    #[test]
    fn a_tube_is_a_loop_without_the_axis() {
        // Ø30 / Ø20 x 40 from z -40 to 0.
        let s = [
            line([-15.0, 0.0], [-10.0, 0.0]),
            line([10.0, 0.0], [15.0, 0.0]),
            line([15.0, 0.0], [15.0, -40.0]),
            line([-15.0, -40.0], [-10.0, -40.0]),
            line([10.0, -40.0], [15.0, -40.0]),
            line([10.0, 0.0], [10.0, -40.0]),
        ];
        let l = loops(&s, &|_| false).unwrap();
        assert_eq!(l.len(), 1);
        assert!(l[0].iter().all(|g| g.role != Role::Axis));
        let d = dimensions(&l).unwrap();
        assert!(near(d.outer_diameter, 30.0) && near(d.length, 40.0) && near(d.z_min, -40.0));
        assert_eq!(d.min_inner_diameter, Some(20.0));
        // Counter-clockwise: the inner wall runs down... material to the left, so up on the inside is wrong.
        let inner = l[0].iter().find(|g| g.role == Role::Inner).unwrap();
        assert_eq!((inner.from, inner.to), ([10.0, 0.0], [10.0, -40.0]));
    }

    #[test]
    fn a_ball_is_two_arcs_and_a_whole_circle_is_cut_at_the_axis() {
        // A ball R10 about (0, 5): its section is a circle round the axis.
        let l = loops(&[Section::Circle { centre: [0.0, 5.0], radius: 10.0 }], &solid).unwrap();
        assert_eq!(l.len(), 1);
        assert!(l[0].iter().all(|g| g.kind == Kind::Arc || g.role == Role::Axis));
        let d = dimensions(&l).unwrap();
        assert!(near(d.outer_diameter, 20.0) && near(d.length, 20.0) && near(d.z_min, -5.0));
        // A torus ring: a whole circle off the axis is a loop of its own, with no axis.
        let ring = loops(&[Section::Circle { centre: [20.0, 0.0], radius: 3.0 }], &|_| false).unwrap();
        assert_eq!(ring.len(), 1);
        assert!(ring[0].iter().all(|g| g.role == Role::Outer || g.role == Role::Inner || g.role == Role::Face));
    }

    #[test]
    fn the_other_side_of_the_axis_and_doubled_pieces_change_nothing() {
        let mut both = shaft();
        // The same section seen from the negative side, and every piece twice.
        both.extend([line([-12.5, 3.0], [-12.5, 20.0]), line([-20.0, 22.0], [-20.0, 50.0])]);
        both.extend(shaft());
        let a = loops(&both, &solid).unwrap();
        let b = loops(&shaft(), &solid).unwrap();
        assert_eq!(a, b);
    }

    #[test]
    fn open_or_broken_sections_are_refused() {
        let broken = [line([0.0, 0.0], [10.0, 0.0]), line([10.0, 0.0], [10.0, 20.0])];
        assert!(loops(&broken, &solid).is_err());
        assert!(loops(&[line([f64::NAN, 0.0], [1.0, 0.0])], &solid).is_err());
        assert!(loops(&[], &solid).unwrap().is_empty());
    }

    #[test]
    fn a_rectangle_is_the_half_section_of_a_cylinder_or_a_tube() {
        let cyl = rect_loop(&Rect { r0: 0.0, r1: 20.0, z0: -50.0, z1: 2.0 });
        let d = dimensions(std::slice::from_ref(&cyl)).unwrap();
        assert!(near(d.outer_diameter, 40.0) && near(d.length, 52.0) && d.min_inner_diameter.is_none());
        assert_eq!(cyl.iter().filter(|s| s.role == Role::Axis).count(), 1);
        let tube = rect_loop(&Rect { r0: 8.0, r1: 20.0, z0: -50.0, z1: 2.0 });
        assert_eq!(dimensions(&[tube]).unwrap().min_inner_diameter, Some(16.0));
        assert!(!Rect { r0: 5.0, r1: 5.0, z0: 0.0, z1: 1.0 }.is_valid());
    }
}
