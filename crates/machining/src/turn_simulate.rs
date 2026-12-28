//! The simulation of a turned part: the stock as columns along the turning axis, the paths of the
//! turning operations cutting it with the shape of their cutters, collisions of the cutter and its
//! holder with the material and with the workholding, and the comparison with the finished contour.
//!
//! # The model
//!
//! The stock is a solid of revolution. Along the axis it is cut into `n` columns of the width `dz`
//! (`dz` is the requested cell, fitted so that `n` columns span the stock exactly); every column holds
//! the radii of the material as a sorted list of intervals `[r_in, r_out]` (a tube has one from its bore
//! to its outside; a groove in a face splits a column into two rings). The radius is continuous, only
//! `z` is quantized, so the volume of the material is `sum(pi * (r_out^2 - r_in^2) * dz)` and the stock
//! itself is exact. The error of a cut is at most one column at a wall: `pi * r^2 * dz`.
//!
//! The cutter is a convex polygon in the machining plane of [`crate::turn_tool`] (`x` towards the chuck,
//! `y` away from the material). A move is cut in steps of one cell: at each step the polygon takes the
//! material of every column it covers (the interval of the polygon over the column's centre). The sweep of
//! a step is not the hull of its two ends; with a step of one cell the difference is below
//! `step^2 / (8 rho)` at the nose.
//!
//! # The cutters
//!
//! * a turning insert: the nose circle of the corner radius with the two cutting edges tangent to it, as
//!   far as the planner checks them ([`REACH`]); the programmed point is the imaginary tip, from which the
//!   nose centre follows by the tool tip orientation, as in [`crate::turn_sim`];
//! * a grooving or parting blade: a rectangle of the insert width whose programmed point is the front
//!   corner (the one away from the chuck; for an axial groove the one at the smaller radius), the two
//!   corners at the cutting side rounded by the corner radius;
//! * a drill: the cone of the tip angle and the cylinder of the diameter, the programmed point is the tip;
//! * a thread tool: a trapezoid of the profile angle (flat of an eighth of the pitch at the tip). A
//!   [`Move::Thread`] is not swept (that would give a smooth cylinder at the core diameter): the profile
//!   is stamped at every `lead` along the path, with the radius interpolated, which is the half section
//!   of the thread (and shows the flank infeed and the starts).
//!
//! # The holder
//!
//! The data of a holder is its shank width (or the bar's diameter), its hand and its approach angle; the
//! head is not described. The simulation assumes a rectangle behind the insert: for a right-hand tool
//! away from the chuck, for a left-hand tool towards it, `holder_length` long, from the level where the
//! trailing cutting edge's checked stretch ([`REACH`]) ends (the insert stands that far out of the shank's flat
//! side) to the shank width above it, its front face the line of the main cutting edge; a neutral
//! tool's shank stands on the nose. Where the shank width is not known nothing is checked and a note says
//! so. This is an assumption of the simulation, not a measurement of the real tool (see [`Cutter::notes`]).
//!
//! # Collisions
//!
//! Each step is first cut, then the holder is checked against what is left (so a holder that stands in
//! the material is found where the insert has just made room for itself). A step is a collision when the
//! cutter's body in a rapid, or the holder in any move, is deeper than the tolerance in the material, or
//! when the body or the holder is deeper than the tolerance in a locked [`Zone`] (grip, jaws, chuck body).
//! The material is tested with the polygon taken over the whole column (so a column that is only partly
//! under the polygon does not count). A path is checked every half millimeter, a collision is reported once
//! per move and kind. Nothing stops: the simulation goes on.
//!
//! The geometry of this module is in the machining crate, like the planner's own ([`crate::turn_geom`]),
//! not in solidcore: it is the choice of the cutters' shapes on top of the plain columns and polygons.

use std::collections::BTreeSet;
use std::f64::consts::PI;

use cad_geom::det;
use cad_values::Vec2;
use solidcraft_geom::prelude::*;

use crate::path::{Move, Toolpath, arc_sweep_xz};
use crate::turn_geom::Frame;
use crate::turn_profile::{Kind, ProfileSeg, Rect};
use crate::turn_tool::{TurnSide, Wedge, tip_direction};
use crate::workholding::{Zone, ZoneRole};
use crate::{Result, invalid};

type P = [f64; 2];

pub use crate::turn_tool::REACH;
/// Most columns of the grid.
pub const MOST_COLUMNS: usize = 200_000;
/// Most collisions kept.
pub const MOST_COLLISIONS: usize = 400;
/// The distance between two collision checks along a path (mm).
const CHECK_EVERY: f64 = 0.5;

/// What the simulation is asked for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Options {
    /// The width of a column (mm).
    pub cell: f64,
    /// How deep a cutter or holder may stand in material or a locked zone before it is a collision (mm).
    pub tolerance: f64,
}

impl Options {
    /// The cell for a stock of this length: 0.1 mm, coarser where that would be too many columns.
    pub fn cell_for(length: f64) -> f64 {
        if length.is_finite() && length > 0.0 { (length / MOST_COLUMNS as f64 * 2.0).max(0.1) } else { 0.1 }
    }
}

impl Default for Options {
    fn default() -> Options {
        Options { cell: 0.1, tolerance: 0.05 }
    }
}

// ---------------------------------------------------------------------------------------------
// Polygons

/// The y-range of the convex polygon `poly` over the vertical line `x`.
fn span(poly: &[P], x: f64) -> Option<(f64, f64)> {
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    let n = poly.len();
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        let (x0, x1) = (a[0].min(b[0]), a[0].max(b[0]));
        if x < x0 - 1e-12 || x > x1 + 1e-12 {
            continue;
        }
        if x1 - x0 < 1e-12 {
            lo = lo.min(a[1]).min(b[1]);
            hi = hi.max(a[1]).max(b[1]);
        } else {
            let y = a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]);
            lo = lo.min(y);
            hi = hi.max(y);
        }
    }
    (lo <= hi).then_some((lo, hi))
}

/// The y-range that the convex polygon covers over the whole of `[x0, x1]`.
fn span_over(poly: &[P], x0: f64, x1: f64) -> Option<(f64, f64)> {
    let (a, b) = (span(poly, x0)?, span(poly, x1)?);
    let (lo, hi) = (a.0.max(b.0), a.1.min(b.1));
    (lo <= hi).then_some((lo, hi))
}

fn x_range(poly: &[P]) -> (f64, f64) {
    poly.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p[0]), a.1.max(p[0])))
}

fn shifted(poly: &[P], by: P) -> Vec<P> {
    poly.iter().map(|p| [p[0] + by[0], p[1] + by[1]]).collect()
}

/// The convex hull, counter-clockwise (Andrew's monotone chain).
fn hull(mut pts: Vec<P>) -> Vec<P> {
    pts.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    pts.dedup_by(|a, b| (a[0] - b[0]).abs() < 1e-12 && (a[1] - b[1]).abs() < 1e-12);
    if pts.len() < 3 {
        return pts;
    }
    let cross = |o: P, a: P, b: P| (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    let mut out: Vec<P> = Vec::new();
    for pass in 0..2 {
        let start = out.len();
        let iter: Box<dyn Iterator<Item = &P>> = if pass == 0 { Box::new(pts.iter()) } else { Box::new(pts.iter().rev()) };
        for &p in iter {
            while out.len() >= start + 2 && cross(out[out.len() - 2], out[out.len() - 1], p) <= 1e-12 {
                out.pop();
            }
            out.push(p);
        }
        out.pop();
    }
    out
}

/// How deep the convex polygon stands in the axis-aligned rectangle `[x0, x1] x [y0, y1]`: the least
/// distance to move it out (separating axis test); at most 0 when they do not overlap.
fn penetration(poly: &[P], rect: [f64; 4]) -> f64 {
    let mut axes: Vec<P> = vec![[1.0, 0.0], [0.0, 1.0]];
    let n = poly.len();
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let l = det::sqrt(dx * dx + dy * dy);
        if l > 1e-12 {
            axes.push([-dy / l, dx / l]);
        }
    }
    let corners = [[rect[0], rect[2]], [rect[1], rect[2]], [rect[1], rect[3]], [rect[0], rect[3]]];
    let mut least = f64::INFINITY;
    for ax in axes {
        let proj = |p: &P| p[0] * ax[0] + p[1] * ax[1];
        let (pa, pb) = poly.iter().map(proj).fold((f64::INFINITY, f64::NEG_INFINITY), |a, v| (a.0.min(v), a.1.max(v)));
        let (ra, rb) = corners.iter().map(proj).fold((f64::INFINITY, f64::NEG_INFINITY), |a, v| (a.0.min(v), a.1.max(v)));
        least = least.min(pb.min(rb) - pa.max(ra));
    }
    least
}

fn arc_points(out: &mut Vec<P>, c: P, r: f64, a0_deg: f64) {
    for k in 0..=6 {
        let a = (a0_deg + 15.0 * f64::from(k)).to_radians();
        out.push([c[0] + r * det::cos(a), c[1] + r * det::sin(a)]);
    }
}

/// A rectangle with the two corners at the cutting side rounded by `rho`: the bottom ones (`bottom`),
/// or the ones at the right.
fn rounded_rect(x0: f64, x1: f64, y0: f64, y1: f64, rho: f64, bottom: bool) -> Vec<P> {
    let rho = rho.min(0.5 * (x1 - x0)).min(0.5 * (y1 - y0)).max(0.0);
    if rho < 1e-9 {
        return vec![[x0, y1], [x0, y0], [x1, y0], [x1, y1]];
    }
    let mut out = vec![[x0, y1]];
    if bottom {
        arc_points(&mut out, [x0 + rho, y0 + rho], rho, 180.0);
        arc_points(&mut out, [x1 - rho, y0 + rho], rho, 270.0);
    } else {
        out.push([x0, y0]);
        arc_points(&mut out, [x1 - rho, y0 + rho], rho, 270.0);
        arc_points(&mut out, [x1 - rho, y1 - rho], rho, 0.0);
    }
    hull(out)
}

// ---------------------------------------------------------------------------------------------
// The cutter

/// What cuts, as the operation's tool describes it.
#[derive(Clone, Debug, PartialEq)]
pub enum CutterSpec {
    /// A turning insert in its holder. `shank` is the shank's width in the plane (the bar's diameter for
    /// a boring bar); `None`: the holder is not checked.
    Insert { wedge: Wedge, orientation: u8, shank: Option<f64>, holder_length: f64 },
    /// A grooving or parting blade of the insert width.
    Blade { width: f64, rho: f64, axial: bool },
    /// A thread tool of the profile angle (degrees) and the pitch.
    Thread { angle: f64, pitch: f64 },
    /// A drill of the diameter and the tip angle (degrees).
    Drill { diameter: f64, tip_angle: f64 },
}

/// A cutter placed in a machining plane.
#[derive(Clone, Debug)]
pub struct Cutter {
    frame: Frame,
    /// The cutting body, convex, relative to its reference point.
    body: Vec<P>,
    /// The holder, convex, relative to the same point.
    holder: Option<Vec<P>>,
    /// The reference point is the programmed point (in the plane) less this.
    shift: P,
    thread: bool,
    /// What the simulation assumed or could not check about the cutter.
    pub notes: Vec<String>,
}

impl Cutter {
    /// The cutter for `spec` working on `side` with the chuck at the end of the stock with the greater Z or not.
    ///
    /// # Errors
    /// A size that is not a number above 0 where one is needed.
    pub fn new(spec: &CutterSpec, side: TurnSide, chuck_at_max_z: bool) -> Result<Cutter> {
        let frame = Frame::new(side, chuck_at_max_z);
        let mut notes = Vec::new();
        let ok = |v: f64| v.is_finite() && v > 0.0 && v < 1.0e5;
        match spec {
            CutterSpec::Insert { wedge, orientation, shank, holder_length } => {
                if !(wedge.rho.is_finite() && wedge.rho >= 0.0 && wedge.edge.is_finite() && wedge.edge > 0.0) {
                    return invalid("the insert's corner radius and edge length must be numbers, the edge above 0");
                }
                let (dr, dz) = tip_direction(*orientation);
                let shift = [frame.cz * dz * wedge.rho, frame.s * dr * wedge.rho];
                let body = insert_body(wedge);
                let holder = match shank {
                    Some(w) if ok(*w) && ok(*holder_length) => Some(holder_of(wedge, *w, *holder_length)),
                    _ => {
                        notes.push("the holder's shank width is not known: the holder is not checked".into());
                        None
                    }
                };
                Ok(Cutter { frame, body, holder, shift, thread: false, notes })
            }
            CutterSpec::Blade { width, rho, axial } => {
                if !ok(*width) || !(rho.is_finite() && *rho >= 0.0) {
                    return invalid("the blade's width must be above 0 and its corner radius a number of 0 or more");
                }
                let h = 60.0;
                let body = if *axial {
                    let (y0, y1) = if frame.s > 0.0 { (0.0, *width) } else { (-*width, 0.0) };
                    rounded_rect(-h, 0.0, y0, y1, *rho, false)
                } else {
                    rounded_rect(0.0, *width, 0.0, h, *rho, true)
                };
                notes.push("the blade's holder is not described: only the blade itself is checked".into());
                Ok(Cutter { frame, body, holder: None, shift: [0.0, 0.0], thread: false, notes })
            }
            CutterSpec::Thread { angle, pitch } => {
                if !ok(*pitch) || !(angle.is_finite() && *angle > 0.0 && *angle < 170.0) {
                    return invalid("the thread tool needs a pitch above 0 and a profile angle between 0 and 170 degrees");
                }
                let (flat, high) = (0.125 * pitch, 2.0 * pitch);
                let grow = high * det::tan((0.5 * angle).to_radians());
                let body = vec![[-0.5 * flat - grow, high], [-0.5 * flat, 0.0], [0.5 * flat, 0.0], [0.5 * flat + grow, high]];
                notes.push("the thread tool's tip flat is taken as an eighth of the pitch".into());
                Ok(Cutter { frame, body, holder: None, shift: [0.0, 0.0], thread: true, notes })
            }
            CutterSpec::Drill { diameter, tip_angle } => {
                if !ok(*diameter) || !(tip_angle.is_finite() && *tip_angle > 0.0 && *tip_angle < 180.0) {
                    return invalid("the drill needs a diameter above 0 and a tip angle between 0 and 180 degrees");
                }
                let rd = 0.5 * diameter;
                let cone = rd / det::tan((0.5 * tip_angle).to_radians());
                let long = cone + 200.0;
                let body = vec![[0.0, 0.0], [-cone, rd], [-long, rd], [-long, 0.0]];
                Ok(Cutter { frame, body, holder: None, shift: [0.0, 0.0], thread: false, notes })
            }
        }
    }

    /// The cutting body and the holder as polygons of offsets `[dr, dz]` from the programmed point, in the machine's
    /// `(r, z)` (the holder is empty where it is not described): what the 3D view draws at the tool's place.
    pub fn outlines(&self) -> (Vec<[f64; 2]>, Vec<[f64; 2]>) {
        let map = |poly: &[P]| -> Vec<[f64; 2]> {
            poly.iter().map(|v| [self.frame.s * (v[1] - self.shift[1]), self.frame.cz * (v[0] - self.shift[0])]).collect()
        };
        (map(&self.body), self.holder.as_deref().map(map).unwrap_or_default())
    }

    fn at(&self, r: f64, z: f64) -> P {
        let p = self.frame.to_plane(r, z);
        [p.x - self.shift[0], p.y - self.shift[1]]
    }
}

/// The insert as a polygon about the nose centre: the nose circle with the cutting edges tangent to it.
fn insert_body(w: &Wedge) -> Vec<P> {
    hull(w.outline_points())
}

/// The assumed holder about the nose centre (see the module's text).
fn holder_of(w: &Wedge, width: f64, length: f64) -> Vec<P> {
    // The holder's flat side lies where the trailing edge, as far as it is checked ([`REACH`]), ends: the insert stands out of the
    // shank by that much (a shank's side that began at the nose's lowest point would be run into by every nose that rolls round a corner).
    let trailing_end = |angle: f64, normal_y: f64| w.rho * normal_y + w.edge.min(REACH) * det::sin(angle);
    let low = match w.hand {
        _ if w.round => -w.rho,
        crate::turning::Hand::Right => trailing_end(w.hi, det::cos(w.hi)),
        crate::turning::Hand::Left => trailing_end(w.lo, -det::cos(w.lo)),
        crate::turning::Hand::Neutral => -w.rho,
    };
    let (y0, y1) = (low.max(-w.rho), low.max(-w.rho) + width);
    let face = |angle: f64, y: f64| {
        let s = det::sin(angle);
        if s.abs() < 1e-6 { 0.0 } else { y * det::cos(angle) / s }
    };
    match w.hand {
        crate::turning::Hand::Right => {
            let (f0, f1) = (face(w.lo, y0).max(-length), face(w.lo, y1).max(-length));
            hull(vec![[-length, y0], [f0, y0], [f1, y1], [-length, y1]])
        }
        crate::turning::Hand::Left => {
            let (f0, f1) = (face(w.hi, y0).min(length), face(w.hi, y1).min(length));
            hull(vec![[f0, y0], [length, y0], [length, y1], [f1, y1]])
        }
        crate::turning::Hand::Neutral => hull(vec![[-0.5 * width, y0], [0.5 * width, y0], [0.5 * width, y0 + length], [-0.5 * width, y0 + length]]),
    }
}

// ---------------------------------------------------------------------------------------------
// The material

/// A column's radii: sorted, disjoint intervals `(r_in, r_out)`.
type Column = Vec<(f64, f64)>;

/// What is left of one stretch of the stock: columns of equal radii in `[z0, z1]`.
#[derive(Clone, Debug, PartialEq)]
pub struct Run {
    pub z0: f64,
    pub z1: f64,
    /// `(r_in, r_out)` of the rings of material.
    pub rings: Vec<(f64, f64)>,
}

#[derive(Clone, Debug)]
struct Grid {
    z0: f64,
    dz: f64,
    cols: Vec<Column>,
}

impl Grid {
    fn new(stock: &Rect, cell: f64) -> Result<Grid> {
        if !stock.is_valid() {
            return invalid("the stock is not valid");
        }
        if !(cell.is_finite() && cell > 0.0) {
            return invalid("the cell must be above 0");
        }
        let n = ((stock.z1 - stock.z0) / cell).ceil();
        if !(n >= 1.0 && n <= MOST_COLUMNS as f64) {
            return invalid(format!("the stock is {:.0} cells long: at most {MOST_COLUMNS} (use a larger cell)", n.max(0.0)));
        }
        let n = n as usize;
        let dz = (stock.z1 - stock.z0) / n as f64;
        Ok(Grid { z0: stock.z0, dz, cols: vec![vec![(stock.r0, stock.r1)]; n] })
    }

    fn centre(&self, i: usize) -> f64 {
        self.z0 + (i as f64 + 0.5) * self.dz
    }

    /// The columns whose centres lie in `[za, zb]`.
    fn range(&self, za: f64, zb: f64) -> std::ops::Range<usize> {
        let n = self.cols.len() as f64;
        let a = ((za - self.z0) / self.dz - 0.5).ceil().clamp(0.0, n);
        let b = ((zb - self.z0) / self.dz - 0.5).floor().clamp(-1.0, n - 1.0) + 1.0;
        (a as usize)..(b.max(a) as usize)
    }

    fn volume(&self) -> f64 {
        self.cols.iter().map(|c| c.iter().map(|(a, b)| PI * (b * b - a * a)).sum::<f64>()).sum::<f64>() * self.dz
    }

    fn cut(&mut self, i: usize, lo: f64, hi: f64) {
        let Some(col) = self.cols.get_mut(i) else { return };
        if !(hi > lo) || col.iter().all(|&(a, b)| hi <= a || lo >= b) {
            return;
        }
        let mut out = Column::with_capacity(col.len() + 1);
        for &(a, b) in col.iter() {
            if hi <= a || lo >= b {
                out.push((a, b));
                continue;
            }
            if lo > a + 1e-9 {
                out.push((a, lo));
            }
            if hi < b - 1e-9 {
                out.push((hi, b));
            }
        }
        *col = out;
    }
}

/// The interval of radii of the plane's `y`-range `(lo, hi)`, on the radii `>= 0`.
fn radii(frame: &Frame, lo: f64, hi: f64) -> Option<(f64, f64)> {
    let (a, b) = if frame.s > 0.0 { (lo, hi) } else { (-hi, -lo) };
    (b > 0.0 && b > a).then_some((a.max(0.0), b))
}

// ---------------------------------------------------------------------------------------------
// Collisions

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CollisionKind {
    /// The cutter's body in a rapid move stands in material.
    RapidInMaterial,
    /// The holder stands in material.
    HolderInMaterial,
    /// The cutter's body is in a locked zone of the workholding.
    ToolInZone(ZoneRole),
    /// The holder is in a locked zone of the workholding.
    HolderInZone(ZoneRole),
}

impl CollisionKind {
    /// The name in the command's reply.
    pub fn name(self) -> &'static str {
        match self {
            CollisionKind::RapidInMaterial => "rapid_in_material",
            CollisionKind::HolderInMaterial => "holder_in_material",
            CollisionKind::ToolInZone(ZoneRole::Grip) => "tool_in_grip",
            CollisionKind::ToolInZone(ZoneRole::Jaws) => "tool_in_jaws",
            CollisionKind::ToolInZone(ZoneRole::Body) => "tool_in_chuck_body",
            CollisionKind::HolderInZone(ZoneRole::Grip) => "holder_in_grip",
            CollisionKind::HolderInZone(ZoneRole::Jaws) => "holder_in_jaws",
            CollisionKind::HolderInZone(ZoneRole::Body) => "holder_in_chuck_body",
        }
    }

    fn code(self) -> u8 {
        match self {
            CollisionKind::RapidInMaterial => 0,
            CollisionKind::HolderInMaterial => 1,
            CollisionKind::ToolInZone(r) => 2 + role_code(r),
            CollisionKind::HolderInZone(r) => 5 + role_code(r),
        }
    }
}

fn role_code(r: ZoneRole) -> u8 {
    match r {
        ZoneRole::Grip => 0,
        ZoneRole::Jaws => 1,
        ZoneRole::Body => 2,
    }
}

/// A collision: where the programmed point was, in which operation and move.
#[derive(Clone, Debug, PartialEq)]
pub struct Collision {
    /// The operation (the index the caller gave to [`Lathe::run`]).
    pub op: usize,
    /// The move of the operation's path (0-based).
    pub mv: usize,
    pub kind: CollisionKind,
    /// Whether the move was a rapid.
    pub rapid: bool,
    /// The programmed point `(r, z)`.
    pub at: [f64; 2],
    /// How deep (mm).
    pub depth: f64,
}

/// What one operation did.
#[derive(Clone, Debug, PartialEq)]
pub struct OpOutcome {
    pub removed: f64,
    pub collisions: usize,
    /// Moves that are not simulated (a dwell has no motion; counted only for the ones that are skipped for want of a start).
    pub skipped: usize,
}

// ---------------------------------------------------------------------------------------------
// The lathe

/// The stock being turned.
#[derive(Clone, Debug)]
pub struct Lathe {
    grid: Grid,
    zones: Vec<Zone>,
    opts: Options,
    collisions: Vec<Collision>,
    truncated: bool,
    /// The stretches of Z where a thread was cut (the contour there is the nominal cylinder).
    threaded: Vec<(f64, f64)>,
    initial: f64,
}

impl Lathe {
    /// The untouched stock with the workholding's `zones` locked.
    ///
    /// # Errors
    /// A stock that is not valid, a cell that is not above 0, too many columns.
    pub fn new(stock: &Rect, zones: Vec<Zone>, opts: Options) -> Result<Lathe> {
        if !(opts.tolerance.is_finite() && opts.tolerance >= 0.0 && opts.tolerance < 10.0) {
            return invalid("the tolerance must be 0 to 10 mm");
        }
        let grid = Grid::new(stock, opts.cell)?;
        let initial = grid.volume();
        Ok(Lathe { grid, zones, opts, collisions: Vec::new(), truncated: false, threaded: Vec::new(), initial })
    }

    /// The material's volume now (mm^3).
    pub fn volume(&self) -> f64 {
        self.grid.volume()
    }

    /// The volume of the stock before any cut (mm^3).
    pub fn initial_volume(&self) -> f64 {
        self.initial
    }

    /// The width of a column (mm), as fitted.
    pub fn cell(&self) -> f64 {
        self.grid.dz
    }

    /// The collisions found so far, and whether more were left out.
    pub fn collisions(&self) -> (&[Collision], bool) {
        (&self.collisions, self.truncated)
    }

    /// The stretches of Z where a thread was cut.
    pub fn threaded(&self) -> &[(f64, f64)] {
        &self.threaded
    }

    /// The stock now as runs of equal columns. `tol` is how much the radii of columns in one run may differ (mm);
    /// it is raised until there are at most `most` runs.
    pub fn runs(&self, tol: f64, most: usize) -> Vec<Run> {
        let mut tol = tol.max(0.0);
        loop {
            let runs = self.runs_with(tol);
            if runs.len() <= most.max(1) || tol > 1.0e3 {
                return runs;
            }
            tol = if tol < 1e-3 { 1e-3 } else { tol * 2.0 };
        }
    }

    fn runs_with(&self, tol: f64) -> Vec<Run> {
        let mut out: Vec<Run> = Vec::new();
        let mut first: Option<&Column> = None;
        for (i, col) in self.grid.cols.iter().enumerate() {
            let (z0, z1) = (self.grid.z0 + i as f64 * self.grid.dz, self.grid.z0 + (i + 1) as f64 * self.grid.dz);
            let joins =
                first.is_some_and(|f| f.len() == col.len() && f.iter().zip(col).all(|(a, b)| (a.0 - b.0).abs() <= tol && (a.1 - b.1).abs() <= tol));
            match (joins, out.last_mut()) {
                (true, Some(run)) => run.z1 = z1,
                _ => {
                    first = Some(col);
                    out.push(Run { z0, z1, rings: col.clone() });
                }
            }
        }
        out
    }

    /// Cuts the whole of `path` with `cutter`; `op` names the operation in the collisions found.
    pub fn run(&mut self, op: usize, cutter: &Cutter, path: &Toolpath) -> OpOutcome {
        let before = self.volume();
        let n0 = self.collisions.len();
        let mut seen: BTreeSet<(usize, u8)> = BTreeSet::new();
        let mut at: Option<Vec2> = None; // (r, z) of the programmed point
        let mut skipped = 0;
        let mut threaded: Option<(f64, f64)> = None;
        let ds = self.grid.dz.max(1e-3);
        let stride = ((CHECK_EVERY / ds).floor() as usize).max(1);
        for (mv, m) in path.moves.iter().enumerate() {
            let target = m.target();
            let Some(to) = target else { continue };
            let from = at;
            at = Some(Vec2::new(to.x, to.z));
            let Some(a) = from else {
                // The first position of an operation: the tool is there, nothing is cut or checked on the way.
                self.sample(op, mv, cutter, to.x, to.z, false, true, &mut seen);
                skipped += 1;
                continue;
            };
            let rapid = matches!(m, Move::Rapid { .. });
            let points: Vec<(f64, f64)> = match *m {
                Move::Arc { .. } => {
                    skipped += 1;
                    vec![(to.x, to.z)]
                }
                Move::ArcXz { center, ccw, .. } => {
                    let (a3, c) = (cad_values::Vec3::new(a.x, 0.0, a.y), center);
                    let sweep = arc_sweep_xz(a3, to, c, ccw);
                    let u = Vec2::new(a.x, a.y) - c;
                    let rad = u.len();
                    let k = ((rad * sweep.abs() / ds).ceil() as usize).clamp(1, 200_000);
                    (1..=k)
                        .map(|i| {
                            let p = c + Vec2::from_angle(u.angle() + sweep * i as f64 / k as f64) * rad;
                            (p.x, p.y)
                        })
                        .collect()
                }
                _ => {
                    let len = det::sqrt((to.x - a.x) * (to.x - a.x) + (to.z - a.y) * (to.z - a.y));
                    let step = if rapid { ds.max(0.25) } else { ds };
                    let k = ((len / step).ceil() as usize).clamp(1, 400_000);
                    (1..=k).map(|i| (a.x + (to.x - a.x) * i as f64 / k as f64, a.y + (to.z - a.y) * i as f64 / k as f64)).collect()
                }
            };
            if let Move::Thread { lead, .. } = *m {
                self.stamp(cutter, (a.x, a.y), (to.x, to.z), lead);
                let (z0, z1) = (a.y.min(to.z), a.y.max(to.z));
                threaded = Some(threaded.map_or((z0, z1), |(p, q)| (p.min(z0), q.max(z1))));
            }
            let cuts = !rapid && !matches!(m, Move::Thread { .. });
            let last = points.len().saturating_sub(1);
            let mut prev = (a.x, a.y);
            for (i, &(r, z)) in points.iter().enumerate() {
                if cuts {
                    self.cut_sweep(cutter, prev, (r, z));
                }
                self.sample(op, mv, cutter, r, z, rapid, i % stride == 0 || i == last, &mut seen);
                prev = (r, z);
            }
        }
        if let (Some((z0, z1)), true) = (threaded, cutter.thread) {
            let pad = cutter.body.iter().map(|p| p[0].abs()).fold(0.0, f64::max);
            self.threaded.push((z0 - pad, z1 + pad));
        }
        OpOutcome { removed: before - self.volume(), collisions: self.collisions.len() - n0, skipped }
    }

    /// Cuts with the body at the programmed point `(r, z)`.
    fn cut_body(&mut self, cutter: &Cutter, r: f64, z: f64) {
        let poly = shifted(&cutter.body, cutter.at(r, z));
        self.cut_poly(&cutter.frame, &poly);
    }

    /// Cuts with what the body sweeps from the programmed point `a` to `b` (the hull of the two placements).
    fn cut_sweep(&mut self, cutter: &Cutter, a: (f64, f64), b: (f64, f64)) {
        let mut pts = shifted(&cutter.body, cutter.at(a.0, a.1));
        pts.extend(shifted(&cutter.body, cutter.at(b.0, b.1)));
        let poly = hull(pts);
        self.cut_poly(&cutter.frame, &poly);
    }

    fn cut_poly(&mut self, frame: &Frame, poly: &[P]) {
        let (xa, xb) = x_range(poly);
        let cz = frame.cz;
        let (za, zb) = if cz > 0.0 { (xa, xb) } else { (-xb, -xa) };
        for i in self.grid.range(za, zb) {
            let x = cz * self.grid.centre(i);
            if let Some((lo, hi)) = span(poly, x)
                && let Some((a, b)) = radii(frame, lo, hi)
            {
                self.grid.cut(i, a, b);
            }
        }
    }

    /// The thread: the body stamped at every `lead` from `a` to `to`, the radius along the line.
    fn stamp(&mut self, cutter: &Cutter, a: (f64, f64), to: (f64, f64), lead: f64) {
        let dz = to.1 - a.1;
        if !(lead.is_finite() && lead > 1e-6) || dz.abs() < 1e-9 {
            self.cut_body(cutter, to.0, to.1);
            return;
        }
        let k = ((dz.abs() / lead).floor() as usize).min(100_000);
        for i in 0..=k {
            let z = a.1 + dz.signum() * lead * i as f64;
            let t = ((z - a.1) / dz).clamp(0.0, 1.0);
            self.cut_body(cutter, a.0 + (to.0 - a.0) * t, z);
        }
    }

    /// Checks the cutter at `(r, z)`; true when something was reported.
    #[allow(clippy::too_many_arguments)]
    fn sample(&mut self, op: usize, mv: usize, cutter: &Cutter, r: f64, z: f64, rapid: bool, check: bool, seen: &mut BTreeSet<(usize, u8)>) -> bool {
        if !check {
            return false;
        }
        let pos = cutter.at(r, z);
        let tol = self.opts.tolerance;
        let mut found: Vec<(CollisionKind, f64)> = Vec::new();
        if rapid
            && let Some(d) = self.depth_in_material(cutter, &cutter.body, None, pos)
            && d > tol
        {
            found.push((CollisionKind::RapidInMaterial, d));
        }
        if let Some(h) = &cutter.holder
            && let Some(d) = self.depth_in_material(cutter, h, Some(&cutter.body), pos)
            && d > tol
        {
            found.push((CollisionKind::HolderInMaterial, d));
        }
        for zone in &self.zones {
            let rect = plane_rect(&cutter.frame, zone);
            let body = penetration(&shifted(&cutter.body, pos), rect);
            if body > tol {
                found.push((CollisionKind::ToolInZone(zone.role), body));
            }
            if let Some(h) = &cutter.holder {
                let d = penetration(&shifted(h, pos), rect);
                if d > tol {
                    found.push((CollisionKind::HolderInZone(zone.role), d));
                }
            }
        }
        let mut any = false;
        for (kind, depth) in found {
            if !seen.insert((mv, kind.code())) {
                continue;
            }
            any = true;
            if self.collisions.len() >= MOST_COLLISIONS {
                self.truncated = true;
                continue;
            }
            self.collisions.push(Collision { op, mv, kind, rapid, at: [r, z], depth });
        }
        any
    }

    /// The deepest the polygon `poly` (placed at `pos`) stands in material, over whole columns. With `except`,
    /// the part of the polygon above that body does not count what lies below it (the holder sits above the insert).
    fn depth_in_material(&self, cutter: &Cutter, poly: &[P], except: Option<&[P]>, pos: P) -> Option<f64> {
        let (xa, xb) = x_range(poly);
        let cz = cutter.frame.cz;
        let (za, zb) = if cz > 0.0 { (pos[0] + xa, pos[0] + xb) } else { (-(pos[0] + xb), -(pos[0] + xa)) };
        let half = 0.5 * self.grid.dz;
        let mut deepest: Option<f64> = None;
        for i in self.grid.range(za + half, zb - half) {
            let z = self.grid.centre(i);
            let (x0, x1) = (cz * (z - half) - pos[0], cz * (z + half) - pos[0]);
            let Some((mut lo, hi)) = span_over(poly, x0.min(x1), x0.max(x1)) else { continue };
            if let Some(body) = except
                && let Some((_, top)) = span(body, cz * z - pos[0])
            {
                lo = lo.max(top);
            }
            let Some((a, b)) = radii(&cutter.frame, lo + pos[1], hi + pos[1]) else { continue };
            for &(ri, ro) in &self.grid.cols[i] {
                let d = b.min(ro) - a.max(ri);
                if d > 0.0 {
                    deepest = Some(deepest.map_or(d, |x| x.max(d)));
                }
            }
        }
        deepest
    }
}

/// A zone of the workholding in the plane as `[x0, x1, y0, y1]`.
fn plane_rect(frame: &Frame, zone: &Zone) -> [f64; 4] {
    let (a, b) = (frame.to_plane(zone.rect.r0, zone.rect.z0), frame.to_plane(zone.rect.r1, zone.rect.z1));
    [a.x.min(b.x), a.x.max(b.x), a.y.min(b.y), a.y.max(b.y)]
}

// ---------------------------------------------------------------------------------------------
// The finished contour

/// The part's contour in `(r, z)` as short segments, for distances and for the part's radii at a Z.
#[derive(Clone, Debug)]
pub struct Contour {
    segs: Vec<[P; 2]>,
    z0: f64,
    bin: f64,
    bins: Vec<Vec<u32>>,
}

impl Contour {
    /// The contour of `loops` (arcs cut into pieces of at most 0.05 mm of sag). `None` for no loops.
    pub fn new(loops: &[Vec<ProfileSeg>]) -> Option<Contour> {
        let mut segs: Vec<[P; 2]> = Vec::new();
        for s in loops.iter().flatten() {
            match (s.kind, s.centre, s.radius, s.sweep) {
                (Kind::Arc, Some(c), Some(rad), Some(sweep)) if rad > 1e-9 && sweep.is_finite() => {
                    let a0 = det::atan2(s.from[1] - c[1], s.from[0] - c[0]);
                    let k = ((sweep.abs() * rad / 0.1).ceil() as usize).clamp(2, 4000);
                    let pt = |i: usize| {
                        let a = a0 + sweep * i as f64 / k as f64;
                        [c[0] + rad * det::cos(a), c[1] + rad * det::sin(a)]
                    };
                    let mut prev = s.from;
                    for i in 1..=k {
                        let p = if i == k { s.to } else { pt(i) };
                        segs.push([prev, p]);
                        prev = p;
                    }
                }
                _ => segs.push([s.from, s.to]),
            }
        }
        segs.retain(|s| s.iter().flatten().all(|v| v.is_finite()));
        if segs.is_empty() {
            return None;
        }
        let (z0, z1) = segs.iter().flatten().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p[1]), a.1.max(p[1])));
        let bin = ((z1 - z0) / 2000.0).max(0.5);
        let nb = ((z1 - z0) / bin).floor() as usize + 1;
        let mut bins = vec![Vec::new(); nb];
        for (k, s) in segs.iter().enumerate() {
            let (a, b) = (s[0][1].min(s[1][1]), s[0][1].max(s[1][1]));
            let (i0, i1) = (((a - z0) / bin).floor().max(0.0) as usize, (((b - z0) / bin).floor().max(0.0) as usize).min(nb - 1));
            for bucket in bins.iter_mut().take(i1 + 1).skip(i0) {
                bucket.push(k as u32);
            }
        }
        Some(Contour { segs, z0, bin, bins })
    }

    fn bin_of(&self, z: f64) -> usize {
        (((z - self.z0) / self.bin).floor().max(0.0) as usize).min(self.bins.len() - 1)
    }

    /// The radii of the part's material at `z`: crossings of the contour with the line, paired off.
    pub fn intervals_at(&self, z: f64) -> Vec<(f64, f64)> {
        let mut cross: Vec<f64> = Vec::new();
        if z >= self.z0 - 1e-9 && z <= self.z0 + self.bin * self.bins.len() as f64 {
            for &k in &self.bins[self.bin_of(z)] {
                let [a, b] = self.segs[k as usize];
                if (a[1] > z) != (b[1] > z) {
                    cross.push(a[0] + (z - a[1]) / (b[1] - a[1]) * (b[0] - a[0]));
                }
            }
        }
        cross.sort_by(f64::total_cmp);
        (0..cross.len() / 2).map(|i| (cross[2 * i], cross[2 * i + 1])).collect()
    }

    fn inside(&self, r: f64, z: f64) -> bool {
        self.intervals_at(z).iter().any(|&(a, b)| r > a && r < b) || self.intervals_at(z + 1e-9).iter().any(|&(a, b)| r > a && r < b)
    }

    /// The signed distance of `(r, z)` from the contour: positive outside the part, negative inside.
    pub fn signed(&self, r: f64, z: f64) -> f64 {
        let dist = |s: &[P; 2]| {
            let (dx, dy) = (s[1][0] - s[0][0], s[1][1] - s[0][1]);
            let l2 = dx * dx + dy * dy;
            let t = if l2 > 0.0 { (((r - s[0][0]) * dx + (z - s[0][1]) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
            let (ex, ey) = (s[0][0] + t * dx - r, s[0][1] + t * dy - z);
            det::sqrt(ex * ex + ey * ey)
        };
        let mut best = f64::INFINITY;
        let mut w = 2.0 * self.bin;
        for _ in 0..6 {
            let (i0, i1) = (self.bin_of(z - w), self.bin_of(z + w));
            for bucket in &self.bins[i0..=i1] {
                for &k in bucket {
                    best = best.min(dist(&self.segs[k as usize]));
                }
            }
            if best <= w {
                break;
            }
            w *= 4.0;
        }
        if !best.is_finite() || best > w {
            best = self.segs.iter().map(dist).fold(f64::INFINITY, f64::min);
        }
        if self.inside(r, z) { -best } else { best }
    }

    /// The part's lowest and highest Z.
    pub fn z_range(&self) -> (f64, f64) {
        self.segs.iter().flatten().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p[1]), a.1.max(p[1])))
    }
}

/// What the comparison with the contour is asked for.
#[derive(Clone, Debug, PartialEq)]
pub struct Compare {
    /// The material the finishing is meant to leave on the contour (mm): rest up to this is no deviation.
    pub allowance: f64,
    /// How far from the allowance (rest) or the contour (overcut) a deviation is reported (mm); not below the cell.
    pub tolerance: f64,
    /// The Z range that is compared (the part's, less the locked zones).
    pub z_range: (f64, f64),
    /// Stretches of Z that are left out (the locked zones, threads).
    pub skip: Vec<(f64, f64)>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Deviating {
    /// More material than the contour and the allowance.
    Rest,
    /// Less material than the contour: the contour is cut into.
    Overcut,
}

/// A stretch of Z where the material deviates from the contour.
#[derive(Clone, Debug, PartialEq)]
pub struct Region {
    pub kind: Deviating,
    pub z_from: f64,
    pub z_to: f64,
    /// The largest distance from the contour in the region (mm, positive).
    pub max: f64,
    /// Where `(r, z)`.
    pub at: [f64; 2],
}

/// The comparison of the material with the finished contour.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Deviation {
    /// The largest distance of the material's surface outside the contour, and inside it (mm; 0: none).
    pub max_rest: f64,
    pub max_overcut: f64,
    pub rest_at: Option<[f64; 2]>,
    pub overcut_at: Option<[f64; 2]>,
    /// The volume of the material outside the contour, and of the contour's material that is gone (mm^3), over the compared columns.
    pub rest_volume: f64,
    pub overcut_volume: f64,
    pub regions: Vec<Region>,
    pub regions_truncated: bool,
}

const MOST_REGIONS: usize = 60;

fn minus(a: &[(f64, f64)], b: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for &(lo, hi) in a {
        let mut pieces = vec![(lo, hi)];
        for &(c, d) in b {
            let mut next = Vec::new();
            for (p, q) in pieces {
                if d <= p || c >= q {
                    next.push((p, q));
                    continue;
                }
                if c > p {
                    next.push((p, c));
                }
                if d < q {
                    next.push((d, q));
                }
            }
            pieces = next;
        }
        out.extend(pieces);
    }
    out
}

impl Lathe {
    /// Compares the material with the finished contour.
    pub fn deviation(&self, contour: &Contour, cmp: &Compare) -> Deviation {
        let g = &self.grid;
        let tol = cmp.tolerance.max(g.dz);
        let skipped = |z: f64| cmp.skip.iter().any(|&(a, b)| z >= a - 1e-9 && z <= b + 1e-9);
        let counted = |z: f64| z >= cmp.z_range.0 - 1e-9 && z <= cmp.z_range.1 + 1e-9 && !skipped(z);
        let mut dev = Deviation::default();
        // (z, r, signed distance) of the samples that are beyond the tolerance.
        let mut flagged: Vec<(f64, f64, f64, Deviating)> = Vec::new();
        let mut take = |dev: &mut Deviation, z: f64, r: f64, d: f64| {
            if d > 0.0 && d > dev.max_rest {
                dev.max_rest = d;
                dev.rest_at = Some([r, z]);
            }
            if d < 0.0 && -d > dev.max_overcut {
                dev.max_overcut = -d;
                dev.overcut_at = Some([r, z]);
            }
            if d > cmp.allowance + tol {
                flagged.push((z, r, d, Deviating::Rest));
            } else if -d > tol {
                flagged.push((z, r, -d, Deviating::Overcut));
            }
        };
        let step = g.dz.max(0.05);
        for (i, col) in g.cols.iter().enumerate() {
            let zc = g.centre(i);
            let part = contour.intervals_at(zc);
            if counted(zc) {
                let rest = minus(col, &part);
                let gone = minus(&part, col);
                dev.rest_volume += rest.iter().map(|(a, b)| PI * (b * b - a * a)).sum::<f64>() * g.dz;
                dev.overcut_volume += gone.iter().map(|(a, b)| PI * (b * b - a * a)).sum::<f64>() * g.dz;
            }
            // The surface: the radii of the rings at the column's centre, and the walls to the next column.
            for &(a, b) in col {
                for r in [a, b] {
                    if r > 1e-9 && counted(zc) {
                        take(&mut dev, zc, r, contour.signed(r, zc));
                    }
                }
            }
            let next: &[(f64, f64)] = g.cols.get(i + 1).map_or(&[], |c| c.as_slice());
            let prev: &[(f64, f64)] = if i == 0 { &[] } else { g.cols.get(i - 1).map_or(&[], |c| c.as_slice()) };
            let edge = g.z0 + (i + 1) as f64 * g.dz;
            let mut walls: Vec<(f64, f64, f64)> = minus(col, next).into_iter().map(|(a, b)| (edge, a, b)).collect();
            walls.extend(minus(next, col).into_iter().map(|(a, b)| (edge, a, b)));
            if i == 0 {
                walls.extend(minus(col, prev).into_iter().map(|(a, b)| (g.z0, a, b)));
            }
            for (z, a, b) in walls {
                if !counted(z) {
                    continue;
                }
                let k = (((b - a) / step).ceil() as usize).clamp(1, 400);
                for j in 0..=k {
                    let r = a + (b - a) * j as f64 / k as f64;
                    take(&mut dev, z, r, contour.signed(r, z));
                }
            }
        }
        flagged.sort_by(|a, b| a.0.total_cmp(&b.0));
        for kind in [Deviating::Rest, Deviating::Overcut] {
            let mut cluster: Option<Region> = None;
            for &(z, r, d, k) in flagged.iter().filter(|f| f.3 == kind) {
                match &mut cluster {
                    Some(c) if z - c.z_to <= 4.0 * g.dz.max(0.25) => {
                        c.z_to = z;
                        if d > c.max {
                            c.max = d;
                            c.at = [r, z];
                        }
                    }
                    _ => {
                        if let Some(c) = cluster.take() {
                            push_region(&mut dev, c);
                        }
                        cluster = Some(Region { kind: k, z_from: z, z_to: z, max: d, at: [r, z] });
                    }
                }
            }
            if let Some(c) = cluster {
                push_region(&mut dev, c);
            }
        }
        dev.regions.sort_by(|a, b| a.z_from.total_cmp(&b.z_from));
        dev
    }
}

fn push_region(dev: &mut Deviation, c: Region) {
    if dev.regions.len() < MOST_REGIONS {
        dev.regions.push(c);
    } else {
        dev.regions_truncated = true;
    }
}

#[cfg(test)]
#[path = "turn_simulate_tests.rs"]
mod tests;
