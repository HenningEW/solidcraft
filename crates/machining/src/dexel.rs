//! Material removal by dexels: the stock minus the volume the cutter sweeps, discretized.
//!
//! The stock is a grid of vertical columns (local +Z). Each column holds a sorted list of
//! disjoint material intervals, so undercuts (a T-slot cutter leaving a ceiling, a dovetail)
//! are represented exactly where a one-height-per-cell field cannot. The cutter is a solid of
//! revolution about the local Z axis ([`ToolShape`]); cutting subtracts its swept occupancy
//! from every column it touches.
//!
//! Everything works in a *local* frame: the column direction is local +Z and nothing here
//! knows the machine axes. A caller that simulates a setup in another orientation (or, later,
//! turning about a rotation axis) transforms its points into this frame first.
//!
//! A tilted cutter (3+2 operations, [`Dexels::apply_path_axis`]) keeps the columns vertical and
//! gives the cutter any axis: for each column the z intervals of every conical band of the cutter
//! are solved analytically (a quadratic in z, see `Tilt::column`) and subtracted, pose by pose
//! along the path. The upright case keeps its own tabulated code, unchanged.
//!
//! The math is CAM-local on purpose (a discretized sweep, no B-rep decision); the exact
//! geometry stays in solidcore.
//!
//! Memory: every column is its own `Vec` of intervals, so a grid of [`MAX_COLUMNS`] (4 million)
//! columns takes roughly 200 to 300 MB; that is not small, keep the grid as coarse as the part allows.
//!
//! Precision: z values are `f32` relative to the grid's lowest z. The resolution is below 1e-5 mm
//! for stock up to 100 mm tall (about 1e-4 mm at 1 m), far under any cell size. Volumes are
//! summed in `f64`.
//!
//! Accuracy of a sweep: the cutter's radius is looked up in a table with a step of 1/32 of a
//! cell, and the path is sampled every half cell (plus the closest approach to each column).
//! A column is cut when its center lies inside the swept tool, so the surface follows the true
//! envelope within about half a cell horizontally and far less vertically.

#[cfg(test)]
use std::f64::consts::TAU;
use std::f64::consts::{FRAC_PI_2, PI};
use std::ops::Range;

use cad_geom::det;

use crate::path::{Move, Toolpath, arc_sweep};
use crate::tool::{Tool, ToolKind};

/// Most columns a grid may have.
pub const MAX_COLUMNS: usize = 4_000_000;
/// Most collisions a report lists (the rest are counted).
pub const MAX_LISTED_COLLISIONS: usize = 50;
/// Coordinates beyond this (mm) are treated as hostile input and skipped.
const MAX_COORD: f64 = 1.0e9;
/// A rapid only collides when the tool overlaps material by more than this (mm), so that a
/// tool that stops at the stock's top face or runs along a wall is not a crash.
const COLLISION_TOLERANCE: f64 = 1.0e-3;
/// Most bands in a tool shape.
const MAX_BANDS: usize = 4096;
/// Most samples along one column's chord of one segment.
const MAX_SAMPLES: usize = 4096;
/// Most chords one arc is split into.
const MAX_ARC_CHORDS: usize = 100_000;
/// Slivers of material shorter than this (mm) are dropped.
const MIN_SLIVER: f64 = 1.0e-6;

type Iv = (f32, f32);

/// Why a dexel grid or a tool shape could not be made.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum DexelError {
    /// A number was not finite or out of range.
    #[error("invalid value: {0}")]
    Invalid(String),
    /// The grid would have more than [`MAX_COLUMNS`] columns.
    #[error("the grid would have {0} columns; the most is {MAX_COLUMNS}")]
    TooLarge(f64),
}

fn invalid<T>(why: impl Into<String>) -> Result<T, DexelError> {
    Err(DexelError::Invalid(why.into()))
}

// ---------------------------------------------------------------------------------------------
// The cutter
// ---------------------------------------------------------------------------------------------

/// One conical band of a cutter: the radius runs linearly from `r0` at height `z0` to `r1` at
/// `z1` (a cylinder has `r0 == r1`). Heights are measured from the tool tip along its axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Band {
    /// Radius at the lower edge (mm).
    pub r0: f64,
    /// Height of the lower edge above the tip (mm).
    pub z0: f64,
    /// Radius at the upper edge (mm).
    pub r1: f64,
    /// Height of the upper edge above the tip (mm).
    pub z1: f64,
}

/// A cutter as a solid of revolution about the local Z axis, tip at z = 0, built from bands
/// stacked upward. Flutes, neck and shank are all part of the shape. Rapids check the whole
/// shape against the material. At feed only the part up to [`ToolShape::cutting_height`] (the
/// flutes) removes material; when the neck or shank above it touches material at feed, that is
/// reported as a feed collision of the shank and removes nothing.
#[derive(Clone, Debug, PartialEq)]
pub struct ToolShape {
    bands: Vec<Band>,
    rmax: f64,
    height: f64,
    /// Height up to which the bands cut (the flutes); above it neck and shank.
    cutting: f64,
}

impl ToolShape {
    /// A shape from bands ordered upward (each starts at or above the previous one's top).
    /// Bands of zero height are steps in the radius and are allowed.
    pub fn new(bands: Vec<Band>) -> Result<ToolShape, DexelError> {
        if bands.is_empty() || bands.len() > MAX_BANDS {
            return invalid(format!("a tool shape has 1 to {MAX_BANDS} bands"));
        }
        let mut top = 0.0_f64;
        let mut rmax = 0.0_f64;
        for b in &bands {
            let ok = [b.r0, b.z0, b.r1, b.z1].iter().all(|v| v.is_finite() && v.abs() <= MAX_COORD);
            if !ok || b.r0 < 0.0 || b.r1 < 0.0 || b.z0 < -1e-9 || b.z1 < b.z0 || b.z0 < top - 1e-9 {
                return invalid("tool bands must be finite, non-negative and ordered upward");
            }
            top = b.z1;
            rmax = rmax.max(b.r0).max(b.r1);
        }
        if !(rmax > 0.0) || !(top > 0.0) {
            return invalid("a tool shape needs a positive radius and height");
        }
        Ok(ToolShape { bands, rmax, height: top, cutting: top })
    }

    /// A shape from a profile polyline `(radius, height)` going upward from the tip. Two points
    /// at the same height make a step.
    pub fn from_profile(points: &[(f64, f64)]) -> Result<ToolShape, DexelError> {
        let bands = points.windows(2).map(|w| Band { r0: w[0].0, z0: w[0].1, r1: w[1].0, z1: w[1].1 }).collect();
        ToolShape::new(bands)
    }

    /// A T-slot cutter: a head cylinder of `head_diameter` and `head_height` at the tip, a
    /// neck of `neck_diameter` above it up to `total_length`.
    pub fn t_slot(head_diameter: f64, head_height: f64, neck_diameter: f64, total_length: f64) -> Result<ToolShape, DexelError> {
        let (rh, rn) = (head_diameter * 0.5, neck_diameter * 0.5);
        if !(head_height > 0.0) || !(total_length > head_height) || !(rn > 0.0) {
            return invalid("a T-slot cutter needs head height > 0, neck > 0 and total length above the head");
        }
        ToolShape::from_profile(&[(rh, 0.0), (rh, head_height), (rn, head_height), (rn, total_length)])
    }

    /// The shape of a library tool. Above the flutes the neck (when it has a neck diameter and
    /// length) and the shank (its shank diameter, else the cutting diameter) follow up to the
    /// overall length; without an overall length the tool ends with its flutes.
    pub fn of(tool: &Tool) -> Result<ToolShape, DexelError> {
        let r = tool.radius();
        if !(r > 0.0) || !r.is_finite() || !(tool.flute_length > 0.0) || !tool.flute_length.is_finite() {
            return invalid("the tool needs a positive diameter and flute length");
        }
        let mut pts: Vec<(f64, f64)> = Vec::new();
        let mut flutes_top = tool.flute_length;
        match tool.kind {
            ToolKind::FlatEndmill | ToolKind::FaceMill | ToolKind::Tap | ToolKind::ThreadMill => {
                pts.extend([(r, 0.0), (r, flutes_top)]);
            }
            ToolKind::BallEndmill | ToolKind::Probe => {
                flutes_top = flutes_top.max(r);
                corner_arc(&mut pts, 0.0, r);
                pts.push((r, flutes_top));
            }
            ToolKind::BullEndmill => {
                let cr = tool.corner_radius.unwrap_or(0.0).clamp(0.0, r);
                flutes_top = flutes_top.max(cr);
                corner_arc(&mut pts, r - cr, cr);
                pts.push((r, flutes_top));
            }
            ToolKind::ChamferMill => {
                let flat = (tool.tip_diameter.unwrap_or(0.0) * 0.5).clamp(0.0, r * 0.999);
                let half = (tool.tip_angle.unwrap_or(90.0).clamp(1.0, 179.0) * 0.5).to_radians();
                let cone = (r - flat) / det::tan(half);
                flutes_top = flutes_top.max(cone);
                pts.extend([(flat, 0.0), (r, cone), (r, flutes_top)]);
            }
            ToolKind::Drill | ToolKind::SpotDrill => {
                let default = if tool.kind == ToolKind::Drill { 118.0 } else { 90.0 };
                let half = (tool.tip_angle.unwrap_or(default).clamp(1.0, 179.0) * 0.5).to_radians();
                let cone = r / det::tan(half);
                flutes_top = flutes_top.max(cone);
                pts.extend([(0.0, 0.0), (r, cone), (r, flutes_top)]);
            }
            ToolKind::TurningTool | ToolKind::GroovingTool | ToolKind::PartingTool | ToolKind::ThreadTurningTool => {
                return invalid("a turning tool has no milling shape: the simulation of turning works on the part's profile");
            }
        }
        let total = tool.overall_length.unwrap_or(flutes_top);
        if total > flutes_top + 1e-9 {
            // A touch probe's stylus is 1 mm thinner than its ball, whatever the shank diameter says.
            let shank = if tool.kind == ToolKind::Probe { (tool.diameter - 1.0).max(0.1) * 0.5 } else { tool.shank_diameter.map_or(r, |d| d * 0.5) };
            let mut at = flutes_top;
            if let (Some(nd), Some(nl)) = (tool.neck_diameter, tool.neck_length)
                && nl > at
            {
                let top = nl.min(total);
                pts.extend([(nd * 0.5, at), (nd * 0.5, top)]);
                at = top;
            }
            if total > at + 1e-9 {
                pts.extend([(shank, at), (shank, total)]);
            }
        }
        let mut shape = ToolShape::from_profile(&pts)?;
        shape.cutting = flutes_top.min(shape.height);
        Ok(shape)
    }

    /// The height up to which the shape cuts (the flutes of a library tool; the whole height for
    /// shapes built from bands or a profile). Above it are neck and shank.
    pub fn cutting_height(&self) -> f64 {
        self.cutting
    }

    /// The parts of the shape that cut and that do not (neck and shank), each `None` when empty.
    fn split(&self) -> (Option<ToolShape>, Option<ToolShape>) {
        if self.cutting >= self.height - 1e-9 {
            return (None, None);
        }
        let (low, high): (Vec<Band>, Vec<Band>) = self.bands.iter().copied().partition(|b| b.z1 <= self.cutting + 1e-9);
        let part = |bands: Vec<Band>| ToolShape::new(bands).ok();
        (part(low), part(high))
    }

    /// The bands, upward from the tip.
    pub fn bands(&self) -> &[Band] {
        &self.bands
    }

    /// The largest radius (mm).
    pub fn max_radius(&self) -> f64 {
        self.rmax
    }

    /// The height of the whole shape above the tip (mm).
    pub fn height(&self) -> f64 {
        self.height
    }
}

/// Points of a quarter circle of radius `cr` (center at radius `cx`, height `cr`) from the tip
/// side up to its horizontal tangent: enough points for 0.005 mm of chord error.
fn corner_arc(pts: &mut Vec<(f64, f64)>, cx: f64, cr: f64) {
    if cr <= 1e-9 {
        pts.push((cx, 0.0));
        return;
    }
    let step = 2.0 * det::acos((1.0 - 0.005 / cr).max(0.0));
    let n = ((FRAC_PI_2 / step.max(1e-3)).ceil() as usize).clamp(8, 64);
    for i in 0..=n {
        let th = FRAC_PI_2 * i as f64 / n as f64;
        pts.push((cx + cr * det::sin(th), cr * (1.0 - det::cos(th))));
    }
}

/// The occupancy of a [`ToolShape`] by radial distance `d`, tabulated: the z intervals (relative
/// to the tip) the tool fills at that distance from its axis.
#[derive(Clone, Debug)]
struct Profile {
    inv_dd: f64,
    rmax: f64,
    height: f64,
    starts: Vec<u32>,
    ivs: Vec<Iv>,
}

impl Profile {
    fn new(shape: &ToolShape, cell: f64) -> Profile {
        let bins = ((shape.rmax / (cell / 32.0)).ceil() as usize).clamp(1, 16384);
        let dd = shape.rmax / bins as f64;
        let (mut starts, mut ivs) = (Vec::with_capacity(bins + 1), Vec::new());
        let mut scratch: Vec<(f64, f64)> = Vec::new();
        for i in 0..bins {
            starts.push(ivs.len() as u32);
            occupancy_at(&shape.bands, (i as f64 + 0.5) * dd, &mut scratch);
            ivs.extend(scratch.iter().map(|&(a, b)| (a as f32, b as f32)));
        }
        starts.push(ivs.len() as u32);
        Profile { inv_dd: 1.0 / dd, rmax: shape.rmax, height: shape.height, starts, ivs }
    }

    fn at(&self, d: f64) -> &[Iv] {
        if !(d <= self.rmax) {
            return &[];
        }
        let bins = self.starts.len() - 1;
        let i = ((d * self.inv_dd) as usize).min(bins - 1);
        &self.ivs[self.starts[i] as usize..self.starts[i + 1] as usize]
    }
}

/// The z intervals where the bands' radius is at least `d`, merged and ordered.
fn occupancy_at(bands: &[Band], d: f64, out: &mut Vec<(f64, f64)>) {
    out.clear();
    for b in bands {
        if b.z1 - b.z0 <= 1e-12 {
            continue;
        }
        let iv = match (b.r0 >= d, b.r1 >= d) {
            (true, true) => (b.z0, b.z1),
            (false, false) => continue,
            (lower_in, _) => {
                let zc = b.z0 + (d - b.r0) / (b.r1 - b.r0) * (b.z1 - b.z0);
                if lower_in { (b.z0, zc) } else { (zc, b.z1) }
            }
        };
        match out.last_mut() {
            Some(last) if iv.0 <= last.1 + 1e-9 => last.1 = last.1.max(iv.1),
            _ => out.push(iv),
        }
    }
}

// ---------------------------------------------------------------------------------------------
// The cutter with any axis
// ---------------------------------------------------------------------------------------------

/// Most poses one straight move of a tilted cutter is sampled at.
const MAX_POSES: usize = 50_000;
/// An axis with both horizontal parts below this (and z > 0) is the upright case.
const UPRIGHT_EPS: f64 = 1.0e-9;

/// A cutter whose axis `axis` (unit, from the tip toward the holder) is not the grid's +Z.
#[derive(Clone, Debug)]
struct Tilt {
    bands: Vec<Band>,
    axis: [f64; 3],
    rmax: f64,
    height: f64,
}

/// The upright cutter (tabulated radii) or a tilted one (analytic bands).
#[derive(Clone, Debug)]
enum Cutter {
    Upright(Profile),
    Tilted(Tilt),
}

/// `axis` as a unit vector; `None` when it is not finite, absurd or (nearly) zero.
fn unit_axis(axis: [f64; 3]) -> Option<[f64; 3]> {
    if !usable(axis) {
        return None;
    }
    let l = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
    (l > 1e-9).then(|| [axis[0] / l, axis[1] / l, axis[2] / l])
}

impl Cutter {
    fn new(shape: &ToolShape, cell: f64, axis: [f64; 3]) -> Option<Cutter> {
        let d = unit_axis(axis)?;
        if d[0].abs() < UPRIGHT_EPS && d[1].abs() < UPRIGHT_EPS && d[2] > 0.0 {
            Some(Cutter::Upright(Profile::new(shape, cell)))
        } else {
            Some(Cutter::Tilted(Tilt { bands: shape.bands.clone(), axis: d, rmax: shape.rmax, height: shape.height }))
        }
    }
}

/// Calls `emit(lo, hi)` for the parts of `[tl, th]` where `a t² + b t + c <= 0`.
fn quadratic_le(a: f64, b: f64, c: f64, tl: f64, th: f64, push: &mut impl FnMut(f64, f64)) {
    let mut emit = |lo: f64, hi: f64| {
        let (lo, hi) = (lo.max(tl), hi.min(th));
        if lo < hi && lo.is_finite() && hi.is_finite() {
            push(lo, hi);
        }
    };
    let inf = f64::INFINITY;
    if a.abs() < 1e-12 {
        if b.abs() < 1e-12 {
            if c <= 0.0 {
                emit(-inf, inf);
            }
        } else if b > 0.0 {
            emit(-inf, -c / b);
        } else {
            emit(-c / b, inf);
        }
        return;
    }
    let disc = b * b - 4.0 * a * c;
    if a > 0.0 {
        if disc >= 0.0 {
            let s = disc.sqrt();
            emit((-b - s) / (2.0 * a), (-b + s) / (2.0 * a));
        }
    } else if disc <= 0.0 {
        emit(-inf, inf);
    } else {
        let s = disc.sqrt();
        // a < 0: the smaller root is the one with +s.
        emit(-inf, (-b + s) / (2.0 * a));
        emit((-b - s) / (2.0 * a), inf);
    }
}

impl Tilt {
    /// The z intervals (grid-local) the cutter with its tip at `p` fills over the column at `(cx, cy)`,
    /// `shrink` smaller in radius (collision test). Derivation: a point `P = (cx, cy, p.z + t)` has the
    /// height `h = (P - p) . d = h0 + dz t` along the axis and the squared distance
    /// `rho² = |P - p|² - h²` from it. A band of radii `r0..r1` over `z0..z1` holds it when
    /// `z0 <= h <= z1` and `rho <= c + m t` (the radius there, linear in t); squaring gives the quadratic
    /// `(1 - dz² - m²) t² - 2 (h0 dz + c m) t + (q0 - h0² - c²) <= 0` with `q0 = wx² + wy²`, solved
    /// within the `t` range of `h`. A band whose `t` range lies outside `window` (the column's material, relative to
    /// the tip's z) is skipped.
    fn column(&self, p: [f64; 3], cx: f64, cy: f64, shrink: f64, window: (f64, f64), out: &mut Vec<(f64, f64)>) {
        out.clear();
        let [dx, dy, dz] = self.axis;
        let (wx, wy) = (cx - p[0], cy - p[1]);
        let (h0, q0) = (wx * dx + wy * dy, wx * wx + wy * wy);
        for b in &self.bands {
            let span = b.z1 - b.z0;
            if span <= 1e-12 {
                continue;
            }
            let (r0, r1) = ((b.r0 - shrink).max(0.0), (b.r1 - shrink).max(0.0));
            let k = (r1 - r0) / span;
            let m = k * dz;
            let c = r0 + k * (h0 - b.z0);
            let range = if dz.abs() < 1e-12 {
                if h0 < b.z0 || h0 > b.z1 {
                    continue;
                }
                (f64::NEG_INFINITY, f64::INFINITY)
            } else {
                let (u, v) = ((b.z0 - h0) / dz, (b.z1 - h0) / dz);
                (u.min(v), u.max(v))
            };
            if range.1 < window.0 || range.0 > window.1 {
                continue;
            }
            quadratic_le(1.0 - dz * dz - m * m, -2.0 * (h0 * dz + c * m), q0 - h0 * h0 - c * c, range.0, range.1, &mut |lo, hi| {
                out.push((p[2] + lo, p[2] + hi));
            });
        }
    }

    /// The tip of the axis' end in the xy plane relative to the tip (the shadow of the axis).
    fn axis_trace(&self) -> (f64, f64) {
        (self.height * self.axis[0], self.height * self.axis[1])
    }

    /// Whether the column at `(cx, cy)` lies within the cutter's radius of the shadow of its axis.
    fn near_shadow(&self, p: [f64; 3], cx: f64, cy: f64) -> bool {
        let (sx, sy) = self.axis_trace();
        let (wx, wy) = (cx - p[0], cy - p[1]);
        let l2 = sx * sx + sy * sy;
        let u = if l2 < 1e-18 { 0.0 } else { ((wx * sx + wy * sy) / l2).clamp(0.0, 1.0) };
        let (ex, ey) = (wx - sx * u, wy - sy * u);
        ex * ex + ey * ey <= self.rmax * self.rmax
    }

    /// The z range (grid-local) the cutter at `p` can reach.
    fn z_reach(&self, p: [f64; 3]) -> (f64, f64) {
        let top = self.height * self.axis[2];
        (p[2] + top.min(0.0) - self.rmax, p[2] + top.max(0.0) + self.rmax)
    }
}

/// The poses `i / n` of a move of length `len` sampled every `step`: their count.
fn pose_count(len: f64, step: f64) -> usize {
    ((len / step).ceil() as usize).clamp(1, MAX_POSES)
}

// ---------------------------------------------------------------------------------------------
// The sweep of one straight move
// ---------------------------------------------------------------------------------------------

/// A straight tip move in the grid's local z (relative to the grid floor).
struct Seg {
    a: [f64; 3],
    d: [f64; 3],
    lxy2: f64,
    lxy: f64,
}

impl Seg {
    fn new(a: [f64; 3], b: [f64; 3]) -> Seg {
        let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let lxy2 = d[0] * d[0] + d[1] * d[1];
        Seg { a, d, lxy2, lxy: lxy2.sqrt() }
    }

    fn at(&self, u: f64) -> [f64; 3] {
        [self.a[0] + self.d[0] * u, self.a[1] + self.d[1] * u, self.a[2] + self.d[2] * u]
    }

    fn zrange(&self) -> (f64, f64) {
        let (z0, z1) = (self.a[2], self.a[2] + self.d[2]);
        (z0.min(z1), z0.max(z1))
    }
}

/// Calls `f(lo, hi, u)` for the z intervals (grid-local) the tool occupies over the column at
/// `(cx, cy)` while the tip runs along `seg`. `u` is the path parameter of the sample the
/// interval belongs to. Samples lie at most half a cell apart along the path and one lies at
/// the closest approach; the interval of each sample is extended over the tip's height change to
/// the next, so a steep ramp leaves no gaps. `shrink` reduces the tool's radius (collision test).
fn sweep_column(prof: &Profile, seg: &Seg, cx: f64, cy: f64, cell: f64, shrink: f64, pts: &mut Vec<f64>, f: &mut impl FnMut(f64, f64, f64)) {
    let rr = prof.rmax - shrink;
    if !(rr > 0.0) {
        return;
    }
    let (wx, wy) = (seg.a[0] - cx, seg.a[1] - cy);
    let (lo, hi, ustar) = if seg.lxy2 < 1e-18 {
        if wx * wx + wy * wy > rr * rr {
            return;
        }
        (0.0, 1.0, 0.0)
    } else {
        let b = 2.0 * (wx * seg.d[0] + wy * seg.d[1]);
        let c = wx * wx + wy * wy - rr * rr;
        let disc = b * b - 4.0 * seg.lxy2 * c;
        if disc < 0.0 {
            return;
        }
        let sq = disc.sqrt();
        let (u1, u2) = ((-b - sq) / (2.0 * seg.lxy2), (-b + sq) / (2.0 * seg.lxy2));
        let (lo, hi) = (u1.max(0.0), u2.min(1.0));
        if lo > hi {
            return;
        }
        (lo, hi, (-b / (2.0 * seg.lxy2)).clamp(0.0, 1.0))
    };
    pts.clear();
    pts.push(lo);
    let mut spans = [(lo, hi), (hi, hi)];
    if ustar > lo + 1e-12 && ustar < hi - 1e-12 {
        spans = [(lo, ustar), (ustar, hi)];
    }
    for &(ua, ub) in &spans {
        if ub <= ua && pts.len() > 1 {
            continue;
        }
        let span = ub - ua;
        let n = ((span * seg.lxy / (cell * 0.5)).ceil().max((span * seg.d[2].abs() / cell).ceil()).max(1.0) as usize).min(MAX_SAMPLES);
        for k in 1..=n {
            pts.push(ua + span * k as f64 / n as f64);
        }
    }
    let dist = |u: f64| det::hypot(wx + seg.d[0] * u, wy + seg.d[1] * u) + shrink;
    for w in pts.windows(2) {
        let (za, zb) = (seg.a[2] + seg.d[2] * w[0], seg.a[2] + seg.d[2] * w[1]);
        let (zlo, zhi) = (za.min(zb), za.max(zb));
        for u in w {
            for &(a, b) in prof.at(dist(*u)) {
                f(zlo + f64::from(a), zhi + f64::from(b), w[0]);
            }
        }
    }
}

// ---------------------------------------------------------------------------------------------
// The grid
// ---------------------------------------------------------------------------------------------

/// A collision of a rapid move with material.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Collision {
    /// Index of the move in the toolpath.
    pub move_index: usize,
    /// Where the tool tip is when it first hits material (grid coordinates).
    pub at: [f64; 3],
}

/// What a simulated path did.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SimReport {
    /// The rapid moves that run through material (at most [`MAX_LISTED_COLLISIONS`] listed).
    pub rapid_collisions: Vec<Collision>,
    /// How many rapid moves collide in all (listed or not).
    pub rapid_collision_count: usize,
    /// The feed moves where the neck or shank (above the flutes) touches material, which a real
    /// tool cannot cut (at most [`MAX_LISTED_COLLISIONS`] listed; one per move, the first contact).
    pub shank_collisions: Vec<Collision>,
    /// How many feed moves touch material with the neck or shank in all (listed or not).
    pub shank_collision_count: usize,
    /// Distance travelled at feed (mm).
    pub cut_length: f64,
    /// Part of `cut_length` that removed no material (mm).
    pub feed_in_air_length: f64,
    /// Material removed (mm³).
    pub removed_volume: f64,
    /// Moves skipped because a coordinate was not finite or absurdly large.
    pub skipped_moves: usize,
}

/// The stock as a grid of dexel columns.
#[derive(Clone, Debug)]
pub struct Dexels {
    min: [f64; 3],
    cell: f64,
    nx: usize,
    ny: usize,
    cols: Vec<Vec<Iv>>,
}

impl Dexels {
    /// A solid box `min..max` cut into square columns of `cell` mm. Errors when a number is not
    /// finite, the box is empty, or the grid would exceed [`MAX_COLUMNS`] columns.
    pub fn from_box(min: [f64; 3], max: [f64; 3], cell: f64) -> Result<Dexels, DexelError> {
        let all: Vec<f64> = min.iter().chain(max.iter()).copied().chain([cell]).collect();
        if all.iter().any(|v| !v.is_finite() || v.abs() > MAX_COORD) {
            return invalid("the stock box and cell size must be finite numbers");
        }
        if !(cell > 0.0) || (0..3).any(|i| !(max[i] > min[i])) {
            return invalid("the stock must have a positive size and the cell a positive width");
        }
        let (fx, fy) = (((max[0] - min[0]) / cell).ceil().max(1.0), ((max[1] - min[1]) / cell).ceil().max(1.0));
        if fx * fy > MAX_COLUMNS as f64 {
            return Err(DexelError::TooLarge(fx * fy));
        }
        let (nx, ny) = (fx as usize, fy as usize);
        let height = (max[2] - min[2]) as f32;
        Ok(Dexels { min, cell, nx, ny, cols: vec![vec![(0.0, height)]; nx * ny] })
    }

    /// Columns along x and y.
    pub fn size(&self) -> (usize, usize) {
        (self.nx, self.ny)
    }

    /// The column width (mm).
    pub fn cell(&self) -> f64 {
        self.cell
    }

    /// The column containing `(x, y)`, if inside the grid.
    fn index_of(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        let (fx, fy) = ((x - self.min[0]) / self.cell, (y - self.min[1]) / self.cell);
        if !(fx >= 0.0) || !(fy >= 0.0) || fx >= self.nx as f64 || fy >= self.ny as f64 {
            return None;
        }
        Some((fx as usize, fy as usize))
    }

    /// The center of the column containing `(x, y)`.
    pub fn cell_center(&self, x: f64, y: f64) -> Option<(f64, f64)> {
        self.index_of(x, y).map(|(ix, iy)| self.center(ix, iy))
    }

    fn center(&self, ix: usize, iy: usize) -> (f64, f64) {
        (self.min[0] + (ix as f64 + 0.5) * self.cell, self.min[1] + (iy as f64 + 0.5) * self.cell)
    }

    /// The material intervals `(z_lo, z_hi)` of the column at `(x, y)`, bottom to top; empty
    /// outside the grid.
    pub fn intervals_at(&self, x: f64, y: f64) -> Vec<(f64, f64)> {
        self.index_of(x, y).map_or_else(Vec::new, |(ix, iy)| {
            self.cols[iy * self.nx + ix].iter().map(|&(a, b)| (self.min[2] + f64::from(a), self.min[2] + f64::from(b))).collect()
        })
    }

    /// The highest material at `(x, y)`.
    pub fn top_at(&self, x: f64, y: f64) -> Option<f64> {
        let (ix, iy) = self.index_of(x, y)?;
        self.cols[iy * self.nx + ix].last().map(|&(_, b)| self.min[2] + f64::from(b))
    }

    /// The highest material of every column, row by row (`size().0` per row): the height in grid coordinates, `None` for an empty
    /// column. The same as [`Dexels::top_at`] at the column centres, in one pass.
    pub fn column_tops(&self) -> Vec<Option<f64>> {
        self.cols.iter().map(|c| c.last().map(|&(_, b)| self.min[2] + f64::from(b))).collect()
    }

    /// The material's volume (mm³).
    pub fn volume(&self) -> f64 {
        let len: f64 = self.cols.iter().flatten().map(|&(a, b)| f64::from(b) - f64::from(a)).sum();
        len * self.cell * self.cell
    }

    /// The box around the remaining material (`None` when nothing is left).
    pub fn bounds(&self) -> Option<([f64; 3], [f64; 3])> {
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        let mut any = false;
        for (i, col) in self.cols.iter().enumerate() {
            let (Some(first), Some(last)) = (col.first(), col.last()) else { continue };
            any = true;
            let (ix, iy) = (i % self.nx, i / self.nx);
            let (x0, y0) = (self.min[0] + ix as f64 * self.cell, self.min[1] + iy as f64 * self.cell);
            lo = [lo[0].min(x0), lo[1].min(y0), lo[2].min(self.min[2] + f64::from(first.0))];
            hi = [hi[0].max(x0 + self.cell), hi[1].max(y0 + self.cell), hi[2].max(self.min[2] + f64::from(last.1))];
        }
        any.then_some((lo, hi))
    }

    /// Columns `(ix0, ix1, iy0, iy1)` (inclusive) within `reach` of the segment's xy box.
    fn column_box(&self, a: [f64; 3], b: [f64; 3], reach: f64) -> Option<(usize, usize, usize, usize)> {
        let range = |lo: f64, hi: f64, origin: f64, n: usize| -> Option<(usize, usize)> {
            let (i0, i1) = (((lo - reach - origin) / self.cell).floor(), ((hi + reach - origin) / self.cell).floor());
            if i1 < 0.0 || i0 >= n as f64 {
                return None;
            }
            Some((i0.max(0.0) as usize, (i1.min(n as f64 - 1.0)) as usize))
        };
        let (x0, x1) = range(a[0].min(b[0]), a[0].max(b[0]), self.min[0], self.nx)?;
        let (y0, y1) = range(a[1].min(b[1]), a[1].max(b[1]), self.min[1], self.ny)?;
        Some((x0, x1, y0, y1))
    }

    fn local(&self, p: [f64; 3]) -> [f64; 3] {
        [p[0], p[1], p[2] - self.min[2]]
    }

    /// Removes everything the cutter occupies while its tip moves straight from `a` to `b`
    /// (tool axis along local +Z). Returns the removed volume (mm³); a segment with a
    /// non-finite or absurd coordinate does nothing. The tool's radius table is built on each
    /// call; [`Dexels::apply_path`] builds it once per path.
    pub fn cut_segment(&mut self, tool: &ToolShape, a: [f64; 3], b: [f64; 3]) -> f64 {
        if !usable(a) || !usable(b) {
            return 0.0;
        }
        let prof = Profile::new(tool, self.cell);
        self.cut_with(&prof, a, b)
    }

    /// The tip position where the tool, moving straight from `a` to `b` without cutting, first
    /// overlaps material by more than 0.001 mm; `None` when the way is free.
    pub fn first_hit(&self, tool: &ToolShape, a: [f64; 3], b: [f64; 3]) -> Option<[f64; 3]> {
        if !usable(a) || !usable(b) {
            return None;
        }
        let prof = Profile::new(tool, self.cell);
        self.hit_with(&prof, a, b)
    }

    fn cut_with(&mut self, prof: &Profile, a: [f64; 3], b: [f64; 3]) -> f64 {
        let seg = Seg::new(self.local(a), self.local(b));
        let Some((x0, x1, y0, y1)) = self.column_box(a, b, prof.rmax) else { return 0.0 };
        let (zmin, zmax) = seg.zrange();
        let (mut pts, mut cuts, mut scratch) = (Vec::new(), Vec::<(f64, f64)>::new(), Vec::<Iv>::new());
        let mut removed = 0.0;
        for iy in y0..=y1 {
            for ix in x0..=x1 {
                let col = &mut self.cols[iy * self.nx + ix];
                let (Some(first), Some(last)) = (col.first(), col.last()) else { continue };
                if f64::from(last.1) <= zmin || f64::from(first.0) >= zmax + prof.height {
                    continue;
                }
                let (cx, cy) = (self.min[0] + (ix as f64 + 0.5) * self.cell, self.min[1] + (iy as f64 + 0.5) * self.cell);
                cuts.clear();
                sweep_column(prof, &seg, cx, cy, self.cell, 0.0, &mut pts, &mut |lo, hi, _| cuts.push((lo, hi)));
                if cuts.is_empty() {
                    continue;
                }
                merge_cuts(&mut cuts);
                removed += subtract(col, &cuts, &mut scratch);
            }
        }
        removed * self.cell * self.cell
    }

    fn hit_with(&self, prof: &Profile, a: [f64; 3], b: [f64; 3]) -> Option<[f64; 3]> {
        let seg = Seg::new(self.local(a), self.local(b));
        let (x0, x1, y0, y1) = self.column_box(a, b, prof.rmax)?;
        let (zmin, zmax) = seg.zrange();
        let (mut pts, mut best) = (Vec::new(), f64::INFINITY);
        for iy in y0..=y1 {
            for ix in x0..=x1 {
                let col = &self.cols[iy * self.nx + ix];
                let (Some(first), Some(last)) = (col.first(), col.last()) else { continue };
                if f64::from(last.1) <= zmin + COLLISION_TOLERANCE || f64::from(first.0) >= zmax + prof.height - COLLISION_TOLERANCE {
                    continue;
                }
                let (cx, cy) = self.center(ix, iy);
                sweep_column(prof, &seg, cx, cy, self.cell, COLLISION_TOLERANCE, &mut pts, &mut |lo, hi, u| {
                    if u < best && col.iter().any(|m| hi.min(f64::from(m.1)) - lo.max(f64::from(m.0)) > COLLISION_TOLERANCE) {
                        best = u;
                    }
                });
            }
        }
        if !best.is_finite() {
            return None;
        }
        let p = seg.at(best);
        Some([p[0], p[1], p[2] + self.min[2]])
    }

    fn cut_by(&mut self, c: &Cutter, a: [f64; 3], b: [f64; 3]) -> f64 {
        match c {
            Cutter::Upright(prof) => self.cut_with(prof, a, b),
            Cutter::Tilted(t) => self.cut_tilted(t, a, b),
        }
    }

    fn hit_by(&self, c: &Cutter, a: [f64; 3], b: [f64; 3]) -> Option<[f64; 3]> {
        match c {
            Cutter::Upright(prof) => self.hit_with(prof, a, b),
            Cutter::Tilted(t) => self.hit_tilted(t, a, b),
        }
    }

    /// Like [`Dexels::cut_segment`] for a cutter whose axis (from the tip toward the holder) is `axis`
    /// in grid coordinates; it need not be a unit vector. `(0, 0, 1)` is the upright cutter. A zero or
    /// non-finite axis does nothing.
    pub fn cut_segment_axis(&mut self, tool: &ToolShape, axis: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
        let (true, true, Some(c)) = (usable(a), usable(b), Cutter::new(tool, self.cell, axis)) else { return 0.0 };
        self.cut_by(&c, a, b)
    }

    /// Like [`Dexels::first_hit`] for a cutter with the axis `axis`.
    pub fn first_hit_axis(&self, tool: &ToolShape, axis: [f64; 3], a: [f64; 3], b: [f64; 3]) -> Option<[f64; 3]> {
        let (true, true, Some(c)) = (usable(a), usable(b), Cutter::new(tool, self.cell, axis)) else { return None };
        self.hit_by(&c, a, b)
    }

    /// The tilted cutter's sweep: poses every quarter cell along the move, each one's z intervals
    /// taken out of the columns near it.
    fn cut_tilted(&mut self, t: &Tilt, a: [f64; 3], b: [f64; 3]) -> f64 {
        let (a, b) = (self.local(a), self.local(b));
        let len = det::hypot(det::hypot(b[0] - a[0], b[1] - a[1]), b[2] - a[2]);
        let n = pose_count(len, (self.cell * 0.25).max(1e-9));
        let (mut cuts, mut scratch) = (Vec::<(f64, f64)>::new(), Vec::<Iv>::new());
        let (sx, sy) = t.axis_trace();
        let mut removed = 0.0;
        for i in 0..=n {
            let u = i as f64 / n as f64;
            let p = [a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u];
            let Some((x0, x1, y0, y1)) = self.column_box([p[0], p[1], 0.0], [p[0] + sx, p[1] + sy, 0.0], t.rmax) else { continue };
            let (zlo, zhi) = t.z_reach(p);
            for iy in y0..=y1 {
                for ix in x0..=x1 {
                    let col = &mut self.cols[iy * self.nx + ix];
                    let (Some(first), Some(last)) = (col.first(), col.last()) else { continue };
                    if f64::from(last.1) <= zlo || f64::from(first.0) >= zhi {
                        continue;
                    }
                    let (cx, cy) = (self.min[0] + (ix as f64 + 0.5) * self.cell, self.min[1] + (iy as f64 + 0.5) * self.cell);
                    if !t.near_shadow(p, cx, cy) {
                        continue;
                    }
                    t.column(p, cx, cy, 0.0, (f64::from(first.0) - p[2], f64::from(last.1) - p[2]), &mut cuts);
                    if cuts.is_empty() {
                        continue;
                    }
                    merge_cuts(&mut cuts);
                    removed += subtract(col, &cuts, &mut scratch);
                }
            }
        }
        removed * self.cell * self.cell
    }

    /// The first pose (tip position) along `a` to `b` where the tilted cutter overlaps material by more
    /// than the collision tolerance.
    fn hit_tilted(&self, t: &Tilt, a: [f64; 3], b: [f64; 3]) -> Option<[f64; 3]> {
        let (a, b) = (self.local(a), self.local(b));
        let len = det::hypot(det::hypot(b[0] - a[0], b[1] - a[1]), b[2] - a[2]);
        let n = pose_count(len, (self.cell * 0.5).min(t.rmax * 0.5).max(1e-9));
        let mut ivs = Vec::<(f64, f64)>::new();
        let (sx, sy) = t.axis_trace();
        for i in 0..=n {
            let u = i as f64 / n as f64;
            let p = [a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u];
            let Some((x0, x1, y0, y1)) = self.column_box([p[0], p[1], 0.0], [p[0] + sx, p[1] + sy, 0.0], t.rmax) else { continue };
            let (zlo, zhi) = t.z_reach(p);
            for iy in y0..=y1 {
                for ix in x0..=x1 {
                    let col = &self.cols[iy * self.nx + ix];
                    let (Some(first), Some(last)) = (col.first(), col.last()) else { continue };
                    if f64::from(last.1) <= zlo + COLLISION_TOLERANCE || f64::from(first.0) >= zhi - COLLISION_TOLERANCE {
                        continue;
                    }
                    let (cx, cy) = self.center(ix, iy);
                    if !t.near_shadow(p, cx, cy) {
                        continue;
                    }
                    t.column(p, cx, cy, COLLISION_TOLERANCE, (f64::from(first.0) - p[2], f64::from(last.1) - p[2]), &mut ivs);
                    if ivs.iter().any(|&(lo, hi)| col.iter().any(|m| hi.min(f64::from(m.1)) - lo.max(f64::from(m.0)) > COLLISION_TOLERANCE)) {
                        return Some([p[0], p[1], p[2] + self.min[2]]);
                    }
                }
            }
        }
        None
    }

    /// Simulates a toolpath with `tool`: feed moves and arcs cut (arcs and helices are split
    /// into chords within a quarter cell), rapid moves only check for collisions with the
    /// material as it stands at that moment. A rapid is checked the way the posts write it: when
    /// it rises, first straight up and then across; otherwise first across and then down, never
    /// diagonally. Only the flutes cut; a neck or shank that touches material at feed is
    /// reported in `shank_collisions` and removes nothing. The path's coordinates are the grid's.
    /// Moves with a non-finite coordinate are skipped and counted.
    pub fn apply_path(&mut self, path: &Toolpath, tool: &Tool) -> SimReport {
        self.apply_path_axis(path, tool, [0.0, 0.0, 1.0])
    }

    /// [`Dexels::apply_path`] for a cutter whose axis (from the tip toward the holder) is `axis` in grid
    /// coordinates, as a 3+2 operation holds it: `(0, 0, 1)` gives exactly `apply_path`. The path's points are
    /// grid coordinates of the tip. A rapid is checked as the posts write it for a tilted plane: when it
    /// moves toward the holder, first along the axis and then across; otherwise first across and then along
    /// the axis. A tilted cutter takes feed moves only as straight pieces: an arc is skipped and counted (the
    /// caller splits arcs of a tilted plane into chords first). A zero or non-finite axis skips every move.
    pub fn apply_path_axis(&mut self, path: &Toolpath, tool: &Tool, axis: [f64; 3]) -> SimReport {
        let mut report = SimReport::default();
        // A touch probe feels the part and takes nothing away: its path is shown, never cut.
        if tool.kind == ToolKind::Probe {
            return report;
        }
        let Ok(shape) = ToolShape::of(tool) else {
            report.skipped_moves = path.moves.len();
            return report;
        };
        let cell = self.cell;
        let build = |s: &ToolShape| Cutter::new(s, cell, axis);
        let (low, high) = match shape.split() {
            (Some(low), Some(high)) => (build(&low), build(&high)),
            _ => (None, None),
        };
        let Some(prof) = build(&shape) else {
            report.skipped_moves = path.moves.len();
            return report;
        };
        let (cutter, shank) = match (low, high) {
            (Some(low), Some(high)) => (low, Some(high)),
            _ => (prof.clone(), None),
        };
        let tilted_axis = match &prof {
            Cutter::Tilted(t) => Some(t.axis),
            Cutter::Upright(_) => None,
        };
        let mut pos: Option<[f64; 3]> = None;
        for (index, mv) in path.moves.iter().enumerate() {
            let Some(to) = mv.target() else { continue };
            let to = [to.x, to.y, to.z];
            if !usable(to) {
                report.skipped_moves += 1;
                continue;
            }
            let from = pos.replace(to);
            let Some(from) = from else { continue };
            match *mv {
                Move::Rapid { .. } => {
                    // Up first when rising, across first otherwise (as the posts write it).
                    let corner = match tilted_axis {
                        None if to[2] > from[2] => [from[0], from[1], to[2]],
                        None => [to[0], to[1], from[2]],
                        Some(d) => {
                            let u = (to[0] - from[0]) * d[0] + (to[1] - from[1]) * d[1] + (to[2] - from[2]) * d[2];
                            let s = if u > 0.0 { 1.0 } else { -1.0 };
                            let base = if u > 0.0 { from } else { to };
                            [base[0] + s * u * d[0], base[1] + s * u * d[1], base[2] + s * u * d[2]]
                        }
                    };
                    let hit = self.hit_by(&prof, from, corner).or_else(|| self.hit_by(&prof, corner, to));
                    if let Some(at) = hit {
                        report.rapid_collision_count += 1;
                        if report.rapid_collisions.len() < MAX_LISTED_COLLISIONS {
                            report.rapid_collisions.push(Collision { move_index: index, at });
                        }
                    }
                }
                Move::Feed { .. } => {
                    let hit = self.feed(&cutter, shank.as_ref(), from, to, &mut report);
                    note_shank(&mut report, index, hit);
                }
                Move::Arc { .. } if tilted_axis.is_some() => report.skipped_moves += 1,
                Move::Arc { center, ccw, .. } => {
                    let c = [center.x, center.y];
                    if !(c[0].is_finite() && c[1].is_finite() && c[0].abs() <= MAX_COORD && c[1].abs() <= MAX_COORD) {
                        report.skipped_moves += 1;
                        continue;
                    }
                    let mut prev = from;
                    let mut first_hit = None;
                    for p in arc_points(from, to, c, ccw, self.cell * 0.25) {
                        let hit = self.feed(&cutter, shank.as_ref(), prev, p, &mut report);
                        first_hit = first_hit.or(hit);
                        prev = p;
                    }
                    note_shank(&mut report, index, first_hit);
                }
                // Turning moves are simulated as a body of revolution, not in these columns.
                Move::ArcXz { .. } | Move::Thread { .. } => report.skipped_moves += 1,
                Move::Dwell { .. } | Move::Compensate { .. } | Move::Spindle { .. } => {}
            }
        }
        report
    }

    /// One straight feed piece: the flutes (`cutter`) cut; where the neck or shank (`shank`)
    /// touches material first, that point is returned and the piece is a collision.
    fn feed(&mut self, cutter: &Cutter, shank: Option<&Cutter>, a: [f64; 3], b: [f64; 3], report: &mut SimReport) -> Option<[f64; 3]> {
        let len = det::hypot(det::hypot(b[0] - a[0], b[1] - a[1]), b[2] - a[2]);
        // Checked before the flutes cut, against the material as it stands.
        let hit = shank.and_then(|s| self.hit_by(s, a, b));
        let removed = self.cut_by(cutter, a, b);
        report.cut_length += len;
        report.removed_volume += removed;
        if removed <= 1e-12 {
            report.feed_in_air_length += len;
        }
        hit
    }
}

/// Counts a feed move whose neck or shank touched material at `hit`.
fn note_shank(report: &mut SimReport, move_index: usize, hit: Option<[f64; 3]>) {
    if let Some(at) = hit {
        report.shank_collision_count += 1;
        if report.shank_collisions.len() < MAX_LISTED_COLLISIONS {
            report.shank_collisions.push(Collision { move_index, at });
        }
    }
}

fn usable(p: [f64; 3]) -> bool {
    p.iter().all(|v| v.is_finite() && v.abs() <= MAX_COORD)
}

/// Points after `from` along an arc or helix to `to`, chords within `tol` of the circle; the
/// last point is `to` itself.
fn arc_points(from: [f64; 3], to: [f64; 3], center: [f64; 2], ccw: bool, tol: f64) -> Vec<[f64; 3]> {
    use cad_values::{Vec2, Vec3};
    let (p, q, c) = (Vec3::new(from[0], from[1], from[2]), Vec3::new(to[0], to[1], to[2]), Vec2::new(center[0], center[1]));
    let sweep = arc_sweep(p, q, c, ccw);
    let (rx, ry) = (from[0] - center[0], from[1] - center[1]);
    let r = (rx * rx + ry * ry).sqrt();
    if sweep == 0.0 || r < 1e-9 {
        return vec![to];
    }
    let step = if tol < r { 2.0 * det::acos(1.0 - tol / r) } else { PI / 2.0 };
    let n = ((sweep.abs() / step.max(1e-4)).ceil() as usize).clamp(1, MAX_ARC_CHORDS);
    let a0 = det::atan2(ry, rx);
    let mut out: Vec<[f64; 3]> = (1..n)
        .map(|i| {
            let t = i as f64 / n as f64;
            let ang = a0 + sweep * t;
            [center[0] + r * det::cos(ang), center[1] + r * det::sin(ang), from[2] + (to[2] - from[2]) * t]
        })
        .collect();
    out.push(to);
    out
}

/// Sorts and merges the cut intervals; ends are rounded to `f32` first so that cutting the same
/// thing twice finds nothing left (the stored boundaries are those very floats).
fn merge_cuts(cuts: &mut Vec<(f64, f64)>) {
    for c in cuts.iter_mut() {
        *c = (f64::from(c.0 as f32), f64::from(c.1 as f32));
    }
    cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(cuts.len());
    for &(lo, hi) in cuts.iter() {
        match out.last_mut() {
            Some(last) if lo <= last.1 => last.1 = last.1.max(hi),
            _ => out.push((lo, hi)),
        }
    }
    *cuts = out;
}

/// Takes the (merged, ordered) `cuts` out of a column; returns the removed length.
fn subtract(col: &mut Vec<Iv>, cuts: &[(f64, f64)], scratch: &mut Vec<Iv>) -> f64 {
    scratch.clear();
    let mut removed = 0.0;
    for &(m0, m1) in col.iter() {
        let (mut lo, hi) = (f64::from(m0), f64::from(m1));
        for &(c0, c1) in cuts {
            if c1 <= lo || c0 >= hi {
                continue;
            }
            if c0 > lo {
                push_piece(scratch, lo, c0);
            }
            removed += c1.min(hi) - c0.max(lo);
            lo = lo.max(c1);
            if lo >= hi {
                break;
            }
        }
        if lo < hi {
            push_piece(scratch, lo, hi);
        }
    }
    if removed > 0.0 {
        std::mem::swap(col, scratch);
    }
    removed
}

fn push_piece(out: &mut Vec<Iv>, lo: f64, hi: f64) {
    if hi - lo >= MIN_SLIVER {
        out.push((lo as f32, hi as f32));
    }
}

// ---------------------------------------------------------------------------------------------
// The surface
// ---------------------------------------------------------------------------------------------

/// A triangle mesh of the material's boundary, flat shaded: four vertices and two triangles per
/// quad, counter-clockwise seen from outside.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SurfaceMesh {
    /// Vertex positions (grid coordinates).
    pub positions: Vec<[f32; 3]>,
    /// One unit normal per vertex.
    pub normals: Vec<[f32; 3]>,
    /// Triangle corner indices.
    pub indices: Vec<u32>,
    /// True when `surface_mesh_clipped` stopped at its quad limit.
    pub truncated: bool,
}

impl SurfaceMesh {
    /// Number of quads (two triangles each).
    pub fn quad_count(&self) -> usize {
        self.indices.len() / 6
    }
}

struct MeshBuilder {
    mesh: SurfaceMesh,
    limit: usize,
}

impl MeshBuilder {
    fn quad(&mut self, p: [[f64; 3]; 4], n: [f32; 3]) {
        if self.mesh.quad_count() >= self.limit {
            self.mesh.truncated = true;
            return;
        }
        let base = self.mesh.positions.len() as u32;
        let mut order = [0usize, 1, 2, 3];
        let (u, v) = ([p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]], [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]]);
        let cr = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        if cr[0] * f64::from(n[0]) + cr[1] * f64::from(n[1]) + cr[2] * f64::from(n[2]) < 0.0 {
            order = [0, 3, 2, 1];
        }
        for i in order {
            self.mesh.positions.push([p[i][0] as f32, p[i][1] as f32, p[i][2] as f32]);
            self.mesh.normals.push(n);
        }
        self.mesh.indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
    }
}

/// Walks `m` positions along a line of columns; `pieces_at(p, out)` fills the z pieces at `p`,
/// and runs of equal pieces over neighbouring positions become one `emit(lo, hi, start, end)`.
fn merge_runs(m: usize, mut pieces_at: impl FnMut(usize, &mut Vec<Iv>), mut emit: impl FnMut(f32, f32, usize, usize)) {
    let mut open: Vec<(f32, f32, usize)> = Vec::new();
    let (mut cur, mut keep): (Vec<Iv>, Vec<(f32, f32, usize)>) = (Vec::new(), Vec::new());
    for p in 0..=m {
        cur.clear();
        if p < m {
            pieces_at(p, &mut cur);
        }
        keep.clear();
        for o in open.drain(..) {
            if cur.contains(&(o.0, o.1)) {
                keep.push(o);
            } else {
                emit(o.0, o.1, o.2, p);
            }
        }
        for c in &cur {
            if !keep.iter().any(|o| (o.0, o.1) == *c) {
                keep.push((c.0, c.1, p));
            }
        }
        std::mem::swap(&mut open, &mut keep);
    }
}

/// The parts of `a` not covered by `b`.
fn difference(a: &[Iv], b: &[Iv], out: &mut Vec<Iv>) {
    for &(a0, a1) in a {
        let mut lo = a0;
        for &(b0, b1) in b {
            if b1 <= lo || b0 >= a1 {
                continue;
            }
            if b0 > lo {
                out.push((lo, b0));
            }
            lo = lo.max(b1);
            if lo >= a1 {
                break;
            }
        }
        if lo < a1 {
            out.push((lo, a1));
        }
    }
}

impl Dexels {
    /// The boundary of the material as a mesh: a top and a bottom face per interval and side
    /// walls where a column has material and its neighbour (or the outside) has not. Runs of
    /// equal faces along a row become one quad. A grid with `n` columns can produce several
    /// quads per column, so the mesh of a big grid is huge (and an undercut grid more so): the UI
    /// must call [`Dexels::surface_mesh_clipped`] with a quad limit instead; this one is for
    /// small grids and tests.
    pub fn surface_mesh(&self) -> SurfaceMesh {
        self.surface_mesh_clipped(usize::MAX)
    }

    /// Like [`Dexels::surface_mesh`] but stops after `max_quads` quads; the mesh then has
    /// `truncated` set (it is open, for display only).
    pub fn surface_mesh_clipped(&self, max_quads: usize) -> SurfaceMesh {
        self.surface_mesh_region(0..self.nx, 0..self.ny, max_quads)
    }

    /// The part of the surface that belongs to the columns `xs` × `ys` (clamped to the grid): their tops and bottoms (runs along x
    /// within the range) and the walls on the boundaries `xs.start..xs.end` and `ys.start..ys.end`, with the last boundary of the
    /// grid belonging to the last columns. Regions that tile the grid give together the faces of the whole grid (runs end at a
    /// region's edge), and `0..nx` × `0..ny` is [`Dexels::surface_mesh_clipped`]. Stops after `max_quads` quads (`truncated`).
    pub fn surface_mesh_region(&self, xs: Range<usize>, ys: Range<usize>, max_quads: usize) -> SurfaceMesh {
        let mut mb = MeshBuilder { mesh: SurfaceMesh::default(), limit: max_quads };
        let (nx, ny, cell, min) = (self.nx, self.ny, self.cell, self.min);
        let (xs, ys) = (xs.start.min(nx)..xs.end.min(nx), ys.start.min(ny)..ys.end.min(ny));
        let (wx, wy) = (xs.len(), ys.len());
        let xv = |i: usize| min[0] + i as f64 * cell;
        let yv = |i: usize| min[1] + i as f64 * cell;
        let zv = |z: f32| min[2] + f64::from(z);
        let empty: &[Iv] = &[];
        let col = |ix: isize, iy: isize| -> &[Iv] {
            if ix < 0 || iy < 0 || ix as usize >= nx || iy as usize >= ny { empty } else { &self.cols[iy as usize * nx + ix as usize] }
        };
        // Top and bottom faces, runs along x.
        for iy in ys.clone() {
            let (y0, y1) = (yv(iy), yv(iy + 1));
            merge_runs(
                wx,
                |i, out| out.extend_from_slice(col((xs.start + i) as isize, iy as isize)),
                |lo, hi, s, e| {
                    let (x0, x1) = (xv(xs.start + s), xv(xs.start + e));
                    mb.quad([[x0, y0, zv(hi)], [x1, y0, zv(hi)], [x1, y1, zv(hi)], [x0, y1, zv(hi)]], [0.0, 0.0, 1.0]);
                    mb.quad([[x0, y0, zv(lo)], [x1, y0, zv(lo)], [x1, y1, zv(lo)], [x0, y1, zv(lo)]], [0.0, 0.0, -1.0]);
                },
            );
        }
        // Walls facing +x / -x at the boundary between column ix-1 and ix, runs along y.
        for b in xs.start..xs.end + usize::from(xs.end == nx && !xs.is_empty()) {
            for sign in [1.0_f32, -1.0] {
                let x = xv(b);
                merge_runs(
                    wy,
                    |i, out| {
                        let iy = (ys.start + i) as isize;
                        let (l, r) = (col(b as isize - 1, iy), col(b as isize, iy));
                        if sign > 0.0 { difference(l, r, out) } else { difference(r, l, out) }
                    },
                    |lo, hi, s, e| {
                        let (y0, y1) = (yv(ys.start + s), yv(ys.start + e));
                        mb.quad([[x, y0, zv(lo)], [x, y1, zv(lo)], [x, y1, zv(hi)], [x, y0, zv(hi)]], [sign, 0.0, 0.0]);
                    },
                );
            }
        }
        // Walls facing +y / -y, runs along x.
        for b in ys.start..ys.end + usize::from(ys.end == ny && !ys.is_empty()) {
            for sign in [1.0_f32, -1.0] {
                let y = yv(b);
                merge_runs(
                    wx,
                    |i, out| {
                        let ix = (xs.start + i) as isize;
                        let (l, r) = (col(ix, b as isize - 1), col(ix, b as isize));
                        if sign > 0.0 { difference(l, r, out) } else { difference(r, l, out) }
                    },
                    |lo, hi, s, e| {
                        let (x0, x1) = (xv(xs.start + s), xv(xs.start + e));
                        mb.quad([[x0, y, zv(lo)], [x1, y, zv(lo)], [x1, y, zv(hi)], [x0, y, zv(hi)]], [0.0, sign, 0.0]);
                    },
                );
            }
        }
        mb.mesh
    }

    /// A fingerprint of the columns `xs` × `ys` (clamped to the grid): equal columns give equal numbers, and a changed interval
    /// changes it (with the overwhelming chance of a 64-bit hash). Lets a caller know whether a part of the grid is as it was.
    pub fn region_signature(&self, xs: Range<usize>, ys: Range<usize>) -> u64 {
        let (xs, ys) = (xs.start.min(self.nx)..xs.end.min(self.nx), ys.start.min(self.ny)..ys.end.min(self.ny));
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        let mut mix = |v: u64| {
            h = (h ^ v).wrapping_mul(0x0100_0000_01b3);
            h ^= h >> 29;
        };
        for iy in ys {
            for ix in xs.clone() {
                let col = &self.cols[iy * self.nx + ix];
                mix(col.len() as u64);
                for &(a, b) in col {
                    mix((u64::from(a.to_bits()) << 32) | u64::from(b.to_bits()));
                }
            }
        }
        h
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_values::{Vec2, Vec3};

    fn block(cell: f64) -> Dexels {
        Dexels::from_box([0.0, 0.0, 0.0], [20.0, 20.0, 10.0], cell).unwrap()
    }

    fn flat(r: f64) -> ToolShape {
        ToolShape::from_profile(&[(r, 0.0), (r, 20.0)]).unwrap()
    }

    #[test]
    fn flat_endmill_pass_removes_slot_volume() {
        // Slot from x=5 to 15 (length 10), width 2r=6, depth 4 (tip z 6..10), plus the half
        // discs at both ends: (2r*L + pi r^2) * depth = (60 + 28.274) * 4.
        let mut d = block(0.1);
        let before = d.volume();
        d.cut_segment(&flat(3.0), [5.0, 10.0, 6.0], [15.0, 10.0, 6.0]);
        let expected = (2.0 * 3.0 * 10.0 + PI * 9.0) * 4.0;
        let got = before - d.volume();
        assert!((got - expected).abs() / expected < 0.01, "removed {got}, expected {expected}");
    }

    #[test]
    fn ball_endmill_groove_is_a_circle() {
        // Ball radius 3, tip at z=7: the center is at z=10, so the surface at offset y is
        // 10 - sqrt(9 - y^2).
        let mut d = block(0.05);
        let ball = ToolShape::from_profile(&{
            let mut p = Vec::new();
            corner_arc(&mut p, 0.0, 3.0);
            p.push((3.0, 20.0));
            p
        })
        .unwrap();
        d.cut_segment(&ball, [2.0, 10.0, 7.0], [18.0, 10.0, 7.0]);
        for y in [10.0, 11.5, 12.0, 8.5] {
            let (cx, cy) = d.cell_center(10.0, y).unwrap();
            let dy = cy - 10.0;
            let expected = 10.0 - (9.0 - dy * dy).sqrt();
            let got = d.top_at(cx, cy).unwrap();
            assert!((got - expected).abs() < 0.01, "y={y}: {got} vs {expected}");
        }
    }

    fn t_slotted() -> (Dexels, ToolShape) {
        let mut d = Dexels::from_box([-20.0, -10.0, 0.0], [20.0, 10.0, 10.0], 0.25).unwrap();
        let t = ToolShape::t_slot(10.0, 2.0, 4.0, 20.0).unwrap();
        d.cut_segment(&t, [-10.0, 0.0, 4.0], [10.0, 0.0, 4.0]);
        (d, t)
    }

    #[test]
    fn t_slot_leaves_a_ceiling() {
        let (d, _) = t_slotted();
        // Head (r 5) removes z 4..6 for |y|<5; the neck (r 2) removes 6..10 for |y|<2.
        let at35 = d.intervals_at(0.0, 3.5);
        assert_eq!(at35.len(), 2, "{at35:?}");
        assert!((at35[0].1 - 4.0).abs() < 1e-3 && (at35[1].0 - 6.0).abs() < 1e-3 && (at35[1].1 - 10.0).abs() < 1e-3);
        let at1 = d.intervals_at(0.0, 1.0);
        assert_eq!(at1.len(), 1);
        assert!((at1[0].1 - 4.0).abs() < 1e-3);
        assert_eq!(d.intervals_at(0.0, 7.0).len(), 1);
    }

    #[test]
    fn full_circle_with_arcs_is_a_ring() {
        let mut d = block(0.1);
        let mut tool = Tool::new(1, ToolKind::FlatEndmill, 2.0, 10.0);
        tool.overall_length = Some(30.0);
        let c = Vec2::new(10.0, 10.0);
        let at = |x: f64, y: f64| Vec3::new(x, y, 8.0);
        let path = Toolpath {
            moves: vec![
                Move::Rapid { to: Vec3::new(15.0, 10.0, 12.0) },
                Move::Feed { to: at(15.0, 10.0), feed: 500.0 },
                Move::Arc { to: at(5.0, 10.0), center: c, ccw: true, feed: 500.0 },
                Move::Arc { to: at(15.0, 10.0), center: c, ccw: true, feed: 500.0 },
            ],
        };
        let before = d.volume();
        let rep = d.apply_path(&path, &tool);
        // Ring between radius 4 and 6, depth 2.
        let expected = PI * (36.0 - 16.0) * 2.0;
        let got = before - d.volume();
        assert!((got - expected).abs() / expected < 0.015, "{got} vs {expected}");
        assert!(rep.rapid_collisions.is_empty());
        assert!((rep.removed_volume - got).abs() < 1e-6 * got);
    }

    #[test]
    fn rapid_collisions() {
        let mut d = block(0.25);
        let tool = Tool::new(1, ToolKind::FlatEndmill, 6.0, 10.0);
        let rapid = |a: [f64; 3], b: [f64; 3]| Toolpath {
            moves: vec![Move::Rapid { to: Vec3::new(a[0], a[1], a[2]) }, Move::Rapid { to: Vec3::new(b[0], b[1], b[2]) }],
        };
        let down = d.apply_path(&rapid([10.0, 10.0, 20.0], [10.0, 10.0, 5.0]), &tool);
        assert_eq!(down.rapid_collision_count, 1);
        assert_eq!(down.rapid_collisions[0].move_index, 1);
        let at = down.rapid_collisions[0].at;
        assert!(at[2] <= 10.0 + 1e-9 && at[2] > 9.0, "first contact at the stock top, got {at:?}");
        let above = d.apply_path(&rapid([-10.0, 10.0, 12.0], [30.0, 10.0, 12.0]), &tool);
        assert_eq!(above.rapid_collision_count, 0);
        // Down to exactly the top face is no crash.
        assert_eq!(d.apply_path(&rapid([10.0, 10.0, 20.0], [10.0, 10.0, 10.0]), &tool).rapid_collision_count, 0);
        // Beside the stock, below its top.
        assert_eq!(d.apply_path(&rapid([-10.0, 10.0, 5.0], [-5.0, 10.0, 5.0]), &tool).rapid_collision_count, 0);

        // T-slot: the cutter runs along its own slot, and cannot plunge through the neck opening.
        let (d, t) = t_slotted();
        assert!(d.first_hit(&t, [-10.0, 0.0, 4.0], [10.0, 0.0, 4.0]).is_none());
        // The head (r 5) cannot come down through the neck opening (r 2): it hits the ceiling.
        assert!(d.first_hit(&t, [0.0, 0.0, 30.0], [0.0, 0.0, 4.0]).is_some());
        // Over the top of the stock the way is free.
        assert!(d.first_hit(&t, [-10.0, 0.0, 10.0], [10.0, 0.0, 10.0]).is_none());
        // Shifted 1.5 in y the head (r 5) reaches y=6.5 > 5 at z 4..6: hits the slot wall.
        assert!(d.first_hit(&t, [-10.0, 1.5, 4.0], [10.0, 1.5, 4.0]).is_some());
        // Neck at the ceiling height (z 5 puts the head's top at 7, inside the ceiling 6..10).
        assert!(d.first_hit(&t, [-10.0, 0.0, 5.0], [10.0, 0.0, 5.0]).is_some());
    }

    #[test]
    fn rapids_are_checked_the_way_the_posts_write_them() {
        let mut d = block(0.25);
        let tool = Tool::new(1, ToolKind::FlatEndmill, 6.0, 10.0);
        let rapid = |a: [f64; 3], b: [f64; 3]| Toolpath {
            moves: vec![Move::Rapid { to: Vec3::new(a[0], a[1], a[2]) }, Move::Rapid { to: Vec3::new(b[0], b[1], b[2]) }],
        };
        // Rising: straight up beside the stock, then across above it. A diagonal would cut the corner.
        assert_eq!(d.apply_path(&rapid([-4.0, 10.0, 5.0], [14.0, 10.0, 20.0]), &tool).rapid_collision_count, 0);
        // Descending: across first above the stock, then down at the end; a diagonal would cut the edge.
        assert_eq!(d.apply_path(&rapid([14.0, 10.0, 12.0], [-4.0, 10.0, 5.0]), &tool).rapid_collision_count, 0);
        // Descending onto the stock: the final plunge hits it.
        let hit = d.apply_path(&rapid([-4.0, 10.0, 12.0], [14.0, 10.0, 5.0]), &tool);
        assert_eq!(hit.rapid_collision_count, 1);
        assert!(hit.rapid_collisions[0].at[2] > 9.0);
        // Rising from above the stock: up, then across, no contact.
        assert_eq!(d.apply_path(&rapid([14.0, 10.0, 12.0], [-4.0, 10.0, 20.0]), &tool).rapid_collision_count, 0);
    }

    #[test]
    fn shank_touching_material_at_feed_is_a_collision_and_does_not_cut() {
        let mut tool = Tool::new(1, ToolKind::FlatEndmill, 4.0, 5.0);
        tool.overall_length = Some(30.0);
        tool.shank_diameter = Some(8.0);
        assert!((ToolShape::of(&tool).unwrap().cutting_height() - 5.0).abs() < 1e-12);
        let run = |z: f64| Toolpath {
            moves: vec![
                Move::Rapid { to: Vec3::new(-6.0, 10.0, 15.0) },
                Move::Feed { to: Vec3::new(-6.0, 10.0, z), feed: 500.0 },
                Move::Feed { to: Vec3::new(26.0, 10.0, z), feed: 500.0 },
            ],
        };
        // Tip at 3: flutes 3..8 cut a tunnel 4 wide; the shank (r 4) from 8 up meets the material above it.
        let mut d = block(0.25);
        let rep = d.apply_path(&run(3.0), &tool);
        assert!(rep.shank_collision_count >= 1, "{rep:?}");
        assert!(rep.shank_collisions.iter().all(|c| c.move_index == 2 || c.move_index == 1));
        let expected = 4.0 * 5.0 * 20.0;
        assert!((rep.removed_volume - expected).abs() / expected < 0.05, "only the flutes cut: {} vs {expected}", rep.removed_volume);
        // Tip at 8: flutes 8..10 in the stock, the shank is above it: no collision.
        let mut d = block(0.25);
        let rep = d.apply_path(&run(8.0), &tool);
        assert_eq!(rep.shank_collision_count, 0, "{rep:?}");
        assert!(rep.removed_volume > 0.0);
    }

    #[test]
    fn untouched_and_repeated_cuts_change_nothing() {
        let mut d = block(0.25);
        let before = d.volume();
        let far = d.cut_segment(&flat(3.0), [30.0, 30.0, 0.0], [40.0, 30.0, 0.0]);
        assert_eq!(far, 0.0);
        let above = d.cut_segment(&flat(3.0), [5.0, 10.0, 12.0], [15.0, 10.0, 12.0]);
        assert_eq!(above, 0.0);
        assert_eq!(d.volume(), before);
        let first = d.cut_segment(&flat(3.0), [5.0, 5.0, 4.0], [15.0, 12.0, 6.0]);
        assert!(first > 0.0);
        let v = d.volume();
        assert_eq!(d.cut_segment(&flat(3.0), [5.0, 5.0, 4.0], [15.0, 12.0, 6.0]), 0.0);
        assert_eq!(d.volume(), v);
    }

    fn area_and_volume(m: &SurfaceMesh) -> (f64, f64) {
        let p = |i: u32| m.positions[i as usize].map(f64::from);
        let (mut area, mut vol) = (0.0, 0.0);
        for t in m.indices.chunks(3) {
            let (a, b, c) = (p(t[0]), p(t[1]), p(t[2]));
            let (u, v) = ([b[0] - a[0], b[1] - a[1], b[2] - a[2]], [c[0] - a[0], c[1] - a[1], c[2] - a[2]]);
            let cr = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
            area += 0.5 * (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt();
            vol += (a[0] * cr[0] + a[1] * cr[1] + a[2] * cr[2]) / 6.0;
        }
        (area, vol)
    }

    #[test]
    fn mesh_of_box_and_after_a_cut() {
        let mut d = Dexels::from_box([0.0, 0.0, 0.0], [10.0, 6.0, 4.0], 1.0).unwrap();
        let m = d.surface_mesh();
        // Box surface: 2*(10*6) + 2*(10*4) + 2*(6*4) = 248, one quad per face after merging.
        let (area, vol) = area_and_volume(&m);
        // Top and bottom: one quad per row (6 rows) each = 12; four side walls: one quad each.
        assert_eq!(m.quad_count(), 16);
        assert!((area - 248.0).abs() < 1e-6, "{area}");
        assert!((vol - 240.0).abs() < 1e-6, "outward-oriented closed mesh, volume {vol}");

        // Slot along the whole x, r=2 at y=3 (centers 1.5..4.5 -> 4 columns), depth 3 of 4.
        let mut d2 = Dexels::from_box([0.0, 0.0, 0.0], [20.0, 20.0, 10.0], 1.0).unwrap();
        let base = area_and_volume(&d2.surface_mesh()).0;
        d2.cut_segment(&flat(2.0), [-5.0, 10.0, 7.0], [25.0, 10.0, 7.0]);
        let (after, vol2) = area_and_volume(&d2.surface_mesh());
        // Bottom adds 4*20, top loses 4*20; two side walls add 2*20*3; both ends remove 2*4*3.
        assert!((after - base - 96.0).abs() < 1e-4, "{}", after - base);
        assert!((vol2 - d2.volume()).abs() < 1e-3);
        let clipped = d2.surface_mesh_clipped(5);
        assert!(clipped.truncated && clipped.quad_count() == 5);
        d.cut_segment(&flat(1.0), [0.0, 0.0, 0.0], [1.0, 1.0, 0.0]);
    }

    #[test]
    fn hostile_input_never_panics() {
        assert!(Dexels::from_box([0.0; 3], [1.0; 3], 0.0).is_err());
        assert!(Dexels::from_box([f64::NAN, 0.0, 0.0], [1.0; 3], 0.1).is_err());
        assert!(Dexels::from_box([0.0; 3], [f64::INFINITY, 1.0, 1.0], 0.1).is_err());
        assert!(Dexels::from_box([0.0; 3], [1000.0, 1000.0, 10.0], 0.1).is_err());
        assert!(Dexels::from_box([1.0, 0.0, 0.0], [0.0, 1.0, 1.0], 0.1).is_err());
        assert!(ToolShape::new(vec![]).is_err());
        assert!(ToolShape::from_profile(&[(f64::NAN, 0.0), (1.0, 1.0)]).is_err());
        let mut d = block(0.5);
        let v = d.volume();
        let t = flat(2.0);
        for bad in [f64::NAN, f64::INFINITY, 1e300, -1e300] {
            assert_eq!(d.cut_segment(&t, [bad, 1.0, 1.0], [2.0, 2.0, 2.0]), 0.0);
            assert!(d.first_hit(&t, [0.0, 0.0, bad], [2.0, 2.0, 2.0]).is_none());
        }
        let tool = Tool::new(1, ToolKind::FlatEndmill, 4.0, 10.0);
        let p = |x: f64| Vec3::new(x, 5.0, 5.0);
        let path = Toolpath {
            moves: vec![
                Move::Rapid { to: p(1.0) },
                Move::Feed { to: p(f64::NAN), feed: 1.0 },
                Move::Arc { to: p(3.0), center: Vec2::new(f64::INFINITY, 0.0), ccw: true, feed: 1.0 },
                Move::Feed { to: p(1.0), feed: 1.0 },
                Move::Arc { to: p(1.0), center: Vec2::new(1.0, 5.0), ccw: true, feed: 1.0 },
                Move::Dwell { seconds: f64::NAN },
            ],
        };
        let rep = d.apply_path(&path, &tool);
        assert_eq!(rep.skipped_moves, 2);
        assert!(d.volume() <= v);
        assert_eq!(d.apply_path(&Toolpath::default(), &tool), SimReport::default());
        let mut bad = tool.clone();
        bad.diameter = f64::NAN;
        let _ = d.apply_path(&path, &bad);
    }

    #[test]
    fn tool_shapes_from_library_tools() {
        let mut t = Tool::new(1, ToolKind::BallEndmill, 6.0, 12.0);
        t.overall_length = Some(40.0);
        t.shank_diameter = Some(6.0);
        let s = ToolShape::of(&t).unwrap();
        assert!((s.height() - 40.0).abs() < 1e-9 && (s.max_radius() - 3.0).abs() < 1e-9);
        let drill = ToolShape::of(&Tool::new(2, ToolKind::Drill, 6.0, 20.0)).unwrap();
        // 118 degree point: cone height r / tan(59 deg) = 1.8026.
        assert!((drill.bands()[0].z1 - 3.0 / det::tan(59f64.to_radians())).abs() < 1e-9);
    }

    // ----- tilted cutter -------------------------------------------------------------------------

    fn long_flat(r: f64) -> ToolShape {
        ToolShape::from_profile(&[(r, 0.0), (r, 80.0)]).unwrap()
    }

    /// A full ball of radius `r` (a closed solid of revolution, tip at the south pole).
    fn ball(r: f64) -> ToolShape {
        let pts: Vec<(f64, f64)> = (0..=64)
            .map(|i| {
                let phi = PI * f64::from(i) / 64.0;
                (r * det::sin(phi), r * (1.0 - det::cos(phi)))
            })
            .collect();
        ToolShape::from_profile(&pts).unwrap()
    }

    /// A cylinder of radius R lying along +Y (axis (0, 1, 0)) and moved along x through a block cuts a groove
    /// whose section is the cylinder's circle swept along x: (2 R L + pi R^2) times the cylinder's length in the block.
    #[test]
    fn tilted_cylinder_lying_flat_cuts_a_groove_with_a_circular_end() {
        let mut d = Dexels::from_box([0.0, 0.0, 0.0], [40.0, 40.0, 20.0], 0.2).unwrap();
        let before = d.volume();
        // Tip at y = -10: the 80 mm long cylinder passes the whole block (y 0..40).
        d.cut_segment_axis(&long_flat(5.0), [0.0, 1.0, 0.0], [10.0, -10.0, 10.0], [30.0, -10.0, 10.0]);
        let expected = (2.0 * 5.0 * 20.0 + PI * 25.0) * 40.0;
        let got = before - d.volume();
        assert!((got - expected).abs() / expected < 0.01, "removed {got}, expected {expected}");
        // The groove's floor at the middle: z = 10 - sqrt(25 - dy^2) is not it (the groove runs along x): the
        // surface above the axis line is the chord of the circle in x-z; at the middle of the run the column
        // loses z 5..15.
        let (cx, cy) = d.cell_center(20.0, 20.0).unwrap();
        let iv = d.intervals_at(cx, cy);
        assert_eq!(iv.len(), 2, "{iv:?}");
        assert!((iv[0].1 - 5.0).abs() < 0.01 && (iv[1].0 - 15.0).abs() < 0.01, "{iv:?}");
    }

    /// An oblique cylinder (axis tilted by theta from the vertical, about x) through a slab of thickness T: the
    /// cross section perpendicular to the axis is the circle pi R^2 and the axis' length in the slab is T / cos(theta),
    /// so the volume is pi R^2 T / cos(theta) (the horizontal section is the ellipse of area pi R^2 / cos(theta)).
    /// Moved along x by L the swept area per level is 2 R L / cos(theta) + pi R^2 / cos(theta).
    #[test]
    fn tilted_cylinder_through_a_slab_matches_the_oblique_cylinder_volume() {
        for deg in [30.0_f64, 45.0] {
            let th = deg.to_radians();
            let (s, c) = (det::sin(th), det::cos(th));
            let axis = [0.0, s, c];
            // The axis meets z = 5 (the slab's middle) at y = 30: the tip (z = -20) lies 25 tan(theta) before.
            let tip = [30.0, 30.0 - 25.0 * s / c, -20.0];
            let mut d = Dexels::from_box([0.0, 0.0, 0.0], [60.0, 60.0, 10.0], 0.1).unwrap();
            let before = d.volume();
            d.cut_segment_axis(&long_flat(5.0), axis, tip, tip);
            let expected = PI * 25.0 * 10.0 / c;
            let got = before - d.volume();
            assert!((got - expected).abs() / expected < 0.01, "{deg} deg: removed {got}, expected {expected}");

            let mut d = Dexels::from_box([0.0, 0.0, 0.0], [60.0, 60.0, 10.0], 0.1).unwrap();
            let before = d.volume();
            d.cut_segment_axis(&long_flat(5.0), axis, [20.0, tip[1], tip[2]], [40.0, tip[1], tip[2]]);
            let expected = 10.0 * (2.0 * 5.0 * 20.0 + PI * 25.0) / c;
            let got = before - d.volume();
            assert!((got - expected).abs() / expected < 0.01, "{deg} deg moved: removed {got}, expected {expected}");
        }
    }

    /// A ball buried in the stock removes its own volume whatever its axis is.
    #[test]
    fn tilted_ball_removes_the_same_volume_whatever_the_axis() {
        let r = 4.0;
        let expected = 4.0 / 3.0 * PI * r * r * r;
        let at_center = |axis: [f64; 3]| {
            let l = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
            let u = axis.map(|v| v / l);
            // The ball's center is at (30.3, 29.7, 10): the tip is r before it along the axis.
            let tip = [30.3 - r * u[0], 29.7 - r * u[1], 10.0 - r * u[2]];
            let mut d = Dexels::from_box([0.0, 0.0, 0.0], [60.0, 60.0, 20.0], 0.1).unwrap();
            let before = d.volume();
            d.cut_segment_axis(&ball(r), axis, tip, tip);
            before - d.volume()
        };
        let upright = at_center([0.0, 0.0, 1.0]);
        assert!((upright - expected).abs() / expected < 0.015, "upright {upright} vs {expected}");
        for axis in [[0.0, 0.5, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 0.0], [-0.3, 0.8, -0.5]] {
            let got = at_center(axis);
            assert!((got - upright).abs() / upright < 0.01, "axis {axis:?}: {got} vs upright {upright}");
        }
    }

    /// The analytic tilted code with the axis along +Z gives the upright result.
    #[test]
    fn tilted_code_with_a_vertical_axis_matches_the_upright_code() {
        let shape = flat(3.0);
        let tilt = Tilt { bands: shape.bands.clone(), axis: [0.0, 0.0, 1.0], rmax: shape.rmax, height: shape.height };
        let (mut up, mut tl) = (block(0.1), block(0.1));
        let a = up.cut_segment(&shape, [5.0, 5.0, 4.0], [15.0, 12.0, 6.0]);
        let b = tl.cut_tilted(&tilt, [5.0, 5.0, 4.0], [15.0, 12.0, 6.0]);
        assert!((a - b).abs() / a < 0.005, "{a} vs {b}");
        for (x, y) in [(10.0, 8.0), (6.0, 6.0), (14.0, 11.0), (10.0, 12.0)] {
            let (u, t) = (up.top_at(x, y).unwrap(), tl.top_at(x, y).unwrap());
            assert!((u - t).abs() < 0.05, "({x}, {y}): {u} vs {t}");
        }
        // An upright axis is the upright code itself.
        let mut again = block(0.1);
        assert_eq!(again.cut_segment_axis(&shape, [0.0, 0.0, 3.0], [5.0, 5.0, 4.0], [15.0, 12.0, 6.0]), a);
        // The hits of the T-slot cutter agree.
        let (d, t) = t_slotted();
        let tt = Tilt { bands: t.bands.clone(), axis: [0.0, 0.0, 1.0], rmax: t.rmax, height: t.height };
        assert!(d.hit_tilted(&tt, [0.0, 0.0, 30.0], [0.0, 0.0, 4.0]).is_some());
        assert!(d.hit_tilted(&tt, [-10.0, 0.0, 10.0], [10.0, 0.0, 10.0]).is_none());
        assert!(d.hit_tilted(&tt, [-10.0, 1.5, 4.0], [10.0, 1.5, 4.0]).is_some());
        assert_eq!(d.first_hit_axis(&t, [0.0, 0.0, 1.0], [0.0, 0.0, 30.0], [0.0, 0.0, 4.0]), d.first_hit(&t, [0.0, 0.0, 30.0], [0.0, 0.0, 4.0]));
    }

    /// Turning the whole scene a quarter turn about the middle of a square block turns the result with it.
    #[test]
    fn tilted_cut_turns_with_the_scene() {
        let turn = |p: [f64; 3]| [40.0 - p[1], p[0], p[2]];
        let (a, b) = ([10.3, 15.1, -5.0], [28.7, 22.9, 2.0]);
        let axis = [0.3, 0.4, 0.75_f64.sqrt()];
        let shape = long_flat(3.0);
        let mut d1 = Dexels::from_box([0.0, 0.0, 0.0], [40.0, 40.0, 10.0], 0.25).unwrap();
        let mut d2 = d1.clone();
        let v1 = d1.cut_segment_axis(&shape, axis, a, b);
        let v2 = d2.cut_segment_axis(&shape, [-axis[1], axis[0], axis[2]], turn(a), turn(b));
        assert!(v1 > 100.0 && (v1 - v2).abs() / v1 < 1e-3, "{v1} vs {v2}");
        let mut worst = 0.0_f64;
        for ix in 0..160 {
            for iy in 0..160 {
                let (x, y) = (f64::from(ix) * 0.25 + 0.125, f64::from(iy) * 0.25 + 0.125);
                let (p, q) = (d1.intervals_at(x, y), d2.intervals_at(40.0 - y, x));
                if p.len() != q.len() {
                    worst = worst.max(10.0);
                    continue;
                }
                for (u, v) in p.iter().zip(&q) {
                    worst = worst.max((u.0 - v.0).abs()).max((u.1 - v.1).abs());
                }
            }
        }
        assert!(worst < 1e-3, "columns differ by {worst}");
    }

    /// A tilted path through `apply_path_axis`: the feed cuts the groove, and rapids are checked along the axis.
    #[test]
    fn tilted_path_cuts_and_checks_rapids_along_the_axis() {
        let mut tool = Tool::new(1, ToolKind::FlatEndmill, 10.0, 60.0);
        tool.overall_length = Some(70.0);
        let mut d = Dexels::from_box([0.0, 0.0, 0.0], [40.0, 40.0, 20.0], 0.2).unwrap();
        let before = d.volume();
        let at = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
        let path = Toolpath {
            moves: vec![
                Move::Rapid { to: at(10.0, -10.0, 10.0) },
                Move::Feed { to: at(10.0, -10.0, 10.0), feed: 100.0 },
                Move::Feed { to: at(30.0, -10.0, 10.0), feed: 500.0 },
            ],
        };
        let rep = d.apply_path_axis(&path, &tool, [0.0, 1.0, 0.0]);
        let expected = (2.0 * 5.0 * 20.0 + PI * 25.0) * 40.0;
        let got = before - d.volume();
        assert!((got - expected).abs() / expected < 0.01, "removed {got}, expected {expected}");
        assert!((rep.removed_volume - got).abs() < 1e-6 * got);
        // The path starts with its positioning move: no rapid in it, so no collision.
        assert_eq!(rep.rapid_collision_count, 0, "{rep:?}");
        // Into fresh material along the axis: a collision; across above the block: none.
        let mut fresh = Dexels::from_box([0.0, 0.0, 0.0], [40.0, 40.0, 20.0], 0.2).unwrap();
        let rapid =
            |a: [f64; 3], b: [f64; 3]| Toolpath { moves: vec![Move::Rapid { to: at(a[0], a[1], a[2]) }, Move::Rapid { to: at(b[0], b[1], b[2]) }] };
        // The tool (70 long, along +Y) starts clear of the block, its tip at y = -80, and runs along its axis toward it:
        // it first touches the block's face (y = 0) when the tip is at y = -70.
        let into = fresh.apply_path_axis(&rapid([20.0, -80.0, 10.0], [20.0, -5.0, 10.0]), &tool, [0.0, 1.0, 0.0]);
        assert_eq!(into.rapid_collision_count, 1, "{into:?}");
        assert!((into.rapid_collisions[0].at[1] + 70.0).abs() < 0.5, "{into:?}");
        assert_eq!(fresh.apply_path_axis(&rapid([-30.0, -30.0, 40.0], [60.0, -30.0, 40.0]), &tool, [0.0, 1.0, 0.0]).rapid_collision_count, 0);
        // An upright axis is `apply_path`.
        let (mut a, mut b) = (block(0.25), block(0.25));
        let up = Toolpath {
            moves: vec![
                Move::Rapid { to: at(5.0, 10.0, 15.0) },
                Move::Feed { to: at(5.0, 10.0, 6.0), feed: 100.0 },
                Move::Feed { to: at(15.0, 10.0, 6.0), feed: 100.0 },
            ],
        };
        let t3 = Tool::new(1, ToolKind::FlatEndmill, 6.0, 10.0);
        assert_eq!(a.apply_path(&up, &t3), b.apply_path_axis(&up, &t3, [0.0, 0.0, 2.0]));
        // A zero or non-finite axis skips everything.
        assert_eq!(b.apply_path_axis(&up, &t3, [0.0; 3]).skipped_moves, 3);
        assert_eq!(b.apply_path_axis(&up, &t3, [f64::NAN, 0.0, 1.0]).skipped_moves, 3);
    }

    /// The shank test turned by 90 degrees: a tool lying along +Y, its 5 mm of flutes (radius 2) cut at x through the
    /// block, the shank (radius 4) above them. With the flutes at y 5..10 the shank lies in the block (y 10..20) and
    /// collides; with them at y 15..20 the shank is outside the block (y > 20) and does not. Only the flutes cut.
    #[test]
    fn tilted_shank_touching_material_at_feed_is_a_collision_and_does_not_cut() {
        let mut tool = Tool::new(1, ToolKind::FlatEndmill, 4.0, 5.0);
        tool.overall_length = Some(30.0);
        tool.shank_diameter = Some(8.0);
        let run =
            |y: f64| Toolpath { moves: vec![Move::Rapid { to: Vec3::new(-6.0, y, 5.0) }, Move::Feed { to: Vec3::new(26.0, y, 5.0), feed: 500.0 }] };
        // Flutes: z 3..7 (4 wide), y length 5, x through the block (20): 400 mm3.
        let expected = 4.0 * 5.0 * 20.0;
        let mut d = block(0.25);
        let rep = d.apply_path_axis(&run(5.0), &tool, [0.0, 1.0, 0.0]);
        assert!(rep.shank_collision_count >= 1, "{rep:?}");
        assert!((rep.removed_volume - expected).abs() / expected < 0.05, "only the flutes cut: {} vs {expected}", rep.removed_volume);
        let mut d = block(0.25);
        let rep = d.apply_path_axis(&run(15.0), &tool, [0.0, 1.0, 0.0]);
        assert_eq!(rep.shank_collision_count, 0, "{rep:?}");
        assert!((rep.removed_volume - expected).abs() / expected < 0.05, "{} vs {expected}", rep.removed_volume);
    }

    #[test]
    #[ignore]
    fn benchmark_tilted_roughing_path() {
        // The same path as the upright benchmark with a ball cutter tilted by 36.9 degrees (axis (0, 0.6, 0.8)).
        let mut d = Dexels::from_box([0.0, 0.0, 0.0], [100.0, 60.0, 10.0], 0.4).unwrap();
        let tool = Tool::new(1, ToolKind::BallEndmill, 12.0, 20.0);
        let mut moves = vec![Move::Rapid { to: Vec3::new(10.0, 30.0, 12.0) }];
        for k in 0..2000 {
            let cx = 10.0 + 80.0 * f64::from(k) / 2000.0;
            for i in 0..=25 {
                let a = TAU * f64::from(i) / 25.0;
                moves.push(Move::Feed { to: Vec3::new(cx + 3.0 * det::cos(a), 30.0 + 3.0 * det::sin(a), 6.0), feed: 1000.0 });
            }
        }
        let start = std::time::Instant::now();
        let rep = d.apply_path_axis(&Toolpath { moves }, &tool, [0.0, 0.6, 0.8]);
        println!("tilted dexel benchmark: {:?}, removed {:.0} mm3", start.elapsed(), rep.removed_volume);
    }

    #[test]
    #[ignore]
    fn benchmark_roughing_path() {
        // 2000 trochoidal circles (r 3) of 25 chords each: 50 000 feed moves, tool r 6, cell 0.4.
        let mut d = Dexels::from_box([0.0, 0.0, 0.0], [100.0, 60.0, 10.0], 0.4).unwrap();
        let tool = Tool::new(1, ToolKind::FlatEndmill, 12.0, 20.0);
        let mut moves = vec![Move::Rapid { to: Vec3::new(10.0, 30.0, 12.0) }];
        for k in 0..2000 {
            let cx = 10.0 + 80.0 * f64::from(k) / 2000.0;
            for i in 0..=25 {
                let a = TAU * f64::from(i) / 25.0;
                moves.push(Move::Feed { to: Vec3::new(cx + 3.0 * det::cos(a), 30.0 + 3.0 * det::sin(a), 6.0), feed: 1000.0 });
            }
        }
        let start = std::time::Instant::now();
        let rep = d.apply_path(&Toolpath { moves }, &tool);
        println!("dexel benchmark: {:?}, removed {:.0} mm3", start.elapsed(), rep.removed_volume);
    }

    /// The surface of regions that tile the grid is the surface of the grid: the same area by direction (the faces are cut at the
    /// regions' edges), and the fingerprint of a region changes when a column in it is cut and not otherwise.
    #[test]
    fn surface_regions_add_up_to_the_whole_surface() {
        let mut d = Dexels::from_box([0.0, 0.0, 0.0], [20.0, 12.0, 10.0], 0.25).unwrap();
        d.cut_segment(&flat(3.0), [4.0, 6.0, 6.0], [16.0, 6.0, 6.0]);
        let area = |m: &SurfaceMesh| {
            let mut by = [0.0f64; 6];
            for (q, n) in m.positions.as_chunks::<4>().0.iter().zip(m.normals.as_chunks::<4>().0.iter()) {
                let k = (0..3).find(|&i| n[0][i] != 0.0).unwrap_or(0) * 2 + usize::from(n[0][(0..3).find(|&i| n[0][i] != 0.0).unwrap_or(0)] < 0.0);
                let (u, v) = ([q[1][0] - q[0][0], q[1][1] - q[0][1], q[1][2] - q[0][2]], [q[3][0] - q[0][0], q[3][1] - q[0][1], q[3][2] - q[0][2]]);
                let cr = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
                by[k] += f64::from(cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt();
            }
            by
        };
        let whole = area(&d.surface_mesh());
        let (nx, ny) = d.size();
        let mut sum = [0.0f64; 6];
        for ys in [0..17, 17..ny] {
            for xs in [0..13, 13..50, 50..nx] {
                let part = area(&d.surface_mesh_region(xs, ys.clone(), usize::MAX));
                for (s, p) in sum.iter_mut().zip(part) {
                    *s += p;
                }
            }
        }
        for (w, s) in whole.iter().zip(sum) {
            assert!((w - s).abs() < 1e-3 * w.max(1.0), "{w} vs {s}");
        }
        let before = d.region_signature(0..40, 0..ny);
        let far = d.region_signature(60..nx, 0..ny);
        d.cut_segment(&flat(1.0), [8.0, 6.0, 3.0], [9.0, 6.0, 3.0]);
        assert_ne!(before, d.region_signature(0..40, 0..ny));
        assert_eq!(far, d.region_signature(60..nx, 0..ny));
    }

    #[test]
    fn a_touch_probe_is_a_ball_on_a_stylus_that_cannot_cut_or_drill() {
        let mut probe = Tool::new(9, ToolKind::Probe, 4.0, 30.0);
        probe.shank_diameter = Some(3.0);
        probe.overall_length = Some(50.0);
        probe.validate().unwrap();
        // The ball is round: its tip is at height 0 and it is as wide as its diameter at the radius above.
        let shape = ToolShape::of(&probe).unwrap();
        assert!((shape.rmax - 2.0).abs() < 1e-9);
        assert!((shape.height - 50.0).abs() < 1e-9);
        assert!(crate::params::mills(&probe).is_err());
        assert!(crate::drill::check_tool(&probe, crate::CycleKind::Drill).is_err());
        let json = serde_json::to_string(&probe).unwrap();
        assert!(json.contains("\"kind\":\"probe\""));
        let back: Tool = serde_json::from_str(&json).unwrap();
        assert_eq!(back, probe);
    }
}
