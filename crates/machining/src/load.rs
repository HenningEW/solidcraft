//! What a toolpath asks of the cutter: the path is run through a picture of the material, and at
//! every step the arc of the cutter that stands in uncut material is measured (the engagement angle).
//! From that angle follow the mean chip thickness and the feed that holds it constant:
//!
//! `hm = fz * (1 - cos a) / a`
//!
//! The feed an operation is given counts at half immersion (90°), the usual basis of cutting data.

use std::collections::VecDeque;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use cad_values::{Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::offset::Shape;
use crate::path::{Move, Toolpath, arc_sweep};
use crate::piece::Piece;
use crate::{CamError, Result};
use cad_geom::det::DetMath;

/// Most cells of the material picture.
const MAX_CELLS: f64 = 16.0e6;
/// Most steps one path is measured at.
const MAX_STEPS: f64 = 20.0e6;
/// Rim points looked at per full turn.
const RIM: usize = 720;
/// Below this angle the cutter counts as running free (radians).
pub(crate) const FREE: f64 = 0.05;

/// The mean chip thickness for a feed per tooth `fz` at engagement angle `angle` (radians).
pub fn mean_chip(fz: f64, angle: f64) -> f64 {
    if angle > 1e-6 { fz * (1.0 - angle.min(PI).det_cos()) / angle.min(PI) } else { 0.0 }
}

/// What to multiply the feed for half immersion by, so the mean chip stays the same at `angle`. The
/// thickest chip then grows as the angle gets smaller; `thickest` (in feeds per tooth) bounds it.
pub fn feed_factor(angle: f64, thickest: f64) -> f64 {
    let at = mean_chip(1.0, angle);
    let mean = if at > 1e-6 { mean_chip(1.0, FRAC_PI_2) / at } else { f64::INFINITY };
    mean.min(thickest / angle.min(FRAC_PI_2).det_sin().max(1e-9))
}

/// The engagement angle (radians) of a straight cut `ae` wide with a cutter of `radius`.
pub fn engagement_for(ae: f64, radius: f64) -> f64 {
    (1.0 - ae / radius).clamp(-1.0, 1.0).det_acos()
}

/// The load of a whole path.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LoadReport {
    /// Largest engagement angle at full depth (radians).
    pub peak: f64,
    /// Share of the way at full depth the cutter runs free (0 to 1).
    pub free: f64,
    /// Share of the pocket left uncut, corners the tool cannot reach included (0 to 1).
    pub left: f64,
    /// Time the path takes (minutes), slowed in curves when the machine's acceleration is known.
    pub minutes: f64,
}

/// The material of one pocket as cells: `true` is uncut.
#[derive(Clone)]
pub(crate) struct Stock {
    min: Vec2,
    cell: f64,
    nx: usize,
    ny: usize,
    full: Vec<bool>,
}

impl Stock {
    pub(crate) fn new(shape: &Shape, radius: f64) -> Result<Stock> {
        let (min, max) = shape.bounds();
        let size = max - min;
        if !(size.x > 0.0) || !(size.y > 0.0) || !size.is_finite() {
            return Err(CamError::Invalid("the pocket has no size".into()));
        }
        let cell = (radius / 80.0).max((size.x * size.y / MAX_CELLS).sqrt());
        let (nx, ny) = ((size.x / cell).ceil() as usize + 1, (size.y / cell).ceil() as usize + 1);
        let mut full = vec![false; nx * ny];
        // Row by row: between the outline's crossings lies material (even-odd).
        let lines = shape.polylines(cell * 0.25);
        let mut cross: Vec<Vec<f64>> = vec![Vec::new(); ny];
        for line in &lines {
            for (a, b) in line.iter().zip(line.iter().cycle().skip(1)) {
                let (lo, hi) = if a.y < b.y { (a, b) } else { (b, a) };
                let first = ((lo.y - min.y) / cell - 0.5).ceil().max(0.0) as usize;
                for (j, row) in cross.iter_mut().enumerate().skip(first) {
                    let y = min.y + (j as f64 + 0.5) * cell;
                    if y >= hi.y {
                        break;
                    }
                    if y >= lo.y {
                        row.push(lo.x + (hi.x - lo.x) * (y - lo.y) / (hi.y - lo.y));
                    }
                }
            }
        }
        for (row, cells) in cross.iter_mut().zip(full.chunks_mut(nx)) {
            row.sort_by(f64::total_cmp);
            for pair in row.as_chunks::<2>().0 {
                let at = |x: f64| (((x - min.x) / cell - 0.5).ceil().max(0.0) as usize).min(nx);
                let (a, b) = (at(pair[0]), at(pair[1]));
                if a < b {
                    cells[a..b].fill(true);
                }
            }
        }
        Ok(Stock { min, cell, nx, ny, full })
    }

    pub(crate) fn at(&self, p: Vec2) -> bool {
        let (x, y) = ((p.x - self.min.x) / self.cell, (p.y - self.min.y) / self.cell);
        x >= 0.0 && y >= 0.0 && (x as usize) < self.nx && (y as usize) < self.ny && self.full[y as usize * self.nx + x as usize]
    }

    /// Takes away what a cutter of radius `r` at `c` covers.
    pub(crate) fn cut(&mut self, c: Vec2, r: f64) {
        let (cx, cy) = ((c.x - self.min.x) / self.cell - 0.5, (c.y - self.min.y) / self.cell - 0.5);
        let r = r / self.cell;
        let first = (cy - r).ceil().max(0.0) as usize;
        for j in first..self.ny {
            let dy = j as f64 - cy;
            if dy > r {
                break;
            }
            let half = (r * r - dy * dy).max(0.0).sqrt();
            let (a, b) = ((cx - half).ceil().max(0.0) as usize, (cx + half).floor() + 1.0);
            let b = (b.max(0.0) as usize).min(self.nx);
            if a < b {
                self.full[j * self.nx + a..j * self.nx + b].fill(false);
            }
        }
    }

    /// Keeps only the cells whose middle `is` true for.
    pub(crate) fn keep(&mut self, mut is: impl FnMut(Vec2) -> bool) {
        for j in 0..self.ny {
            for i in 0..self.nx {
                if self.full[j * self.nx + i] {
                    let p = self.min + Vec2::new((i as f64 + 0.5) * self.cell, (j as f64 + 0.5) * self.cell);
                    self.full[j * self.nx + i] = is(p);
                }
            }
        }
    }

    /// The same material mirrored at the X axis.
    pub(crate) fn mirrored(&self) -> Stock {
        let mut full = Vec::with_capacity(self.full.len());
        for row in self.full.chunks(self.nx).rev() {
            full.extend_from_slice(row);
        }
        Stock { min: Vec2::new(self.min.x, -(self.min.y + self.ny as f64 * self.cell)), full, ..*self }
    }

    /// How far it is from `p` to the nearest uncut material, at most `most`.
    pub(crate) fn distance(&self, p: Vec2, most: f64) -> f64 {
        let (cx, cy) = ((p.x - self.min.x) / self.cell - 0.5, (p.y - self.min.y) / self.cell - 0.5);
        let reach = most / self.cell;
        let mut best = reach * reach;
        let first = (cy - reach).ceil().max(0.0) as usize;
        for j in first..self.ny {
            let dy = j as f64 - cy;
            if dy > reach {
                break;
            }
            if dy * dy >= best {
                continue;
            }
            let half = (best - dy * dy).sqrt();
            let (a, b) = ((cx - half).ceil().max(0.0) as usize, (((cx + half).floor() + 1.0).max(0.0) as usize).min(self.nx));
            for i in a..b.max(a) {
                if self.full[j * self.nx + i] {
                    let dx = i as f64 - cx;
                    best = best.min(dx * dx + dy * dy);
                }
            }
        }
        best.sqrt() * self.cell
    }

    /// Whether uncut material stands anywhere under a disc.
    pub(crate) fn touches(&self, c: Vec2, r: f64) -> bool {
        (0..=4).any(|ring| {
            let d = r * f64::from(ring) / 4.0;
            (0..48).any(|k| self.at(c + Vec2::from_angle(f64::from(k) * TAU / 48.0) * d))
        })
    }

    /// The edge of the uncut material as a shape (outer loops counter-clockwise, holes clockwise), the staircase of
    /// the cells straightened to within `tol`; `None` where nothing stands.
    pub(crate) fn shape(&self, tol: f64) -> Result<Option<Shape>> {
        use std::collections::BTreeMap;
        let n = self.nx + 1;
        let node = |i: usize, j: usize| j * n + i;
        let full =
            |i: i64, j: i64| i >= 0 && j >= 0 && (i as usize) < self.nx && (j as usize) < self.ny && self.full[j as usize * self.nx + i as usize];
        // Directed edges with the material on the left.
        // Ordered: the loops start where the node numbers say, not where a hash happens to put them (the same model, the same plan).
        let mut next: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for j in 0..self.ny {
            for i in 0..self.nx {
                if !self.full[j * self.nx + i] {
                    continue;
                }
                let (ii, jj) = (i as i64, j as i64);
                if !full(ii, jj - 1) {
                    next.entry(node(i, j)).or_default().push(node(i + 1, j));
                }
                if !full(ii + 1, jj) {
                    next.entry(node(i + 1, j)).or_default().push(node(i + 1, j + 1));
                }
                if !full(ii, jj + 1) {
                    next.entry(node(i + 1, j + 1)).or_default().push(node(i, j + 1));
                }
                if !full(ii - 1, jj) {
                    next.entry(node(i, j + 1)).or_default().push(node(i, j));
                }
            }
        }
        let point = |k: usize| self.min + Vec2::new((k % n) as f64 * self.cell, (k / n) as f64 * self.cell);
        let mut loops: Vec<Vec<Piece>> = Vec::new();
        let starts: Vec<usize> = next.keys().copied().collect();
        for start in starts {
            while next.get(&start).is_some_and(|v| !v.is_empty()) {
                let mut ring = vec![start];
                let mut at = start;
                let mut came = start;
                while let Some(options) = next.get_mut(&at) {
                    if options.is_empty() {
                        break;
                    }
                    // At a vertex with two ways out, the one that turns right keeps the loops apart (cells touching at a corner).
                    let heading = point(at) - point(came);
                    let pick = (0..options.len())
                        .min_by(|a, b| {
                            let turn = |o: usize| {
                                let d = point(options[o]) - point(at);
                                heading.x * d.y - heading.y * d.x
                            };
                            turn(*a).total_cmp(&turn(*b))
                        })
                        .unwrap_or(0);
                    let to = options.swap_remove(pick);
                    came = at;
                    at = to;
                    if at == start {
                        break;
                    }
                    ring.push(at);
                    if ring.len() > 4_000_000 {
                        return Ok(None);
                    }
                }
                if at != start || ring.len() < 4 {
                    continue;
                }
                let pts: Vec<Vec2> = ring.iter().map(|k| point(*k)).collect();
                let pts = simplify_ring(&pts, tol);
                let area: f64 = pts.iter().zip(pts.iter().cycle().skip(1)).map(|(a, b)| a.x * b.y - b.x * a.y).sum::<f64>() * 0.5;
                if pts.len() >= 3 && area.abs() > 20.0 * self.cell * self.cell {
                    loops.push(pts.iter().zip(pts.iter().cycle().skip(1)).take(pts.len()).map(|(a, b)| Piece::Line { a: *a, b: *b }).collect());
                }
            }
        }
        Ok(if loops.is_empty() { None } else { Some(Shape::from_loops(loops)) })
    }

    /// The uncut area (mm²).
    pub(crate) fn area(&self) -> f64 {
        self.count() as f64 * self.cell * self.cell
    }

    pub(crate) fn count(&self) -> usize {
        self.full.iter().filter(|c| **c).count()
    }
}

/// What the machine can do, as far as the toolpath has to know.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Limits {
    /// Fastest programmed feed (mm/min).
    pub max_feed: Option<f64>,
    /// Acceleration of the axes (mm/s²).
    pub acceleration: Option<f64>,
    /// The spindle's power limits the engagement: where the cutter stands deeper in the material than planned, the feed
    /// is lowered for the power (the cut's width times the feed), not only for the force.
    pub power_bound: bool,
}

impl Limits {
    /// The fastest feed (mm/min) the axes can hold on a circle of `radius` (mm).
    pub fn on_circle(&self, radius: f64) -> f64 {
        self.acceleration.map_or(f64::INFINITY, |a| (a * radius).sqrt() * 60.0)
    }

    pub fn cap(&self, feed: f64) -> f64 {
        self.max_feed.map_or(feed, |m| feed.min(m))
    }
}

/// How deep the cutter stands in `material` along `path` at the depth `z`: the largest engagement angle
/// (radians) and the share of the cutting way on which it is more than `limit`.
pub fn deepest_engagement(path: &Toolpath, material: &[cad_values::Region2], tool: &crate::Tool, z: f64, limit: f64) -> Result<(f64, f64)> {
    let shape = Shape::from_regions(material, 0.01)?;
    let (angles, report) = measure(path, &shape, tool.radius(), &[z])?;
    let (mut over, mut way, mut pos) = (0.0, 0.0, None::<Vec3>);
    for (m, angle) in path.moves.iter().zip(&angles) {
        let Some(to) = m.target() else { continue };
        let from = pos.replace(to);
        if let (Some(angle), Some(from)) = (angle, from) {
            let length = from.dist(to);
            way += length;
            if *angle > limit {
                over += length;
            }
        }
    }
    Ok((report.peak, if way > 0.0 { over / way } else { 0.0 }))
}

/// The engagement of every move of `path` (radians, the largest along the move): `None` for rapids and
/// for moves that are not level at a cutting depth. `shape` is the material, down to every depth.
pub(crate) fn measure(path: &Toolpath, shape: &Shape, radius: f64, levels: &[f64]) -> Result<(Vec<Option<f64>>, LoadReport)> {
    measure_in(path, &Stock::new(shape, radius)?, radius, levels)
}

/// [`measure`] in material that is given as cells, the same at every level.
pub(crate) fn measure_in(path: &Toolpath, fresh: &Stock, radius: f64, levels: &[f64]) -> Result<(Vec<Option<f64>>, LoadReport)> {
    let whole = fresh.count().max(1);
    let step = radius / 40.0;
    // The cutter is measured against material it has not touched for this many steps: right at the
    // rim the last cut is too close to tell from the cutter itself.
    const LAG: usize = 6;
    let total: f64 = path.stats().cut_length;
    if !(total / step <= MAX_STEPS) {
        return Err(CamError::TooLarge("the toolpath is too long to check its load".into()));
    }
    let mut out: Vec<Option<f64>> = vec![None; path.moves.len()];
    let mut report = LoadReport::default();
    let (mut free, mut way) = (0.0, 0.0);
    let rim: Vec<Vec2> = (0..RIM).map(|i| Vec2::from_angle(i as f64 * TAU / RIM as f64)).collect();
    for &z in levels {
        let mut s = fresh.clone();
        let mut lag: VecDeque<Vec2> = VecDeque::new();
        let mut pos: Option<Vec3> = None;
        for (i, m) in path.moves.iter().enumerate() {
            let Some(to) = m.target() else { continue };
            let Some(from) = pos.replace(to) else { continue };
            // Only what reaches this depth cuts here.
            if from.z.min(to.z) > z + 0.3 * radius || from.z.max(to.z) < z - 1e-6 || matches!(m, Move::Rapid { .. }) {
                continue;
            }
            let level = (from.z - z).abs() < 1e-6 && (to.z - z).abs() < 1e-6;
            let (a, b) = (Vec2::new(from.x, from.y), Vec2::new(to.x, to.y));
            let (length, at): (f64, Box<dyn Fn(f64) -> (Vec2, Vec2)>) = match *m {
                Move::Arc { center, ccw, .. } => {
                    let (start, sweep) = (a - center, arc_sweep(from, to, center, ccw));
                    let turn = sweep.signum();
                    let (r, a0) = (start.len(), start.angle());
                    (
                        r * sweep.abs(),
                        Box::new(move |t| {
                            let u = Vec2::from_angle(a0 + sweep * t);
                            (center + u * r, u.perp() * turn)
                        }),
                    )
                }
                _ => {
                    let d = b - a;
                    let u = if d.len() > 1e-12 { d * (1.0 / d.len()) } else { Vec2::new(0.0, 0.0) };
                    (d.len(), Box::new(move |t| (a.lerp(b, t), u)))
                }
            };
            if !level {
                // The last turn of a way down leaves a wedge thinner than this on the floor: the level
                // turn after it takes it without a load worth counting.
                let n = (length / (4.0 * step)).ceil().max(1.0) as usize;
                for k in 0..=n {
                    let t = k as f64 / n as f64;
                    if (from.z + (to.z - from.z) * t - z).abs() <= 0.3 * radius {
                        s.cut(at(t).0, radius);
                    }
                }
                continue;
            }
            let n = (length / step).ceil().max(1.0) as usize;
            // On a tight loop the material of many steps ago is not what the cutter meets now.
            let bend = if let Move::Arc { center, .. } = m { a.dist(*center) } else { f64::INFINITY };
            let behind = ((0.3 * bend / step) as usize).clamp(2, LAG);
            let mut worst = 0.0_f64;
            for k in 1..=n {
                let (c, u) = at(k as f64 / n as f64);
                let hit = rim.iter().filter(|d| d.dot(u) > 0.0 && s.at(c + **d * (radius * 0.996))).count();
                let angle = hit as f64 * TAU / RIM as f64;
                worst = worst.max(angle);
                way += length / n as f64;
                if angle < FREE {
                    free += length / n as f64;
                }
                lag.push_back(c);
                while lag.len() > behind
                    && let Some(c) = lag.pop_front()
                {
                    s.cut(c, radius);
                }
            }
            out[i] = Some(worst);
            report.peak = report.peak.max(worst);
        }
        for c in lag {
            s.cut(c, radius);
        }
        report.left = report.left.max(s.count() as f64 / whole as f64);
    }
    report.free = if way > 0.0 { free / way } else { 0.0 };
    Ok((out, report))
}

/// Writes the feed of every measured move: the one that keeps the mean chip of `feed` at half
/// immersion (times `chip`, the thickest chip at most `thickest` feeds per tooth), `link` where the cutter runs free, and never more than the machine holds.
/// Where the cutter stands deeper in the material than `planned`, the chip gets thinner too, so
/// the force on the tool does not grow (see [`overload`]).
pub(crate) fn set_feeds(
    path: &mut Toolpath,
    angles: &[Option<f64>],
    feed: f64,
    (chip, thickest): (f64, f64),
    planned: f64,
    link: f64,
    limits: &Limits,
) {
    let mut pos: Option<Vec3> = None;
    for (m, angle) in path.moves.iter_mut().zip(angles) {
        let target = m.target();
        if let Some(angle) = angle {
            let wanted = if *angle < FREE { link } else { (feed * chip * feed_factor(*angle, thickest) * held(*angle, planned, limits)).min(link) };
            match m {
                Move::Feed { feed, .. } => *feed = round_feed(limits.cap(wanted)),
                Move::Arc { feed, center, .. } => {
                    let r = pos.map_or(f64::INFINITY, |p| Vec2::new(p.x, p.y).dist(*center));
                    *feed = round_feed(limits.cap(wanted).min(limits.on_circle(r)));
                }
                _ => {}
            }
        }
        pos = target.or(pos);
    }
}

/// [`overload`], and where power bounds the cut also the factor that keeps the power: the cut's width (1 - cos) times the
/// feed stays what was planned.
fn held(angle: f64, planned: f64, limits: &Limits) -> f64 {
    let force = overload(angle, planned);
    if limits.power_bound && angle > planned && planned > 0.0 {
        force.min((1.0 - planned.det_cos()) / (1.0 - angle.min(PI).det_cos()).max(1e-9))
    } else {
        force
    }
}

/// What to multiply the feed by at `angle` when the cutter was meant to stand only `planned` in the material:
/// with the force growing as `angle * hm^(1 - mc)` (mc about 0.25), a chip this much thinner keeps it.
/// A full slot planned for 60° runs at 23 % of the feed; tool makers' tables say 25 %.
pub fn overload(angle: f64, planned: f64) -> f64 {
    if angle > planned && planned > 0.0 { (planned / angle).det_powf(4.0 / 3.0) } else { 1.0 }
}

/// Feeds in steps of about 2 %, so a program does not change its `F` word for nothing.
fn round_feed(feed: f64) -> f64 {
    let step = 10.0_f64.det_powf((feed.max(1e-3)).det_log10().floor() - 1.0)
        * if feed / 10.0_f64.det_powf(feed.max(1e-3).det_log10().floor()) < 5.0 { 0.5 } else { 1.0 };
    ((feed / step).floor() * step).max(feed.min(step))
}

/// The time a path takes (minutes), rapids at `rapid` mm/min.
pub(crate) fn minutes(path: &Toolpath, rapid: f64) -> f64 {
    let s = path.stats();
    s.cut_minutes + s.rapid_length / rapid.max(1.0)
}

/// A closed ring of points with the ones taken out that lie within `tol` of the line between their neighbours.
fn simplify_ring(pts: &[Vec2], tol: f64) -> Vec<Vec2> {
    if pts.len() < 4 {
        return pts.to_vec();
    }
    // Split at the point farthest from the first, simplify the two halves (Douglas-Peucker).
    let far = (1..pts.len()).max_by(|a, b| pts[*a].dist(pts[0]).total_cmp(&pts[*b].dist(pts[0]))).unwrap_or(1);
    let mut keep = vec![false; pts.len()];
    keep[0] = true;
    keep[far] = true;
    let mut stack = vec![(0usize, far), (far, pts.len())];
    while let Some((a, b)) = stack.pop() {
        let (pa, pb) = (pts[a], pts[b % pts.len()]);
        let line = pb - pa;
        let len = line.len();
        let mut worst = (0.0, a);
        for (k, &p) in pts.iter().enumerate().take(b).skip(a + 1) {
            let d = if len < 1e-12 { p.dist(pa) } else { ((p - pa).x * line.y - (p - pa).y * line.x).abs() / len };
            if d > worst.0 {
                worst = (d, k);
            }
        }
        if worst.0 > tol && worst.1 > a {
            keep[worst.1] = true;
            stack.push((a, worst.1));
            stack.push((worst.1, b));
        }
    }
    pts.iter().zip(&keep).filter(|(_, k)| **k).map(|(p, _)| *p).collect()
}
