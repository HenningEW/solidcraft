//! A test-only simulation of a turning path on a grid of the plane of the planner (x along the axis
//! towards the chuck, y the signed radius): the stock is a set of cells, the tool is its nose (a disc
//! of the corner radius) and the wedge of its two cutting edges. A feed removes the cells under the
//! tool; every move is checked against what is still there. It reads only the finished path (the
//! imaginary tip, from which the nose centre follows) and the part's profile, so it does not share
//! the planner's own geometry.

use cad_values::{Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::path::{Move, Toolpath, arc_sweep_xz};
use crate::turn_geom::Frame;
use crate::turn_profile::{ProfileSeg, Rect};
use crate::turn_tool::{TurnSide, Wedge, tip_direction};

const CELL: f64 = 0.1;

pub(crate) struct Sim {
    frame: Frame,
    x0: f64,
    y0: f64,
    nx: usize,
    ny: usize,
    cells: Vec<bool>,
    part: Vec<[Vec2; 2]>,
    wedge: Wedge,
    shift: Vec2,
    pub(crate) log: Vec<String>,
}

impl Sim {
    pub(crate) fn new(stock: Rect, part: &[Vec<ProfileSeg>], side: TurnSide, chuck_at_max_z: bool, wedge: Wedge, orientation: u8) -> Sim {
        let frame = Frame::new(side, chuck_at_max_z);
        let a = frame.to_plane(stock.r0, stock.z0);
        let b = frame.to_plane(stock.r1, stock.z1);
        let (xl, xh, yl, yh) = (a.x.min(b.x), a.x.max(b.x), a.y.min(b.y), a.y.max(b.y));
        let nx = ((xh - xl) / CELL).ceil() as usize + 1;
        let ny = ((yh - yl) / CELL).ceil() as usize + 1;
        let mut cells = vec![false; nx * ny];
        for i in 0..nx {
            for j in 0..ny {
                let (x, y) = (xl + (i as f64 + 0.5) * CELL, yl + (j as f64 + 0.5) * CELL);
                cells[i * ny + j] = x < xh && y < yh;
            }
        }
        let part = part.iter().flatten().map(|s| [frame.to_plane(s.from[0], s.from[1]), frame.to_plane(s.to[0], s.to[1])]).collect();
        let (dr, dz) = tip_direction(orientation);
        let shift = Vec2::new(frame.cz * dz, frame.s * dr) * wedge.rho;
        Sim { frame, x0: xl, y0: yl, nx, ny, cells, part, wedge, shift, log: Vec::new() }
    }

    pub(crate) fn inside_part(&self, p: Vec2) -> bool {
        let mut n = 0;
        for [a, b] in &self.part {
            if (a.y > p.y) != (b.y > p.y) {
                let x = a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x);
                if x > p.x {
                    n += 1;
                }
            }
        }
        n % 2 == 1
    }

    pub(crate) fn signed(&self, p: Vec2) -> f64 {
        let mut best = f64::INFINITY;
        for [a, b] in &self.part {
            let d = *b - *a;
            let t = if d.len2() > 0.0 { ((p - *a).dot(d) / d.len2()).clamp(0.0, 1.0) } else { 0.0 };
            best = best.min(p.dist(*a + d * t));
        }
        if self.inside_part(p) { -best } else { best }
    }

    fn cell_centre(&self, i: usize, j: usize) -> Vec2 {
        Vec2::new(self.x0 + (i as f64 + 0.5) * CELL, self.y0 + (j as f64 + 0.5) * CELL)
    }

    /// Whether `q` is under the tool with its nose centre at `c`: the nose disc or the wedge of its edges.
    fn under_tool(&self, c: Vec2, q: Vec2) -> bool {
        let v = q - c;
        if v.len() <= self.wedge.rho {
            return true;
        }
        if self.wedge.round {
            return false;
        }
        let (u, w) = (Vec2::new(self.wedge.lo.cos_(), self.wedge.lo.sin_()), Vec2::new(self.wedge.hi.cos_(), self.wedge.hi.sin_()));
        let det = u.x * w.y - u.y * w.x;
        if det.abs() < 1e-9 {
            return false;
        }
        let a = (v.x * w.y - v.y * w.x) / det;
        let b = (u.x * v.y - u.y * v.x) / det;
        let reach = self.wedge.edge.min(8.0);
        a >= -1e-9 && b >= -1e-9 && a <= reach && b <= reach
    }

    fn cells_under(&self, c: Vec2) -> Vec<(usize, usize)> {
        let reach = self.wedge.edge.min(8.0);
        let (u, w) = (Vec2::new(self.wedge.lo.cos_(), self.wedge.lo.sin_()), Vec2::new(self.wedge.hi.cos_(), self.wedge.hi.sin_()));
        let mut pts = vec![c + Vec2::new(self.wedge.rho, self.wedge.rho), c - Vec2::new(self.wedge.rho, self.wedge.rho)];
        if !self.wedge.round {
            pts.extend([c + u * reach, c + w * reach, c + (u + w) * reach]);
        }
        let (xl, xh) = pts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.x), a.1.max(p.x)));
        let (yl, yh) = pts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.y), a.1.max(p.y)));
        let (i0, i1) = (((xl - self.x0) / CELL).floor().max(0.0) as usize, ((xh - self.x0) / CELL).ceil().max(0.0) as usize);
        let (j0, j1) = (((yl - self.y0) / CELL).floor().max(0.0) as usize, ((yh - self.y0) / CELL).ceil().max(0.0) as usize);
        let mut out = Vec::new();
        for i in i0..=i1.min(self.nx - 1) {
            for j in j0..=j1.min(self.ny - 1) {
                if self.cells[i * self.ny + j] && self.under_tool(c, self.cell_centre(i, j)) {
                    out.push((i, j));
                }
            }
        }
        out
    }

    /// The material a tool at `c` stands in, shrunk by 0.06 mm at the edge of the tool.
    fn material_under(&self, c: Vec2) -> Option<Vec2> {
        for (i, j) in self.cells_under(c) {
            {
                let q = self.cell_centre(i, j);
                // A cell that only grazes the tool does not count.
                let v = q - c;
                if v.len() < self.wedge.rho - 0.06 || (!self.wedge.round && v.len() > self.wedge.rho + 0.06 && self.deep(c, q)) {
                    return Some(q);
                }
            }
        }
        None
    }

    /// Whether `q` lies 0.2 mm inside the wedge (thinner slivers at its edge are the cone a lean of the edge leaves).
    fn deep(&self, c: Vec2, q: Vec2) -> bool {
        [Vec2::new(0.2, 0.0), Vec2::new(-0.2, 0.0), Vec2::new(0.0, 0.2), Vec2::new(0.0, -0.2)].iter().all(|d| self.under_tool(c, q + *d))
    }

    fn remove(&mut self, c: Vec2) {
        for (i, j) in self.cells_under(c) {
            self.cells[i * self.ny + j] = false;
        }
    }

    fn centre(&self, tip: Vec3) -> Vec2 {
        let (x, y) = (self.frame.cz * tip.z, self.frame.s * tip.x);
        Vec2::new(x, y) - self.shift
    }

    /// Runs `path`. A rapid whose tool touches material, and a feed whose nose comes closer to the
    /// part than `rho + allowance - 0.03` or whose wedge enters the part by more than 0.03, are logged.
    pub(crate) fn run(&mut self, path: &Toolpath, allowance: f64, wedge_checked: bool) {
        let mut at: Option<Vec3> = None;
        for (n, m) in path.moves.iter().enumerate() {
            let samples: Vec<Vec3> = match *m {
                Move::Rapid { to } | Move::Feed { to, .. } => match at {
                    Some(a) => {
                        let k = ((a.dist(to) / 0.1).ceil() as usize).clamp(1, 20000);
                        (1..=k).map(|i| a.lerp(to, i as f64 / k as f64)).collect()
                    }
                    None => vec![to],
                },
                Move::ArcXz { to, center, ccw, .. } => match at {
                    Some(a) => {
                        let sweep = arc_sweep_xz(a, to, center, ccw);
                        let (u, rad) = (Vec2::new(a.x, a.z) - center, Vec2::new(a.x, a.z).dist(center));
                        let k = ((rad * sweep.abs() / 0.1).ceil() as usize).clamp(1, 20000);
                        (1..=k)
                            .map(|i| {
                                let p = center + Vec2::from_angle(u.angle() + sweep * i as f64 / k as f64) * rad;
                                Vec3::new(p.x, 0.0, p.y)
                            })
                            .collect()
                    }
                    None => vec![to],
                },
                _ => continue,
            };
            let is_rapid = matches!(m, Move::Rapid { .. });
            for s in samples {
                let c = self.centre(s);
                if is_rapid {
                    if at.is_some()
                        && let Some(q) = self.material_under(c)
                    {
                        self.log.push(format!("move {n}: a rapid to r {:.2} z {:.2} (plane x {:.2} y {:.2}) touches material at x {:.2} y {:.2}", s.x, s.z, c.x, c.y, q.x, q.y));
                        break;
                    }
                } else if at.is_some() {
                    let d = self.signed(c);
                    if d < self.wedge.rho + allowance - 0.03 {
                        self.log.push(format!("move {n}: a feed to r {:.2} z {:.2} (plane x {:.2} y {:.2}) is {d:.3} from the part, wanted {:.3}", s.x, s.z, c.x, c.y, self.wedge.rho + allowance));
                        break;
                    }
                    if wedge_checked
                        && !self.wedge.round
                        && let Some(q) = self.wedge_in_part(c)
                    {
                        self.log.push(format!("move {n}: a feed to r {:.2} z {:.2}: the wedge enters the part at x {:.2} y {:.2}", s.x, s.z, q.x, q.y));
                        break;
                    }
                }
                if !is_rapid {
                    self.remove(c);
                }
            }
            if let Some(t) = m.target() {
                at = Some(t);
            }
        }
    }

    fn wedge_in_part(&self, c: Vec2) -> Option<Vec2> {
        let (u, w) = (Vec2::new(self.wedge.lo.cos_(), self.wedge.lo.sin_()), Vec2::new(self.wedge.hi.cos_(), self.wedge.hi.sin_()));
        let reach = self.wedge.edge.min(8.0);
        for dir in [u, w] {
            for k in 1..=40 {
                let p = c + dir * (reach * f64::from(k) / 40.0);
                if self.signed(p) < -0.03 {
                    return Some(p);
                }
            }
        }
        None
    }

    /// Cells of material left farther from the part than `beyond`.
    pub(crate) fn left_beyond(&self, beyond: f64) -> usize {
        let mut n = 0;
        for i in 0..self.nx {
            for j in 0..self.ny {
                if self.cells[i * self.ny + j] && self.signed(self.cell_centre(i, j)) > beyond {
                    n += 1;
                }
            }
        }
        n
    }
}

trait Trig {
    fn cos_(self) -> f64;
    fn sin_(self) -> f64;
}

impl Trig for f64 {
    fn cos_(self) -> f64 {
        cad_geom::det::cos(self)
    }
    fn sin_(self) -> f64 {
        cad_geom::det::sin(self)
    }
}
