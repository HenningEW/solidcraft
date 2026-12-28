//! The material that is left in a setup: the height of the stock over a grid of cells. Every toolpath
//! that has run takes its share away, so the next operation knows what still stands.
//! A cutter that comes from above can leave nothing under an overhang, so one height per cell holds it all.

use cad_values::{Region2, Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::offset::Shape;
use crate::path::{Move, Toolpath, arc_sweep};
use crate::tool::{Tool, ToolKind};
use crate::{CamError, Result, invalid};
use cad_geom::det::DetMath;

/// Most cells of one field.
const MAX_CELLS: f64 = 12.0e6;
/// Most positions one path is followed at.
const MAX_STEPS: f64 = 30.0e6;

#[derive(Clone, Debug, PartialEq)]
pub struct Field {
    min: Vec2,
    cell: f64,
    nx: usize,
    ny: usize,
    top: Vec<f32>,
}

/// How far above its tip the cutter's surface is at distance `d` from the axis; `None` outside it.
fn lift(tool: &Tool, d: f64) -> Option<f64> {
    let r = tool.radius();
    if d > r {
        return None;
    }
    let round = |corner: f64| {
        let into = d - (r - corner);
        if into > 0.0 { corner - (corner * corner - into * into).max(0.0).sqrt() } else { 0.0 }
    };
    Some(match tool.kind {
        ToolKind::BallEndmill => round(r),
        ToolKind::BullEndmill => round(tool.corner_radius.unwrap_or(0.0).clamp(0.0, r)),
        ToolKind::ChamferMill | ToolKind::Drill | ToolKind::SpotDrill => {
            let full = if tool.kind == ToolKind::ChamferMill { 90.0 } else { 118.0 };
            let half = (tool.tip_angle.unwrap_or(full).clamp(1.0, 180.0) * 0.5).to_radians();
            (d - 0.5 * tool.tip_diameter.unwrap_or(0.0)).max(0.0) / half.det_tan()
        }
        _ => 0.0,
    })
}

impl Field {
    /// A block of stock from `min` to `max` (work coordinates), seen finely enough for a cutter of
    /// `radius`.
    pub fn new(min: Vec3, max: Vec3, radius: f64) -> Result<Field> {
        let size = Vec2::new(max.x - min.x, max.y - min.y);
        if !min.is_finite() || !max.is_finite() || !(size.x > 0.0) || !(size.y > 0.0) || !(max.z > min.z) {
            return invalid("the stock has no size");
        }
        if !(radius > 0.0) {
            return invalid("the cutter has no size");
        }
        let cell = (radius / 40.0).max((size.x * size.y / MAX_CELLS).sqrt());
        let (nx, ny) = ((size.x / cell).ceil().max(1.0) as usize, (size.y / cell).ceil().max(1.0) as usize);
        Ok(Field { min: Vec2::new(min.x, min.y), cell, nx, ny, top: vec![max.z as f32; nx * ny] })
    }

    /// How high the material stands at `p`: below everything outside the stock.
    pub fn height(&self, p: Vec2) -> f64 {
        let (x, y) = ((p.x - self.min.x) / self.cell, (p.y - self.min.y) / self.cell);
        if x >= 0.0 && y >= 0.0 && (x as usize) < self.nx && (y as usize) < self.ny {
            f64::from(self.top[y as usize * self.nx + x as usize])
        } else {
            f64::NEG_INFINITY
        }
    }

    /// A number that differs when the material does: to know a plan made for it again.
    pub fn digest(&self) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        [self.min.x, self.min.y, self.cell].map(f64::to_bits).hash(&mut h);
        (self.nx, self.ny).hash(&mut h);
        for v in &self.top {
            v.to_bits().hash(&mut h);
        }
        h.finish()
    }

    /// The highest material under a disc.
    pub fn highest(&self, c: Vec2, r: f64) -> f64 {
        let mut high = f64::NEG_INFINITY;
        self.rows(c, r, |row, _| high = row.iter().fold(high, |h, v| h.max(f64::from(*v))));
        high
    }

    /// The area (mm²) where material stands above `z` inside `region`.
    pub fn left_in(&self, region: &Region2, z: f64, tolerance: f64) -> Result<f64> {
        let shape = Shape::from_regions(std::slice::from_ref(region), tolerance)?;
        let mut stock = crate::load::Stock::new(&shape, self.cell * 40.0)?;
        stock.keep(|p| self.height(p) > z + 1e-3);
        Ok(stock.area())
    }

    /// The cells under a disc, row by row, each with its first index.
    fn rows(&self, c: Vec2, r: f64, mut each: impl FnMut(&[f32], usize)) {
        for (a, b, _) in self.spans(c, r) {
            each(&self.top[a..b], a);
        }
    }

    /// Runs of cells under a disc: first and last index, and how far the row is from the middle.
    fn spans(&self, c: Vec2, r: f64) -> Vec<(usize, usize, f64)> {
        let (cx, cy) = ((c.x - self.min.x) / self.cell - 0.5, (c.y - self.min.y) / self.cell - 0.5);
        let r = r / self.cell;
        let mut out = Vec::new();
        if !cx.is_finite() || !cy.is_finite() {
            return out;
        }
        for j in (cy - r).ceil().max(0.0) as usize..self.ny {
            let dy = j as f64 - cy;
            if dy > r {
                break;
            }
            let half = (r * r - dy * dy).max(0.0).sqrt();
            let (a, b) = ((cx - half).ceil().max(0.0) as usize, (((cx + half).floor() + 1.0).max(0.0) as usize).min(self.nx));
            if a < b {
                out.push((j * self.nx + a, j * self.nx + b, dy));
            }
        }
        out
    }

    /// Takes away what the cutter covers with its tip at `at`.
    fn cut(&mut self, at: Vec3, tool: &Tool, flat: bool) {
        let c = Vec2::new(at.x, at.y);
        let cx = (c.x - self.min.x) / self.cell - 0.5;
        for (a, b, dy) in self.spans(c, tool.radius()) {
            if flat {
                for v in &mut self.top[a..b] {
                    *v = v.min(at.z as f32);
                }
                continue;
            }
            for (k, v) in self.top[a..b].iter_mut().enumerate() {
                let dx = ((a + k) % self.nx) as f64 - cx;
                if let Some(up) = lift(tool, dx.det_hypot(dy) * self.cell) {
                    *v = v.min((at.z + up) as f32);
                }
            }
        }
    }

    /// Takes away what `tool` cuts along `path`.
    pub fn run(&mut self, path: &Toolpath, tool: &Tool) -> Result<()> {
        let step = (tool.radius() / 10.0).max(self.cell);
        let stats = path.stats();
        if !(stats.cut_length / step <= MAX_STEPS) {
            return Err(CamError::TooLarge("the toolpath is too long to follow its material".into()));
        }
        let flat =
            !matches!(tool.kind, ToolKind::BallEndmill | ToolKind::BullEndmill | ToolKind::ChamferMill | ToolKind::Drill | ToolKind::SpotDrill);
        let mut pos: Option<Vec3> = None;
        for m in &path.moves {
            let Some(to) = m.target() else { continue };
            let Some(from) = pos.replace(to) else { continue };
            match *m {
                Move::Arc { center, ccw, .. } => {
                    let start = Vec2::new(from.x, from.y) - center;
                    let sweep = arc_sweep(from, to, center, ccw);
                    let n = ((start.len() * sweep.abs()).det_hypot(to.z - from.z) / step).ceil().max(1.0) as usize;
                    for k in 1..=n {
                        let t = k as f64 / n as f64;
                        let p = center + Vec2::from_angle(start.angle() + sweep * t) * start.len();
                        self.cut(p.extend(from.z + (to.z - from.z) * t), tool, flat);
                    }
                }
                Move::Feed { .. } => {
                    let n = (from.dist(to) / step).ceil().max(1.0) as usize;
                    for k in 1..=n {
                        self.cut(from.lerp(to, k as f64 / n as f64), tool, flat);
                    }
                }
                _ => {}
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_path_takes_its_material_away() {
        let mut field = Field::new(Vec3::new(0.0, 0.0, -20.0), Vec3::new(60.0, 40.0, 0.0), 5.0).unwrap();
        let at = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
        let path = Toolpath {
            moves: vec![
                Move::Rapid { to: at(-10.0, 20.0, 10.0) },
                Move::Feed { to: at(-10.0, 20.0, -5.0), feed: 1.0 },
                Move::Feed { to: at(30.0, 20.0, -5.0), feed: 1.0 },
            ],
        };
        field.run(&path, &Tool::new(1, ToolKind::FlatEndmill, 10.0, 20.0)).unwrap();
        assert!((field.height(Vec2::new(20.0, 24.5)) + 5.0).abs() < 1e-6 && field.height(Vec2::new(20.0, 26.0)).abs() < 1e-6);
        assert!((field.height(Vec2::new(34.5, 20.0)) + 5.0).abs() < 1e-6 && field.height(Vec2::new(36.0, 20.0)).abs() < 1e-6);
        assert_eq!(field.height(Vec2::new(-1.0, 5.0)), f64::NEG_INFINITY);
        // A ball leaves a round floor.
        let path = Toolpath { moves: vec![Move::Rapid { to: at(50.0, 10.0, 10.0) }, Move::Feed { to: at(50.0, 10.0, -5.0), feed: 1.0 }] };
        field.run(&path, &Tool::new(2, ToolKind::BallEndmill, 10.0, 20.0)).unwrap();
        assert!((field.height(Vec2::new(50.0, 10.0)) + 5.0).abs() < 0.01 && (field.height(Vec2::new(53.0, 10.0)) + 4.0).abs() < 0.1);
    }
}
