//! The material of a setup as the simulation leaves it: the stock as a grid of dexel columns, the toolpaths run
//! through it with the real cutter profile, the remaining material as a mesh, coloured against the finished part.
//!
//! No egui in here and no threads of its own: [`Machine`] is a state machine that [`Machine::work`] drives one step at
//! a time, so a worker thread (native) or the frame loop (web) can run it and a test can too. It works in the setup's
//! own axes (the tool axis is the grid's Z); the mesh it hands out is in model coordinates.
//!
//! The comparison with the part is a height comparison (what a 3-axis setup cuts): the highest point of the part's
//! display mesh over each column against the top of the material that is left there. Over a column whose neighbours
//! stand at other heights (a wall) the nearest of them count, so a column on a wall is neither rest nor gouge.
//! Undercuts of the part are not compared.

use std::collections::BTreeSet;
use std::ops::Range;
use std::sync::Arc;

use cad_geom::det::DetMath;
use cad_values::Vec3;
use solidcraft_machining::{Dexels, Move, Tool, ToolShape, Toolpath};

/// The column width the simulation aims at (mm).
pub(crate) const TARGET_CELL: f64 = 0.25;
/// Most columns of the grid: about 70 MB for the grid and as much for each checkpoint (the checkpoint count follows from [`CHECKPOINT_BYTES`]).
pub(crate) const MOST_COLUMNS: usize = 1_000_000;
/// What a column of the grid costs (bytes), as the memory for the checkpoints is planned.
const COLUMN_BYTES: usize = 64;
/// The memory the checkpoints may take together (bytes).
const CHECKPOINT_BYTES: usize = 320 << 20;
/// Most checkpoints (the untouched stock is the first).
const MOST_CHECKPOINTS: usize = 64;
/// The material mesh is made in tiles of this many columns a side, and only the tiles that changed are made anew. `false`: one
/// piece, as before.
const TILED_MESH: bool = true;
const TILE: usize = 32;
/// Fewest quads a tile may have (the budget of a tile is the mesh's share of it).
const MIN_TILE_QUADS: usize = 1024;
/// Most points one cut call handles; the report of a call lists only a few collisions.
const CHUNK: usize = 400;
/// Points the first run through the whole program does in one step of work.
const SLICE: usize = 2_000;
/// Most quads of the material mesh (the grid's surface is clipped there).
pub(crate) const MOST_QUADS: usize = 250_000;
/// Into how many parts a move between two points is divided for the material shown while the cutter is on it (part 0 is the
/// material at the point reached; part `k` has cut `k / PARTS` of the move to the next point).
pub(crate) const PARTS: u8 = 8;
/// Most collision markers kept per kind.
pub(crate) const MOST_MARKERS: usize = 300;

/// The finest column width (mm).
const FINEST_CELL: f64 = 0.05;
/// The stock's longest side over this many columns is the width the simulation aims at (50 mm: 0.1 mm).
const COLUMNS_ACROSS: f64 = 500.0;
/// Columns up to which a sloped surface (one quad per column) still fits the mesh budget [`MOST_QUADS`] with room for the walls.
const SLOPED_COLUMNS: f64 = 200_000.0;

/// The column width for a setup: a share of the stock's longest side (`size` is its width and depth, 1/500, between
/// [`FINEST_CELL`] and [`TARGET_CELL`]), at most a tenth of the smallest cutter's diameter (never below [`FINEST_CELL`]), not so
/// fine that a sloped surface would overrun [`MOST_QUADS`] (but never coarser than [`TARGET_CELL`] for that), and coarser as
/// far as [`MOST_COLUMNS`] needs for a big stock.
pub(crate) fn cell_for(smallest_diameter: f64, size: [f64; 2]) -> f64 {
    let (w, d) = (size[0].max(0.0), size[1].max(0.0));
    let mut want = (w.max(d) / COLUMNS_ACROSS).clamp(FINEST_CELL, TARGET_CELL);
    if smallest_diameter.is_finite() && smallest_diameter > 0.0 {
        want = want.min((smallest_diameter / 10.0).max(FINEST_CELL));
    }
    let for_quads = (w * d / SLOPED_COLUMNS).sqrt().min(TARGET_CELL);
    let coarsest = (w * d / MOST_COLUMNS as f64).sqrt();
    want.max(for_quads).max(coarsest)
}

/// A setup's axes: the zero and the three axes in model coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Frame {
    pub o: [f64; 3],
    pub x: [f64; 3],
    pub y: [f64; 3],
    pub z: [f64; 3],
}

impl Frame {
    /// A model point in work coordinates.
    pub(crate) fn to_work(self, p: [f64; 3]) -> [f64; 3] {
        let d = [p[0] - self.o[0], p[1] - self.o[1], p[2] - self.o[2]];
        [self.x, self.y, self.z].map(|a| d[0] * a[0] + d[1] * a[1] + d[2] * a[2])
    }

    /// A work point in model coordinates.
    pub(crate) fn to_model(self, p: [f64; 3]) -> [f64; 3] {
        [0, 1, 2].map(|i| self.o[i] + self.x[i] * p[0] + self.y[i] * p[1] + self.z[i] * p[2])
    }

    /// A work direction in model coordinates.
    pub(crate) fn dir_to_model(&self, n: [f32; 3]) -> [f32; 3] {
        let n = n.map(f64::from);
        [0, 1, 2].map(|i| (self.x[i] * n[0] + self.y[i] * n[1] + self.z[i] * n[2]) as f32)
    }
}

/// One operation as the material simulation runs it.
#[derive(Clone, Debug)]
pub(crate) struct PlanOp {
    pub tool: Tool,
    /// `[x, y, z, feed]` in work coordinates; feed 0 is a rapid.
    pub points: Vec<[f64; 4]>,
    /// Indices of the points that end a program line.
    pub marks: Vec<usize>,
    /// The tool axis from the tip toward the holder in work coordinates: `(0, 0, 1)` for an upright operation, the
    /// tilted plane's Z' for a 3+2 operation.
    pub axis: [f64; 3],
}

/// Everything the simulation needs: the stock, the operations in program order (hidden ones too: they cut), the part.
#[derive(Clone, Debug)]
pub(crate) struct Plan {
    pub frame: Frame,
    /// The stock box in work coordinates.
    pub stock: ([f64; 3], [f64; 3]),
    pub cell: f64,
    pub ops: Vec<PlanOp>,
    /// The part's display triangles in work coordinates; empty: no comparison.
    pub model: Vec<[[f64; 3]; 3]>,
}

impl Plan {
    /// Points of all operations together: the position of the simulation is a number up to this.
    pub(crate) fn total(&self) -> usize {
        self.ops.iter().map(|op| op.points.len()).sum()
    }

    /// The operation and the point in it that position `at` stands before (`at` equal to an operation's end is the
    /// start of the next one); `None` at the very end.
    fn locate(&self, at: usize) -> Option<(usize, usize)> {
        let mut rest = at;
        for (k, op) in self.ops.iter().enumerate() {
            if rest < op.points.len() {
                return Some((k, rest));
            }
            rest -= op.points.len();
        }
        None
    }

    /// The program line point `i` of operation `k` belongs to (the number of marks before it).
    fn line_of(&self, k: usize, i: usize) -> usize {
        self.ops.get(k).map_or(0, |op| op.marks.partition_point(|&m| m < i))
    }
}

/// A collision of the cutter, where it happened.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Hit {
    /// Operation and point (the place in time).
    pub op: usize,
    pub point: usize,
    /// The position in the stock's axes.
    pub at: [f64; 3],
}

/// What the whole program does to the stock.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Totals {
    /// Program lines of rapid moves that run into material, and of feed moves whose neck or shank touches it.
    pub rapid_lines: usize,
    pub shank_lines: usize,
    /// More lines than the markers list, or lines that were not told apart: the count is a lower bound.
    pub approximate: bool,
    pub cut_length: f64,
    pub feed_in_air: f64,
    pub removed_volume: f64,
    pub skipped_moves: usize,
    pub rapid_marks: Vec<Hit>,
    pub shank_marks: Vec<Hit>,
}

/// What a quad of the material is: untouched or not compared, as the part has it, rest, or cut too deep.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Class {
    Stock,
    OnSize,
    /// More material than the part, in steps of the amount: up to 0.5 mm, 2 mm, 5 mm, more.
    Rest(u8),
    Gouge,
}

impl Class {
    /// The step of a rest of `amount` mm.
    pub(crate) fn rest(amount: f64) -> Class {
        Class::Rest(if amount <= 0.5 {
            0
        } else if amount <= 2.0 {
            1
        } else if amount <= 5.0 {
            2
        } else {
            3
        })
    }
}

/// One quad of the material's surface, in model coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Quad {
    pub p: [[f32; 3]; 4],
    /// The normal of the face (what the lift off the part and the flat shading go by).
    pub n: [f32; 3],
    /// The normal the shading uses at each corner: the face's own where the edge is a real one, the surface's smoothed one
    /// where the steps are only the grid's.
    pub ns: [[f32; 3]; 4],
    pub class: Class,
}

/// A jump of the top between neighbouring columns above this many cells is a real wall; below it the steps are the grid's own
/// and the shading smooths over them (a slope of about 63 degrees and flatter).
const WALL_CELLS: f64 = 2.0;

/// The tops of the four columns around grid corner `(cx, cy)` (`top(ix, iy)` is the top of column `ix, iy`; order: x-1 y-1, x y-1,
/// x-1 y, x y). `None` where a column is missing or the tops jump by more than `jump`: there the edge is real and stays hard.
fn corner_tops(top: &dyn Fn(isize, isize) -> Option<f64>, cx: isize, cy: isize, jump: f64) -> Option<[f64; 4]> {
    let t = [top(cx - 1, cy - 1)?, top(cx, cy - 1)?, top(cx - 1, cy)?, top(cx, cy)?];
    let (lo, hi) = t.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| (l.min(*v), h.max(*v)));
    (hi - lo <= jump).then_some(t)
}

/// The smoothed normal of the material's top at a grid corner, by central differences of the four columns around it.
/// `None` where the edge is real ([`corner_tops`]).
fn corner_normal(top: &dyn Fn(isize, isize) -> Option<f64>, cx: isize, cy: isize, cell: f64, jump: f64) -> Option<[f32; 3]> {
    let [a, b, c, d] = corner_tops(top, cx, cy, jump)?;
    let gx = ((b + d) - (a + c)) / (2.0 * cell);
    let gy = ((c + d) - (a + b)) / (2.0 * cell);
    let len = (gx * gx + gy * gy + 1.0).sqrt();
    Some([(-gx / len) as f32, (-gy / len) as f32, (1.0 / len) as f32])
}

/// The height the smooth top of the material has at a grid corner: the mean of the four columns around it (a bilinear
/// surface through the column tops instead of their steps). `None` where the edge is real ([`corner_tops`]).
fn corner_height(top: &dyn Fn(isize, isize) -> Option<f64>, cx: isize, cy: isize, jump: f64) -> Option<f64> {
    let t = corner_tops(top, cx, cy, jump)?;
    Some(t.iter().sum::<f64>() / 4.0)
}

const UP: [f32; 3] = [0.0, 0.0, 1.0];

/// The columns `first..last` of the row `row` as faces with the normals at their corners (corner order: x0y0, x1y0, x1y1,
/// x0y1). Runs of columns whose four corners are all flat stay one face (`None`: the face's own normal); where the surface is
/// sloped each column is a face of its own. Without `split` the run stays one face.
fn top_strip(
    first: usize,
    last: usize,
    row: usize,
    normal: &dyn Fn(isize, isize) -> Option<[f32; 3]>,
    split: bool,
) -> Vec<(usize, usize, Option<[[f32; 3]; 4]>)> {
    if !split || last <= first {
        return vec![(first, last, None)];
    }
    let edge = |iy: usize| -> Vec<[f32; 3]> { (first..=last).map(|ix| normal(ix as isize, iy as isize).unwrap_or(UP)).collect() };
    let (south, north) = (edge(row), edge(row + 1));
    let mut out: Vec<(usize, usize, Option<[[f32; 3]; 4]>)> = Vec::new();
    for k in 0..last - first {
        let ns = [south[k], south[k + 1], north[k + 1], north[k]];
        let ix = first + k;
        if ns.iter().all(|n| *n == UP) {
            match out.last_mut() {
                Some(prev) if prev.2.is_none() && prev.1 == ix => prev.1 = ix + 1,
                _ => out.push((ix, ix + 1, None)),
            }
        } else {
            out.push((ix, ix + 1, Some(ns)));
        }
    }
    out
}

/// A side face of a step no higher than `jump` (a riser of the grid's staircase on a slope) as faces of one column each, with the
/// smoothed normal of the surface at their corners. `normal(ix, iy)` is the surface's normal at the grid corner, `n` the
/// face's own. A face that is a real wall (higher than `jump`, or without a smooth surface at a corner) comes back whole and
/// hard.
fn smooth_wall(
    work: [[f64; 3]; 4],
    n: [f32; 3],
    min: [f64; 2],
    cell: f64,
    jump: f64,
    normal: &dyn Fn(isize, isize) -> Option<[f32; 3]>,
    split: bool,
) -> Vec<([[f64; 3]; 4], [[f32; 3]; 4])> {
    let hard = || vec![(work, [n; 4])];
    let (zlo, zhi) = work.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), p| (l.min(p[2]), h.max(p[2])));
    if zhi - zlo > jump {
        return hard();
    }
    let spread = |i: usize| {
        let (l, h) = work.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), p| (l.min(p[i]), h.max(p[i])));
        (l, h)
    };
    let axis = if spread(0).1 - spread(0).0 > spread(1).1 - spread(1).0 { 0 } else { 1 };
    let (u0, u1) = spread(axis);
    let count = (((u1 - u0) / cell).round() as usize).max(1);
    if count > 1 && !split {
        return hard();
    }
    let at = |p: &[f64; 3]| (((p[0] - min[0]) / cell).round() as isize, ((p[1] - min[1]) / cell).round() as isize);
    let mut out = Vec::with_capacity(count);
    for k in 0..count {
        let (a, b) = (u0 + k as f64 * cell, if k + 1 == count { u1 } else { u0 + (k + 1) as f64 * cell });
        let sub: [[f64; 3]; 4] = std::array::from_fn(|i| {
            let mut p = work[i];
            p[axis] = if (p[axis] - u0).abs() <= (p[axis] - u1).abs() { a } else { b };
            p
        });
        let normals: Option<Vec<[f32; 3]>> = sub
            .iter()
            .map(|p| {
                let (ix, iy) = at(p);
                normal(ix, iy)
            })
            .collect();
        match normals.and_then(|v| <[[f32; 3]; 4]>::try_from(v).ok()) {
            Some(ns) => out.push((sub, ns)),
            None => out.push((sub, [n; 4])),
        }
    }
    out
}

/// The material that is left at a position of the program.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct MaterialMesh {
    /// The position of the program the material is that of.
    pub at: usize,
    /// How much of the move after that position is cut too, in [`PARTS`]ths.
    pub part: u8,
    pub quads: Vec<Quad>,
    /// The mesh stopped at [`MOST_QUADS`].
    pub truncated: bool,
}

/// The highest point of the part over each column, for the comparison.
#[derive(Clone, Debug)]
pub(crate) struct Heights {
    nx: usize,
    ny: usize,
    /// Row by row; NaN where the part is not over the column.
    top: Vec<f32>,
}

impl Heights {
    /// The part's `triangles` (work coordinates) over the columns of a grid of `nx` × `ny` columns of width `cell`
    /// starting at `min`.
    pub(crate) fn build(triangles: &[[[f64; 3]; 3]], min: [f64; 2], cell: f64, nx: usize, ny: usize) -> Heights {
        let mut top = vec![f32::NAN; nx * ny];
        let index = |v: f64, low: f64, n: usize| (((v - low) / cell).floor().max(0.0) as usize).min(n.saturating_sub(1));
        for t in triangles {
            if t.iter().any(|p| p.iter().any(|v| !v.is_finite())) {
                continue;
            }
            let area = (t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[2][0] - t[0][0]) * (t[1][1] - t[0][1]);
            if area.abs() < 1e-12 {
                continue;
            }
            let (x0, x1) = (t.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min), t.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max));
            let (y0, y1) = (t.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min), t.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max));
            if x1 < min[0] || y1 < min[1] || x0 > min[0] + nx as f64 * cell || y0 > min[1] + ny as f64 * cell {
                continue;
            }
            let (ix0, ix1) = (index(x0, min[0], nx), index(x1, min[0], nx));
            let (iy0, iy1) = (index(y0, min[1], ny), index(y1, min[1], ny));
            for iy in iy0..=iy1 {
                let y = min[1] + (iy as f64 + 0.5) * cell;
                for ix in ix0..=ix1 {
                    let x = min[0] + (ix as f64 + 0.5) * cell;
                    // Barycentric weights of the column's centre in the triangle.
                    let w1 = ((x - t[0][0]) * (t[2][1] - t[0][1]) - (t[2][0] - t[0][0]) * (y - t[0][1])) / area;
                    let w2 = ((t[1][0] - t[0][0]) * (y - t[0][1]) - (x - t[0][0]) * (t[1][1] - t[0][1])) / area;
                    let w0 = 1.0 - w1 - w2;
                    if w0 < -1e-9 || w1 < -1e-9 || w2 < -1e-9 {
                        continue;
                    }
                    let z = (w0 * t[0][2] + w1 * t[1][2] + w2 * t[2][2]) as f32;
                    if let Some(h) = top.get_mut(iy * nx + ix)
                        && (h.is_nan() || z > *h)
                    {
                        *h = z;
                    }
                }
            }
        }
        Heights { nx, ny, top }
    }

    /// The part's height over column `(ix, iy)`.
    fn at(&self, ix: isize, iy: isize) -> Option<f64> {
        if ix < 0 || iy < 0 || ix as usize >= self.nx || iy as usize >= self.ny {
            return None;
        }
        self.top.get(iy as usize * self.nx + ix as usize).copied().filter(|h| !h.is_nan()).map(f64::from)
    }

    /// The part's highest point over column `(ix, iy)`, and the lowest and highest over it and its eight neighbours.
    fn around(&self, ix: usize, iy: usize) -> Option<(f64, f64, f64)> {
        let own = self.at(ix as isize, iy as isize)?;
        let (mut lo, mut hi) = (own, own);
        for dy in -1..=1 {
            for dx in -1..=1 {
                if let Some(h) = self.at(ix as isize + dx, iy as isize + dy) {
                    lo = lo.min(h);
                    hi = hi.max(h);
                }
            }
        }
        Some((own, lo, hi))
    }

    /// What the top of the material at height `z` over column `(ix, iy)` is against the part; with the height the
    /// part has there for a gouge (where the marker is drawn). A column the part is not over is plain stock.
    pub(crate) fn classify(&self, ix: usize, iy: usize, z: f64, tol: f64) -> (Class, f64) {
        let Some((own, lo, hi)) = self.around(ix, iy) else { return (Class::Stock, z) };
        if z > hi + tol {
            (Class::rest(z - hi), z)
        } else if z < lo - tol {
            (Class::Gouge, own)
        } else {
            (Class::OnSize, z)
        }
    }
}

/// What a step of work tells the one who asked.
#[derive(Clone, Debug)]
pub(crate) enum Reply {
    /// The material at a position.
    Mesh(MaterialMesh),
    /// The run through the whole program has got this far, and has found these.
    Progress { frontier: usize, done: bool, totals: Box<Totals> },
    /// The simulation could not start: why.
    Failed(String),
}

/// One piece of the material mesh: the faces of a tile, and what the grid around it looked like when they were made.
#[derive(Clone)]
struct Tile {
    signature: u64,
    quads: Arc<Vec<Quad>>,
    truncated: bool,
}

/// The tiles of the last mesh, row by row (`None`: not made yet), for a grid of `shape` columns.
#[derive(Default)]
struct TileCache {
    shape: (usize, usize),
    tiles: Vec<Option<Tile>>,
    /// Tiles made over the machine's life (what the tests count).
    built: usize,
}

/// The simulation of a setup: a grid, the position it stands at, and checkpoints to go back to.
pub(crate) struct Machine {
    plan: Arc<Plan>,
    grid: Dexels,
    /// The position of the program the grid is at (number of points done, over all operations).
    at: usize,
    /// The farthest position reached; what lies before it is already in `totals`.
    frontier: usize,
    totals: Totals,
    rapid_seen: BTreeSet<(usize, usize)>,
    shank_seen: BTreeSet<(usize, usize)>,
    /// Copies of the grid at positions that are multiples of `spacing`, in order; the first is the stock.
    checkpoints: Vec<(usize, Dexels)>,
    spacing: usize,
    heights: Option<Heights>,
    /// The pieces of the material mesh made so far.
    tiles: TileCache,
    /// The tools the plan's operations cut with (`None` for one that has no usable shape).
    usable: Vec<bool>,
}

impl Machine {
    /// The stock, untouched. An error says why there is no simulation (a stock without volume, too many columns).
    pub(crate) fn new(plan: Arc<Plan>) -> Result<Machine, String> {
        let (min, max) = plan.stock;
        let grid = Dexels::from_box(min, max, plan.cell).map_err(|e| e.to_string())?;
        let (nx, ny) = grid.size();
        let count = (CHECKPOINT_BYTES / (nx * ny * COLUMN_BYTES).max(1)).clamp(2, MOST_CHECKPOINTS);
        let spacing = plan.total().div_ceil(count).max(1);
        let heights = (!plan.model.is_empty()).then(|| Heights::build(&plan.model, [min[0], min[1]], plan.cell, nx, ny));
        let usable = plan.ops.iter().map(|op| ToolShape::of(&op.tool).is_ok()).collect();
        Ok(Machine {
            checkpoints: vec![(0, grid.clone())],
            plan,
            grid,
            at: 0,
            frontier: 0,
            totals: Totals::default(),
            rapid_seen: BTreeSet::new(),
            shank_seen: BTreeSet::new(),
            spacing,
            heights,
            usable,
            tiles: TileCache::default(),
        })
    }

    /// Whether the run through the whole program is over.
    pub(crate) fn done(&self) -> bool {
        self.frontier >= self.plan.total()
    }

    /// One step of work: the material at `want` when someone asks, else the next part of the run through the program
    /// that finds the collisions and the totals. `None` when there is nothing left to do.
    pub(crate) fn work(&mut self, want: Option<(usize, u8)>) -> Option<Reply> {
        if let Some((at, part)) = want {
            return Some(Reply::Mesh(self.show_part(at, part)));
        }
        if self.done() {
            return None;
        }
        self.restore(self.frontier);
        let to = (self.frontier + SLICE).min(self.plan.total());
        self.run(to);
        Some(Reply::Progress { frontier: self.frontier, done: self.done(), totals: Box::new(self.totals.clone()) })
    }

    /// What the program has found so far.
    #[cfg(test)]
    pub(crate) fn totals(&self) -> &Totals {
        &self.totals
    }

    /// Takes the grid to the latest checkpoint that is not after `to`, when the grid is past `to` or that checkpoint is
    /// ahead of it (cutting is the same either way, so jumping ahead loses nothing).
    fn restore(&mut self, to: usize) {
        let best = self.checkpoints.partition_point(|(at, _)| *at <= to).saturating_sub(1);
        if let Some((at, grid)) = self.checkpoints.get(best)
            && (self.at > to || *at > self.at)
        {
            self.grid = grid.clone();
            self.at = *at;
        }
    }

    /// The material at position `to`.
    pub(crate) fn show(&mut self, to: usize) -> MaterialMesh {
        self.show_part(to, 0)
    }

    /// The material at position `to` with `part` [`PARTS`]ths of the move to the next point cut as well (the cutter between two
    /// points). The grid itself stays at `to`: the partial cut is made on a copy, and only for a feed move within an operation.
    pub(crate) fn show_part(&mut self, to: usize, part: u8) -> MaterialMesh {
        let to = to.min(self.plan.total());
        self.restore(to);
        self.run(to);
        let part = part.min(PARTS - 1);
        let mut cache = std::mem::take(&mut self.tiles);
        let mesh = match self.partial(to, part) {
            Some(grid) => self.mesh_of(&grid, part, &mut cache),
            None => self.mesh_of(&self.grid, part, &mut cache),
        };
        self.tiles = cache;
        mesh
    }

    /// The surface of the material of `grid` as the window shows it, put together from the tiles of `cache`: a tile is made anew only
    /// when the columns it depends on are not as they were when it was made. [`TILED_MESH`] off makes it in one piece instead.
    fn mesh_of(&self, grid: &Dexels, part: u8, cache: &mut TileCache) -> MaterialMesh {
        let (nx, ny) = grid.size();
        if !TILED_MESH {
            return self.mesh_whole(grid, part);
        }
        let (tx, ty) = (nx.div_ceil(TILE), ny.div_ceil(TILE));
        if cache.shape != (nx, ny) {
            *cache = TileCache { shape: (nx, ny), tiles: vec![None; tx * ty], built: 0 };
        }
        let budget = (MOST_QUADS / (tx * ty).max(1)).max(MIN_TILE_QUADS);
        let range = |i: usize, n: usize| i * TILE..((i + 1) * TILE).min(n);
        // The columns a tile's faces depend on: its own and one more around them.
        let around = |r: Range<usize>, n: usize| r.start.saturating_sub(1)..(r.end + 1).min(n);
        let mut sigs = Vec::with_capacity(tx * ty);
        for j in 0..ty {
            for i in 0..tx {
                sigs.push(grid.region_signature(around(range(i, nx), nx), around(range(j, ny), ny)));
            }
        }
        let dirty = |cache: &TileCache, k: usize| cache.tiles.get(k).and_then(|t| t.as_ref()).is_none_or(|t| t.signature != sigs[k]);
        if (0..tx * ty).any(|k| dirty(&*cache, k)) {
            let tops = grid.column_tops();
            for k in 0..tx * ty {
                if dirty(&*cache, k) {
                    let (quads, truncated) = self.tile_quads(grid, &tops, range(k % tx, nx), range(k / tx, ny), budget);
                    cache.tiles[k] = Some(Tile { signature: sigs[k], quads: Arc::new(quads), truncated });
                    cache.built += 1;
                }
            }
        }
        let mut quads = Vec::new();
        let mut truncated = false;
        for tile in cache.tiles.iter().flatten() {
            truncated |= tile.truncated;
            if quads.len() + tile.quads.len() > MOST_QUADS {
                truncated = true;
                break;
            }
            quads.extend_from_slice(&tile.quads);
        }
        MaterialMesh { at: self.at, part, quads, truncated }
    }

    /// The same surface in one piece, without a cache: what the window showed before the tiles, and the reference of the tests.
    fn mesh_whole(&self, grid: &Dexels, part: u8) -> MaterialMesh {
        let (nx, ny) = grid.size();
        let (quads, truncated) = self.tile_quads(grid, &grid.column_tops(), 0..nx, 0..ny, MOST_QUADS);
        MaterialMesh { at: self.at, part, quads, truncated }
    }

    /// A copy of the grid with `part` [`PARTS`]ths of the move into the point at `to` cut on top of it.
    fn partial(&self, to: usize, part: u8) -> Option<Dexels> {
        if part == 0 || self.at != to {
            return None;
        }
        let (k, n) = self.plan.locate(to)?;
        let op = self.plan.ops.get(k)?;
        if n == 0 || !self.usable.get(k).copied().unwrap_or(false) {
            return None;
        }
        let (a, b) = (op.points.get(n - 1)?, op.points.get(n)?);
        if b[3] <= 0.0 {
            return None;
        }
        let f = f64::from(part) / f64::from(PARTS);
        let mid = Vec3::new(a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f);
        let mut grid = self.grid.clone();
        let moves = vec![Move::Rapid { to: Vec3::new(a[0], a[1], a[2]) }, Move::Feed { to: mid, feed: b[3] }];
        grid.apply_path_axis(&Toolpath { moves }, &op.tool, op.axis);
        Some(grid)
    }

    /// Cuts on from where the grid is to position `to`, in chunks that end at checkpoints, at operations' ends and at
    /// the frontier (what lies beyond it is counted).
    fn run(&mut self, to: usize) {
        while self.at < to {
            let Some((k, n)) = self.plan.locate(self.at) else { break };
            let len = self.plan.ops.get(k).map_or(0, |op| op.points.len());
            let counting = self.at >= self.frontier;
            let mut end = (n + CHUNK).min(len).min(n + (to - self.at));
            end = end.min(n + (self.spacing - self.at % self.spacing));
            if !counting {
                end = end.min(n + (self.frontier - self.at));
            }
            if end <= n {
                break;
            }
            self.cut(k, n, end, counting);
            self.at += end - n;
            if counting {
                self.frontier = self.at;
                if self.at.is_multiple_of(self.spacing)
                    && self.checkpoints.last().is_some_and(|(at, _)| *at < self.at)
                    && self.checkpoints.len() < MOST_CHECKPOINTS + 1
                {
                    self.checkpoints.push((self.at, self.grid.clone()));
                }
            }
        }
    }

    /// Operation `k`'s points `a..b` through the grid; `count` adds what they find to the totals.
    fn cut(&mut self, k: usize, a: usize, b: usize, count: bool) {
        let Some(op) = self.plan.ops.get(k) else { return };
        if !self.usable.get(k).copied().unwrap_or(false) {
            if count {
                self.totals.skipped_moves += b - a;
            }
            return;
        }
        // The first move only says where the cutter is; from the second on, a point is one move.
        let first = a.saturating_sub(1);
        let moves: Vec<Move> = (first..b)
            .filter_map(|i| {
                let p = op.points.get(i)?;
                let to = Vec3::new(p[0], p[1], p[2]);
                Some(if i < a || p[3] <= 0.0 { Move::Rapid { to } } else { Move::Feed { to, feed: p[3] } })
            })
            .collect();
        let report = self.grid.apply_path_axis(&Toolpath { moves }, &op.tool, op.axis);
        if !count {
            return;
        }
        let t = &mut self.totals;
        t.cut_length += report.cut_length;
        t.feed_in_air += report.feed_in_air_length;
        t.removed_volume += report.removed_volume;
        t.skipped_moves += report.skipped_moves;
        // The call lists only the first few collisions: when it found more, the count of lines is a lower bound.
        if report.rapid_collision_count > report.rapid_collisions.len() || report.shank_collision_count > report.shank_collisions.len() {
            t.approximate = true;
        }
        let lines = |hits: &[solidcraft_machining::Collision]| -> Vec<Hit> {
            hits.iter().map(|c| Hit { op: k, point: (first + c.move_index).min(b.saturating_sub(1)), at: c.at }).collect()
        };
        for hit in lines(&report.rapid_collisions) {
            if self.rapid_seen.insert((k, self.plan.line_of(k, hit.point))) {
                t.rapid_lines += 1;
                if t.rapid_marks.len() < MOST_MARKERS {
                    t.rapid_marks.push(hit);
                }
            }
        }
        for hit in lines(&report.shank_collisions) {
            if self.shank_seen.insert((k, self.plan.line_of(k, hit.point))) {
                t.shank_lines += 1;
                if t.shank_marks.len() < MOST_MARKERS {
                    t.shank_marks.push(hit);
                }
            }
        }
    }

    /// The surface of the columns `xs` × `ys` of `grid` in model coordinates, its tops coloured against the part: at most `budget`
    /// quads, and whether it stopped there. `tops` are the column tops of the whole grid ([`Dexels::column_tops`]). What comes out
    /// depends on these columns and the one around them (the corners' normals and heights look at the next column).
    fn tile_quads(&self, grid: &Dexels, tops: &[Option<f64>], xs: Range<usize>, ys: Range<usize>, budget: usize) -> (Vec<Quad>, bool) {
        let surface = grid.surface_mesh_region(xs, ys, budget);
        let frame = self.plan.frame;
        let (min, max) = self.plan.stock;
        let cell = grid.cell();
        let diagonal = (0..3).map(|i| (max[i] - min[i]) * (max[i] - min[i])).sum::<f64>().sqrt();
        // The surface is lifted a hair off the part, so that where they meet they do not fight for the pixels.
        let hair = (diagonal * 3e-4).max(0.01);
        let tol = (cell * 0.25).max(0.05);
        let mut quads = Vec::with_capacity(surface.positions.len() / 4);
        let xa = |i: usize| min[0] + i as f64 * cell;
        let model = |p: [f64; 3], n: [f32; 3]| -> [f32; 3] {
            let at = frame.to_model([p[0] + f64::from(n[0]) * hair, p[1] + f64::from(n[1]) * hair, p[2] + f64::from(n[2]) * hair]);
            at.map(|v| v as f32)
        };
        let jump = WALL_CELLS * cell;
        // The tops of all columns once: the normals and heights at the corners ask for each column several times over.
        let (nx, ny) = grid.size();
        let top = |ix: isize, iy: isize| -> Option<f64> {
            if ix < 0 || iy < 0 || ix as usize >= nx || iy as usize >= ny {
                return None;
            }
            tops.get(iy as usize * nx + ix as usize).copied().flatten()
        };
        let normal = |ix: isize, iy: isize| corner_normal(&top, ix, iy, cell, jump);
        let height = |ix: isize, iy: isize| corner_height(&top, ix, iy, jump);
        for (corners, normals) in surface.positions.as_chunks::<4>().0.iter().zip(surface.normals.as_chunks::<4>().0.iter()) {
            let n = normals[0];
            let work: [[f64; 3]; 4] = std::array::from_fn(|i| corners[i].map(f64::from));
            // Faces are split where the surface is sloped, as far as the budget of the mesh allows.
            let split = quads.len() < budget;
            let place = |q: [[f64; 3]; 4], n: [f32; 3], ns: [[f32; 3]; 4], class: Class, quads: &mut Vec<Quad>| {
                quads.push(Quad { p: q.map(|p| model(p, n)), n: frame.dir_to_model(n), ns: ns.map(|v| frame.dir_to_model(v)), class });
            };
            if n[2] > 0.5 {
                let (x0, x1) = (work.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min), work.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max));
                let (y0, y1) = (work.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min), work.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max));
                let z = work[0][2];
                let first = ((x0 - min[0]) / cell).round().max(0.0) as usize;
                let last = ((x1 - min[0]) / cell).round().max(0.0) as usize;
                let row = ((y0 - min[1]) / cell).round().max(0.0) as usize;
                // A smooth run of one class: one face where it is flat, one face per column where it is sloped.
                let run = |ix: usize, end: usize, class: Class, shown: f64, quads: &mut Vec<Quad>| {
                    if class == Class::Gouge {
                        let at = shown + hair * 3.0;
                        place([[xa(ix), y0, at], [xa(end), y0, at], [xa(end), y1, at], [xa(ix), y1, at]], UP, [UP; 4], class, quads);
                        return;
                    }
                    for (a, b, ns) in top_strip(ix, end, row, &normal, split) {
                        // A sloped column is a face through the smooth heights at its corners (the top of its own column at a hard
                        // corner), so the grid's staircase is not seen; a flat run stays at its height.
                        let on_top = ns.is_some() && top(a as isize, row as isize).is_some_and(|t| (t - z).abs() < 2e-3);
                        let at = |cx: usize, cy: usize| if on_top { height(cx as isize, cy as isize).unwrap_or(z) } else { z };
                        let q = [[xa(a), y0, at(a, row)], [xa(b), y0, at(b, row)], [xa(b), y1, at(b, row + 1)], [xa(a), y1, at(a, row + 1)]];
                        place(q, n, ns.unwrap_or([n; 4]), class, quads);
                    }
                };
                match &self.heights {
                    Some(heights) => {
                        // Runs of columns of one class are one quad; a gouge is a patch on the part, column by column.
                        // Only the top of a column's highest piece is compared with the part: the floor of a groove or pocket under
                        // material left above it (a side cut of a tilted operation) is not a surface the part's heights speak of.
                        let class_of = |ix: usize| {
                            let centre = (min[0] + (ix as f64 + 0.5) * cell, min[1] + (row as f64 + 0.5) * cell);
                            if grid.top_at(centre.0, centre.1).is_some_and(|top| (top - z).abs() < 2e-3) {
                                heights.classify(ix, row, z, tol)
                            } else {
                                (Class::Stock, z)
                            }
                        };
                        let mut ix = first;
                        while ix < last {
                            let (class, shown) = class_of(ix);
                            let mut end = ix + 1;
                            if class != Class::Gouge {
                                while end < last && class_of(end).0 == class {
                                    end += 1;
                                }
                            }
                            run(ix, end, class, shown, &mut quads);
                            ix = end;
                        }
                    }
                    None => run(first, last, Class::Stock, z, &mut quads),
                }
            } else if n[2].abs() <= 0.5 {
                // A riser no higher than a few cells, under the top of the column beside it, is the staircase of a slope.
                let (cx, cy) = (work.iter().map(|p| p[0]).sum::<f64>() / 4.0, work.iter().map(|p| p[1]).sum::<f64>() / 4.0);
                let zhi = work.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max);
                let beside = |s: f64| {
                    let side = (cx + s * f64::from(n[0]) * cell * 0.5, cy + s * f64::from(n[1]) * cell * 0.5);
                    grid.top_at(side.0, side.1).is_some_and(|t| (t - zhi).abs() < 2e-3)
                };
                if split && (beside(1.0) || beside(-1.0)) {
                    for (q, ns) in smooth_wall(work, n, [min[0], min[1]], cell, jump, &normal, split) {
                        // A riser whose corners are all smooth is not drawn: the tops on both sides meet at the smooth heights.
                        if ns != [n; 4] {
                            continue;
                        }
                        place(q, n, ns, Class::Stock, &mut quads);
                    }
                } else {
                    place(work, n, [n; 4], Class::Stock, &mut quads);
                }
            } else {
                place(work, n, [n; 4], Class::Stock, &mut quads);
            }
        }
        (quads, surface.truncated)
    }
}

/// How the machine is run: beside the window, or by the window itself where there are no threads.
enum Link {
    /// Not started yet (it needs the egui context to wake the window).
    Waiting(Arc<Plan>),
    #[cfg(not(target_arch = "wasm32"))]
    Thread {
        ask: std::sync::mpsc::Sender<(usize, u8)>,
        answers: std::sync::mpsc::Receiver<Reply>,
    },
    #[cfg(target_arch = "wasm32")]
    Inline(Box<Machine>),
    /// The pictures are made: one for the stock and one after each operation (a turned part).
    Fixed(Vec<Arc<MaterialMesh>>),
    Stopped,
}

/// The material simulation of a setup as the window holds it: what is asked, what came back last.
pub(crate) struct Material {
    link: Link,
    pub frame: Frame,
    pub cell: f64,
    /// Points of all operations; a position of the program is a number up to this.
    pub total: usize,
    /// Per operation of the plan: its first position, and the time each of its points is reached (seconds).
    prefix: Vec<usize>,
    times: Vec<Vec<f64>>,
    /// The material shown, and how many times it has been replaced (what the view's cache keys on).
    pub mesh: Option<Arc<MaterialMesh>>,
    pub revision: u64,
    /// How far the first run through the program has got, whether it is over, what it found.
    pub frontier: usize,
    pub done: bool,
    pub totals: Totals,
    pub failed: Option<String>,
    /// Some operation could not be simulated (no path, no tool) or the path was cut short.
    pub incomplete: bool,
    /// The material is drawn.
    pub show: bool,
    /// Its tops are coloured against the part.
    pub compare: bool,
    wanted: Option<(usize, u8)>,
    in_flight: bool,
    /// Of a [`Link::Fixed`] material: which picture is shown.
    shown: Option<usize>,
}

impl std::fmt::Debug for Material {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Material").field("total", &self.total).field("revision", &self.revision).field("done", &self.done).finish()
    }
}

impl Material {
    /// A simulation of `plan`; `times[k][i]` is when point `i` of the plan's operation `k` is reached.
    pub(crate) fn new(plan: Plan, times: Vec<Vec<f64>>, incomplete: bool) -> Material {
        let mut prefix = Vec::with_capacity(plan.ops.len());
        let mut sum = 0;
        for op in &plan.ops {
            prefix.push(sum);
            sum += op.points.len();
        }
        let (frame, cell) = (plan.frame, plan.cell);
        Material {
            link: Link::Waiting(Arc::new(plan)),
            frame,
            cell,
            total: sum,
            prefix,
            times,
            mesh: None,
            revision: 0,
            frontier: 0,
            done: false,
            totals: Totals::default(),
            failed: None,
            incomplete,
            show: true,
            compare: true,
            wanted: None,
            in_flight: false,
            shown: None,
        }
    }

    /// The material of a turned part: `meshes[k]` is the picture after `k` operations (`counts[k]` points each), the
    /// collisions and the volume are already in `totals`. There is nothing to run.
    pub(crate) fn fixed(
        frame: Frame,
        cell: f64,
        counts: &[usize],
        times: Vec<Vec<f64>>,
        meshes: Vec<MaterialMesh>,
        totals: Totals,
        incomplete: bool,
    ) -> Material {
        let mut m = Material::new(Plan { frame, stock: ([0.0; 3], [0.0; 3]), cell, ops: Vec::new(), model: Vec::new() }, times, incomplete);
        let mut sum = 0;
        m.prefix = counts
            .iter()
            .map(|c| {
                let at = sum;
                sum += c;
                at
            })
            .collect();
        m.total = sum;
        m.frontier = sum;
        m.done = true;
        m.totals = totals;
        m.link = Link::Fixed(meshes.into_iter().map(Arc::new).collect());
        m
    }

    /// The position of the program at simulated time `time`: the points reached, over all operations.
    pub(crate) fn position(&self, time: f64) -> usize {
        self.times.iter().map(|at| at.partition_point(|t| *t <= time)).sum()
    }

    /// The position (over all operations) of point `point` of operation `op`.
    pub(crate) fn position_of(&self, op: usize, point: usize) -> usize {
        self.prefix.get(op).copied().unwrap_or(0) + point
    }

    /// Where the first run through the program stands: (operation from 0, operations, points done in it, its points).
    pub(crate) fn frontier_place(&self) -> (usize, usize, usize, usize) {
        let count = self.prefix.len();
        let op = self.prefix.partition_point(|first| *first <= self.frontier).saturating_sub(1).min(count.saturating_sub(1));
        let first = self.prefix.get(op).copied().unwrap_or(0);
        let end = self.prefix.get(op + 1).copied().unwrap_or(self.total);
        (op, count, self.frontier.saturating_sub(first).min(end - first.min(end)), end - first.min(end))
    }

    /// The position at simulated time `time` and how far the cutter is on its way to the next point, in [`PARTS`]ths.
    pub(crate) fn position_part(&self, time: f64) -> (usize, u8) {
        let mut part = 0;
        for at in &self.times {
            let n = at.partition_point(|t| *t <= time);
            if n >= 1 && n < at.len() {
                let span = at[n] - at[n - 1];
                if span > 1e-9 {
                    let f = ((time - at[n - 1]) / span).clamp(0.0, 1.0);
                    part = ((f * f64::from(PARTS)) as u8).min(PARTS - 1);
                }
                break;
            }
        }
        (self.position(time), part)
    }

    /// Asks for the material at `position`; the newest ask wins.
    #[cfg(test)]
    pub(crate) fn want(&mut self, position: usize) {
        self.want_part(position, 0);
    }

    /// Asks for the material at `position` with `part` [`PARTS`]ths of the next move cut too.
    pub(crate) fn want_part(&mut self, position: usize, part: u8) {
        self.wanted = Some((position.min(self.total), part.min(PARTS - 1)));
    }

    fn take(&mut self, reply: Reply) {
        match reply {
            Reply::Mesh(mesh) => {
                self.in_flight = false;
                self.mesh = Some(Arc::new(mesh));
                self.revision += 1;
            }
            Reply::Progress { frontier, done, totals } => {
                self.frontier = frontier;
                self.done = done;
                self.totals = *totals;
            }
            Reply::Failed(why) => {
                self.in_flight = false;
                self.failed = Some(why);
                self.link = Link::Stopped;
            }
        }
    }

    /// Takes what the worker has made and asks for the next: call once a frame.
    pub(crate) fn poll(&mut self, ctx: &egui::Context) {
        if let Link::Fixed(meshes) = &self.link {
            if let Some(w) = self.wanted.take() {
                let done = self.prefix.iter().skip(1).filter(|p| **p <= w.0).count() + usize::from(w.0 >= self.total && !self.prefix.is_empty());
                let k = done.min(meshes.len().saturating_sub(1));
                if self.shown != Some(k) {
                    self.mesh = meshes.get(k).cloned();
                    self.revision += 1;
                    self.shown = Some(k);
                }
            }
            return;
        }
        if let Link::Waiting(plan) = &self.link {
            let plan = plan.clone();
            self.link = start(plan, ctx);
        }
        let ask = self.wanted.filter(|w| !self.in_flight && self.mesh.as_ref().is_none_or(|m| (m.at, m.part) != *w));
        #[cfg(not(target_arch = "wasm32"))]
        {
            let mut replies = Vec::new();
            let mut gone = false;
            if let Link::Thread { ask: tx, answers } = &self.link {
                loop {
                    match answers.try_recv() {
                        Ok(reply) => replies.push(reply),
                        Err(std::sync::mpsc::TryRecvError::Empty) => break,
                        Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                            gone = true;
                            break;
                        }
                    }
                }
                if let Some(at) = ask
                    && tx.send(at).is_ok()
                {
                    self.in_flight = true;
                }
            }
            for reply in replies {
                self.take(reply);
            }
            if gone && self.failed.is_none() && self.link_is_thread() {
                self.link = Link::Stopped;
            }
        }
        #[cfg(target_arch = "wasm32")]
        {
            let mut reply = None;
            if let Link::Inline(machine) = &mut self.link {
                reply = machine.work(ask);
            }
            if let Some(reply) = reply {
                self.take(reply);
                ctx.request_repaint();
            }
        }
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn link_is_thread(&self) -> bool {
        matches!(self.link, Link::Thread { .. })
    }

    /// Whether the worker still has something to do, so the window must go on asking.
    pub(crate) fn busy(&self) -> bool {
        !matches!(self.link, Link::Stopped)
            && (!self.done || self.in_flight || self.wanted.is_some_and(|w| self.mesh.as_ref().is_none_or(|m| (m.at, m.part) != w)))
    }
}

/// Starts the machine: on a thread of its own, or inside the window where there are none.
#[cfg(not(target_arch = "wasm32"))]
fn start(plan: Arc<Plan>, ctx: &egui::Context) -> Link {
    use std::sync::mpsc::{TryRecvError, channel};
    let (ask, requests) = channel::<(usize, u8)>();
    let (reply, answers) = channel::<Reply>();
    let ctx = ctx.clone();
    let spawned = std::thread::Builder::new().name("material-sim".into()).spawn(move || {
        let mut machine = match Machine::new(plan) {
            Ok(machine) => machine,
            Err(why) => {
                let _ = reply.send(Reply::Failed(why));
                ctx.request_repaint();
                return;
            }
        };
        let mut want: Option<(usize, u8)> = None;
        loop {
            loop {
                match requests.try_recv() {
                    Ok(at) => want = Some(at),
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => return,
                }
            }
            match machine.work(want.take()) {
                Some(answer) => {
                    if reply.send(answer).is_err() {
                        return;
                    }
                    ctx.request_repaint();
                }
                None => match requests.recv() {
                    Ok(at) => want = Some(at),
                    Err(_) => return,
                },
            }
        }
    });
    match spawned {
        Ok(_) => Link::Thread { ask, answers },
        Err(_) => Link::Stopped,
    }
}

#[cfg(target_arch = "wasm32")]
fn start(plan: Arc<Plan>, _ctx: &egui::Context) -> Link {
    match Machine::new(plan) {
        Ok(machine) => Link::Inline(Box::new(machine)),
        Err(_) => Link::Stopped,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_machining::ToolKind;

    fn tool(diameter: f64) -> Tool {
        Tool::new(1, ToolKind::FlatEndmill, diameter, 20.0)
    }

    /// A rapid to the start, a plunge, a cut along x at y = 10, a retract.
    fn slot_points(depth: f64) -> Vec<[f64; 4]> {
        vec![[4.0, 10.0, 20.0, 0.0], [4.0, 10.0, 10.0 - depth, 300.0], [16.0, 10.0, 10.0 - depth, 600.0], [16.0, 10.0, 20.0, 0.0]]
    }

    fn plan(points: Vec<[f64; 4]>, cell: f64, model: Vec<[[f64; 3]; 3]>) -> Arc<Plan> {
        let frame = Frame { o: [0.0; 3], x: [1.0, 0.0, 0.0], y: [0.0, 1.0, 0.0], z: [0.0, 0.0, 1.0] };
        let marks = (0..points.len()).collect();
        Arc::new(Plan {
            frame,
            stock: ([0.0, 0.0, 0.0], [20.0, 20.0, 10.0]),
            cell,
            ops: vec![PlanOp { tool: tool(6.0), points, marks, axis: [0.0, 0.0, 1.0] }],
            model,
        })
    }

    /// The progress window names the operation and the move the first run is on.
    #[test]
    fn manufacture_material_frontier_place_names_operation_and_move() {
        let mut m = Material::new(plan(slot_points(4.0), 0.1, Vec::new()).as_ref().clone(), vec![vec![0.0, 1.0, 2.0, 3.0]], false);
        m.frontier = 0;
        assert_eq!(m.frontier_place(), (0, 1, 0, 4));
        m.frontier = 3;
        assert_eq!(m.frontier_place(), (0, 1, 3, 4));
        m.frontier = 4;
        assert_eq!(m.frontier_place(), (0, 1, 4, 4));
    }

    /// The cell: the stock's longest side over 500 (0.05 to 0.25 mm), at most a tenth of the smallest cutter (not below 0.05 mm),
    /// not finer than a sloped surface's quads allow, coarser for a big stock so that the grid keeps to the column limit.
    #[test]
    fn manufacture_material_cell_follows_cutter_and_stock() {
        // Test.sc: 50 x 25 stock, cutter 10 mm: 50 / 500 = 0.1 mm, 125 000 columns (under the 200 000 a sloped surface may have).
        let cell = cell_for(10.0, [50.0, 25.0]);
        assert!((cell - 0.1).abs() < 1e-12, "{cell}");
        assert!(((50.0 / cell).ceil() * (25.0 / cell).ceil()) <= SLOPED_COLUMNS);
        // A small stock gets the finest cell, 0.05 mm, where the cutter allows it: 20 / 500 = 0.04 is clamped.
        assert_eq!(cell_for(10.0, [20.0, 20.0]), 0.05);
        // The cutter's tenth caps the cell (a 1 mm cutter: 0.1), but never below 0.05 (a 0.2 mm cutter).
        assert_eq!(cell_for(1.0, [100.0, 40.0]), 0.2f64.min(0.1).max((100.0f64 * 40.0 / SLOPED_COLUMNS).sqrt()));
        assert_eq!(cell_for(0.2, [50.0, 50.0]), 0.05f64.max((2500.0f64 / SLOPED_COLUMNS).sqrt()));
        // No cutter known: the stock alone decides.
        assert_eq!(cell_for(f64::NAN, [100.0, 100.0]), (10_000.0f64 / SLOPED_COLUMNS).sqrt().max(0.2));
        // A 100 x 100 stock: 0.2 by its side, 0.2236 by the quads of a slope (10 000 / 0.2236^2 = 200 000).
        assert!((cell_for(10.0, [100.0, 100.0]) - (10_000.0f64 / SLOPED_COLUMNS).sqrt()).abs() < 1e-12);
        // A 150 x 150 stock stays at the 0.25 mm target (no coarser than before), 200 x 200 too.
        assert_eq!(cell_for(10.0, [150.0, 150.0]), TARGET_CELL);
        assert_eq!(cell_for(10.0, [200.0, 200.0]), TARGET_CELL);
        // A 1000 x 1000 stock: the column limit decides, 1 mm, and the grid really keeps to it.
        let big = cell_for(10.0, [1000.0, 1000.0]);
        assert!((big - (1_000_000.0f64 / MOST_COLUMNS as f64).sqrt()).abs() < 1e-12);
        assert!(((1000.0 / big).ceil() as usize).pow(2) <= MOST_COLUMNS + 2 * (1000.0 / big) as usize + 1);
        // No stock size is ever finer than the finest cell or has more columns than the limit allows.
        for side in [5.0, 30.0, 80.0, 300.0, 3000.0] {
            let c = cell_for(0.5, [side, side]);
            assert!(c >= FINEST_CELL && ((side / c).ceil() as usize).pow(2) <= MOST_COLUMNS + 2 * (side / c) as usize + 1, "{side}: {c}");
        }
    }

    /// A slot of width 6 from x = 4 to 16 (centre line y = 10), 4 deep in a block 10 high: the cutter's flat end sweeps the
    /// rectangle plus half a disc at each end, (2 r L + π r²) · depth = (6 · 12 + 28.274) · 4 = 401.1 mm³.
    #[test]
    fn manufacture_material_slot_removes_the_swept_volume() {
        let mut m = Machine::new(plan(slot_points(4.0), 0.1, Vec::new())).expect("machine");
        let total = m.plan.total();
        let mesh = m.show(total);
        assert_eq!(mesh.at, total);
        let expected = (6.0 * 12.0 + std::f64::consts::PI * 9.0) * 4.0;
        let before = 20.0 * 20.0 * 10.0;
        let left = m.grid.volume();
        assert!(((before - left) - expected).abs() / expected < 0.02, "removed {}, expected {expected}", before - left);
        // The plunge goes down in the air above the stock's top face (z = 10) into the stock, the first move only positions.
        assert!(!mesh.quads.is_empty());
        assert!(mesh.quads.iter().all(|q| q.class == Class::Stock));
    }

    /// A tool lying along +Y (a 3+2 operation tilted by 90 degrees) moved along x cuts a groove whose section is the circle:
    /// from its tip at y = -5 it reaches y = 15, so 15 mm of the block are cut: (2 r L + π r²) · 15 = (6 · 12 + 28.274) · 15.
    #[test]
    fn manufacture_material_a_tilted_operation_cuts_with_its_tilted_axis() {
        let points = vec![[4.0, -5.0, 5.0, 0.0], [4.0, -5.0, 5.0, 300.0], [16.0, -5.0, 5.0, 600.0]];
        let mut p = (*plan(points, 0.1, Vec::new())).clone();
        p.ops[0].axis = [0.0, 1.0, 0.0];
        let mut m = Machine::new(Arc::new(p)).expect("machine");
        let total = m.plan.total();
        let _ = m.show(total);
        let expected = (6.0 * 12.0 + std::f64::consts::PI * 9.0) * 15.0;
        let removed = 20.0 * 20.0 * 10.0 - m.grid.volume();
        assert!((removed - expected).abs() / expected < 0.02, "removed {removed}, expected {expected}");
    }

    /// The floor of a groove cut sideways under material that is left above it is not a gouge: the part's height over the
    /// column is that of the material above (z = 10), the groove's floor lies at z = 2, and only the top of the highest piece
    /// of a column is compared with the part.
    #[test]
    fn manufacture_material_a_side_groove_under_a_roof_is_no_gouge() {
        let points = vec![[4.0, -5.0, 5.0, 0.0], [4.0, -5.0, 5.0, 300.0], [16.0, -5.0, 5.0, 600.0]];
        let roof = vec![[[0.0, 0.0, 10.0], [20.0, 0.0, 10.0], [20.0, 20.0, 10.0]], [[0.0, 0.0, 10.0], [20.0, 20.0, 10.0], [0.0, 20.0, 10.0]]];
        let mut p = (*plan(points, 0.1, roof)).clone();
        p.ops[0].axis = [0.0, 1.0, 0.0];
        let mut m = Machine::new(Arc::new(p)).expect("machine");
        let total = m.plan.total();
        let mesh = m.show(total);
        assert!(!mesh.quads.is_empty());
        assert!(mesh.quads.iter().all(|q| q.class != Class::Gouge), "a groove floor under the stock's top is no gouge");
        assert!(mesh.quads.iter().any(|q| q.class == Class::OnSize), "the stock's top still is compared");
    }

    /// Going back to an earlier position through a checkpoint gives the very same material as a run from the start.
    #[test]
    fn manufacture_material_seeking_back_equals_a_fresh_run() {
        let points = slot_points(4.0);
        let mut a = Machine::new(plan(points.clone(), 0.2, Vec::new())).expect("machine");
        a.spacing = 1;
        let total = a.plan.total();
        let _ = a.show(total);
        let back = a.show(2);
        let mut b = Machine::new(plan(points, 0.2, Vec::new())).expect("machine");
        let fresh = b.show(2);
        assert_eq!(back.quads, fresh.quads);
        assert_eq!(a.grid.volume(), b.grid.volume());
        // And on to the end again.
        let end = a.show(total);
        let mut c = Machine::new(plan(slot_points(4.0), 0.2, Vec::new())).expect("machine");
        assert_eq!(end.quads, c.show(total).quads);
    }

    /// A chunk that starts in the middle of an operation cuts as the whole path does.
    #[test]
    fn manufacture_material_chunks_equal_one_run() {
        let mut whole = Machine::new(plan(slot_points(4.0), 0.2, Vec::new())).expect("machine");
        whole.spacing = 1_000;
        let total = whole.plan.total();
        let a = whole.show(total);
        let mut stepped = Machine::new(plan(slot_points(4.0), 0.2, Vec::new())).expect("machine");
        for at in 1..=total {
            let _ = stepped.show(at);
        }
        assert_eq!(stepped.grid.volume(), whole.grid.volume());
        assert_eq!(stepped.show(total).quads, a.quads);
    }

    /// A rapid that goes down into the stock is a collision; it is counted once per program line and its place in time is
    /// the point it belongs to. Here the cutter rapids from z = 20 to z = 5 inside the block (point 1 of 2).
    #[test]
    fn manufacture_material_rapid_collision_has_its_time() {
        let points = vec![[10.0, 10.0, 20.0, 0.0], [10.0, 10.0, 5.0, 0.0]];
        let mut m = Machine::new(plan(points, 0.2, Vec::new())).expect("machine");
        while m.work(None).is_some() {}
        assert!(m.done());
        let t = m.totals();
        assert_eq!(t.rapid_lines, 1, "{t:?}");
        assert_eq!(t.rapid_marks.len(), 1);
        assert_eq!(t.rapid_marks[0].point, 1);
        // The hit is reported at the start of the sample step in which the cutter first touches the stock (z = 10): the
        // vertical step is at most one cell (0.2 mm), so the tip is between the stock's top and one cell above it.
        let z = t.rapid_marks[0].at[2];
        assert!((5.0..=10.0 + 0.2 + 1e-9).contains(&z), "{z}");
        assert_eq!(t.shank_lines, 0);
    }

    /// The first run through the program goes on in steps and ends with the totals of the cut: the slot's cut length is
    /// 12 mm along plus the 14 mm plunge (z 20 to 6).
    #[test]
    fn manufacture_material_the_run_ends_with_the_totals() {
        let mut m = Machine::new(plan(slot_points(4.0), 0.2, Vec::new())).expect("machine");
        let mut last = None;
        while let Some(reply) = m.work(None) {
            if let Reply::Progress { frontier, done, totals } = reply {
                last = Some((frontier, done, totals));
            }
        }
        let (frontier, done, totals) = last.expect("progress");
        assert!(done && frontier == 4);
        assert!((totals.cut_length - 26.0).abs() < 1e-9, "{}", totals.cut_length);
        assert!(totals.removed_volume > 380.0 && totals.rapid_lines == 0 && totals.shank_lines == 0 && !totals.approximate);
        // A request for the material is served before the rest of the run.
        let mut n = Machine::new(plan(slot_points(4.0), 0.2, Vec::new())).expect("machine");
        assert!(matches!(n.work(Some((2, 0))), Some(Reply::Mesh(mesh)) if mesh.at == 2));
        assert!(!n.done());
    }

    /// An operation that is hidden still cuts: the second operation's rapid through the slot the first made finds no
    /// material, so it is no collision (here the cutter runs down the slot's centre at z = 6, inside the slot).
    #[test]
    fn manufacture_material_operations_cut_in_order() {
        let mut p = (*plan(slot_points(6.0), 0.1, Vec::new())).clone();
        let down = vec![[10.0, 10.0, 20.0, 0.0], [10.0, 10.0, 6.0, 0.0], [10.0, 10.0, 20.0, 0.0]];
        p.ops.push(PlanOp { tool: tool(2.0), marks: (0..3).collect(), points: down.clone(), axis: [0.0, 0.0, 1.0] });
        let mut with_first = Machine::new(Arc::new(p.clone())).expect("machine");
        while with_first.work(None).is_some() {}
        assert_eq!(with_first.totals().rapid_lines, 0, "{:?}", with_first.totals());
        // Without the slot the same rapid runs into the block.
        p.ops.remove(0);
        let mut alone = Machine::new(Arc::new(p)).expect("machine");
        while alone.work(None).is_some() {}
        // The way down and the way up are two lines, both in material.
        assert_eq!(alone.totals().rapid_lines, 2);
    }

    /// A setup turned about Z (work X along model Y) cuts the same volume as the upright one: the frame turns the paths.
    #[test]
    fn manufacture_material_a_turned_frame_cuts_the_same() {
        let frame = Frame { o: [5.0, 0.0, 0.0], x: [0.0, 1.0, 0.0], y: [-1.0, 0.0, 0.0], z: [0.0, 0.0, 1.0] };
        for p in [[1.0, 2.0, 3.0], [-4.0, 0.5, 9.0]] {
            let back = frame.to_model(frame.to_work(p));
            assert!((0..3).all(|i| (back[i] - p[i]).abs() < 1e-12));
        }
        assert_eq!(frame.to_work([5.0, 7.0, 1.0]), [7.0, 0.0, 1.0]);
        let mut turned = (*plan(slot_points(4.0), 0.1, Vec::new())).clone();
        turned.frame = frame;
        let mut a = Machine::new(Arc::new(turned)).expect("machine");
        let total = a.plan.total();
        let mesh = a.show(total);
        let mut b = Machine::new(plan(slot_points(4.0), 0.1, Vec::new())).expect("machine");
        let _ = b.show(total);
        assert_eq!(a.grid.volume(), b.grid.volume());
        // Its mesh stands in the model: the stock's work box x 0..20, y 0..20 is model x 5 - y.. i.e. -15..5, y 0..20.
        let xs =
            mesh.quads.iter().flat_map(|q| q.p.iter().map(|p| p[0])).fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), v| (lo.min(v), hi.max(v)));
        assert!((xs.0 + 15.0).abs() < 0.1 && (xs.1 - 5.0).abs() < 0.1, "{xs:?}");
    }

    /// The comparison with the part, on a part that is a block 10 high over x 0..10 of a stock 0..20 wide: stock left standing
    /// over the part by 0.3 is rest (step 0), on size within the tolerance, a column lower than the part is a gouge; a column
    /// on the part's wall (its neighbours stand at both heights) is neither; a column beside the part is plain stock.
    #[test]
    fn manufacture_material_classifies_rest_gouge_and_walls() {
        // The part: the top face z = 10 over x 0..10, y 0..20 (two triangles); a wall is not needed for heights.
        let top = vec![[[0.0, 0.0, 10.0], [10.0, 0.0, 10.0], [10.0, 20.0, 10.0]], [[0.0, 0.0, 10.0], [10.0, 20.0, 10.0], [0.0, 20.0, 10.0]]];
        let h = Heights::build(&top, [0.0, 0.0], 1.0, 20, 20);
        let tol = 0.05;
        assert_eq!(h.classify(3, 5, 10.3, tol).0, Class::Rest(0));
        assert_eq!(h.classify(3, 5, 12.0, tol).0, Class::Rest(1));
        assert_eq!(h.classify(3, 5, 14.0, tol).0, Class::Rest(2));
        assert_eq!(h.classify(3, 5, 20.0, tol).0, Class::Rest(3));
        assert_eq!(h.classify(3, 5, 10.02, tol).0, Class::OnSize);
        let (class, shown) = h.classify(3, 5, 9.0, tol);
        assert_eq!((class, shown), (Class::Gouge, 10.0));
        // Beside the part: nothing to compare with.
        assert_eq!(h.classify(15, 5, 3.0, tol).0, Class::Stock);
        // At the part's edge the column next to it counts too: material at the part's height is on size, not a gouge,
        // and a column of the part cut down to the floor level beside the edge is still a gouge only where the part is.
        assert_eq!(h.classify(9, 5, 10.0, tol).0, Class::OnSize);
    }

    /// Where the part's wall steps down, the columns on the step are neither rest nor gouge for either height: a part with
    /// a floor at z = 4 for x 0..10 and a ledge at z = 10 for x 10..20; material at 4 over x = 9 (next to the ledge) is on size,
    /// material at 10 over x = 10 (next to the floor) too.
    #[test]
    fn manufacture_material_a_column_on_a_wall_is_on_size() {
        let floor = [[[0.0, 0.0, 4.0], [10.0, 0.0, 4.0], [10.0, 20.0, 4.0]], [[0.0, 0.0, 4.0], [10.0, 20.0, 4.0], [0.0, 20.0, 4.0]]];
        let ledge = [[[10.0, 0.0, 10.0], [20.0, 0.0, 10.0], [20.0, 20.0, 10.0]], [[10.0, 0.0, 10.0], [20.0, 20.0, 10.0], [10.0, 20.0, 10.0]]];
        let both: Vec<_> = floor.iter().chain(&ledge).copied().collect();
        let h = Heights::build(&both, [0.0, 0.0], 1.0, 20, 20);
        assert_eq!(h.classify(9, 5, 4.0, 0.05).0, Class::OnSize);
        assert_eq!(h.classify(9, 5, 10.0, 0.05).0, Class::OnSize);
        assert_eq!(h.classify(10, 5, 10.0, 0.05).0, Class::OnSize);
        assert_eq!(h.classify(10, 5, 4.0, 0.05).0, Class::OnSize);
        // Away from the wall it is decided.
        assert_eq!(h.classify(3, 5, 10.0, 0.05).0, Class::Rest(3));
        assert_eq!(h.classify(15, 5, 4.0, 0.05).0, Class::Gouge);
    }

    /// The mesh splits a top face by class and puts a gouge on the part: stock 10 high, the part's top at 10 over x 0..10, the slot
    /// cut 4 deep through the part's top at x 4..16 along y = 10: its floor (z 6) under the part's top is a gouge patch drawn at
    /// the part's height; the untouched stock over the part would be on size (z = 10).
    #[test]
    fn manufacture_material_mesh_marks_the_gouge_on_the_part() {
        let top = vec![[[0.0, 0.0, 10.0], [20.0, 0.0, 10.0], [20.0, 20.0, 10.0]], [[0.0, 0.0, 10.0], [20.0, 20.0, 10.0], [0.0, 20.0, 10.0]]];
        let mut m = Machine::new(plan(slot_points(4.0), 0.5, top)).expect("machine");
        let total = m.plan.total();
        let mesh = m.show(total);
        let gouge: Vec<&Quad> = mesh.quads.iter().filter(|q| q.class == Class::Gouge).collect();
        assert!(!gouge.is_empty());
        assert!(gouge.iter().all(|q| q.p.iter().all(|p| p[2] > 10.0 && p[2] < 10.2)), "{:?}", gouge[0]);
        // Over the slot the patch covers (about) the floor of the slot: x 4..16 (+ the round ends), y 7..13.
        let area: f64 = gouge.iter().map(|q| f64::from((q.p[1][0] - q.p[0][0]).abs() * (q.p[3][1] - q.p[0][1]).abs())).sum();
        assert!(area > 80.0 && area < 120.0, "{area}");
        assert!(mesh.quads.iter().any(|q| q.class == Class::OnSize));
        assert!(!mesh.truncated);
    }

    /// A tool that has no shape cuts nothing and says so.
    #[test]
    fn manufacture_material_unusable_tool_is_counted_as_skipped() {
        let mut p = (*plan(slot_points(4.0), 0.5, Vec::new())).clone();
        p.ops[0].tool = tool(0.0);
        let mut m = Machine::new(Arc::new(p)).expect("machine");
        while m.work(None).is_some() {}
        assert_eq!(m.totals().skipped_moves, 4);
        assert_eq!(m.grid.volume(), 20.0 * 20.0 * 10.0);
    }

    /// A flat top has the normal (0, 0, 1) at every corner and stays one face; a plane z = 0.5 x has the analytic normal
    /// (-0.5, 0, 1) / sqrt(1.25) and is a face per column; a step of 5 mm on 0.5 mm columns (over the 1 mm limit) is hard.
    #[test]
    fn manufacture_material_smooth_normals_follow_the_surface_and_keep_walls() {
        let cell = 0.5;
        let jump = WALL_CELLS * cell;
        let flat = |_: isize, _: isize| Some(3.0);
        assert_eq!(corner_normal(&flat, 4, 4, cell, jump), Some(UP));
        let ramp = |ix: isize, _: isize| Some(0.5 * (ix as f64 + 0.5) * cell);
        let len = 1.25_f64.sqrt();
        let got = corner_normal(&ramp, 4, 4, cell, jump).expect("smooth");
        assert!((f64::from(got[0]) + 0.5 / len).abs() < 1e-6 && got[1].abs() < 1e-6 && (f64::from(got[2]) - 1.0 / len).abs() < 1e-6, "{got:?}");
        let step = |ix: isize, _: isize| Some(if ix < 4 { 0.0 } else { 5.0 });
        assert_eq!(corner_normal(&step, 4, 4, cell, jump), None);
        assert_eq!(corner_normal(&|ix: isize, _: isize| (ix >= 0).then_some(1.0), 0, 3, cell, jump), None);
        let n_flat = |ix, iy| corner_normal(&flat, ix, iy, cell, jump);
        assert_eq!(top_strip(2, 9, 3, &n_flat, true), vec![(2, 9, None)]);
        let n_ramp = |ix, iy| corner_normal(&ramp, ix, iy, cell, jump);
        let strip = top_strip(2, 9, 3, &n_ramp, true);
        assert_eq!(strip.len(), 7);
        assert!(strip.iter().all(|(a, b, ns)| b - a == 1 && ns.is_some_and(|ns| ns.iter().all(|n| *n == got))));
        assert_eq!(top_strip(2, 9, 3, &n_ramp, false), vec![(2, 9, None)]);
    }

    /// A riser of the staircase of a slope (0.25 high, under the 1 mm limit) gets the surface's normal at its corners, one face per
    /// column; a wall of 4 mm stays whole with its own normal.
    #[test]
    fn manufacture_material_risers_of_a_slope_are_smoothed_and_walls_are_not() {
        let cell = 0.5;
        let jump = WALL_CELLS * cell;
        let ramp = |ix: isize, _: isize| Some(0.5 * (ix as f64 + 0.5) * cell);
        let normal = |ix, iy| corner_normal(&ramp, ix, iy, cell, jump);
        let n = [1.0, 0.0, 0.0];
        let riser = [[2.0, 0.0, 0.5], [2.0, 1.5, 0.5], [2.0, 1.5, 0.75], [2.0, 0.0, 0.75]];
        let faces = smooth_wall(riser, n, [0.0, 0.0], cell, jump, &normal, true);
        assert_eq!(faces.len(), 3);
        let len = 1.25_f64.sqrt();
        for (_, ns) in &faces {
            assert!(ns.iter().all(|v| (f64::from(v[0]) + 0.5 / len).abs() < 1e-6 && (f64::from(v[2]) - 1.0 / len).abs() < 1e-6), "{ns:?}");
        }
        let wall = [[2.0, 0.0, 0.0], [2.0, 1.5, 0.0], [2.0, 1.5, 4.0], [2.0, 0.0, 4.0]];
        let faces = smooth_wall(wall, n, [0.0, 0.0], cell, jump, &normal, true);
        assert_eq!(faces, vec![(wall, [n; 4])]);
    }

    /// A slot through a flat stock: the tops are flat and its walls (4 mm, over the limit) are real, so every corner keeps the
    /// face's own normal.
    #[test]
    fn manufacture_material_mesh_keeps_flat_tops_and_slot_walls_hard() {
        let mut m = Machine::new(plan(slot_points(4.0), 0.5, Vec::new())).expect("machine");
        let total = m.plan.total();
        let mesh = m.show(total);
        assert!(!mesh.quads.is_empty());
        assert!(mesh.quads.iter().all(|q| q.ns == [q.n; 4]), "{:?}", mesh.quads.iter().find(|q| q.ns != [q.n; 4]));
    }

    /// The smooth height at a corner is the mean of the four columns around it: on the ramp z = 0.5 x that is the ramp's own height at
    /// the corner; flat stays flat; a wall (over the limit) or a missing column gives none.
    #[test]
    fn manufacture_material_corner_height_is_the_mean_of_four_columns() {
        let cell = 0.5;
        let jump = WALL_CELLS * cell;
        let ramp = |ix: isize, _: isize| Some(0.5 * (ix as f64 + 0.5) * cell);
        let got = corner_height(&ramp, 4, 4, jump).expect("smooth");
        assert!((got - 0.5 * 4.0 * cell).abs() < 1e-12, "{got}");
        assert_eq!(corner_height(&|_: isize, _: isize| Some(3.0), 4, 4, jump), Some(3.0));
        assert_eq!(corner_height(&|ix: isize, _: isize| Some(if ix < 4 { 0.0 } else { 5.0 }), 4, 4, jump), None);
        assert_eq!(corner_height(&|ix: isize, _: isize| (ix >= 0).then_some(1.0), 0, 3, jump), None);
    }

    /// A groove of a ball cutter: its sloped faces meet at the same height at every shared corner (no staircase), they are not flat,
    /// and no riser of the grid's staircase is left between them (a side face keeps only its own normal).
    #[test]
    fn manufacture_material_sloped_tops_are_continuous_and_risers_gone() {
        let mut p = (*plan(slot_points(4.0), 0.25, Vec::new())).clone();
        p.ops[0].tool = Tool::new(1, ToolKind::BallEndmill, 6.0, 20.0);
        let mut m = Machine::new(Arc::new(p)).expect("machine");
        let total = m.plan.total();
        let mesh = m.show(total);
        let mut corners: std::collections::BTreeMap<(i64, i64), f32> = std::collections::BTreeMap::new();
        let (mut lowest, mut highest) = (f32::INFINITY, f32::NEG_INFINITY);
        for q in &mesh.quads {
            if q.n[2].abs() <= 0.5 {
                assert_eq!(q.ns, [q.n; 4], "a riser must be hard");
            } else if q.n[2] > 0.5 && q.ns != [q.n; 4] {
                for c in q.p {
                    let key = ((f64::from(c[0]) * 1000.0).round() as i64, (f64::from(c[1]) * 1000.0).round() as i64);
                    // Only the groove's floor (within 1 mm of its centre line, y = 10, x = 6..14): at its steep flanks and ends a corner may touch a
                    // wall, where the columns keep their own heights.
                    if (c[1] - 10.0).abs() > 1.0 || !(6.0..=14.0).contains(&c[0]) {
                        continue;
                    }
                    let at = *corners.entry(key).or_insert(c[2]);
                    assert!((at - c[2]).abs() < 1e-4, "corner {key:?}: {at} vs {}", c[2]);
                    lowest = lowest.min(c[2]);
                    highest = highest.max(c[2]);
                }
            }
        }
        assert!(!corners.is_empty(), "the groove has sloped tops");
        assert!(highest - lowest > 0.05, "the sloped tops are not one height: {lowest}..{highest}");
    }

    /// Between two points the material is cut a part of the way: its volume lies between that at the two points, the move's share
    /// is the share of the way, the grid itself stays at the point, and only a feed move within an operation has parts.
    #[test]
    fn manufacture_material_part_of_a_move_is_cut_on_a_copy() {
        let mut m = Machine::new(plan(slot_points(4.0), 0.5, Vec::new())).expect("machine");
        m.run(2);
        let (v2, mid) = (m.grid.volume(), m.partial(2, 4).expect("a feed move").volume());
        assert_eq!(m.grid.volume(), v2, "the grid stays at the point");
        m.run(3);
        let v3 = m.grid.volume();
        // Points 2 -> 3 run x = 4 .. 16 at the same depth: halfway (x = 10) is half of the cut length, 24 mm³ per mm.
        assert!(v3 < mid && mid < v2, "{v3} < {mid} < {v2}");
        assert!(((v2 - mid) - 0.5 * (v2 - v3)).abs() < 0.03 * (v2 - v3), "{} of {}", v2 - mid, v2 - v3);
        // No part at a rapid (point 3 is one), at an operation's start or with part 0.
        assert!(m.partial(3, 4).is_none() && m.partial(0, 4).is_none() && m.partial(2, 0).is_none());
        // The mesh carries the part it was asked for and differs from the one at the point; part 0 is the point's own.
        let whole = m.show(2);
        let halfway = m.show_part(2, 4);
        assert_eq!((halfway.at, halfway.part), (2, 4));
        assert_ne!(halfway.quads, whole.quads);
        assert_eq!(m.show_part(2, 0).quads, whole.quads);
        assert_eq!(m.show(3).quads, m.show_part(3, 4).quads, "a rapid has no parts");
    }

    /// The part of a move follows the time between the two points; at a point it is 0.
    #[test]
    fn manufacture_material_position_part_follows_the_time_between_points() {
        let m = Material::new(plan(slot_points(4.0), 0.5, Vec::new()).as_ref().clone(), vec![vec![0.0, 1.0, 2.0, 3.0]], false);
        assert_eq!(m.position_part(1.5), (2, 4));
        assert_eq!(m.position_part(2.0), (3, 0));
        assert_eq!(m.position_part(1.99), (2, 7));
        assert_eq!(m.position_part(0.0), (1, 0));
        assert_eq!(m.position_part(9.0), (4, 0));
    }

    /// A roughing path like Test.sc's (stock 50 x 25 x 20, cutter 10 mm): five levels of zigzag rows with a point every 0.5 mm.
    #[cfg(test)]
    fn bench_points() -> Vec<[f64; 4]> {
        let mut pts = vec![[5.0, 2.0, 25.0, 0.0]];
        for (level, z) in [16.0, 12.0, 8.0, 4.0, 1.0].into_iter().enumerate() {
            for row in 0..26 {
                let y = 2.0 + 0.8 * f64::from(row);
                let forward = (row + level as i32) % 2 == 0;
                for k in 0..=80 {
                    let x = if forward { 5.0 + 0.5 * f64::from(k) } else { 45.0 - 0.5 * f64::from(k) };
                    pts.push([x, y, z, 600.0]);
                }
            }
        }
        pts
    }

    /// The plan of [`bench_points`] with the stock 50 x 25 x 20 and the part `model`.
    fn bench_plan(cell: f64, model: Vec<[[f64; 3]; 3]>) -> Arc<Plan> {
        let points = bench_points();
        let frame = Frame { o: [0.0; 3], x: [1.0, 0.0, 0.0], y: [0.0, 1.0, 0.0], z: [0.0, 0.0, 1.0] };
        let marks = (0..points.len()).collect();
        Arc::new(Plan {
            frame,
            stock: ([0.0; 3], [50.0, 25.0, 20.0]),
            cell,
            ops: vec![PlanOp { tool: tool(10.0), points, marks, axis: [0.0, 0.0, 1.0] }],
            model,
        })
    }

    /// Timing of the simulation at a cell width (run with `--ignored --nocapture`): the run through the program, the mesh, a jump and
    /// scrubbing, a part of a move.
    #[test]
    #[ignore = "a timing, not a test"]
    fn manufacture_material_bench_cell_costs() {
        use std::time::Instant;
        for cell in [0.25, 0.1] {
            let plan = bench_plan(cell, Vec::new());
            let total = plan.total();
            let mut m = Machine::new(plan).expect("machine");
            let (nx, ny) = m.grid.size();
            let t = Instant::now();
            while m.work(None).is_some() {}
            let run = t.elapsed();
            let checkpoints = m.checkpoints.len();
            let t = Instant::now();
            let surface = m.grid.surface_mesh_clipped(MOST_QUADS);
            let surface_time = t.elapsed();
            let t = Instant::now();
            let mesh = m.show(total);
            let mesh_time = t.elapsed();
            let t = Instant::now();
            let _ = m.show(total / 2);
            let jump = t.elapsed();
            let t = Instant::now();
            let mid_surface = m.grid.surface_mesh_clipped(MOST_QUADS).positions.len() / 4;
            let mid_surface_time = t.elapsed();
            let t = Instant::now();
            let _ = m.show(total / 2);
            let mid_mesh = t.elapsed();
            let t = Instant::now();
            let _ = m.show(total / 2 + 1);
            let small = t.elapsed();
            let _ = m.show(total / 2);
            let t = Instant::now();
            for k in 1..=10 {
                let _ = m.show(total / 2 + k * 50);
            }
            let scrub = t.elapsed() / 10;
            let _ = m.show(total / 2);
            let t = Instant::now();
            let part = m.partial(total / 2, 4).is_some();
            let clone_cut = t.elapsed();
            let t = Instant::now();
            let _ = m.show_part(total / 2, 4);
            let part_mesh = t.elapsed();
            println!(
                "BENCH cell {cell}: {nx}x{ny} columns, {total} points | run {run:?} ({checkpoints} checkpoints) | surface {surface_time:?} ({} quads, truncated {}) | show-all {mesh_time:?} ({} quads) | jump back {jump:?} | mid-run surface {mid_surface_time:?} ({mid_surface} quads), mesh {mid_mesh:?}, one point on {small:?} | scrub +50 points {scrub:?} | part cut {clone_cut:?} ({part}) | show_part {part_mesh:?}",
                surface.positions.len() / 4,
                surface.truncated,
                mesh.quads.len(),
            );
        }
    }

    /// What a mesh is, as sums over its quads by class and direction: the area, and the area times the centre, the mean shading normal.
    fn mesh_sums(mesh: &MaterialMesh) -> std::collections::BTreeMap<String, [f64; 7]> {
        let mut out: std::collections::BTreeMap<String, [f64; 7]> = std::collections::BTreeMap::new();
        for q in &mesh.quads {
            let p = q.p.map(|v| v.map(f64::from));
            let tri = |a: usize, b: usize, c: usize| {
                let (u, v) = ([p[b][0] - p[a][0], p[b][1] - p[a][1], p[b][2] - p[a][2]], [p[c][0] - p[a][0], p[c][1] - p[a][1], p[c][2] - p[a][2]]);
                let cr = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
                0.5 * (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt()
            };
            let area = tri(0, 1, 2) + tri(0, 2, 3);
            let centre = [0, 1, 2].map(|i| p.iter().map(|v| v[i]).sum::<f64>() / 4.0);
            let ns = [0, 1, 2].map(|i| q.ns.iter().map(|v| f64::from(v[i])).sum::<f64>() / 4.0);
            let key = format!("{:?} {:?}", q.class, q.n.map(|v| (v * 2.0).round() as i32));
            let e = out.entry(key).or_insert([0.0; 7]);
            for (slot, v) in e.iter_mut().zip([area, area * centre[0], area * centre[1], area * centre[2], area * ns[0], area * ns[1], area * ns[2]])
            {
                *slot += v;
            }
        }
        out
    }

    fn same_sums(a: &MaterialMesh, b: &MaterialMesh, what: &str) {
        let (sa, sb) = (mesh_sums(a), mesh_sums(b));
        assert_eq!(sa.keys().collect::<Vec<_>>(), sb.keys().collect::<Vec<_>>(), "{what}: the kinds of faces");
        for (k, va) in &sa {
            for (i, (x, y)) in va.iter().zip(&sb[k]).enumerate() {
                assert!((x - y).abs() <= 1e-4 * x.abs().max(y.abs()).max(1.0), "{what}: {k} sum {i}: {x} vs {y}");
            }
        }
        assert_eq!(a.truncated, b.truncated, "{what}");
    }

    /// The mesh put together from tiles is the same surface as the one in a piece: the same areas, centres and shading normals by
    /// class and direction (the quads are cut at the tiles' edges, so their number differs), going forward, jumping back and
    /// forth, with the part's heights for the colours.
    #[test]
    fn manufacture_material_tiled_mesh_is_the_whole_surface() {
        let plate = |z: f64, w: f64, d: f64| vec![[[0.0, 0.0, z], [w, 0.0, z], [w, d, z]], [[0.0, 0.0, z], [w, d, z], [0.0, d, z]]];
        let mut groove = (*plan(slot_points(4.0), 0.25, plate(6.0, 20.0, 20.0))).clone();
        groove.ops[0].tool = Tool::new(1, ToolKind::BallEndmill, 6.0, 20.0);
        let scenarios: Vec<(&str, Arc<Plan>)> = vec![
            ("slot", plan(slot_points(4.0), 0.25, Vec::new())),
            ("slot with part", plan(slot_points(4.0), 0.25, plate(6.0, 20.0, 20.0))),
            ("ball groove", Arc::new(groove)),
            ("roughing", bench_plan(0.25, Vec::new())),
            ("roughing with part", bench_plan(0.25, plate(8.0, 50.0, 25.0))),
        ];
        for (name, plan) in scenarios {
            let total = plan.total();
            let mut m = Machine::new(plan).expect("machine");
            for at in [total / 3, 2 * total / 3, total, total / 2, total, 1, total / 4] {
                let tiled = m.show(at);
                let whole = m.mesh_whole(&m.grid, 0);
                same_sums(&tiled, &whole, &format!("{name} at {at}"));
                assert!(!tiled.quads.is_empty());
            }
        }
    }

    /// The cache is used: the same position again makes no tile; one more point makes only the tiles it touches; going back and
    /// coming again gives the same mesh as a machine that never had a cache.
    #[test]
    fn manufacture_material_tiles_are_made_again_only_where_the_grid_changed() {
        let plan = bench_plan(0.25, Vec::new());
        let total = plan.total();
        let mut m = Machine::new(plan.clone()).expect("machine");
        let (nx, ny) = m.grid.size();
        let tiles = nx.div_ceil(TILE) * ny.div_ceil(TILE);
        let _ = m.show(total / 2);
        assert_eq!(m.tiles.built, tiles, "the first mesh makes every tile");
        let before = m.tiles.built;
        let _ = m.show(total / 2);
        assert_eq!(m.tiles.built, before, "the same position makes none");
        let _ = m.show(total / 2 + 1);
        let few = m.tiles.built - before;
        assert!(few > 0 && few < tiles, "one point touched {few} of {tiles} tiles");
        let back = m.show(total / 4);
        let mut fresh = Machine::new(plan).expect("machine");
        let reference = fresh.show(total / 4);
        assert_eq!(back.quads, reference.quads, "after a jump back the tiles are those of the grid there");
        // A part of a move is cut on a copy and meshed through the same tiles; the grid's own tiles are then made again as needed.
        let with_part = m.show_part(total / 2, 4);
        let without = m.show(total / 2);
        let mut fresh = Machine::new(bench_plan(0.25, Vec::new())).expect("machine");
        assert_eq!(without.quads, fresh.show(total / 2).quads);
        assert_ne!(with_part.quads, without.quads);
    }
}
