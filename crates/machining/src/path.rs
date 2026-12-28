//! Toolpaths: the moves of the tool tip's centre in work coordinates.

use std::f64::consts::TAU;

use cad_values::{Vec2, Vec3};
use serde::{Deserialize, Serialize};
use solidcraft_geom::prelude::*;

use crate::piece::wrap;
use cad_geom::det::DetMath;

/// Most moves in one toolpath.
pub const MAX_MOVES: usize = 2_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Move {
    /// Positioning at the machine's rapid rate; never through material.
    Rapid { to: Vec3 },
    /// Straight cut at `feed` mm/min.
    Feed { to: Vec3, feed: f64 },
    /// Circular cut about `center` in XY (a helix when Z changes), always less than a full
    /// turn: an arc that ends where it starts is no move at all.
    Arc { to: Vec3, center: Vec2, ccw: bool, feed: f64 },
    /// Pause with the spindle running.
    Dwell { seconds: f64 },
    /// The controller's cutter radius compensation changes before the next move: on to the left
    /// or right of the programmed path with the tool's offset number `d`, or off. The tool does
    /// not move; the programmed path of the moves in between is the part contour.
    Compensate { mode: CompMode, d: u32 },
    /// The spindle changes its speed (rev/min, same direction) before the next move: slower while
    /// the tool goes down into full material, back to the operation's speed after.
    Spindle { rpm: f64 },
    /// Circular cut in the X-Z plane, for turning: `to` has `y` 0, `center` holds the centre's X
    /// (the radius from the turning axis) and Z. `ccw` is the sense of increasing angle from +X
    /// towards +Z (the usual maths sense of a plane with X to the right and Z up); a post maps it
    /// to its G2/G3 for the plane it works in (G18) and must check that sense for its control.
    /// Always less than a full turn. A turning path's `feed` is in mm per revolution.
    ArcXz { to: Vec3, center: Vec2, ccw: bool, feed: f64 },
    /// A straight cut of a thread on a lathe: the spindle and the axis move together, `lead` mm along
    /// Z per revolution (the pitch times the number of starts), so a post writes G32/G33 or
    /// one pass of a threading cycle. The spindle runs at the speed of the last `Spindle` move.
    Thread { to: Vec3, lead: f64 },
}

/// A cutter radius compensation setting (G41, G42, G40).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CompMode {
    /// The tool is on the left of the programmed path, looking along it (G41).
    Left,
    /// The tool is on the right of the programmed path (G42).
    Right,
    /// Compensation off (G40).
    Off,
}

impl CompMode {
    /// The word a post writes: `"left"`, `"right"` or `"off"`.
    pub fn name(self) -> &'static str {
        match self {
            CompMode::Left => "left",
            CompMode::Right => "right",
            CompMode::Off => "off",
        }
    }
}

impl Move {
    /// Where the tool is after the move (`None`: it stays).
    pub fn target(&self) -> Option<Vec3> {
        match *self {
            Move::Rapid { to } | Move::Feed { to, .. } | Move::Arc { to, .. } | Move::ArcXz { to, .. } | Move::Thread { to, .. } => Some(to),
            Move::Dwell { .. } | Move::Compensate { .. } | Move::Spindle { .. } => None,
        }
    }
}

/// Signed angle (positive = counter-clockwise) of an arc move from `from` to `to`; zero when
/// the two coincide in XY.
pub fn arc_sweep(from: Vec3, to: Vec3, center: Vec2, ccw: bool) -> f64 {
    let (a, b) = (Vec2::new(from.x, from.y) - center, Vec2::new(to.x, to.y) - center);
    if a.dist(b) <= 1e-9 {
        return 0.0;
    }
    let delta = wrap(b.angle() - a.angle());
    if ccw { delta } else { delta - TAU }
}

/// Signed angle (positive = counter-clockwise from +X to +Z) of an [`Move::ArcXz`] from `from` to
/// `to` about `center` (X, Z); zero when the two coincide in X and Z.
pub fn arc_sweep_xz(from: Vec3, to: Vec3, center: Vec2, ccw: bool) -> f64 {
    let (a, b) = (Vec2::new(from.x, from.z) - center, Vec2::new(to.x, to.z) - center);
    if a.dist(b) <= 1e-9 {
        return 0.0;
    }
    let delta = wrap(b.angle() - a.angle());
    if ccw { delta } else { delta - TAU }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Toolpath {
    pub moves: Vec<Move>,
}

/// Lengths and time of a toolpath.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PathStats {
    /// Distance travelled at feed (mm).
    pub cut_length: f64,
    /// Distance travelled at rapid (mm).
    pub rapid_length: f64,
    /// Time at feed, including dwells (minutes).
    pub cut_minutes: f64,
    /// Lowest Z reached (mm); `None` for a path without moves.
    pub lowest_z: Option<f64>,
}

impl Toolpath {
    /// Ends at `z` or above: straight up from where the last cut left the tool, so that a tool change or
    /// the next operation never starts beside or in the part.
    pub fn rise_to(&mut self, z: f64) {
        if let Some(at) = self.moves.iter().rev().find_map(Move::target)
            && at.z < z - 1e-9
        {
            self.moves.push(Move::Rapid { to: Vec3::new(at.x, at.y, z) });
        }
    }

    /// The height the path starts from: the clearance of its operation.
    pub fn start_height(&self) -> Option<f64> {
        self.moves.iter().find_map(Move::target).map(|p| p.z)
    }

    pub fn stats(&self) -> PathStats {
        let mut s = PathStats::default();
        let mut pos: Option<Vec3> = None;
        for m in &self.moves {
            match *m {
                Move::Rapid { to } => s.rapid_length += pos.map_or(0.0, |p| p.dist(to)),
                Move::Feed { to, feed } => {
                    let len = pos.map_or(0.0, |p| p.dist(to));
                    s.cut_length += len;
                    s.cut_minutes += if feed > 0.0 { len / feed } else { 0.0 };
                }
                Move::Arc { to, center, ccw, feed } => {
                    let len = pos.map_or(0.0, |p| {
                        let r = Vec2::new(p.x, p.y).dist(center);
                        (r * arc_sweep(p, to, center, ccw)).det_hypot(to.z - p.z)
                    });
                    s.cut_length += len;
                    s.cut_minutes += if feed > 0.0 { len / feed } else { 0.0 };
                }
                Move::ArcXz { to, center, ccw, feed } => {
                    // A turning feed is per revolution: the time needs the spindle speed, which the turning plan knows.
                    let len = pos.map_or(0.0, |p| (Vec2::new(p.x, p.z) - center).len() * arc_sweep_xz(p, to, center, ccw).abs());
                    s.cut_length += len;
                    let _ = feed;
                }
                Move::Thread { to, .. } => s.cut_length += pos.map_or(0.0, |p| p.dist(to)),
                Move::Dwell { seconds } => s.cut_minutes += seconds.max(0.0) / 60.0,
                Move::Compensate { .. } | Move::Spindle { .. } => {}
            }
            if let Some(to) = m.target() {
                s.lowest_z = Some(s.lowest_z.map_or(to.z, |z: f64| z.min(to.z)));
                pos = Some(to);
            }
        }
        s
    }

    /// The path as points for display and checking: `(point, cutting)` where `cutting` says
    /// whether the tool reached the point at feed. Arcs are followed within `tol`.
    pub fn points(&self, tol: f64) -> Vec<(Vec3, bool)> {
        let mut out = Vec::new();
        let mut pos: Option<Vec3> = None;
        for m in &self.moves {
            match *m {
                Move::Rapid { to } => out.push((to, false)),
                Move::Feed { to, .. } | Move::Thread { to, .. } => out.push((to, true)),
                Move::Arc { to, center, ccw, .. } => {
                    if let Some(p) = pos {
                        let start = Vec2::new(p.x, p.y) - center;
                        let (r, sweep) = (start.len(), arc_sweep(p, to, center, ccw));
                        let tol = tol.max(1e-6);
                        let step = if tol < r { 2.0 * (1.0 - tol / r).det_acos() } else { TAU / 8.0 };
                        let n = ((sweep.abs() / step.max(1e-3)).ceil() as usize).clamp(1, 4096);
                        for i in 1..n {
                            let t = i as f64 / n as f64;
                            let q = center + Vec2::from_angle(start.angle() + sweep * t) * r;
                            out.push((q.extend(p.z + (to.z - p.z) * t), true));
                        }
                    }
                    out.push((to, true));
                }
                Move::ArcXz { to, center, ccw, .. } => {
                    if let Some(p) = pos {
                        let start = Vec2::new(p.x, p.z) - center;
                        let (r, sweep) = (start.len(), arc_sweep_xz(p, to, center, ccw));
                        let tol = tol.max(1e-6);
                        let step = if tol < r { 2.0 * cad_geom::det::acos(1.0 - tol / r) } else { TAU / 8.0 };
                        let n = ((sweep.abs() / step.max(1e-3)).ceil() as usize).clamp(1, 4096);
                        for i in 1..n {
                            let t = i as f64 / n as f64;
                            let q = center + Vec2::from_angle(start.angle() + sweep * t) * r;
                            out.push((Vec3::new(q.x, 0.0, q.y), true));
                        }
                    }
                    out.push((to, true));
                }
                Move::Dwell { .. } | Move::Compensate { .. } | Move::Spindle { .. } => {}
            }
            if let Some(to) = m.target() {
                pos = Some(to);
            }
        }
        out
    }
}
