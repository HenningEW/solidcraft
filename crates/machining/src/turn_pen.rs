//! The pen of the turning operations that write their path straight in the machine's `(r, z)`:
//! grooving, parting off, drilling and thread turning. It keeps the moves, the time and the smallest
//! diameter, and does the arcs' sense. The path is `(X = r, Y = 0, Z = z)`, feeds in mm per
//! revolution, like that of [`crate::turn_plan`].

use cad_values::{Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::path::{Move, Toolpath};
use crate::turn_tool::TurnCutting;

/// How the spindle runs: constant surface speed (the rpm follows the diameter) or one fixed speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Spin {
    Css,
    Fixed(f64),
}

pub(crate) struct Pen {
    pub(crate) moves: Vec<Move>,
    pub(crate) at: Option<(f64, f64)>,
    cut: TurnCutting,
    spin: Spin,
    pub(crate) minutes: f64,
    pub(crate) min_d: f64,
}

impl Pen {
    pub(crate) fn new(cut: &TurnCutting, spin: Spin) -> Pen {
        let mut pen = Pen { moves: Vec::new(), at: None, cut: cut.clone(), spin, minutes: 0.0, min_d: f64::INFINITY };
        if let Spin::Fixed(rpm) = spin {
            pen.moves.push(Move::Spindle { rpm });
        }
        pen
    }

    fn rpm(&self, r0: f64, r1: f64) -> f64 {
        match self.spin {
            Spin::Fixed(rpm) => rpm.max(1.0),
            Spin::Css => self.cut.rpm_at(2.0 * r0.abs().max(r1.abs()).max(0.01)).max(1.0),
        }
    }

    pub(crate) fn rapid(&mut self, r: f64, z: f64) {
        if self.at.is_some_and(|(a, b)| (a - r).abs() < 1e-9 && (b - z).abs() < 1e-9) {
            return;
        }
        self.moves.push(Move::Rapid { to: Vec3::new(r, 0.0, z) });
        self.at = Some((r, z));
    }

    fn note(&mut self, to: (f64, f64), len: f64, feed: f64) {
        if let Some(a) = self.at {
            self.min_d = self.min_d.min(2.0 * a.0.abs().min(to.0.abs()).max(0.01));
            self.minutes += len / (feed.max(1e-9) * self.rpm(a.0, to.0));
        }
    }

    pub(crate) fn feed(&mut self, r: f64, z: f64, feed: f64) {
        if let Some((a, b)) = self.at {
            let len = Vec2::new(a, b).dist(Vec2::new(r, z));
            if len < 1e-9 {
                return;
            }
            self.note((r, z), len, feed);
        }
        self.moves.push(Move::Feed { to: Vec3::new(r, 0.0, z), feed });
        self.at = Some((r, z));
    }

    /// A line cut with the spindle's lead: `lead` mm of Z per revolution.
    pub(crate) fn thread(&mut self, r: f64, z: f64, lead: f64) {
        if let Some((a, b)) = self.at {
            let len = Vec2::new(a, b).dist(Vec2::new(r, z));
            if len < 1e-9 {
                return;
            }
            self.note((r, z), len, lead);
        }
        self.moves.push(Move::Thread { to: Vec3::new(r, 0.0, z), lead });
        self.at = Some((r, z));
    }

    /// An arc about `center` (r, z) to `to`; `ccw` in the sense of increasing angle from +r towards +z.
    pub(crate) fn arc(&mut self, to: (f64, f64), center: (f64, f64), ccw: bool, feed: f64) {
        if let Some((a, b)) = self.at {
            let (u, v) = (Vec2::new(a - center.0, b - center.1), Vec2::new(to.0 - center.0, to.1 - center.1));
            let d = crate::piece::wrap(v.angle() - u.angle());
            let sweep = if ccw { d } else { d - std::f64::consts::TAU };
            self.note(to, u.len() * sweep.abs(), feed);
        }
        self.moves.push(Move::ArcXz { to: Vec3::new(to.0, 0.0, to.1), center: Vec2::new(center.0, center.1), ccw, feed });
        self.at = Some(to);
    }

    pub(crate) fn dwell(&mut self, seconds: f64) {
        if seconds > 0.0 {
            self.moves.push(Move::Dwell { seconds });
            self.minutes += seconds / 60.0;
        }
    }

    pub(crate) fn finish(self) -> (Toolpath, f64, f64) {
        let d = if self.min_d.is_finite() { self.min_d } else { 0.0 };
        (Toolpath { moves: self.moves }, self.minutes, d)
    }
}

/// The stock, the holder and the machine an operation works with (what every turning operation of this
/// family is given besides its own parameters).
#[derive(Clone, Copy, Debug)]
pub struct Base<'a> {
    pub stock: crate::turn_profile::Rect,
    /// The part of the stock's length (Z) that is free to cut (not held); `None`: all.
    pub free_z: Option<(f64, f64)>,
    pub chuck_at_max_z: bool,
    pub tool: &'a crate::tool::Tool,
    /// The key of the workpiece material in the library.
    pub material: Option<&'a str>,
    pub machine: Option<&'a crate::machine::Machine>,
}

impl Base<'_> {
    /// The stock's range along the plane's x (towards the chuck) and the free part of it.
    pub(crate) fn x_ranges(&self, cz: f64) -> ((f64, f64), (f64, f64)) {
        let sorted = |a: f64, b: f64| (a.min(b), a.max(b));
        let sx = sorted(cz * self.stock.z0, cz * self.stock.z1);
        let win = match self.free_z {
            Some((a, b)) => {
                let f = sorted(cz * a, cz * b);
                (f.0.max(sx.0), f.1.min(sx.1))
            }
            None => sx,
        };
        (sx, win)
    }
}

/// What a grooving, parting or thread tool is.
#[derive(Clone, Copy, Debug)]
pub(crate) struct EdgeTool {
    /// Width of the cutting edge: of a grooving or parting insert, 0 for a thread tool (mm).
    pub(crate) width: f64,
    /// Corner radius (mm).
    pub(crate) rho: f64,
    pub(crate) internal: bool,
}

/// Reads a tool of one of `kinds` with its insert.
pub(crate) fn edge_tool(tool: &crate::tool::Tool, kinds: &[crate::tool::ToolKind], what: &str, needs_width: bool) -> crate::Result<EdgeTool> {
    if !kinds.contains(&tool.kind) {
        return crate::invalid(format!(
            "tool {} is a {}: {what} needs a {}",
            tool.number,
            tool.kind.label(),
            kinds.iter().map(|k| k.label()).collect::<Vec<_>>().join(" or ")
        ));
    }
    let Some(data) = &tool.turning else {
        return crate::invalid(format!("tool {} has no insert and holder data (turning data)", tool.number));
    };
    let width = match (data.groove_width, data.insert.edge_length) {
        (Some(w), _) => w,
        (None, Some(w)) if needs_width => w,
        _ => {
            if needs_width {
                return crate::invalid(format!("tool {}: the width of the grooving insert is unknown: enter `groove_width`", tool.number));
            }
            0.0
        }
    };
    if !(width.is_finite() && (0.0..=100.0).contains(&width)) {
        return crate::invalid(format!("tool {}: the width of the insert must be above 0", tool.number));
    }
    let rho = data.insert.corner_radius.unwrap_or(0.0);
    Ok(EdgeTool { width, rho, internal: data.holder.internal })
}

/// Cutting data of an operation with a tool that has no wedge: the corner radius only decides the feed limit.
pub(crate) fn plain_cutting(
    base: &Base,
    rho: f64,
    finishing: bool,
    speed: Option<f64>,
    feed: Option<f64>,
    rpm_limit: Option<f64>,
) -> crate::Result<TurnCutting> {
    let wedge = crate::turn_tool::Wedge {
        lo: 0.0,
        hi: std::f64::consts::PI,
        rho,
        edge: base.tool.flute_length.max(1.0),
        round: false,
        hand: crate::turning::Hand::Neutral,
        clearance: None,
        tip: (0.0, 0.0),
        kappa_known: false,
    };
    crate::turn_tool::cutting(base.tool, &wedge, base.material, finishing, &crate::turn_tool::TypedCutting { speed, feed, rpm_limit }, base.machine)
}

/// The plan of one of these operations, written in the common form of [`crate::turn_plan::TurnPlan`].
pub(crate) fn plan_of(
    pen: Pen,
    cut: TurnCutting,
    warnings: Vec<String>,
    depth: f64,
    levels: Vec<f64>,
    runs: usize,
    length: f64,
) -> crate::turn_plan::TurnPlan {
    let (path, minutes, min_diameter) = pen.finish();
    crate::turn_plan::TurnPlan { path, warnings, cutting: cut, depth, levels, runs, relief: Vec::new(), chain_length: length, min_diameter, minutes }
}

/// Adds `note` once.
pub(crate) fn note(v: &mut Vec<String>, s: impl Into<String>) {
    let s = s.into();
    if !v.contains(&s) {
        v.push(s);
    }
}
