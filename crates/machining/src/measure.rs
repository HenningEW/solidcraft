//! Measuring with a touch probe: the task a measuring operation describes and the path the probe
//! travels for it.
//!
//! The task says only WHAT is measured (an edge, a surface, a bore or a boss), where, how far the
//! probe may travel, how fast it probes, and what becomes of the result (a work offset, a tool
//! offset, or only a record). It is machine neutral: the measuring cycle itself is written by the
//! post, in the language of the machine's control. The calibration of the probe (ball radius and
//! length) is determined on the machine and used by the control's cycle: SolidCraft calculates
//! nothing with it. The path below is what the probe travels (approach, probing move, retract); the
//! simulation shows it and removes no material.

use cad_values::Vec3;
use serde::{Deserialize, Serialize};

use crate::path::{Move, Toolpath};
use crate::{Result, invalid};

/// What is measured.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MeasureKind {
    /// An edge or face square to X: the probe moves along X.
    #[default]
    EdgeX,
    /// An edge or face square to Y: the probe moves along Y.
    EdgeY,
    /// A surface square to Z (the top of the part): the probe moves down along Z.
    EdgeZ,
    /// The centre and diameter of a bore (`inside`) or a boss: the probe touches four points.
    Circle,
}

impl MeasureKind {
    pub fn key(self) -> &'static str {
        match self {
            MeasureKind::EdgeX => "edge_x",
            MeasureKind::EdgeY => "edge_y",
            MeasureKind::EdgeZ => "edge_z",
            MeasureKind::Circle => "circle",
        }
    }
}

/// Which value of a tool a measurement sets.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ToolValue {
    #[default]
    Length,
    Radius,
}

/// What becomes of the measured value.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "what", rename_all = "snake_case")]
pub enum MeasureTarget {
    /// Only recorded and shown, nothing is set.
    #[default]
    Report,
    /// The work offset number `offset` (1 to 6, the numbering of the setup's work offset) is set from the measured position.
    Origin { offset: u8 },
    /// The offset of tool `tool` is set: its length or its radius, as geometry or as wear.
    ToolOffset {
        tool: u32,
        #[serde(default)]
        value: ToolValue,
        #[serde(default)]
        wear: bool,
    },
}

impl MeasureTarget {
    pub fn key(self) -> &'static str {
        match self {
            MeasureTarget::Report => "report",
            MeasureTarget::Origin { .. } => "origin",
            MeasureTarget::ToolOffset { .. } => "tool_offset",
        }
    }
}

/// The measuring task of one operation. Lengths are in millimetres, in the setup's work coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MeasureParams {
    pub kind: MeasureKind,
    /// The nominal point: for an edge the nominal edge position on its axis and where along the other axes the probe goes (Z is the height
    /// at which an edge is touched); for a surface the nominal height at X and Y; for a circle its centre and the height inside or at the boss.
    pub position: [f64; 3],
    /// An edge: the probe comes from the positive side of the nominal edge (and moves in the negative direction), else from the negative side.
    pub from_positive: bool,
    /// A circle: the nominal diameter.
    pub diameter: f64,
    /// A circle: a bore (the probe is inside and moves outward) or a boss (the probe comes from outside and moves inward).
    pub inside: bool,
    /// How far the probe may travel on each side of the nominal point (the measuring path is twice this).
    pub travel: f64,
    /// The measuring feed (mm/min).
    pub feed: f64,
    /// The height the probe travels at between touch points (absolute Z), above everything it passes.
    pub clearance: f64,
    /// The largest deviation from the nominal value the control accepts (mm); 0: not checked.
    pub tolerance: f64,
    pub target: MeasureTarget,
}

impl Default for MeasureParams {
    fn default() -> Self {
        MeasureParams {
            kind: MeasureKind::EdgeX,
            position: [0.0; 3],
            from_positive: true,
            diameter: 0.0,
            inside: true,
            travel: 5.0,
            feed: 100.0,
            clearance: 10.0,
            tolerance: 0.0,
            target: MeasureTarget::Report,
        }
    }
}

const MOST: f64 = 1.0e6;

impl MeasureParams {
    pub fn validate(&self) -> Result<()> {
        let finite = self.position.iter().chain([&self.diameter, &self.travel, &self.feed, &self.clearance, &self.tolerance]).all(|v| v.is_finite());
        if !finite || self.position.iter().any(|v| v.abs() > MOST) {
            return invalid("the numbers of a measuring operation must be finite");
        }
        if !(self.travel > 0.0) || !(self.travel <= 1000.0) {
            return invalid("the measuring travel must be above 0 and at most 1000 mm");
        }
        if !(self.feed > 0.0) || !(self.feed <= MOST) {
            return invalid("the measuring feed must be above 0");
        }
        if !(self.tolerance >= 0.0) || !(self.tolerance <= 1000.0) {
            return invalid("the tolerance must be 0 or more");
        }
        let top = match self.kind {
            MeasureKind::EdgeZ => self.position[2] + self.travel,
            _ => self.position[2],
        };
        if !(self.clearance > top) {
            return invalid("the clearance height must be above the height the probe works at");
        }
        if self.kind == MeasureKind::Circle {
            if !(self.diameter > 0.0) || !(self.diameter <= 10_000.0) {
                return invalid("a bore or boss to measure needs its nominal diameter above 0");
            }
            if !self.inside && !(self.travel < self.diameter * 0.5) {
                return invalid("the travel past the surface of a boss must be less than its radius");
            }
        }
        match self.target {
            MeasureTarget::Origin { offset } if !(1..=6).contains(&offset) => invalid("a work offset is 1 to 6"),
            MeasureTarget::ToolOffset { tool, .. } if !(1..=9999).contains(&tool) => invalid("a tool offset names a tool from 1 to 9999"),
            _ => Ok(()),
        }
    }

    /// Where the probe stands when the probing starts (the first touch point's start).
    pub fn start(&self) -> Vec3 {
        let [x, y, z] = self.position;
        let side = if self.from_positive { 1.0 } else { -1.0 };
        match self.kind {
            MeasureKind::EdgeX => Vec3::new(x + side * self.travel, y, z),
            MeasureKind::EdgeY => Vec3::new(x, y + side * self.travel, z),
            MeasureKind::EdgeZ => Vec3::new(x, y, z + self.travel),
            MeasureKind::Circle if self.inside => Vec3::new(x, y, z),
            MeasureKind::Circle => Vec3::new(x + self.diameter * 0.5 + self.travel, y, z),
        }
    }

    /// What the probe travels: to the touch point's start at the clearance height, down, the probing move, back, and up again. A circle has
    /// four touch points (+X, +Y, -X, -Y). The probing moves are the only feed moves.
    pub fn path(&self) -> Result<Toolpath> {
        self.validate()?;
        let [x, y, z] = self.position;
        let (c, t, feed) = (self.clearance, self.travel, self.feed);
        let at = Vec3::new;
        let mut moves = Vec::new();
        let side = if self.from_positive { 1.0 } else { -1.0 };
        // (start, end) of every probing move.
        let mut touches: Vec<(Vec3, Vec3)> = Vec::new();
        match self.kind {
            MeasureKind::EdgeX => touches.push((at(x + side * t, y, z), at(x - side * t, y, z))),
            MeasureKind::EdgeY => touches.push((at(x, y + side * t, z), at(x, y - side * t, z))),
            MeasureKind::EdgeZ => touches.push((at(x, y, z + t), at(x, y, z - t))),
            MeasureKind::Circle => {
                let r = self.diameter * 0.5;
                for (dx, dy) in [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)] {
                    if self.inside {
                        // From the middle outward through the wall's nominal place.
                        touches.push((at(x, y, z), at(x + dx * (r + t), y + dy * (r + t), z)));
                    } else {
                        touches.push((at(x + dx * (r + t), y + dy * (r + t), z), at(x + dx * (r - t), y + dy * (r - t), z)));
                    }
                }
            }
        }
        for (from, to) in touches {
            moves.push(Move::Rapid { to: at(from.x, from.y, c) });
            moves.push(Move::Rapid { to: from });
            moves.push(Move::Feed { to, feed });
            moves.push(Move::Rapid { to: from });
            moves.push(Move::Rapid { to: at(from.x, from.y, c) });
        }
        Ok(Toolpath { moves })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feeds(path: &Toolpath) -> Vec<Vec3> {
        path.moves.iter().filter_map(|m| if let Move::Feed { to, .. } = m { Some(*to) } else { None }).collect()
    }

    #[test]
    fn an_edge_is_probed_through_its_nominal_place_from_the_chosen_side() {
        let p = MeasureParams { kind: MeasureKind::EdgeX, position: [10.0, 5.0, -3.0], travel: 4.0, clearance: 20.0, ..MeasureParams::default() };
        let path = p.path().unwrap();
        assert_eq!(feeds(&path), vec![Vec3::new(6.0, 5.0, -3.0)]);
        assert_eq!(p.start(), Vec3::new(14.0, 5.0, -3.0));
        let q = MeasureParams { from_positive: false, ..p };
        assert_eq!(feeds(&q.path().unwrap()), vec![Vec3::new(14.0, 5.0, -3.0)]);
        assert!(matches!(path.moves.last(), Some(Move::Rapid { to }) if (to.z - 20.0).abs() < 1e-9));
    }

    #[test]
    fn a_surface_is_probed_downward_and_a_circle_touches_four_points() {
        let z = MeasureParams { kind: MeasureKind::EdgeZ, position: [1.0, 2.0, 0.0], travel: 3.0, clearance: 10.0, ..MeasureParams::default() };
        assert_eq!(feeds(&z.path().unwrap()), vec![Vec3::new(1.0, 2.0, -3.0)]);
        let bore = MeasureParams { kind: MeasureKind::Circle, position: [0.0, 0.0, -5.0], diameter: 10.0, travel: 2.0, ..MeasureParams::default() };
        let out = feeds(&bore.path().unwrap());
        assert_eq!(out.len(), 4);
        assert!(out.iter().all(|p| ((p.x * p.x + p.y * p.y).sqrt() - 7.0).abs() < 1e-9));
        let boss = MeasureParams { inside: false, ..bore };
        let inner = feeds(&boss.path().unwrap());
        assert_eq!(inner.len(), 4);
        assert!(inner.iter().all(|p| ((p.x * p.x + p.y * p.y).sqrt() - 3.0).abs() < 1e-9));
    }

    #[test]
    fn nonsense_is_refused() {
        let ok = MeasureParams::default();
        assert!(ok.validate().is_ok());
        assert!(MeasureParams { feed: 0.0, ..ok }.validate().is_err());
        assert!(MeasureParams { travel: 0.0, ..ok }.validate().is_err());
        assert!(MeasureParams { clearance: -1.0, ..ok }.validate().is_err());
        assert!(MeasureParams { kind: MeasureKind::Circle, ..ok }.validate().is_err());
        assert!(MeasureParams { target: MeasureTarget::Origin { offset: 7 }, ..ok }.validate().is_err());
        let boss = MeasureParams { kind: MeasureKind::Circle, diameter: 6.0, inside: false, travel: 3.0, ..ok };
        assert!(boss.validate().is_err());
    }
}
