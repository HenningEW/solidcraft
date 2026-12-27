//! A tilted work plane for a milling operation (3+2): which rotary angles the machine sets before the
//! operation, given as angles or as a face of the part whose outward normal the tool is to follow.
//! The planner works the operation in the tilted plane (see `solidcraft_machining::kinematics` for the
//! conventions); a setup can carry a default that its operations inherit.

use serde::{Deserialize, Serialize};

use crate::machining::CamFaceRef;
use crate::{DocError, Expr, Result};

/// Where the angles come from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamOrientationSource {
    /// Typed angles, one per axis of the machine (an axis left out stays at 0).
    #[default]
    Angles,
    /// The outward normal of a planar face of the part is the tool axis; the angles follow from the machine's axes.
    Face,
    /// No tilt for this operation, whatever the setup's default says.
    Untilted,
}

/// The angle of one rotary axis.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamAxisAngle {
    /// `A`, `B` or `C`.
    pub axis: String,
    /// Degrees (an expression, e.g. `90 deg` or `angle`).
    pub angle: Expr,
}

/// How the operation's path is written: as X, Y, Z with the rotary axes (cartesian), or as a radial axis and a
/// rotary axis (polar, X/C interpolation). Only a machine that can do polar output may ask for it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamOutput {
    #[default]
    Cartesian,
    Polar,
}

impl CamOutput {
    fn is_cartesian(&self) -> bool {
        *self == CamOutput::Cartesian
    }
}

/// How the tool stands to a turned workpiece, for a machine whose tool stations drive their tool (a lathe): along the
/// turning axis (the end face is worked) or along a radius (the surface is worked at the C angle). A mill ignores it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamApproach {
    #[default]
    Axial,
    Radial,
}

impl CamApproach {
    fn is_axial(&self) -> bool {
        *self == CamApproach::Axial
    }

    pub fn key(self) -> &'static str {
        match self {
            CamApproach::Axial => "axial",
            CamApproach::Radial => "radial",
        }
    }
}

/// A tilted work plane. Absent in an operation: the setup's default (if it has one) applies.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CamOrientation {
    #[serde(default)]
    pub source: CamOrientationSource,
    /// The typed angles (with [`CamOrientationSource::Angles`]).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub angles: Vec<CamAxisAngle>,
    /// The face (with [`CamOrientationSource::Face`]): its normal is looked up again whenever the operation is planned.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub face: Option<CamFaceRef>,
    /// Which of the (up to two) ways a machine with two rotary axes reaches the face's normal: 0 (the first, the one
    /// inside the travel with the smaller angles) or 1.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub solution: u8,
    /// The point the plane is turned about, in the setup's coordinates (X, Y, Z in mm): where the rotary axes lie.
    /// Absent: the work zero.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pivot: Option<[Expr; 3]>,
    /// Cartesian (default) or polar output; kept with an upright operation too.
    #[serde(default, skip_serializing_if = "CamOutput::is_cartesian")]
    pub output: CamOutput,
    /// Axial (default) or radial: where a tool of a lathe with driven tools works (see [`CamApproach`]).
    #[serde(default, skip_serializing_if = "CamApproach::is_axial")]
    pub approach: CamApproach,
}

fn is_zero(v: &u8) -> bool {
    *v == 0
}

impl CamOrientation {
    /// An explicit "no tilt".
    pub fn untilted() -> CamOrientation {
        CamOrientation { source: CamOrientationSource::Untilted, ..CamOrientation::default() }
    }

    pub fn validate(&self) -> Result<()> {
        if self.solution > 1 {
            return Err(DocError::Invalid("the rotary solution is 0 or 1".into()));
        }
        if self.angles.len() > 6 {
            return Err(DocError::Invalid("a tilted plane has at most 6 rotary angles".into()));
        }
        for (i, a) in self.angles.iter().enumerate() {
            // One capital letter of the machine's own naming; the machine decides which exist.
            if a.axis.len() != 1 || !a.axis.chars().all(|c| c.is_ascii_uppercase()) {
                return Err(DocError::Invalid(format!("`{}` cannot be a rotary axis: one capital letter", a.axis)));
            }
            if self.angles[..i].iter().any(|o| o.axis == a.axis) {
                return Err(DocError::Invalid(format!("rotary axis {} is given twice", a.axis)));
            }
            check(&a.angle, "angle")?;
        }
        match self.source {
            CamOrientationSource::Face if self.face.is_none() => return Err(DocError::Invalid("a tilt from a face needs the face".into())),
            CamOrientationSource::Face | CamOrientationSource::Angles | CamOrientationSource::Untilted => {}
        }
        if let Some(p) = &self.pivot {
            for e in p {
                check(e, "pivot")?;
            }
        }
        Ok(())
    }
}

fn check(e: &Expr, label: &str) -> Result<()> {
    let s = e.as_str().trim();
    if s.is_empty() || s.len() > 4096 {
        return Err(DocError::Invalid(format!("{label} must be a non-empty expression")));
    }
    Ok(())
}
