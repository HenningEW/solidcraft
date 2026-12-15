//! Cutting tools.

use serde::{Deserialize, Serialize};

use crate::{Result, invalid};

/// Largest tool number a post processor is asked to write.
pub const MAX_TOOL_NUMBER: u32 = 9999;
/// Largest tool diameter (mm).
pub const MAX_TOOL_DIAMETER: f64 = 1000.0;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ToolKind {
    FlatEndmill,
    BallEndmill,
    /// A flat end mill with rounded corners (`Tool::corner_radius`).
    BullEndmill,
    /// A cone-shaped mill that breaks edges (`Tool::tip_angle`, `Tool::tip_diameter`).
    ChamferMill,
    /// A large-diameter mill for facing.
    FaceMill,
    Drill,
    /// A short stiff drill that makes the centre mark for a drill (`Tool::tip_angle`).
    SpotDrill,
    /// Cuts a thread (`Tool::pitch`).
    Tap,
}

impl ToolKind {
    pub fn label(self) -> &'static str {
        match self {
            ToolKind::FlatEndmill => "flat end mill",
            ToolKind::BallEndmill => "ball end mill",
            ToolKind::BullEndmill => "bull nose end mill",
            ToolKind::ChamferMill => "chamfer mill",
            ToolKind::FaceMill => "face mill",
            ToolKind::Drill => "drill",
            ToolKind::SpotDrill => "spot drill",
            ToolKind::Tap => "tap",
        }
    }

    /// The tool cuts with its side at its nominal diameter, so a 2D milling operation can plan
    /// with it. A ball or bull nose mill is planned by its diameter.
    pub fn mills_sideways(self) -> bool {
        matches!(self, ToolKind::FlatEndmill | ToolKind::BallEndmill | ToolKind::BullEndmill | ToolKind::FaceMill)
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Tool {
    /// The pocket the machine holds it in (`T` word).
    pub number: u32,
    pub kind: ToolKind,
    /// Cutting diameter (mm).
    pub diameter: f64,
    /// Length of the cutting edges (mm).
    pub flute_length: f64,
    #[serde(default)]
    pub description: String,
    /// Number of cutting edges.
    #[serde(default = "two")]
    pub flutes: u32,
    /// The cutting data operations start from: spindle speed (rev/min) and feeds (mm/min).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spindle_rpm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feed: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plunge_feed: Option<f64>,
    /// The depth per pass and the distance between passes operations start from (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stepdown: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stepover: Option<f64>,
    /// Cutting speed at the edge (m/min) and the feed per tooth (mm): with the diameter and the
    /// flutes they give the spindle speed and the feed (see [`crate::cutting`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cutting_speed: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feed_per_tooth: Option<f64>,
    /// Whether operations start with coolant on.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub coolant: Option<bool>,
    /// Overall length from the holder (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub overall_length: Option<f64>,
    /// Shank diameter (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shank_diameter: Option<f64>,
    /// Corner radius of a bull nose mill (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corner_radius: Option<f64>,
    /// Full angle at the tip of a chamfer mill, spot drill or drill (degrees).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_angle: Option<f64>,
    /// Diameter of the flat at the tip of a chamfer mill (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_diameter: Option<f64>,
    /// Thread pitch of a tap (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pitch: Option<f64>,
}

fn two() -> u32 {
    2
}

impl Tool {
    pub fn new(number: u32, kind: ToolKind, diameter: f64, flute_length: f64) -> Tool {
        Tool {
            number,
            kind,
            diameter,
            flute_length,
            description: String::new(),
            flutes: 2,
            spindle_rpm: None,
            feed: None,
            plunge_feed: None,
            stepdown: None,
            stepover: None,
            cutting_speed: None,
            feed_per_tooth: None,
            coolant: None,
            overall_length: None,
            shank_diameter: None,
            corner_radius: None,
            tip_angle: None,
            tip_diameter: None,
            pitch: None,
        }
    }
    pub fn radius(&self) -> f64 {
        self.diameter * 0.5
    }
    pub fn validate(&self) -> Result<()> {
        if self.number > MAX_TOOL_NUMBER {
            return invalid(format!("tool number {} is above {MAX_TOOL_NUMBER}", self.number));
        }
        if !(self.diameter > 0.0) || !(self.diameter <= MAX_TOOL_DIAMETER) {
            return invalid("the tool diameter must be above 0 and at most 1000 mm");
        }
        if !(self.flute_length > 0.0) || !self.flute_length.is_finite() {
            return invalid("the tool's flute length must be above 0");
        }
        if !(1..=100).contains(&self.flutes) {
            return invalid("a tool has 1 to 100 flutes");
        }
        if [self.spindle_rpm, self.feed, self.plunge_feed, self.stepdown, self.stepover].iter().flatten().any(|v| !(*v > 0.0) || !(*v <= 1.0e6)) {
            return invalid("a tool's spindle speed, feeds, stepdown and stepover must be above 0");
        }
        if [self.cutting_speed, self.feed_per_tooth, self.overall_length, self.shank_diameter, self.pitch].iter().flatten().any(|v| !(*v > 0.0) || !(*v <= 1.0e6)) {
            return invalid("a tool's cutting speed, feed per tooth, lengths, shank diameter and pitch must be above 0");
        }
        if self.overall_length.is_some_and(|l| l < self.flute_length) {
            return invalid("a tool's overall length cannot be shorter than its flutes");
        }
        if self.corner_radius.is_some_and(|r| !(r >= 0.0) || r > self.radius()) {
            return invalid("a tool's corner radius is between 0 and half its diameter");
        }
        if self.tip_angle.is_some_and(|a| !(a > 0.0) || !(a < 180.0)) {
            return invalid("a tool's tip angle is between 0 and 180 degrees");
        }
        if self.tip_diameter.is_some_and(|d| !(d >= 0.0) || d >= self.diameter) {
            return invalid("a tool's tip diameter is between 0 and its diameter");
        }
        Ok(())
    }
}
