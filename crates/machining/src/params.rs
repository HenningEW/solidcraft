//! The parameters every operation shares: heights, feeds, depth passes, and the
//! per-operation settings the engine hands over. The file-format side keeps its
//! own expression-typed copies; these are the evaluated values operations run on.

use serde::{Deserialize, Serialize};

use crate::{Result, invalid};

/// Largest coordinate or height (mm).
pub(crate) const MAX_COORD: f64 = 1.0e6;

/// The Z levels of an operation (work coordinates, mm).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Heights {
    /// Where the tool travels between cuts.
    pub clearance: f64,
    /// Where rapid motion towards the material stops and feed begins.
    pub retract: f64,
    /// Top of the material to cut.
    pub top: f64,
    /// Final depth.
    pub bottom: f64,
}

impl Heights {
    pub fn validate(&self) -> Result<()> {
        let all = [self.clearance, self.retract, self.top, self.bottom];
        if !all.iter().all(|z| z.is_finite() && z.abs() <= MAX_COORD) {
            return invalid("the heights must be finite numbers");
        }
        if self.clearance < self.retract || self.retract < self.top || self.top < self.bottom {
            return invalid("the heights must be ordered: clearance ≥ retract ≥ top ≥ bottom");
        }
        Ok(())
    }
}

/// Feed rates (mm/min).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Feeds {
    pub cut: f64,
    pub plunge: f64,
}

impl Feeds {
    pub fn validate(&self) -> Result<()> {
        if [self.cut, self.plunge].iter().all(|f| *f > 0.0 && *f <= 1.0e6) { Ok(()) } else { invalid("the feed rates must be above 0") }
    }
}

/// What every operation needs to cut.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Cut {
    pub heights: Heights,
    pub feeds: Feeds,
    /// Most material taken per depth pass (mm).
    pub stepdown: f64,
    /// How the tool gets from one cut to the next.
    #[serde(default)]
    pub link: Linking,
}

/// How the tool travels between cuts. The heights give the planes: the clearance height is for
/// moves between operations, the retract height is where a normal link between cuts rises to. The
/// default (nothing set) is the classic link: up to the retract height, across, down.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Linking {
    /// Stay down: a link that stays inside the region already cut (never across uncut material or
    /// the part) is made at the cutting level, at feed, instead of rising to the retract height.
    /// A link that is not safe falls back to a lift or the retract height.
    #[serde(default)]
    pub stay_down: bool,
    /// Lift height (mm above the current cutting level) for a link that cannot stay down but need
    /// not rise to the retract height; 0: always the retract height.
    #[serde(default)]
    pub lift: f64,
    /// The sideways move of a lifted link is a feed move; otherwise a rapid.
    #[serde(default)]
    pub lift_feed: bool,
}

impl Linking {
    pub(crate) fn active(&self) -> bool {
        self.stay_down || self.lift > 0.0
    }
}

impl Cut {
    pub(crate) fn validate(&self) -> Result<()> {
        self.heights.validate()?;
        self.feeds.validate()?;
        if !(self.stepdown > 0.0) || !self.stepdown.is_finite() {
            return invalid("the stepdown must be above 0");
        }
        if !self.link.lift.is_finite() || !(0.0..=MAX_COORD).contains(&self.link.lift) {
            return invalid("the lift height must be 0 or more");
        }
        Ok(())
    }

    /// Depth passes from the top down to the bottom, evenly spaced and at most a stepdown apart.
    pub(crate) fn levels(&self) -> Result<Vec<f64>> {
        let (top, bottom) = (self.heights.top, self.heights.bottom);
        let n = ((top - bottom) / self.stepdown - 1e-9).ceil().max(1.0);
        const MAX_LEVELS: usize = 10_000;
        if !(n <= MAX_LEVELS as f64) {
            return Err(crate::CamError::TooLarge(format!("more than {MAX_LEVELS} depth passes")));
        }
        let n = n as usize;
        Ok((1..=n).map(|k| if k == n { bottom } else { top - (top - bottom) * k as f64 / n as f64 }).collect())
    }
}

/// Which side of a profile the tool runs on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Side {
    /// Around the regions: the regions are the part that stays.
    Outside,
    /// Inside the regions' boundary: the regions are the opening.
    Inside,
    /// Tool centre on the boundary.
    On,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ContourParams {
    pub side: Side,
    /// Climb milling (with a clockwise spindle the wall is on the right of the tool's travel);
    /// otherwise conventional.
    pub climb: bool,
    /// Material left on the wall (mm).
    pub stock_to_leave: f64,
    /// Material left on the floor (mm, along the tool axis): the final depth is the bottom plus this.
    pub stock_to_leave_axial: f64,
    /// Chord error allowed on spline boundaries (mm).
    pub tolerance: f64,
    /// Steepest descent into each depth pass, along the profile (radians); 0 plunges straight down.
    pub ramp_angle: f64,
    /// Lead-in and lead-out, and who compensates for the tool radius.
    pub options: ContourOptions,
}

/// The shape of an approach or departure move.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LeadKind {
    /// No lead: the tool plunges onto the wall (the old behaviour).
    #[default]
    None,
    /// A straight line tangent to the contour.
    Linear,
    /// A quarter circle tangent to the contour, with a straight perpendicular run before it
    /// when `extension` is above 0.
    Arc,
}

/// One lead move at the cutting depth, in the plane, on the side the tool is on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Lead {
    pub kind: LeadKind,
    /// The arc's radius or the line's length (mm).
    pub size: f64,
    /// A straight run of this length (mm) ahead of an arc, square to the contour.
    pub extension: f64,
}

/// Who offsets the contour by the tool radius.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Compensation {
    /// SolidCraft: the program holds the path of the tool centre.
    #[default]
    Tool,
    /// The controller (G41/G42 with the tool's D number): the program holds the part contour
    /// (offset by the stock to leave only) and the compensation is on during the lead-in and off
    /// during the lead-out.
    Control,
}

/// Which side of a picked edge chain the tool runs on, looking along the chain.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PathSide {
    #[default]
    Left,
    Right,
    /// The tool centre on the chain.
    On,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ContourOptions {
    pub lead_in: Lead,
    pub lead_out: Lead,
    /// How far a closed contour runs on past its start point before the lead-out (mm).
    pub overlap: f64,
    pub compensation: Compensation,
    /// The tool's side of an edge chain (the closed-region sides do not apply to it).
    pub path_side: PathSide,
    /// Passes beside the contour, and spring passes.
    #[serde(default)]
    pub side_passes: SidePasses,
}

/// Parallel passes beside a contour, from the outside to the last one on it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SidePasses {
    /// How many passes; 0 or 1: only the one on the contour.
    pub count: u32,
    /// From one pass to the next (mm).
    pub step: f64,
    /// What the last pass takes (mm); 0: a full step.
    pub finish: f64,
    /// Go from one closed pass into the next at depth instead of approaching each anew.
    pub connect: bool,
    /// How often the pass on the contour is run again without a further step.
    pub spring: u32,
    /// The feed of those runs (mm/min); none: the cutting feed.
    pub spring_feed: Option<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PocketParams {
    /// Distance between passes (mm), at most the tool diameter.
    pub stepover: f64,
    pub climb: bool,
    /// Material left on the walls (mm).
    pub stock_to_leave: f64,
    /// Material left on the floor (mm, along the tool axis).
    pub stock_to_leave_axial: f64,
    /// Chord error allowed on spline boundaries (mm).
    pub tolerance: f64,
    /// Steepest descent into uncut material, along the first pass (radians); 0 plunges straight down.
    pub ramp_angle: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct AdaptiveParams {
    /// Radial engagement per pass (mm), at most the tool diameter.
    pub stepover: f64,
    pub climb: bool,
    /// Material left on the walls (mm).
    pub stock_to_leave: f64,
    /// Material left on the floor (mm, along the tool axis).
    pub stock_to_leave_axial: f64,
    /// Chord error of the boundary polygons handed to the engine (mm).
    pub tolerance: f64,
}

/// How a face milling operation covers its region.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FaceStrategy {
    /// Parallel passes, alternating direction, linked in the air beyond the region.
    Zigzag,
    /// Parallel passes all in one direction: retract, rapid back, plunge outside the region.
    OneWay,
    /// Rings from the grown outline inwards.
    Spiral,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct FaceParams {
    pub strategy: FaceStrategy,
    /// Distance between passes (mm), at most the tool diameter.
    pub stepover: f64,
    /// Direction of the passes in the XY plane of the setup (radians from +X).
    pub angle: f64,
    /// How far the tool centre passes beyond the region's boundary (mm); half the tool diameter
    /// takes the whole tool out of the material at the ends.
    pub overrun: f64,
    /// Material left on the floor (mm, along the tool axis).
    pub stock_to_leave: f64,
    /// Depth of the last pass (mm); `None` or 0: the last pass is a stepdown pass like the others.
    pub finish_stepdown: Option<f64>,
    /// Climb milling decides the direction of one-way passes and of the spiral, and of the first
    /// zigzag pass.
    pub climb: bool,
    /// Chord error allowed on curved outlines (mm).
    pub tolerance: f64,
}

pub(crate) fn check_ramp(angle: f64) -> Result<()> {
    if (0.0..=1.5).contains(&angle) { Ok(()) } else { invalid("the ramp angle must be between 0 and 85 degrees") }
}

/// A chord error the offsetting stack can work with: the polygon ops
/// sample boundaries at this accuracy, so anything finer than a
/// nanometre explodes their vertex counts and anything coarser than a
/// millimetre, negative, or non-finite is hostile.
pub(crate) fn check_tolerance(tolerance: f64) -> Result<()> {
    if tolerance.is_finite() && (1.0e-6..=1.0).contains(&tolerance) { Ok(()) } else { invalid("the tolerance must be between 1 micron and 1 mm") }
}

pub(crate) fn check_leave(leave: f64) -> Result<()> {
    if leave.is_finite() && (0.0..=MAX_COORD).contains(&leave) { Ok(()) } else { invalid("the stock to leave must be 0 or more") }
}

/// `cut` with the floor raised by the axial stock to leave; an error when nothing is left to cut.
pub(crate) fn raise_floor(cut: &Cut, axial: f64) -> Result<Cut> {
    check_leave(axial)?;
    if axial <= 0.0 {
        return Ok(*cut);
    }
    let mut out = *cut;
    out.heights.bottom += axial;
    if out.heights.bottom >= out.heights.top - 1e-9 {
        return invalid("there is nothing to cut: the stock to leave on the floor reaches the top");
    }
    Ok(out)
}

/// A milling operation needs a tool that cuts with its side at its diameter: a drill only cuts at
/// its point, and a chamfer mill's cutting diameter changes with the depth.
pub(crate) fn mills(tool: &crate::tool::Tool) -> Result<()> {
    use crate::tool::ToolKind;
    match tool.kind {
        kind if kind.mills_sideways() => Ok(()),
        ToolKind::Probe => invalid("a touch probe cannot mill: it measures only"),
        ToolKind::ChamferMill => invalid("a chamfer mill cannot do a 2D milling operation: its cutting diameter changes with the depth"),
        kind => invalid(format!("a {} cannot mill: it cuts only at its point", kind.label())),
    }
}

/// How deep a drilling operation goes in each hole.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum DepthMode {
    /// The tool tip reaches the bottom of the hole.
    Bottom,
    /// The full diameter reaches the bottom of the hole: the tip's cone goes deeper.
    FullDiameter,
    /// As `FullDiameter`, and in a through hole `breakthrough` mm further (mm).
    Through { breakthrough: f64 },
    /// A fixed depth below the top of each hole (mm), whatever the hole's depth.
    Depth { depth: f64 },
}

/// One hole to drill, in work coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DrillHole {
    pub x: f64,
    pub y: f64,
    /// Z of the hole's opening.
    pub top: f64,
    /// Z of the hole's floor (blind) or of the far side (through).
    pub bottom: f64,
    pub through: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DrillParams {
    pub cycle: crate::cycle::CycleKind,
    pub depth: DepthMode,
    /// Depth of one peck (mm) for the peck and chip-break cycles.
    pub peck: f64,
    /// How far a chip-break cycle lifts the tool (mm).
    pub chip_retract: f64,
    /// Dwell at the bottom (s) for the dwell cycle (and tapping, when above 0).
    pub dwell: f64,
    /// Spindle speed (rev/min); tapping feeds the pitch times this.
    pub rpm: f64,
    /// Visit the holes nearest first, from the setup's zero; otherwise in the given order.
    pub order: bool,
    /// Return to the R plane between holes instead of the clearance level.
    pub return_to_r: bool,
    /// Write every hole as single blocks (plain moves, a tap with its spindle reversal) instead of
    /// a canned cycle, whatever the post can do.
    #[serde(default)]
    pub expanded: bool,
}

/// Breaking an edge with a chamfer mill.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ChamferParams {
    /// Width of the chamfer on the face, across the edge (mm).
    pub width: f64,
    /// How far the tip of the tool goes below the chamfer's lower edge (mm, along the axis).
    pub tip_offset: f64,
    /// `Outside`: the regions are the part (the tool runs round them); `Inside`: the regions are
    /// openings (the tool runs inside).
    pub side: Side,
    pub climb: bool,
    /// Chord error allowed on spline boundaries (mm).
    pub tolerance: f64,
}
