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
    /// Mills a thread on a helix, with one tooth or several (`Tool::thread_teeth`, `Tool::pitch`).
    ThreadMill,
    /// A turning tool for roughing and finishing, outside or inside as its holder says
    /// (`Tool::turning`).
    TurningTool,
    /// A turning tool that cuts grooves (`TurningData::groove_width`).
    GroovingTool,
    /// A turning tool that cuts the part off.
    PartingTool,
    /// A turning tool that cuts a thread (`Tool::pitch`, `TurningData::thread_profile`).
    ThreadTurningTool,
    /// A touch probe with a ball stylus: it measures, it never cuts. `Tool::diameter` is the ball's
    /// diameter, `Tool::flute_length` the stylus length from the ball's tip, `Tool::shank_diameter`
    /// the stylus shaft (not stored: drawn 1 mm thinner than the ball). Its calibration is kept in `offset_x` (the ball's radius against its
    /// nominal one) and `offset_z` (the length against the nominal one).
    Probe,
}

impl ToolKind {
    /// A tool for the lathe's turret that cuts with an insert (the drills and spot drills a lathe
    /// holds in its spindle line are the ordinary kinds).
    pub fn turns(self) -> bool {
        matches!(self, ToolKind::TurningTool | ToolKind::GroovingTool | ToolKind::PartingTool | ToolKind::ThreadTurningTool)
    }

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
            ToolKind::ThreadMill => "thread mill",
            ToolKind::TurningTool => "turning tool",
            ToolKind::GroovingTool => "grooving tool",
            ToolKind::PartingTool => "parting tool",
            ToolKind::ThreadTurningTool => "thread turning tool",
            ToolKind::Probe => "touch probe",
        }
    }

    /// The tool cuts with its side at its nominal diameter, so a 2D milling operation can plan
    /// with it. A ball or bull nose mill is planned by its diameter.
    pub fn mills_sideways(self) -> bool {
        matches!(self, ToolKind::FlatEndmill | ToolKind::BallEndmill | ToolKind::BullEndmill | ToolKind::FaceMill)
    }
}

/// Most cutting data presets one tool has.
pub const MAX_PRESETS: usize = 64;

/// The cutting data of a tool for one material, as its catalogue gives it. The tool's own cutting
/// data is what counts where no preset fits.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CuttingPreset {
    pub name: String,
    /// The key of the material in the material library it is for.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    /// The maker's values for trochoidal milling: taken as they are there, and only there.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub trochoidal: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cutting_speed: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub feed_per_tooth: Option<f64>,
    /// The thickest chip the edge may cut (mm): the maker's feed per tooth for a full slot, or from
    /// a width of half the diameter on.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hmax: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub spindle_rpm: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub feed: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub plunge_feed: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stepdown: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stepover: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub coolant: Option<crate::coolant::Coolant>,
    /// For going down into full material, where only the end cuts: cutting speed (m/min), feed per
    /// tooth (mm) and the steepest way down (degrees). Without them roughing works them out.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub entry_speed: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub entry_feed_per_tooth: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub entry_angle: Option<f64>,
}

impl CuttingPreset {
    fn validate(&self) -> Result<()> {
        if self.name.trim().is_empty() || self.name.chars().count() > 128 {
            return invalid("a tool's cutting data preset needs a name of at most 128 characters");
        }
        if self.material.as_deref().is_some_and(|m| !crate::valid_material_id(m)) {
            return invalid("a cutting data preset names its material by the key in the material library");
        }
        let values = [
            self.cutting_speed,
            self.feed_per_tooth,
            self.hmax,
            self.spindle_rpm,
            self.feed,
            self.plunge_feed,
            self.stepdown,
            self.stepover,
            self.entry_speed,
            self.entry_feed_per_tooth,
        ];
        if self.entry_angle.is_some_and(|a| !(0.1..=60.0).contains(&a)) {
            return invalid("the steepest way down is 0.1 to 60 degrees");
        }
        if values.iter().flatten().any(|v| !(*v > 0.0) || !(*v <= 1.0e6)) {
            return invalid("the values of a cutting data preset must be above 0");
        }
        Ok(())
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
    /// The thickest chip the edge may cut (mm), see [`CuttingPreset::hmax`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hmax: Option<f64>,
    /// The coolant operations start with: `true` (the plain water, or the first kind the machine has), a kind, or `false`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub coolant: Option<crate::coolant::Coolant>,
    /// For going down into full material (see [`CuttingPreset::entry_speed`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub entry_speed: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub entry_feed_per_tooth: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub entry_angle: Option<f64>,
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
    /// Thread pitch of a tap, or of the teeth of a thread mill with several (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pitch: Option<f64>,
    /// Teeth of a thread mill one above the other (1: single point). Thread milling refuses a
    /// thread mill without it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thread_teeth: Option<u32>,
    /// Diameter of the neck above the teeth of a thread mill (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub neck_diameter: Option<f64>,
    /// How far the tool reaches from its tip to its shank (mm). Unset: its flute length.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub neck_length: Option<f64>,
    /// What the cutter is made of; absent: solid carbide.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_material: Option<crate::stiffness::ToolMaterial>,
    /// How far the cutter reaches out of its holder (mm); absent: its flute length.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub overhang: Option<f64>,
    /// Cutting data for single materials, besides the general data above.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub presets: Vec<CuttingPreset>,
    /// What a turning tool has: insert, holder, turret place, offsets. For such a tool the
    /// `diameter` is the size of its shank (or its cutting edge) and the `flute_length` its cutting
    /// edge, only to stand where a milling tool has its size. Absent for every other tool.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub turning: Option<crate::turning::TurningData>,
    /// Where the tool sits on a lathe: the turret (1 and up) and the station in it. Any kind of
    /// tool can have a place (a drill in the spindle line, a driven mill).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub turret: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub station: Option<u32>,
    /// The tool's turret station drives it (a live tool on a lathe: a mill or a drill that turns while the workpiece stands or is turned
    /// by the C axis). Its spindle speed is `spindle_rpm`. Only for tools that do not turn.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub driven: bool,
    /// The measured offsets of the tool against the reference (mm): X as the machine counts it
    /// (diameter or radius, as its control does), and Z.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub offset_x: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub offset_z: Option<f64>,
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
            thread_teeth: None,
            neck_diameter: None,
            neck_length: None,
            tool_material: None,
            overhang: None,
            hmax: None,
            entry_speed: None,
            entry_feed_per_tooth: None,
            entry_angle: None,
            presets: Vec::new(),
            turning: None,
            turret: None,
            station: None,
            driven: false,
            offset_x: None,
            offset_z: None,
        }
    }

    /// The preset for the material with key `material`: for trochoidal milling the maker's values for
    /// it when there are any, else (and for everything else) the ordinary ones.
    pub fn preset_for(&self, material: &str, trochoidal: bool) -> Option<usize> {
        let find = |special: bool| self.presets.iter().position(|p| p.trochoidal == special && p.material.as_deref() == Some(material));
        if trochoidal { find(true).or_else(|| find(false)) } else { find(false) }
    }
    /// The thickest chip (mm) the tool may cut in `material`: the preset's `hmax`, else the tool's,
    /// else the feed per tooth, which the makers give for a full slot. `None` where none is known.
    pub fn hmax_for(&self, material: Option<&str>, trochoidal: bool) -> Option<f64> {
        let preset = material.and_then(|m| self.preset_for(m, trochoidal)).and_then(|i| self.presets.get(i));
        preset.and_then(|p| p.hmax.or(p.feed_per_tooth)).or(self.hmax).or(self.feed_per_tooth)
    }
    /// The free length (mm) that bends: the overhang, else the neck of a thread mill, else the flutes.
    pub fn free_length(&self) -> f64 {
        self.overhang.or(self.neck_length).unwrap_or(self.flute_length)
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
        if self.driven && self.kind.turns() {
            return invalid("a turning tool cannot be a driven tool: a driven tool is a mill or a drill that turns in its station");
        }
        if [self.spindle_rpm, self.feed, self.plunge_feed, self.stepdown, self.stepover].iter().flatten().any(|v| !(*v > 0.0) || !(*v <= 1.0e6)) {
            return invalid("a tool's spindle speed, feeds, stepdown and stepover must be above 0");
        }
        if [self.cutting_speed, self.feed_per_tooth, self.hmax, self.overall_length, self.shank_diameter, self.pitch]
            .iter()
            .flatten()
            .any(|v| !(*v > 0.0) || !(*v <= 1.0e6))
        {
            return invalid("a tool's cutting speed, feed per tooth, lengths, shank diameter and pitch must be above 0");
        }
        if [self.entry_speed, self.entry_feed_per_tooth].iter().flatten().any(|v| !(*v > 0.0) || !(*v <= 1.0e6))
            || self.entry_angle.is_some_and(|a| !(0.1..=60.0).contains(&a))
        {
            return invalid("a tool's speed and feed for going down must be above 0, and the way down 0.1 to 60 degrees steep");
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
        if self.thread_teeth.is_some_and(|n| !(1..=1000).contains(&n)) {
            return invalid("a thread mill has 1 to 1000 teeth");
        }
        if self.thread_teeth.is_some_and(|n| n > 1) && self.pitch.is_none() {
            return invalid("a thread mill with several teeth needs their pitch");
        }
        if self.neck_diameter.is_some_and(|d| !(d > 0.0) || !(d < self.diameter)) {
            return invalid("a tool's neck diameter is above 0 and below its diameter");
        }
        if self.neck_length.is_some_and(|l| !(l > 0.0) || !(l <= 1.0e6)) {
            return invalid("a tool's neck length must be above 0");
        }
        if self.overhang.is_some_and(|l| !(l > 0.0) || !(l <= 1.0e6)) {
            return invalid("a tool's overhang must be above 0");
        }
        if let Some(turning) = &self.turning {
            turning.validate()?;
        }
        if self.turret.is_some_and(|n| !(1..=99).contains(&n)) || self.station.is_some_and(|n| !(1..=99).contains(&n)) {
            return invalid("a tool's turret and station are 1 to 99");
        }
        if [self.offset_x, self.offset_z].iter().flatten().any(|v| !v.is_finite() || v.abs() > 1.0e4) {
            return invalid("a tool's X and Z offsets are numbers within 10000 mm");
        }
        if self.presets.len() > MAX_PRESETS {
            return invalid(format!("a tool has at most {MAX_PRESETS} cutting data presets"));
        }
        for (i, preset) in self.presets.iter().enumerate() {
            preset.validate()?;
            if self.presets[..i].iter().any(|p| p.name.trim() == preset.name.trim()) {
                return invalid(format!("the tool has two cutting data presets named `{}`", preset.name.trim()));
            }
        }
        Ok(())
    }
}
