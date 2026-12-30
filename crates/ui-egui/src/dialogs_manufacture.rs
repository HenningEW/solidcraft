//! The window of a milling, drilling or chamfering operation (Roughing, Face, Contour, Pocket, Adaptive,
//! Drill, Tap, Chamfer, Thread Milling) in the Manufacture workspace.
//! Every operation's window reads the same way, left to right over its tabs and top to bottom on
//! each tab: 1. Tool and cutting data, 2. Geometry (the faces to machine), 3. Heights, 4. Steps (depths, widths, stock), 5. Options,
//! (the operation's own cycle or strategy). OK runs the matching `machining.op.*` command; a
//! tool taken from the tool library is copied into the design first (`machining.tool.define`), so
//! the design keeps its own tool. Opened on an operation already in the setup, OK replaces it.

use crate::SolveApp;
use crate::cutting_fields::CuttingFields;
use crate::dialogs::tool_body::ToolBody;
use crate::dialogs::{Dialog, Kind, shown_expr};
use crate::dialogs_manufacture_heights as levels;
use crate::dialogs_manufacture_orient::{self as orient, OrientUi};
use crate::dialogs_manufacture_rough::{self as roughing, RoughUi};
use crate::dialogs_manufacture_thread::{self as threading, ThreadUi};
use crate::selection::{EDGES, FACES, PLANAR_FACES, PROFILES, SKETCH_LINES, SelInput};
use crate::tool_form::{Control, Field};
use serde_json::{Value, json};
use solidcraft_engine::Sel;
use solidcraft_engine::doc::expr::Kind as ValueKind;
use solidcraft_engine::doc::machining::{CamDepthMode, CamDrillCycle, CamGeometry, CamOperation, CamSide};
use solidcraft_machining::{Coolant, Coolants, Cutting};

/// The tabs, left to right, by their stable names.
/// The tabs' symbols, in the same order; the words stay the hover text.
pub(crate) const TAB_ICONS: [&str; 6] = ["cam_tab_tool", "cam_tab_contours", "cam_tab_heights", "cam_tab_cutting", "cam_tab_options", "cam_tab_axes"];
pub(crate) const TAB_TARGETS: [&str; 6] = [
    "manufacture:tab:tool",
    "manufacture:tab:geometry",
    "manufacture:tab:heights",
    "manufacture:tab:steps",
    "manufacture:tab:options",
    "manufacture:tab:orientation",
];
const TOOL: usize = 0;
pub(crate) const GEOMETRY: usize = 1;
const HEIGHTS: usize = 2;
const STEPS: usize = 3;
/// The sixth tab, there only for a machine with rotary axes.
const ORIENT: usize = 5;

const FACES_LABEL: &str = "manufacture.faces";

/// Which operation the window makes.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum OpKind {
    Rough,
    Face,
    Contour,
    Pocket,
    Adaptive,
    Drill,
    Tap,
    Chamfer,
    Thread,
}

impl OpKind {
    fn command(self) -> &'static str {
        match self {
            OpKind::Rough => "machining.op.rough",
            OpKind::Face => "machining.op.face",
            OpKind::Contour => "machining.op.contour",
            OpKind::Pocket => "machining.op.pocket",
            OpKind::Adaptive => "machining.op.adaptive",
            OpKind::Drill => "machining.op.drill",
            OpKind::Tap => "machining.op.tap",
            OpKind::Chamfer => "machining.op.chamfer",
            OpKind::Thread => "machining.op.thread",
        }
    }

    pub(crate) fn command_id(self) -> &'static str {
        match self {
            OpKind::Rough => "ui.manufacture.op.rough",
            OpKind::Face => "ui.manufacture.op.face",
            OpKind::Contour => "ui.manufacture.op.contour",
            OpKind::Pocket => "ui.manufacture.op.pocket",
            OpKind::Adaptive => "ui.manufacture.op.adaptive",
            OpKind::Drill => "ui.manufacture.op.drill",
            OpKind::Tap => "ui.manufacture.op.tap",
            OpKind::Chamfer => "ui.manufacture.op.chamfer",
            OpKind::Thread => "ui.manufacture.op.thread",
        }
    }

    fn title(self) -> &'static str {
        match self {
            OpKind::Rough => "cmd.ui_manufacture_op_rough",
            OpKind::Face => "cmd.ui_manufacture_op_face",
            OpKind::Contour => "cmd.ui_manufacture_op_contour",
            OpKind::Pocket => "cmd.ui_manufacture_op_pocket",
            OpKind::Adaptive => "cmd.ui_manufacture_op_adaptive",
            OpKind::Drill => "cmd.ui_manufacture_op_drill",
            OpKind::Tap => "cmd.ui_manufacture_op_tap",
            OpKind::Chamfer => "cmd.ui_manufacture_op_chamfer",
            OpKind::Thread => "cmd.ui_manufacture_op_thread",
        }
    }

    fn label(self) -> &'static str {
        match self {
            OpKind::Rough => "manufacture.rough",
            OpKind::Face => "manufacture.face",
            OpKind::Contour => "manufacture.contour",
            OpKind::Pocket => "manufacture.pocket",
            OpKind::Adaptive => "manufacture.adaptive",
            OpKind::Drill => "manufacture.op_drill",
            OpKind::Tap => "manufacture.op_tap",
            OpKind::Chamfer => "manufacture.op_chamfer",
            OpKind::Thread => "manufacture.op_thread",
        }
    }

    fn of_button(id: &str) -> Option<OpKind> {
        [OpKind::Rough, OpKind::Face, OpKind::Contour, OpKind::Pocket, OpKind::Adaptive, OpKind::Drill, OpKind::Tap, OpKind::Chamfer, OpKind::Thread]
            .into_iter()
            .find(|kind| kind.command_id() == id)
    }

    fn takes_stepover(self) -> bool {
        matches!(self, OpKind::Face | OpKind::Pocket | OpKind::Adaptive)
    }

    /// A drilling or tapping window: its geometry is holes.
    pub(crate) fn drills(self) -> bool {
        matches!(self, OpKind::Drill | OpKind::Tap)
    }

    /// Heights as for holes: clearance and retract only, the retract counted from each hole's or
    /// boss's own top, which the model gives.
    pub(crate) fn opening_heights(self) -> bool {
        self.drills() || self == OpKind::Thread
    }

    /// The feed can follow the cut: not for roughing (it works its feeds out itself), drilling and threads.
    fn takes_auto_feed(self) -> bool {
        matches!(self, OpKind::Face | OpKind::Contour | OpKind::Pocket | OpKind::Adaptive)
    }

    /// The operations that can follow picked edges: a contour along them, the others (pocket,
    /// adaptive clearing, roughing) the closed outline they make together.
    pub(crate) fn takes_edges(self) -> bool {
        matches!(self, OpKind::Contour | OpKind::Pocket | OpKind::Adaptive | OpKind::Rough)
    }

    fn takes_ramp(self) -> bool {
        matches!(self, OpKind::Contour | OpKind::Pocket)
    }
}

/// A tool the window offers: one in the design, or one in the tool library.
#[derive(Clone, Debug)]
pub struct ToolChoice {
    /// The tool as `machining.tool.define` takes it.
    pub tool: Value,
    pub library: bool,
    /// A library tool whose number the design holds for another tool: using it replaces that one.
    pub replaces: bool,
}

impl ToolChoice {
    pub(crate) fn number(&self) -> u64 {
        self.tool["number"].as_u64().unwrap_or_default()
    }

    fn real(&self, key: &str) -> Option<f64> {
        self.tool[key].as_f64()
    }
}

#[derive(Clone, Debug)]
pub struct Operation {
    pub kind: OpKind,
    pub tab: usize,
    pub setup: String,
    pub name: String,
    /// The operation in the setup this window replaces.
    pub editing: bool,
    pub tools: Vec<ToolChoice>,
    pub chosen: usize,
    /// Which cutting data of the tool the rows were filled from: 0 its general data, then its
    /// presets; one more than those: the operation's own values.
    pub preset: usize,
    /// The setup's material: id and name.
    pub material: Option<(String, String)>,
    /// Cutting speed, feed per tooth, spindle speed and feed rate: the empty ones fill themselves.
    pub(crate) cut: CuttingFields,
    pub plunge_feed: String,
    pub coolant: Coolant,
    /// An index into outside, inside, on.
    pub side: usize,
    pub clearance: String,
    pub retract: String,
    pub top: String,
    pub bottom: String,
    /// What the heights are measured from, and what they come to.
    pub(crate) heights: levels::HeightsUi,
    pub stepdown: String,
    pub stepover: String,
    pub conventional: bool,
    pub stock_to_leave: String,
    /// Stock to leave on the floor.
    pub stock_axial: String,
    pub ramp_angle: String,
    /// Contour: lead-in and lead-out, overlap, who compensates, the side of picked edges.
    pub leads: LeadUi,
    pub tolerance: String,
    /// Face milling: the stock top (not picked faces) is the region.
    pub from_stock: bool,
    /// Face milling: an index into zigzag, one way, spiral.
    pub strategy: usize,
    /// Face milling: the stepover in percent of the tool diameter.
    pub stepover_pct: String,
    pub angle: String,
    pub overrun: String,
    pub finish_stepdown: String,
    pub drill: DrillUi,
    pub chamfer: ChamferUi,
    pub(crate) thread: ThreadUi,
    pub(crate) rough: RoughUi,
    /// Linking: stay down in cleared ground, the lift height (empty: none) and whether a lifted
    /// link moves at feed.
    pub stay_down: bool,
    pub lift_height: String,
    pub lift_at_feed: bool,
    /// Every field is shown (detail) or only the few that matter (simple).
    pub detail: bool,
    /// Pocket and adaptive: clear around the picked outlines, inside the setup's stock.
    pub outside: bool,
    /// The feed follows the tool's hmax (and the wall's Rz).
    pub auto_feed: bool,
    /// Where the tool stands to the limit: an index into inside, center, outside.
    pub limit_tool: usize,
    /// The Orientation tab (3+2).
    pub(crate) orient: OrientUi,
}

/// A contour's side choice that lets the engine find the side from the part (the fourth: outside, inside, on, auto).
pub(crate) const SIDE_AUTO: usize = 3;

/// The limit's tool positions, by their command values.
const LIMIT_TOOLS: [&str; 3] = ["inside", "center", "outside"];

/// The index of the limit's faces among the inputs; the open edges come next, then the heights.
pub(crate) fn limit_at(inputs: &[SelInput]) -> usize {
    inputs.len().saturating_sub(levels::COUNT + 3)
}

/// The limit's two picks and the Orientation tab's face, kept before the heights' points. The limit is
/// planar faces or the profiles and curves of one sketch.
fn limit_inputs() -> Vec<SelInput> {
    vec![
        SelInput::new("manufacture.limit", PLANAR_FACES | PROFILES | SKETCH_LINES, true),
        SelInput::new("manufacture.limit_open", EDGES, true),
        orient::input(),
    ]
}

/// What a contour window holds for approach and departure.
#[derive(Clone, Debug)]
pub struct LeadUi {
    /// Indices into [`LEAD_KINDS`]: lead-in, lead-out.
    pub kind_in: usize,
    pub kind_out: usize,
    /// The lead-out has settings of its own.
    pub separate: bool,
    pub size_in: String,
    pub size_out: String,
    pub extension_in: String,
    pub extension_out: String,
    pub overlap: String,
    /// The controller compensates for the tool radius (G41/G42).
    pub control: bool,
    /// An index into left, right, on (picked edges).
    pub path_side: usize,
    /// Side passes, the last one on the contour, and how they are stepped and joined.
    pub passes: String,
    pub pass_step: String,
    pub finish_allowance: String,
    pub connect_passes: bool,
    /// The last pass again, and its feed (mm/min; empty: the cutting feed).
    pub spring_passes: String,
    pub spring_feed: String,
    /// The roughness of the wall (Rz, µm) as typed or worked out from the feed per tooth, the text
    /// this window last saw there, and the feed per tooth and diameter it belongs to.
    pub rz: String,
    rz_shown: String,
    rz_for: String,
}

impl LeadUi {
    fn new() -> LeadUi {
        LeadUi {
            kind_in: 0,
            kind_out: 0,
            separate: false,
            size_in: "3 mm".into(),
            size_out: "3 mm".into(),
            extension_in: "0 mm".into(),
            extension_out: "0 mm".into(),
            overlap: "0 mm".into(),
            control: false,
            path_side: 0,
            passes: "1".into(),
            pass_step: String::new(),
            finish_allowance: "0 mm".into(),
            connect_passes: false,
            spring_passes: "0".into(),
            spring_feed: String::new(),
            rz: String::new(),
            rz_shown: String::new(),
            rz_for: String::new(),
        }
    }

    /// The feed per tooth a roughness just typed asks for, never above `max` (the catalog value);
    /// `None` when nothing new was typed, or without a catalog value: nothing would limit the feed.
    fn rz_edit(&self, diameter: Option<f64>, max: Option<f64>) -> Option<String> {
        if self.rz == self.rz_shown {
            return None;
        }
        let um = number(&self.rz).filter(|v| *v > 0.0)?;
        let max = max.filter(|m| *m > 0.0)?;
        let fz = solidcraft_machining::feed_for_roughness(um / 1000.0, diameter?)?;
        let fz = (fz * 1.0e4).round() / 1.0e4;
        Some(fz.min(max).to_string())
    }

    /// Keep the roughness and the feed per tooth in step: the one typed last gives the other.
    fn link_rz(&mut self, cut: &mut CuttingFields, diameter: Option<f64>, flutes: Option<u32>, max: Option<f64>) {
        let key = |fz: &str| format!("{fz}@{}", diameter.unwrap_or_default());
        if self.rz != self.rz_shown {
            if let Some(fz) = self.rz_edit(diameter, max) {
                cut.fz.text = fz;
                self.rz_for = key(&cut.fz.text);
            }
            self.rz_shown = self.rz.clone();
        }
        cut.update(diameter, flutes);
        let now = key(&cut.fz.text);
        if now != self.rz_for {
            self.rz = number(&cut.fz.text)
                .zip(diameter)
                .and_then(|(fz, d)| solidcraft_machining::roughness_of_feed(fz, d))
                .map_or_else(String::new, |mm| ((mm * 1.0e5).round() / 100.0).to_string());
            self.rz_shown = self.rz.clone();
            self.rz_for = now;
        }
    }
}

/// The lead shapes, by their command values.
const LEAD_KINDS: [&str; 3] = ["none", "linear", "arc"];

/// What a drilling or tapping window holds besides the common fields.
#[derive(Clone, Debug)]
pub struct DrillUi {
    /// An index into [`CYCLES`].
    pub cycle: usize,
    /// An index into [`DEPTH_MODES`].
    pub depth_mode: usize,
    pub breakthrough: String,
    pub depth: String,
    pub peck: String,
    pub chip_retract: String,
    pub dwell: String,
    pub order: bool,
    pub return_to_r: bool,
    /// Single blocks instead of a canned cycle.
    pub expanded: bool,
    /// Select every reachable hole with the picked hole's diameter.
    pub same_diameter: bool,
    pub tolerance: String,
    /// Centres of the openings of holes already left out (an operation being edited).
    pub excluded: Vec<[f64; 3]>,
    /// The holes the picks select, as the engine recognised them.
    pub holes: Option<HoleList>,
}

impl DrillUi {
    fn new(tap: bool) -> DrillUi {
        DrillUi {
            cycle: 0,
            depth_mode: if tap { 0 } else { 1 },
            breakthrough: "1 mm".into(),
            depth: "5 mm".into(),
            peck: "3 mm".into(),
            chip_retract: "0.5 mm".into(),
            dwell: "0".into(),
            order: true,
            return_to_r: false,
            expanded: false,
            same_diameter: true,
            tolerance: "0.01 mm".into(),
            excluded: Vec::new(),
            holes: None,
        }
    }
}

/// What a chamfer window holds besides the common fields.
#[derive(Clone, Debug)]
pub struct ChamferUi {
    pub width: String,
    pub tip_offset: String,
    pub angle: String,
    /// The deburring preset is on: a small width.
    pub deburr: bool,
}

impl ChamferUi {
    fn new() -> ChamferUi {
        ChamferUi { width: "0.5 mm".into(), tip_offset: "0 mm".into(), angle: "45 deg".into(), deburr: false }
    }
}

/// The holes the picks select, worked out for one state of the design and the picks.
#[derive(Clone, Debug, Default)]
pub struct HoleList {
    key: String,
    /// Every hole of the model; the selected ones are what the operation works on.
    pub rows: Vec<HoleRow>,
}

#[derive(Clone, Debug)]
pub struct HoleRow {
    pub diameter: f64,
    pub depth: f64,
    pub through: bool,
    pub kind: String,
    pub work: [f64; 3],
    pub position: [f64; 3],
    pub reachable: bool,
    pub reason: Option<String>,
    pub selected: bool,
}

/// The cycles of a drilling window, by their command values.
const CYCLES: [&str; 5] = ["drill", "dwell", "peck", "chip_break", "bore"];
/// How deep a drilling window goes, by the command values.
const DEPTH_MODES: [&str; 4] = ["bottom", "full_diameter", "through", "depth"];

/// The strategies of face milling, by their command values.
const STRATEGIES: [&str; 3] = ["zigzag", "one_way", "spiral"];

fn mm(value: f64) -> String {
    format!("{} mm", (value * 1.0e4).round() / 1.0e4)
}

/// `text` with a comma between digits read as the decimal point (`0,05` is `0.05`, `3,2 mm` is
/// `3.2 mm`). Text with parentheses is left alone, since there a comma separates arguments
/// (`max(1,2)`); without them a comma can only be a decimal one.
pub(crate) fn decimal(text: &str) -> String {
    if text.contains(['(', ')', ';']) || !text.contains(',') {
        return text.to_owned();
    }
    let chars: Vec<char> = text.chars().collect();
    chars
        .iter()
        .enumerate()
        .map(|(i, &c)| {
            let digit = |j: Option<usize>| j.and_then(|j| chars.get(j)).is_some_and(char::is_ascii_digit);
            if c == ',' && (digit(i.checked_sub(1)) || digit(Some(i + 1))) { '.' } else { c }
        })
        .collect()
}

/// The leading number of `text` (`600`, `600 mm`), for the rows that take a plain number. A
/// comma is accepted as the decimal point.
pub(crate) fn number(text: &str) -> Option<f64> {
    let text = decimal(text);
    let text = text.trim();
    let end = text.find(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-' | '+' | 'e' | 'E'))).unwrap_or(text.len());
    text[..end].trim().parse::<f64>().ok().filter(|v| v.is_finite())
}

fn plain(value: Option<f64>) -> String {
    value.map(|v| ((v * 1.0e4).round() / 1.0e4).to_string()).unwrap_or_default()
}

impl Operation {
    /// The id of the machine the operation's setup runs on.
    pub(crate) fn setup_machine(&self, app: &SolveApp) -> Option<String> {
        app.session.doc.machining.setup(&self.setup).and_then(|s| s.machine.clone())
    }

    /// Switch the merged drilling window between drilling and tapping. The tools offered and
    /// their cutting data follow; the picked holes and heights stay.
    fn set_tapping(&mut self, app: &SolveApp, tap: bool) {
        let kind = if tap { OpKind::Tap } else { OpKind::Drill };
        if !self.kind.drills() || kind == self.kind {
            return;
        }
        if !self.editing {
            self.rename_for(app, kind);
        }
        // Tapping runs to the bottom of the hole, drilling to the full diameter.
        self.drill.depth_mode = if tap { 0 } else { 1 };
        self.kind = kind;
        self.tools = tools_for(app, kind);
        self.chosen = 0;
        self.preset = 0;
        self.cut = CuttingFields::default();
        self.fill_from_tool();
    }

    /// A new operation still under its default name (`3 Drill`) takes the other kind's (`3 Tap`).
    fn rename_for(&mut self, app: &SolveApp, kind: OpKind) {
        let old = format!(" {}", app.tr_by_id(self.kind.label()));
        let Some(mut count) = self.name.strip_suffix(&old).and_then(|n| n.parse::<usize>().ok()) else { return };
        let label = app.tr_by_id(kind.label()).to_owned();
        let setup = app.session.doc.machining.setup(&self.setup);
        let taken = |name: &str| setup.is_some_and(|s| s.operations.iter().any(|op| op.name() == name));
        while taken(&format!("{count} {label}")) {
            count += 1;
        }
        self.name = format!("{count} {label}");
    }

    /// The tool's diameter and flutes, which the cutting data is worked out for.
    pub(crate) fn tool_size(&self) -> (Option<f64>, Option<u32>) {
        let tool = self.tools.get(self.chosen);
        (tool.and_then(|t| t.real("diameter")), tool.and_then(|t| t.tool["flutes"].as_u64()).and_then(|z| u32::try_from(z).ok()))
    }

    /// The chosen tool's presets.
    pub(crate) fn presets(&self) -> &[Value] {
        self.tools.get(self.chosen).and_then(|t| t.tool["presets"].as_array()).map_or(&[], Vec::as_slice)
    }

    /// The tool's catalog feed per tooth: the chosen preset's, else the general one.
    /// The chosen tool, or one of its cutting data for single materials, has an `hmax` of its own.
    fn has_hmax(&self) -> bool {
        self.tools
            .get(self.chosen)
            .is_some_and(|t| t.real("hmax").is_some() || t.tool["presets"].as_array().is_some_and(|p| p.iter().any(|p| p["hmax"].as_f64().is_some())))
    }

    fn catalog_fz(&self) -> Option<f64> {
        self.preset
            .checked_sub(1)
            .and_then(|i| self.presets().get(i))
            .and_then(|p| p["feed_per_tooth"].as_f64())
            .or_else(|| self.tools.get(self.chosen).and_then(|t| t.real("feed_per_tooth")))
            .filter(|v| *v > 0.0)
    }

    /// The preset of the chosen tool for the setup's material (0: the tool has none, its general
    /// data counts). Data for trochoidal milling is not for these operations.
    fn fitting_preset(&self) -> usize {
        let Some((material, _)) = &self.material else { return 0 };
        self.presets()
            .iter()
            .position(|p| p["material"].as_str() == Some(material.as_str()) && p["trochoidal"].as_bool() != Some(true))
            .map_or(0, |i| i + 1)
    }

    /// Choose the cutting data for the setup's material and take it.
    fn fill_from_tool(&mut self) {
        if self.kind == OpKind::Rough {
            roughing::fill(self);
            return;
        }
        self.preset = self.fitting_preset();
        self.fill_from_preset();
    }

    /// Take the chosen cutting data: a preset's values, and the tool's general ones where it has none.
    fn fill_from_preset(&mut self) {
        let Some(choice) = self.tools.get(self.chosen) else { return };
        let mut tool = choice.clone();
        if let Some(preset) = self.preset.checked_sub(1).and_then(|i| self.presets().get(i)) {
            // Speed and feed belong together: the preset's replace all four of the general data.
            for key in ["cutting_speed", "feed_per_tooth", "spindle_rpm", "feed"] {
                tool.tool[key] = preset[key].clone();
            }
            for key in ["plunge_feed", "stepdown", "stepover", "coolant"] {
                if !preset[key].is_null() {
                    tool.tool[key] = preset[key].clone();
                }
            }
        }
        let diameter = tool.real("diameter").unwrap_or_default();
        let mut known =
            Cutting { vc: tool.real("cutting_speed"), fz: tool.real("feed_per_tooth"), n: tool.real("spindle_rpm"), vf: tool.real("feed") };
        if known.vf.is_none() && known.fz.is_none() {
            known.vf = Some(600.0);
        }
        let plunge = tool.real("plunge_feed");
        let stepdown = tool.real("stepdown").unwrap_or(diameter * 0.5);
        let stepover = tool.real("stepover").unwrap_or(diameter * 0.5);
        let coolant = json_coolant(&tool.tool["coolant"]);
        self.cut = CuttingFields::of(known);
        self.plunge_feed = plain(plunge.or(Some(200.0)));
        self.stepdown = mm(stepdown);
        self.stepover = mm(stepover);
        if let Some(coolant) = coolant {
            self.coolant = coolant;
        }
        if self.kind == OpKind::Face {
            // A facing pass is wide: three quarters of the diameter, and the tool leaves the
            // material by half a diameter. The depth is one pass when it is small.
            self.stepover_pct = "75".into();
            self.overrun = mm(diameter * 0.5);
            let depth = self.heights.depth();
            if let Some(depth) = depth.filter(|d| *d > 1e-9 && *d <= stepdown) {
                self.stepdown = mm(depth);
            }
        }
    }

    /// The cutting data an operation's spindle speed and feed came from.
    fn matching_preset(&self, spindle: Option<f64>, feed: Option<f64>) -> usize {
        let same = |data: &Value| {
            let near = |a: Option<f64>, key: &str| a.zip(data[key].as_f64()).is_some_and(|(a, b)| (a - b).abs() <= 1e-3 * a.abs().max(b.abs()));
            near(spindle, "spindle_rpm") && near(feed, "feed")
        };
        let general = self.tools.get(self.chosen).is_some_and(|t| same(&t.tool));
        // Where several agree, the one for the setup's material.
        let fitting = self.fitting_preset();
        if fitting > 0 && self.presets().get(fitting - 1).is_some_and(same) {
            return fitting;
        }
        if general { 0 } else { self.presets().iter().position(same).unwrap_or(self.presets().len()) + 1 }
    }

    fn tool_label(&self, app: &SolveApp, tool: &ToolChoice) -> String {
        let kind = crate::manufacture_library::kind_label(app, tool.tool["kind"].as_str().unwrap_or_default());
        let source = if tool.library { tr!(app, "manufacture.library") } else { tr!(app, "manufacture.design") };
        let description = tool.tool["description"].as_str().filter(|d| !d.is_empty()).map(|d| format!("  {d}")).unwrap_or_default();
        format!("T{}  Ø{} mm  {kind}{description}  ({source})", tool.number(), tool.real("diameter").unwrap_or_default())
    }
}

/// The tools the window offers: the design's own, then the library's that the design lacks. A
/// library tool the design holds unchanged is the design's; one the design holds changed is
/// offered too, marked as replacing it.
pub(crate) fn tool_choices(app: &SolveApp) -> Vec<ToolChoice> {
    let design: Vec<Value> = app.session.doc.machining.tools.iter().filter_map(|t| serde_json::to_value(t).ok()).collect();
    let mut choices: Vec<ToolChoice> = design.iter().map(|tool| ToolChoice { tool: tool.clone(), library: false, replaces: false }).collect();
    for tool in &app.manufacture.library {
        let held = design.iter().find(|d| d["number"] == tool["number"]);
        if held == Some(tool) {
            continue;
        }
        choices.push(ToolChoice { tool: tool.clone(), library: true, replaces: held.is_some() });
    }
    choices
}

/// The tools a window of `kind` offers: for facing, the face mills come first.
fn tools_for(app: &SolveApp, kind: OpKind) -> Vec<ToolChoice> {
    let mut tools = tool_choices(app);
    let of = |t: &ToolChoice| t.tool["kind"].as_str().unwrap_or_default().to_owned();
    // The milling operations take no insert tool of the lathe; the turning operations will take only those.
    tools.retain(|t| !matches!(of(t).as_str(), "turning_tool" | "grooving_tool" | "parting_tool" | "thread_turning_tool"));
    match kind {
        OpKind::Face => tools.sort_by_key(|t| of(t) != "face_mill"),
        // Drills first, then what can drill with a warning or centre-drill.
        OpKind::Drill => {
            tools.retain(|t| !matches!(of(t).as_str(), "tap" | "thread_mill" | "face_mill" | "probe"));
            tools.sort_by_key(|t| match of(t).as_str() {
                "drill" => 0,
                "spot_drill" => 1,
                "chamfer_mill" => 2,
                _ => 3,
            });
        }
        OpKind::Tap => tools.retain(|t| of(t) == "tap"),
        OpKind::Thread => tools.retain(|t| of(t) == "thread_mill"),
        // Chamfer mills first; spot drills chamfer too.
        OpKind::Chamfer => {
            tools.retain(|t| matches!(of(t).as_str(), "chamfer_mill" | "spot_drill"));
            tools.sort_by_key(|t| of(t) != "chamfer_mill");
        }
        _ => tools.retain(|t| !matches!(of(t).as_str(), "tap" | "thread_mill" | "drill" | "spot_drill" | "chamfer_mill" | "probe")),
    }
    tools
}

/// The window for the operation button `id`, in the first setup, on the faces already selected.
pub fn start(app: &SolveApp, id: &str) -> Option<(Kind, Vec<SelInput>)> {
    let kind = OpKind::of_button(id)?;
    let setup = app.session.doc.machining.setups.first()?;
    let taken = |name: &str| setup.operations.iter().any(|op| op.name() == name);
    let label = app.tr_by_id(kind.label()).to_owned();
    let mut count = setup.operations.len() + 1;
    while taken(&format!("{count} {label}")) {
        count += 1;
    }
    let mut c = Operation {
        kind,
        tab: TOOL,
        setup: setup.name.clone(),
        name: format!("{count} {label}"),
        editing: false,
        tools: tools_for(app, kind),
        chosen: 0,
        preset: 0,
        material: workpiece(app, setup),
        cut: CuttingFields::default(),
        plunge_feed: String::new(),
        coolant: Coolant::Off,
        // Picked edges: the side without part material is found (Auto, the last choice).
        side: if kind == OpKind::Contour { SIDE_AUTO } else { 0 },
        clearance: "10 mm".into(),
        retract: "2 mm".into(),
        top: "0 mm".into(),
        bottom: if kind == OpKind::Contour { "-0.5 mm".into() } else { "0 mm".into() },
        heights: levels::HeightsUi::new(kind, setup.stock.is_some()),
        stepdown: String::new(),
        stepover: String::new(),
        conventional: false,
        stock_to_leave: "0 mm".into(),
        stock_axial: "0 mm".into(),
        leads: LeadUi::new(),
        ramp_angle: "0 deg".into(),
        tolerance: "0.01 mm".into(),
        from_stock: true,
        strategy: 0,
        stepover_pct: "75".into(),
        angle: "0 deg".into(),
        overrun: "0 mm".into(),
        finish_stepdown: "0 mm".into(),
        drill: DrillUi::new(kind == OpKind::Tap),
        chamfer: ChamferUi::new(),
        thread: ThreadUi::new(),
        rough: RoughUi::new(),
        stay_down: false,
        lift_height: String::new(),
        lift_at_feed: false,
        detail: false,
        outside: false,
        auto_feed: false,
        limit_tool: 0,
        orient: OrientUi::default(),
    };
    c.heights.refresh(&app.session, levels::params(app, &c, &[]));
    c.fill_from_tool();
    let mut inputs = match kind {
        OpKind::Drill | OpKind::Tap | OpKind::Thread => hole_inputs(),
        OpKind::Chamfer => vec![SelInput::new(FACES_LABEL, PLANAR_FACES, true), SelInput::new("manufacture.chamfer_holes", FACES, true)],
        kind if kind.takes_edges() => vec![SelInput::new(FACES_LABEL, PLANAR_FACES, true), SelInput::new("manufacture.edges", EDGES, true).chains()],
        _ => vec![SelInput::new(FACES_LABEL, PLANAR_FACES, true)],
    };
    inputs.extend(limit_inputs());
    inputs.extend(levels::inputs());
    c.auto_feed = c.kind.takes_auto_feed() && c.has_hmax();
    crate::manufacture_defaults::apply_to_new(app, &mut c, &inputs);
    Some((Kind::Manufacture(Box::new(c)), inputs))
}

/// The inputs of a drilling window: the picked holes, single holes to add, holes to leave out.
fn hole_inputs() -> Vec<SelInput> {
    vec![
        SelInput::new("manufacture.hole_faces", FACES, true),
        SelInput::new("manufacture.hole_add", FACES, true),
        SelInput::new("manufacture.hole_remove", FACES, true),
    ]
}

/// The window opened on the operation `name` of the first setup, filled from what is stored. Only
/// an operation on picked faces can be edited here.
pub fn for_operation(app: &SolveApp, name: &str) -> Result<(Kind, Vec<SelInput>), String> {
    for_operation_in(app, None, name)
}

/// [`for_operation`] for the operation `name` of the setup `setup` (the first setup without one).
pub fn for_operation_in(app: &SolveApp, setup: Option<&str>, name: &str) -> Result<(Kind, Vec<SelInput>), String> {
    let s = &app.session;
    let setup = match setup {
        Some(setup) => s.doc.machining.setup(setup),
        None => s.doc.machining.setups.first(),
    }
    .ok_or_else(|| tr!(app, "manufacture.setup_first").to_owned())?;
    let op = setup.operations.iter().find(|op| op.name() == name).ok_or_else(|| tr!(app, "manufacture.no_such_operation").to_owned())?;
    // The lathe operations have their own commands and no window yet: they are never loaded into a milling window.
    if op.is_turning() {
        return Err(tr!(app, "manufacture.edit_faces_only").to_owned());
    }
    use solidcraft_engine::doc::machining::CamFaceRef;
    let (faces, seeds): (&[CamFaceRef], &[solidcraft_engine::doc::machining::CamHoleSeed]) = match (op.mill_geometry(), op) {
        (CamGeometry::Faces { faces }, _) => (faces, &[]),
        (CamGeometry::Holes { seeds, .. }, CamOperation::Drill { .. } | CamOperation::Chamfer { .. } | CamOperation::Thread { .. }) => (&[], seeds),
        (CamGeometry::StockTop, CamOperation::Face { .. }) | (CamGeometry::Model, CamOperation::Rough { .. }) => (&[], &[]),
        (
            CamGeometry::Edges { .. },
            CamOperation::Contour { .. } | CamOperation::Pocket { .. } | CamOperation::Adaptive { .. } | CamOperation::Rough { .. },
        ) => (&[], &[]),
        _ => return Err(tr!(app, "manufacture.edit_faces_only").to_owned()),
    };
    let length = |e: &str| shown_expr(e, ValueKind::Length);
    let angle = |e: &str| shown_expr(e, ValueKind::Angle);
    let cut = op.mill_cut();
    let (kind, spindle, coolant) = match op {
        CamOperation::Contour { spindle_rpm, coolant, .. } => (OpKind::Contour, spindle_rpm, coolant),
        CamOperation::Pocket { spindle_rpm, coolant, .. } => (OpKind::Pocket, spindle_rpm, coolant),
        CamOperation::Adaptive { spindle_rpm, coolant, .. } => (OpKind::Adaptive, spindle_rpm, coolant),
        CamOperation::Rough { coolant, .. } => (OpKind::Rough, &None, coolant),
        CamOperation::Face { spindle_rpm, coolant, .. } => (OpKind::Face, spindle_rpm, coolant),
        CamOperation::Drill { params, spindle_rpm, coolant, .. } => {
            (if params.cycle == CamDrillCycle::Tap { OpKind::Tap } else { OpKind::Drill }, spindle_rpm, coolant)
        }
        CamOperation::Chamfer { spindle_rpm, coolant, .. } => (OpKind::Chamfer, spindle_rpm, coolant),
        CamOperation::Thread { spindle_rpm, coolant, .. } => (OpKind::Thread, spindle_rpm, coolant),
        _ => return Err(tr!(app, "manufacture.edit_faces_only").to_owned()),
    };
    let mut c = Operation {
        kind,
        tab: TOOL,
        setup: setup.name.clone(),
        name: name.to_owned(),
        editing: true,
        tools: tools_for(app, kind),
        chosen: 0,
        preset: 0,
        material: workpiece(app, setup),
        cut: CuttingFields::of(Cutting { n: *spindle, vf: number(&cut.feed), ..Cutting::default() }),
        plunge_feed: plain(number(&cut.plunge_feed)),
        coolant: *coolant,
        side: 0,
        clearance: length(&cut.clearance),
        retract: length(&cut.retract),
        top: length(&cut.top),
        bottom: length(&cut.bottom),
        heights: levels::HeightsUi::of(&cut.from),
        stepdown: length(&cut.stepdown),
        stepover: String::new(),
        conventional: false,
        stock_to_leave: String::new(),
        stock_axial: "0 mm".into(),
        leads: LeadUi::new(),
        ramp_angle: String::new(),
        tolerance: String::new(),
        from_stock: matches!(op.mill_geometry(), CamGeometry::StockTop),
        strategy: 0,
        stepover_pct: String::new(),
        angle: String::new(),
        overrun: String::new(),
        finish_stepdown: String::new(),
        drill: DrillUi::new(kind == OpKind::Tap),
        chamfer: ChamferUi::new(),
        thread: ThreadUi::new(),
        rough: RoughUi::new(),
        stay_down: cut.stay_down,
        lift_height: cut.lift_height.as_ref().map_or_else(String::new, |e| length(e.as_str())),
        lift_at_feed: cut.lift_at_feed,
        detail: cut.detail,
        outside: false,
        auto_feed: false,
        limit_tool: 0,
        orient: OrientUi::of(cut.orientation.as_ref()),
    };
    match op {
        CamOperation::Drill { params, .. } => {
            let d = &mut c.drill;
            d.cycle = match params.cycle {
                CamDrillCycle::Drill | CamDrillCycle::Tap => 0,
                CamDrillCycle::Dwell => 1,
                CamDrillCycle::Peck => 2,
                CamDrillCycle::ChipBreak => 3,
                CamDrillCycle::Bore => 4,
            };
            match &params.depth {
                CamDepthMode::Bottom => d.depth_mode = 0,
                CamDepthMode::FullDiameter => d.depth_mode = 1,
                CamDepthMode::Through { breakthrough } => (d.depth_mode, d.breakthrough) = (2, length(breakthrough)),
                CamDepthMode::Depth { depth } => (d.depth_mode, d.depth) = (3, length(depth)),
            }
            d.expanded = params.output == solidcraft_engine::doc::machining::CamDrillOutput::Expanded;
            (d.peck, d.chip_retract, d.dwell, d.order, d.return_to_r) =
                (length(&params.peck), length(&params.chip_retract), plain(Some(params.dwell)), params.order, params.return_to_r);
            if let CamGeometry::Holes { tolerance, excluded, .. } = op.mill_geometry() {
                d.tolerance = mm(*tolerance);
                d.excluded = excluded.clone();
            }
            d.same_diameter = seeds.iter().any(|s| s.same_diameter) || seeds.is_empty();
        }
        CamOperation::Chamfer { params, .. } => {
            c.chamfer =
                ChamferUi { width: length(&params.width), tip_offset: length(&params.tip_offset), angle: angle(&params.angle), deburr: false };
            c.side = usize::from(params.side == CamSide::Inside);
            (c.conventional, c.tolerance) = (!params.climb, length(&params.tolerance));
            c.drill.same_diameter = seeds.iter().any(|s| s.same_diameter) || seeds.is_empty();
            if let CamGeometry::Holes { excluded, .. } = op.mill_geometry() {
                c.drill.excluded = excluded.clone();
            }
        }
        CamOperation::Face { params, tool, .. } => {
            use solidcraft_engine::doc::machining::CamFaceStrategy;
            c.strategy = match params.strategy {
                CamFaceStrategy::Zigzag => 0,
                CamFaceStrategy::OneWay => 1,
                CamFaceStrategy::Spiral => 2,
            };
            (c.conventional, c.stock_to_leave, c.tolerance, c.angle, c.overrun) =
                (!params.climb, length(&params.stock_to_leave), length(&params.tolerance), angle(&params.angle), length(&params.overrun));
            c.finish_stepdown = params.finish_stepdown.as_ref().map_or_else(|| "0 mm".into(), |f| length(f));
            // The stepover is shown in percent of the tool's diameter.
            let diameter = s.doc.machining.tool(*tool).map(|t| t.diameter).filter(|d| *d > 0.0);
            c.stepover_pct = match (s.doc.eval(params.stepover.as_str(), ValueKind::Length).ok(), diameter) {
                (Some(step), Some(d)) => plain(Some(step / d * 100.0)),
                _ => "75".into(),
            };
        }
        CamOperation::Contour { params, .. } => {
            c.side = match params.side {
                CamSide::Outside => 0,
                CamSide::Inside => 1,
                CamSide::On => 2,
                CamSide::Auto => SIDE_AUTO,
            };
            (c.conventional, c.stock_to_leave, c.tolerance, c.ramp_angle) =
                (!params.climb, length(&params.stock_to_leave), length(&params.tolerance), angle(&params.ramp_angle));
            c.stock_axial = length(&params.stock_to_leave_axial);
            let kind = |k: solidcraft_engine::doc::machining::CamLeadKind| {
                use solidcraft_engine::doc::machining::CamLeadKind;
                match k {
                    CamLeadKind::None => 0,
                    CamLeadKind::Linear => 1,
                    CamLeadKind::Arc => 2,
                }
            };
            let l = &mut c.leads;
            (l.kind_in, l.size_in, l.extension_in) = (kind(params.lead_in.kind), length(&params.lead_in.size), length(&params.lead_in.extension));
            if let Some(out) = &params.lead_out {
                (l.separate, l.kind_out, l.size_out, l.extension_out) = (true, kind(out.kind), length(&out.size), length(&out.extension));
            } else {
                (l.kind_out, l.size_out, l.extension_out) = (l.kind_in, l.size_in.clone(), l.extension_in.clone());
            }
            l.overlap = length(&params.overlap);
            l.passes = params.passes.max(1).to_string();
            l.pass_step = params.pass_step.as_ref().map_or_else(String::new, |e| length(e.as_str()));
            l.finish_allowance = params.finish_allowance.as_ref().map_or_else(|| "0 mm".into(), |e| length(e.as_str()));
            l.connect_passes = params.connect_passes;
            l.spring_passes = params.spring_passes.to_string();
            l.spring_feed =
                params.spring_feed.as_ref().and_then(|e| s.doc.eval(e.as_str(), ValueKind::Length).ok()).map_or_else(String::new, |v| plain(Some(v)));
            l.control = params.compensation == solidcraft_engine::doc::machining::CamCompensation::Control;
            l.path_side = match params.path_side {
                solidcraft_engine::doc::machining::CamPathSide::Left => 0,
                solidcraft_engine::doc::machining::CamPathSide::Right => 1,
                solidcraft_engine::doc::machining::CamPathSide::On => 2,
            };
        }
        CamOperation::Pocket { params, .. } => {
            (c.conventional, c.stock_to_leave, c.tolerance, c.ramp_angle) =
                (!params.climb, length(&params.stock_to_leave), length(&params.tolerance), angle(&params.ramp_angle));
            c.stock_axial = length(&params.stock_to_leave_axial);
            c.stepover = length(&params.stepover);
            c.outside = params.region == solidcraft_engine::doc::machining::CamClearRegion::Outside;
        }
        CamOperation::Rough { params, geometry, .. } => {
            (c.conventional, c.stock_to_leave, c.tolerance) = (!params.climb, length(&params.stock_to_leave), length(&params.tolerance));
            c.stock_axial = length(&params.stock_to_leave_axial);
            c.outside = params.region == solidcraft_engine::doc::machining::CamClearRegion::Outside;
            c.rough = RoughUi::of(params, *geometry == CamGeometry::Model);
        }
        CamOperation::Adaptive { params, .. } => {
            (c.conventional, c.stock_to_leave, c.tolerance) = (!params.climb, length(&params.stock_to_leave), length(&params.tolerance));
            c.stock_axial = length(&params.stock_to_leave_axial);
            c.stepover = length(&params.stepover);
            c.outside = params.region == solidcraft_engine::doc::machining::CamClearRegion::Outside;
            c.ramp_angle = "0 deg".into();
        }
        CamOperation::Thread { params, geometry, .. } => {
            // A boss is picked by its cylindrical face, a hole by seeds.
            c.thread = ThreadUi::of(params, !matches!(geometry, CamGeometry::Holes { .. }));
            c.conventional = !params.climb;
            if let CamGeometry::Holes { tolerance, excluded, .. } = geometry {
                c.drill.tolerance = mm(*tolerance);
                c.drill.excluded = excluded.clone();
            }
            c.drill.same_diameter = seeds.iter().any(|s| s.same_diameter) || seeds.is_empty();
        }
        // Returned above: a lathe operation is not edited in a milling window.
        _ => {}
    }
    // The tool the operation uses is the design's own copy; a library tool of that number that
    // differs is offered below it.
    let used = u64::from(op.tool());
    c.chosen = c.tools.iter().position(|t| !t.library && t.number() == used).unwrap_or(0);
    c.preset = c.matching_preset(*spindle, number(&cut.feed));
    let pick = |face: &CamFaceRef| {
        let at = cad_values::Vec3::new(face.at[0], face.at[1], face.at[2]);
        crate::dialogs::named_refill(s, Some(&face.body), &face.name, at, false).or_else(|| crate::dialogs::face_sel_on(s, Some(&face.body), at))
    };
    let mut inputs = match kind {
        OpKind::Drill | OpKind::Tap | OpKind::Thread => hole_inputs(),
        OpKind::Chamfer => vec![SelInput::new(FACES_LABEL, PLANAR_FACES, true), SelInput::new("manufacture.chamfer_holes", FACES, true)],
        kind if kind.takes_edges() => vec![SelInput::new(FACES_LABEL, PLANAR_FACES, true), SelInput::new("manufacture.edges", EDGES, true).chains()],
        _ => vec![SelInput::new(FACES_LABEL, PLANAR_FACES, true)],
    };
    if let CamGeometry::Edges { edges } = op.mill_geometry() {
        for edge in edges {
            let at = cad_values::Vec3::new(edge.at[0], edge.at[1], edge.at[2]);
            inputs[1].items.extend(
                crate::dialogs::named_refill(s, Some(&edge.body), &edge.name, at, true)
                    .or_else(|| crate::dialogs::edge_sel_on(s, Some(&edge.body), at)),
            );
        }
    }
    for face in faces {
        inputs[0].items.extend(pick(face));
    }
    for seed in seeds {
        let target = usize::from(kind == OpKind::Chamfer || !seed.same_diameter);
        inputs[target].items.extend(pick(&seed.face));
    }
    inputs.extend(limit_inputs());
    if let Some(face) = cut.orientation.as_ref().and_then(|o| o.face.as_ref()) {
        let last = inputs.len() - 1;
        inputs[last].items.extend(pick(face));
    }
    if let Some(limit) = &cut.limit {
        let at = inputs.len() - 3;
        match &limit.geometry {
            CamGeometry::Faces { faces: limit_faces } => {
                for face in limit_faces {
                    inputs[at].items.extend(pick(face));
                }
            }
            CamGeometry::Sketch { sketch, profiles } => {
                let state = crate::open_meshing::session_world(s);
                let Some(solved) = state.sketch(*sketch) else { return Err(tr!(app, "manufacture.limit_sketch_missing").to_owned()) };
                match profiles {
                    solidcraft_engine::doc::ProfileSel::Curves { loops, .. } => {
                        for id in loops.iter().flatten() {
                            inputs[at].items.push(Sel::ExternalSketchCurve { sketch: *sketch, id: id.clone() });
                        }
                    }
                    other => {
                        for index in crate::dialogs::profile_indices(solved, other) {
                            inputs[at].items.push(Sel::Profile { sketch: *sketch, index });
                        }
                    }
                }
            }
            _ => return Err(tr!(app, "manufacture.edit_faces_only").to_owned()),
        }
        for edge in &limit.open {
            let at_edge = cad_values::Vec3::new(edge.at[0], edge.at[1], edge.at[2]);
            inputs[at + 1].items.extend(
                crate::dialogs::named_refill(s, Some(&edge.body), &edge.name, at_edge, true)
                    .or_else(|| crate::dialogs::edge_sel_on(s, Some(&edge.body), at_edge)),
            );
        }
        c.limit_tool = match limit.tool {
            solidcraft_engine::doc::machining::CamLimitTool::Inside => 0,
            solidcraft_engine::doc::machining::CamLimitTool::Center => 1,
            solidcraft_engine::doc::machining::CamLimitTool::Outside => 2,
        };
    }
    c.auto_feed = cut.auto_feed;
    if let Some(rz) = cut.wall_rz.as_ref().and_then(|e| s.doc.eval(e.as_str(), ValueKind::Length).ok()) {
        c.leads.rz = plain(Some(rz * 1000.0));
    }
    let mut points = levels::inputs();
    levels::refill(s, &cut.from, &mut points);
    inputs.extend(points);
    c.heights.refresh(s, levels::params(app, &c, &inputs));
    Ok((Kind::Manufacture(Box::new(c)), inputs))
}

pub fn title(c: &Operation) -> &'static str {
    c.kind.title()
}

pub fn command(c: &Operation) -> &'static str {
    c.kind.command_id()
}

/// The tab strip, the first thing the window shows, and which picks follow it: the geometry's on
/// its tab, those of heights measured from a picked point on the Heights tab.
pub fn tabs(app: &SolveApp, host: &mut impl ToolBody, d: &mut Dialog) -> Vec<std::ops::Range<usize>> {
    let Kind::Manufacture(c) = &mut d.kind else { return Vec::new() };
    let mut labels = vec![
        tr!(app, "manufacture.tab.tool"),
        tr!(app, "manufacture.tab.geometry"),
        tr!(app, "manufacture.tab.heights"),
        tr!(app, "manufacture.tab.steps"),
        tr!(app, "manufacture.tab.options"),
    ];
    // The Orientation tab is there only when the setup's machine has rotary axes.
    let tilting = orient::offered(app, c);
    if tilting {
        labels.push(tr!(app, "manufacture.tab.orient"));
    } else if c.tab >= ORIENT {
        c.tab = TOOL;
    }
    host.show([Field::control(
        "manufacture_tabs",
        Control::Tabs { labels: &labels, targets: &TAB_TARGETS[..labels.len()], icons: &TAB_ICONS[..labels.len()], selected: &mut c.tab },
    )]);
    // The picks before the heights' points: the faces, the limit's two and the Orientation tab's face.
    let points = d.inputs.len().saturating_sub(levels::COUNT + 1);
    // A thread window's first pick is a hole's wall or a boss, by its type; a boss has no more.
    let bosses = c.kind == OpKind::Thread && c.thread.external;
    if c.kind == OpKind::Thread
        && let Some(main) = d.inputs.first_mut()
    {
        main.label = if bosses { "manufacture.thread_bosses" } else { "manufacture.hole_faces" };
    }
    match c.tab {
        GEOMETRY if bosses => vec![0..points.min(1), points.saturating_sub(2)..points],
        GEOMETRY if !(c.kind == OpKind::Face && c.from_stock) && !c.on_part() => std::iter::once(0..points).collect(),
        GEOMETRY => std::iter::once(points.saturating_sub(2)..points).collect(),
        HEIGHTS => c.heights.picked(c.kind).into_iter().map(|row| points + 1 + row..points + row + 2).collect(),
        ORIENT if c.orient.picks_face() => std::iter::once(points..points + 1).collect(),
        _ => Vec::new(),
    }
}

impl Operation {
    /// Roughing the whole part: nothing is picked.
    pub(crate) fn on_part(&self) -> bool {
        self.kind == OpKind::Rough && self.rough.model
    }

    /// The Heights page is the one shown.
    pub(crate) fn on_heights(&self) -> bool {
        self.tab == HEIGHTS
    }

    /// A comma typed as the decimal separator becomes a point, so the expression fields never
    /// flag `0,05` as invalid while it is typed.
    fn normalise_decimals(&mut self) {
        let fix = |s: &mut String| {
            if s.contains(',') {
                *s = decimal(s);
            }
        };
        let l = &mut self.leads;
        for s in [
            &mut self.clearance,
            &mut self.retract,
            &mut self.top,
            &mut self.bottom,
            &mut self.stepdown,
            &mut self.stepover,
            &mut self.stock_to_leave,
            &mut self.stock_axial,
            &mut self.ramp_angle,
            &mut self.tolerance,
            &mut self.stepover_pct,
            &mut self.angle,
            &mut self.overrun,
            &mut self.finish_stepdown,
            &mut self.plunge_feed,
            &mut self.lift_height,
            &mut l.size_in,
            &mut l.size_out,
            &mut l.extension_in,
            &mut l.extension_out,
            &mut l.overlap,
            &mut l.pass_step,
            &mut l.finish_allowance,
            &mut l.spring_feed,
        ] {
            fix(s);
        }
        self.rough.texts().into_iter().for_each(fix);
        let (d, ch) = (&mut self.drill, &mut self.chamfer);
        self.thread.texts().into_iter().for_each(fix);
        for s in [
            &mut d.breakthrough,
            &mut d.depth,
            &mut d.peck,
            &mut d.chip_retract,
            &mut d.dwell,
            &mut d.tolerance,
            &mut ch.width,
            &mut ch.tip_offset,
            &mut ch.angle,
        ] {
            fix(s);
        }
        for cell in [&mut self.cut.vc, &mut self.cut.fz, &mut self.cut.n, &mut self.cut.vf] {
            if cell.text.contains(',') {
                cell.text = decimal(&cell.text);
            }
        }
    }
}

/// The rows of the page the strip shows, top to bottom.
pub fn rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation, inputs: &[SelInput]) -> bool {
    c.normalise_decimals();
    let _defaults_menu = crate::manufacture_defaults::Scope::enter(c.kind);
    let modes = [tr!(app, "manufacture.mode_simple"), tr!(app, "manufacture.mode_detail")];
    let mut entered = host
        .show([Field::binary("manufacture_detail", tr!(app, "manufacture.mode"), &mut c.detail, modes).with_help(tr!(app, "manufacture.mode_help"))]);
    entered |= rows_page(app, host, c, inputs);
    crate::manufacture_defaults::after_rows(app, c, inputs);
    c.normalise_decimals();
    entered
}

pub(crate) fn rows_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation, inputs: &[SelInput]) -> bool {
    match c.tab {
        ORIENT => orient::rows(app, host, c, inputs),
        TOOL if c.kind == OpKind::Rough => choose_tool(app, host, c) | roughing::tool_rows(app, host, c),
        TOOL if c.kind.drills() => {
            let types = [tr!(app, "manufacture.drill_type_drill"), tr!(app, "manufacture.drill_type_tap")];
            let mut tap = c.kind == OpKind::Tap;
            let entered = host.show([Field::binary("manufacture_drill_type", tr!(app, "manufacture.drill_type"), &mut tap, types)]);
            c.set_tapping(app, tap);
            entered | tool_page(app, host, c)
        }
        TOOL if c.kind == OpKind::Thread => {
            let entered = threading::type_row(app, host, c);
            entered | tool_page(app, host, c)
        }
        TOOL => tool_page(app, host, c),
        GEOMETRY if c.kind == OpKind::Rough => roughing::geometry_rows(app, host, c, inputs) | limit_rows(app, host, c, inputs),
        GEOMETRY => geometry_page(app, host, c, inputs) | limit_rows(app, host, c, inputs),
        HEIGHTS => {
            let entered = levels::rows(app, host, c, inputs);
            if c.kind.opening_heights() || matches!(c.kind, OpKind::Chamfer | OpKind::Rough) || !c.detail {
                return entered;
            }
            entered
                | host.show([
                    Field::toggle("manufacture_stay_down", tr!(app, "manufacture.stay_down"), &mut c.stay_down)
                        .with_help(tr!(app, "manufacture.stay_down_help")),
                    Field::expr("manufacture_lift_height", tr!(app, "manufacture.lift_height"), &mut c.lift_height, "")
                        .with_help(tr!(app, "manufacture.lift_height_help")),
                    Field::toggle("manufacture_lift_at_feed", tr!(app, "manufacture.lift_at_feed"), &mut c.lift_at_feed)
                        .with_help(tr!(app, "manufacture.lift_at_feed_help")),
                ])
        }
        STEPS if c.kind == OpKind::Rough => roughing::step_rows(app, host, c),
        STEPS => steps_page(app, host, c),
        _ if c.kind == OpKind::Rough => roughing::option_rows(app, host, c),
        _ => options_page(app, host, c),
    }
}

/// The setup's material, from its own copy or the design: id and name.
fn workpiece(app: &SolveApp, setup: &solidcraft_engine::doc::machining::CamSetup) -> Option<(String, String)> {
    solidcraft_engine::cmd::setup_material(&app.session, setup, &crate::manufacture_materials::listed(app)).map(|m| (m.id, m.name))
}

/// Which of the tool's cutting data counts, for a tool that has some for single materials.
fn preset_rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) {
    if c.presets().is_empty() {
        return;
    }
    let mut labels = vec![tr!(app, "manufacture.preset_general").to_owned()];
    labels.extend(c.presets().iter().map(|p| p["name"].as_str().unwrap_or_default().to_owned()));
    let own = labels.len();
    if c.preset >= own {
        labels.push(tr!(app, "manufacture.preset_own").to_owned());
    }
    let shown: Vec<&str> = labels.iter().map(String::as_str).collect();
    let before = c.preset;
    host.show([Field::choice("manufacture_preset", tr!(app, "manufacture.preset"), &mut c.preset, &shown)]);
    if c.preset != before && c.preset < own {
        c.fill_from_preset();
    }
    if let Some((_, name)) = c.material.as_ref().filter(|_| c.fitting_preset() == 0) {
        host.show([Field::hint("manufacture_preset_missing", &tr!(app, "manufacture.preset_missing", name = name))]);
    }
}

/// The tool, its cutting data for single materials, and what using it does to the design.
fn choose_tool(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    if c.tools.is_empty() {
        host.show([Field::hint("manufacture_no_tool", tr!(app, "manufacture.no_tool_to_pick"))]);
    } else {
        let labels: Vec<String> = c.tools.iter().map(|tool| c.tool_label(app, tool)).collect();
        let shown: Vec<&str> = labels.iter().map(String::as_str).collect();
        let before = c.chosen;
        host.show([Field::choice("manufacture_tool", tr!(app, "manufacture.tool"), &mut c.chosen, &shown)]);
        if c.chosen != before {
            c.fill_from_tool();
        }
        if c.kind != OpKind::Rough {
            preset_rows(app, host, c);
        }
        if let Some(tool) = c.tools.get(c.chosen) {
            if tool.replaces {
                let warning = tr!(app, "manufacture.replaces_design_tool", number = &tool.number().to_string());
                host.show([Field::warning("manufacture_replaces", &warning)]);
            } else if tool.library {
                host.show([Field::hint("manufacture_copies", tr!(app, "manufacture.copied_into_design"))]);
            }
        }
    }
    false
}

fn tool_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    choose_tool(app, host, c);
    let (diameter, flutes) = c.tool_size();
    let catalog = c.catalog_fz();
    if c.kind == OpKind::Contour {
        c.leads.link_rz(&mut c.cut, diameter, flutes, catalog);
    } else {
        c.cut.update(diameter, flutes);
    }
    if c.kind == OpKind::Tap {
        return tap_cutting_page(app, host, c, diameter, flutes);
    }
    let calculated = tr!(app, "manufacture.calculated");
    let label = |text: &str, cell: &crate::cutting_fields::Cell| if cell.computed() { format!("{text} ({calculated})") } else { text.to_owned() };
    let labels = [
        label(tr!(app, "manufacture.cutting_speed"), &c.cut.vc),
        label(tr!(app, "manufacture.feed_per_tooth"), &c.cut.fz),
        label(tr!(app, "manufacture.spindle"), &c.cut.n),
        label(tr!(app, "manufacture.feed"), &c.cut.vf),
    ];
    // The machine of the setup limits the spindle: say so, never change the value.
    let limit = c
        .setup_machine(app)
        .and_then(|id| app.manufacture.machines.iter().find(|m| m["id"].as_str() == Some(id.as_str())).and_then(|m| m["max_spindle_rpm"].as_f64()));
    let spindle = c.cut.spindle(diameter, flutes);
    let too_fast = limit
        .zip(spindle)
        .filter(|(max, n)| n > max)
        .map(|(max, n)| tr!(app, "manufacture.spindle_above_machine", n = &format!("{n:.0}"), max = &format!("{max:.0}")));
    // More feed per tooth than the tool's catalog value: typed by hand, it is only said.
    let above = (c.kind == OpKind::Contour)
        .then(|| number(&c.cut.fz.text).zip(catalog).filter(|(fz, max)| *fz > max * 1.001))
        .flatten()
        .map(|(fz, max)| tr!(app, "manufacture.fz_above_catalog", fz = &fz.to_string(), max = &max.to_string()));
    // What a roughness asks for is held to that value, or said to be unchecked without one.
    let asked = (c.kind == OpKind::Contour)
        .then(|| number(&c.leads.rz).zip(diameter).and_then(|(um, d)| solidcraft_machining::feed_for_roughness(um / 1000.0, d)))
        .flatten();
    let held = match (asked, catalog) {
        (Some(fz), Some(max)) if fz > max * 1.001 && above.is_none() => Some(tr!(app, "manufacture.rz_limited", max = &max.to_string()).to_owned()),
        (Some(_), None) => Some(tr!(app, "manufacture.rz_no_catalog").to_owned()),
        _ => None,
    };
    let detail = c.detail;
    let mut fields = vec![
        Field::expr("manufacture_cutting_speed", &labels[0], &mut c.cut.vc.text, "m/min"),
        Field::expr("manufacture_feed_per_tooth", &labels[1], &mut c.cut.fz.text, "mm"),
    ];
    if detail {
        fields.push(Field::expr("manufacture_spindle", &labels[2], &mut c.cut.n.text, "rpm"));
        fields.push(Field::expr("manufacture_feed", &labels[3], &mut c.cut.vf.text, "mm/min"));
    }
    if c.kind == OpKind::Contour && detail {
        fields.insert(2, Field::expr("manufacture_rz", tr!(app, "manufacture.rz"), &mut c.leads.rz, "µm").with_help(tr!(app, "manufacture.rz_help")));
    }
    if let Some(note) = &held {
        fields.push(Field::warning("manufacture_rz_limit", note));
    }
    if let Some(warning) = &above {
        fields.push(Field::warning("manufacture_feed_above_catalog", warning));
    }
    if let Some(warning) = &too_fast {
        fields.push(Field::warning("manufacture_spindle_limit", warning));
    }
    if c.kind != OpKind::Drill && detail {
        fields.push(Field::expr("manufacture_plunge_feed", tr!(app, "manufacture.plunge_feed"), &mut c.plunge_feed, "mm/min"));
    }
    if c.kind.takes_auto_feed() {
        fields.push(
            Field::toggle("manufacture_auto_feed", tr!(app, "manufacture.auto_feed"), &mut c.auto_feed)
                .with_help(tr!(app, "manufacture.auto_feed_help")),
        );
    }
    let shown = host.show(fields);
    let machine = c.setup_machine(app);
    coolant_rows(app, host, machine.as_deref(), &mut c.coolant) | shown
}

/// The coolant a tool or preset holds: `true`, `false` or a kind's key; none when it says nothing.
pub(crate) fn json_coolant(v: &serde_json::Value) -> Option<Coolant> {
    serde_json::from_value::<Coolant>(v.clone()).ok()
}

/// The words for a coolant in the operation's list.
pub(crate) fn coolant_name(app: &SolveApp, coolant: Coolant) -> &str {
    match coolant {
        Coolant::Off => tr!(app, "manufacture.coolant_off"),
        Coolant::Water => tr!(app, "manufacture.coolant_water"),
        Coolant::WaterThrough => tr!(app, "manufacture.coolant_water_through"),
        Coolant::Air => tr!(app, "manufacture.coolant_air"),
        Coolant::AirThrough => tr!(app, "manufacture.coolant_air_through"),
        Coolant::HighPressure => tr!(app, "manufacture.coolant_high_pressure"),
        Coolant::HighPressureThrough => tr!(app, "manufacture.coolant_high_pressure_through"),
    }
}

/// What the setup's machine offers as coolant: "off" and the kinds it has. A setup without a
/// machine (or one the list does not know) says nothing about it, so every kind is offered.
pub(crate) fn offered_coolants(app: &SolveApp, machine: Option<&str>) -> Vec<Coolant> {
    let known = machine.and_then(|id| app.manufacture.machines.iter().find(|m| m["id"].as_str() == Some(id)));
    match known {
        Some(m) => serde_json::from_value::<Coolants>(m["coolants"].clone()).unwrap_or_default().offered(),
        None => Coolant::ALL.to_vec(),
    }
}

/// The coolant row: a list of what the machine has, and a warning when the operation holds a
/// coolant the machine lacks (the choice stays visible; the program is then milled with the next kind
/// the machine has or without coolant).
pub(crate) fn coolant_rows(app: &SolveApp, host: &mut impl ToolBody, machine: Option<&str>, coolant: &mut Coolant) -> bool {
    let mut kinds = offered_coolants(app, machine);
    let missing = !kinds.contains(coolant);
    if missing {
        kinds.push(*coolant);
    }
    let names: Vec<&str> = kinds.iter().map(|k| coolant_name(app, *k)).collect();
    let mut at = kinds.iter().position(|k| k == coolant).unwrap_or(0);
    let before = at;
    let label = tr!(app, "manufacture.coolant");
    let warning = missing.then(|| tr!(app, "manufacture.coolant_unavailable", name = coolant_name(app, *coolant)).to_owned());
    let mut fields = vec![Field::choice("manufacture_coolant", label, &mut at, &names)];
    if let Some(w) = &warning {
        fields.push(Field::warning("manufacture_coolant_missing", w));
    }
    let entered = host.show(fields);
    if let Some(k) = kinds.get(at) {
        *coolant = *k;
    }
    entered | (at != before)
}

/// The cutting data of a tap: the cutting speed and the spindle speed work each other out; the
/// feed is not free, it is the pitch times the spindle speed.
fn tap_cutting_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation, diameter: Option<f64>, flutes: Option<u32>) -> bool {
    let calculated = tr!(app, "manufacture.calculated");
    let label = |text: &str, cell: &crate::cutting_fields::Cell| if cell.computed() { format!("{text} ({calculated})") } else { text.to_owned() };
    let labels = [label(tr!(app, "manufacture.cutting_speed"), &c.cut.vc), label(tr!(app, "manufacture.spindle"), &c.cut.n)];
    let pitch = c.tools.get(c.chosen).and_then(|t| t.real("pitch"));
    let spindle = c.cut.spindle(diameter, flutes);
    let feed = pitch.zip(spindle).map(|(p, n)| format!("{} mm/min", (p * n * 100.0).round() / 100.0));
    let pitch_text = pitch.map(|p| format!("{p} mm")).unwrap_or_else(|| "-".into());
    let feed_text = feed.unwrap_or_else(|| "-".into());
    let fields = vec![
        Field::expr("manufacture_cutting_speed", &labels[0], &mut c.cut.vc.text, "m/min"),
        Field::expr("manufacture_spindle", &labels[1], &mut c.cut.n.text, "rpm"),
        Field::value("manufacture_pitch", tr!(app, "manufacture.pitch"), &pitch_text),
        Field::value("manufacture_tap_feed", tr!(app, "manufacture.tap_feed"), &feed_text),
    ];
    let shown = host.show(fields);
    let machine = c.setup_machine(app);
    coolant_rows(app, host, machine.as_deref(), &mut c.coolant) | shown
}

/// The body and point of each face picked into input `index`.
pub(crate) fn picked(inputs: &[SelInput], index: usize) -> Vec<(String, [f64; 3])> {
    crate::selection::items(inputs, index)
        .iter()
        .filter_map(|sel| match sel {
            Sel::Face { body, point, .. } => Some((body.clone(), [point.x, point.y, point.z])),
            _ => None,
        })
        .collect()
}

/// The edges picked in input `index`: the body and the middle of each edge.
pub(crate) fn picked_edges(inputs: &[SelInput], index: usize) -> Vec<(String, [f64; 3])> {
    crate::selection::items(inputs, index)
        .iter()
        .filter_map(|sel| match sel {
            Sel::Edge { body, point, .. } => Some((body.clone(), [point.x, point.y, point.z])),
            _ => None,
        })
        .collect()
}

/// Recognise the holes the picks select again, when the design or the picks changed.
fn refresh_holes(app: &SolveApp, c: &mut Operation, main: usize, add: Option<usize>, remove: Option<usize>, inputs: &[SelInput]) {
    let same = c.drill.same_diameter;
    let mut seeds: Vec<(String, [f64; 3], bool)> = picked(inputs, main).into_iter().map(|(b, p)| (b, p, same)).collect();
    if let Some(add) = add {
        seeds.extend(picked(inputs, add).into_iter().map(|(b, p)| (b, p, false)));
    }
    let exclude = remove.map(|i| picked(inputs, i)).unwrap_or_default();
    let tolerance = number(&c.drill.tolerance).filter(|t| *t >= 0.0).unwrap_or(0.01);
    let key = format!("{}|{seeds:?}|{exclude:?}|{:?}|{tolerance}", app.session.revision, c.drill.excluded);
    if c.drill.holes.as_ref().is_some_and(|h| h.key == key) {
        return;
    }
    let rows = match solidcraft_engine::cmd::hole_selection(&app.session, &c.setup, &seeds, &exclude, &c.drill.excluded, tolerance) {
        Ok(found) => found
            .into_iter()
            .map(|h| HoleRow {
                diameter: h.diameter,
                depth: h.depth,
                through: h.through,
                kind: h.kind,
                work: h.position_work,
                position: h.position,
                reachable: h.reachable,
                reason: h.reason,
                selected: h.selected,
            })
            .collect(),
        Err(_) => Vec::new(),
    };
    c.drill.holes = Some(HoleList { key, rows });
}

/// The holes selected so far, as the rows of the Geometry page.
fn hole_report(app: &SolveApp, c: &Operation) -> Vec<String> {
    let Some(list) = &c.drill.holes else { return Vec::new() };
    let chosen: Vec<&HoleRow> = list.rows.iter().filter(|r| r.selected).collect();
    let mut out = Vec::new();
    if chosen.is_empty() {
        return out;
    }
    out.push(tr!(app, "manufacture.holes_selected", n = &chosen.len().to_string()).to_owned());
    for (i, h) in chosen.iter().enumerate() {
        if i >= 12 {
            out.push(tr!(app, "manufacture.holes_more", n = &(chosen.len() - 12).to_string()).to_owned());
            break;
        }
        let through = if h.through { tr!(app, "manufacture.through") } else { tr!(app, "manufacture.blind") };
        out.push(
            tr!(
                app,
                "manufacture.hole_row",
                d = &format!("{:.2}", h.diameter),
                depth = &format!("{:.2}", h.depth),
                through = through,
                x = &format!("{:.2}", h.work[0]),
                y = &format!("{:.2}", h.work[1])
            )
            .to_owned(),
        );
    }
    out
}

/// The holes of the seed's diameter that cannot be reached, with the first reason.
fn unreachable_note(app: &SolveApp, c: &Operation) -> Option<String> {
    let list = c.drill.holes.as_ref()?;
    let diameter = list.rows.iter().find(|r| r.selected)?.diameter;
    let tolerance = number(&c.drill.tolerance).unwrap_or(0.01);
    let lost: Vec<&HoleRow> = list.rows.iter().filter(|r| !r.reachable && (r.diameter - diameter).abs() <= tolerance).collect();
    let reason = lost.first()?.reason.clone().unwrap_or_default();
    Some(tr!(app, "manufacture.holes_unreachable", n = &lost.len().to_string(), reason = &reason).to_owned())
}

fn hole_page(
    app: &SolveApp,
    host: &mut impl ToolBody,
    c: &mut Operation,
    inputs: &[SelInput],
    main: usize,
    add: Option<usize>,
    remove: Option<usize>,
) -> bool {
    refresh_holes(app, c, main, add, remove, inputs);
    let diameter = c.drill.holes.as_ref().and_then(|h| h.rows.iter().find(|r| r.selected)).map(|r| r.diameter);
    let same_label = match diameter {
        Some(d) => tr!(app, "manufacture.same_diameter_of", d = &format!("{d:.2}")).to_owned(),
        None => tr!(app, "manufacture.same_diameter").to_owned(),
    };
    let report = hole_report(app, c);
    let note = unreachable_note(app, c);
    let ids: Vec<String> = (0..report.len()).map(|i| format!("manufacture_hole_{i}")).collect();
    let mut restore = false;
    let excluded_text = tr!(app, "manufacture.holes_left_out", n = &c.drill.excluded.len().to_string()).to_owned();
    let mut fields = Vec::new();
    if picked(inputs, main).is_empty() {
        fields.push(Field::hint("manufacture_pick_holes", tr!(app, "manufacture.pick_holes")));
    }
    fields.push(Field::toggle("manufacture_same_diameter", &same_label, &mut c.drill.same_diameter));
    fields.push(Field::expr("manufacture_hole_tolerance", tr!(app, "manufacture.hole_tolerance"), &mut c.drill.tolerance, ""));
    for (id, row) in ids.iter().zip(&report) {
        fields.push(Field::hint(id, row));
    }
    if let Some(note) = &note {
        fields.push(Field::warning("manufacture_holes_unreachable", note));
    }
    if !c.drill.excluded.is_empty() {
        fields.push(Field::hint("manufacture_holes_left_out", &excluded_text));
        fields.push(Field::action("manufacture_restore_holes", tr!(app, "manufacture.restore_holes"), true, &mut restore));
    }
    let entered = host.show(fields);
    if restore {
        c.drill.excluded.clear();
    }
    entered
}

/// The `limit` the picks make: planar faces, or the profiles or curves of one sketch; `None` without a pick.
pub(crate) fn limit_params(app: &SolveApp, c: &Operation, inputs: &[SelInput]) -> Result<Option<Value>, String> {
    let at = limit_at(inputs);
    let faces: Vec<Value> = picked(inputs, at).into_iter().map(|(body, at)| json!({"body": body, "at": at})).collect();
    let mut sketches: Vec<u64> = Vec::new();
    let mut profiles: Vec<usize> = Vec::new();
    let mut curves: Vec<String> = Vec::new();
    for item in crate::selection::items(inputs, at) {
        let sketch = match item {
            Sel::Profile { sketch, index } => {
                profiles.push(*index);
                *sketch
            }
            Sel::ExternalSketchCurve { sketch, id } | Sel::SketchCurve { id, sketch: Some(sketch) } => {
                curves.push(id.clone());
                *sketch
            }
            _ => continue,
        };
        if !sketches.contains(&sketch) {
            sketches.push(sketch);
        }
    }
    if faces.is_empty() && sketches.is_empty() {
        return Ok(None);
    }
    let open: Vec<Value> = picked_edges(inputs, at + 1).into_iter().map(|(body, at)| json!({"body": body, "at": at})).collect();
    let mut limit = json!({"tool": LIMIT_TOOLS.get(c.limit_tool).copied().unwrap_or("inside"), "open": open});
    if sketches.is_empty() {
        limit["faces"] = json!(faces);
        return Ok(Some(limit));
    }
    if !faces.is_empty() || sketches.len() > 1 || (!profiles.is_empty() && !curves.is_empty()) {
        return Err(tr!(app, "manufacture.limit_one_source").to_owned());
    }
    limit["sketch"] = json!(sketches[0]);
    if curves.is_empty() {
        profiles.sort_unstable();
        profiles.dedup();
        limit["profiles"] = json!(profiles);
    } else {
        curves.sort();
        curves.dedup();
        limit["profiles"] = json!([{"curves": curves}]);
    }
    Ok(Some(limit))
}

/// The tool's place at the limit, once faces of the limit are picked.
fn limit_rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation, inputs: &[SelInput]) -> bool {
    if picked(inputs, limit_at(inputs)).is_empty() {
        return false;
    }
    let labels = [tr!(app, "manufacture.limit_tool_inside"), tr!(app, "manufacture.limit_tool_center"), tr!(app, "manufacture.limit_tool_outside")];
    host.show([Field::choice("manufacture_limit_tool", tr!(app, "manufacture.limit_tool"), &mut c.limit_tool, &labels)
        .with_help(tr!(app, "manufacture.limit_help"))])
}

fn geometry_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation, inputs: &[SelInput]) -> bool {
    if c.kind.drills() {
        return hole_page(app, host, c, inputs, 0, Some(1), Some(2));
    }
    if c.kind == OpKind::Thread {
        if !c.thread.external {
            return hole_page(app, host, c, inputs, 0, Some(1), Some(2));
        }
        // No holes to mark in the view.
        c.drill.holes = None;
        if picked(inputs, 0).is_empty() {
            return host.show([Field::hint("manufacture_pick_bosses", tr!(app, "manufacture.thread.pick_bosses"))]);
        }
        return false;
    }
    if c.kind == OpKind::Chamfer {
        let mut entered = false;
        let sides = [tr!(app, "manufacture.outside_edges"), tr!(app, "manufacture.inside_edges")];
        entered |= host.show([Field::choice("manufacture_side", tr!(app, "manufacture.side"), &mut c.side, &sides)]);
        if !picked(inputs, 1).is_empty() {
            entered |= hole_page(app, host, c, inputs, 1, None, None);
        } else if picked(inputs, 0).is_empty() {
            entered |= host.show([Field::hint("manufacture_pick_chamfer", tr!(app, "manufacture.pick_chamfer"))]);
        }
        return entered;
    }
    let mut fields = Vec::new();
    if c.kind == OpKind::Face {
        let modes = [tr!(app, "manufacture.mode_stock"), tr!(app, "manufacture.mode_faces")];
        let mut mode = usize::from(!c.from_stock);
        let entered = host.show([Field::choice("manufacture_face_mode", tr!(app, "manufacture.region"), &mut mode, &modes)]);
        if c.from_stock != (mode == 0) {
            c.from_stock = mode == 0;
            c.heights.face_region(c.from_stock);
        }
        fields.push(
            Field::expr("manufacture_overrun", tr!(app, "manufacture.overrun"), &mut c.overrun, "").with_help(tr!(app, "manufacture.overrun_help")),
        );
        if !c.from_stock && inputs.first().is_none_or(|input| input.items.is_empty()) {
            fields.push(Field::hint("manufacture_pick_faces", tr!(app, "manufacture.pick_faces")));
        }
        return host.show(fields) | entered;
    }
    let edges = c.kind.takes_edges() && !picked_edges(inputs, 1).is_empty();
    if inputs.first().is_none_or(|input| input.items.is_empty()) && !edges {
        fields.push(Field::hint("manufacture_pick_faces", tr!(app, "manufacture.pick_faces_or_edges")));
    }
    if c.kind.takes_edges() {
        fields.push(Field::hint("manufacture_contour_pick_help", tr!(app, "manufacture.contour_pick_help")));
    }
    let sides = [tr!(app, "manufacture.outside"), tr!(app, "manufacture.inside"), tr!(app, "manufacture.on")];
    let auto_sides = [sides[0], sides[1], sides[2], tr!(app, "manufacture.side_auto")];
    let path_sides = [tr!(app, "manufacture.side_left"), tr!(app, "manufacture.side_right"), tr!(app, "manufacture.on")];
    // Faces know no Auto: it stays in the window for edges, and shows as outside here.
    let mut face_side = if c.side == SIDE_AUTO { 0 } else { c.side };
    let face_before = face_side;
    if c.kind == OpKind::Contour {
        if edges {
            let on = c.side == 2;
            fields.push(
                Field::choice("manufacture_side", tr!(app, "manufacture.side"), &mut c.side, &auto_sides)
                    .with_help(tr!(app, "manufacture.side_auto_help")),
            );
            // Only "on" the path follows the picked direction: left or right of it.
            if on {
                fields.push(
                    Field::choice("manufacture_path_side", tr!(app, "manufacture.path_side"), &mut c.leads.path_side, &path_sides)
                        .with_help(tr!(app, "manufacture.path_side_help")),
                );
            }
        } else {
            fields.push(Field::choice("manufacture_side", tr!(app, "manufacture.side"), &mut face_side, &sides));
        }
    }
    let entered = host.show(fields);
    if face_side != face_before {
        c.side = face_side;
    }
    entered
}

fn face_steps_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    let (diameter, _) = c.tool_size();
    let shown = number(&c.stepover_pct).zip(diameter).map(|(pct, d)| tr!(app, "manufacture.stepover_is", mm = &format!("{:.2}", pct / 100.0 * d)));
    let mut fields = vec![
        Field::expr("manufacture_stepover", tr!(app, "manufacture.stepover"), &mut c.stepover_pct, "%")
            .with_help(tr!(app, "manufacture.stepover_help")),
    ];
    if let Some(shown) = &shown {
        fields.push(Field::hint("manufacture_stepover_mm", shown));
    }
    fields.push(
        Field::expr("manufacture_stepdown", tr!(app, "manufacture.stepdown"), &mut c.stepdown, "").with_help(tr!(app, "manufacture.stepdown_help")),
    );
    fields.push(
        Field::expr("manufacture_finish_stepdown", tr!(app, "manufacture.finish_stepdown"), &mut c.finish_stepdown, "")
            .with_help(tr!(app, "manufacture.finish_stepdown_help")),
    );
    fields.push(Field::expr("manufacture_stock", tr!(app, "manufacture.stock_to_leave"), &mut c.stock_to_leave, ""));
    host.show(fields)
}

fn face_options_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    let directions = [tr!(app, "manufacture.climb"), tr!(app, "manufacture.conventional")];
    let strategies = [tr!(app, "manufacture.strategy_zigzag"), tr!(app, "manufacture.strategy_one_way"), tr!(app, "manufacture.strategy_spiral")];
    let mut fields = vec![Field::choice("manufacture_strategy", tr!(app, "manufacture.strategy"), &mut c.strategy, &strategies)];
    fields.push(
        Field::expr("manufacture_angle", tr!(app, "manufacture.pass_angle"), &mut c.angle, "").with_help(tr!(app, "manufacture.pass_angle_help")),
    );
    fields.push(
        Field::binary("manufacture_direction", tr!(app, "manufacture.direction"), &mut c.conventional, directions)
            .with_help(tr!(app, "manufacture.face_direction_help")),
    );
    host.show(fields)
}

/// The drilling cycle and its steps: peck depth, chip break, dwell.
fn drill_steps_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    let cycles = [
        tr!(app, "manufacture.cycle_drill"),
        tr!(app, "manufacture.cycle_dwell"),
        tr!(app, "manufacture.cycle_peck"),
        tr!(app, "manufacture.cycle_chip_break"),
        tr!(app, "manufacture.cycle_bore"),
    ];
    let tapping = c.kind == OpKind::Tap;
    let d = &mut c.drill;
    let cycle = if tapping { "tap" } else { CYCLES.get(d.cycle).copied().unwrap_or("drill") };
    let mut fields = Vec::new();
    if tapping {
        fields.push(Field::hint("manufacture_cycle_tap", tr!(app, "manufacture.cycle_tap")));
    } else {
        fields.push(Field::choice("manufacture_cycle", tr!(app, "manufacture.cycle"), &mut d.cycle, &cycles));
    }
    if matches!(cycle, "peck" | "chip_break") {
        fields.push(Field::expr("manufacture_peck", tr!(app, "manufacture.peck"), &mut d.peck, "").with_help(tr!(app, "manufacture.peck_help")));
    }
    if cycle == "chip_break" {
        fields.push(
            Field::expr("manufacture_chip_retract", tr!(app, "manufacture.chip_retract"), &mut d.chip_retract, "")
                .with_help(tr!(app, "manufacture.chip_retract_help")),
        );
    }
    if matches!(cycle, "dwell" | "tap" | "bore") {
        fields.push(Field::expr("manufacture_dwell", tr!(app, "manufacture.dwell"), &mut d.dwell, "s").with_help(tr!(app, "manufacture.dwell_help")));
    }
    host.show(fields)
}

/// How deep the holes go and in which order they are drilled.
fn drill_options_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    let modes = [
        tr!(app, "manufacture.depth_bottom"),
        tr!(app, "manufacture.depth_full"),
        tr!(app, "manufacture.depth_through"),
        tr!(app, "manufacture.depth_fixed"),
    ];
    let d = &mut c.drill;
    let mode = d.depth_mode;
    let mut fields = Vec::new();
    fields.push(Field::choice("manufacture_depth_mode", tr!(app, "manufacture.depth_mode"), &mut d.depth_mode, &modes));
    match mode {
        2 => fields.push(
            Field::expr("manufacture_breakthrough", tr!(app, "manufacture.breakthrough"), &mut d.breakthrough, "")
                .with_help(tr!(app, "manufacture.breakthrough_help")),
        ),
        3 => fields.push(Field::expr("manufacture_fixed_depth", tr!(app, "manufacture.fixed_depth"), &mut d.depth, "")),
        _ => {}
    }
    fields.push(
        Field::toggle("manufacture_order", tr!(app, "manufacture.order_holes"), &mut d.order).with_help(tr!(app, "manufacture.order_holes_help")),
    );
    fields.push(
        Field::toggle("manufacture_return_to_r", tr!(app, "manufacture.return_to_r"), &mut d.return_to_r)
            .with_help(tr!(app, "manufacture.return_to_r_help")),
    );
    fields.push(
        Field::toggle("manufacture_expanded", tr!(app, "manufacture.expanded"), &mut d.expanded).with_help(tr!(app, "manufacture.expanded_help")),
    );
    host.show(fields)
}

/// What the chamfer comes to with the chosen tool: where the tip goes and how far the axis runs
/// from the edge; a warning when the tool cannot make it or its angle differs from the wanted one.
fn chamfer_notes(app: &SolveApp, c: &Operation) -> (Option<String>, Option<String>) {
    let Some(tool) = c.tools.get(c.chosen).and_then(|t| serde_json::from_value::<solidcraft_machining::Tool>(t.tool.clone()).ok()) else {
        return (None, None);
    };
    let (Some(width), Some(offset)) = (number(&c.chamfer.width), number(&c.chamfer.tip_offset)) else { return (None, None) };
    let params =
        solidcraft_machining::ChamferParams { width, tip_offset: offset, side: solidcraft_machining::Side::Outside, climb: true, tolerance: 0.01 };
    let half = tool.tip_angle.unwrap_or(90.0) * 0.5;
    let wanted = number(&c.chamfer.angle);
    let mut warning = wanted
        .filter(|w| (w - half).abs() > 0.5)
        .map(|w| tr!(app, "manufacture.chamfer_angle_differs", tool = &format!("{half:.1}"), wanted = &format!("{w:.1}")).to_owned());
    match solidcraft_machining::chamfer_plan(&tool, &params, 0.0) {
        Ok(plan) => (
            Some(
                tr!(
                    app,
                    "manufacture.chamfer_plan",
                    z = &format!("{:.3}", plan.tip_z),
                    offset = &format!("{:.3}", plan.offset),
                    depth = &format!("{:.3}", plan.depth)
                )
                .to_owned(),
            ),
            warning,
        ),
        Err(e) => {
            warning = Some(e.to_string());
            (None, warning)
        }
    }
}

fn chamfer_steps_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    let before = c.chamfer.deburr;
    let mut entered = host.show([
        Field::toggle("manufacture_deburr", tr!(app, "manufacture.deburr"), &mut c.chamfer.deburr).with_help(tr!(app, "manufacture.deburr_help"))
    ]);
    if c.chamfer.deburr && !before {
        c.chamfer.width = "0.3 mm".into();
        c.chamfer.tip_offset = "0 mm".into();
    }
    let (plan, warning) = chamfer_notes(app, c);
    let mut fields = vec![
        Field::expr("manufacture_chamfer_width", tr!(app, "manufacture.chamfer_width"), &mut c.chamfer.width, "")
            .with_help(tr!(app, "manufacture.chamfer_width_help")),
        Field::expr("manufacture_tip_offset", tr!(app, "manufacture.tip_offset"), &mut c.chamfer.tip_offset, "")
            .with_help(tr!(app, "manufacture.tip_offset_help")),
        Field::expr("manufacture_chamfer_angle", tr!(app, "manufacture.chamfer_angle"), &mut c.chamfer.angle, "")
            .with_help(tr!(app, "manufacture.chamfer_angle_help")),
    ];
    if let Some(plan) = &plan {
        fields.push(Field::hint("manufacture_chamfer_plan", plan));
    }
    if let Some(warning) = &warning {
        fields.push(Field::warning("manufacture_chamfer_warning", warning));
    }
    entered |= host.show(fields);
    entered
}

fn chamfer_options_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    let directions = [tr!(app, "manufacture.climb"), tr!(app, "manufacture.conventional")];
    host.show([
        Field::binary("manufacture_direction", tr!(app, "manufacture.direction"), &mut c.conventional, directions),
        Field::expr("manufacture_tolerance", tr!(app, "manufacture.tolerance"), &mut c.tolerance, ""),
    ])
}

/// The approach, departure and compensation rows of a contour window.
fn lead_fields(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    let kinds = [tr!(app, "manufacture.lead_none"), tr!(app, "manufacture.lead_linear"), tr!(app, "manufacture.lead_arc")];
    let comps = [tr!(app, "manufacture.comp_tool"), tr!(app, "manufacture.comp_control")];
    let l = &mut c.leads;
    let (ki, ko, sep) = (l.kind_in, l.kind_out, l.separate);
    let mut comp = usize::from(l.control);
    let mut fields = vec![
        Field::choice("manufacture_comp", tr!(app, "manufacture.compensation"), &mut comp, &comps)
            .with_help(tr!(app, "manufacture.compensation_help")),
    ];
    fields.push(Field::choice("manufacture_lead_in", tr!(app, "manufacture.lead_in"), &mut l.kind_in, &kinds));
    if ki != 0 {
        let size = if ki == 2 { tr!(app, "manufacture.lead_radius") } else { tr!(app, "manufacture.lead_length") };
        fields.push(Field::expr("manufacture_lead_in_size", size, &mut l.size_in, ""));
        if ki == 2 {
            fields.push(
                Field::expr("manufacture_lead_in_ext", tr!(app, "manufacture.lead_extension"), &mut l.extension_in, "")
                    .with_help(tr!(app, "manufacture.lead_extension_help")),
            );
        }
    }
    fields.push(Field::toggle("manufacture_lead_separate", tr!(app, "manufacture.lead_separate"), &mut l.separate));
    if sep {
        fields.push(Field::choice("manufacture_lead_out", tr!(app, "manufacture.lead_out"), &mut l.kind_out, &kinds));
        if ko != 0 {
            let size = if ko == 2 { tr!(app, "manufacture.lead_radius") } else { tr!(app, "manufacture.lead_length") };
            fields.push(Field::expr("manufacture_lead_out_size", size, &mut l.size_out, ""));
            if ko == 2 {
                fields.push(
                    Field::expr("manufacture_lead_out_ext", tr!(app, "manufacture.lead_extension"), &mut l.extension_out, "")
                        .with_help(tr!(app, "manufacture.lead_extension_help")),
                );
            }
        }
    }
    fields.push(
        Field::expr("manufacture_overlap", tr!(app, "manufacture.overlap"), &mut l.overlap, "").with_help(tr!(app, "manufacture.overlap_help")),
    );
    let entered = host.show(fields);
    l.control = comp == 1;
    entered
}

/// The steps of the plain operations: depth and width of a cut, the stock left.
fn steps_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    match c.kind {
        k if k.drills() => return drill_steps_page(app, host, c),
        OpKind::Chamfer => return chamfer_steps_page(app, host, c),
        OpKind::Face => return face_steps_page(app, host, c),
        OpKind::Thread => return threading::steps_page(app, host, c),
        _ => {}
    }
    let mut fields = vec![
        Field::expr("manufacture_stepdown", tr!(app, "manufacture.stepdown"), &mut c.stepdown, "").with_help(tr!(app, "manufacture.stepdown_help")),
    ];
    if c.kind.takes_stepover() {
        fields.push(
            Field::expr("manufacture_stepover", tr!(app, "manufacture.stepover"), &mut c.stepover, "")
                .with_help(tr!(app, "manufacture.stepover_help")),
        );
    }
    fields.push(Field::expr("manufacture_stock", tr!(app, "manufacture.stock_radial"), &mut c.stock_to_leave, "0 mm"));
    if !c.detail {
        return host.show(fields);
    }
    fields.push(
        Field::expr("manufacture_stock_axial", tr!(app, "manufacture.stock_axial"), &mut c.stock_axial, "0 mm")
            .with_help(tr!(app, "manufacture.stock_axial_help")),
    );
    if c.kind == OpKind::Contour {
        let l = &mut c.leads;
        let several = number(&l.passes).is_some_and(|n| n > 1.0);
        let springs = number(&l.spring_passes).is_some_and(|n| n > 0.0);
        fields.push(
            Field::expr("manufacture_side_passes", tr!(app, "manufacture.side_passes"), &mut l.passes, "")
                .with_help(tr!(app, "manufacture.side_passes_help")),
        );
        if several {
            fields.push(
                Field::expr("manufacture_pass_step", tr!(app, "manufacture.pass_step"), &mut l.pass_step, tr!(app, "manufacture.automatic"))
                    .with_help(tr!(app, "manufacture.pass_step_help")),
            );
            fields.push(
                Field::expr("manufacture_finish_allowance", tr!(app, "manufacture.finish_allowance"), &mut l.finish_allowance, "")
                    .with_help(tr!(app, "manufacture.finish_allowance_help")),
            );
            fields.push(
                Field::toggle("manufacture_connect_passes", tr!(app, "manufacture.connect_passes"), &mut l.connect_passes)
                    .with_help(tr!(app, "manufacture.connect_passes_help")),
            );
        }
        fields.push(
            Field::expr("manufacture_spring_passes", tr!(app, "manufacture.spring_passes"), &mut l.spring_passes, "")
                .with_help(tr!(app, "manufacture.spring_passes_help")),
        );
        if springs {
            fields.push(
                Field::expr("manufacture_spring_feed", tr!(app, "manufacture.spring_feed"), &mut l.spring_feed, tr!(app, "manufacture.automatic"))
                    .with_help(tr!(app, "manufacture.spring_feed_help")),
            );
        }
    }
    host.show(fields)
}

fn options_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    if c.kind.drills() {
        return drill_options_page(app, host, c);
    }
    if c.kind == OpKind::Chamfer {
        return chamfer_options_page(app, host, c);
    }
    if c.kind == OpKind::Face {
        return face_options_page(app, host, c);
    }
    if c.kind == OpKind::Thread {
        return threading::options_page(app, host, c);
    }
    let directions = [tr!(app, "manufacture.climb"), tr!(app, "manufacture.conventional")];
    let mut fields = vec![Field::binary("manufacture_direction", tr!(app, "manufacture.direction"), &mut c.conventional, directions)];
    if c.kind.takes_ramp() && c.detail {
        fields.push(
            Field::expr("manufacture_ramp", tr!(app, "manufacture.ramp_angle"), &mut c.ramp_angle, "")
                .with_help(tr!(app, "manufacture.ramp_angle_help")),
        );
    }
    if c.detail {
        fields.push(Field::expr("manufacture_tolerance", tr!(app, "manufacture.tolerance"), &mut c.tolerance, "0.01 mm"));
    }
    if matches!(c.kind, OpKind::Pocket | OpKind::Adaptive) {
        fields.push(
            Field::toggle("manufacture_outside", tr!(app, "manufacture.clear_outside"), &mut c.outside)
                .with_help(tr!(app, "manufacture.clear_outside_help")),
        );
    }
    let mut entered = host.show(fields);
    if c.kind == OpKind::Contour && c.detail {
        entered |= lead_fields(app, host, c);
    }
    entered
}

/// An empty detail field is the automatic value: `default` stands in for it.
pub(crate) fn or_value(text: &str, default: &str) -> String {
    if text.trim().is_empty() { default.to_owned() } else { text.to_owned() }
}

/// The depth per pass: what was typed, else the tool's own (what roughing works out for it).
pub(crate) fn stepdown_or_auto(c: &Operation) -> String {
    if !c.stepdown.trim().is_empty() {
        return c.stepdown.clone();
    }
    let tool = c.tools.get(c.chosen).and_then(|t| serde_json::from_value::<solidcraft_machining::Tool>(t.tool.clone()).ok());
    let depth = tool.map(|t| solidcraft_machining::rough_stepdown(&t, c.material.as_ref().map(|m| m.0.as_str())));
    mm(depth.unwrap_or(1.0))
}

/// The commands OK runs: copy a library tool into the design, then make the operation (or replace
/// the one of that name).
pub fn commands(app: &SolveApp, c: &Operation, inputs: &[SelInput]) -> Result<Vec<(String, Value)>, String> {
    let tool = c.tools.get(c.chosen).ok_or_else(|| tr!(app, "manufacture.no_tool_to_pick").to_owned())?;
    if c.kind == OpKind::Thread {
        return thread_commands(app, c, inputs, tool);
    }
    let faces: Vec<Value> = if c.kind.drills() || c.on_part() {
        Vec::new()
    } else {
        picked(inputs, 0).into_iter().map(|(body, at)| json!({"body": body, "at": at})).collect()
    };
    let edges: Vec<Value> = if c.kind.takes_edges() && !c.on_part() {
        picked_edges(inputs, 1).into_iter().map(|(body, at)| json!({"body": body, "at": at})).collect()
    } else {
        Vec::new()
    };
    if !edges.is_empty() && !faces.is_empty() {
        return Err(tr!(app, "manufacture.faces_or_edges").to_owned());
    }
    let seeds = |index: usize, same: bool| -> Vec<Value> {
        picked(inputs, index).into_iter().map(|(body, at)| json!({"body": body, "at": at, "same_diameter": same})).collect()
    };
    let stock_top = c.kind == OpKind::Face && c.from_stock;
    let hole_picks: Vec<Value> = match c.kind {
        OpKind::Drill | OpKind::Tap => seeds(0, c.drill.same_diameter).into_iter().chain(seeds(1, false)).collect(),
        OpKind::Chamfer => seeds(1, c.drill.same_diameter),
        _ => Vec::new(),
    };
    if c.kind.drills() && hole_picks.is_empty() {
        return Err(tr!(app, "manufacture.pick_holes").to_owned());
    }
    if c.kind == OpKind::Chamfer && faces.is_empty() && hole_picks.is_empty() {
        return Err(tr!(app, "manufacture.pick_chamfer").to_owned());
    }
    if c.kind == OpKind::Chamfer && !faces.is_empty() && !hole_picks.is_empty() {
        return Err(tr!(app, "manufacture.chamfer_faces_or_holes").to_owned());
    }
    if !c.kind.drills() && c.kind != OpKind::Chamfer && faces.is_empty() && edges.is_empty() && !stock_top && !c.on_part() {
        return Err(tr!(app, "manufacture.pick_faces_or_edges").to_owned());
    }
    let doc = &app.session.doc;
    let length = |text: &str| crate::length_input::expression(doc, &decimal(text), ValueKind::Length);
    let angle = |text: &str| crate::length_input::expression(doc, &decimal(text), ValueKind::Angle);
    let (diameter, flutes) = c.tool_size();
    // A roughness typed and confirmed before the window drew again still counts.
    let mut cut_fields = c.cut.clone();
    if c.kind == OpKind::Contour
        && let Some(fz) = c.leads.rz_edit(diameter, c.catalog_fz())
    {
        cut_fields.fz.text = fz;
        cut_fields.update(diameter, flutes);
    }
    let cutting = cut_fields.values(diameter, flutes);
    let rate = |value: Option<f64>, text: &str, what: &str| -> Result<Value, String> {
        value
            .or_else(|| number(text))
            .filter(|v| *v > 0.0)
            .map(|v| json!(format!("{v} mm")))
            .ok_or_else(|| tr!(app, "manufacture.needs_number", what = what).to_owned())
    };
    let tap_feed = if c.kind == OpKind::Tap {
        // The feed of a tap is the pitch times the spindle speed; the operation works it out again.
        let pitch = tool.real("pitch").ok_or_else(|| tr!(app, "manufacture.tap_needs_pitch").to_owned())?;
        cutting.n.map(|n| json!(format!("{} mm", pitch * n)))
    } else {
        None
    };
    let feed = match (tap_feed, c.kind) {
        (Some(feed), _) => feed,
        (None, OpKind::Tap) => return Err(tr!(app, "manufacture.needs_number", what = tr!(app, "manufacture.spindle")).to_owned()),
        // Roughing works its feeds out.
        (None, OpKind::Rough) => json!("600 mm"),
        // With the feed automatic, a feed per tooth left empty comes from the tool's hmax (a full slot).
        (None, _) => match rate(cutting.vf, "", tr!(app, "manufacture.feed")) {
            Ok(feed) => feed,
            Err(err) if c.auto_feed => {
                let from_hmax = tool.real("hmax").zip(cutting.n).zip(flutes).map(|((h, n), z)| h * f64::from(z) * n).filter(|v| *v > 0.0);
                from_hmax.map(|v| json!(format!("{v} mm"))).ok_or(err)?
            }
            Err(err) => return Err(err),
        },
    };
    let plunge = if matches!(c.kind, OpKind::Drill | OpKind::Tap | OpKind::Rough) {
        json!("200 mm")
    } else if c.plunge_feed.trim().is_empty() {
        // Empty: the tool's own, else a third of the feed, at most 200.
        let own = tool.real("plunge_feed").or_else(|| cutting.vf.map(|f| (f / 3.0).min(200.0)).filter(|v| *v > 0.0)).unwrap_or(200.0);
        json!(format!("{own} mm"))
    } else {
        rate(None, &c.plunge_feed, tr!(app, "manufacture.plunge_feed"))?
    };
    let mut params = json!({
        "setup": c.setup, "name": c.name, "tool": tool.number(),
        "clearance": length(&c.clearance), "retract": length(&c.retract), "top": if c.kind.drills() { json!("0 mm") } else { json!(length(&c.top)) },
        "bottom": if c.kind.drills() { json!("0 mm") } else { json!(length(&c.bottom)) }, "stepdown": length(&stepdown_or_auto(c)),
        "feed": feed, "plunge_feed": plunge,
        "coolant": c.coolant, "climb": !c.conventional, "detail": c.detail,
        "stock_to_leave": length(&or_value(&c.stock_to_leave, "0 mm")), "tolerance": length(&or_value(&c.tolerance, "0.01 mm")),
    });
    c.heights.write(app, c.kind, inputs, &mut params)?;
    if matches!(c.kind, OpKind::Contour | OpKind::Pocket | OpKind::Adaptive | OpKind::Rough) {
        params["stock_to_leave_axial"] = json!(length(&or_value(&c.stock_axial, "0 mm")));
    }
    if !c.kind.drills() && !matches!(c.kind, OpKind::Chamfer | OpKind::Rough) {
        params["stay_down"] = json!(c.stay_down);
        params["lift_at_feed"] = json!(c.lift_at_feed);
        params["lift_height"] = if c.lift_height.trim().is_empty() { json!("") } else { json!(length(&c.lift_height)) };
    }
    if matches!(c.kind, OpKind::Pocket | OpKind::Adaptive) {
        params["region"] = json!(if c.outside { "outside" } else { "pocket" });
    }
    if !stock_top && !faces.is_empty() {
        params["faces"] = json!(faces);
    }
    if !edges.is_empty() {
        params["edges"] = json!(edges);
    }
    if !edges.is_empty() && c.kind == OpKind::Contour {
        params["path_side"] = json!(["left", "right", "on"].get(c.leads.path_side).copied().unwrap_or("left"));
    }
    if !hole_picks.is_empty() {
        params["seeds"] = json!(hole_picks);
        params["excluded"] = json!(c.drill.excluded);
        params["diameter_tolerance"] = json!(number(&c.drill.tolerance).unwrap_or(0.01));
        let remove: Vec<Value> =
            if c.kind.drills() { picked(inputs, 2).into_iter().map(|(body, at)| json!({"body": body, "at": at})).collect() } else { Vec::new() };
        if !remove.is_empty() {
            params["exclude_seeds"] = json!(remove);
        }
    }
    if c.kind.drills() {
        let d = &c.drill;
        params["order"] = json!(d.order);
        params["return_to_r"] = json!(d.return_to_r);
        params["output"] = json!(if d.expanded { "expanded" } else { "cycle" });
        params["depth_mode"] = json!(DEPTH_MODES.get(d.depth_mode).copied().unwrap_or("full_diameter"));
        params["breakthrough"] = json!(length(&d.breakthrough));
        params["depth"] = json!(length(&d.depth));
        params["peck"] = json!(length(&d.peck));
        params["chip_retract"] = json!(length(&d.chip_retract));
        params["dwell"] = json!(number(&d.dwell).unwrap_or(0.0));
        if c.kind == OpKind::Drill {
            params["cycle"] = json!(CYCLES.get(d.cycle).copied().unwrap_or("drill"));
        }
    }
    if c.kind == OpKind::Chamfer {
        params["width"] = json!(length(&c.chamfer.width));
        params["tip_offset"] = json!(length(&c.chamfer.tip_offset));
        params["angle"] = json!(angle(&c.chamfer.angle));
        params["side"] = json!(if c.side == 1 { "inside" } else { "outside" });
    }
    if let Some(limit) = limit_params(app, c, inputs)? {
        params["limit"] = limit;
    }
    if let Some(orientation) = orient::params(app, c, inputs)? {
        params["orientation"] = orientation;
    }
    if c.kind.takes_auto_feed() && c.auto_feed {
        params["auto_feed"] = json!(true);
        if c.kind == OpKind::Contour
            && let Some(um) = number(&c.leads.rz).filter(|v| *v > 0.0)
        {
            params["rz"] = json!(um);
        }
    }
    if c.kind == OpKind::Rough {
        roughing::write(app, c, &mut params)?;
    } else if let Some(rpm) = cutting.n {
        params["spindle_rpm"] = json!(rpm);
    }
    if c.kind == OpKind::Contour {
        // Auto is for picked edges; faces are cut outside.
        let side = if c.side == SIDE_AUTO && edges.is_empty() { 0 } else { c.side };
        params["side"] = json!(["outside", "inside", "on", "auto"].get(side).copied().unwrap_or("outside"));
        let l = &c.leads;
        let kind = |i: usize| LEAD_KINDS.get(i).copied().unwrap_or("none");
        params["lead_in"] = json!(kind(l.kind_in));
        params["lead_in_size"] = json!(length(&l.size_in));
        params["lead_in_extension"] = json!(length(&l.extension_in));
        if l.separate {
            params["lead_out"] = json!(kind(l.kind_out));
            params["lead_out_size"] = json!(length(&l.size_out));
            params["lead_out_extension"] = json!(length(&l.extension_out));
        }
        params["overlap"] = json!(length(&l.overlap));
        let count = |text: &str, least: u32, most: u32, what: &str| -> Result<u32, String> {
            number(text)
                .filter(|v| v.fract() == 0.0 && *v >= f64::from(least) && *v <= f64::from(most))
                .map(|v| v as u32)
                .ok_or_else(|| tr!(app, "manufacture.needs_number", what = what).to_owned())
        };
        let passes = count(&l.passes, 1, 100, tr!(app, "manufacture.side_passes"))?;
        if passes > 1 {
            params["passes"] = json!(passes);
            if !l.pass_step.trim().is_empty() {
                params["pass_step"] = json!(length(&l.pass_step));
            }
            params["finish_allowance"] = json!(length(&l.finish_allowance));
            params["connect_passes"] = json!(l.connect_passes);
        }
        let springs = count(&l.spring_passes, 0, 20, tr!(app, "manufacture.spring_passes"))?;
        if springs > 0 {
            params["spring_passes"] = json!(springs);
            if !l.spring_feed.trim().is_empty() {
                let feed = number(&l.spring_feed)
                    .filter(|v| *v > 0.0)
                    .ok_or_else(|| tr!(app, "manufacture.needs_number", what = tr!(app, "manufacture.spring_feed")).to_owned())?;
                params["spring_feed"] = json!(format!("{feed} mm"));
            }
        }
        params["compensation"] = json!(if l.control { "control" } else { "tool" });
    }
    if c.kind == OpKind::Face {
        let percent = number(&c.stepover_pct)
            .filter(|p| *p > 0.0)
            .ok_or_else(|| tr!(app, "manufacture.needs_number", what = tr!(app, "manufacture.stepover")).to_owned())?;
        let stepover = diameter.map(|d| d * percent / 100.0).ok_or_else(|| tr!(app, "manufacture.no_tool_to_pick").to_owned())?;
        params["stepover"] = json!(format!("{} mm", (stepover * 1.0e4).round() / 1.0e4));
        params["strategy"] = json!(STRATEGIES.get(c.strategy).copied().unwrap_or("zigzag"));
        params["angle"] = json!(angle(&c.angle));
        params["overrun"] = json!(length(&c.overrun));
        if number(&c.finish_stepdown).is_some_and(|f| f > 0.0) {
            params["finish_stepdown"] = json!(length(&c.finish_stepdown));
        }
    } else if c.kind.takes_stepover() {
        params["stepover"] = json!(length(&c.stepover));
    }
    if c.kind.takes_ramp() {
        params["ramp_angle"] = json!(angle(&c.ramp_angle));
    }
    Ok(with_tool(tool, c.kind, params))
}

/// The command that copies a library tool into the design before an operation uses it; none for a tool the design has.
pub(crate) fn define_command(tool: &ToolChoice) -> Option<(String, Value)> {
    if !tool.library {
        return None;
    }
    let mut define = serde_json::Map::new();
    for key in crate::manufacture_library::TOOL_KEYS.iter().copied() {
        if let Some(value) = tool.tool.get(key).filter(|v| !v.is_null()) {
            define.insert(key.into(), value.clone());
        }
    }
    Some(("machining.tool.define".to_owned(), Value::Object(define)))
}

/// The operation's command, after the one that copies a library tool into the design.
fn with_tool(tool: &ToolChoice, kind: OpKind, params: Value) -> Vec<(String, Value)> {
    let mut commands: Vec<(String, Value)> = define_command(tool).into_iter().collect();
    commands.push((kind.command().to_owned(), params));
    commands
}

/// [`commands`] of a thread milling window: its command takes its own set of parameters.
fn thread_commands(app: &SolveApp, c: &Operation, inputs: &[SelInput], tool: &ToolChoice) -> Result<Vec<(String, Value)>, String> {
    let pick = |index: usize| -> Vec<Value> { picked(inputs, index).into_iter().map(|(body, at)| json!({"body": body, "at": at})).collect() };
    let seeds = |index: usize, same: bool| -> Vec<Value> {
        picked(inputs, index).into_iter().map(|(body, at)| json!({"body": body, "at": at, "same_diameter": same})).collect()
    };
    let doc = &app.session.doc;
    let length = |text: &str| crate::length_input::expression(doc, &decimal(text), ValueKind::Length);
    let (diameter, flutes) = c.tool_size();
    let cutting = c.cut.values(diameter, flutes);
    let rate = |value: Option<f64>, text: &str, what: &str| -> Result<Value, String> {
        value
            .or_else(|| number(text))
            .filter(|v| *v > 0.0)
            .map(|v| json!(format!("{v} mm")))
            .ok_or_else(|| tr!(app, "manufacture.needs_number", what = what).to_owned())
    };
    let mut params = json!({
        "setup": c.setup, "name": c.name, "tool": tool.number(),
        "clearance": length(&c.clearance), "retract": length(&c.retract), "top": "0 mm",
        "feed": rate(cutting.vf, "", tr!(app, "manufacture.feed"))?,
        "plunge_feed": rate(None, &c.plunge_feed, tr!(app, "manufacture.plunge_feed"))?,
        "coolant": c.coolant, "climb": !c.conventional,
    });
    c.heights.write(app, c.kind, inputs, &mut params)?;
    if let Some(rpm) = cutting.n {
        params["spindle_rpm"] = json!(rpm);
    }
    if let Some(orientation) = orient::params(app, c, inputs)? {
        params["orientation"] = orientation;
    }
    c.thread.write(app, length, &mut params)?;
    if c.thread.external {
        let bosses = pick(0);
        if bosses.is_empty() {
            return Err(tr!(app, "manufacture.thread.pick_bosses").to_owned());
        }
        params["bosses"] = json!(bosses);
    } else {
        let holes: Vec<Value> = seeds(0, c.drill.same_diameter).into_iter().chain(seeds(1, false)).collect();
        if holes.is_empty() {
            return Err(tr!(app, "manufacture.pick_holes").to_owned());
        }
        params["seeds"] = json!(holes);
        params["excluded"] = json!(c.drill.excluded);
        params["diameter_tolerance"] = json!(number(&c.drill.tolerance).unwrap_or(0.01));
        let remove = pick(2);
        if !remove.is_empty() {
            params["exclude_seeds"] = json!(remove);
        }
    }
    Ok(with_tool(tool, c.kind, params))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario::Harness;

    fn inputs_body(h: &Harness) -> String {
        h.app.session.model.state().bodies[0].name.clone()
    }

    #[test]
    fn manufacture_numbers_read_their_leading_value() {
        assert_eq!(number("600"), Some(600.0));
        assert_eq!(number(" 2.5 mm "), Some(2.5));
        assert_eq!(number("12000 rpm"), Some(12000.0));
        assert_eq!(number("fast"), None);
        assert_eq!(number("0,05"), Some(0.05));
        assert_eq!(number("3,2"), Some(3.2));
        assert_eq!(number("-1,5 mm"), Some(-1.5));
        assert_eq!(decimal("max(1,2)"), "max(1,2)");
        assert_eq!(decimal("3,2 mm"), "3.2 mm");
        assert_eq!(decimal("1,5 + 2,25"), "1.5 + 2.25");
        assert_eq!(number(""), None);
    }

    /// The face milling window starts on the stock top faced down to the part, offers face mills
    /// first, makes the operation without faces and opens again on what it stored.
    #[test]
    fn manufacture_face_window_starts_on_the_stock_top_and_edits() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        h.app.run("machining.setup", json!({"name":"Top","work_origin":[0,0,10],"stock":{"min":[-1,-1,0],"max":[41,31,11]}})).unwrap();
        h.app.manufacture.library = vec![
            json!({"number":3,"kind":"flat_endmill","diameter":6.0,"flute_length":20.0,"flutes":2,"spindle_rpm":9000.0,"feed":700.0}),
            json!({"number":4,"kind":"face_mill","diameter":20.0,"flute_length":8.0,"flutes":4,"spindle_rpm":3000.0,"feed":900.0}),
        ];
        let (kind, inputs) = start(&h.app, "ui.manufacture.op.face").unwrap();
        let Kind::Manufacture(mut c) = kind else { panic!("not an operation window") };
        assert_eq!(c.tools[0].number(), 4, "face mills come first");
        assert!(c.from_stock && c.top == "0 mm" && c.heights.depth() == Some(1.0) && c.stepover_pct == "75" && c.overrun == "10 mm");
        // The depth is small: one pass.
        assert_eq!(c.stepdown, "1 mm");
        c.strategy = 2;
        c.finish_stepdown = "0.2 mm".into();
        let made = commands(&h.app, &c, &inputs).unwrap();
        assert_eq!(made.iter().map(|(id, _)| id.as_str()).collect::<Vec<_>>(), ["machining.tool.define", "machining.op.face"]);
        assert!(made[1].1.get("faces").is_none() && made[1].1["stepover"] == "15 mm" && made[1].1["strategy"] == "spiral");
        for (id, params) in made {
            h.app.run(&id, params).unwrap();
        }
        let (kind, inputs) = for_operation(&h.app, &c.name).unwrap();
        let Kind::Manufacture(mut again) = kind else { panic!("not an operation window") };
        assert!(again.editing && again.from_stock && again.strategy == 2 && again.stepover_pct == "75" && again.finish_stepdown == "0.2 mm");
        again.strategy = 0;
        for (id, params) in commands(&h.app, &again, &inputs).unwrap() {
            h.app.run(&id, params).unwrap();
        }
        assert_eq!(h.app.session.doc.machining.setup("Top").unwrap().operations.len(), 1);
    }

    /// The setup's material chooses the tool's preset; the window reopens on the one that was used.
    #[test]
    fn manufacture_operation_window_takes_the_preset_for_the_material() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        h.app.run("machining.setup", json!({"name":"Top","stock":{"min":[-1,-1,0],"max":[41,31,11]},"material":"C45"})).unwrap();
        let preset = |name: &str, id: &str, n: f64, vf: f64, t: bool| json!({"name":name,"material":id,"trochoidal":t,"spindle_rpm":n,"feed":vf});
        h.app.manufacture.library = vec![
            json!({"number":7,"kind":"flat_endmill","diameter":6.0,"flute_length":20.0,"flutes":2,"spindle_rpm":9000.0,"feed":700.0,"stepdown":2.0,
            "presets":[preset("C45 tro","c45",17000.0,3000.0,true), preset("C45","c45",6000.0,500.0,false), preset("Alu","aluminium",20000.0,2400.0,false)]}),
        ];
        let open = |h: &Harness| match start(&h.app, "ui.manufacture.op.face") {
            Some((Kind::Manufacture(c), inputs)) => (c, inputs),
            _ => panic!("no window"),
        };
        let (mut c, inputs) = open(&h);
        assert_eq!(
            (c.preset, c.cut.n.text.as_str(), c.cut.vf.text.as_str(), c.stepdown.as_str()),
            (2, "6000", "500", "1 mm"),
            "the depth is one pass"
        );
        c.preset = 3;
        c.fill_from_preset();
        assert_eq!(c.cut.n.text, "20000");
        for (id, params) in commands(&h.app, &c, &inputs).unwrap() {
            h.app.run(&id, params).unwrap();
        }
        assert_eq!(h.app.session.doc.machining.tools[0].presets.len(), 3, "the design's tool keeps them");
        let Ok((Kind::Manufacture(again), _)) = for_operation(&h.app, &c.name) else { panic!("no window") };
        assert_eq!((again.preset, again.material.as_ref().map(|m| m.1.as_str())), (3, Some("C45")));
        assert_eq!(again.matching_preset(Some(1234.0), Some(500.0)), 4, "values of its own");
        // A material without a preset takes the general data.
        h.app.run("machining.setup", json!({"name":"Top","material":"1.4301"})).unwrap();
        let (c, _) = open(&h);
        assert_eq!((c.preset, c.cut.n.text.as_str()), (0, "9000"));
    }

    /// The window of an operation copies a library tool into the design, makes the operation, and
    /// opens again on what it stored; its OK then replaces the operation instead of adding one.
    #[test]
    fn manufacture_operation_window_makes_and_edits_an_operation() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        h.app.run("machining.setup", json!({"name":"Top","work_origin":[0,0,10],"stock":{"min":[-1,-1,0],"max":[41,31,11]}})).unwrap();
        h.app.manufacture.library =
            vec![json!({"number":7,"kind":"flat_endmill","diameter":6.0,"flute_length":20.0,"flutes":2,"spindle_rpm":9000.0,"feed":700.0})];
        let (kind, mut inputs) = start(&h.app, "ui.manufacture.op.pocket").unwrap();
        let Kind::Manufacture(mut c) = kind else { panic!("not an operation window") };
        // The library tool is offered and its cutting data fills the Tool tab.
        assert!(c.tools[0].library && c.cut.n.text == "9000" && c.cut.vf.text == "700" && c.stepover == "3 mm");
        // The cutting speed fills itself from the spindle speed.
        assert!(c.cut.vc.text.is_empty());
        c.cut.update(Some(6.0), Some(2));
        assert_eq!(c.cut.vc.text, "169.6");
        let face = crate::dialogs::face_sel_on(&h.app.session, None, cad_values::Vec3::new(20.0, 15.0, 10.0)).unwrap();
        inputs[0].items.push(face);
        // The heights start at the stock's top and the picked face, whatever the work zero is.
        c.heights.refresh(&h.app.session, levels::params(&h.app, &c, &inputs));
        let heights = c.heights.planned.as_ref().unwrap().as_ref().unwrap().heights;
        assert!((heights.top - 1.0).abs() < 1e-9 && heights.bottom.abs() < 1e-9 && (heights.clearance - 11.0).abs() < 1e-9, "{heights:?}");
        // Without faces nothing is made; with them the tool comes first, then the operation.
        c.bottom = "-4 mm".into();
        c.coolant = Coolant::Water;
        let made = commands(&h.app, &c, &inputs).unwrap();
        assert_eq!(made.iter().map(|(id, _)| id.as_str()).collect::<Vec<_>>(), ["machining.tool.define", "machining.op.pocket"]);
        for (id, params) in made {
            h.app.run(&id, params).unwrap();
        }
        assert_eq!(h.app.session.doc.machining.tool(7).map(|t| t.diameter), Some(6.0));
        let (kind, inputs) = for_operation(&h.app, &c.name).unwrap();
        let Kind::Manufacture(mut again) = kind else { panic!("not an operation window") };
        assert!(again.editing && again.coolant == Coolant::Water && again.bottom == "-4 mm" && !again.tools[again.chosen].library);
        assert_eq!(inputs[0].items.len(), 1);
        again.bottom = "-5 mm".into();
        for (id, params) in commands(&h.app, &again, &inputs).unwrap() {
            assert_ne!(id, "machining.tool.define", "the design's own tool is not copied again");
            h.app.run(&id, params).unwrap();
        }
        let setup = h.app.session.doc.machining.setup("Top").unwrap();
        assert_eq!(setup.operations.len(), 1);
        assert_eq!(setup.operations[0].mill_cut().bottom.as_str(), "-5 mm");
        use solidcraft_engine::doc::machining::CamHeightFrom;
        assert_eq!(
            (&setup.operations[0].mill_cut().from.top, &setup.operations[0].mill_cut().from.bottom),
            (&CamHeightFrom::StockTop, &CamHeightFrom::Geometry)
        );
        // A height measured from a picked corner is stored on the model and picked again.
        let (kind, mut inputs) = for_operation(&h.app, &c.name).unwrap();
        let Kind::Manufacture(mut pointed) = kind else { panic!("not an operation window") };
        assert!(levels::choose(&mut pointed.heights, 3, "point"));
        assert!(commands(&h.app, &pointed, &inputs).is_err(), "a point must be picked");
        let last = inputs.len() - 1;
        inputs[last].items.push(Sel::Vertex { body: inputs_body(&h), point: cad_values::Vec3::new(40.0, 30.0, 10.0) });
        for (id, params) in commands(&h.app, &pointed, &inputs).unwrap() {
            h.app.run(&id, params).unwrap();
        }
        let stored = h.app.session.doc.machining.setups[0].operations[0].mill_cut().from.bottom.clone();
        assert!(matches!(stored, CamHeightFrom::Point(solidcraft_engine::doc::machining::CamHeightPick::Edge { .. })), "{stored:?}");
        let (_, inputs) = for_operation(&h.app, &c.name).unwrap();
        assert_eq!(inputs[last].items.len(), 1);
        // Linking and the region come back as they were set.
        let (kind, inputs) = for_operation(&h.app, &c.name).unwrap();
        let Kind::Manufacture(mut linked) = kind else { panic!("not an operation window") };
        assert!(!linked.stay_down && linked.lift_height.is_empty() && !linked.outside);
        (linked.stay_down, linked.lift_height, linked.lift_at_feed, linked.outside) = (true, "1 mm".into(), true, true);
        for (id, params) in commands(&h.app, &linked, &inputs).unwrap() {
            h.app.run(&id, params).unwrap();
        }
        let (kind, _) = for_operation(&h.app, &c.name).unwrap();
        let Kind::Manufacture(back) = kind else { panic!("not an operation window") };
        assert!(back.stay_down && back.lift_height == "1 mm" && back.lift_at_feed && back.outside);
    }

    /// Drilling and tapping share one window: the type switches the offered tools and the command,
    /// and keeps a default name in step.
    #[test]
    fn manufacture_drill_window_switches_between_drill_and_tap() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        h.app.run("solid.hole", json!({"position":[10,10,10],"direction":[0,0,-1],"diameter":6})).unwrap();
        h.app.run("machining.setup", json!({"name":"Top","work_origin":[0,0,10],"stock":{"min":[-1,-1,0],"max":[41,31,11]}})).unwrap();
        h.app.manufacture.library = vec![
            json!({"number":5,"kind":"drill","diameter":6.0,"flute_length":30.0,"flutes":2,"spindle_rpm":3000.0,"feed":200.0}),
            json!({"number":6,"kind":"tap","diameter":6.0,"flute_length":20.0,"flutes":3,"pitch":1.0,"spindle_rpm":500.0}),
        ];
        let (kind, _) = start(&h.app, "ui.manufacture.op.drill").unwrap();
        let Kind::Manufacture(mut c) = kind else { panic!("not an operation window") };
        assert_eq!((c.kind, c.tools[c.chosen].number(), c.drill.depth_mode), (OpKind::Drill, 5, 1));
        let drill_name = c.name.clone();
        c.set_tapping(&h.app, true);
        assert_eq!((c.kind, c.tools.len(), c.tools[c.chosen].number(), c.drill.depth_mode), (OpKind::Tap, 1, 6, 0));
        assert_eq!((command(&c), c.cut.n.text.as_str()), ("ui.manufacture.op.tap", "500"));
        assert_ne!(c.name, drill_name);
        c.set_tapping(&h.app, false);
        assert_eq!((c.kind, c.tools[c.chosen].number(), c.name.as_str()), (OpKind::Drill, 5, drill_name.as_str()));
        // OK writes the tap operation; editing it and switching back replaces it with a drill.
        c.set_tapping(&h.app, true);
        let (_, mut inputs) = start(&h.app, "ui.manufacture.op.drill").unwrap();
        inputs[0].items.push(crate::dialogs::face_sel_on(&h.app.session, None, cad_values::Vec3::new(13.0, 10.0, 5.0)).unwrap());
        let made = commands(&h.app, &c, &inputs).unwrap();
        assert_eq!(made.last().unwrap().0, "machining.op.tap");
        for (id, params) in made {
            h.app.run(&id, params).unwrap();
        }
        let (kind, inputs) = for_operation(&h.app, &c.name).unwrap();
        let Kind::Manufacture(mut again) = kind else { panic!("not an operation window") };
        assert!(again.editing && again.kind == OpKind::Tap);
        again.set_tapping(&h.app, false);
        assert_eq!(again.name, c.name, "an edited operation keeps its name");
        assert_eq!(again.drill.depth_mode, 1, "the depth follows the new cycle");
        for (id, params) in commands(&h.app, &again, &inputs).unwrap() {
            h.app.run(&id, params).unwrap();
        }
        let operations = &h.app.session.doc.machining.setups[0].operations;
        assert_eq!(operations.len(), 1);
        assert!(matches!(&operations[0], CamOperation::Drill { params, .. } if params.cycle == CamDrillCycle::Drill));
    }

    /// The thread window offers only thread mills, makes an internal thread on a picked hole,
    /// opens again on what it stored, and takes a boss for an external one.
    #[test]
    fn manufacture_thread_window_makes_and_edits_threads() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":60,"width":40,"height":20,"body_name":"Block"})).unwrap();
        h.app.run("solid.hole", json!({"position":[15,20,20],"direction":[0,0,-1],"diameter":8.5,"depth":15,"targets":["Block"]})).unwrap();
        h.app.run("solid.cylinder", json!({"base":[42,20,20],"radius":5,"height":12,"operation":"join","targets":["Block"]})).unwrap();
        h.app.run("machining.setup", json!({"name":"Top","work_origin":[0,0,32]})).unwrap();
        h.app.manufacture.library = vec![
            json!({"number":3,"kind":"flat_endmill","diameter":6.0,"flute_length":20.0}),
            json!({"number":7,"kind":"thread_mill","thread_teeth":1,"diameter":6.0,"flute_length":1.5,"neck_length":30.0,"spindle_rpm":4000.0,"feed":300.0}),
        ];
        let (kind, mut inputs) = start(&h.app, "ui.manufacture.op.thread").unwrap();
        let Kind::Manufacture(mut c) = kind else { panic!("not an operation window") };
        assert_eq!((c.tools.len(), c.tools[0].number()), (1, 7));
        assert!(commands(&h.app, &c, &inputs).is_err(), "a hole must be picked");
        inputs[0].items.push(crate::dialogs::face_sel_on(&h.app.session, None, cad_values::Vec3::new(19.25, 20.0, 12.0)).unwrap());
        c.thread.length = "10".into();
        let made = commands(&h.app, &c, &inputs).unwrap();
        assert_eq!(made.iter().map(|(id, _)| id.as_str()).collect::<Vec<_>>(), ["machining.tool.define", "machining.op.thread"]);
        for (id, params) in made {
            h.app.run(&id, params).unwrap();
        }
        let (kind, inputs) = for_operation(&h.app, &c.name).unwrap();
        let Kind::Manufacture(again) = kind else { panic!("not an operation window") };
        assert!(again.editing && !again.thread.external && again.thread.length == "10 mm" && again.thread.diameter.is_empty());
        for (id, params) in commands(&h.app, &again, &inputs).unwrap() {
            h.app.run(&id, params).unwrap();
        }
        let (kind, mut inputs) = start(&h.app, "ui.manufacture.op.thread").unwrap();
        let Kind::Manufacture(mut boss) = kind else { panic!("not an operation window") };
        boss.thread.external = true;
        boss.thread.hand = 2;
        inputs[0].items.push(crate::dialogs::face_sel_on(&h.app.session, None, cad_values::Vec3::new(47.0, 20.0, 26.0)).unwrap());
        for (id, params) in commands(&h.app, &boss, &inputs).unwrap() {
            h.app.run(&id, params).unwrap();
        }
        let (kind, inputs) = for_operation(&h.app, &boss.name).unwrap();
        let Kind::Manufacture(back) = kind else { panic!("not an operation window") };
        assert!(back.thread.external && back.thread.hand == 2);
        assert_eq!(inputs[0].items.len(), 1);
        assert_eq!(h.app.session.doc.machining.setups[0].operations.len(), 2);
    }

    /// A contour window takes body edges as its geometry, a comma as the decimal separator while
    /// typing, leads, compensation and the two stocks to leave, and opens again on what it stored.
    #[test]
    fn manufacture_contour_window_takes_edges_leads_and_comma_numbers() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        h.app.run("machining.setup", json!({"name":"Top","work_origin":[0,0,10],"stock":{"min":[-1,-1,0],"max":[41,31,11]}})).unwrap();
        h.app.manufacture.library =
            vec![json!({"number":7,"kind":"flat_endmill","diameter":6.0,"flute_length":20.0,"flutes":2,"spindle_rpm":9000.0,"feed":700.0})];
        let (kind, mut inputs) = start(&h.app, "ui.manufacture.op.contour").unwrap();
        let Kind::Manufacture(mut c) = kind else { panic!("not an operation window") };
        assert_eq!(
            inputs.len(),
            5 + levels::COUNT,
            "faces, edges, the limit's faces and open edges, the orientation's face and the points of the heights"
        );
        for at in [[20.0, 0.0, 10.0], [40.0, 15.0, 10.0], [20.0, 30.0, 10.0], [0.0, 15.0, 10.0]] {
            inputs[1].items.push(crate::dialogs::edge_sel_on(&h.app.session, None, cad_values::Vec3::new(at[0], at[1], at[2])).unwrap());
        }
        c.bottom = "-3 mm".into();
        // On the picked direction: the path side is the one asked for.
        c.side = 2;
        c.stock_to_leave = "0,05".into();
        c.stock_axial = "0,1 mm".into();
        c.normalise_decimals();
        assert_eq!((c.stock_to_leave.as_str(), c.stock_axial.as_str()), ("0.05", "0.1 mm"));
        c.leads = LeadUi {
            kind_in: 2,
            size_in: "4 mm".into(),
            separate: true,
            kind_out: 1,
            size_out: "5 mm".into(),
            overlap: "2 mm".into(),
            control: true,
            path_side: 1,
            ..LeadUi::new()
        };
        let made = commands(&h.app, &c, &inputs).unwrap();
        let params = &made.last().unwrap().1;
        assert!(params.get("faces").is_none() && params["edges"].as_array().unwrap().len() == 4 && params["path_side"] == "right");
        assert!(
            params["lead_in"] == "arc"
                && params["lead_out"] == "linear"
                && params["compensation"] == "control"
                && params["stock_to_leave_axial"] == "0.1 mm"
        );
        for (id, params) in made {
            h.app.run(&id, params).unwrap();
        }
        let (kind, inputs) = for_operation(&h.app, &c.name).unwrap();
        let Kind::Manufacture(again) = kind else { panic!("not an operation window") };
        assert_eq!(inputs[1].items.len(), 4);
        assert!(
            again.leads.control && again.leads.separate && again.leads.kind_out == 1 && again.leads.path_side == 1 && again.stock_axial == "0.1 mm"
        );
    }

    /// The Orientation tab is there only when the setup's machine has rotary axes; its choice becomes the `orientation`
    /// parameter: angles by the axis names, `null` for upright, nothing for "as the setup".
    #[test]
    fn manufacture_orientation_tab_follows_the_machine_and_writes_the_parameter() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        h.app
            .run("machining.setup", json!({"name":"Top","work_origin":[0,0,10],"stock":{"min":[-1,-1,0],"max":[41,31,11]},"machine":"mini"}))
            .unwrap();
        h.app.manufacture.library =
            vec![json!({"number":7,"kind":"flat_endmill","diameter":6.0,"flute_length":20.0,"flutes":2,"spindle_rpm":9000.0,"feed":700.0})];
        let (kind, mut inputs) = start(&h.app, "ui.manufacture.op.contour").unwrap();
        let Kind::Manufacture(mut c) = kind else { panic!("not an operation window") };
        for at in [[20.0, 0.0, 10.0], [40.0, 15.0, 10.0], [20.0, 30.0, 10.0], [0.0, 15.0, 10.0]] {
            inputs[1].items.push(crate::dialogs::edge_sel_on(&h.app.session, None, cad_values::Vec3::new(at[0], at[1], at[2])).unwrap());
        }
        assert!(!orient::offered(&h.app, &c), "the machine is not in the list: no tab");
        h.app.manufacture.machines =
            vec![json!({"id": "flat", "name": "Flat", "rotary": {"positioned": false, "fourth": false, "simultaneous": false, "axes": []}})];
        assert!(!orient::offered(&h.app, &c));
        h.app.manufacture.machines = vec![json!({"id": "mini", "name": "Mini", "rotary": {"positioned": true, "fourth": true, "simultaneous": false,
            "axes": [{"name": "A", "direction": "x", "kind": "table", "min": -120.0, "max": 120.0, "offset": [0.0, 0.0, 0.0]}]}})];
        assert!(orient::offered(&h.app, &c), "a machine with an A axis: the tab is there");
        let order = |c: &Operation| commands(&h.app, c, &inputs).unwrap().last().unwrap().1.clone();
        assert!(order(&c).get("orientation").is_none(), "as the setup: nothing is sent");
        c.orient.mode = 2;
        c.orient.angles = vec![("A".into(), "-90".into())];
        assert_eq!(order(&c)["orientation"], json!({"angles": {"A": -90.0}}));
        c.orient.angles = vec![("A".into(), "30 deg".into())];
        assert_eq!(order(&c)["orientation"], json!({"angles": {"A": "30 deg"}}), "an expression goes as typed");
        // Polar output is offered and sent only for a machine that can; then it round-trips through the saved orientation.
        c.orient.polar = true;
        assert_eq!(order(&c)["orientation"], json!({"angles": {"A": "30 deg"}}), "a machine that cannot do polar sends nothing about it");
        h.app.manufacture.machines[0]["rotary"]["polar"] = json!(true);
        let order = |c: &Operation| commands(&h.app, c, &inputs).unwrap().last().unwrap().1.clone();
        assert_eq!(order(&c)["orientation"], json!({"angles": {"A": "30 deg"}, "output": "polar"}));
        let saved: solidcraft_engine::doc::machining::CamOrientation =
            serde_json::from_value(json!({"source": "angles", "angles": [{"axis": "A", "angle": "30 deg"}], "output": "polar"})).unwrap();
        assert!(orient::OrientUi::of(Some(&saved)).polar, "an edited operation shows polar again");
        c.orient.mode = 1;
        assert_eq!(order(&c)["orientation"], json!({"source": "untilted", "output": "polar"}), "upright and polar");
        c.orient.polar = false;
        let upright = order(&c);
        assert!(upright.get("orientation").is_some_and(Value::is_null), "upright: an explicit null");
        c.orient.mode = 3;
        assert!(commands(&h.app, &c, &inputs).is_err(), "a face tilt needs the face picked");
    }

    /// On a lathe with driven tools the Orientation tab is the plane on the workpiece: the end face (the C angle indexes it) or a side
    /// plane at a C angle; polar output is sent only where the machine can write it.
    #[test]
    fn manufacture_orientation_tab_of_a_lathe_names_the_plane_on_the_workpiece() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        h.app
            .run("machining.setup", json!({"name":"Top","work_origin":[0,0,10],"stock":{"min":[-1,-1,0],"max":[41,31,11]},"machine":"live"}))
            .unwrap();
        h.app.manufacture.library =
            vec![json!({"number":7,"kind":"flat_endmill","diameter":6.0,"flute_length":20.0,"flutes":2,"spindle_rpm":9000.0,"feed":700.0})];
        let (kind, mut inputs) = start(&h.app, "ui.manufacture.op.contour").unwrap();
        let Kind::Manufacture(mut c) = kind else { panic!("not an operation window") };
        for at in [[20.0, 0.0, 10.0], [40.0, 15.0, 10.0], [20.0, 30.0, 10.0], [0.0, 15.0, 10.0]] {
            inputs[1].items.push(crate::dialogs::edge_sel_on(&h.app.session, None, cad_values::Vec3::new(at[0], at[1], at[2])).unwrap());
        }
        let mut m = solidcraft_machining::Machine::new("live", "Live");
        m.technologies = solidcraft_machining::Technologies { milling: false, turning: true, ..solidcraft_machining::Technologies::default() };
        m.lathe.driven_tools = true;
        h.app.manufacture.machines = vec![serde_json::to_value(&m).unwrap()];
        assert!(!orient::offered(&h.app, &c), "driven tools without a C axis: nothing to index or position with");
        m.lathe.c_axis = true;
        h.app.manufacture.machines = vec![serde_json::to_value(&m).unwrap()];
        assert!(orient::offered(&h.app, &c), "driven tools and a C axis: the tab is there");
        let order = |c: &Operation| commands(&h.app, c, &inputs).unwrap().last().unwrap().1.clone();
        assert!(order(&c).get("orientation").is_none(), "as the setup: nothing is sent");
        c.orient.mode = 2;
        c.orient.angles = vec![("C".into(), "90".into())];
        assert_eq!(order(&c)["orientation"], json!({"angles": {"C": 90.0}, "approach": "axial"}));
        c.orient.radial = 1;
        assert_eq!(order(&c)["orientation"], json!({"angles": {"C": 90.0}, "approach": "radial"}));
        // The machine cannot write polar output: asking for it sends nothing.
        c.orient.polar = true;
        assert_eq!(order(&c)["orientation"], json!({"angles": {"C": 90.0}, "approach": "radial"}));
        c.orient.mode = 3;
        assert!(commands(&h.app, &c, &inputs).is_err(), "a plane from a face needs the face picked");
        let saved: solidcraft_engine::doc::machining::CamOrientation =
            serde_json::from_value(json!({"source": "angles", "angles": [{"axis": "C", "angle": "90 deg"}], "approach": "radial"})).unwrap();
        assert_eq!(orient::OrientUi::of(Some(&saved)).radial, 1, "an edited operation shows its side plane again");
    }

    /// A typed roughness sets the feed per tooth, a typed feed per tooth shows its roughness.
    #[test]
    fn manufacture_roughness_and_feed_per_tooth_follow_each_other() {
        let mut leads = LeadUi::new();
        let mut cut = CuttingFields::default();
        leads.rz = "6,3".into();
        assert_eq!(leads.rz_edit(Some(12.0), Some(1.0)).as_deref(), Some("0.5499"));
        assert_eq!(leads.rz_edit(Some(12.0), Some(0.05)).as_deref(), Some("0.05"), "never above the catalog value");
        assert_eq!(leads.rz_edit(Some(12.0), None), None, "nothing limits the feed without a catalog value");
        leads.link_rz(&mut cut, Some(12.0), Some(2), Some(1.0));
        assert_eq!((cut.fz.text.as_str(), leads.rz.as_str()), ("0.5499", "6,3"), "what was typed stays");
        cut.fz.text = "0.048".into();
        leads.link_rz(&mut cut, Some(12.0), Some(2), None);
        assert_eq!(leads.rz, "0.05");
    }
}
