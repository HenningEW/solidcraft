//! The window of a turning operation (Turn Face, Rough, Finish, Groove, Part Off, Drill, Thread and the driven tools) in the
//! Manufacture workspace. It reads like the milling windows, left to right over its tabs and top to bottom on each tab:
//! 1. Tool and cutting data, 2. Geometry (side, travel direction, contour pieces and sections), 3. Heights,
//! 4. Steps (depths, allowances and the operation's own numbers), 5. Options (relief, leads, strategy).
//!
//! Every number is an expression field: it is sent to its `machining.turn.*` command as typed (a length gets the design's unit),
//! and a field left empty is left to the planner. Outside and inside are a choice in the same operation, the travel direction
//! (towards the chuck or away from it) is a choice of the operation and of each contour section, and the relief of the insert
//! defaults to following the contour with a margin of 3°. OK runs the command (after `machining.tool.define` for a tool taken
//! from the library); opened on an operation of the setup, OK replaces it. The planning itself is the machining crate's.

use std::collections::BTreeMap;
use std::ops::Range;

use serde_json::{Map, Value, json};
use solidcraft_engine::doc::expr::Kind as ValueKind;
use solidcraft_engine::doc::machining::{CamOperation, CamSetup, CamTurnDirection, CamTurnSection, CamTurnSectionFeed};
use solidcraft_machining::Coolant;

use crate::SolveApp;
use crate::dialogs::tool_body::ToolBody;
use crate::dialogs::{Dialog, Kind, shown_expr};
use crate::dialogs_manufacture::{ToolChoice, coolant_rows, decimal, define_command, number, tool_choices};
use crate::dialogs_manufacture_driven as driven;
use crate::selection::SelInput;
use crate::tool_form::{Control, Field};

pub(crate) const TOOL: usize = 0;
pub(crate) const GEOMETRY: usize = 1;
pub(crate) const HEIGHTS: usize = 2;
pub(crate) const STEPS: usize = 3;
pub(crate) const OPTIONS: usize = 4;

/// Which turning operation the window makes.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TurnKind {
    Face,
    Rough,
    Finish,
    Groove,
    Part,
    Drill,
    Thread,
    /// Drilling and milling with a live tool; which of the four commands is chosen in the window.
    Driven,
}

const KINDS: [TurnKind; 8] = [TurnKind::Face, TurnKind::Rough, TurnKind::Finish, TurnKind::Groove, TurnKind::Part, TurnKind::Drill, TurnKind::Thread, TurnKind::Driven];

impl TurnKind {
    pub(crate) fn button(self) -> &'static str {
        match self {
            TurnKind::Face => "ui.manufacture.op.turn_face",
            TurnKind::Rough => "ui.manufacture.op.turn_rough",
            TurnKind::Finish => "ui.manufacture.op.turn_finish",
            TurnKind::Groove => "ui.manufacture.op.turn_groove",
            TurnKind::Part => "ui.manufacture.op.turn_part",
            TurnKind::Drill => "ui.manufacture.op.turn_drill",
            TurnKind::Thread => "ui.manufacture.op.turn_thread",
            TurnKind::Driven => "ui.manufacture.op.turn_driven",
        }
    }

    fn title(self) -> &'static str {
        match self {
            TurnKind::Face => "cmd.ui_manufacture_op_turn_face",
            TurnKind::Rough => "cmd.ui_manufacture_op_turn_rough",
            TurnKind::Finish => "cmd.ui_manufacture_op_turn_finish",
            TurnKind::Groove => "cmd.ui_manufacture_op_turn_groove",
            TurnKind::Part => "cmd.ui_manufacture_op_turn_part",
            TurnKind::Drill => "cmd.ui_manufacture_op_turn_drill",
            TurnKind::Thread => "cmd.ui_manufacture_op_turn_thread",
            TurnKind::Driven => "cmd.ui_manufacture_op_turn_driven",
        }
    }

    /// The name a new operation starts with (after its number).
    fn label(self) -> &'static str {
        match self {
            TurnKind::Face => "manufacture.turn.name_face",
            TurnKind::Rough => "manufacture.turn.name_rough",
            TurnKind::Finish => "manufacture.turn.name_finish",
            TurnKind::Groove => "manufacture.turn.name_groove",
            TurnKind::Part => "manufacture.turn.name_part",
            TurnKind::Drill => "manufacture.turn.name_drill",
            TurnKind::Thread => "manufacture.turn.name_thread",
            TurnKind::Driven => "manufacture.turn.name_driven",
        }
    }

    /// The command of the operation (a driven operation's depends on its kind: see [`driven::command`]).
    fn command(self) -> &'static str {
        match self {
            TurnKind::Face => "machining.turn.face",
            TurnKind::Rough => "machining.turn.rough",
            TurnKind::Finish => "machining.turn.finish",
            TurnKind::Groove => "machining.turn.groove",
            TurnKind::Part => "machining.turn.part",
            TurnKind::Drill => "machining.turn.drill",
            TurnKind::Thread => "machining.turn.thread",
            TurnKind::Driven => "machining.turn.driven.face_drill",
        }
    }

    fn of_button(id: &str) -> Option<TurnKind> {
        KINDS.into_iter().find(|k| k.button() == id)
    }

    /// The kind of a stored operation; `None` for a milling operation.
    pub(crate) fn of_operation(op: &CamOperation) -> Option<TurnKind> {
        Some(match op {
            CamOperation::TurnFace { .. } => TurnKind::Face,
            CamOperation::TurnRough { .. } => TurnKind::Rough,
            CamOperation::TurnFinish { .. } => TurnKind::Finish,
            CamOperation::TurnGroove { .. } => TurnKind::Groove,
            CamOperation::TurnPart { .. } => TurnKind::Part,
            CamOperation::TurnDrill { .. } => TurnKind::Drill,
            CamOperation::TurnThread { .. } => TurnKind::Thread,
            CamOperation::TurnDriven { .. } => TurnKind::Driven,
            _ => return None,
        })
    }

    /// Facing, roughing and finishing follow the part's profile: they have a travel direction, the relief of the insert,
    /// leads and contour sections.
    pub(crate) fn follows_contour(self) -> bool {
        matches!(self, TurnKind::Face | TurnKind::Rough | TurnKind::Finish)
    }

    /// Outside or inside the part: the same operation.
    fn has_side(self) -> bool {
        matches!(self, TurnKind::Face | TurnKind::Rough | TurnKind::Finish | TurnKind::Groove | TurnKind::Thread)
    }
}

/// How a typed text goes into the command.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum Vk {
    /// A length in the design's unit (`2` is `2 mm`).
    Length,
    /// The same, shown as typed (a feed per revolution says its unit in the row).
    LengthBare,
    Angle,
    /// A number without a unit, or an expression of such.
    Plain,
    /// A whole number.
    Count,
}

/// One number field of a window: the command's key, the words, the unit shown behind it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Row {
    pub key: &'static str,
    pub label: &'static str,
    pub unit: &'static str,
    pub vk: Vk,
    pub required: bool,
}

pub(crate) const fn row(key: &'static str, label: &'static str, unit: &'static str, vk: Vk) -> Row {
    Row { key, label, unit, vk, required: false }
}

pub(crate) const fn needed(key: &'static str, label: &'static str, unit: &'static str, vk: Vk) -> Row {
    Row { key, label, unit, vk, required: true }
}

const SPEED: Row = row("speed", "manufacture.turn.speed", "m/min", Vk::Plain);
const FEED: Row = row("feed", "manufacture.turn.feed", "mm/rev", Vk::LengthBare);
const RPM_LIMIT: Row = row("rpm_limit", "manufacture.turn.rpm_limit", "rev/min", Vk::Plain);
const RPM: Row = row("rpm", "manufacture.turn.rpm", "rev/min", Vk::Plain);
const CLEARANCE: Row = row("clearance", "manufacture.turn.clearance", "", Vk::Length);
const RETRACT: Row = row("retract", "manufacture.turn.retract", "", Vk::Length);
const FACE_Z: Row = row("face_z", "manufacture.turn.face_z", "", Vk::Length);
const Z_PART: Row = row("z", "manufacture.turn.part_z", "", Vk::Length);
const Z_START: Row = row("z", "manufacture.turn.start_z", "", Vk::Length);
const Z_THREAD: Row = row("z", "manufacture.turn.thread_z", "", Vk::Length);
const DEPTH: Row = row("depth", "manufacture.turn.depth", "", Vk::Length);
const ALLOWANCE: Row = row("allowance", "manufacture.turn.allowance", "", Vk::Length);
const ALLOWANCE_AXIAL: Row = row("allowance_axial", "manufacture.turn.allowance_axial", "", Vk::Length);
const FINISH_ALLOWANCE: Row = row("finish_allowance", "manufacture.turn.finish_allowance", "", Vk::Length);
const OVERLAP: Row = row("overlap", "manufacture.turn.overlap", "", Vk::Length);
const PECK: Row = row("peck", "manufacture.turn.peck", "", Vk::Length);
const CHIP_RETRACT: Row = row("chip_retract", "manufacture.turn.chip_retract", "", Vk::Length);
const CHAMFER: Row = row("chamfer", "manufacture.turn.chamfer", "", Vk::Length);
const SLOW_FROM: Row = row("slow_from", "manufacture.turn.slow_from", "", Vk::Length);
const SLOW_PERCENT: Row = row("slow_feed_percent", "manufacture.turn.slow_percent", "%", Vk::Plain);
const PIN: Row = row("pin", "manufacture.turn.pin", "", Vk::Length);
const DRILL_DEPTH: Row = needed("depth", "manufacture.turn.drill_depth", "", Vk::Length);
const DWELL: Row = row("dwell", "manufacture.turn.dwell", "s", Vk::Plain);
const DIAMETER: Row = needed("diameter", "manufacture.turn.thread_diameter", "", Vk::Length);
const PITCH: Row = row("pitch", "manufacture.turn.pitch", "", Vk::Length);
const LENGTH: Row = needed("length", "manufacture.turn.thread_length", "", Vk::Length);
const THREAD_DEPTH: Row = row("depth", "manufacture.turn.thread_depth", "", Vk::Length);
const RUN_IN: Row = row("run_in", "manufacture.turn.run_in", "", Vk::Length);
const RUN_OUT: Row = row("run_out", "manufacture.turn.run_out", "", Vk::Length);
const STARTS: Row = row("starts", "manufacture.turn.starts", "", Vk::Count);
const PASSES: Row = row("passes", "manufacture.turn.passes", "", Vk::Count);
const SPRING: Row = row("spring_passes", "manufacture.turn.spring_passes", "", Vk::Count);
const FLANK_RESERVE: Row = row("flank_reserve", "manufacture.turn.flank_reserve", "", Vk::Angle);
const RELIEF_OFFSET: Row = row("relief_offset", "manufacture.turn.relief_offset", "", Vk::Angle);
const WALL_FROM: Row = needed("from", "manufacture.turn.wall_from", "", Vk::Length);
const WALL_TO: Row = needed("to", "manufacture.turn.wall_to", "", Vk::Length);
const FLOOR: Row = needed("bottom", "manufacture.turn.floor", "", Vk::Length);

const CUT: &[Row] = &[SPEED, FEED, RPM_LIMIT];
const CUT_DRILL: &[Row] = &[SPEED, FEED];
const CUT_THREAD: &[Row] = &[RPM];

/// The fields of one page of the window for `kind`, top to bottom (a driven operation's are [`driven::table`]).
pub(crate) fn table(kind: TurnKind, page: usize) -> &'static [Row] {
    match (kind, page) {
        (TurnKind::Driven, _) => &[],
        (TurnKind::Drill, TOOL) => CUT_DRILL,
        (TurnKind::Thread, TOOL) => CUT_THREAD,
        (_, TOOL) => CUT,
        (TurnKind::Face, HEIGHTS) => &[CLEARANCE, RETRACT, FACE_Z],
        (TurnKind::Rough | TurnKind::Finish, HEIGHTS) => &[CLEARANCE, RETRACT],
        (TurnKind::Groove, HEIGHTS) => &[CLEARANCE],
        (TurnKind::Part, HEIGHTS) => &[Z_PART, CLEARANCE, RETRACT],
        (TurnKind::Drill, HEIGHTS) => &[Z_START, CLEARANCE],
        (TurnKind::Thread, HEIGHTS) => &[Z_THREAD, CLEARANCE],
        (TurnKind::Face | TurnKind::Rough | TurnKind::Finish, STEPS) => &[DEPTH, ALLOWANCE, ALLOWANCE_AXIAL],
        (TurnKind::Groove, STEPS) => &[FINISH_ALLOWANCE, OVERLAP, PECK, CHIP_RETRACT],
        (TurnKind::Part, STEPS) => &[CHAMFER, SLOW_FROM, SLOW_PERCENT, PIN],
        (TurnKind::Drill, STEPS) => &[DRILL_DEPTH, PECK, CHIP_RETRACT, DWELL],
        (TurnKind::Thread, STEPS) => &[DIAMETER, PITCH, LENGTH, THREAD_DEPTH, RUN_IN, RUN_OUT, STARTS, PASSES, SPRING],
        (TurnKind::Thread, OPTIONS) => &[FLANK_RESERVE],
        (TurnKind::Face | TurnKind::Rough | TurnKind::Finish, OPTIONS) => &[RELIEF_OFFSET],
        (TurnKind::Groove, GEOMETRY) => &[WALL_FROM, WALL_TO, FLOOR],
        _ => &[],
    }
}

/// Every field of `kind`, on every page.
fn every(kind: TurnKind) -> Vec<Row> {
    (0..=OPTIONS).flat_map(|page| table(kind, page).iter().copied()).collect()
}

/// A section of a contour: a stretch with a travel direction and/or a feed of its own.
#[derive(Clone, Debug, PartialEq)]
pub struct SectionUi {
    /// An index into length, pieces, angle.
    pub range: usize,
    pub from: String,
    pub to: String,
    /// An index into as the operation, forward, backward.
    pub direction: usize,
    /// An index into as the operation, absolute, percent.
    pub feed_mode: usize,
    pub feed: String,
}

impl SectionUi {
    fn new() -> SectionUi {
        SectionUi { range: 0, from: String::new(), to: String::new(), direction: 0, feed_mode: 2, feed: "50".into() }
    }

    fn of(s: &CamTurnSection) -> SectionUi {
        let text = |e: &Option<solidcraft_engine::doc::Expr>, kind: ValueKind| e.as_ref().map_or_else(String::new, |e| shown_expr(e.as_str(), kind));
        let (range, from, to) = if s.piece_from.is_some() {
            (1, s.piece_from.map_or_else(String::new, |n| n.to_string()), s.piece_to.map_or_else(String::new, |n| n.to_string()))
        } else if s.angle_from.is_some() {
            (2, text(&s.angle_from, ValueKind::Angle), text(&s.angle_to, ValueKind::Angle))
        } else {
            (0, text(&s.from, ValueKind::Length), text(&s.to, ValueKind::Length))
        };
        let (feed_mode, feed) = match &s.feed {
            None => (0, String::new()),
            Some(CamTurnSectionFeed::Absolute { value }) => (1, shown_expr(value.as_str(), ValueKind::Length)),
            Some(CamTurnSectionFeed::Percent { value }) => (2, value.as_str().to_owned()),
        };
        let direction = match s.direction {
            None => 0,
            Some(CamTurnDirection::Forward) => 1,
            Some(CamTurnDirection::Backward) => 2,
        };
        SectionUi { range, from, to, direction, feed_mode, feed }
    }
}

/// A lead-in or lead-out: an index into auto, none, arc, line, and its size (empty: the planner's).
#[derive(Clone, Debug, PartialEq)]
pub struct LeadUi {
    pub kind: usize,
    pub size: String,
}

const LEAD_KINDS: [&str; 4] = ["auto", "none", "arc", "line"];

/// What a turning window holds.
#[derive(Clone, Debug)]
pub struct Turn {
    pub kind: TurnKind,
    pub tab: usize,
    pub setup: String,
    pub name: String,
    /// The operation in the setup this window replaces.
    pub editing: bool,
    pub tools: Vec<ToolChoice>,
    pub chosen: usize,
    pub coolant: Coolant,
    /// Inside the part (a bore); else outside. The same operation either way.
    pub inside: bool,
    /// The tool travels away from the chuck; else towards it.
    pub backward: bool,
    /// Roughing: an index into longitudinal, contour-parallel.
    pub strategy: usize,
    /// An index into ignore, follow, follow with a margin (the default).
    pub relief: usize,
    pub lead_in: LeadUi,
    pub lead_out: LeadUi,
    /// The pieces of the contour to work on (empty: all of it).
    pub contour_from: String,
    pub contour_to: String,
    pub sections: Vec<SectionUi>,
    /// Grooving: an index into radial, axial; and whether the groove is given by contour pieces.
    pub orientation: usize,
    pub by_contour: bool,
    /// Drilling: an index into centre, drill, deep.
    pub drill_kind: usize,
    /// Thread turning: an index into along the flank, radial.
    pub infeed: usize,
    /// The number fields by their command keys (the driven window's by its own).
    pub values: BTreeMap<&'static str, String>,
    pub(crate) driven: driven::Driven,
}

const RELIEFS: [&str; 3] = ["ignore", "follow", "follow_offset"];

impl Turn {
    fn new(kind: TurnKind, setup: &str, name: String, tools: Vec<ToolChoice>) -> Turn {
        let mut values = BTreeMap::new();
        for r in every(kind).into_iter().chain(driven::every()) {
            values.entry(r.key).or_insert_with(String::new);
        }
        values.insert("relief_offset", "3 deg".into());
        Turn {
            kind,
            tab: TOOL,
            setup: setup.to_owned(),
            name,
            editing: false,
            tools,
            chosen: 0,
            coolant: Coolant::Off,
            inside: false,
            backward: false,
            strategy: 0,
            relief: 2,
            lead_in: LeadUi { kind: 0, size: String::new() },
            lead_out: LeadUi { kind: 0, size: String::new() },
            contour_from: String::new(),
            contour_to: String::new(),
            sections: Vec::new(),
            orientation: 0,
            by_contour: false,
            drill_kind: 1,
            infeed: 0,
            values,
            driven: driven::Driven::new(),
        }
    }

    fn tool(&self) -> Option<&ToolChoice> {
        self.tools.get(self.chosen)
    }

    /// A comma typed as the decimal separator becomes a point.
    fn normalise_decimals(&mut self) {
        let fix = |s: &mut String| {
            if s.contains(',') {
                *s = decimal(s);
            }
        };
        self.values.values_mut().for_each(fix);
        for s in [&mut self.lead_in.size, &mut self.lead_out.size, &mut self.contour_from, &mut self.contour_to] {
            fix(s);
        }
        for sec in &mut self.sections {
            fix(&mut sec.from);
            fix(&mut sec.to);
            fix(&mut sec.feed);
        }
    }
}

/// The setups whose machine turns, in the design.
fn lathe_setups(app: &SolveApp) -> Vec<&CamSetup> {
    app.session.doc.machining.setups.iter().filter(|s| s.machine_data.as_ref().is_some_and(|m| m.technologies.turning && s.machine.as_deref() == Some(m.id.as_str()))).collect()
}

/// The setup a new operation goes to: the one picked in the Browser, else the first whose machine fits the operation (a lathe;
/// for driven tools one with a live tool and a C axis), else the first setup, where the command says what the machine lacks.
fn lathe_setup(app: &SolveApp, kind: TurnKind) -> Option<&CamSetup> {
    let settings = &app.session.doc.machining;
    let picked = app.manufacture.picked.as_ref().and_then(|(name, _)| settings.setup(name));
    let fitting = if kind == TurnKind::Driven { solidcraft_engine::ribbon::driven_setup(settings) } else { solidcraft_engine::ribbon::turning_setup(settings) };
    picked.or(fitting).or_else(|| settings.setups.first())
}

/// The tools a window of `kind` offers.
fn tools_for(app: &SolveApp, kind: TurnKind) -> Vec<ToolChoice> {
    let mut tools = tool_choices(app);
    let of = |t: &ToolChoice| t.tool["kind"].as_str().unwrap_or_default().to_owned();
    match kind {
        TurnKind::Face | TurnKind::Rough | TurnKind::Finish => {
            tools.retain(|t| matches!(of(t).as_str(), "turning_tool" | "grooving_tool" | "parting_tool" | "thread_turning_tool"));
            tools.sort_by_key(|t| of(t) != "turning_tool");
        }
        TurnKind::Groove => tools.retain(|t| of(t) == "grooving_tool"),
        TurnKind::Part => tools.retain(|t| of(t) == "parting_tool"),
        TurnKind::Drill => {
            tools.retain(|t| matches!(of(t).as_str(), "drill" | "spot_drill") && t.tool["driven"].as_bool() != Some(true));
            tools.sort_by_key(|t| of(t) != "drill");
        }
        TurnKind::Thread => tools.retain(|t| of(t) == "thread_turning_tool"),
        TurnKind::Driven => tools.retain(|t| t.tool["driven"].as_bool() == Some(true)),
    }
    tools
}

/// The window for the turning button `id`, in the setup of a machine that turns.
pub fn start(app: &SolveApp, id: &str) -> Option<(Kind, Vec<SelInput>)> {
    let kind = TurnKind::of_button(id)?;
    let setup = lathe_setup(app, kind)?;
    let label = app.tr_by_id(kind.label()).to_owned();
    let taken = |name: &str| setup.operations.iter().any(|op| op.name() == name);
    let mut count = setup.operations.len() + 1;
    while taken(&format!("{count} {label}")) {
        count += 1;
    }
    let mut c = Turn::new(kind, &setup.name, format!("{count} {label}"), tools_for(app, kind));
    if kind == TurnKind::Driven {
        c.driven.start(&mut c.values);
    }
    Some((Kind::ManufactureTurn(Box::new(c)), Vec::new()))
}

/// The window opened on the stored turning operation `name` of `setup`; OK replaces it.
pub fn for_operation(app: &SolveApp, setup: Option<&str>, name: &str) -> Result<(Kind, Vec<SelInput>), String> {
    let s = &app.session;
    let setup = match setup {
        Some(setup) => s.doc.machining.setup(setup),
        None => s.doc.machining.setups.first(),
    }
    .ok_or_else(|| tr!(app, "manufacture.setup_first").to_owned())?;
    let op = setup.operations.iter().find(|op| op.name() == name).ok_or_else(|| tr!(app, "manufacture.no_such_operation").to_owned())?;
    let kind = TurnKind::of_operation(op).ok_or_else(|| tr!(app, "manufacture.edit_faces_only").to_owned())?;
    let mut c = Turn::new(kind, &setup.name, name.to_owned(), tools_for(app, kind));
    c.editing = true;
    c.chosen = c.tools.iter().position(|t| t.number() == u64::from(op.tool())).unwrap_or(0);
    c.coolant = op.coolant();
    // The tool of the operation is the design's own: when the list lacks it, it is put first.
    if c.tools.get(c.chosen).map(|t| t.number()) != Some(u64::from(op.tool()))
        && let Some(tool) = s.doc.machining.tool(op.tool()).and_then(|t| serde_json::to_value(t).ok())
    {
        c.tools.insert(0, ToolChoice { tool, library: false, replaces: false });
        c.chosen = 0;
    }
    let (params, extra) = match op {
        CamOperation::TurnFace { params, .. } | CamOperation::TurnRough { params, .. } | CamOperation::TurnFinish { params, .. } => (serde_json::to_value(params), None),
        CamOperation::TurnGroove { params, .. } => (serde_json::to_value(params), None),
        CamOperation::TurnPart { params, .. } => (serde_json::to_value(params), None),
        CamOperation::TurnDrill { params, .. } => (serde_json::to_value(params), None),
        CamOperation::TurnThread { params, .. } => (serde_json::to_value(params), None),
        CamOperation::TurnDriven { params, .. } => (serde_json::to_value(params), Some(())),
        _ => return Err(tr!(app, "manufacture.edit_faces_only").to_owned()),
    };
    let params = params.map_err(|e| e.to_string())?;
    c.load(&params);
    if extra.is_some() {
        c.driven.load(&params, &mut c.values);
    }
    Ok((Kind::ManufactureTurn(Box::new(c)), Vec::new()))
}

/// A stored text as its field shows it.
pub(crate) fn shown_text(vk: Vk, text: &str) -> String {
    match vk {
        Vk::Length => shown_expr(text, ValueKind::Length),
        Vk::Angle => shown_expr(text, ValueKind::Angle),
        Vk::LengthBare | Vk::Plain | Vk::Count => text.to_owned(),
    }
}

/// How a stored value is shown in its field.
fn shown(vk: Vk, v: &Value) -> String {
    let text = match v {
        Value::String(s) => s.clone(),
        Value::Number(n) => n.to_string(),
        _ => return String::new(),
    };
    match vk {
        Vk::Length => shown_expr(&text, ValueKind::Length),
        Vk::Angle => shown_expr(&text, ValueKind::Angle),
        Vk::LengthBare | Vk::Plain | Vk::Count => text,
    }
}

impl Turn {
    /// Fill the window from the parameters of a stored operation (what the command took).
    fn load(&mut self, params: &Value) {
        let Some(map) = params.as_object() else { return };
        for r in every(self.kind) {
            if let Some(v) = map.get(r.key) {
                let text = shown(r.vk, v);
                self.values.insert(r.key, text);
            }
        }
        let text_of = |key: &str| map.get(key).and_then(Value::as_str).unwrap_or_default();
        self.inside = text_of("side") == "inside";
        self.backward = text_of("direction") == "backward";
        self.strategy = usize::from(text_of("strategy") == "contour_parallel");
        self.relief = RELIEFS.iter().position(|r| *r == text_of("relief")).unwrap_or(2);
        self.orientation = usize::from(text_of("orientation") == "axial");
        self.drill_kind = ["centre", "drill", "deep"].iter().position(|k| *k == text_of("kind")).unwrap_or(1);
        self.infeed = usize::from(text_of("infeed") == "radial");
        for (lead, key) in [(&mut self.lead_in, "lead_in"), (&mut self.lead_out, "lead_out")] {
            lead.kind = LEAD_KINDS.iter().position(|k| *k == map.get(key).and_then(|l| l["kind"].as_str()).unwrap_or("auto")).unwrap_or(0);
            lead.size = map.get(key).and_then(|l| l.get("size")).map(|v| shown(Vk::Length, v)).unwrap_or_default();
        }
        if let Some([a, b]) = map.get("contour").and_then(Value::as_array).map(Vec::as_slice) {
            self.contour_from = a.to_string();
            self.contour_to = b.to_string();
            self.by_contour = self.kind == TurnKind::Groove;
        }
        if let Some(sections) = map.get("sections").and_then(|s| serde_json::from_value::<Vec<CamTurnSection>>(s.clone()).ok()) {
            self.sections = sections.iter().map(SectionUi::of).collect();
        }
    }
}

pub fn title(c: &Turn) -> &'static str {
    c.kind.title()
}

pub fn command(c: &Turn) -> &'static str {
    c.kind.button()
}

/// The tab strip, the first thing the window shows. The window has no picks.
pub fn tabs(app: &SolveApp, host: &mut impl ToolBody, d: &mut Dialog) -> Vec<Range<usize>> {
    let Kind::ManufactureTurn(c) = &mut d.kind else { return Vec::new() };
    let labels = [tr!(app, "manufacture.tab.tool"), tr!(app, "manufacture.tab.geometry"), tr!(app, "manufacture.tab.heights"), tr!(app, "manufacture.tab.steps"), tr!(app, "manufacture.tab.options")];
    host.show([Field::control("manufacture_tabs", Control::Tabs { labels: &labels, targets: &crate::dialogs_manufacture::TAB_TARGETS, icons: &crate::dialogs_manufacture::TAB_ICONS, selected: &mut c.tab })]);
    Vec::new()
}

/// The rows of the page the strip shows, top to bottom.
pub fn rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Turn) -> bool {
    c.normalise_decimals();
    let entered = match c.tab {
        TOOL => tool_page(app, host, c),
        GEOMETRY => geometry_page(app, host, c),
        HEIGHTS => number_rows(app, host, c, table(c.kind, HEIGHTS)) | driven_rows(app, host, c, HEIGHTS),
        STEPS => steps_page(app, host, c),
        _ => options_page(app, host, c),
    };
    c.normalise_decimals();
    entered
}

fn driven_rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Turn, page: usize) -> bool {
    if c.kind != TurnKind::Driven {
        return false;
    }
    let rows = driven::table(c.driven.kind, page);
    number_rows(app, host, c, &rows)
}

/// The number fields `rows` of the window, top to bottom, each an expression field.
fn number_rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Turn, rows: &[Row]) -> bool {
    if rows.is_empty() {
        return false;
    }
    let automatic = tr!(app, "manufacture.automatic");
    let mut refs: Vec<(usize, &Row, &mut String)> = Vec::new();
    for (key, text) in c.values.iter_mut() {
        if let Some((at, r)) = rows.iter().enumerate().find(|(_, r)| r.key == *key) {
            refs.push((at, r, text));
        }
    }
    refs.sort_by_key(|(at, ..)| *at);
    let ids: Vec<String> = refs.iter().map(|(_, r, _)| format!("manufacture_turn_{}", r.key)).collect();
    let fields: Vec<Field<'_>> = refs
        .into_iter()
        .zip(&ids)
        .map(|((_, r, text), id)| {
            let hint = if !r.unit.is_empty() {
                r.unit
            } else if r.required {
                ""
            } else {
                automatic
            };
            Field::expr(id, app.tr_by_id(r.label), text, hint)
        })
        .collect();
    host.show(fields)
}

/// Which setups the window can work in, and the choice of one of them when there are several.
fn setup_row(app: &SolveApp, host: &mut impl ToolBody, c: &mut Turn) {
    let setups = lathe_setups(app);
    if setups.len() < 2 || c.editing {
        return;
    }
    let names: Vec<&str> = setups.iter().map(|s| s.name.as_str()).collect();
    let mut at = names.iter().position(|n| *n == c.setup).unwrap_or(0);
    host.show([Field::choice("manufacture_turn_setup", tr!(app, "manufacture.turn.setup"), &mut at, &names)]);
    if let Some(name) = names.get(at) {
        c.setup = (*name).to_owned();
    }
}

/// The tool label: its number, kind and description, and where it comes from.
fn tool_label(app: &SolveApp, tool: &ToolChoice) -> String {
    let kind = crate::manufacture_library::kind_label(app, tool.tool["kind"].as_str().unwrap_or_default());
    let source = if tool.library { tr!(app, "manufacture.library") } else { tr!(app, "manufacture.design") };
    let description = tool.tool["description"].as_str().filter(|d| !d.is_empty()).map(|d| format!("  {d}")).unwrap_or_default();
    format!("T{}  {kind}{description}  ({source})", tool.number())
}

fn choose_tool(app: &SolveApp, host: &mut impl ToolBody, c: &mut Turn) {
    if c.tools.is_empty() {
        host.show([Field::hint("manufacture_turn_no_tool", tr!(app, "manufacture.turn.no_tool"))]);
        return;
    }
    let labels: Vec<String> = c.tools.iter().map(|t| tool_label(app, t)).collect();
    let shown: Vec<&str> = labels.iter().map(String::as_str).collect();
    host.show([Field::choice("manufacture_tool", tr!(app, "manufacture.tool"), &mut c.chosen, &shown)]);
    if let Some(tool) = c.tools.get(c.chosen) {
        if tool.replaces {
            let warning = tr!(app, "manufacture.replaces_design_tool", number = &tool.number().to_string());
            host.show([Field::warning("manufacture_replaces", &warning)]);
        } else if tool.library {
            host.show([Field::hint("manufacture_copies", tr!(app, "manufacture.copied_into_design"))]);
        }
    }
}

/// The spindle's limits as the setup's machine states them: constant surface speed and the speed limit.
fn machine_info(app: &SolveApp, c: &Turn) -> Option<(bool, Option<f64>)> {
    let setup = app.session.doc.machining.setup(&c.setup)?;
    let m = setup.machine_data.as_ref()?;
    let css = m.lathe.constant_surface_speed;
    let limit = [m.max_spindle_rpm, m.lathe.css_rpm_limit.filter(|_| css)].into_iter().flatten().reduce(f64::min);
    Some((css, limit))
}

fn tool_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Turn) -> bool {
    setup_row(app, host, c);
    if c.kind == TurnKind::Driven {
        driven::kind_row(app, host, c);
    }
    choose_tool(app, host, c);
    let mut entered = if c.kind == TurnKind::Driven { driven_rows(app, host, c, TOOL) } else { number_rows(app, host, c, table(c.kind, TOOL)) };
    if c.kind != TurnKind::Driven
        && let Some((css, limit)) = machine_info(app, c)
    {
        let mode = if css { tr!(app, "manufacture.turn.css_on") } else { tr!(app, "manufacture.turn.css_off") };
        let limit = limit.map_or_else(|| tr!(app, "manufacture.turn.no_limit").to_owned(), |l| format!("{l:.0} rev/min"));
        host.show([Field::value("manufacture_turn_css", tr!(app, "manufacture.turn.spindle_mode"), mode), Field::value("manufacture_turn_machine_limit", tr!(app, "manufacture.turn.machine_limit"), &limit)]);
    }
    let machine = app.session.doc.machining.setup(&c.setup).and_then(|s| s.machine.clone());
    entered |= coolant_rows(app, host, machine.as_deref(), &mut c.coolant);
    entered
}

fn geometry_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Turn) -> bool {
    if c.kind == TurnKind::Driven {
        return driven_rows(app, host, c, GEOMETRY);
    }
    let mut entered = false;
    if c.kind.has_side() {
        let sides = [tr!(app, "manufacture.turn.outside"), tr!(app, "manufacture.turn.inside")];
        entered |= host.show([Field::binary("manufacture_turn_side", tr!(app, "manufacture.turn.side"), &mut c.inside, sides).with_help(tr!(app, "manufacture.turn.side_help"))]);
    }
    if c.kind.follows_contour() {
        let directions = [tr!(app, "manufacture.turn.forward"), tr!(app, "manufacture.turn.backward")];
        entered |= host.show([Field::binary("manufacture_turn_direction", tr!(app, "manufacture.turn.direction"), &mut c.backward, directions).with_help(tr!(app, "manufacture.turn.direction_help"))]);
        let all = tr!(app, "manufacture.turn.whole_contour");
        entered |= host.show([
            Field::expr("manufacture_turn_contour_from", tr!(app, "manufacture.turn.contour_from"), &mut c.contour_from, all),
            Field::expr("manufacture_turn_contour_to", tr!(app, "manufacture.turn.contour_to"), &mut c.contour_to, all),
        ]);
        entered |= section_rows(app, host, c);
    }
    match c.kind {
        TurnKind::Groove => {
            let orientations = [tr!(app, "manufacture.turn.radial"), tr!(app, "manufacture.turn.axial")];
            let mut axial = c.orientation == 1;
            entered |= host.show([Field::binary("manufacture_turn_orientation", tr!(app, "manufacture.turn.orientation"), &mut axial, orientations)]);
            c.orientation = usize::from(axial);
            let how = [tr!(app, "manufacture.turn.groove_by_numbers"), tr!(app, "manufacture.turn.groove_by_contour")];
            entered |= host.show([Field::binary("manufacture_turn_groove_how", tr!(app, "manufacture.turn.groove_given"), &mut c.by_contour, how)]);
            if c.by_contour {
                let none = "";
                entered |= host.show([
                    Field::expr("manufacture_turn_contour_from", tr!(app, "manufacture.turn.contour_from"), &mut c.contour_from, none),
                    Field::expr("manufacture_turn_contour_to", tr!(app, "manufacture.turn.contour_to"), &mut c.contour_to, none),
                ]);
            } else {
                let rows = table(TurnKind::Groove, GEOMETRY);
                entered |= number_rows(app, host, c, rows);
            }
        }
        TurnKind::Part => {
            host.show([Field::hint("manufacture_turn_part_hint", tr!(app, "manufacture.turn.part_hint"))]);
        }
        TurnKind::Drill => {
            host.show([Field::hint("manufacture_turn_drill_hint", tr!(app, "manufacture.turn.drill_hint"))]);
        }
        _ => {}
    }
    entered
}

/// The list of contour sections: each with its stretch, its travel direction and its feed.
fn section_rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Turn) -> bool {
    let mut entered = false;
    host.show([Field::hint("manufacture_turn_sections_hint", tr!(app, "manufacture.turn.sections_hint"))]);
    let ranges = [tr!(app, "manufacture.turn.range_length"), tr!(app, "manufacture.turn.range_pieces"), tr!(app, "manufacture.turn.range_angle")];
    let directions = [tr!(app, "manufacture.turn.as_operation"), tr!(app, "manufacture.turn.forward"), tr!(app, "manufacture.turn.backward")];
    let feeds = [tr!(app, "manufacture.turn.as_operation"), tr!(app, "manufacture.turn.feed_absolute"), tr!(app, "manufacture.turn.feed_percent")];
    let mut remove = None;
    for (i, sec) in c.sections.iter_mut().enumerate() {
        let ids: Vec<String> = ["range", "from", "to", "direction", "feed_mode", "feed", "actions"].iter().map(|k| format!("manufacture_turn_section{i}_{k}")).collect();
        let title = tr!(app, "manufacture.turn.section", number = &(i + 1).to_string()).to_owned();
        let unit = ["mm", "", "deg"][sec.range.min(2)];
        let mut drop_it = false;
        let target = format!("manufacture:turn:section{i}:remove");
        let mut fields = vec![
            Field::hint(&ids[6], &title),
            Field::choice(&ids[0], tr!(app, "manufacture.turn.range"), &mut sec.range, &ranges),
            Field::expr(&ids[1], tr!(app, "manufacture.turn.range_from"), &mut sec.from, unit),
            Field::expr(&ids[2], tr!(app, "manufacture.turn.range_to"), &mut sec.to, unit),
            Field::choice(&ids[3], tr!(app, "manufacture.turn.direction"), &mut sec.direction, &directions),
        ];
        let (absolute, show_feed) = (sec.feed_mode == 1, sec.feed_mode >= 1);
        fields.push(Field::choice(&ids[4], tr!(app, "manufacture.turn.section_feed"), &mut sec.feed_mode, &feeds));
        if show_feed {
            fields.push(Field::expr(&ids[5], tr!(app, "manufacture.turn.section_feed_value"), &mut sec.feed, if absolute { "mm/rev" } else { "%" }));
        }
        fields.push(Field::control(&target, Control::Actions { buttons: vec![(&target, tr!(app, "manufacture.turn.remove_section"), true, &mut drop_it)] }));
        entered |= host.show(fields);
        if drop_it {
            remove = Some(i);
        }
    }
    if let Some(i) = remove {
        c.sections.remove(i);
    }
    let mut add = false;
    host.show([Field::control("manufacture_turn_section_add", Control::Actions { buttons: vec![("manufacture:turn:section:add", tr!(app, "manufacture.turn.add_section"), c.sections.len() < 64, &mut add)] })]);
    if add {
        c.sections.push(SectionUi::new());
    }
    entered
}

fn steps_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Turn) -> bool {
    if c.kind == TurnKind::Driven {
        return driven_rows(app, host, c, STEPS);
    }
    let mut entered = false;
    if c.kind == TurnKind::Drill {
        let kinds = [tr!(app, "manufacture.turn.drill_centre"), tr!(app, "manufacture.turn.drill_drill"), tr!(app, "manufacture.turn.drill_deep")];
        entered |= host.show([Field::choice("manufacture_turn_drill_kind", tr!(app, "manufacture.turn.drill_kind"), &mut c.drill_kind, &kinds)]);
    }
    entered | number_rows(app, host, c, table(c.kind, STEPS))
}

fn options_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Turn) -> bool {
    let mut entered = false;
    match c.kind {
        TurnKind::Face | TurnKind::Rough | TurnKind::Finish => {
            if c.kind == TurnKind::Rough {
                let strategies = [tr!(app, "manufacture.turn.longitudinal"), tr!(app, "manufacture.turn.contour_parallel")];
                entered |= host.show([Field::choice("manufacture_turn_strategy", tr!(app, "manufacture.turn.strategy"), &mut c.strategy, &strategies)]);
            }
            let reliefs = [tr!(app, "manufacture.turn.relief_ignore"), tr!(app, "manufacture.turn.relief_follow"), tr!(app, "manufacture.turn.relief_offset_mode")];
            entered |= host.show([Field::choice("manufacture_turn_relief", tr!(app, "manufacture.turn.relief"), &mut c.relief, &reliefs).with_help(tr!(app, "manufacture.turn.relief_help"))]);
            if c.relief == 2 {
                entered |= number_rows(app, host, c, table(c.kind, OPTIONS));
            }
            let kinds = [tr!(app, "manufacture.turn.lead_auto"), tr!(app, "manufacture.turn.lead_none"), tr!(app, "manufacture.turn.lead_arc"), tr!(app, "manufacture.turn.lead_line")];
            let automatic = tr!(app, "manufacture.automatic");
            entered |= host.show([
                Field::choice("manufacture_turn_lead_in", tr!(app, "manufacture.turn.lead_in"), &mut c.lead_in.kind, &kinds),
                Field::expr("manufacture_turn_lead_in_size", tr!(app, "manufacture.turn.lead_in_size"), &mut c.lead_in.size, automatic),
                Field::choice("manufacture_turn_lead_out", tr!(app, "manufacture.turn.lead_out"), &mut c.lead_out.kind, &kinds),
                Field::expr("manufacture_turn_lead_out_size", tr!(app, "manufacture.turn.lead_out_size"), &mut c.lead_out.size, automatic),
            ]);
        }
        TurnKind::Thread => {
            let infeeds = [tr!(app, "manufacture.turn.infeed_flank"), tr!(app, "manufacture.turn.infeed_radial")];
            entered |= host.show([Field::choice("manufacture_turn_infeed", tr!(app, "manufacture.turn.infeed"), &mut c.infeed, &infeeds)]);
            if c.infeed == 0 {
                entered |= number_rows(app, host, c, table(c.kind, OPTIONS));
            }
        }
        TurnKind::Driven => entered |= driven::option_rows(app, host, c),
        _ => {
            host.show([Field::hint("manufacture_turn_no_options", tr!(app, "manufacture.turn.no_options"))]);
        }
    }
    entered
}

/// The text of a number field as the command takes it.
pub(crate) fn convert(app: &SolveApp, r: &Row, text: &str) -> Result<Value, String> {
    let doc = &app.session.doc;
    let t = decimal(text.trim());
    Ok(match r.vk {
        Vk::Length | Vk::LengthBare => json!(crate::length_input::expression(doc, &t, ValueKind::Length)),
        Vk::Angle => json!(crate::length_input::expression(doc, &t, ValueKind::Angle)),
        Vk::Plain => json!(t),
        Vk::Count => {
            let n = number(&t).filter(|n| n.fract() == 0.0 && (0.0..=1000.0).contains(n)).ok_or_else(|| tr!(app, "manufacture.needs_number", what = app.tr_by_id(r.label)).to_owned())?;
            json!(n as u32)
        }
    })
}

/// The command parameters of the number fields `rows` that hold something. A required field left empty is an error.
pub(crate) fn write_rows(app: &SolveApp, values: &BTreeMap<&'static str, String>, rows: &[Row], params: &mut Value) -> Result<(), String> {
    for r in rows {
        let text = values.get(r.key).map_or("", String::as_str);
        if text.trim().is_empty() {
            if r.required {
                return Err(tr!(app, "manufacture.needs_number", what = app.tr_by_id(r.label)).to_owned());
            }
            continue;
        }
        params[r.key] = convert(app, r, text)?;
    }
    Ok(())
}

/// A whole number of a contour piece.
fn piece(app: &SolveApp, text: &str) -> Result<u32, String> {
    number(text).filter(|n| n.fract() == 0.0 && (0.0..=1.0e6).contains(n)).map(|n| n as u32).ok_or_else(|| tr!(app, "manufacture.turn.piece_number").to_owned())
}

/// The pieces of the contour as `[first, last]`; both empty: none.
fn pieces(app: &SolveApp, c: &Turn) -> Result<Option<Value>, String> {
    match (c.contour_from.trim().is_empty(), c.contour_to.trim().is_empty()) {
        (true, true) => Ok(None),
        (false, false) => {
            let (a, b) = (piece(app, &c.contour_from)?, piece(app, &c.contour_to)?);
            if a > b {
                return Err(tr!(app, "manufacture.turn.pieces_order").to_owned());
            }
            Ok(Some(json!([a, b])))
        }
        _ => Err(tr!(app, "manufacture.turn.pieces_both").to_owned()),
    }
}

fn sections_json(app: &SolveApp, c: &Turn) -> Result<Vec<Value>, String> {
    let doc = &app.session.doc;
    let mut out = Vec::new();
    for (i, s) in c.sections.iter().enumerate() {
        let mut v = Map::new();
        if s.from.trim().is_empty() || s.to.trim().is_empty() {
            return Err(tr!(app, "manufacture.turn.section_range", number = &(i + 1).to_string()).to_owned());
        }
        match s.range {
            1 => {
                v.insert("piece_from".into(), json!(piece(app, &s.from)?));
                v.insert("piece_to".into(), json!(piece(app, &s.to)?));
            }
            2 => {
                v.insert("angle_from".into(), json!(crate::length_input::expression(doc, &decimal(&s.from), ValueKind::Angle)));
                v.insert("angle_to".into(), json!(crate::length_input::expression(doc, &decimal(&s.to), ValueKind::Angle)));
            }
            _ => {
                v.insert("from".into(), json!(crate::length_input::expression(doc, &decimal(&s.from), ValueKind::Length)));
                v.insert("to".into(), json!(crate::length_input::expression(doc, &decimal(&s.to), ValueKind::Length)));
            }
        }
        match s.direction {
            1 => drop(v.insert("direction".into(), json!("forward"))),
            2 => drop(v.insert("direction".into(), json!("backward"))),
            _ => {}
        }
        match s.feed_mode {
            0 => {}
            mode => {
                if s.feed.trim().is_empty() {
                    return Err(tr!(app, "manufacture.turn.section_feed_missing", number = &(i + 1).to_string()).to_owned());
                }
                let value = if mode == 1 { crate::length_input::expression(doc, &decimal(&s.feed), ValueKind::Length) } else { decimal(s.feed.trim()) };
                v.insert("feed".into(), json!({"mode": if mode == 1 { "absolute" } else { "percent" }, "value": value}));
            }
        }
        if s.direction == 0 && s.feed_mode == 0 {
            return Err(tr!(app, "manufacture.turn.section_empty", number = &(i + 1).to_string()).to_owned());
        }
        out.push(Value::Object(v));
    }
    Ok(out)
}

fn lead_json(app: &SolveApp, lead: &LeadUi) -> Value {
    let mut v = json!({"kind": LEAD_KINDS.get(lead.kind).copied().unwrap_or("auto")});
    if !lead.size.trim().is_empty() {
        v["size"] = json!(crate::length_input::expression(&app.session.doc, &decimal(&lead.size), ValueKind::Length));
    }
    v
}

/// The commands OK runs: copy a library tool into the design, then make the operation (or replace the one of that name).
pub fn commands(app: &SolveApp, c: &Turn, _inputs: &[SelInput]) -> Result<Vec<(String, Value)>, String> {
    let tool = c.tool().ok_or_else(|| tr!(app, "manufacture.no_tool_to_pick").to_owned())?;
    let mut params = json!({"setup": c.setup, "name": c.name, "tool": tool.number(), "coolant": c.coolant});
    let command = if c.kind == TurnKind::Driven {
        driven::write(app, c, &mut params)?;
        driven::command(c.driven.kind)
    } else {
        let rows: Vec<Row> = every(c.kind).into_iter().filter(|r| !(c.by_contour && matches!(r.key, "from" | "to" | "bottom"))).collect();
        write_rows(app, &c.values, &rows, &mut params)?;
        // The two fields of the contour that sit on another page than their table.
        if c.kind.has_side() {
            params["side"] = json!(if c.inside { "inside" } else { "outside" });
        }
        let contour = pieces(app, c)?;
        match c.kind {
            TurnKind::Face | TurnKind::Rough | TurnKind::Finish => {
                params["direction"] = json!(if c.backward { "backward" } else { "forward" });
                params["relief"] = json!(RELIEFS.get(c.relief).copied().unwrap_or("follow_offset"));
                if c.relief != 2 {
                    params.as_object_mut().map(|m| m.remove("relief_offset"));
                }
                if c.kind == TurnKind::Rough {
                    params["strategy"] = json!(if c.strategy == 1 { "contour_parallel" } else { "longitudinal" });
                }
                params["lead_in"] = lead_json(app, &c.lead_in);
                params["lead_out"] = lead_json(app, &c.lead_out);
                if let Some(contour) = contour {
                    params["contour"] = contour;
                }
                let sections = sections_json(app, c)?;
                if !sections.is_empty() {
                    params["sections"] = Value::Array(sections);
                }
            }
            TurnKind::Groove => {
                params["orientation"] = json!(if c.orientation == 1 { "axial" } else { "radial" });
                let map = params.as_object_mut();
                if c.by_contour {
                    let contour = contour.ok_or_else(|| tr!(app, "manufacture.turn.pieces_both").to_owned())?;
                    if let Some(m) = map {
                        for key in ["from", "to", "bottom"] {
                            m.remove(key);
                        }
                    }
                    params["contour"] = contour;
                }
            }
            TurnKind::Drill => params["kind"] = json!(["centre", "drill", "deep"].get(c.drill_kind).copied().unwrap_or("drill")),
            TurnKind::Thread => {
                params["infeed"] = json!(if c.infeed == 1 { "radial" } else { "flank" });
                if c.infeed == 1 {
                    params.as_object_mut().map(|m| m.remove("flank_reserve"));
                }
            }
            _ => {}
        }
        c.kind.command()
    };
    let mut made: Vec<(String, Value)> = define_command(tool).into_iter().collect();
    made.push((command.to_owned(), params));
    Ok(made)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario::Harness;
    use solidcraft_engine::doc::machining::{CamTurnLeadKind, CamTurnParams, CamTurnRelief, CamTurnSide, CamTurnStrategy};

    /// A lathe: a stepped shaft, a setup on a machine that turns, one tool of each kind in the library.
    fn lathe(h: &mut Harness) {
        for (id, p) in [
            ("sketch.create", json!({"plane": {"origin": [0, 0, 0], "x_dir": [1, 0, 0], "y_dir": [0, 0, 1]}})),
            ("sketch.line", json!({"points": [[0, 0], [12.5, 0], [12.5, -20], [20, -20], [20, -50], [0, -50]], "closed": true})),
            ("sketch.finish", json!({})),
            ("solid.revolve", json!({"axis": "Z", "angle": "360 deg", "body_name": "Shaft"})),
            ("machining.machines.save", json!({"id": "lathe-t", "name": "Lathe T", "post": "haas-lathe", "technologies": {"turning": true},
                "lathe": {"constant_surface_speed": true, "css_rpm_limit": 3000, "driven_tools": true, "c_axis": true, "turrets": 1, "stations_per_turret": 12}})),
        ] {
            h.app.run(id, p).unwrap_or_else(|e| panic!("{id}: {e}"));
        }
        let machine = h.app.run("machining.machines.list", json!({})).unwrap()["machines"].as_array().and_then(|l| l.iter().find(|m| m["id"] == "lathe-t").cloned()).expect("the saved lathe is listed");
        h.app.manufacture.machines = vec![machine];
        h.app
            .run(
                "machining.setup",
                json!({"name": "Turn", "machine": "lathe-t", "stock_spec": {"kind": "relative_cylinder", "radial_offset": 2, "front_offset": 1, "back_offset": 20, "round_up": 0},
                       "workholding": {"kind": "chuck", "end": "min", "length": 20, "diameter": 100, "body_length": 30}}),
            )
            .unwrap_or_else(|e| panic!("setup: {e}"));
        let tool = |n: u32, kind: &str, extra: Value| {
            let mut t = json!({"number": n, "kind": kind});
            for (k, v) in extra.as_object().cloned().unwrap_or_default() {
                t[k] = v;
            }
            t
        };
        h.app.manufacture.library = vec![
            tool(1, "turning_tool", json!({"cutting_speed": 200, "turning": {"insert": {"code": "DNMG150408"}, "holder": {"hand": "right", "approach_angle": 93, "shank_width": 20, "shank_height": 20}}})),
            tool(2, "grooving_tool", json!({"cutting_speed": 120, "feed_per_tooth": 0.08, "turning": {"insert": {"edge_length": 3.0, "corner_radius": 0.2}, "groove_width": 3.0, "holder": {"style": "blade"}}})),
            tool(3, "parting_tool", json!({"cutting_speed": 110, "feed_per_tooth": 0.07, "turning": {"insert": {"edge_length": 3.0}, "groove_width": 3.0, "holder": {"style": "blade"}}})),
            tool(4, "drill", json!({"diameter": 8, "flute_length": 40, "flutes": 2, "cutting_speed": 30, "feed_per_tooth": 0.04})),
            tool(5, "thread_turning_tool", json!({"cutting_speed": 100, "turning": {"insert": {"edge_length": 6.0, "corner_radius": 0.1}, "thread_profile": "iso_metric", "holder": {"style": "blade"}}})),
            tool(6, "drill", json!({"diameter": 6, "flute_length": 30, "flutes": 2, "cutting_speed": 40, "feed_per_tooth": 0.05, "spindle_rpm": 2000, "feed": 200, "driven": true})),
        ];
    }

    fn open(h: &Harness, button: &str) -> Turn {
        match start(&h.app, button) {
            Some((Kind::ManufactureTurn(c), _)) => *c,
            _ => panic!("no turning window for {button}"),
        }
    }

    fn make(h: &mut Harness, c: &Turn) -> Value {
        let mut last = Value::Null;
        for (id, params) in commands(&h.app, c, &[]).unwrap_or_else(|e| panic!("{e}")) {
            last = h.app.run(&id, params.clone()).unwrap_or_else(|e| panic!("{id} {params}: {e}"));
        }
        last
    }

    /// The window of facing has the defaults of the task: relief follows with a margin of 3 degrees, outside, forward.
    #[test]
    fn a_new_turning_window_follows_the_relief_with_three_degrees() {
        let mut h = Harness::new();
        lathe(&mut h);
        let c = open(&h, "ui.manufacture.op.turn_rough");
        assert_eq!((c.relief, c.values["relief_offset"].as_str(), c.inside, c.backward, c.setup.as_str()), (2, "3 deg", false, false, "Turn"));
        assert_eq!(c.tools.iter().map(|t| t.number()).collect::<Vec<_>>(), [1, 2, 3, 5], "the insert tools of the lathe, turning tools first");
        let made = commands(&h.app, &c, &[]).unwrap();
        assert_eq!(made.iter().map(|(id, _)| id.as_str()).collect::<Vec<_>>(), ["machining.tool.define", "machining.turn.rough"]);
        let p = &made[1].1;
        assert_eq!((p["relief"].as_str(), p["relief_offset"].as_str(), p["side"].as_str(), p["direction"].as_str(), p["strategy"].as_str()), (Some("follow_offset"), Some("3 deg"), Some("outside"), Some("forward"), Some("longitudinal")));
        assert!(p.get("depth").is_none() && p.get("feed").is_none() && p.get("speed").is_none(), "empty fields are left to the planner: {p}");
        for (id, params) in made {
            h.app.run(&id, params).unwrap();
        }
    }

    /// Every turning operation made by its window runs its command and opens again on what it stored, with the same parameters.
    #[test]
    fn every_turning_window_makes_its_operation_and_opens_on_it_again() {
        let mut h = Harness::new();
        lathe(&mut h);
        h.app.run("parameters.set", json!({"name": "ap", "value": "2.5 mm"})).ok();
        // Roughing: every field set, inside, backward, contour-parallel, sections, leads, an expression.
        let mut c = open(&h, "ui.manufacture.op.turn_rough");
        c.values.insert("depth", "ap".into());
        c.values.insert("allowance", "0,5".into());
        c.values.insert("allowance_axial", "0.4 mm".into());
        c.values.insert("feed", "0.3".into());
        c.values.insert("speed", "180".into());
        c.values.insert("rpm_limit", "2500".into());
        c.values.insert("clearance", "3".into());
        c.values.insert("retract", "1.5 mm".into());
        c.relief = 1;
        c.strategy = 1;
        c.lead_in = LeadUi { kind: 3, size: "1.5".into() };
        c.lead_out = LeadUi { kind: 1, size: String::new() };
        c.sections = vec![
            SectionUi { range: 2, from: "80".into(), to: "100 deg".into(), direction: 2, feed_mode: 2, feed: "50".into() },
            SectionUi { range: 0, from: "0".into(), to: "10".into(), direction: 0, feed_mode: 1, feed: "0.15".into() },
        ];
        make(&mut h, &c);
        let stored = h.app.session.doc.machining.setup("Turn").unwrap().operations.iter().find(|o| o.name() == c.name).cloned().unwrap();
        let CamOperation::TurnRough { params, tool, .. } = &stored else { panic!("{stored:?}") };
        assert_eq!(*tool, 1);
        assert_eq!((params.relief, params.strategy, params.side, params.direction), (CamTurnRelief::Follow, CamTurnStrategy::ContourParallel, CamTurnSide::Outside, CamTurnDirection::Forward));
        assert_eq!((params.depth.as_ref().map(|e| e.as_str()), params.rpm_limit.as_ref().map(|e| e.as_str()), params.allowance.as_ref().map(|e| e.as_str())), (Some("ap"), Some("2500"), Some("0.5 mm")));
        assert_eq!((params.lead_in.kind, params.lead_out.kind), (CamTurnLeadKind::Line, CamTurnLeadKind::None));
        assert_eq!(params.sections.len(), 2);
        let (again, _) = for_operation(&h.app, Some("Turn"), &c.name).unwrap();
        let Kind::ManufactureTurn(again) = again else { panic!("not a turning window") };
        assert!(again.editing && again.relief == 1 && again.strategy == 1 && again.sections.len() == 2);
        assert_eq!((again.sections[0].range, again.sections[0].to.as_str(), again.sections[0].direction), (2, "100 deg", 2));
        assert_eq!((again.values["depth"].as_str(), again.values["rpm_limit"].as_str(), again.values["feed"].as_str()), ("ap", "2500", "0.3 mm"));
        // Opening it and pressing OK stores the very same operation.
        let before = h.app.session.doc.machining.setup("Turn").unwrap().operations.clone();
        make(&mut h, &again);
        assert_eq!(h.app.session.doc.machining.setup("Turn").unwrap().operations, before, "no field is lost or changed on the way through the window");
    }

    /// The other turning windows: inside and outside in the same operation, grooving by walls or by contour pieces, parting,
    /// drilling, thread turning (inside too), each made, opened again and made again without change.
    #[test]
    fn grooving_parting_drilling_and_threading_round_trip() {
        let mut h = Harness::new();
        lathe(&mut h);
        let mut stored_ops = Vec::new();
        let mut roundtrip = |h: &mut Harness, c: Turn| {
            make(h, &c);
            let before = h.app.session.doc.machining.setup("Turn").unwrap().operations.clone();
            let (again, _) = for_operation(&h.app, Some("Turn"), &c.name).unwrap();
            let Kind::ManufactureTurn(again) = again else { panic!("not a turning window") };
            assert_eq!(again.kind, c.kind);
            make(h, &again);
            assert_eq!(h.app.session.doc.machining.setup("Turn").unwrap().operations, before, "{:?}", c.kind);
            stored_ops.push(c.name.clone());
        };
        let mut g = open(&h, "ui.manufacture.op.turn_groove");
        assert_eq!(g.tools.iter().map(|t| t.number()).collect::<Vec<_>>(), [2]);
        for (k, v) in [("from", "-30"), ("to", "-33"), ("bottom", "20"), ("finish_allowance", "0.1"), ("peck", "1"), ("rpm_limit", "1800")] {
            g.values.insert(k, v.into());
        }
        roundtrip(&mut h, g);
        let mut p = open(&h, "ui.manufacture.op.turn_part");
        for (k, v) in [("z", "-50"), ("chamfer", "0.5"), ("slow_feed_percent", "40"), ("pin", "1")] {
            p.values.insert(k, v.into());
        }
        roundtrip(&mut h, p);
        let mut d = open(&h, "ui.manufacture.op.turn_drill");
        assert_eq!(d.tools.iter().map(|t| t.number()).collect::<Vec<_>>(), [4], "a driven drill is not a drill of the spindle line");
        d.drill_kind = 2;
        d.values.insert("depth", "15".into());
        d.values.insert("peck", "4".into());
        d.values.insert("dwell", "0.5".into());
        roundtrip(&mut h, d);
        let mut t = open(&h, "ui.manufacture.op.turn_thread");
        for (k, v) in [("diameter", "25"), ("pitch", "1.5"), ("z", "-1"), ("length", "15"), ("passes", "7"), ("spring_passes", "2"), ("starts", "1")] {
            t.values.insert(k, v.into());
        }
        t.infeed = 1;
        roundtrip(&mut h, t);
        assert_eq!(stored_ops.len(), 4);
    }

    /// Wrong input is refused by the window with its reason; nothing is sent.
    #[test]
    fn a_turning_window_refuses_what_the_command_would() {
        let mut h = Harness::new();
        lathe(&mut h);
        let mut c = open(&h, "ui.manufacture.op.turn_finish");
        c.sections = vec![SectionUi { range: 0, from: "0".into(), to: "5".into(), direction: 0, feed_mode: 0, feed: String::new() }];
        assert!(commands(&h.app, &c, &[]).is_err(), "a section that sets neither a direction nor a feed");
        c.sections.clear();
        c.contour_from = "2".into();
        assert!(commands(&h.app, &c, &[]).is_err(), "one end of the pieces");
        c.contour_to = "1".into();
        assert!(commands(&h.app, &c, &[]).is_err(), "pieces from a higher to a lower one");
        c.contour_to = "3".into();
        assert_eq!(commands(&h.app, &c, &[]).unwrap()[1].1["contour"], json!([2, 3]));
        let d = open(&h, "ui.manufacture.op.turn_drill");
        assert!(commands(&h.app, &d, &[]).is_err(), "a drill needs its depth");
        let mut t = open(&h, "ui.manufacture.op.turn_thread");
        t.values.insert("diameter", "12".into());
        t.values.insert("length", "10".into());
        t.values.insert("passes", "2.5".into());
        assert!(commands(&h.app, &t, &[]).is_err(), "passes are a whole number");
    }

    /// The Turning tab is always there in the Manufacture workspace, with or without a machine that turns; only the driven tool
    /// button follows what the machine can do, and the plain turning buttons open their window for any setup.
    #[test]
    fn the_turning_tab_is_always_there_and_only_driven_tools_follow_the_machine() {
        let mut h = Harness::new();
        crate::manufacture::enter(&mut h.app, true).expect("enter the workspace");
        let shown = |h: &Harness| crate::workspace::visible_tabs(&h.app);
        assert_eq!(shown(&h), ["CAM MILLING", "CAM TURNING"], "no setup, no machine");
        h.app.run("machining.setup", json!({"name": "Flat"})).unwrap();
        assert_eq!(shown(&h), ["CAM MILLING", "CAM TURNING"], "a setup without a machine");
        let driven = |h: &Harness| (solidcraft_engine::find_command("ui.manufacture.op.turn_driven").expect("driven").enabled)(&h.app.session).is_ok();
        assert!(!driven(&h));
        assert!(start(&h.app, "ui.manufacture.op.turn_face").is_some(), "the window opens in any setup; the command says what the machine lacks");
        lathe(&mut h);
        assert_eq!(shown(&h), ["CAM MILLING", "CAM TURNING"]);
        assert!(driven(&h), "the test lathe has a live tool and a C axis");
    }

    /// The window of a lathe's operation is never loaded into the milling window, and a milling operation never into this one.
    #[test]
    fn a_milling_operation_is_not_a_turning_window() {
        let mut h = Harness::new();
        lathe(&mut h);
        let c = open(&h, "ui.manufacture.op.turn_face");
        make(&mut h, &c);
        assert!(crate::dialogs_manufacture::for_operation_in(&h.app, Some("Turn"), &c.name).is_err());
        assert!(for_operation(&h.app, Some("Turn"), &c.name).is_ok());
        assert!(for_operation(&h.app, Some("Turn"), "nothing").is_err());
    }

    #[test]
    fn the_turn_params_of_the_defaults_are_the_documents() {
        let params = CamTurnParams::default();
        assert_eq!((params.relief, params.relief_offset.as_str()), (CamTurnRelief::FollowOffset, "3 deg"));
    }
}
