//! The tool library of the Manufacture workspace, as two windows: the list of the cutting tools of
//! this computer's user (one file, shareable between computers) with its table and buttons, and
//! the tool editor that New, Edit and Duplicate open. The file is read and written by the
//! `machining.library.*` commands; an operation's window picks its tool from the list and the
//! design keeps its own copy.
//!
//! The editor reads left to right over its tabs (1. Tool: number, type, description and the
//! geometry the type needs; 2. Cutting data) and top to bottom on each tab. The cutting rows
//! fill themselves from the ones typed (see [`crate::cutting_fields`]).

use egui::vec2;
use serde_json::{Value, json};
use solidcraft_machining::Cutting;
use solidcraft_machining::silhouette::{Profile, Shape, outline};
use crate::ui_kit::tool_figure::ToolFigure;

use crate::SolveApp;
use crate::cutting_fields::CuttingFields;
use crate::ui_kit::{self, Button};

/// What a kind of tool has beyond the diameter, the flute length, the overall length, the shank
/// and the flutes every tool has.
struct Kind {
    id: &'static str,
    label: &'static str,
    corner_radius: bool,
    tip_angle: Option<f64>,
    tip_diameter: bool,
    pitch: bool,
    /// A ball end mill's radius is half its diameter: shown, not typed.
    ball: bool,
    /// A thread mill: teeth, neck diameter and neck length.
    thread: bool,
}

/// The editor's tab symbols; the words stay the hover text.
const TAB_ICONS: [&str; 2] = ["cam_tab_tool", "cam_tab_cutting"];

/// The kinds a tool can be, in the order the type list shows them.
const KINDS: [Kind; 9] = [
    Kind { id: "flat_endmill", label: "manufacture.flat_endmill", corner_radius: false, tip_angle: None, tip_diameter: false, pitch: false, ball: false, thread: false },
    Kind { id: "bull_endmill", label: "manufacture.bull_endmill", corner_radius: true, tip_angle: None, tip_diameter: false, pitch: false, ball: false, thread: false },
    Kind { id: "ball_endmill", label: "manufacture.ball_endmill", corner_radius: false, tip_angle: None, tip_diameter: false, pitch: false, ball: true, thread: false },
    Kind { id: "chamfer_mill", label: "manufacture.chamfer_mill", corner_radius: false, tip_angle: Some(90.0), tip_diameter: true, pitch: false, ball: false, thread: false },
    Kind { id: "face_mill", label: "manufacture.face_mill", corner_radius: false, tip_angle: None, tip_diameter: false, pitch: false, ball: false, thread: false },
    Kind { id: "drill", label: "manufacture.drill", corner_radius: false, tip_angle: Some(118.0), tip_diameter: false, pitch: false, ball: false, thread: false },
    Kind { id: "spot_drill", label: "manufacture.spot_drill", corner_radius: false, tip_angle: Some(90.0), tip_diameter: false, pitch: false, ball: false, thread: false },
    Kind { id: "tap", label: "manufacture.tap", corner_radius: false, tip_angle: None, tip_diameter: false, pitch: true, ball: false, thread: false },
    Kind { id: "thread_mill", label: "manufacture.thread_mill", corner_radius: false, tip_angle: None, tip_diameter: false, pitch: true, ball: false, thread: true },
];

/// The keys of a tool as `machining.tool.define` takes them: what a library tool is copied with.
pub(crate) const TOOL_KEYS: &[&str] = &[
    "number",
    "kind",
    "thread_teeth",
    "neck_diameter",
    "neck_length",
    "overhang",
    "tool_material",
    "diameter",
    "flute_length",
    "description",
    "flutes",
    "spindle_rpm",
    "feed",
    "plunge_feed",
    "stepdown",
    "stepover",
    "cutting_speed",
    "feed_per_tooth",
    "hmax",
    "entry_speed",
    "entry_feed_per_tooth",
    "entry_angle",
    "coolant",
    "overall_length",
    "shank_diameter",
    "corner_radius",
    "tip_angle",
    "tip_diameter",
    "pitch",
    "presets",
];

fn kind_index(id: &str) -> usize {
    KINDS.iter().position(|k| k.id == id).unwrap_or(0)
}

/// The name of the tool kind `id` in the active language (a flat end mill for one not known).
pub(crate) fn kind_label(app: &SolveApp, id: &str) -> String {
    app.tr_by_id(KINDS.get(kind_index(id)).map_or("manufacture.flat_endmill", |k| k.label)).to_owned()
}

fn text(tool: &Value, key: &str) -> String {
    tool[key].as_f64().map(|v| ((v * 1.0e4).round() / 1.0e4).to_string()).unwrap_or_default()
}

/// A stored value as it is edited: in full, so that saving does not round it.
fn exact(tool: &Value, key: &str) -> String {
    tool[key].as_f64().map(|v| v.to_string()).unwrap_or_default()
}

/// The cutting data keys a [`CutDraft`] writes, besides the coolant.
const CUT_KEYS: &[&str] = &[
    "cutting_speed",
    "feed_per_tooth",
    "spindle_rpm",
    "feed",
    "plunge_feed",
    "hmax",
    "stepdown",
    "stepover",
    "entry_speed",
    "entry_feed_per_tooth",
    "entry_angle",
];

/// One set of cutting data as it is typed: the tool's general one, or a preset for a material.
#[derive(Clone, Debug, Default)]
struct CutDraft {
    name: String,
    /// The id of the material in the material library; empty for none.
    material: String,
    trochoidal: bool,
    cut: CuttingFields,
    plunge_feed: String,
    /// The thickest chip (mm); empty: the feed per tooth counts.
    hmax: String,
    /// For going down into full material; empty: roughing works them out.
    entry_speed: String,
    entry_feed_per_tooth: String,
    entry_angle: String,
    stepdown: String,
    stepover: String,
    coolant: bool,
    /// The data these rows were filled from.
    stored: Value,
}

impl CutDraft {
    /// The cutting data of a tool, or of one of its presets: they use the same keys.
    fn of(data: &Value) -> CutDraft {
        CutDraft {
            name: data["name"].as_str().unwrap_or_default().to_owned(),
            material: data["material"].as_str().unwrap_or_default().to_owned(),
            trochoidal: data["trochoidal"].as_bool().unwrap_or(false),
            cut: CuttingFields::of(Cutting {
                vc: data["cutting_speed"].as_f64(),
                fz: data["feed_per_tooth"].as_f64(),
                n: data["spindle_rpm"].as_f64(),
                vf: data["feed"].as_f64(),
            }),
            plunge_feed: exact(data, "plunge_feed"),
            hmax: exact(data, "hmax"),
            entry_speed: exact(data, "entry_speed"),
            entry_feed_per_tooth: exact(data, "entry_feed_per_tooth"),
            entry_angle: exact(data, "entry_angle"),
            stepdown: exact(data, "stepdown"),
            stepover: exact(data, "stepover"),
            coolant: data["coolant"].as_bool().unwrap_or(false),
            stored: data.clone(),
        }
    }

    /// Write the typed and worked out values into `params`, or say which one is no number.
    fn write(&self, app: &SolveApp, size: (Option<f64>, Option<u32>), params: &mut Value) -> Result<(), String> {
        for (key, value, what) in
            [("plunge_feed", &self.plunge_feed, "manufacture.plunge_feed"), ("hmax", &self.hmax, "manufacture.hmax"), ("stepdown", &self.stepdown, "manufacture.stepdown"), ("stepover", &self.stepover, "manufacture.stepover"),
             ("entry_speed", &self.entry_speed, "manufacture.entry_speed"), ("entry_feed_per_tooth", &self.entry_feed_per_tooth, "manufacture.entry_feed_per_tooth"), ("entry_angle", &self.entry_angle, "manufacture.entry_angle")]
        {
            if !value.trim().is_empty() {
                params[key] = json!(positive(app, value, app.tr_by_id(what))?);
            }
        }
        let cutting = self.cut.values(size.0, size.1);
        // The rows round what they show (to these decimals): an untouched value keeps its own.
        for (key, value, decimals) in [("cutting_speed", cutting.vc, 1), ("feed_per_tooth", cutting.fz, 4), ("spindle_rpm", cutting.n, 0), ("feed", cutting.vf, 1)] {
            if let Some(value) = value {
                let half = 0.5 * 10f64.powi(-decimals) + 1e-9;
                let kept = self.stored[key].as_f64().filter(|stored| (stored - value).abs() <= half);
                params[key] = json!(kept.unwrap_or(value));
            }
        }
        // A tool that says nothing about coolant keeps saying nothing.
        if self.coolant || self.stored["coolant"].is_boolean() {
            params["coolant"] = json!(self.coolant);
        }
        Ok(())
    }
}

fn positive(app: &SolveApp, text: &str, what: &str) -> Result<f64, String> {
    crate::dialogs_manufacture::number(text).filter(|v| *v > 0.0).ok_or_else(|| tr!(app, "manufacture.needs_number", what = what).to_owned())
}

/// A tool as it is typed: every row is text until it is saved.
#[derive(Clone, Debug)]
struct Draft {
    number: String,
    kind: usize,
    description: String,
    diameter: String,
    flute_length: String,
    overall_length: String,
    shank_diameter: String,
    flutes: String,
    corner_radius: String,
    tip_angle: String,
    tip_diameter: String,
    pitch: String,
    thread_teeth: String,
    neck_diameter: String,
    neck_length: String,
    /// How far it reaches out of the holder (mm; empty: the flutes), and what it is made of (0 carbide, 1 steel).
    overhang: String,
    material: usize,
    /// The tool these rows were filled from (null for a new one): what the editor does not show
    /// for its kind is saved as it was.
    stored: Value,
    /// The general cutting data first, then the presets.
    sets: Vec<CutDraft>,
    /// The set the cutting data page shows.
    set: usize,
}

fn next_free(tools: &[Value]) -> u64 {
    (1..=9999_u64).find(|n| !tools.iter().any(|t| t["number"].as_u64() == Some(*n))).unwrap_or(1)
}

impl Draft {
    /// The next free number, with the starting values of a small flat end mill.
    fn new_tool(tools: &[Value]) -> Draft {
        Draft {
            number: next_free(tools).to_string(),
            kind: 0,
            description: String::new(),
            diameter: "6".into(),
            flute_length: "10".into(),
            overall_length: String::new(),
            shank_diameter: String::new(),
            flutes: "2".into(),
            corner_radius: String::new(),
            tip_angle: String::new(),
            tip_diameter: String::new(),
            pitch: String::new(),
            thread_teeth: String::new(),
            neck_diameter: String::new(),
            neck_length: String::new(),
            overhang: String::new(),
            material: 0,
            stored: Value::Null,
            sets: vec![CutDraft::default()],
            set: 0,
        }
    }

    fn of(tool: &Value) -> Draft {
        Draft {
            number: tool["number"].as_u64().map(|n| n.to_string()).unwrap_or_default(),
            kind: kind_index(tool["kind"].as_str().unwrap_or_default()),
            description: tool["description"].as_str().unwrap_or_default().to_owned(),
            diameter: exact(tool, "diameter"),
            flute_length: exact(tool, "flute_length"),
            overall_length: exact(tool, "overall_length"),
            shank_diameter: exact(tool, "shank_diameter"),
            flutes: tool["flutes"].as_u64().map(|n| n.to_string()).unwrap_or_default(),
            corner_radius: exact(tool, "corner_radius"),
            tip_angle: exact(tool, "tip_angle"),
            tip_diameter: exact(tool, "tip_diameter"),
            pitch: exact(tool, "pitch"),
            thread_teeth: tool["thread_teeth"].as_u64().map(|n| n.to_string()).unwrap_or_default(),
            neck_diameter: exact(tool, "neck_diameter"),
            neck_length: exact(tool, "neck_length"),
            overhang: exact(tool, "overhang"),
            material: usize::from(tool["tool_material"].as_str() == Some("hss")),
            stored: tool.clone(),
            sets: std::iter::once(CutDraft::of(tool)).chain(tool["presets"].as_array().into_iter().flatten().map(CutDraft::of)).collect(),
            set: 0,
        }
    }

    fn size(&self) -> (Option<f64>, Option<u32>) {
        (crate::dialogs_manufacture::number(&self.diameter), crate::dialogs_manufacture::number(&self.flutes).map(|z| z as u32))
    }

    /// Choose another kind: its usual tip angle fills an empty one.
    fn set_kind(&mut self, kind: usize) {
        self.kind = kind;
        if let Some(angle) = KINDS.get(kind).and_then(|k| k.tip_angle)
            && self.tip_angle.trim().is_empty()
        {
            self.tip_angle = angle.to_string();
        }
    }

    /// The `machining.library.save_tool` parameters, or what is wrong with the typed values.
    fn params(&self, app: &SolveApp) -> Result<Value, String> {
        let number = |text: &str, what: &str| positive(app, text, what);
        let kind = KINDS.get(self.kind).unwrap_or(&KINDS[0]);
        // Start from the stored tool while its kind stays, and take out every value a row holds: a
        // cleared row then removes its value, and what has no row here stays.
        let mut params = match &self.stored {
            Value::Object(stored) if stored.get("kind").and_then(Value::as_str) == Some(kind.id) => {
                let mut kept = stored.clone();
                kept.retain(|key, value| !value.is_null() && TOOL_KEYS.contains(&key.as_str()));
                for key in CUT_KEYS.iter().copied().chain(["coolant", "flutes", "overall_length", "shank_diameter", "overhang", "tool_material"]) {
                    kept.remove(key);
                }
                for (key, shown) in [
                    ("corner_radius", kind.corner_radius),
                    ("tip_angle", kind.tip_angle.is_some()),
                    ("tip_diameter", kind.tip_diameter),
                    ("pitch", kind.pitch),
                    ("thread_teeth", kind.thread),
                    ("neck_diameter", kind.thread),
                    ("neck_length", kind.thread),
                ] {
                    if shown {
                        kept.remove(key);
                    }
                }
                Value::Object(kept)
            }
            _ => json!({}),
        };
        params["number"] = json!(number(&self.number, tr!(app, "manufacture.library.number"))? as u64);
        params["kind"] = json!(kind.id);
        params["diameter"] = json!(number(&self.diameter, tr!(app, "manufacture.library.diameter"))?);
        params["flute_length"] = json!(number(&self.flute_length, tr!(app, "manufacture.library.flute_length"))?);
        params["description"] = json!(self.description.trim());
        let mut presets = Vec::new();
        for (i, set) in self.sets.iter().enumerate() {
            if i == 0 {
                set.write(app, self.size(), &mut params)?;
                continue;
            }
            if set.name.trim().is_empty() {
                return Err(tr!(app, "manufacture.library.preset_needs_name").to_owned());
            }
            let mut preset = json!({"name": set.name.trim(), "trochoidal": set.trochoidal});
            if !set.material.is_empty() {
                preset["material"] = json!(set.material);
            }
            set.write(app, self.size(), &mut preset)?;
            presets.push(preset);
        }
        params["presets"] = json!(presets);
        let optional = [
            ("flutes", &self.flutes, "manufacture.library.flutes", true),
            ("overall_length", &self.overall_length, "manufacture.library.overall_length", true),
            ("shank_diameter", &self.shank_diameter, "manufacture.library.shank_diameter", true),
            ("overhang", &self.overhang, "manufacture.library.overhang", true),
            ("corner_radius", &self.corner_radius, "manufacture.library.corner_radius", kind.corner_radius),
            ("tip_angle", &self.tip_angle, "manufacture.library.tip_angle", kind.tip_angle.is_some()),
            ("tip_diameter", &self.tip_diameter, "manufacture.library.tip_diameter", kind.tip_diameter),
            ("pitch", &self.pitch, "manufacture.library.pitch", kind.pitch),
            ("neck_diameter", &self.neck_diameter, "manufacture.library.neck_diameter", kind.thread),
            ("neck_length", &self.neck_length, "manufacture.library.neck_length", kind.thread),
        ];
        for (key, value, what, used) in optional {
            if !used || value.trim().is_empty() {
                continue;
            }
            // A sharp corner and a pointed tip are 0.
            let zero = matches!(key, "corner_radius" | "tip_diameter") && crate::dialogs_manufacture::number(value) == Some(0.0);
            let parsed = if zero { 0.0 } else { number(value, app.tr_by_id(what))? };
            params[key] = if key == "flutes" { json!(parsed as u64) } else { json!(parsed) };
        }
        if self.material == 1 {
            params["tool_material"] = json!("hss");
        }
        // Never guessed: thread milling steps the cutter by its teeth.
        if kind.thread {
            let teeth = crate::dialogs_manufacture::number(&self.thread_teeth)
                .filter(|n| (1.0..=1000.0).contains(n) && n.fract() == 0.0)
                .ok_or_else(|| tr!(app, "manufacture.needs_number", what = tr!(app, "manufacture.library.thread_teeth")).to_owned())?;
            params["thread_teeth"] = json!(teeth as u32);
        }
        Ok(params)
    }
}

/// The tool editor, open on a draft.
#[derive(Clone, Debug)]
struct Editor {
    draft: Draft,
    /// The number of the tool being changed; none for a new one.
    original: Option<u64>,
    tab: usize,
    error: Option<String>,
}

/// The open library window.
#[derive(Clone, Debug)]
pub(crate) struct Window {
    /// The file the tools are in, as the command reported it.
    path: String,
    selected: Option<u64>,
    filter: String,
    /// The column the table is ordered by and whether it runs upwards.
    sort: (usize, bool),
    message: Option<(String, bool)>,
    editor: Option<Editor>,
}

/// The ribbon button: open the window, or close it when it is open.
pub(crate) fn toggle(app: &mut SolveApp) {
    if app.manufacture.library_window.take().is_some() {
        return;
    }
    let mut window = Window { path: String::new(), selected: None, filter: String::new(), sort: (0, true), message: None, editor: None };
    window.reload(app);
    app.manufacture.library_window = Some(window);
}

impl Window {
    /// Read the file again.
    fn reload(&mut self, app: &mut SolveApp) {
        match app.run("machining.library.list", json!({})) {
            Ok(reply) => {
                self.path = reply["path"].as_str().unwrap_or_default().to_owned();
                app.manufacture.library = reply["tools"].as_array().cloned().unwrap_or_default();
            }
            Err(error) => {
                app.manufacture.library.clear();
                self.message = Some((error, true));
            }
        }
    }

    fn done(&mut self, app: &mut SolveApp, result: Result<Value, String>) -> bool {
        match result {
            Ok(reply) => {
                app.manufacture.library = reply["tools"].as_array().cloned().unwrap_or_default();
                self.path = reply["path"].as_str().unwrap_or(&self.path).to_owned();
                self.message = Some((tr!(app, "manufacture.library.saved").to_owned(), false));
                true
            }
            Err(error) => {
                self.message = Some((error, true));
                false
            }
        }
    }

    /// Save the editor's tool; the old number's entry goes when the number was changed.
    fn save(&mut self, app: &mut SolveApp) {
        let Some(editor) = self.editor.take() else { return };
        let result = editor.draft.params(app).and_then(|params| {
            let number = params["number"].as_u64();
            if number != editor.original && app.manufacture.library.iter().any(|t| t["number"].as_u64() == number) {
                return Err(tr!(app, "manufacture.library.number_taken", number = &number.unwrap_or_default().to_string()).to_owned());
            }
            app.run("machining.library.save_tool", params).map(|reply| (reply, number))
        });
        match result {
            Ok((reply, number)) => {
                let mut reply = reply;
                if let Some(old) = editor.original.filter(|old| Some(*old) != number)
                    && let Ok(after) = app.run("machining.library.remove_tool", json!({"number": old}))
                {
                    reply = after;
                }
                self.done(app, Ok(reply));
                self.selected = number;
            }
            Err(error) => {
                self.editor = Some(Editor { error: Some(error), ..editor });
            }
        }
    }
}

/// The columns of the cutting data under the table.
const CUTTING_COLUMNS: [&str; 6] =
    ["manufacture.material", "manufacture.library.col_vc", "manufacture.library.col_fz", "manufacture.hmax", "manufacture.library.col_n", "manufacture.library.col_vf"];

/// The cutting data of one tool as the table under the list shows it: the general set first, then one
/// row per preset, only those that hold data. Each row says which set of the editor it is.
fn cutting_rows(app: &SolveApp, tool: &Value) -> Vec<(usize, [String; 6])> {
    let materials = crate::manufacture_materials::listed(app);
    let sets = std::iter::once(tool).chain(tool["presets"].as_array().into_iter().flatten());
    sets.enumerate()
        .filter(|(_, data)| ["cutting_speed", "feed_per_tooth", "hmax", "spindle_rpm", "feed"].iter().any(|key| data[*key].as_f64().is_some()))
        .map(|(i, data)| {
            let name = if i == 0 {
                tr!(app, "manufacture.preset_general").to_owned()
            } else {
                let preset = data["name"].as_str().unwrap_or_default();
                let material = materials.iter().find(|m| Some(m.id.as_str()) == data["material"].as_str()).map(|m| m.name.as_str());
                match material {
                    Some(material) if preset.is_empty() || preset == material => material.to_owned(),
                    Some(material) => format!("{material} – {preset}"),
                    None => preset.to_owned(),
                }
            };
            (i, [name, text(data, "cutting_speed"), text(data, "feed_per_tooth"), text(data, "hmax"), text(data, "spindle_rpm"), text(data, "feed")])
        })
        .collect()
}

/// What the table shows of one tool in column `column`, for the table and for ordering it.
fn cell(app: &SolveApp, tool: &Value, column: usize) -> String {
    let number = |key: &str| text(tool, key);
    match column {
        0 => tool["number"].as_u64().map(|n| format!("T{n}")).unwrap_or_default(),
        1 => kind_label(app, tool["kind"].as_str().unwrap_or_default()),
        2 => number("diameter"),
        3 => number("flute_length"),
        4 => tool["flutes"].as_u64().map(|n| n.to_string()).unwrap_or_default(),
        5 => number("shank_diameter"),
        6 => number("overall_length"),
        7 => number("corner_radius"),
        8 => number("tip_angle"),
        _ => tool["description"].as_str().unwrap_or_default().to_owned(),
    }
}

/// The tools the filter lets through, ordered by the chosen column (numbers by value).
fn listed(app: &SolveApp, tools: &[Value], filter: &str, sort: (usize, bool)) -> Vec<Value> {
    let filter = filter.trim().to_lowercase();
    let mut rows: Vec<Value> =
        tools.iter().filter(|t| filter.is_empty() || (0..10).any(|column| cell(app, t, column).to_lowercase().contains(&filter))).cloned().collect();
    let key = |t: &Value| -> (Option<f64>, String) {
        let shown = cell(app, t, sort.0);
        let value = if sort.0 == 0 { t["number"].as_f64() } else { shown.parse::<f64>().ok() };
        (value, shown.to_lowercase())
    };
    rows.sort_by(|a, b| {
        let (a, b) = (key(a), key(b));
        let order = match (a.0, b.0) {
            (Some(x), Some(y)) => x.total_cmp(&y),
            (Some(_), None) => std::cmp::Ordering::Less,
            (None, Some(_)) => std::cmp::Ordering::Greater,
            (None, None) => a.1.cmp(&b.1),
        };
        if sort.1 { order } else { order.reverse() }
    });
    rows
}

/// What the buttons and clicks of one frame asked for.
#[derive(Default)]
struct Asked {
    pick: Option<u64>,
    sort: Option<usize>,
    new: bool,
    edit: Option<u64>,
    /// The set of cutting data the editor opens on.
    edit_set: Option<usize>,
    duplicate: bool,
    delete: bool,
    close: bool,
}

/// The windows: the list, and the editor over it while one is open.
pub(crate) fn show(app: &mut SolveApp, ctx: &egui::Context) {
    let Some(mut window) = app.manufacture.library_window.take() else { return };
    let asked = list_window(app, ctx, &mut window);
    if let Some(column) = asked.sort {
        window.sort = if window.sort.0 == column { (column, !window.sort.1) } else { (column, true) };
    }
    if asked.pick.is_some() {
        window.selected = asked.pick;
        window.message = None;
    }
    let tools = app.manufacture.library.clone();
    let chosen = window.selected.and_then(|n| tools.iter().find(|t| t["number"].as_u64() == Some(n)));
    if asked.new {
        window.editor = Some(Editor { draft: Draft::new_tool(&tools), original: None, tab: 0, error: None });
    }
    if let Some(tool) = asked.edit.and_then(|n| tools.iter().find(|t| t["number"].as_u64() == Some(n))) {
        window.selected = tool["number"].as_u64();
        let mut draft = Draft::of(tool);
        let mut tab = 0;
        if let Some(set) = asked.edit_set.filter(|set| *set < draft.sets.len()) {
            (draft.set, tab) = (set, 1);
        }
        window.editor = Some(Editor { draft, original: tool["number"].as_u64(), tab, error: None });
    }
    if asked.duplicate
        && let Some(tool) = chosen
    {
        let mut draft = Draft::of(tool);
        draft.number = next_free(&tools).to_string();
        window.editor = Some(Editor { draft, original: None, tab: 0, error: None });
    }
    if asked.delete
        && let Some(number) = window.selected
    {
        let result = app.run("machining.library.remove_tool", json!({"number": number}));
        if window.done(app, result) {
            window.selected = None;
        }
    }
    if window.editor.is_some() {
        let (closed, action) = editor_window(app, ctx, &mut window);
        match action {
            ui_kit::Action::Ok => window.save(app),
            ui_kit::Action::Cancel => window.editor = None,
            _ if closed => window.editor = None,
            _ => {}
        }
    }
    if !asked.close {
        app.manufacture.library_window = Some(window);
    }
}

fn list_window(app: &SolveApp, ctx: &egui::Context, window: &mut Window) -> Asked {
    let t = solidcraft_theme::Tokens::get();
    let mut asked = Asked::default();
    let titles: Vec<String> = [
        "manufacture.library.col_number",
        "manufacture.library.col_type",
        "manufacture.library.col_diameter",
        "manufacture.library.flute_length",
        "manufacture.library.col_flutes",
        "manufacture.library.shank_diameter",
        "manufacture.library.overall_length",
        "manufacture.library.corner_radius",
        "manufacture.library.tip_angle",
        "manufacture.library.description",
    ]
    .iter()
    .map(|id| app.tr_by_id(id).to_owned())
    .collect();
    let weights = [0.8, 1.6, 0.8, 1.2, 0.6, 0.9, 1.0, 0.8, 0.8, 2.4];
    let columns: Vec<ui_kit::Column> = titles.iter().zip(weights).map(|(title, weight)| ui_kit::Column::new(title, weight).flex()).collect();
    let rows = listed(app, &app.manufacture.library, &window.filter, window.sort);
    let selected = window.selected;
    let sort = window.sort;
    let cutting = selected.and_then(|n| app.manufacture.library.iter().find(|tool| tool["number"].as_u64() == Some(n))).map(|tool| cutting_rows(app, tool)).unwrap_or_default();
    let cutting_titles: Vec<String> = CUTTING_COLUMNS.iter().map(|id| app.tr_by_id(id).to_owned()).collect();
    let cutting_columns: Vec<ui_kit::Column> = cutting_titles.iter().zip([2.4, 0.8, 0.8, 0.8, 0.8, 0.8]).map(|(title, weight)| ui_kit::Column::new(title, weight).flex()).collect();
    let (filter, message, path) = (&mut window.filter, &window.message, &window.path);
    let title = tr!(app, "cmd.ui_manufacture_tool_library");
    let (new, edit, duplicate, delete) =
        (tr!(app, "manufacture.library.new"), tr!(app, "manufacture.library.edit"), tr!(app, "manufacture.library.duplicate"), tr!(app, "manufacture.library.delete"));
    let (mut pick, mut sort_click, mut edit_row, mut edit_set) = (None, None, None, None);
    let (mut want_new, mut want_edit, mut want_duplicate, mut want_delete) = (false, false, false, false);
    let (closed, action) = ui_kit::Window::new(egui::Id::unique("sc_manufacture_library"), "library", title)
        .fields()
        .cards(4.4)
        .actions("", tr!(app, "manufacture.library.close"), None)
        .show_with_left(
            ctx,
            true,
            |ui| {
                // The list on the left, the picture of the picked tool on the right.
                let preview_width = t.form_card_width;
                let list_width = (ui.available_width() - preview_width - t.space_12).max(t.form_card_width);
                ui.horizontal_top(|ui| {
                ui.vertical(|ui| {
                ui.set_width(list_width);
                if !path.is_empty() {
                    ui.weak(path.as_str());
                }
                ui_kit::text_row(ui, tr!(app, "manufacture.library.filter"), filter, "");
                ui.add_space(t.space_4);
                egui::ScrollArea::vertical().max_height(ui_kit::table_row_height() * 10.0).auto_shrink([false, true]).show(ui, |ui| {
                    ui_kit::table_custom(ui, "manufacture_tools", &columns, tr!(app, "manufacture.library.empty"), |ui, table| {
                        table.headers(ui, |ui, column| {
                            let arrow = if sort.0 != column { "" } else if sort.1 { " ▲" } else { " ▼" };
                            let heading = egui::RichText::new(format!("{}{arrow}", titles[column])).strong().color(t.form_dim);
                            if ui.add(egui::Label::new(heading).truncate().sense(egui::Sense::click())).clicked() {
                                sort_click = Some(column);
                            }
                            true
                        });
                        for tool in &rows {
                            let number = tool["number"].as_u64().unwrap_or_default();
                            // A cell's text covers the row and takes the click before the row's own
                            // response sees it, so the cells report it too.
                            let (mut clicked, mut double_clicked) = (false, false);
                            let response = table.row(ui, &format!("tool:{number}"), selected == Some(number), |row| {
                                for column in 0..titles.len() {
                                    let shown = row.cell(|ui| ui_kit::text(ui, &cell(app, tool, column), ui_kit::Text::Cell));
                                    clicked |= shown.clicked();
                                    double_clicked |= shown.double_clicked();
                                }
                            });
                            if response.double_clicked() || double_clicked {
                                edit_row = Some(number);
                            } else if response.clicked() || clicked {
                                pick = Some(number);
                            }
                        }
                    });
                });
                if let Some(number) = selected {
                    ui.add_space(t.space_4);
                    ui_kit::caption(ui, "", tr!(app, "manufacture.library.cutting_of_tool"));
                    egui::ScrollArea::vertical().id_salt("manufacture_tool_cutting_scroll").max_height(ui_kit::table_row_height() * 6.0).auto_shrink([false, true]).show(ui, |ui| {
                        ui_kit::table_custom(ui, "manufacture_tool_cutting", &cutting_columns, tr!(app, "manufacture.library.no_cutting"), |ui, table| {
                            table.headers(ui, |ui, column| {
                                let title = cutting_titles.get(column).map_or("", String::as_str);
                                ui.add(egui::Label::new(egui::RichText::new(title).strong().color(t.form_dim)).truncate());
                                true
                            });
                            for (set, cells) in &cutting {
                                let mut double_clicked = false;
                                let response = table.row(ui, &format!("cutting:{set}"), false, |row| {
                                    for shown in cells {
                                        double_clicked |= row.cell(|ui| ui_kit::text(ui, shown, ui_kit::Text::Cell)).double_clicked();
                                    }
                                });
                                if response.double_clicked() || double_clicked {
                                    (edit_row, edit_set) = (Some(number), Some(*set));
                                }
                            }
                        });
                    });
                }
                if let Some((message, error)) = message {
                    if *error {
                        ui.colored_label(t.error, message);
                    } else {
                        ui.weak(message);
                    }
                }
                });
                ui.vertical(|ui| {
                    ui.set_width(preview_width);
                    let chosen = selected.and_then(|n| app.manufacture.library.iter().find(|tool| tool["number"].as_u64() == Some(n)));
                    match chosen {
                        Some(tool) => preview(app, ui, &Draft::of(tool)),
                        None => {
                            ui_kit::text(ui, tr!(app, "manufacture.library.preview_pick"), ui_kit::Text::Hint("manufacture_tool_preview"));
                        }
                    }
                });
                });
            },
            |ui| {
                ui.horizontal(|ui| {
                    want_new = ui_kit::button(ui, new, Button::Primary).clicked();
                    want_edit = ui_kit::button(ui, edit, Button::Enabled(selected.is_some())).clicked();
                    want_duplicate = ui_kit::button(ui, duplicate, Button::Enabled(selected.is_some())).clicked();
                    want_delete = ui_kit::button(ui, delete, Button::Enabled(selected.is_some())).clicked();
                });
            },
        );
    asked.pick = pick.or(edit_row);
    asked.sort = sort_click;
    asked.new = want_new;
    asked.edit = edit_row.or(if want_edit { selected } else { None });
    asked.edit_set = edit_set;
    asked.duplicate = want_duplicate;
    asked.delete = want_delete;
    asked.close = closed || action == ui_kit::Action::Cancel;
    asked
}

/// The tool editor window over the list. Returns what the window closed with.
fn editor_window(app: &SolveApp, ctx: &egui::Context, window: &mut Window) -> (bool, ui_kit::Action) {
    let t = solidcraft_theme::Tokens::get();
    let Some(editor) = window.editor.as_mut() else { return (false, ui_kit::Action::None) };
    let title = if editor.original.is_some() { tr!(app, "manufacture.library.change") } else { tr!(app, "manufacture.library.add") };
    let tabs = [tr!(app, "manufacture.library.tab_tool"), tr!(app, "manufacture.library.tab_cutting")];
    let kinds: Vec<String> = KINDS.iter().map(|k| app.tr_by_id(k.label).to_owned()).collect();
    let kind_names: Vec<&str> = kinds.iter().map(String::as_str).collect();
    let (draft, tab, error) = (&mut editor.draft, &mut editor.tab, &editor.error);
    let at = ctx.content_rect().center() + vec2(t.space_24 * 2.0, t.space_24 * 2.0);
    ui_kit::Window::new(egui::Id::unique("sc_manufacture_tool_editor"), "hole", title).fields().cards(2.8).placed(egui::Align2::CENTER_CENTER, at).show(ctx, true, |ui| {
        // The fields on the left, the tool as they describe it on the right, changing as they are typed.
        let preview_width = t.form_card_width;
        ui.horizontal_top(|ui| {
            ui.vertical(|ui| {
                ui.set_width((ui.available_width() - preview_width - t.space_12).max(t.form_card_width));
                ui_kit::segmented(ui, tab, &tabs, ui_kit::Segments { page_switch: true, icons: &TAB_ICONS, icon_only: true, ..Default::default() });
                if *tab == 0 {
                    tool_page(app, ui, draft, &kind_names);
                } else {
                    cutting_page(app, ui, draft);
                }
                if let Some(error) = error {
                    ui.colored_label(t.error, error);
                }
            });
            ui.vertical(|ui| {
                ui.set_width(preview_width);
                preview(app, ui, draft);
            });
        });
    })
}

/// The side view of the tool the draft describes, or a note while its numbers are not usable yet.
fn preview(app: &SolveApp, ui: &mut egui::Ui, d: &Draft) {
    let t = solidcraft_theme::Tokens::get();
    let kind = KINDS.get(d.kind).unwrap_or(&KINDS[0]);
    let number = |text: &str| crate::dialogs_manufacture::number(text);
    let shape = Shape {
        diameter: number(&d.diameter).unwrap_or(0.0),
        flute_length: number(&d.flute_length).unwrap_or(0.0),
        overall_length: number(&d.overall_length),
        shank_diameter: number(&d.shank_diameter),
        corner_radius: kind.corner_radius.then(|| number(&d.corner_radius)).flatten(),
        tip_angle: kind.tip_angle.and_then(|_| number(&d.tip_angle)),
        tip_diameter: kind.tip_diameter.then(|| number(&d.tip_diameter)).flatten(),
        pitch: kind.pitch.then(|| number(&d.pitch)).flatten(),
    };
    match outline(Profile::of_kind(kind.id), &shape) {
        Some(outline) => {
            let figure = ToolFigure {
                outline: &outline.points,
                flutes: [outline.lower, outline.flute_top],
                width: outline.width,
                height: outline.height,
                radius: shape.diameter / 2.0,
                diameter_label: &format!("\u{2300} {}", d.diameter.trim()),
                flute_label: d.flute_length.trim(),
            };
            ui_kit::tool_figure::tool_figure(ui, tr!(app, "manufacture.library.preview"), &figure, vec2(ui.available_width(), t.control_height * 10.0));
        }
        None => {
            ui_kit::text(ui, tr!(app, "manufacture.library.preview_empty"), ui_kit::Text::Hint("manufacture_tool_preview"));
        }
    }
}

fn tool_page(app: &SolveApp, ui: &mut egui::Ui, d: &mut Draft, kinds: &[&str]) {
    ui_kit::text_row(ui, tr!(app, "manufacture.library.number"), &mut d.number, "");
    let before = d.kind;
    ui_kit::choice_row(ui, tr!(app, "manufacture.library.type"), "manufacture_tool_kind", &mut d.kind, kinds);
    if d.kind != before {
        d.set_kind(d.kind);
    }
    ui_kit::text_row(ui, tr!(app, "manufacture.library.description"), &mut d.description, "");
    let kind = KINDS.get(d.kind).unwrap_or(&KINDS[0]);
    ui_kit::text_row(ui, tr!(app, "manufacture.library.diameter"), &mut d.diameter, "mm");
    ui_kit::text_row(ui, tr!(app, "manufacture.library.flute_length"), &mut d.flute_length, "mm");
    ui_kit::text_row(ui, tr!(app, "manufacture.library.overall_length"), &mut d.overall_length, "mm");
    ui_kit::text_row(ui, tr!(app, "manufacture.library.shank_diameter"), &mut d.shank_diameter, "mm");
    ui_kit::text_row(ui, tr!(app, "manufacture.library.overhang"), &mut d.overhang, "mm");
    let materials = [tr!(app, "manufacture.library.material_carbide"), tr!(app, "manufacture.library.material_hss")];
    ui_kit::choice_row(ui, tr!(app, "manufacture.library.tool_material"), "manufacture_tool_material", &mut d.material, &materials);
    ui_kit::text_row(ui, tr!(app, "manufacture.library.flutes"), &mut d.flutes, "");
    if kind.corner_radius {
        ui_kit::text_row(ui, tr!(app, "manufacture.library.corner_radius"), &mut d.corner_radius, "mm");
    }
    if kind.ball {
        ui_kit::caption(ui, tr!(app, "manufacture.library.corner_radius"), tr!(app, "manufacture.library.ball_radius"));
    }
    if kind.tip_angle.is_some() {
        ui_kit::text_row(ui, tr!(app, "manufacture.library.tip_angle"), &mut d.tip_angle, "°");
    }
    if kind.tip_diameter {
        ui_kit::text_row(ui, tr!(app, "manufacture.library.tip_diameter"), &mut d.tip_diameter, "mm");
    }
    if kind.pitch {
        ui_kit::text_row(ui, tr!(app, "manufacture.library.pitch"), &mut d.pitch, "mm");
    }
    if kind.thread {
        ui_kit::text_row(ui, tr!(app, "manufacture.library.thread_teeth"), &mut d.thread_teeth, "");
        ui_kit::text_row(ui, tr!(app, "manufacture.library.neck_diameter"), &mut d.neck_diameter, "mm");
        ui_kit::text_row(ui, tr!(app, "manufacture.library.neck_length"), &mut d.neck_length, "mm");
    }
}

impl Draft {
    /// A new preset after the shown set, starting from its values.
    fn add_preset(&mut self) {
        let Some(shown) = self.sets.get(self.set) else { return };
        let preset = CutDraft { name: String::new(), material: String::new(), ..shown.clone() };
        self.sets.push(preset);
        self.set = self.sets.len() - 1;
    }

    /// Take the shown preset out; the general data stays.
    fn remove_preset(&mut self) {
        if self.set > 0 && self.set < self.sets.len() {
            self.sets.remove(self.set);
            self.set -= 1;
        }
    }
}

/// The cutting data: which set at the top (the general one, or a preset for one material), then
/// its rows.
fn cutting_page(app: &SolveApp, ui: &mut egui::Ui, draft: &mut Draft) {
    let (diameter, flutes) = draft.size();
    let unnamed = tr!(app, "manufacture.library.preset_new");
    let names: Vec<String> = draft
        .sets
        .iter()
        .enumerate()
        .map(|(i, set)| match i {
            0 => tr!(app, "manufacture.preset_general").to_owned(),
            _ if set.name.trim().is_empty() => unnamed.to_owned(),
            _ => set.name.clone(),
        })
        .collect();
    let shown: Vec<&str> = names.iter().map(String::as_str).collect();
    ui_kit::choice_row(ui, tr!(app, "manufacture.preset"), "manufacture_tool_preset", &mut draft.set, &shown);
    let (mut add, mut remove) = (false, false);
    ui_kit::row(ui, "", |ui| {
        add = ui_kit::button(ui, tr!(app, "manufacture.library.preset_add"), Button::Enabled(true)).clicked();
        remove = ui_kit::button(ui, tr!(app, "manufacture.library.preset_remove"), Button::Enabled(draft.set > 0)).clicked();
    });
    if add {
        draft.add_preset();
    } else if remove {
        draft.remove_preset();
    }
    let general = draft.set == 0;
    let Some(d) = draft.sets.get_mut(draft.set) else { return };
    if !general {
        let materials = crate::manufacture_materials::listed(app);
        let none = tr!(app, "manufacture.library.preset_no_material");
        let mut labels = vec![none.to_owned()];
        labels.extend(materials.iter().map(|m| m.name.clone()));
        let mut at = materials.iter().position(|m| m.id == d.material).map_or(0, |i| i + 1);
        if at == 0 && !d.material.is_empty() {
            // A material this computer's library lacks keeps its key.
            labels.push(d.material.clone());
            at = labels.len() - 1;
        }
        let before = at;
        let options: Vec<&str> = labels.iter().map(String::as_str).collect();
        ui_kit::choice_row(ui, tr!(app, "manufacture.material"), "manufacture_preset_material", &mut at, &options);
        if at != before {
            let old = labels.get(before).cloned().unwrap_or_default();
            let chosen = at.checked_sub(1).and_then(|i| materials.get(i));
            d.material = chosen.map(|m| m.id.clone()).unwrap_or_default();
            // The name follows the material until the user gives one.
            if let Some(m) = chosen
                && (d.name.trim().is_empty() || d.name == old)
            {
                d.name = m.name.clone();
            }
        }
        ui_kit::text_row(ui, tr!(app, "manufacture.library.preset_name"), &mut d.name, "");
        ui_kit::checkbox(ui, tr!(app, "manufacture.library.preset_trochoidal"), &mut d.trochoidal).on_hover_text(tr!(app, "manufacture.library.preset_trochoidal_help"));
    }
    d.cut.update(diameter, flutes);
    let calculated = tr!(app, "manufacture.calculated");
    let label = |id: &str, cell: &crate::cutting_fields::Cell| {
        let text = app.tr_by_id(id);
        if cell.computed() { format!("{text} ({calculated})") } else { text.to_owned() }
    };
    ui_kit::caption(ui, "", tr!(app, "manufacture.library.cutting_hint"));
    ui_kit::text_row(ui, &label("manufacture.cutting_speed", &d.cut.vc), &mut d.cut.vc.text, "m/min");
    ui_kit::text_row(ui, &label("manufacture.feed_per_tooth", &d.cut.fz), &mut d.cut.fz.text, "mm");
    ui_kit::text_row(ui, tr!(app, "manufacture.hmax"), &mut d.hmax, tr!(app, "manufacture.hmax_as_fz"));
    ui_kit::caption(ui, "", tr!(app, "manufacture.hmax_help"));
    ui_kit::text_row(ui, &label("manufacture.spindle", &d.cut.n), &mut d.cut.n.text, "rpm");
    ui_kit::text_row(ui, &label("manufacture.feed", &d.cut.vf), &mut d.cut.vf.text, "mm/min");
    ui_kit::text_row(ui, tr!(app, "manufacture.plunge_feed"), &mut d.plunge_feed, "mm/min");
    ui_kit::text_row(ui, tr!(app, "manufacture.stepdown"), &mut d.stepdown, "mm");
    ui_kit::text_row(ui, tr!(app, "manufacture.stepover"), &mut d.stepover, "mm");
    ui_kit::caption(ui, "", tr!(app, "manufacture.library.entry_hint"));
    let auto = tr!(app, "manufacture.automatic");
    for (id, value, unit) in [
        ("manufacture.entry_speed", &mut d.entry_speed, "m/min"),
        ("manufacture.entry_feed_per_tooth", &mut d.entry_feed_per_tooth, "mm"),
        ("manufacture.entry_angle", &mut d.entry_angle, "°"),
    ] {
        ui_kit::text_row(ui, app.tr_by_id(id), value, &format!("{auto} ({unit})"));
    }
    ui_kit::checkbox(ui, tr!(app, "manufacture.coolant"), &mut d.coolant);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario::Harness;

    /// A drilled-down tool as the editor would save it: kind-specific fields only for its kind,
    /// and the cutting data worked out from the typed rows.
    #[test]
    fn manufacture_library_editor_saves_typed_and_computed_cutting_data() {
        let h = Harness::new();
        let mut draft = Draft::new_tool(&[]);
        draft.set_kind(kind_index("bull_endmill"));
        draft.corner_radius = "0.5".into();
        draft.tip_angle = "45".into();
        draft.sets[0].cut.vc.text = "150".into();
        draft.sets[0].cut.fz.text = "0.05".into();
        draft.sets[0].cut.update(Some(6.0), Some(2));
        let params = draft.params(&h.app).unwrap();
        assert_eq!(params["kind"], "bull_endmill");
        assert_eq!(params["corner_radius"], 0.5);
        assert!(params.get("tip_angle").is_none() && params.get("pitch").is_none());
        assert_eq!(params["spindle_rpm"], 7958.0);
        assert_eq!(params["cutting_speed"], 150.0);
        assert_eq!(Draft::of(&params).kind, kind_index("bull_endmill"));
    }

    /// A preset starts from the shown values, is saved with its material, and is read back.
    #[test]
    fn manufacture_library_editor_saves_presets_for_materials() {
        let h = Harness::new();
        let mut draft = Draft::new_tool(&[]);
        draft.sets[0].cut.vc.text = "120".into();
        draft.sets[0].cut.fz.text = "0.03".into();
        draft.sets[0].cut.update(Some(6.0), Some(2));
        draft.add_preset();
        assert_eq!((draft.set, draft.sets[1].cut.vc.text.as_str()), (1, "120"));
        assert!(draft.params(&h.app).is_err(), "a preset needs a name");
        (draft.sets[1].name, draft.sets[1].material) = ("Aluminium".into(), "aluminium".into());
        draft.sets[1].cut.vc.text = "400".into();
        draft.sets[1].cut.update(Some(6.0), Some(2));
        let params = draft.params(&h.app).unwrap();
        assert_eq!((&params["cutting_speed"], &params["presets"][0]["cutting_speed"]), (&json!(120.0), &json!(400.0)));
        assert_eq!((&params["presets"][0]["material"], &params["presets"][0]["spindle_rpm"]), (&json!("aluminium"), &json!(21221.0)));
        let mut again = Draft::of(&params);
        assert_eq!((again.sets.len(), again.sets[1].name.as_str()), (2, "Aluminium"));
        again.remove_preset();
        assert_eq!(again.sets.len(), 2, "the general data stays");
        again.set = 1;
        again.remove_preset();
        assert_eq!((again.sets.len(), again.set), (1, 0));
    }

    /// Opening a stored tool and saving it again keeps every value, shown in the editor or not.
    #[test]
    fn manufacture_library_editor_keeps_every_field() {
        let h = Harness::new();
        let tool = json!({
            "number": 4, "kind": "thread_mill", "diameter": 6.0, "flute_length": 4.5, "description": "M10", "flutes": 3,
            "thread_teeth": 3, "pitch": 1.5, "neck_diameter": 4.2, "neck_length": 20.0, "spindle_rpm": 4000.0, "feed": 72.0,
            "plunge_feed": 100.0, "stepdown": 1.0, "stepover": 0.5, "cutting_speed": 75.4, "feed_per_tooth": 0.006, "hmax": 0.012_345,
            "entry_speed": 60.0, "entry_feed_per_tooth": 0.004, "entry_angle": 3.0, "coolant": false, "overall_length": 57.0,
            "shank_diameter": 6.0, "corner_radius": 0.1, "tip_angle": 60.0, "tip_diameter": 1.0, "overhang": 25.0, "tool_material": "hss",
            "presets": [{"name": "Alu", "material": "aluminium", "trochoidal": false, "feed_per_tooth": 0.01234, "spindle_rpm": 8000.0}],
        });
        assert_eq!(tool.as_object().unwrap().len(), TOOL_KEYS.len(), "every key of a tool is covered");
        let saved = Draft::of(&tool).params(&h.app).unwrap();
        for key in TOOL_KEYS.iter().filter(|key| **key != "presets") {
            assert_eq!(saved[*key], tool[*key], "{key}");
        }
        for (key, value) in tool["presets"][0].as_object().unwrap() {
            assert_eq!(&saved["presets"][0][key], value, "preset {key}");
        }
        let mut draft = Draft::of(&tool);
        draft.neck_length = String::new();
        assert!(draft.params(&h.app).unwrap().get("neck_length").is_none(), "a cleared row removes its value");
        draft.thread_teeth = String::new();
        assert!(draft.params(&h.app).is_err(), "a thread mill needs its teeth");
    }

    /// Under the list: the general data first, then the presets that hold data, each pointing at its
    /// set of the editor.
    #[test]
    fn manufacture_library_shows_the_cutting_data_of_a_tool() {
        let h = Harness::new();
        let tool = json!({"number": 1, "diameter": 6.0, "cutting_speed": 120.0, "presets": [
            {"name": "Empty", "material": "aluminium"},
            {"name": "Mine", "feed_per_tooth": 0.02, "hmax": 0.015, "feed": 300.0},
        ]});
        let rows = cutting_rows(&h.app, &tool);
        assert_eq!(rows.iter().map(|r| r.0).collect::<Vec<_>>(), [0, 2]);
        assert_eq!(rows[0].1[1], "120");
        assert_eq!(rows[1].1, ["Mine", "", "0.02", "0.015", "", "300"].map(String::from));
        assert!(cutting_rows(&h.app, &json!({"number": 2, "presets": []})).is_empty());
    }

    #[test]
    fn manufacture_library_orders_numbers_by_value_and_filters() {
        let h = Harness::new();
        let tools = vec![json!({"number": 10, "diameter": 3.0, "description": "Small"}), json!({"number": 2, "diameter": 12.0, "description": "Big"})];
        let numbers = |rows: Vec<Value>| rows.iter().map(|t| t["number"].as_u64().unwrap_or_default()).collect::<Vec<_>>();
        assert_eq!(numbers(listed(&h.app, &tools, "", (0, true))), [2, 10]);
        assert_eq!(numbers(listed(&h.app, &tools, "", (2, false))), [2, 10]);
        assert_eq!(numbers(listed(&h.app, &tools, "small", (0, true))), [10]);
    }
}
