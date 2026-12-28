//! The machine windows of the Manufacture workspace: the machines of this computer's user (one file
//! beside the tool library) in a list window, and the machine editor that New, Edit and Duplicate
//! open, with the tabs General, Axes and travel, Spindle and feed, Tool changer and coolant. The file
//! is read and written by the `machining.machines.*` commands; a setup picks its machine from the
//! list, and the machine's post writes its G-code.

use serde_json::{Value, json};
use solidcraft_machining::Technologies;

use crate::SolveApp;
use crate::ui_kit::{self, Button};

/// A machine as it is typed: every number is text until it is saved.
#[derive(Clone, Debug, Default)]
pub(crate) struct Draft {
    id: String,
    name: String,
    description: String,
    post: String,
    controller: String,
    /// Whether the rotary axes A, B and C are there.
    rotary: [bool; 3],
    travel: [String; 3],
    spindle: String,
    feed: String,
    rapid: String,
    power: String,
    acceleration: String,
    lookahead: String,
    block_rate: String,
    tool_positions: String,
    /// The kinds of [`COOLANTS`]: whether the machine has each.
    coolant: [bool; 6],
    /// What the machine can do; a new machine mills.
    technologies: Technologies,
    /// What a lathe can do besides turning; shown and saved only with the turning technology.
    lathe: LatheDraft,
    /// What a mill can do with rotary axes (3+2, 4th axis, 5 axes) and the axes; shown and saved only with the milling technology.
    tilt: TiltDraft,
}

/// The lathe capabilities as they are typed: flags, and numbers as text until they are saved.
#[derive(Clone, Debug, Default)]
struct LatheDraft {
    /// Driven tools, C axis, Y axis, counter spindle, tailstock, constant surface speed.
    flags: [bool; 6],
    turrets: String,
    stations: String,
    sub_spindle_rpm: String,
    css_limit: String,
    /// The highest speed of the driven tools (rev/min), with driven tools.
    driven_rpm: String,
    /// The control can run a path as a radius and a C angle (polar output): with driven tools and a C axis.
    polar: bool,
}

/// The lathe flags in the order of [`LatheDraft::flags`]: the keys of the machine file and the
/// words of the editor.
const LATHE_FLAGS: [(&str, &str); 6] = [
    ("driven_tools", "manufacture.machines.lathe_driven_tools"),
    ("c_axis", "manufacture.machines.lathe_c_axis"),
    ("y_axis", "manufacture.machines.lathe_y_axis"),
    ("sub_spindle", "manufacture.machines.lathe_sub_spindle"),
    ("tailstock", "manufacture.machines.lathe_tailstock"),
    ("constant_surface_speed", "manufacture.machines.lathe_css"),
];

impl LatheDraft {
    fn of(lathe: &Value) -> LatheDraft {
        let count = |key: &str| lathe[key].as_u64().filter(|n| *n > 0).map(|n| n.to_string()).unwrap_or_default();
        LatheDraft {
            flags: LATHE_FLAGS.map(|(key, _)| lathe[key].as_bool().unwrap_or(false)),
            turrets: count("turrets"),
            stations: count("stations_per_turret"),
            sub_spindle_rpm: text(lathe, "sub_spindle_max_rpm"),
            css_limit: text(lathe, "css_rpm_limit"),
            driven_rpm: text(lathe, "driven_max_rpm"),
            polar: false,
        }
    }

    /// The `lathe` parameter, or what is wrong with the typed numbers.
    fn params(&self, app: &SolveApp) -> Result<Value, String> {
        let mut out = serde_json::Map::new();
        for ((key, _), on) in LATHE_FLAGS.iter().zip(self.flags) {
            out.insert((*key).to_owned(), json!(on));
        }
        for (key, value, what) in [
            ("turrets", &self.turrets, "manufacture.machines.lathe_turrets"),
            ("stations_per_turret", &self.stations, "manufacture.machines.lathe_stations"),
            ("sub_spindle_max_rpm", &self.sub_spindle_rpm, "manufacture.machines.lathe_sub_spindle_rpm"),
            ("css_rpm_limit", &self.css_limit, "manufacture.machines.lathe_css_limit"),
            ("driven_max_rpm", &self.driven_rpm, "manufacture.machines.lathe_driven_rpm"),
        ] {
            // The two speeds are shown, and so written, only with the ability they belong to.
            let hidden = (key == "sub_spindle_max_rpm" && !self.flags[3])
                || (key == "css_rpm_limit" && !self.flags[5])
                || (key == "driven_max_rpm" && !self.flags[0]);
            if value.trim().is_empty() || hidden {
                continue;
            }
            let parsed = crate::dialogs_manufacture::number(value)
                .ok_or_else(|| tr!(app, "manufacture.needs_number", what = app.tr_by_id(what)).to_owned())?;
            out.insert(key.to_owned(), if key == "turrets" || key == "stations_per_turret" { json!(parsed as u64) } else { json!(parsed) });
        }
        Ok(Value::Object(out))
    }
}

/// The rotary axes of a mill as they are typed: the abilities, and one block of fields per axis (any
/// number), listed from the workpiece to the tool.
#[derive(Clone, Debug, Default)]
struct TiltDraft {
    /// 3+2 positioned, 4th axis, 5 axes simultaneous.
    flags: [bool; 3],
    /// The control keeps the tool tip where the program says (TCP).
    tcp: bool,
    /// The control can run a path as a radial and a rotary axis (polar output).
    polar: bool,
    axes: Vec<AxisDraft>,
}

/// One rotary axis as it is typed.
#[derive(Clone, Debug)]
struct AxisDraft {
    /// The axis word: one capital letter.
    name: String,
    /// An index into [`DIRECTIONS`]; [`OTHER_DIRECTION`] takes the typed `vector`.
    direction: usize,
    vector: [String; 3],
    /// An index into table, head.
    head: usize,
    endless: bool,
    min: String,
    max: String,
    offset: [String; 3],
}

impl Default for AxisDraft {
    fn default() -> Self {
        AxisDraft {
            name: "A".into(),
            direction: 0,
            vector: ["1".into(), "0".into(), "0".into()],
            head: 0,
            endless: false,
            min: "-360".into(),
            max: "360".into(),
            offset: Default::default(),
        }
    }
}

/// The index of "another direction" after the six plain ones.
const OTHER_DIRECTION: usize = 6;

/// The abilities in the order of [`TiltDraft::flags`]: the keys of the machine file and the words of the editor.
const TILT_FLAGS: [(&str, &str); 3] = [
    ("positioned", "manufacture.machines.rotary_positioned"),
    ("fourth", "manufacture.machines.rotary_fourth"),
    ("simultaneous", "manufacture.machines.rotary_simultaneous"),
];

/// The directions an axis turns about, as the machine file names them.
const DIRECTIONS: [&str; 6] = ["x", "-x", "y", "-y", "z", "-z"];

impl TiltDraft {
    fn of(rotary: &Value) -> TiltDraft {
        let number = |v: &Value| v.as_f64().map(|x| ((x * 1.0e4).round() / 1.0e4).to_string()).unwrap_or_default();
        TiltDraft {
            flags: TILT_FLAGS.map(|(key, _)| rotary[key].as_bool().unwrap_or(false)),
            axes: rotary["axes"]
                .as_array()
                .into_iter()
                .flatten()
                .take(solidcraft_machining::MAX_ROTARY_AXES)
                .map(|a| {
                    let (direction, vector) = match (a["direction"].as_str(), a["direction"].as_array()) {
                        (Some(word), _) => (DIRECTIONS.iter().position(|d| *d == word).unwrap_or(0), AxisDraft::default().vector),
                        (None, Some(v)) => (OTHER_DIRECTION, [number(&v[0]), number(&v[1]), number(&v[2])]),
                        _ => (0, AxisDraft::default().vector),
                    };
                    AxisDraft {
                        name: a["name"].as_str().unwrap_or("A").to_owned(),
                        direction,
                        vector,
                        endless: a["endless"].as_bool().unwrap_or(false),
                        head: usize::from(a["kind"].as_str() == Some("head")),
                        min: number(&a["min"]),
                        max: number(&a["max"]),
                        offset: [number(&a["offset"][0]), number(&a["offset"][1]), number(&a["offset"][2])],
                    }
                })
                .collect(),
            tcp: rotary["tcp"].as_bool().unwrap_or(false),
            polar: rotary["polar"].as_bool().unwrap_or(false),
        }
    }

    fn any(&self) -> bool {
        self.flags.iter().any(|f| *f)
    }

    /// The `rotary` parameter, or what is wrong with the typed numbers.
    fn params(&self, app: &SolveApp) -> Result<Value, String> {
        let parse = |text: &str, what: &str| -> Result<Option<f64>, String> {
            if text.trim().is_empty() {
                return Ok(None);
            }
            crate::dialogs_manufacture::number(text).map(Some).ok_or_else(|| tr!(app, "manufacture.needs_number", what = what).to_owned())
        };
        let mut axes = Vec::new();
        for a in &self.axes {
            let direction = if a.direction == OTHER_DIRECTION {
                let mut v = [0.0; 3];
                for (slot, text) in v.iter_mut().zip(&a.vector) {
                    *slot = parse(text, tr!(app, "manufacture.machines.rotary_vector"))?.unwrap_or(0.0);
                }
                json!(v)
            } else {
                json!(DIRECTIONS.get(a.direction).copied().unwrap_or("x"))
            };
            let mut axis =
                json!({"name": a.name.trim(), "direction": direction, "kind": if a.head == 1 { "head" } else { "table" }, "endless": a.endless});
            if let Some(v) = parse(&a.min, tr!(app, "manufacture.machines.rotary_min"))? {
                axis["min"] = json!(v);
            }
            if let Some(v) = parse(&a.max, tr!(app, "manufacture.machines.rotary_max"))? {
                axis["max"] = json!(v);
            }
            let offset: Vec<Option<f64>> =
                a.offset.iter().map(|o| parse(o, tr!(app, "manufacture.machines.rotary_offset"))).collect::<Result<_, _>>()?;
            if offset.iter().any(Option::is_some) {
                axis["offset"] = json!(offset.iter().map(|o| o.unwrap_or(0.0)).collect::<Vec<_>>());
            }
            axes.push(axis);
        }
        Ok(
            json!({"positioned": self.flags[0], "fourth": self.flags[1], "simultaneous": self.flags[2], "tcp": self.tcp, "polar": self.polar, "axes": axes}),
        )
    }
}

fn text(machine: &Value, key: &str) -> String {
    machine[key].as_f64().map(|v| ((v * 1.0e4).round() / 1.0e4).to_string()).unwrap_or_default()
}

/// The coolants a machine can have, in the order of the draft's flags: the keys of the machine file.
const COOLANTS: [(&str, solidcraft_machining::Coolant); 6] = [
    ("water", solidcraft_machining::Coolant::Water),
    ("water_through", solidcraft_machining::Coolant::WaterThrough),
    ("air", solidcraft_machining::Coolant::Air),
    ("air_through", solidcraft_machining::Coolant::AirThrough),
    ("high_pressure", solidcraft_machining::Coolant::HighPressure),
    ("high_pressure_through", solidcraft_machining::Coolant::HighPressureThrough),
];

/// The axes of a machine that is not a mill: the plain list of names.
const AXES: [&str; 3] = ["A", "B", "C"];
/// The editor's tab symbols; the words stay the hover text.
const TAB_ICONS: [&str; 4] = ["cam_machine", "cam_tab_axes", "cam_tab_cutting", "cam_tool_library"];

impl Draft {
    fn of(machine: &Value) -> Draft {
        let rotary = AXES.map(|a| machine["rotary_axes"].as_array().is_some_and(|axes| axes.iter().any(|x| x.as_str() == Some(a))));
        let c = &machine["coolants"];
        Draft {
            id: machine["id"].as_str().unwrap_or_default().to_owned(),
            name: machine["name"].as_str().unwrap_or_default().to_owned(),
            description: machine["description"].as_str().unwrap_or_default().to_owned(),
            post: machine["post"].as_str().unwrap_or_default().to_owned(),
            controller: machine["controller"].as_str().unwrap_or_default().to_owned(),
            rotary,
            travel: [text(machine, "travel_x"), text(machine, "travel_y"), text(machine, "travel_z")],
            spindle: text(machine, "max_spindle_rpm"),
            feed: text(machine, "max_feed"),
            rapid: text(machine, "max_rapid"),
            power: text(machine, "spindle_power"),
            acceleration: text(machine, "acceleration"),
            lookahead: machine["lookahead"].as_u64().map(|n| n.to_string()).unwrap_or_default(),
            block_rate: text(machine, "block_rate"),
            tool_positions: machine["tool_positions"].as_u64().filter(|n| *n > 0).map(|n| n.to_string()).unwrap_or_default(),
            // A file from before the six kinds says `flood` and `through_tool`.
            coolant: COOLANTS.map(|(k, _)| {
                let old = match k {
                    "water" => "flood",
                    "water_through" => "through_tool",
                    _ => k,
                };
                c[k].as_bool().or_else(|| c[old].as_bool()).unwrap_or(false)
            }),
            // Absent means milling only.
            technologies: serde_json::from_value(machine["technologies"].clone()).unwrap_or_default(),
            // Absent means none of it.
            lathe: LatheDraft { polar: machine["rotary"]["polar"].as_bool().unwrap_or(false), ..LatheDraft::of(&machine["lathe"]) },
            tilt: TiltDraft::of(&machine["rotary"]),
        }
    }

    /// The `machining.machines.save` parameters, or what is wrong with the typed values.
    fn params(&self, app: &SolveApp) -> Result<Value, String> {
        let mut params = json!({
            "name": self.name.trim(), "description": self.description.trim(), "post": self.post.trim(), "controller": self.controller.trim(),
            "rotary_axes": AXES.iter().zip(self.rotary).filter(|(_, on)| *on).map(|(a, _)| *a).collect::<Vec<_>>(),
            "coolants": COOLANTS.iter().zip(self.coolant).map(|((k, _), on)| ((*k).to_owned(), json!(on))).collect::<serde_json::Map<_, _>>(),
            "technologies": self.technologies,
        });
        if !self.id.is_empty() {
            params["id"] = json!(self.id);
        }
        // The lathe's capabilities belong to a machine that turns; without the technology none are saved.
        if self.technologies.turning {
            params["lathe"] = self.lathe.params(app)?;
            // Polar output of a lathe needs its C axis described as a rotary axis (about Z, without end).
            if self.lathe.polar && self.lathe.flags[0] && self.lathe.flags[1] && !self.technologies.milling {
                params["rotary"] = json!({"positioned": true, "polar": true, "axes": [{"name": "C", "direction": "z", "kind": "table", "endless": true, "min": -360.0, "max": 360.0, "offset": [0.0, 0.0, 0.0]}]});
            }
        }
        // The rotary axes belong to a mill. The old list of axis names follows the described axes.
        if self.technologies.milling && self.tilt.any() {
            params["rotary"] = self.tilt.params(app)?;
            if !self.tilt.axes.is_empty() {
                params["rotary_axes"] = json!(self.tilt.axes.iter().map(|a| a.name.trim().to_owned()).collect::<Vec<_>>());
            }
        }
        for (key, value, what) in [
            ("travel_x", &self.travel[0], "manufacture.travel_x"),
            ("travel_y", &self.travel[1], "manufacture.travel_y"),
            ("travel_z", &self.travel[2], "manufacture.travel_z"),
            ("max_spindle_rpm", &self.spindle, "manufacture.max_spindle"),
            ("max_feed", &self.feed, "manufacture.max_feed"),
            ("max_rapid", &self.rapid, "manufacture.max_rapid"),
            ("spindle_power", &self.power, "manufacture.spindle_power"),
            ("acceleration", &self.acceleration, "manufacture.acceleration"),
            ("lookahead", &self.lookahead, "manufacture.lookahead"),
            ("block_rate", &self.block_rate, "manufacture.block_rate"),
            ("tool_positions", &self.tool_positions, "manufacture.tool_positions"),
        ] {
            if value.trim().is_empty() {
                continue;
            }
            let parsed = crate::dialogs_manufacture::number(value)
                .ok_or_else(|| tr!(app, "manufacture.needs_number", what = app.tr_by_id(what)).to_owned())?;
            params[key] = if key == "tool_positions" || key == "lookahead" { json!(parsed as u64) } else { json!(parsed) };
        }
        Ok(params)
    }
}

/// The machine editor, open on a draft.
#[derive(Clone, Debug)]
struct Editor {
    draft: Draft,
    tab: usize,
    error: Option<String>,
}

/// The open machine list window.
#[derive(Clone, Debug)]
pub(crate) struct Window {
    /// The file the machines are in, as the command reported it.
    path: String,
    selected: Option<String>,
    message: Option<(String, bool)>,
    editor: Option<Editor>,
}

/// Read the machine list file again, for the windows that offer its machines. A list that cannot be
/// read offers none, and the window that wanted it says why.
pub(crate) fn refresh(app: &mut SolveApp) -> Result<String, String> {
    match app.run("machining.machines.list", json!({})) {
        Ok(reply) => {
            app.manufacture.machines = reply["machines"].as_array().cloned().unwrap_or_default();
            Ok(reply["path"].as_str().unwrap_or_default().to_owned())
        }
        Err(error) => {
            app.manufacture.machines.clear();
            Err(error)
        }
    }
}

/// The ribbon button: open the window, or close it when it is open.
pub(crate) fn toggle(app: &mut SolveApp) {
    if app.manufacture.machines_window.take().is_some() {
        return;
    }
    let mut window = Window { path: String::new(), selected: None, message: None, editor: None };
    // The editor offers the posts of the folder; they are read here, not only when the output window opens.
    if let Err(error) = super::manufacture_output::refresh_posts(app) {
        window.message = Some((error, true));
    }
    match refresh(app) {
        Ok(path) => window.path = path,
        Err(error) => window.message = Some((error, true)),
    }
    app.manufacture.machines_window = Some(window);
}

impl Window {
    fn done(&mut self, app: &mut SolveApp, result: Result<Value, String>) -> bool {
        match result {
            Ok(reply) => {
                app.manufacture.machines = reply["machines"].as_array().cloned().unwrap_or_default();
                self.path = reply["path"].as_str().unwrap_or(&self.path).to_owned();
                self.message = Some((tr!(app, "manufacture.machines.saved").to_owned(), false));
                true
            }
            Err(error) => {
                self.message = Some((error, true));
                false
            }
        }
    }

    /// Save the editor's machine; a new one is selected under the id the command made for it.
    fn save(&mut self, app: &mut SolveApp) {
        let Some(editor) = self.editor.take() else { return };
        let before = app.manufacture.machines.clone();
        let result = editor.draft.params(app).and_then(|params| app.run("machining.machines.save", params));
        match result {
            Ok(reply) => {
                let wanted = editor.draft.id.clone();
                let listed = reply["machines"].as_array().cloned().unwrap_or_default();
                let saved = listed
                    .iter()
                    .find(|m| !wanted.is_empty() && m["id"].as_str() == Some(wanted.as_str()))
                    .or_else(|| listed.iter().find(|m| !before.iter().any(|old| old["id"] == m["id"])))
                    .and_then(|m| m["id"].as_str().map(str::to_owned));
                self.done(app, Ok(reply));
                self.selected = saved;
            }
            Err(error) => self.editor = Some(Editor { error: Some(error), ..editor }),
        }
    }
}

/// What the buttons and clicks of one frame asked for.
#[derive(Default)]
struct Asked {
    pick: Option<String>,
    new: bool,
    edit: Option<String>,
    duplicate: bool,
    delete: bool,
    close: bool,
}

/// The windows: the list, and the editor over it while one is open.
pub(crate) fn show(app: &mut SolveApp, ctx: &egui::Context) {
    let Some(mut window) = app.manufacture.machines_window.take() else { return };
    let asked = list_window(app, ctx, &window);
    if asked.pick.is_some() {
        window.selected = asked.pick.clone();
        window.message = None;
    }
    let machines = app.manufacture.machines.clone();
    let find = |id: &Option<String>| id.as_deref().and_then(|id| machines.iter().find(|m| m["id"].as_str() == Some(id))).cloned();
    if asked.new {
        window.editor = Some(Editor { draft: Draft::default(), tab: 0, error: None });
    }
    if let Some(machine) = find(&asked.edit) {
        window.selected = asked.edit.clone();
        window.editor = Some(Editor { draft: Draft::of(&machine), tab: 0, error: None });
    }
    if asked.duplicate
        && let Some(machine) = find(&window.selected)
    {
        // Without its id the copy is a new machine; the command makes one from the name.
        let mut draft = Draft::of(&machine);
        draft.id.clear();
        window.editor = Some(Editor { draft, tab: 0, error: None });
    }
    if asked.delete
        && let Some(id) = window.selected.clone()
    {
        let result = app.run("machining.machines.remove", json!({"id": id}));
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
        app.manufacture.machines_window = Some(window);
    }
}

fn list_window(app: &SolveApp, ctx: &egui::Context, window: &Window) -> Asked {
    let t = solidcraft_theme::Tokens::get();
    let titles: Vec<String> = [
        "manufacture.machines.name",
        "manufacture.machines.col_axes",
        "manufacture.machines.controller",
        "manufacture.post_label",
        "manufacture.machines.description",
    ]
    .iter()
    .map(|id| app.tr_by_id(id).to_owned())
    .collect();
    let weights = [1.6, 0.6, 1.4, 1.2, 2.4];
    let columns: Vec<ui_kit::Column> = titles.iter().zip(weights).map(|(title, weight)| ui_kit::Column::new(title, weight).flex()).collect();
    let selected = window.selected.clone();
    let (path, message) = (&window.path, &window.message);
    let (new, edit, duplicate, delete) = (
        tr!(app, "manufacture.library.new"),
        tr!(app, "manufacture.library.edit"),
        tr!(app, "manufacture.library.duplicate"),
        tr!(app, "manufacture.library.delete"),
    );
    let (mut pick, mut edit_row) = (None, None);
    let (mut want_new, mut want_edit, mut want_duplicate, mut want_delete) = (false, false, false, false);
    let (closed, action) = ui_kit::Window::new(egui::Id::unique("sc_manufacture_machines"), "settings", tr!(app, "cmd.ui_manufacture_machines"))
        .fields()
        .cards(2.6)
        .actions("", tr!(app, "manufacture.library.close"), None)
        .show_with_left(
            ctx,
            true,
            |ui| {
                if !path.is_empty() {
                    ui.weak(path.as_str());
                }
                egui::ScrollArea::vertical().max_height(ui_kit::table_row_height() * 8.0).auto_shrink([false, true]).show(ui, |ui| {
                    ui_kit::table_custom(ui, "manufacture_machines", &columns, tr!(app, "manufacture.machines.empty"), |ui, table| {
                        table.headers(ui, |_, _| false);
                        for machine in &app.manufacture.machines {
                            let id = machine["id"].as_str().unwrap_or_default();
                            let rotary = machine["rotary_axes"].as_array().map_or(0, Vec::len);
                            let cells = [
                                machine["name"].as_str().unwrap_or_default().to_owned(),
                                if rotary == 0 { "3".to_owned() } else { format!("3+{rotary}") },
                                machine["controller"].as_str().unwrap_or_default().to_owned(),
                                machine["post"].as_str().unwrap_or_default().to_owned(),
                                machine["description"].as_str().unwrap_or_default().to_owned(),
                            ];
                            // A cell's text covers the row and takes the click before the row's own
                            // response sees it, so the cells report it too (as in the tool library).
                            let (mut clicked, mut double_clicked) = (false, false);
                            let response = table.row(ui, &format!("machine:{id}"), selected.as_deref() == Some(id), |row| {
                                for text in &cells {
                                    let cell = row.cell(|ui| ui_kit::text(ui, text, ui_kit::Text::Cell));
                                    clicked |= cell.clicked();
                                    double_clicked |= cell.double_clicked();
                                }
                            });
                            if response.double_clicked() || double_clicked {
                                edit_row = Some(id.to_owned());
                            } else if response.clicked() || clicked {
                                pick = Some(id.to_owned());
                            }
                        }
                    });
                });
                if let Some((message, error)) = message {
                    if *error {
                        ui.colored_label(t.error, message);
                    } else {
                        ui.weak(message);
                    }
                }
            },
            |ui| {
                ui.horizontal(|ui| {
                    want_new = ui_kit::button(ui, new, Button::Primary).clicked();
                    want_edit = ui_kit::button(ui, edit, ui_kit::Button::Enabled(selected.is_some())).clicked();
                    want_duplicate = ui_kit::button(ui, duplicate, ui_kit::Button::Enabled(selected.is_some())).clicked();
                    want_delete = ui_kit::button(ui, delete, ui_kit::Button::Enabled(selected.is_some())).clicked();
                });
            },
        );
    Asked {
        pick: pick.or_else(|| edit_row.clone()),
        new: want_new,
        edit: edit_row.or(if want_edit { window.selected.clone() } else { None }),
        duplicate: want_duplicate,
        delete: want_delete,
        close: closed || action == ui_kit::Action::Cancel,
    }
}

/// The machine editor window over the list. Returns what the window closed with.
fn editor_window(app: &SolveApp, ctx: &egui::Context, window: &mut Window) -> (bool, ui_kit::Action) {
    let t = solidcraft_theme::Tokens::get();
    let Some(editor) = window.editor.as_mut() else { return (false, ui_kit::Action::None) };
    let title = if editor.draft.id.is_empty() { tr!(app, "manufacture.machines.add") } else { tr!(app, "manufacture.machines.change") };
    let tabs = [
        tr!(app, "manufacture.machines.tab_general"),
        tr!(app, "manufacture.machines.tab_axes"),
        tr!(app, "manufacture.machines.tab_spindle"),
        tr!(app, "manufacture.machines.tab_changer"),
    ];
    let posts: Vec<String> = app.manufacture.posts.iter().filter_map(|p| p["name"].as_str().map(str::to_owned)).collect();
    let (draft, tab, error) = (&mut editor.draft, &mut editor.tab, &editor.error);
    let at = ctx.content_rect().center() + egui::vec2(t.space_24 * 2.0, t.space_24 * 2.0);
    ui_kit::Window::new(egui::Id::unique("sc_manufacture_machine_editor"), "settings", title).fields().placed(egui::Align2::CENTER_CENTER, at).show(
        ctx,
        true,
        |ui| {
            ui_kit::segmented(ui, tab, &tabs, ui_kit::Segments { page_switch: true, icons: &TAB_ICONS, icon_only: true, ..Default::default() });
            match *tab {
                0 => general_page(app, ui, draft, &posts),
                1 => axes_page(app, ui, draft),
                2 => spindle_page(app, ui, draft),
                _ => changer_page(app, ui, draft),
            }
            if let Some(error) = error {
                ui.colored_label(t.error, error);
            }
        },
    )
}

fn general_page(app: &SolveApp, ui: &mut egui::Ui, d: &mut Draft, posts: &[String]) {
    ui_kit::text_row(ui, tr!(app, "manufacture.machines.name"), &mut d.name, "");
    ui_kit::text_row(ui, tr!(app, "manufacture.machines.description"), &mut d.description, "");
    ui_kit::text_row(ui, tr!(app, "manufacture.machines.controller"), &mut d.controller, "");
    let none = tr!(app, "manufacture.machine_no_post");
    let mut names = vec![none];
    names.extend(posts.iter().map(String::as_str));
    let mut chosen = posts.iter().position(|p| *p == d.post).map_or(0, |i| i + 1);
    ui_kit::choice_row(ui, tr!(app, "manufacture.post_label"), "manufacture_machine_post", &mut chosen, &names);
    d.post = if chosen == 0 { String::new() } else { posts.get(chosen - 1).cloned().unwrap_or_default() };
    let t = &mut d.technologies;
    check_rows(
        ui,
        tr!(app, "manufacture.machines.technologies"),
        [
            (tr!(app, "manufacture.machines.tech_milling"), &mut t.milling),
            (tr!(app, "manufacture.machines.tech_turning"), &mut t.turning),
            (tr!(app, "manufacture.machines.tech_cutting"), &mut t.cutting),
            (tr!(app, "manufacture.machines.tech_printing"), &mut t.printing),
        ],
    );
}

/// One row per checkbox, the first with the label: a row is one line high, so checkboxes stacked inside one
/// row were cut off after the first.
fn check_rows<'a>(ui: &mut egui::Ui, label: &str, items: impl IntoIterator<Item = (&'a str, &'a mut bool)>) {
    for (i, (text, on)) in items.into_iter().enumerate() {
        ui_kit::row(ui, if i == 0 { label } else { "" }, |ui| {
            ui_kit::checkbox(ui, text, on);
        });
    }
}

fn axes_page(app: &SolveApp, ui: &mut egui::Ui, d: &mut Draft) {
    ui_kit::text_row(ui, tr!(app, "manufacture.travel_x"), &mut d.travel[0], "mm");
    ui_kit::text_row(ui, tr!(app, "manufacture.travel_y"), &mut d.travel[1], "mm");
    ui_kit::text_row(ui, tr!(app, "manufacture.travel_z"), &mut d.travel[2], "mm");
    if d.technologies.milling {
        tilt_rows(app, ui, &mut d.tilt);
    } else {
        ui_kit::row(ui, tr!(app, "manufacture.rotary_axes"), |ui| {
            for (axis, on) in AXES.iter().zip(d.rotary.iter_mut()) {
                ui_kit::checkbox(ui, axis, on);
            }
        });
    }
    if d.technologies.turning {
        lathe_rows(app, ui, &mut d.lathe);
    }
}

/// What a mill can do with rotary axes: a checkbox for each ability; the axes (name, direction, table or
/// head, travel, offset) appear once one is ticked.
fn tilt_rows(app: &SolveApp, ui: &mut egui::Ui, r: &mut TiltDraft) {
    ui.separator();
    ui.strong(tr!(app, "manufacture.machines.rotary"));
    ui.weak(tr!(app, "manufacture.machines.rotary_help"));
    check_rows(
        ui,
        tr!(app, "manufacture.machines.rotary_abilities"),
        TILT_FLAGS.iter().zip(r.flags.iter_mut()).map(|((_, label), on)| (app.tr_by_id(label), on)),
    );
    if !r.any() {
        return;
    }
    ui_kit::checkbox(ui, tr!(app, "manufacture.machines.rotary_tcp"), &mut r.tcp);
    ui_kit::checkbox(ui, tr!(app, "manufacture.machines.rotary_polar"), &mut r.polar);
    // A 4th axis is one axis; the other abilities take as many as the machine has.
    let most = if r.flags[0] || r.flags[2] { solidcraft_machining::MAX_ROTARY_AXES } else { 1 };
    r.axes.truncate(solidcraft_machining::MAX_ROTARY_AXES);
    if r.axes.is_empty() {
        r.axes.push(AxisDraft::default());
    }
    let other = tr!(app, "manufacture.machines.rotary_other");
    let directions = ["+X", "-X", "+Y", "-Y", "+Z", "-Z", other];
    let kinds = [tr!(app, "manufacture.machines.rotary_table"), tr!(app, "manufacture.machines.rotary_head")];
    let mut remove = None;
    let count = r.axes.len();
    for (i, a) in r.axes.iter_mut().enumerate() {
        ui.strong(tr!(app, "manufacture.machines.rotary_axis", number = &(i + 1).to_string()));
        ui_kit::text_row(ui, tr!(app, "manufacture.machines.rotary_name"), &mut a.name, "");
        ui_kit::choice_row(
            ui,
            tr!(app, "manufacture.machines.rotary_direction"),
            &format!("manufacture_rotary_direction_{i}"),
            &mut a.direction,
            &directions,
        );
        if a.direction == OTHER_DIRECTION {
            for (k, axis) in ["X", "Y", "Z"].iter().enumerate() {
                ui_kit::text_row(ui, &format!("{} {axis}", tr!(app, "manufacture.machines.rotary_vector")), &mut a.vector[k], "");
            }
        }
        ui_kit::checkbox(ui, tr!(app, "manufacture.machines.rotary_endless"), &mut a.endless);
        ui_kit::choice_row(ui, tr!(app, "manufacture.machines.rotary_kind"), &format!("manufacture_rotary_kind_{i}"), &mut a.head, &kinds);
        if !a.endless {
            ui_kit::text_row(ui, tr!(app, "manufacture.machines.rotary_min"), &mut a.min, "deg");
            ui_kit::text_row(ui, tr!(app, "manufacture.machines.rotary_max"), &mut a.max, "deg");
        }
        for (k, axis) in ["X", "Y", "Z"].iter().enumerate() {
            ui_kit::text_row(ui, &format!("{} {axis}", tr!(app, "manufacture.machines.rotary_offset")), &mut a.offset[k], "mm");
        }
        if count > 1 && ui_kit::button(ui, tr!(app, "manufacture.machines.rotary_remove"), ui_kit::Button::Enabled(true)).clicked() {
            remove = Some(i);
        }
    }
    if let Some(i) = remove {
        r.axes.remove(i);
    }
    if r.axes.len() < most && ui_kit::button(ui, tr!(app, "manufacture.machines.rotary_add"), ui_kit::Button::Enabled(true)).clicked() {
        let used = |l: &str| r.axes.iter().any(|a| a.name.trim() == l);
        let name = ["A", "B", "C", "E", "U", "V", "W"].into_iter().find(|l| !used(l)).unwrap_or("A");
        r.axes.push(AxisDraft { name: name.into(), ..AxisDraft::default() });
    }
}

/// What a lathe can do: a checkbox for each ability and the numbers that go with them.
fn lathe_rows(app: &SolveApp, ui: &mut egui::Ui, l: &mut LatheDraft) {
    ui.separator();
    ui.strong(tr!(app, "manufacture.machines.lathe"));
    ui.weak(tr!(app, "manufacture.machines.lathe_help"));
    check_rows(
        ui,
        tr!(app, "manufacture.machines.lathe_abilities"),
        LATHE_FLAGS.iter().zip(l.flags.iter_mut()).map(|((_, label), on)| (app.tr_by_id(label), on)),
    );
    ui_kit::text_row(ui, tr!(app, "manufacture.machines.lathe_turrets"), &mut l.turrets, "");
    ui_kit::text_row(ui, tr!(app, "manufacture.machines.lathe_stations"), &mut l.stations, "");
    // The flags are in the order of LATHE_FLAGS: counter spindle (3), constant surface speed (5).
    if l.flags[3] {
        ui_kit::text_row(ui, tr!(app, "manufacture.machines.lathe_sub_spindle_rpm"), &mut l.sub_spindle_rpm, "rpm");
    }
    if l.flags[5] {
        ui_kit::text_row(ui, tr!(app, "manufacture.machines.lathe_css_limit"), &mut l.css_limit, "rpm");
    }
    // Driven tools: their own speed limit, and (with the C axis) polar output.
    if l.flags[0] {
        ui_kit::text_row(ui, tr!(app, "manufacture.machines.lathe_driven_rpm"), &mut l.driven_rpm, "rpm");
        if l.flags[1] {
            ui_kit::checkbox(ui, tr!(app, "manufacture.machines.lathe_polar"), &mut l.polar);
        }
    }
}

fn spindle_page(app: &SolveApp, ui: &mut egui::Ui, d: &mut Draft) {
    ui_kit::text_row(ui, tr!(app, "manufacture.max_spindle"), &mut d.spindle, "rpm");
    ui_kit::text_row(ui, tr!(app, "manufacture.spindle_power"), &mut d.power, "kW");
    ui_kit::text_row(ui, tr!(app, "manufacture.max_feed"), &mut d.feed, "mm/min");
    ui_kit::text_row(ui, tr!(app, "manufacture.max_rapid"), &mut d.rapid, "mm/min");
    ui_kit::text_row(ui, tr!(app, "manufacture.acceleration"), &mut d.acceleration, "m/s²");
    ui_kit::text_row(ui, tr!(app, "manufacture.lookahead"), &mut d.lookahead, tr!(app, "manufacture.lookahead_unit"));
    ui.weak(tr!(app, "manufacture.lookahead_help"));
    ui_kit::text_row(ui, tr!(app, "manufacture.block_rate"), &mut d.block_rate, tr!(app, "manufacture.block_rate_unit"));
    ui.weak(tr!(app, "manufacture.block_rate_help"));
}

fn changer_page(app: &SolveApp, ui: &mut egui::Ui, d: &mut Draft) {
    ui_kit::text_row(ui, tr!(app, "manufacture.tool_positions"), &mut d.tool_positions, "");
    for ((_, kind), on) in COOLANTS.iter().zip(d.coolant.iter_mut()) {
        ui_kit::checkbox(ui, crate::dialogs_manufacture::coolant_name(app, *kind), on);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario::Harness;

    /// The window's draft makes `machining.machines.save` parameters, the commands keep the list in a
    /// file, and the posts the windows offer are the files of a posts folder.
    #[test]
    fn manufacture_machines_and_posts_come_from_files() {
        let mut h = Harness::new();
        let file = std::env::temp_dir().join(format!("sc-ui-machines-{}.json", std::process::id()));
        let path = file.to_string_lossy().into_owned();
        let _ = std::fs::remove_file(&file);
        let mut draft = Draft { name: "Bench mill".into(), post: "grbl".into(), rotary: [true, false, false], ..Draft::default() };
        draft.travel[0] = "300 mm".into();
        draft.tool_positions = "8".into();
        draft.coolant[2] = true;
        assert!(draft.technologies.milling && !draft.technologies.turning, "a new machine mills");
        assert!(Draft::of(&json!({"id":"old","name":"Old"})).technologies.milling);
        draft.technologies.turning = true;
        let mut params = draft.params(&h.app).unwrap();
        params["path"] = json!(path);
        let saved = h.app.run("machining.machines.save", params).unwrap();
        let machine = saved["machines"][0].clone();
        assert_eq!(
            (machine["id"].as_str(), machine["post"].as_str(), machine["travel_x"].as_f64(), machine["tool_positions"].as_u64()),
            (Some("bench-mill"), Some("grbl"), Some(300.0), Some(8))
        );
        let back = Draft::of(&machine);
        assert!(back.technologies.milling && back.technologies.turning && !back.technologies.cutting && !back.technologies.printing);
        assert!(back.rotary[0] && !back.rotary[1] && back.coolant[2] && !back.coolant[0] && back.travel[0] == "300" && back.post == "grbl");
        draft.travel[1] = "wide".into();
        assert!(draft.params(&h.app).is_err());
        let removed = h.app.run("machining.machines.remove", json!({"path": path, "id": "bench-mill"})).unwrap();
        assert_eq!(removed["machines"], json!([]));
        let _ = std::fs::remove_file(&file);

        let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/machining/posts");
        let posts = h.app.run("machining.posts.list", json!({"posts_dir": folder})).unwrap();
        let names: Vec<&str> = posts["posts"].as_array().unwrap().iter().filter_map(|p| p["name"].as_str()).collect();
        // The folder holds one file per post (D6 added the two for lathes): sorted by name, linuxcnc is the fifth.
        assert_eq!(names, ["grbl", "haas", "haas-classic", "haas-lathe", "linuxcnc", "mach3", "sinumerik-840d", "sinumerik-iso-turn"]);
        assert!(posts["posts"][4]["description"].as_str().is_some_and(|d| !d.is_empty()));
    }

    /// The lathe's abilities are written only for a machine that turns, come back through the editor
    /// unchanged, and a machine without them reads as none.
    #[test]
    fn manufacture_machines_lathe_abilities_follow_the_turning_technology() {
        let mut h = Harness::new();
        let file = std::env::temp_dir().join(format!("sc-ui-lathe-{}.json", std::process::id()));
        let path = file.to_string_lossy().into_owned();
        let _ = std::fs::remove_file(&file);
        let mut draft = Draft { name: "Lathe".into(), ..Draft::default() };
        draft.lathe.flags = [true, true, false, true, false, true];
        draft.lathe.turrets = "2".into();
        draft.lathe.stations = "12".into();
        draft.lathe.sub_spindle_rpm = "5000".into();
        draft.lathe.css_limit = "4000".into();
        // A milling machine saves none of it, even with the flags set in the draft.
        assert!(draft.params(&h.app).unwrap().get("lathe").is_none());
        draft.technologies.turning = true;
        let mut params = draft.params(&h.app).unwrap();
        assert_eq!(
            (params["lathe"]["c_axis"].as_bool(), params["lathe"]["y_axis"].as_bool(), params["lathe"]["turrets"].as_u64()),
            (Some(true), Some(false), Some(2))
        );
        params["path"] = json!(path);
        let saved = h.app.run("machining.machines.save", params).unwrap();
        let back = Draft::of(&saved["machines"][0]);
        assert_eq!(back.lathe.flags, [true, true, false, true, false, true]);
        assert_eq!(
            (back.lathe.turrets.as_str(), back.lathe.stations.as_str(), back.lathe.sub_spindle_rpm.as_str(), back.lathe.css_limit.as_str()),
            ("2", "12", "5000", "4000")
        );
        // A typed number that is none says so.
        draft.lathe.turrets = "many".into();
        assert!(draft.params(&h.app).is_err());
        // A machine file without the field has none of it.
        let old = Draft::of(&json!({"id": "old", "name": "Old", "technologies": {"turning": true}}));
        assert_eq!(old.lathe.flags, [false; 6]);
        assert!(old.lathe.turrets.is_empty());
        let _ = std::fs::remove_file(&file);
    }

    /// A listed machine of the library file comes back through the editor draft unchanged.
    #[test]
    fn manufacture_machines_library_machine_saves_unchanged_from_its_draft() {
        let h = Harness::new();
        let machine = json!({"id": "minifr-se", "name": "Minifräse", "description": "d", "post": "", "controller": "Mach3", "rotary_axes": ["B"],
            "travel_x": 300.0, "travel_y": 400.0, "travel_z": 110.0, "max_spindle_rpm": 12000.0, "max_feed": 2000.0, "max_rapid": 2500.0,
            "spindle_power": 0.3, "acceleration": null, "lookahead": null, "block_rate": null, "tool_positions": 0,
            "coolants": {"flood": false, "mist": false, "air": false, "through_tool": false},
            "technologies": {"milling": true, "turning": false, "cutting": false, "printing": false}});
        let params = Draft::of(&machine).params(&h.app).unwrap();
        assert_eq!(
            (params["id"].as_str(), params["travel_y"].as_f64(), params["rotary_axes"].clone()),
            (Some("minifr-se"), Some(400.0), json!(["B"]))
        );
        assert!(params.get("acceleration").is_none() && params.get("lookahead").is_none() && params.get("tool_positions").is_none());
    }

    /// The rotary fields of a mill: the ticked abilities and the axes make the `rotary` parameter, the machine file keeps
    /// them, and the editor reads them back; with nothing ticked (or no milling) nothing is sent.
    #[test]
    fn manufacture_machine_rotary_fields_round_trip() {
        let h = Harness::new();
        let mut draft = Draft { name: "Mini".into(), ..Draft::default() };
        assert!(draft.params(&h.app).unwrap().get("rotary").is_none(), "nothing ticked: no rotary parameter");
        draft.tilt.flags = [true, true, false];
        draft.tilt.axes = vec![AxisDraft {
            direction: 1,
            min: "-120".into(),
            max: "120".into(),
            offset: ["0".into(), "5".into(), String::new()],
            ..AxisDraft::default()
        }];
        let params = draft.params(&h.app).unwrap();
        assert_eq!(
            params["rotary"]["axes"][0],
            json!({"name": "A", "direction": "-x", "kind": "table", "endless": false, "min": -120.0, "max": 120.0, "offset": [0.0, 5.0, 0.0]}),
            "{params}"
        );
        assert_eq!((params["rotary"]["positioned"].clone(), params["rotary"]["fourth"].clone()), (json!(true), json!(true)));
        assert_eq!(params["rotary_axes"], json!(["A"]), "the old list follows the described axes");
        let back = TiltDraft::of(&params["rotary"]);
        assert_eq!(
            (back.flags, back.axes.len(), back.axes[0].direction, back.axes[0].min.as_str(), back.axes[0].offset[1].as_str()),
            ([true, true, false], 1, 1, "-120", "5")
        );
        // Any number of axes, any name, any direction vector, an endless one: what is typed is what the machine file gets.
        let mut wide = draft.clone();
        wide.tilt.flags = [true, true, true];
        wide.tilt.tcp = true;
        wide.tilt.polar = true;
        wide.tilt.axes.push(AxisDraft {
            name: "E".into(),
            direction: OTHER_DIRECTION,
            vector: ["0".into(), "1".into(), "1".into()],
            head: 1,
            ..AxisDraft::default()
        });
        wide.tilt.axes.push(AxisDraft { name: "C".into(), endless: true, direction: 4, ..AxisDraft::default() });
        let params = wide.params(&h.app).unwrap();
        assert_eq!(params["rotary"]["axes"][1]["direction"], json!([0.0, 1.0, 1.0]), "{params}");
        assert_eq!(
            (params["rotary"]["axes"].as_array().unwrap().len(), params["rotary"]["axes"][2]["endless"].clone(), params["rotary"]["tcp"].clone()),
            (3, json!(true), json!(true))
        );
        assert_eq!(params["rotary"]["polar"], json!(true));
        assert_eq!(params["rotary_axes"], json!(["A", "E", "C"]));
        let back = TiltDraft::of(&params["rotary"]);
        assert_eq!((back.axes[1].direction, back.axes[1].vector[2].as_str(), back.axes[2].endless, back.tcp), (OTHER_DIRECTION, "1", true, true));
        assert!(back.polar);
        draft.tilt.axes[0].min = "wide".into();
        assert!(draft.params(&h.app).is_err(), "a typed angle that is not a number is said so");
        draft.technologies = Technologies { milling: false, turning: true, ..Technologies::default() };
        draft.tilt.axes[0].min = "-120".into();
        assert!(draft.params(&h.app).unwrap().get("rotary").is_none(), "a lathe has no rotary axes of a mill");
    }

    /// Clicking a machine's row (its cell text) selects it, and a double-click opens the editor.
    #[test]
    fn manufacture_machines_row_click_selects_and_double_click_edits() {
        let mut h = Harness::new();
        h.app.manufacture.machines = vec![
            json!({"id": "a", "name": "Alpha mill", "rotary_axes": [], "coolants": {}}),
            json!({"id": "b", "name": "Beta router", "rotary_axes": ["B"], "coolants": {}}),
        ];
        h.app.manufacture.machines_window = Some(Window { path: String::new(), selected: None, message: None, editor: None });
        h.call("ui.workspace", json!({"workspace": "manufacture"}));
        h.frames(4);
        let selected = |h: &Harness| h.app.manufacture.machines_window.as_ref().and_then(|w| w.selected.clone());
        let at = h.widget("Beta router").expect("the machine's row is on screen");
        h.step(&json!({"click": at})).unwrap();
        h.frames(2);
        assert_eq!(selected(&h).as_deref(), Some("b"));
        // Past the double-click delay, so the first click of the pair is not the second of a double.
        h.frames(40);
        assert!(h.app.manufacture.machines_window.as_ref().is_some_and(|w| w.editor.is_none()), "a single click opens no editor");
        let at = h.widget("Alpha mill").expect("row");
        h.step(&json!({"click": at, "double": true})).unwrap();
        h.frames(1);
        let window = h.app.manufacture.machines_window.as_ref().unwrap();
        assert_eq!(window.selected.as_deref(), Some("a"));
        assert_eq!(
            window.editor.as_ref().map(|e| e.draft.name.as_str()),
            Some("Alpha mill"),
            "the double-click opens the editor on the row's machine"
        );
        h.frames(3);
        assert!(h.app.manufacture.machines_window.as_ref().is_some_and(|w| w.editor.is_some()), "the editor stays open");
    }
}
