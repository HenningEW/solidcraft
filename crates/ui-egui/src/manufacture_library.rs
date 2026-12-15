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
}

/// The editor's tab symbols; the words stay the hover text.
const TAB_ICONS: [&str; 2] = ["cam_tab_tool", "cam_tab_cutting"];

/// The kinds a tool can be, in the order the type list shows them.
const KINDS: [Kind; 8] = [
    Kind { id: "flat_endmill", label: "manufacture.flat_endmill", corner_radius: false, tip_angle: None, tip_diameter: false, pitch: false, ball: false },
    Kind { id: "bull_endmill", label: "manufacture.bull_endmill", corner_radius: true, tip_angle: None, tip_diameter: false, pitch: false, ball: false },
    Kind { id: "ball_endmill", label: "manufacture.ball_endmill", corner_radius: false, tip_angle: None, tip_diameter: false, pitch: false, ball: true },
    Kind { id: "chamfer_mill", label: "manufacture.chamfer_mill", corner_radius: false, tip_angle: Some(90.0), tip_diameter: true, pitch: false, ball: false },
    Kind { id: "face_mill", label: "manufacture.face_mill", corner_radius: false, tip_angle: None, tip_diameter: false, pitch: false, ball: false },
    Kind { id: "drill", label: "manufacture.drill", corner_radius: false, tip_angle: Some(118.0), tip_diameter: false, pitch: false, ball: false },
    Kind { id: "spot_drill", label: "manufacture.spot_drill", corner_radius: false, tip_angle: Some(90.0), tip_diameter: false, pitch: false, ball: false },
    Kind { id: "tap", label: "manufacture.tap", corner_radius: false, tip_angle: None, tip_diameter: false, pitch: true, ball: false },
];

/// The keys of a tool as `machining.tool.define` takes them: what a library tool is copied with.
pub(crate) const TOOL_KEYS: &[&str] = &[
    "number",
    "kind",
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
    "coolant",
    "overall_length",
    "shank_diameter",
    "corner_radius",
    "tip_angle",
    "tip_diameter",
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
    cut: CuttingFields,
    plunge_feed: String,
    stepdown: String,
    stepover: String,
    coolant: bool,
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
            cut: CuttingFields::default(),
            plunge_feed: String::new(),
            stepdown: String::new(),
            stepover: String::new(),
            coolant: false,
        }
    }

    fn of(tool: &Value) -> Draft {
        Draft {
            number: tool["number"].as_u64().map(|n| n.to_string()).unwrap_or_default(),
            kind: kind_index(tool["kind"].as_str().unwrap_or_default()),
            description: tool["description"].as_str().unwrap_or_default().to_owned(),
            diameter: text(tool, "diameter"),
            flute_length: text(tool, "flute_length"),
            overall_length: text(tool, "overall_length"),
            shank_diameter: text(tool, "shank_diameter"),
            flutes: tool["flutes"].as_u64().map(|n| n.to_string()).unwrap_or_default(),
            corner_radius: text(tool, "corner_radius"),
            tip_angle: text(tool, "tip_angle"),
            tip_diameter: text(tool, "tip_diameter"),
            pitch: text(tool, "pitch"),
            cut: CuttingFields::of(Cutting {
                vc: tool["cutting_speed"].as_f64(),
                fz: tool["feed_per_tooth"].as_f64(),
                n: tool["spindle_rpm"].as_f64(),
                vf: tool["feed"].as_f64(),
            }),
            plunge_feed: text(tool, "plunge_feed"),
            stepdown: text(tool, "stepdown"),
            stepover: text(tool, "stepover"),
            coolant: tool["coolant"].as_bool().unwrap_or(false),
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
        let number = |text: &str, what: &str| -> Result<f64, String> {
            crate::dialogs_manufacture::number(text).filter(|v| *v > 0.0).ok_or_else(|| tr!(app, "manufacture.needs_number", what = what).to_owned())
        };
        let kind = KINDS.get(self.kind).unwrap_or(&KINDS[0]);
        let mut params = json!({
            "number": number(&self.number, tr!(app, "manufacture.library.number"))? as u64,
            "kind": kind.id,
            "diameter": number(&self.diameter, tr!(app, "manufacture.library.diameter"))?,
            "flute_length": number(&self.flute_length, tr!(app, "manufacture.library.flute_length"))?,
            "description": self.description.trim(),
            "coolant": self.coolant,
        });
        let (diameter, flutes) = self.size();
        let cutting = self.cut.values(diameter, flutes);
        let optional = [
            ("flutes", &self.flutes, "manufacture.library.flutes", true),
            ("overall_length", &self.overall_length, "manufacture.library.overall_length", true),
            ("shank_diameter", &self.shank_diameter, "manufacture.library.shank_diameter", true),
            ("corner_radius", &self.corner_radius, "manufacture.library.corner_radius", kind.corner_radius),
            ("tip_angle", &self.tip_angle, "manufacture.library.tip_angle", kind.tip_angle.is_some()),
            ("tip_diameter", &self.tip_diameter, "manufacture.library.tip_diameter", kind.tip_diameter),
            ("pitch", &self.pitch, "manufacture.library.pitch", kind.pitch),
            ("plunge_feed", &self.plunge_feed, "manufacture.plunge_feed", true),
            ("stepdown", &self.stepdown, "manufacture.stepdown", true),
            ("stepover", &self.stepover, "manufacture.stepover", true),
        ];
        for (key, value, what, used) in optional {
            if !used || value.trim().is_empty() {
                continue;
            }
            let parsed = number(value, app.tr_by_id(what))?;
            params[key] = if key == "flutes" { json!(parsed as u64) } else { json!(parsed) };
        }
        for (key, value) in [("cutting_speed", cutting.vc), ("feed_per_tooth", cutting.fz), ("spindle_rpm", cutting.n), ("feed", cutting.vf)] {
            if let Some(value) = value {
                params[key] = json!(value);
            }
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

/// What the table shows of one tool in column `column`, for the table and for ordering it.
fn cell(app: &SolveApp, tool: &Value, column: usize) -> String {
    let number = |key: &str| text(tool, key);
    match column {
        0 => tool["number"].as_u64().map(|n| format!("T{n}")).unwrap_or_default(),
        1 => kind_label(app, tool["kind"].as_str().unwrap_or_default()),
        2 => number("diameter"),
        3 => number("flute_length"),
        4 => tool["flutes"].as_u64().map(|n| n.to_string()).unwrap_or_default(),
        5 => number("cutting_speed"),
        6 => number("feed_per_tooth"),
        7 => number("spindle_rpm"),
        8 => number("feed"),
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
        window.editor = Some(Editor { draft: Draft::of(tool), original: tool["number"].as_u64(), tab: 0, error: None });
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
        "manufacture.library.col_vc",
        "manufacture.library.col_fz",
        "manufacture.library.col_n",
        "manufacture.library.col_vf",
        "manufacture.library.description",
    ]
    .iter()
    .map(|id| app.tr_by_id(id).to_owned())
    .collect();
    let weights = [0.8, 1.6, 0.7, 1.2, 0.5, 0.7, 0.7, 0.8, 0.8, 2.4];
    let columns: Vec<ui_kit::Column> = titles.iter().zip(weights).map(|(title, weight)| ui_kit::Column::new(title, weight).flex()).collect();
    let rows = listed(app, &app.manufacture.library, &window.filter, window.sort);
    let selected = window.selected;
    let sort = window.sort;
    let (filter, message, path) = (&mut window.filter, &window.message, &window.path);
    let title = tr!(app, "cmd.ui_manufacture_tool_library");
    let (new, edit, duplicate, delete) =
        (tr!(app, "manufacture.library.new"), tr!(app, "manufacture.library.edit"), tr!(app, "manufacture.library.duplicate"), tr!(app, "manufacture.library.delete"));
    let (mut pick, mut sort_click, mut edit_row) = (None, None, None);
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
}

fn cutting_page(app: &SolveApp, ui: &mut egui::Ui, d: &mut Draft) {
    let (diameter, flutes) = d.size();
    d.cut.update(diameter, flutes);
    let calculated = tr!(app, "manufacture.calculated");
    let label = |id: &str, cell: &crate::cutting_fields::Cell| {
        let text = app.tr_by_id(id);
        if cell.computed() { format!("{text} ({calculated})") } else { text.to_owned() }
    };
    ui_kit::caption(ui, "", tr!(app, "manufacture.library.cutting_hint"));
    ui_kit::text_row(ui, &label("manufacture.cutting_speed", &d.cut.vc), &mut d.cut.vc.text, "m/min");
    ui_kit::text_row(ui, &label("manufacture.feed_per_tooth", &d.cut.fz), &mut d.cut.fz.text, "mm");
    ui_kit::text_row(ui, &label("manufacture.spindle", &d.cut.n), &mut d.cut.n.text, "rpm");
    ui_kit::text_row(ui, &label("manufacture.feed", &d.cut.vf), &mut d.cut.vf.text, "mm/min");
    ui_kit::text_row(ui, tr!(app, "manufacture.plunge_feed"), &mut d.plunge_feed, "mm/min");
    ui_kit::text_row(ui, tr!(app, "manufacture.stepdown"), &mut d.stepdown, "mm");
    ui_kit::text_row(ui, tr!(app, "manufacture.stepover"), &mut d.stepover, "mm");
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
        draft.cut.vc.text = "150".into();
        draft.cut.fz.text = "0.05".into();
        draft.cut.update(Some(6.0), Some(2));
        let params = draft.params(&h.app).unwrap();
        assert_eq!(params["kind"], "bull_endmill");
        assert_eq!(params["corner_radius"], 0.5);
        assert!(params.get("tip_angle").is_none() && params.get("pitch").is_none());
        assert_eq!(params["spindle_rpm"], 7958.0);
        assert_eq!(params["cutting_speed"], 150.0);
        assert_eq!(Draft::of(&params).kind, kind_index("bull_endmill"));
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
