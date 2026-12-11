//! The Manufacture workspace (fork): setups, tools and 2D milling operations on the model, their
//! toolpaths drawn over the view, and machine code out. Everything it changes goes through the
//! `machining.*` commands, so a script or an agent does exactly what its buttons do.

use egui::{Color32, Rect, Stroke, vec2};
use serde_json::{Value, json};

use crate::SolveApp;
use crate::ui_kit::{self, Container};

/// The ribbon tab the workspace holds while it is shown.
pub const TAB: &str = "MANUFACTURE";

/// The posts offered for output until JavaScript posts arrive.
const POSTS: [&str; 4] = ["linuxcnc", "grbl", "lnc", "rs274"];

/// A step of the workspace, as its stage bar shows them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Stage {
    #[default]
    Setup,
    Operations,
    Output,
}

impl Stage {
    const ALL: [Stage; 3] = [Stage::Setup, Stage::Operations, Stage::Output];

    fn label(self) -> &'static str {
        match self {
            Stage::Setup => "manufacture.stage_setup",
            Stage::Operations => "manufacture.stage_operations",
            Stage::Output => "manufacture.stage_output",
        }
    }
}

/// One operation's toolpath as the view draws it, in model coordinates.
#[derive(Clone, Debug, Default)]
pub(crate) struct ShownOp {
    pub name: String,
    pub tool: u64,
    pub error: Option<String>,
    pub rapid: Vec<Vec<[f64; 3]>>,
    pub feed: Vec<Vec<[f64; 3]>>,
    pub cut_length: f64,
}

/// A new tool as typed into the Setup row.
#[derive(Clone, Copy, Debug)]
pub(crate) struct ToolDraft {
    pub number: u32,
    pub diameter: f64,
    pub flutes: u32,
    pub rpm: f64,
    pub feed: f64,
}

impl Default for ToolDraft {
    fn default() -> Self {
        Self { number: 1, diameter: 6.0, flutes: 3, rpm: 8000.0, feed: 800.0 }
    }
}

/// Window-local state of the workspace; the setups themselves live in the design.
#[derive(Default)]
pub struct State {
    pub(crate) stage: Stage,
    pub(crate) previous_tab: Option<String>,
    /// The design revision the shown toolpaths were made for.
    shown_revision: Option<u64>,
    pub(crate) shown: Vec<ShownOp>,
    pub(crate) tool: ToolDraft,
    /// The tool new operations use.
    pub(crate) op_tool: u32,
    /// Depth of a pocket below its picked floor, or of a contour below the stock (mm).
    pub(crate) extra_depth: f64,
    pub(crate) post: usize,
    /// The last machine code made, and where it was written.
    pub(crate) output: Option<(String, Option<String>)>,
    pub(crate) message: Option<(String, bool)>,
}

pub fn active(app: &SolveApp) -> bool {
    app.ui.tab == TAB
}

/// Enter or leave the workspace. It shows the Model view, so the other workspaces are left first.
pub fn enter(app: &mut SolveApp, on: bool) -> Result<(), String> {
    if !on {
        if active(app) {
            app.ui.tab = app.manufacture.previous_tab.take().filter(|tab| tab != TAB).unwrap_or_else(|| "MODEL".into());
        }
        return Ok(());
    }
    if active(app) {
        return Ok(());
    }
    if app.session.active_sketch.is_some() || app.tool.is_some() || app.dialog.is_some() {
        return Err(tr!(app, "manufacture.finish_first").to_owned());
    }
    app.manufacture.previous_tab = Some(app.ui.tab.clone());
    app.ui.tab = TAB.into();
    app.manufacture.shown_revision = None;
    Ok(())
}

/// The design's machining data, as `machining.list` gives it.
fn list(app: &mut SolveApp) -> Value {
    app.run("machining.list", json!({})).unwrap_or(Value::Null)
}

fn first_setup(listing: &Value) -> Option<String> {
    listing["setups"].as_array()?.first()?["name"].as_str().map(str::to_owned)
}

/// Remake the shown toolpaths when the design changed since they were made.
fn refresh(app: &mut SolveApp) {
    let revision = app.session.revision;
    if app.manufacture.shown_revision == Some(revision) {
        return;
    }
    app.manufacture.shown_revision = Some(revision);
    app.manufacture.shown.clear();
    let listing = list(app);
    let Some(setup) = first_setup(&listing) else { return };
    let Ok(reply) = app.run("machining.toolpaths", json!({"setup": setup})) else { return };
    let polylines = |v: &Value| -> Vec<Vec<[f64; 3]>> { serde_json::from_value(v.clone()).unwrap_or_default() };
    app.manufacture.shown = reply["operations"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|op| ShownOp {
            name: op["name"].as_str().unwrap_or_default().to_owned(),
            tool: op["tool"].as_u64().unwrap_or_default(),
            error: op["error"].as_str().map(str::to_owned),
            rapid: polylines(&op["rapid"]),
            feed: polylines(&op["feed"]),
            cut_length: op["cut_length"].as_f64().unwrap_or_default(),
        })
        .collect();
}

fn report(app: &mut SolveApp, result: Result<Value, String>) {
    app.manufacture.message = Some(match result {
        Ok(_) => (tr!(app, "manufacture.done").to_owned(), false),
        Err(error) => (error, true),
    });
    app.manufacture.shown_revision = None;
}

/// A setup around every body shown: part zero on the top face at the box's least X and Y, the
/// tool along +Z, and stock 1 mm larger than the part on every side but the bottom.
fn setup_from_model(app: &mut SolveApp) {
    let bounds = crate::viewport::view_bounds(app);
    if bounds.is_empty() {
        app.manufacture.message = Some((tr!(app, "manufacture.no_model").to_owned(), true));
        return;
    }
    let (min, max) = (bounds.min, bounds.max);
    let origin = [min.x, min.y, max.z];
    let stock = json!({"min": [min.x - 1.0, min.y - 1.0, min.z], "max": [max.x + 1.0, max.y + 1.0, max.z + 1.0]});
    let listing = list(app);
    let name = first_setup(&listing).unwrap_or_else(|| "Setup 1".into());
    let result = app.run("machining.setup", json!({"name": name, "work_origin": origin, "tool_axis": [0, 0, 1], "stock": stock}));
    report(app, result);
}

fn add_tool(app: &mut SolveApp) {
    let d = app.manufacture.tool;
    let result = app.run(
        "machining.tool.define",
        json!({
            "number": d.number, "kind": "flat_endmill", "diameter": d.diameter, "flute_length": (d.diameter * 3.0).max(10.0),
            "flutes": d.flutes, "spindle_rpm": d.rpm, "feed": d.feed, "plunge_feed": (d.feed / 3.0).round(),
            "description": format!("Ø{} {}F", d.diameter, d.flutes),
        }),
    );
    if result.is_ok() {
        app.manufacture.op_tool = d.number;
        app.manufacture.tool.number = d.number.saturating_add(1);
    }
    report(app, result);
}

/// The planar faces picked in the view, as `{body, at}`.
fn picked_faces(app: &SolveApp) -> Vec<(String, [f64; 3])> {
    app.session
        .selection
        .iter()
        .filter_map(|item| match item {
            solidcraft_engine::Sel::Face { body, point, .. } => Some((body.clone(), [point.x, point.y, point.z])),
            _ => None,
        })
        .collect()
}

/// Make an operation of `kind` (`contour`, `pocket` or `adaptive`) on the faces picked. A contour
/// cuts round the outline of a picked top face, through the stock; a pocket or adaptive clearing
/// clears down to a picked floor face.
fn add_operation(app: &mut SolveApp, kind: &str) {
    let faces = picked_faces(app);
    if faces.is_empty() {
        app.manufacture.message = Some((tr!(app, "manufacture.pick_faces").to_owned(), true));
        return;
    }
    let listing = list(app);
    let Some(setup) = listing["setups"].as_array().and_then(|s| s.first()).cloned() else {
        app.manufacture.message = Some((tr!(app, "manufacture.setup_first").to_owned(), true));
        return;
    };
    let tools: Vec<u64> = listing["tools"].as_array().into_iter().flatten().filter_map(|t| t["number"].as_u64()).collect();
    let tool = if tools.contains(&u64::from(app.manufacture.op_tool)) { u64::from(app.manufacture.op_tool) } else { tools.first().copied().unwrap_or(0) };
    if tool == 0 {
        app.manufacture.message = Some((tr!(app, "manufacture.tool_first").to_owned(), true));
        return;
    }
    let top = setup["work_origin"][2].as_f64().unwrap_or(0.0);
    let stock_bottom = setup["stock"]["min"][2].as_f64().unwrap_or(top - 10.0);
    let extra = app.manufacture.extra_depth.max(0.0);
    let bottom = match kind {
        "contour" => stock_bottom - top - extra.max(0.5),
        _ => faces.iter().map(|(_, at)| at[2]).fold(f64::INFINITY, f64::min) - top - extra,
    };
    let count = setup["operations"].as_array().map_or(0, Vec::len) + 1;
    let label = match kind {
        "contour" => tr!(app, "manufacture.contour"),
        "pocket" => tr!(app, "manufacture.pocket"),
        _ => tr!(app, "manufacture.adaptive"),
    };
    let faces: Vec<Value> = faces.into_iter().map(|(body, at)| json!({"body": body, "at": at})).collect();
    let mut params = json!({
        "setup": setup["name"], "name": format!("{count} {label}"), "tool": tool, "faces": faces,
        "bottom": format!("{bottom:.4} mm"),
    });
    if kind == "contour" {
        params["side"] = json!("outside");
    }
    let result = app.run(&format!("machining.op.{kind}"), params);
    report(app, result);
}

fn remove_operation(app: &mut SolveApp, name: &str) {
    let listing = list(app);
    let Some(setup) = first_setup(&listing) else { return };
    let result = app.run("machining.op.remove", json!({"setup": setup, "name": name}));
    report(app, result);
}

fn post(app: &mut SolveApp) {
    let listing = list(app);
    let Some(setup) = first_setup(&listing) else {
        app.manufacture.message = Some((tr!(app, "manufacture.setup_first").to_owned(), true));
        return;
    };
    let post = POSTS.get(app.manufacture.post).copied().unwrap_or("lnc");
    match app.run("machining.post", json!({"setup": setup, "post": post})) {
        Ok(reply) => {
            let code = reply["code"].as_str().unwrap_or_default().to_owned();
            let extension = reply["extension"].as_str().unwrap_or("nc").to_owned();
            let written = write_code(app, &setup, &extension, &code);
            app.manufacture.output = Some((code, written));
            app.manufacture.message = Some((tr!(app, "manufacture.posted").to_owned(), false));
        }
        Err(error) => app.manufacture.message = Some((error, true)),
    }
}

/// Write machine code beside the design (or in the home folder for a design never saved).
#[cfg(not(target_arch = "wasm32"))]
fn write_code(app: &SolveApp, setup: &str, extension: &str, code: &str) -> Option<String> {
    let design = app.session.path.as_ref().map(std::path::PathBuf::from);
    let folder = design.as_ref().and_then(|p| p.parent().map(std::path::Path::to_path_buf)).or_else(|| std::env::var_os("HOME").or_else(|| std::env::var_os("USERPROFILE")).map(std::path::PathBuf::from))?;
    let stem = design.as_ref().and_then(|p| p.file_stem()).map_or_else(|| "solidcraft".to_owned(), |s| s.to_string_lossy().into_owned());
    let safe: String = setup.chars().map(|c| if c.is_alphanumeric() || c == '-' { c } else { '_' }).collect();
    let path = folder.join(format!("{stem}_{safe}.{extension}"));
    std::fs::write(&path, code).ok()?;
    Some(path.display().to_string())
}

#[cfg(target_arch = "wasm32")]
fn write_code(_: &SolveApp, _: &str, _: &str, _: &str) -> Option<String> {
    None
}

/// The workspace's two ribbon rows: the stages with Post as the main action, then the stage's tools.
pub(crate) fn stage_bar(app: &mut SolveApp, ui: &mut egui::Ui, rect: Rect) {
    crate::scenario::publish_rect("manufacture:stage_bar", rect);
    let labels: Vec<String> = Stage::ALL.iter().map(|s| app.tr_by_id(s.label()).to_owned()).collect();
    let selected = Stage::ALL.iter().position(|s| *s == app.manufacture.stage).unwrap_or(0);
    let post_label = tr!(app, "manufacture.post").to_owned();
    let actions = [ui_kit::StageAction { icon: Some("export"), label: &post_label, enabled: true, primary: true, reason: None }];
    let choice = ui_kit::StageBar::row(ui, rect, false, |ui| {
        ui_kit::StageBar::header(ui, selected, &labels.iter().map(String::as_str).collect::<Vec<_>>(), &actions)
    });
    if let Some(choice) = choice {
        if let Some(stage) = choice.stage.and_then(|i| Stage::ALL.get(i)) {
            app.manufacture.stage = *stage;
        }
        if choice.action == Some(0) {
            post(app);
        }
    }
    ui_kit::StageBar::row(ui, rect, true, |ui| match app.manufacture.stage {
        Stage::Setup => {
            if ui_kit::compact_icon_label_button(ui, tr!(app, "manufacture.setup_from_model"), "body", true).clicked() {
                setup_from_model(app);
            }
            ui_kit::StageBar::tool_gap(ui);
            ui_kit::StageBar::caption(ui, tr!(app, "manufacture.tool"));
            let d = &mut app.manufacture.tool;
            ui.add(egui::DragValue::new(&mut d.number).range(1..=9999).prefix("T"));
            ui.add(egui::DragValue::new(&mut d.diameter).range(0.1..=100.0).speed(0.1).prefix("Ø ").suffix(" mm"));
            ui.add(egui::DragValue::new(&mut d.flutes).range(1..=12).suffix(" Z"));
            ui.add(egui::DragValue::new(&mut d.rpm).range(100.0..=60000.0).speed(50.0).prefix("S"));
            ui.add(egui::DragValue::new(&mut d.feed).range(1.0..=20000.0).speed(10.0).prefix("F"));
            if ui_kit::compact_icon_label_button(ui, tr!(app, "manufacture.add_tool"), "add", true).clicked() {
                add_tool(app);
            }
        }
        Stage::Operations => {
            ui_kit::StageBar::caption(ui, tr!(app, "manufacture.with_tool"));
            ui.add(egui::DragValue::new(&mut app.manufacture.op_tool).range(1..=9999).prefix("T"));
            ui_kit::StageBar::caption(ui, tr!(app, "manufacture.extra_depth"));
            ui.add(egui::DragValue::new(&mut app.manufacture.extra_depth).range(0.0..=50.0).speed(0.1).suffix(" mm"));
            ui_kit::StageBar::tool_gap(ui);
            for (kind, label, icon) in [
                ("contour", "manufacture.contour", "cut"),
                ("pocket", "manufacture.pocket", "hole"),
                ("adaptive", "manufacture.adaptive", "hole"),
            ] {
                if ui_kit::compact_icon_label_button(ui, app.tr_by_id(label), icon, true).clicked() {
                    add_operation(app, kind);
                }
            }
        }
        Stage::Output => {
            ui_kit::StageBar::caption(ui, tr!(app, "manufacture.post_label"));
            let mut chosen = app.manufacture.post;
            egui::ComboBox::from_id_salt("manufacture_post")
                .selected_text(POSTS.get(chosen).copied().unwrap_or("lnc"))
                .show_ui(ui, |ui| {
                    for (i, name) in POSTS.iter().enumerate() {
                        ui.selectable_value(&mut chosen, i, *name);
                    }
                });
            app.manufacture.post = chosen;
            if ui_kit::compact_icon_label_button(ui, tr!(app, "manufacture.post"), "export", true).clicked() {
                post(app);
            }
        }
    });
}

/// The workspace's card over the view: the setup, its tools and operations, and the last message.
pub(crate) fn overlays(app: &mut SolveApp, ui: &mut egui::Ui) {
    refresh(app);
    let Some(viewport) = app.viewport.rect else { return };
    let free = crate::shell::workspace_content(app, crate::shell::panel_bounds(app, viewport));
    if !free.is_positive() {
        return;
    }
    let listing = list(app);
    let t = solidcraft_theme::Tokens::get();
    let mut remove: Option<String> = None;
    let card = Container::navigation_card(ui.ctx(), egui::Id::unique("sc_manufacture_card"), free.left_top() + vec2(t.space_8, t.space_8), egui::Align2::LEFT_TOP, |ui| {
        ui.set_max_width(320.0);
        let setup = listing["setups"].as_array().and_then(|s| s.first());
        ui.strong(tr!(app, "manufacture.setup"));
        match setup {
            Some(setup) => {
                let o = &setup["work_origin"];
                ui.label(format!(
                    "{}  G{}  ·  {} [{:.1}, {:.1}, {:.1}]",
                    setup["name"].as_str().unwrap_or_default(),
                    53 + setup["work_offset"].as_u64().unwrap_or(1),
                    tr!(app, "manufacture.zero"),
                    o[0].as_f64().unwrap_or_default(),
                    o[1].as_f64().unwrap_or_default(),
                    o[2].as_f64().unwrap_or_default()
                ));
            }
            None => {
                ui.weak(tr!(app, "manufacture.no_setup"));
            }
        }
        ui.add_space(t.space_4);
        ui.strong(tr!(app, "manufacture.tools"));
        let tools = listing["tools"].as_array().cloned().unwrap_or_default();
        if tools.is_empty() {
            ui.weak(tr!(app, "manufacture.no_tools"));
        }
        for tool in &tools {
            ui.label(format!(
                "T{}  Ø{} mm  {}F  S{}  F{}",
                tool["number"].as_u64().unwrap_or_default(),
                tool["diameter"].as_f64().unwrap_or_default(),
                tool["flutes"].as_u64().unwrap_or_default(),
                tool["spindle_rpm"].as_f64().unwrap_or_default(),
                tool["feed"].as_f64().unwrap_or_default()
            ));
        }
        ui.add_space(t.space_4);
        ui.strong(tr!(app, "manufacture.operations"));
        if app.manufacture.shown.is_empty() {
            ui.weak(tr!(app, "manufacture.no_operations"));
        }
        for op in &app.manufacture.shown {
            ui.horizontal(|ui| {
                match &op.error {
                    Some(error) => {
                        ui.colored_label(t.error, format!("⚠ {}  T{}", op.name, op.tool)).on_hover_text(error);
                    }
                    None => {
                        ui.label(format!("{}  T{}  {:.0} mm", op.name, op.tool, op.cut_length));
                    }
                }
                if ui.small_button("✕").clicked() {
                    remove = Some(op.name.clone());
                }
            });
        }
        if let Some((message, error)) = &app.manufacture.message {
            ui.add_space(t.space_4);
            if *error {
                ui.colored_label(t.error, message);
            } else {
                ui.weak(message);
            }
        }
        if let Some((code, written)) = &app.manufacture.output {
            ui.add_space(t.space_4);
            ui.strong(tr!(app, "manufacture.output"));
            if let Some(path) = written {
                ui.weak(path);
            }
            let preview: String = code.lines().take(14).collect::<Vec<_>>().join("\n");
            ui.monospace(preview);
        }
    });
    crate::shell::register_panel(app, "manufacture:card", Some(card.response.rect));
    if let Some(name) = remove {
        remove_operation(app, &name);
    }
}

/// Draw the shown toolpaths over the model: feed moves solid, rapids thin and dashed-looking.
pub(crate) fn paint(app: &SolveApp, painter: &egui::Painter, proj: &crate::viewport::Proj) {
    if !active(app) {
        return;
    }
    let feed = Stroke::new(1.6, Color32::from_rgb(0x1f, 0x9d, 0x55));
    let rapid = Stroke::new(1.0, Color32::from_rgba_unmultiplied(0xd9, 0x3a, 0x2b, 170));
    for op in &app.manufacture.shown {
        for (runs, stroke) in [(&op.rapid, rapid), (&op.feed, feed)] {
            for run in runs {
                let points: Vec<egui::Pos2> = run.iter().filter_map(|p| proj.on_screen_at(*p)).collect();
                if points.len() >= 2 {
                    painter.add(egui::Shape::line(points, stroke));
                }
            }
        }
    }
}
