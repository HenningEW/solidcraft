//! The holder library: the chucks, collets and vises a user clamps with, as a list and an editor. A setup
//! picks one in its window and keeps a copy, so the library only fills the setup's holder fields.
//! The window reads and writes through `machining.holders.*`.

use serde_json::{Value, json};

use crate::SolveApp;
use crate::ui_kit::{self, Button};

const KINDS: [&str; 5] = ["chuck", "collet", "center", "vise", "other"];
const ENDS: [&str; 2] = ["min", "max"];
const CHUCK: usize = 0;
const VISE: usize = 3;

/// The open holder library window.
#[derive(Clone, Debug, Default)]
pub(crate) struct Window {
    /// The file the holders are in, as the command reported it.
    path: String,
    selected: Option<String>,
    message: Option<(String, bool)>,
    editor: Option<Editor>,
}

/// A holder as it is typed.
#[derive(Clone, Debug)]
struct Editor {
    /// Empty for a new holder.
    id: String,
    name: String,
    notes: String,
    kind: usize,
    end: usize,
    length: String,
    diameter: String,
    depth: String,
    jaws: String,
    jaw_width: String,
    jaw_height: String,
    body: String,
    error: Option<String>,
}

impl Default for Editor {
    fn default() -> Self {
        Editor {
            id: String::new(),
            name: String::new(),
            notes: String::new(),
            kind: CHUCK,
            end: 0,
            length: "20".into(),
            diameter: "160".into(),
            depth: "100".into(),
            jaws: "3".into(),
            jaw_width: "0".into(),
            jaw_height: "0".into(),
            body: "0".into(),
            error: None,
        }
    }
}

impl Editor {
    fn of(holder: &Value) -> Editor {
        let hold = &holder["hold"];
        let text = |key: &str, default: &str| hold[key].as_f64().map_or_else(|| default.to_owned(), |v| v.to_string());
        Editor {
            id: holder["id"].as_str().unwrap_or_default().to_owned(),
            name: holder["name"].as_str().unwrap_or_default().to_owned(),
            notes: holder["notes"].as_str().unwrap_or_default().to_owned(),
            kind: KINDS.iter().position(|k| hold["kind"].as_str() == Some(k)).unwrap_or(CHUCK),
            end: ENDS.iter().position(|e| hold["end"].as_str() == Some(e)).unwrap_or(0),
            length: text("length", "20"),
            diameter: text("diameter", "160"),
            depth: text("depth", "0"),
            jaws: hold["jaws"].as_u64().map_or_else(String::new, |n| n.to_string()),
            jaw_width: text("jaw_width", "0"),
            jaw_height: text("jaw_height", "0"),
            body: text("body_length", "0"),
            error: None,
        }
    }

    /// The `machining.holders.save` parameters, or what is wrong with a value.
    fn params(&self, app: &SolveApp) -> Result<Value, String> {
        let number = |text: &str, key: &str| {
            crate::dialogs_manufacture::number(text)
                .filter(|v| v.is_finite() && *v >= 0.0)
                .ok_or_else(|| tr!(app, "manufacture.needs_number", what = app.tr_by_id(key)).to_owned())
        };
        let jaws = if self.kind == CHUCK && !self.jaws.trim().is_empty() {
            self.jaws
                .trim()
                .parse::<u8>()
                .map_err(|_| tr!(app, "manufacture.needs_number", what = app.tr_by_id("manufacture.hold_jaws")).to_owned())?
        } else {
            0
        };
        let chuck = self.kind == CHUCK;
        let vise = self.kind == VISE;
        let mut hold = json!({
            "kind": KINDS[self.kind.min(KINDS.len() - 1)],
            "end": ENDS[self.end.min(1)],
            "length": number(&self.length, "manufacture.hold_length")?,
            "diameter": number(&self.diameter, if vise { "manufacture.hold_width" } else { "manufacture.hold_diameter" })?,
            "body_length": number(&self.body, "manufacture.hold_body")?,
        });
        if vise {
            hold["depth"] = json!(number(&self.depth, "manufacture.hold_depth")?);
        }
        if chuck {
            hold["jaws"] = json!(jaws);
            hold["jaw_width"] = json!(number(&self.jaw_width, "manufacture.hold_jaw_width")?);
            hold["jaw_height"] = json!(number(&self.jaw_height, "manufacture.hold_jaw_height")?);
        }
        let mut params = json!({"name": self.name.trim(), "notes": self.notes.trim(), "hold": hold});
        if !self.id.is_empty() {
            params["id"] = json!(self.id);
        }
        Ok(params)
    }
}

/// Read the holder library again, for the windows that offer its holders. A file that cannot be read offers none.
pub(crate) fn refresh(app: &mut SolveApp) -> Result<String, String> {
    match app.run("machining.holders.list", json!({})) {
        Ok(reply) => {
            app.manufacture.holders = reply["holders"].as_array().cloned().unwrap_or_default();
            Ok(reply["path"].as_str().unwrap_or_default().to_owned())
        }
        Err(error) => {
            app.manufacture.holders.clear();
            Err(error)
        }
    }
}

/// The ribbon button: open the window, or close it when it is open.
pub(crate) fn toggle(app: &mut SolveApp) {
    if app.manufacture.holders_window.take().is_some() {
        return;
    }
    let mut window = Window { path: String::new(), selected: None, message: None, editor: None };
    match refresh(app) {
        Ok(path) => window.path = path,
        Err(error) => window.message = Some((error, true)),
    }
    app.manufacture.holders_window = Some(window);
}

impl Window {
    fn done(&mut self, app: &mut SolveApp, result: Result<Value, String>) -> bool {
        match result {
            Ok(reply) => {
                app.manufacture.holders = reply["holders"].as_array().cloned().unwrap_or_default();
                self.path = reply["path"].as_str().unwrap_or(&self.path).to_owned();
                self.message = Some((tr!(app, "manufacture.holders.saved").to_owned(), false));
                true
            }
            Err(error) => {
                self.message = Some((error, true));
                false
            }
        }
    }

    fn save(&mut self, app: &mut SolveApp) {
        let Some(editor) = self.editor.take() else { return };
        let before = app.manufacture.holders.clone();
        let result = editor.params(app).and_then(|params| app.run("machining.holders.save", params));
        match result {
            Ok(reply) => {
                let listed = reply["holders"].as_array().cloned().unwrap_or_default();
                let saved = listed
                    .iter()
                    .find(|h| !editor.id.is_empty() && h["id"].as_str() == Some(editor.id.as_str()))
                    .or_else(|| listed.iter().find(|h| !before.iter().any(|old| old["id"] == h["id"])))
                    .and_then(|h| h["id"].as_str().map(str::to_owned));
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
    let Some(mut window) = app.manufacture.holders_window.take() else { return };
    let asked = list_window(app, ctx, &window);
    if asked.pick.is_some() {
        window.selected = asked.pick.clone();
        window.message = None;
    }
    let find = |app: &SolveApp, id: &Option<String>| {
        id.as_deref().and_then(|id| app.manufacture.holders.iter().find(|h| h["id"].as_str() == Some(id))).cloned()
    };
    if asked.new {
        window.editor = Some(Editor::default());
    }
    if let Some(holder) = find(app, &asked.edit) {
        window.selected = asked.edit.clone();
        window.editor = Some(Editor::of(&holder));
    }
    if asked.duplicate
        && let Some(holder) = find(app, &window.selected)
    {
        let mut editor = Editor::of(&holder);
        editor.id.clear();
        window.editor = Some(editor);
    }
    if asked.delete
        && let Some(id) = window.selected.clone()
    {
        let result = app.run("machining.holders.remove", json!({"id": id}));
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
        app.manufacture.holders_window = Some(window);
    }
}

fn list_window(app: &SolveApp, ctx: &egui::Context, window: &Window) -> Asked {
    let t = solidcraft_theme::Tokens::get();
    let titles: Vec<String> =
        ["manufacture.machines.name", "manufacture.holders.col_kind", "manufacture.holders.col_size", "manufacture.machines.description"]
            .iter()
            .map(|id| app.tr_by_id(id).to_owned())
            .collect();
    let weights = [1.8, 1.0, 1.4, 2.4];
    let columns: Vec<ui_kit::Column> = titles.iter().zip(weights).map(|(title, weight)| ui_kit::Column::new(title, weight).flex()).collect();
    let selected = window.selected.clone();
    let (path, message) = (&window.path, &window.message);
    let (new, edit, duplicate, delete) = (
        tr!(app, "manufacture.library.new"),
        tr!(app, "manufacture.library.edit"),
        tr!(app, "manufacture.library.duplicate"),
        tr!(app, "manufacture.library.delete"),
    );
    let kind_names = kind_labels(app);
    let (mut pick, mut edit_row) = (None, None);
    let (mut want_new, mut want_edit, mut want_duplicate, mut want_delete) = (false, false, false, false);
    let (closed, action) = ui_kit::Window::new(egui::Id::unique("sc_manufacture_holders"), "settings", tr!(app, "cmd.ui_manufacture_holders"))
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
                    ui_kit::table_custom(ui, "manufacture_holders", &columns, tr!(app, "manufacture.holders.empty"), |ui, table| {
                        table.headers(ui, |_, _| false);
                        for holder in &app.manufacture.holders {
                            let id = holder["id"].as_str().unwrap_or_default();
                            let hold = &holder["hold"];
                            let kind = KINDS.iter().position(|k| hold["kind"].as_str() == Some(k)).unwrap_or(CHUCK);
                            let size = match (kind, hold["diameter"].as_f64()) {
                                (VISE, Some(w)) => format!("{w} × {} mm", hold["depth"].as_f64().unwrap_or(w)),
                                (CHUCK, Some(d)) => match hold["jaws"].as_u64() {
                                    Some(n) if n > 0 => format!("Ø{d} mm, {n}"),
                                    _ => format!("Ø{d} mm"),
                                },
                                (_, Some(d)) => format!("Ø{d} mm"),
                                _ => String::new(),
                            };
                            let cells = [
                                holder["name"].as_str().unwrap_or_default().to_owned(),
                                kind_names[kind].to_owned(),
                                size,
                                holder["notes"].as_str().unwrap_or_default().to_owned(),
                            ];
                            // A cell's text covers the row and takes the click before the row's own response sees it.
                            let (mut clicked, mut double_clicked) = (false, false);
                            let response = table.row(ui, &format!("holder:{id}"), selected.as_deref() == Some(id), |row| {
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

/// The names of the holder kinds, in the order of [`KINDS`].
fn kind_labels(app: &SolveApp) -> [&str; 5] {
    [
        tr!(app, "manufacture.hold_chuck"),
        tr!(app, "manufacture.hold_collet"),
        tr!(app, "manufacture.hold_center"),
        tr!(app, "manufacture.hold_vise"),
        tr!(app, "manufacture.hold_other"),
    ]
}

/// The holder editor over the list. Returns what the window closed with.
fn editor_window(app: &SolveApp, ctx: &egui::Context, window: &mut Window) -> (bool, ui_kit::Action) {
    let t = solidcraft_theme::Tokens::get();
    let Some(editor) = window.editor.as_mut() else { return (false, ui_kit::Action::None) };
    let title = if editor.id.is_empty() { tr!(app, "manufacture.holders.add") } else { tr!(app, "manufacture.holders.change") };
    let at = ctx.content_rect().center() + egui::vec2(t.space_24 * 2.0, t.space_24 * 2.0);
    let kinds = kind_labels(app);
    let ends = [tr!(app, "manufacture.hold_end_min"), tr!(app, "manufacture.hold_end_max")];
    let error = editor.error.clone();
    ui_kit::Window::new(egui::Id::unique("sc_manufacture_holder_editor"), "settings", title).fields().placed(egui::Align2::CENTER_CENTER, at).show(
        ctx,
        true,
        |ui| {
            ui_kit::text_row(ui, tr!(app, "manufacture.machines.name"), &mut editor.name, "");
            ui_kit::text_row(ui, tr!(app, "manufacture.machines.description"), &mut editor.notes, "");
            ui_kit::choice_row(ui, tr!(app, "manufacture.hold_kind"), "manufacture_holder_kind", &mut editor.kind, &kinds);
            ui_kit::choice_row(ui, tr!(app, "manufacture.hold_end"), "manufacture_holder_end", &mut editor.end, &ends);
            ui_kit::text_row(ui, tr!(app, "manufacture.hold_length"), &mut editor.length, "mm");
            if editor.kind == VISE {
                ui_kit::text_row(ui, tr!(app, "manufacture.hold_width"), &mut editor.diameter, "mm");
                ui_kit::text_row(ui, tr!(app, "manufacture.hold_depth"), &mut editor.depth, "mm");
            } else {
                ui_kit::text_row(ui, tr!(app, "manufacture.hold_diameter"), &mut editor.diameter, "mm");
            }
            if editor.kind == CHUCK {
                ui_kit::text_row(ui, tr!(app, "manufacture.hold_jaws"), &mut editor.jaws, "");
                ui_kit::text_row(ui, tr!(app, "manufacture.hold_jaw_width"), &mut editor.jaw_width, "mm");
                ui_kit::text_row(ui, tr!(app, "manufacture.hold_jaw_height"), &mut editor.jaw_height, "mm");
            }
            ui_kit::text_row(ui, tr!(app, "manufacture.hold_body"), &mut editor.body, "mm");
            if let Some(error) = &error {
                ui.colored_label(t.error, error);
            }
        },
    )
}
