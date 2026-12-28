//! The post library: the post files of the posts folder as a list, and an editor for a post's script. A
//! post is a `.js` file read fresh on every use, so a change saved here is in the next G-code at once.
//! The window reads and writes through `machining.posts.*`.

use serde_json::json;

use crate::SolveApp;
use crate::ui_kit::{self, Button};

/// The post library window: the folder, the selected post, what the last action said, and the editor over the list.
#[derive(Clone, Debug, Default)]
pub(crate) struct Window {
    folder: String,
    selected: Option<String>,
    /// What the last action said, and whether it is an error.
    message: Option<(String, bool)>,
    editor: Option<Editor>,
}

/// A post's script as it is typed.
#[derive(Clone, Debug)]
struct Editor {
    /// The post's name; fixed for a post that exists, typed for a new one.
    name: String,
    existing: bool,
    source: String,
    error: Option<String>,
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

/// The ribbon button: open the window, or close it when it is open.
pub(crate) fn toggle(app: &mut SolveApp) {
    if app.manufacture.posts_window.take().is_some() {
        return;
    }
    let mut window = Window { folder: String::new(), selected: None, message: None, editor: None };
    match crate::manufacture_output::refresh_posts(app) {
        Ok(folder) => window.folder = folder,
        Err(error) => window.message = Some((error, true)),
    }
    app.manufacture.posts_window = Some(window);
}

impl Window {
    /// Read the folder again after a change; `true` when it could be read.
    fn reload(&mut self, app: &mut SolveApp) -> bool {
        match crate::manufacture_output::refresh_posts(app) {
            Ok(folder) => {
                self.folder = folder;
                true
            }
            Err(error) => {
                self.message = Some((error, true));
                false
            }
        }
    }

    /// The script of the post `name` for the editor.
    fn open(&mut self, app: &mut SolveApp, name: &str, as_copy: bool) {
        match app.run("machining.posts.read", json!({"name": name})) {
            Ok(reply) => {
                let source = reply["source"].as_str().unwrap_or_default().to_owned();
                let name = if as_copy { format!("{name}-copy") } else { name.to_owned() };
                self.editor = Some(Editor { name, existing: !as_copy, source, error: None });
            }
            Err(error) => self.message = Some((error, true)),
        }
    }

    fn save(&mut self, app: &mut SolveApp) {
        let Some(editor) = self.editor.take() else { return };
        match app.run("machining.posts.save", json!({"name": editor.name.trim(), "source": editor.source})) {
            Ok(_) => {
                self.selected = Some(editor.name.trim().to_owned());
                self.message = Some((tr!(app, "manufacture.posts.saved").to_owned(), false));
                self.reload(app);
            }
            Err(error) => self.editor = Some(Editor { error: Some(error), ..editor }),
        }
    }
}

/// The windows: the list, and the editor over it while one is open.
pub(crate) fn show(app: &mut SolveApp, ctx: &egui::Context) {
    let Some(mut window) = app.manufacture.posts_window.take() else { return };
    let asked = list_window(app, ctx, &window);
    if asked.pick.is_some() {
        window.selected = asked.pick.clone();
        window.message = None;
    }
    if asked.new {
        // A new post starts as a copy of the first one the folder has, so it is a working script to change.
        let first = app.manufacture.posts.first().and_then(|p| p["name"].as_str().map(str::to_owned));
        match first {
            Some(name) => window.open(app, &name, true),
            None => window.editor = Some(Editor { name: String::new(), existing: false, source: String::new(), error: None }),
        }
        if let Some(editor) = window.editor.as_mut() {
            editor.name = String::new();
        }
    }
    if let Some(name) = asked.edit.clone() {
        window.selected = Some(name.clone());
        window.open(app, &name, false);
    }
    if asked.duplicate
        && let Some(name) = window.selected.clone()
    {
        window.open(app, &name, true);
    }
    if asked.delete
        && let Some(name) = window.selected.clone()
    {
        match app.run("machining.posts.remove", json!({"name": name})) {
            Ok(_) => {
                window.selected = None;
                window.message = Some((tr!(app, "manufacture.posts.deleted").to_owned(), false));
                window.reload(app);
            }
            Err(error) => window.message = Some((error, true)),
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
        app.manufacture.posts_window = Some(window);
    }
}

fn list_window(app: &SolveApp, ctx: &egui::Context, window: &Window) -> Asked {
    let t = solidcraft_theme::Tokens::get();
    let titles: Vec<String> =
        ["manufacture.posts.col_name", "manufacture.posts.col_title", "manufacture.posts.col_extension", "manufacture.posts.col_description"]
            .iter()
            .map(|id| app.tr_by_id(id).to_owned())
            .collect();
    let weights = [1.4, 1.6, 0.6, 2.8];
    let columns: Vec<ui_kit::Column> = titles.iter().zip(weights).map(|(title, weight)| ui_kit::Column::new(title, weight).flex()).collect();
    let selected = window.selected.clone();
    let (folder, message) = (&window.folder, &window.message);
    let (new, edit, duplicate, delete) = (
        tr!(app, "manufacture.library.new"),
        tr!(app, "manufacture.library.edit"),
        tr!(app, "manufacture.library.duplicate"),
        tr!(app, "manufacture.library.delete"),
    );
    let (mut pick, mut edit_row) = (None, None);
    let (mut want_new, mut want_edit, mut want_duplicate, mut want_delete) = (false, false, false, false);
    let (closed, action) = ui_kit::Window::new(egui::Id::unique("sc_manufacture_posts"), "settings", tr!(app, "cmd.ui_manufacture_posts"))
        .fields()
        .cards(2.6)
        .actions("", tr!(app, "manufacture.library.close"), None)
        .show_with_left(
            ctx,
            true,
            |ui| {
                if !folder.is_empty() {
                    ui.weak(folder.as_str());
                }
                egui::ScrollArea::vertical().max_height(ui_kit::table_row_height() * 8.0).auto_shrink([false, true]).show(ui, |ui| {
                    ui_kit::table_custom(ui, "manufacture_posts", &columns, tr!(app, "manufacture.posts.empty"), |ui, table| {
                        table.headers(ui, |_, _| false);
                        for post in &app.manufacture.posts {
                            let name = post["name"].as_str().unwrap_or_default();
                            let cells = [
                                name.to_owned(),
                                post["title"].as_str().unwrap_or_default().to_owned(),
                                post["extension"].as_str().unwrap_or_default().to_owned(),
                                post["description"].as_str().unwrap_or_default().to_owned(),
                            ];
                            // A cell's text covers the row and takes the click before the row's own response sees it.
                            let (mut clicked, mut double_clicked) = (false, false);
                            let response = table.row(ui, &format!("post:{name}"), selected.as_deref() == Some(name), |row| {
                                for text in &cells {
                                    let cell = row.cell(|ui| ui_kit::text(ui, text, ui_kit::Text::Cell));
                                    clicked |= cell.clicked();
                                    double_clicked |= cell.double_clicked();
                                }
                            });
                            if response.double_clicked() || double_clicked {
                                edit_row = Some(name.to_owned());
                            } else if response.clicked() || clicked {
                                pick = Some(name.to_owned());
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

/// The editor window over the list. Returns what the window closed with.
fn editor_window(app: &SolveApp, ctx: &egui::Context, window: &mut Window) -> (bool, ui_kit::Action) {
    let t = solidcraft_theme::Tokens::get();
    let Some(editor) = window.editor.as_mut() else { return (false, ui_kit::Action::None) };
    let title = if editor.existing { tr!(app, "manufacture.posts.change") } else { tr!(app, "manufacture.posts.add") };
    let at = ctx.content_rect().center() + egui::vec2(t.space_24 * 2.0, t.space_24 * 2.0);
    let (name, existing, source, error) = (&mut editor.name, editor.existing, &mut editor.source, &editor.error);
    ui_kit::Window::new(egui::Id::unique("sc_manufacture_post_editor"), "settings", title).fields().placed(egui::Align2::CENTER_CENTER, at).show(
        ctx,
        true,
        |ui| {
            if existing {
                ui_kit::value_row(ui, tr!(app, "manufacture.posts.col_name"), name.as_str());
            } else {
                ui_kit::text_row(ui, tr!(app, "manufacture.posts.col_name"), name, "");
            }
            ui.weak(tr!(app, "manufacture.posts.source_help"));
            egui::ScrollArea::vertical().max_height(ui_kit::table_row_height() * 16.0).auto_shrink([false, true]).show(ui, |ui| {
                ui_kit::text_area(ui, tr!(app, "manufacture.posts.source"), egui::Id::unique("sc_manufacture_post_source"), source, 16, 1 << 20);
            });
            if let Some(error) = error {
                ui.colored_label(t.error, error);
            }
        },
    )
}
