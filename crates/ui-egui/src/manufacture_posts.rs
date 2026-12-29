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
    /// The post file an external editor was started on, to read it again when it changes on disk.
    watch: Option<Watch>,
}

/// A post file that is watched for a change made outside SolidCraft.
#[derive(Clone, Debug)]
struct Watch {
    name: String,
    path: String,
    /// The modification time and size when the file was last read or written here.
    stamp: Option<(std::time::SystemTime, u64)>,
}

/// A post's script as it is typed.
#[derive(Clone, Debug)]
struct Editor {
    /// The post's name; fixed for a post that exists, typed for a new one.
    name: String,
    existing: bool,
    source: String,
    error: Option<String>,
    /// The "open in the external editor" button was clicked in this frame.
    want_external: bool,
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
    external: bool,
    reload: bool,
    /// The external editor command, when it was changed in this frame.
    editor_command: Option<String>,
}

/// The ribbon button: open the window, or close it when it is open.
pub(crate) fn toggle(app: &mut SolveApp) {
    if app.manufacture.posts_window.take().is_some() {
        return;
    }
    let mut window = Window { folder: String::new(), selected: None, message: None, editor: None, watch: None };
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
                self.editor = Some(Editor { name, existing: !as_copy, source, error: None, want_external: false });
            }
            Err(error) => self.message = Some((error, true)),
        }
    }

    /// Start the external editor on the file of the post `name` and watch the file. The posts that ship with
    /// SolidCraft are already copies in the user's posts folder (made when the folder is first used), so the
    /// file the editor gets is always the user's own, never a shipped original.
    fn open_external(&mut self, app: &mut SolveApp, name: &str) {
        let Some(path) = self.watch_file(app, name) else { return };
        let command = app.preferences.post_editor.clone();
        match launch_external(&command, &path) {
            Ok(()) => self.message = Some((tr!(app, "manufacture.posts.external_opened").to_owned(), false)),
            Err(error) => self.message = Some((format!("{} {error}", tr!(app, "manufacture.posts.external_failed")), true)),
        }
    }

    /// Watch the file of the post `name`; its path.
    fn watch_file(&mut self, app: &mut SolveApp, name: &str) -> Option<String> {
        match app.run("machining.posts.read", json!({"name": name})) {
            Ok(reply) => {
                let path = reply["path"].as_str().unwrap_or_default().to_owned();
                let stamp = solidcraft_engine::io::vfs::stamp(&path);
                self.watch = Some(Watch { name: name.to_owned(), path: path.clone(), stamp });
                Some(path)
            }
            Err(error) => {
                self.message = Some((error, true));
                None
            }
        }
    }

    /// Read the watched file again: into the editor when it shows that post, and the list. A script that does not
    /// load as a post is said so, as when saving.
    fn read_again(&mut self, app: &mut SolveApp) {
        let Some(name) = self.watch.as_ref().map(|w| w.name.clone()) else { return };
        let problem = app
            .run("machining.posts.list", json!({}))
            .ok()
            .and_then(|reply| reply["posts"].as_array().and_then(|posts| posts.iter().find(|p| p["name"] == name.as_str()).cloned()))
            .and_then(|post| post["error"].as_str().map(str::to_owned));
        let source = match app.run("machining.posts.read", json!({"name": name})) {
            Ok(reply) => reply["source"].as_str().map(str::to_owned),
            Err(error) => {
                self.message = Some((error, true));
                return;
            }
        };
        if let (Some(source), Some(editor)) = (source, self.editor.as_mut())
            && editor.name == name
        {
            editor.source = source;
            editor.error = problem.clone();
        }
        if self.reload(app) {
            self.message = Some(match problem {
                Some(error) => (format!("{} {error}", tr!(app, "manufacture.posts.external_invalid")), true),
                None => (tr!(app, "manufacture.posts.reloaded").to_owned(), false),
            });
        }
    }

    /// Read the post again when its file was changed outside and this window is the one in front again.
    fn check_external(&mut self, app: &mut SolveApp, ctx: &egui::Context) {
        let Some(watch) = self.watch.as_mut() else { return };
        if !ctx.input(|i| i.focused) {
            return;
        }
        let now = solidcraft_engine::io::vfs::stamp(&watch.path);
        if now != watch.stamp {
            watch.stamp = now;
            self.read_again(app);
        }
    }

    fn save(&mut self, app: &mut SolveApp) {
        let Some(editor) = self.editor.take() else { return };
        match app.run("machining.posts.save", json!({"name": editor.name.trim(), "source": editor.source})) {
            Ok(_) => {
                self.selected = Some(editor.name.trim().to_owned());
                if let Some(watch) = self.watch.as_mut().filter(|w| w.name == editor.name.trim()) {
                    // What was just written here is not a change made outside.
                    watch.stamp = solidcraft_engine::io::vfs::stamp(&watch.path);
                }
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
    if let Some(command) = asked.editor_command.clone() {
        app.preferences.post_editor = command;
    }
    if asked.external
        && let Some(name) = window.selected.clone()
    {
        window.open_external(app, &name);
    }
    let from_editor = window.editor.as_mut().and_then(|e| (e.existing && std::mem::take(&mut e.want_external)).then(|| e.name.clone()));
    if let Some(name) = from_editor {
        window.open_external(app, &name);
    }
    if asked.reload {
        let name = window.editor.as_ref().filter(|e| e.existing).map(|e| e.name.clone()).or_else(|| window.selected.clone());
        if let Some(name) = name
            && window.watch_file(app, &name).is_some()
        {
            window.read_again(app);
        }
    } else {
        window.check_external(app, ctx);
    }
    if asked.pick.is_some() {
        window.selected = asked.pick.clone();
        window.message = None;
    }
    if asked.new {
        // A new post starts as a copy of the first one the folder has, so it is a working script to change.
        let first = app.manufacture.posts.first().and_then(|p| p["name"].as_str().map(str::to_owned));
        match first {
            Some(name) => window.open(app, &name, true),
            None => window.editor = Some(Editor { name: String::new(), existing: false, source: String::new(), error: None, want_external: false }),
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
    let desktop = !cfg!(target_arch = "wasm32");
    let (external, reload) = (tr!(app, "manufacture.posts.external"), tr!(app, "manufacture.posts.reload"));
    let mut editor_command = app.preferences.post_editor.clone();
    let (mut want_external, mut want_reload) = (false, false);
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
                if desktop {
                    ui_kit::text_row(ui, tr!(app, "manufacture.posts.editor_command"), &mut editor_command, "");
                    ui.weak(tr!(app, "manufacture.posts.editor_command_help"));
                }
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
                    if desktop {
                        want_external = ui_kit::button(ui, external, ui_kit::Button::Enabled(selected.is_some())).clicked();
                        want_reload = ui_kit::button(ui, reload, ui_kit::Button::Enabled(selected.is_some())).clicked();
                    }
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
        external: want_external,
        reload: want_reload,
        editor_command: (editor_command != app.preferences.post_editor).then_some(editor_command),
    }
}

/// The editor window over the list. Returns what the window closed with.
fn editor_window(app: &SolveApp, ctx: &egui::Context, window: &mut Window) -> (bool, ui_kit::Action) {
    let t = solidcraft_theme::Tokens::get();
    let Some(editor) = window.editor.as_mut() else { return (false, ui_kit::Action::None) };
    let title = if editor.existing { tr!(app, "manufacture.posts.change") } else { tr!(app, "manufacture.posts.add") };
    let at = ctx.content_rect().center() + egui::vec2(t.space_24 * 2.0, t.space_24 * 2.0);
    let (name, existing, source, error) = (&mut editor.name, editor.existing, &mut editor.source, &editor.error);
    let want_external = &mut editor.want_external;
    let desktop = !cfg!(target_arch = "wasm32");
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
            if existing && desktop {
                *want_external = ui_kit::button(ui, tr!(app, "manufacture.posts.external"), ui_kit::Button::Enabled(true)).clicked();
            }
        },
    )
}

/// The program and arguments that open `path` in the editor typed in the settings (the words of `editor`, then the
/// file), or, with no editor set, in the system's default program for the file.
fn external_argv(editor: &str, path: &str) -> Vec<String> {
    let mut argv: Vec<String> = editor.split_whitespace().map(str::to_owned).collect();
    if argv.is_empty() {
        argv = if cfg!(windows) {
            vec!["rundll32".into(), "url.dll,FileProtocolHandler".into()]
        } else if cfg!(target_os = "macos") {
            vec!["open".into()]
        } else {
            vec!["xdg-open".into()]
        };
    }
    argv.push(path.to_owned());
    argv
}

/// Start the external editor on `path` without waiting for it; no shell is involved.
#[cfg(not(target_arch = "wasm32"))]
fn launch_external(editor: &str, path: &str) -> Result<(), String> {
    use std::process::{Command, Stdio};
    let argv = external_argv(editor, path);
    let (program, args) = argv.split_first().ok_or_else(|| "no program to start".to_owned())?;
    let mut child = Command::new(program)
        .args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .map_err(|e| format!("{program}: {e}"))?;
    // A thread waits for it to end, so it never stays defunct.
    let _ = std::thread::Builder::new().name("post-editor-exit".into()).spawn(move || {
        let _ = child.wait();
    });
    Ok(())
}

#[cfg(target_arch = "wasm32")]
fn launch_external(_: &str, _: &str) -> Result<(), String> {
    Err("the web version has no external editor".to_owned())
}

#[cfg(test)]
mod tests {
    use super::external_argv;

    #[test]
    fn the_editor_command_gets_the_file_last_and_an_empty_one_the_system_opener() {
        assert_eq!(external_argv("kate -n", "/p/haas.js"), ["kate", "-n", "/p/haas.js"]);
        assert_eq!(external_argv("  code  ", "/p/a b.js"), ["code", "/p/a b.js"]);
        let system = external_argv("", "/p/haas.js");
        assert!(system.len() >= 2 && system.last().is_some_and(|f| f == "/p/haas.js"));
    }
}
