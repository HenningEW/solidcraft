//! The material library windows of the Manufacture workspace: the workpiece materials of this
//! computer's user (one file beside the tool library) in a list window, and the material editor that
//! New, Edit and Duplicate open, with the tabs Material and Trochoidal milling. The file is read and
//! written by the `machining.materials.*` commands; a setup takes its material from the list and
//! keeps a copy, and the cutting data presets of tools name the material they are for.

use serde_json::{Value, json};
use solidcraft_machining::{Material, MaterialGroup, MaterialLibrary};

use crate::SolveApp;
use crate::ui_kit::{self, Button};

/// The editor's tab symbols; the words stay the hover text.
const TAB_ICONS: [&str; 2] = ["material", "cam_tab_cutting"];

/// A material as it is typed: every number is text until it is saved.
#[derive(Clone, Debug, Default)]
struct Draft {
    id: String,
    name: String,
    aliases: String,
    /// An index into [`MaterialGroup::ALL`].
    group: usize,
    hardness: String,
    kc1: String,
    mc: String,
    /// Speed from and to (m/min), then feed per tooth and width from and to (% of the diameter).
    range: [String; 6],
    notes: String,
}

fn shown(value: Option<f64>) -> String {
    value.map(|v| ((v * 1.0e4).round() / 1.0e4).to_string()).unwrap_or_default()
}

fn group_label<'a>(app: &'a SolveApp, group: MaterialGroup) -> &'a str {
    app.tr_by_id(match group {
        MaterialGroup::Aluminium => "manufacture.materials.group_aluminium",
        MaterialGroup::UnalloyedSteel => "manufacture.materials.group_unalloyed_steel",
        MaterialGroup::LowAlloySteel => "manufacture.materials.group_low_alloy_steel",
        MaterialGroup::StainlessSteel => "manufacture.materials.group_stainless_steel",
        MaterialGroup::Other => "manufacture.materials.group_other",
    })
}

impl Draft {
    fn of(m: &Material) -> Draft {
        let range =
            m.range.map(|r| [r.speed.0, r.speed.1, r.feed_per_tooth.0 * 100.0, r.feed_per_tooth.1 * 100.0, r.width.0 * 100.0, r.width.1 * 100.0]);
        Draft {
            id: m.id.clone(),
            name: m.name.clone(),
            aliases: m.aliases.join(", "),
            group: MaterialGroup::ALL.iter().position(|g| *g == m.group).unwrap_or(0),
            hardness: shown(m.hardness),
            kc1: shown(m.kc1),
            mc: shown(m.mc),
            range: range.map(|r| r.map(|v| shown(Some(v)))).unwrap_or_default(),
            notes: m.notes.clone(),
        }
    }

    fn group(&self) -> MaterialGroup {
        MaterialGroup::ALL.get(self.group).copied().unwrap_or_default()
    }

    /// The `machining.materials.save` parameters, or what is wrong with the typed values.
    fn params(&self, app: &SolveApp) -> Result<Value, String> {
        let number = |text: &str, what: &str| {
            crate::dialogs_manufacture::number(text)
                .filter(|v| *v > 0.0)
                .ok_or_else(|| tr!(app, "manufacture.needs_number", what = app.tr_by_id(what)).to_owned())
        };
        let aliases: Vec<&str> = self.aliases.split([',', ';']).map(str::trim).filter(|a| !a.is_empty()).collect();
        let mut params = json!({"name": self.name.trim(), "aliases": aliases, "group": self.group().id(), "notes": self.notes.trim()});
        if !self.id.is_empty() {
            params["id"] = json!(self.id);
        }
        for (key, value, what) in [
            ("hardness", &self.hardness, "manufacture.hardness"),
            ("kc1", &self.kc1, "manufacture.materials.kc1"),
            ("mc", &self.mc, "manufacture.materials.mc"),
        ] {
            if !value.trim().is_empty() {
                params[key] = json!(number(value, what)?);
            }
        }
        let filled = self.range.iter().filter(|t| !t.trim().is_empty()).count();
        if filled != 0 {
            if filled != self.range.len() {
                return Err(tr!(app, "manufacture.materials.range_all").to_owned());
            }
            let mut values = [0.0; 6];
            for ((value, text), what) in values.iter_mut().zip(&self.range).zip(RANGE_LABELS) {
                *value = number(text, what)?;
            }
            let [a, b, c, d, e, f] = values;
            params["speed"] = json!([a, b]);
            params["feed_per_tooth"] = json!([c / 100.0, d / 100.0]);
            params["width"] = json!([e / 100.0, f / 100.0]);
        }
        Ok(params)
    }
}

const RANGE_LABELS: [&str; 6] = [
    "manufacture.materials.speed_from",
    "manufacture.materials.speed_to",
    "manufacture.materials.feed_from",
    "manufacture.materials.feed_to",
    "manufacture.materials.width_from",
    "manufacture.materials.width_to",
];

/// The material editor, open on a draft.
#[derive(Clone, Debug)]
struct Editor {
    draft: Draft,
    tab: usize,
    error: Option<String>,
}

/// The open material library window.
#[derive(Clone, Debug)]
pub(crate) struct Window {
    /// The file the materials are in, as the command reported it.
    path: String,
    selected: Option<String>,
    message: Option<(String, bool)>,
    editor: Option<Editor>,
}

/// The materials the windows offer: the library as last read, or the ones a library starts with.
pub(crate) fn listed(app: &SolveApp) -> Vec<Material> {
    app.manufacture.materials.clone().unwrap_or_else(|| MaterialLibrary::default().materials)
}

fn take(app: &mut SolveApp, reply: &Value) -> String {
    app.manufacture.materials = serde_json::from_value(reply["materials"].clone()).ok();
    reply["path"].as_str().unwrap_or_default().to_owned()
}

/// Read the material library file again, for the windows that offer its materials. When it cannot be
/// read they offer the starting ones, and the window that wanted it says why.
pub(crate) fn refresh(app: &mut SolveApp) -> Result<String, String> {
    match app.run("machining.materials.list", json!({})) {
        Ok(reply) => Ok(take(app, &reply)),
        Err(error) => {
            app.manufacture.materials = None;
            Err(error)
        }
    }
}

/// The ribbon button: open the window, or close it when it is open.
pub(crate) fn toggle(app: &mut SolveApp) {
    if app.manufacture.materials_window.take().is_some() {
        return;
    }
    let mut window = Window { path: String::new(), selected: None, message: None, editor: None };
    match refresh(app) {
        Ok(path) => window.path = path,
        Err(error) => window.message = Some((error, true)),
    }
    app.manufacture.materials_window = Some(window);
}

impl Window {
    fn done(&mut self, app: &mut SolveApp, result: Result<Value, String>) -> bool {
        match result {
            Ok(reply) => {
                self.path = take(app, &reply);
                self.message = Some((tr!(app, "manufacture.materials.saved").to_owned(), false));
                true
            }
            Err(error) => {
                self.message = Some((error, true));
                false
            }
        }
    }

    /// Save the editor's material and select it, under the id the command made for a new one.
    fn save(&mut self, app: &mut SolveApp) {
        let Some(editor) = self.editor.take() else { return };
        match editor.draft.params(app).and_then(|params| app.run("machining.materials.save", params)) {
            Ok(reply) => {
                self.done(app, Ok(reply));
                let name = editor.draft.name.trim();
                self.selected = listed(app).into_iter().find(|m| m.name == name).map(|m| m.id);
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
    let Some(mut window) = app.manufacture.materials_window.take() else { return };
    let materials = listed(app);
    let asked = list_window(app, ctx, &window, &materials);
    if asked.pick.is_some() {
        window.selected = asked.pick.clone();
        window.message = None;
    }
    let find = |id: &Option<String>| id.as_deref().and_then(|id| materials.iter().find(|m| m.id == id));
    if asked.new {
        window.editor = Some(Editor { draft: Draft::default(), tab: 0, error: None });
    }
    if let Some(material) = find(&asked.edit) {
        window.selected = asked.edit.clone();
        window.editor = Some(Editor { draft: Draft::of(material), tab: 0, error: None });
    }
    if asked.duplicate
        && let Some(material) = find(&window.selected)
    {
        // A copy is a new material: its names stay with the first one.
        let draft = Draft { id: String::new(), name: String::new(), aliases: String::new(), ..Draft::of(material) };
        window.editor = Some(Editor { draft, tab: 0, error: None });
    }
    if asked.delete
        && let Some(id) = window.selected.clone()
    {
        let result = app.run("machining.materials.remove", json!({"id": id}));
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
        app.manufacture.materials_window = Some(window);
    }
}

fn list_window(app: &SolveApp, ctx: &egui::Context, window: &Window, materials: &[Material]) -> Asked {
    let t = solidcraft_theme::Tokens::get();
    let titles: Vec<String> = [
        "manufacture.materials.name",
        "manufacture.materials.group",
        "manufacture.hardness",
        "manufacture.materials.kc1",
        "manufacture.materials.aliases",
    ]
    .iter()
    .map(|id| app.tr_by_id(id).to_owned())
    .collect();
    let weights = [1.2, 1.6, 0.9, 1.3, 2.6];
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
    let (closed, action) = ui_kit::Window::new(egui::Id::unique("sc_manufacture_materials"), "material", tr!(app, "cmd.ui_manufacture_materials"))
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
                egui::ScrollArea::vertical().max_height(ui_kit::table_row_height() * 10.0).auto_shrink([false, true]).show(ui, |ui| {
                    ui_kit::table_custom(ui, "manufacture_materials", &columns, tr!(app, "manufacture.materials.empty"), |ui, table| {
                        table.headers(ui, |_, _| false);
                        for m in materials {
                            let cells = [m.name.clone(), group_label(app, m.group).to_owned(), shown(m.hardness), shown(m.kc1), m.aliases.join(", ")];
                            // A cell's text takes the click before the row's own response sees it.
                            let (mut clicked, mut double_clicked) = (false, false);
                            let response = table.row(ui, &format!("material:{}", m.id), selected.as_deref() == Some(m.id.as_str()), |row| {
                                for text in &cells {
                                    let cell = row.cell(|ui| ui_kit::text(ui, text, ui_kit::Text::Cell));
                                    clicked |= cell.clicked();
                                    double_clicked |= cell.double_clicked();
                                }
                            });
                            if response.double_clicked() || double_clicked {
                                edit_row = Some(m.id.clone());
                            } else if response.clicked() || clicked {
                                pick = Some(m.id.clone());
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

/// The material editor window over the list. Returns what the window closed with.
fn editor_window(app: &SolveApp, ctx: &egui::Context, window: &mut Window) -> (bool, ui_kit::Action) {
    let t = solidcraft_theme::Tokens::get();
    let Some(editor) = window.editor.as_mut() else { return (false, ui_kit::Action::None) };
    let title = if editor.draft.id.is_empty() { tr!(app, "manufacture.materials.add") } else { tr!(app, "manufacture.materials.change") };
    let tabs = [tr!(app, "manufacture.materials.tab_general"), tr!(app, "manufacture.materials.tab_trochoidal")];
    let (d, tab, error) = (&mut editor.draft, &mut editor.tab, &editor.error);
    let at = ctx.content_rect().center() + egui::vec2(t.space_24 * 2.0, t.space_24 * 2.0);
    ui_kit::Window::new(egui::Id::unique("sc_manufacture_material_editor"), "material", title).fields().placed(egui::Align2::CENTER_CENTER, at).show(
        ctx,
        true,
        |ui| {
            ui_kit::segmented(ui, tab, &tabs, ui_kit::Segments { page_switch: true, icons: &TAB_ICONS, icon_only: true, ..Default::default() });
            if *tab == 0 {
                let groups = MaterialGroup::ALL.map(|g| group_label(app, g));
                ui_kit::text_row(ui, tr!(app, "manufacture.materials.name"), &mut d.name, "42CrMo4");
                ui_kit::text_row(ui, tr!(app, "manufacture.materials.aliases"), &mut d.aliases, tr!(app, "manufacture.materials.aliases_hint"));
                ui_kit::choice_row(ui, tr!(app, "manufacture.materials.group"), "manufacture_material_group", &mut d.group, &groups);
                ui_kit::text_row(ui, tr!(app, "manufacture.hardness"), &mut d.hardness, "HB");
                let usual = d.group().force();
                ui_kit::text_row(
                    ui,
                    tr!(app, "manufacture.materials.kc1"),
                    &mut d.kc1,
                    &usual.map_or_else(|| "N/mm²".to_owned(), |u| format!("{} N/mm²", u.0)),
                );
                ui_kit::text_row(ui, tr!(app, "manufacture.materials.mc"), &mut d.mc, &usual.map(|u| u.1.to_string()).unwrap_or_default());
                if usual.is_some() {
                    ui_kit::caption(ui, "", tr!(app, "manufacture.materials.force_hint"));
                }
                ui_kit::text_row(ui, tr!(app, "manufacture.materials.notes"), &mut d.notes, "");
            } else {
                ui_kit::caption(ui, "", tr!(app, "manufacture.materials.range_hint"));
                for ((value, label), unit) in d.range.iter_mut().zip(RANGE_LABELS).zip(["m/min", "m/min", "%", "%", "%", "%"]) {
                    ui_kit::text_row(ui, app.tr_by_id(label), value, unit);
                }
            }
            if let Some(error) = error {
                ui.colored_label(t.error, error);
            }
        },
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario::Harness;

    /// Every starting material goes through the editor unchanged, and a new one gets its group's force.
    #[test]
    fn manufacture_material_editor_keeps_and_makes_materials() {
        let mut h = Harness::new();
        let file = std::env::temp_dir().join(format!("sc-ui-materials-{}.json", std::process::id()));
        let path = file.to_string_lossy().into_owned();
        let _ = std::fs::remove_file(&file);
        let save = |h: &mut Harness, draft: &Draft| {
            let mut params = draft.params(&h.app).unwrap();
            params["path"] = json!(path);
            h.app.run("machining.materials.save", params).map(|reply| take(&mut h.app, &reply))
        };
        let before = listed(&h.app);
        for m in &before {
            save(&mut h, &Draft::of(m)).unwrap();
        }
        let mut after = listed(&h.app);
        assert_eq!(after.len(), before.len());
        for m in &before {
            let same = after.iter_mut().find(|a| a.id == m.id).unwrap();
            let near = same
                .range
                .zip(m.range)
                .is_none_or(|(a, b)| (a.feed_per_tooth.0 - b.feed_per_tooth.0).abs() < 1e-9 && (a.width.1 - b.width.1).abs() < 1e-9);
            assert!(near && same.range.is_some() == m.range.is_some());
            same.range = m.range;
            assert_eq!(same, m);
        }
        let group = MaterialGroup::ALL.iter().position(|g| *g == MaterialGroup::LowAlloySteel).unwrap();
        let mut new = Draft { name: "16MnCr5".into(), aliases: "1.7131; 16 MnCr 5 G".into(), group, hardness: "180,5".into(), ..Draft::default() };
        save(&mut h, &new).unwrap();
        let made = listed(&h.app).into_iter().find(|m| m.id == "16mncr5").unwrap();
        assert_eq!((made.kc1, made.hardness, made.aliases.len()), (Some(1725.0), Some(180.5), 2));
        new.range[0] = "200".into();
        assert!(new.params(&h.app).is_err(), "all six or none");
        new.range = Default::default();
        new.hardness = "hart".into();
        assert!(new.params(&h.app).is_err());
        let _ = std::fs::remove_file(&file);
    }
}
