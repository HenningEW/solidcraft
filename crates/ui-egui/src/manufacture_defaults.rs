//! The user's own defaults of the operation windows (roughing, contour, pocket, …).
//!
//! A right click on a parameter row of an operation window offers "Save as default" and "Reset
//! default", and, for the whole window, "Save all parameters as default" and "Reset all defaults
//! of this operation". What is saved is kept per kind of operation in `machining-defaults.json` in
//! the user's settings folder (beside the tool library) and read back when a new operation of that
//! kind is made: it starts from the saved values instead of the built-in ones, for the fields the
//! user saved and for no others.
//!
//! One mechanism serves every operation type: the rows are described as [`Field`]s with stable ids,
//! so the right-click menu is added where the fields are drawn ([`probe`], [`before_row`],
//! [`after_row`]) and the defaults are put into a new window, and read out of an open one, by
//! running the window's own pages on a host that draws nothing ([`Walker`]).
//!
//! Not saved, because they belong to the part or the machine and not to the user's habits: the
//! tool and its cutting-data preset, the picked geometry and the region (part, faces, outside),
//! the height references, the side of the contour, the coolant, the thread's own size and
//! the orientation.

use crate::SolveApp;
use crate::dialogs::tool_body::{Picks, ToolBody};
use crate::dialogs_manufacture::{OpKind, Operation, rows_page};
use crate::selection::SelInput;
use crate::tool_form::{Control, Element, Field};
use serde_json::{Map, Value};
use std::cell::{Cell, RefCell};
use std::collections::BTreeMap;
use std::path::PathBuf;

/// The file in the user's settings folder.
const FILE: &str = "machining-defaults.json";
/// The layout of the file this build writes. A file of a newer layout is read as far as it is
/// understood and never overwritten.
const VERSION: u64 = 1;
const MAX_BYTES: usize = 1024 * 1024;

/// The rows that are never a default: see the module's text.
const EXCLUDED: [&str; 21] = [
    "manufacture_detail",
    "manufacture_tool",
    "manufacture_preset",
    "manufacture_drill_type",
    "manufacture_thread_type",
    "manufacture_rough_mode",
    "manufacture_outside",
    "manufacture_rest",
    "manufacture_face_mode",
    "manufacture_side",
    "manufacture_path_side",
    "manufacture_coolant",
    "manufacture_top",
    "manufacture_bottom",
    "manufacture_thread_diameter",
    "manufacture_thread_pitch",
    "manufacture_thread_length",
    "manufacture_fixed_depth",
    "manufacture_expanded",
    "manufacture_machine",
    "manufacture_material",
];

/// The four cutting-data rows: worked out from the tool, so "save all" leaves them out (one of
/// them can still be saved by itself).
const CUTTING: [&str; 4] = ["manufacture_cutting_speed", "manufacture_feed_per_tooth", "manufacture_spindle", "manufacture_feed"];

/// Whether the row `id` can hold a default.
fn allowed(id: &str) -> bool {
    id.starts_with("manufacture_")
        && !id.ends_with("_from")
        && !id.starts_with("manufacture_orient")
        && !id.starts_with("manufacture_hole")
        && !EXCLUDED.contains(&id)
}

/// What the file holds: per operation (by its window's command id) the value of each row.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Defaults {
    version: u64,
    ops: BTreeMap<String, BTreeMap<String, Value>>,
    /// Whatever else the file holds (a newer build's): written back as it was.
    other: Map<String, Value>,
}

impl Defaults {
    /// What the text says. Anything that is not understood is left out, never an error: a file that is
    /// no JSON object is an empty one.
    pub(crate) fn parse(text: &str) -> Defaults {
        let Ok(Value::Object(mut root)) = serde_json::from_str::<Value>(text) else { return Defaults::default() };
        let version = root.remove("version").and_then(|v| v.as_u64()).unwrap_or(VERSION);
        let mut ops = BTreeMap::new();
        if let Some(Value::Object(found)) = root.remove("ops") {
            for (op, rows) in found {
                let Value::Object(rows) = rows else { continue };
                let kept: BTreeMap<String, Value> =
                    rows.into_iter().filter(|(_, value)| matches!(value, Value::String(_) | Value::Bool(_) | Value::Number(_))).collect();
                if !kept.is_empty() {
                    ops.insert(op, kept);
                }
            }
        }
        Defaults { version, ops, other: root }
    }

    pub(crate) fn to_json(&self) -> Value {
        let mut root = self.other.clone();
        root.insert("version".into(), Value::from(self.version.max(VERSION)));
        let ops: Map<String, Value> = self
            .ops
            .iter()
            .map(|(op, rows)| (op.clone(), Value::Object(rows.iter().map(|(id, value)| (id.clone(), value.clone())).collect())))
            .collect();
        root.insert("ops".into(), Value::Object(ops));
        Value::Object(root)
    }

    pub(crate) fn get(&self, op: &str, id: &str) -> Option<&Value> {
        self.ops.get(op).and_then(|rows| rows.get(id))
    }

    pub(crate) fn of(&self, op: &str) -> Option<&BTreeMap<String, Value>> {
        self.ops.get(op)
    }

    pub(crate) fn set(&mut self, op: &str, id: &str, value: Value) {
        self.ops.entry(op.to_owned()).or_default().insert(id.to_owned(), value);
    }

    /// Whether a default was there to remove.
    pub(crate) fn remove(&mut self, op: &str, id: &str) -> bool {
        let removed = self.ops.get_mut(op).is_some_and(|rows| rows.remove(id).is_some());
        if self.ops.get(op).is_some_and(BTreeMap::is_empty) {
            self.ops.remove(op);
        }
        removed
    }

    pub(crate) fn clear_op(&mut self, op: &str) -> bool {
        self.ops.remove(op).is_some()
    }

    pub(crate) fn has_any(&self, op: &str) -> bool {
        self.ops.get(op).is_some_and(|rows| !rows.is_empty())
    }
}

thread_local! {
    /// The file's content for the settings folder it was read from (the folder can change in tests).
    static CACHE: RefCell<Option<(Option<PathBuf>, Defaults)>> = const { RefCell::new(None) };
    /// The operation whose window is being drawn.
    static SCOPE: RefCell<Option<&'static str>> = const { RefCell::new(None) };
    /// "Save all parameters" was chosen while the rows were drawn: done when they all were.
    static SAVE_ALL: Cell<bool> = const { Cell::new(false) };
}

fn file() -> Option<PathBuf> {
    solidcraft_engine::plugin::user_storage::settings_dir().map(|dir| dir.join(FILE))
}

fn load(path: &Option<PathBuf>) -> Defaults {
    let Some(name) = path.as_ref().and_then(|p| p.to_str()) else { return Defaults::default() };
    match solidcraft_engine::io::vfs::read(name, MAX_BYTES) {
        Ok(bytes) => Defaults::parse(&String::from_utf8_lossy(&bytes)),
        Err(_) => Defaults::default(),
    }
}

/// A file that cannot be written leaves the defaults of this session only.
fn save(path: &Option<PathBuf>, defaults: &Defaults) {
    if defaults.version > VERSION {
        return;
    }
    let Some(path) = path else { return };
    let Some(name) = path.to_str() else { return };
    if let Some(folder) = path.parent().and_then(|f| f.to_str()).filter(|f| !f.is_empty()) {
        let _ = solidcraft_engine::io::vfs::create_dir_all(folder);
    }
    if let Ok(text) = serde_json::to_string_pretty(&defaults.to_json()) {
        let _ = solidcraft_engine::io::vfs::write(name, format!("{text}\n").as_bytes());
    }
}

/// Work on the defaults, read from the file the first time.
pub(crate) fn store<R>(f: impl FnOnce(&mut Defaults) -> R) -> R {
    let path = file();
    CACHE.with(|cache| {
        let mut cache = cache.borrow_mut();
        if cache.as_ref().is_none_or(|(held, _)| *held != path) {
            *cache = Some((path.clone(), load(&path)));
        }
        match cache.as_mut() {
            Some((_, defaults)) => f(defaults),
            None => f(&mut Defaults::default()),
        }
    })
}

/// Change the defaults and write the file when `f` says it changed something.
pub(crate) fn change(f: impl FnOnce(&mut Defaults) -> bool) {
    let path = file();
    store(|defaults| {
        if f(defaults) {
            save(&path, defaults);
        }
    });
}

/// While the rows of an operation's window are drawn: the right-click menu of the rows is on.
pub(crate) struct Scope(Option<&'static str>);

impl Scope {
    pub(crate) fn enter(kind: OpKind) -> Scope {
        Scope(SCOPE.with(|scope| scope.replace(Some(kind.command_id()))))
    }
}

impl Drop for Scope {
    fn drop(&mut self) {
        let before = self.0;
        SCOPE.with(|scope| *scope.borrow_mut() = before);
    }
}

/// The value a row holds, as the file keeps it.
fn read(element: &Element<'_>) -> Option<Value> {
    Some(match element {
        Element::Expression { value, .. } | Element::Step { value, .. } => Value::String(value.to_string()),
        Element::Choice { selected, .. } => Value::from(**selected as u64),
        Element::Binary { value, .. } | Element::Toggle(_, value) => Value::Bool(**value),
        Element::Control(Control::Slider { value, .. }) => Value::Number(serde_json::Number::from_f64(**value)?),
        _ => return None,
    })
}

fn assign<T: PartialEq>(slot: &mut T, value: T) -> bool {
    if *slot == value {
        false
    } else {
        *slot = value;
        true
    }
}

/// Put a saved value into a row; whether that changed the row. A value of another kind than the row's
/// (a choice that is no longer there) is left out.
fn write(element: &mut Element<'_>, value: &Value) -> bool {
    match (element, value) {
        (Element::Expression { value: slot, .. } | Element::Step { value: slot, .. }, Value::String(text)) => assign(&mut **slot, text.clone()),
        (Element::Choice { selected, options, .. }, Value::Number(n)) => match n.as_u64().map(|i| i as usize) {
            Some(i) if i < options.len() => assign(&mut **selected, i),
            _ => false,
        },
        (Element::Binary { value: slot, .. } | Element::Toggle(_, slot), Value::Bool(on)) => assign(&mut **slot, *on),
        (Element::Control(Control::Slider { value: slot, range, .. }), Value::Number(n)) => match n.as_f64() {
            Some(x) => assign(&mut **slot, x.max(*range.start()).min(*range.end())),
            None => false,
        },
        _ => false,
    }
}

/// A saved value as the row shows it.
fn shown(element: &Element<'_>, value: &Value) -> String {
    match (element, value) {
        (Element::Choice { options, .. }, Value::Number(n)) => {
            n.as_u64().and_then(|i| options.get(i as usize)).map_or_else(|| value.to_string(), |label| label.to_string())
        }
        (Element::Binary { options, .. }, Value::Bool(on)) => solidcraft_ui_text::tr_label(options[usize::from(*on)]).to_owned(),
        (Element::Toggle(..), Value::Bool(on)) => {
            solidcraft_ui_text::tr_by_id(if *on { "manufacture.default_on" } else { "manufacture.default_off" }).to_owned()
        }
        (Element::Control(Control::Slider { format: render, .. }), Value::Number(n)) => n.as_f64().map_or_else(|| value.to_string(), |x| render(x)),
        (_, Value::String(text)) => text.clone(),
        _ => value.to_string(),
    }
}

/// Every field of `fields` and of the groups in them, with its id.
fn visit<'a, F: FnMut(&str, &mut Element<'a>)>(fields: &mut [Field<'a>], f: &mut F) {
    for field in fields.iter_mut() {
        f(field.id, &mut field.element);
        match &mut field.element {
            Element::Section { children, .. } | Element::Reference { children, .. } | Element::Group { children, .. } => visit(children, f),
            _ => {}
        }
    }
}

enum Mode<'m> {
    /// Put the saved values of an operation into the rows.
    Apply(&'m BTreeMap<String, Value>),
    /// Collect what the rows hold.
    Capture(&'m mut BTreeMap<String, Value>),
}

/// A host that draws nothing: the window's pages run on it to put values in or read them out.
struct Walker<'m> {
    mode: Mode<'m>,
    changed: usize,
}

impl Walker<'_> {
    fn take(&mut self, id: &str, element: &mut Element<'_>) {
        if !allowed(id) {
            return;
        }
        match &mut self.mode {
            Mode::Apply(saved) => {
                if let Some(value) = saved.get(id)
                    && write(element, value)
                {
                    self.changed += 1;
                }
            }
            Mode::Capture(found) => {
                let Some(value) = read(element) else { return };
                // An empty row is "automatic": saving it would pin that, so "save all" leaves it.
                let empty = matches!(&value, Value::String(text) if text.trim().is_empty());
                if !empty && !CUTTING.contains(&id) {
                    found.insert(id.to_owned(), value);
                }
            }
        }
    }
}

impl ToolBody for Walker<'_> {
    fn picks(&mut self, _picks: Picks<'_>) {}

    fn fields(&mut self, mut fields: Vec<Field<'_>>) {
        let mut take = |id: &str, element: &mut Element<'_>| self.take(id, element);
        visit(&mut fields, &mut take);
    }
}

/// The pages the tabs show, in the order the window has them (the orientation page is left out).
const PAGES: usize = 5;

/// What every row of the operation's window holds now: the pages are run on a copy, in the detail
/// mode so that all rows are there.
fn capture(app: &SolveApp, c: &Operation, inputs: &[SelInput]) -> BTreeMap<String, Value> {
    let mut found = BTreeMap::new();
    let mut copy = c.clone();
    copy.detail = true;
    for page in 0..PAGES {
        copy.tab = page;
        let mut walker = Walker { mode: Mode::Capture(&mut found), changed: 0 };
        let _ = rows_page(app, &mut walker, &mut copy, inputs);
    }
    found
}

/// A new operation starts from the user's saved defaults for its kind; how many rows they changed.
/// Called once the window has its built-in values.
pub(crate) fn apply_to_new(app: &SolveApp, c: &mut Operation, inputs: &[SelInput]) -> usize {
    let op = c.kind.command_id();
    let saved = store(|defaults| defaults.of(op).cloned()).unwrap_or_default();
    if saved.is_empty() {
        return 0;
    }
    let (tab, detail) = (c.tab, c.detail);
    c.detail = true;
    let mut total = 0;
    // A value can open a row only the next run draws (an entry that takes an angle).
    for _ in 0..3 {
        let mut round = 0;
        for page in 0..PAGES {
            c.tab = page;
            let mut walker = Walker { mode: Mode::Apply(&saved), changed: 0 };
            let _ = rows_page(app, &mut walker, c, inputs);
            round += walker.changed;
        }
        total += round;
        if round == 0 {
            break;
        }
    }
    c.tab = tab;
    c.detail = detail;
    total
}

/// A row of the window being drawn that can hold a default.
pub(crate) struct Probe {
    op: &'static str,
    id: String,
    value: Value,
    saved: Option<Value>,
    saved_text: Option<String>,
    /// A text row: the text field's own menu carries the entries.
    text_row: bool,
}

/// The row `id` holding `element`, when the right-click menu applies to it.
pub(crate) fn probe(id: &str, element: &Element<'_>) -> Option<Probe> {
    let op = SCOPE.with(|scope| *scope.borrow())?;
    if !allowed(id) {
        return None;
    }
    let value = read(element)?;
    let saved = store(|defaults| defaults.get(op, id).cloned());
    let saved_text = saved.as_ref().map(|saved| shown(element, saved));
    Some(Probe { op, id: id.to_owned(), value, saved, saved_text, text_row: matches!(element, Element::Expression { .. } | Element::Step { .. }) })
}

const SAVE: &str = "op_default_save";
const RESET: &str = "op_default_reset";
const SAVE_ALL_ID: &str = "op_default_save_all";
const RESET_ALL: &str = "op_default_reset_all";

fn entries(probe: &Probe) -> Vec<crate::ui_kit::TextMenuExtra> {
    let entry = |id: &str, label: &str, enabled: bool, tip: Option<String>| crate::ui_kit::TextMenuExtra {
        id: id.to_owned(),
        label: solidcraft_ui_text::tr_by_id(label).to_owned(),
        enabled,
        tip,
    };
    let current = probe.saved_text.as_ref().map(|text| solidcraft_ui_text::format("manufacture.default_value", &[("value", text.as_str())]));
    vec![
        entry(SAVE, "manufacture.default_save", true, None),
        entry(RESET, "manufacture.default_reset", probe.saved.is_some(), current),
        entry("-", "", false, None),
        entry(SAVE_ALL_ID, "manufacture.default_save_all", true, None),
        entry(RESET_ALL, "manufacture.default_reset_all", store(|defaults| defaults.has_any(probe.op)), None),
    ]
}

/// Before the row is drawn: a text field adds the entries to its own menu.
pub(crate) fn before_row(ctx: &egui::Context, probe: &Probe) {
    if probe.text_row {
        crate::ui_kit::set_text_menu_extra(ctx, entries(probe));
    }
}

/// After the row was drawn: the menu of the other rows, what was chosen, and the mark that says a
/// default is saved for the row.
pub(crate) fn after_row(ui: &egui::Ui, row: &egui::Response, host_id: egui::Id, probe: Probe) {
    let picked = if probe.text_row {
        let picked = crate::ui_kit::take_text_menu_extra_picked(ui.ctx());
        crate::ui_kit::clear_text_menu_extra(ui.ctx());
        picked
    } else if crate::ui_kit::Menu::context_active(row) {
        let items: Vec<crate::ui_kit::Item> = entries(&probe)
            .into_iter()
            .map(|entry| {
                if entry.id == "-" {
                    return crate::ui_kit::Item::sep();
                }
                let mut item = crate::ui_kit::Item::action(&entry.id, &entry.label, "").on_if(entry.enabled);
                item.tip = entry.tip;
                item
            })
            .collect();
        crate::ui_kit::Menu::context_items(row, &items).map(|item| item.id)
    } else {
        None
    };
    if let Some(picked) = picked {
        choose(&probe, &picked);
    }
    mark(ui, row, host_id, &probe);
}

fn choose(probe: &Probe, picked: &str) {
    match picked {
        SAVE => change(|defaults| {
            defaults.set(probe.op, &probe.id, probe.value.clone());
            true
        }),
        RESET => change(|defaults| defaults.remove(probe.op, &probe.id)),
        RESET_ALL => change(|defaults| defaults.clear_op(probe.op)),
        SAVE_ALL_ID => SAVE_ALL.with(|flag| flag.set(true)),
        _ => {}
    }
}

/// A small dot at the row's corner, with the saved value in its tooltip.
fn mark(ui: &egui::Ui, row: &egui::Response, host_id: egui::Id, probe: &Probe) {
    let Some(text) = &probe.saved_text else { return };
    let spot = egui::pos2(row.rect.right() - 3.0, row.rect.top() + 3.0);
    ui.painter().circle_filled(spot, 2.0, solidcraft_theme::Tokens::get().accent);
    let dot = ui.interact(egui::Rect::from_center_size(spot, egui::vec2(8.0, 8.0)), host_id.with("op_default_dot"), egui::Sense::hover());
    use crate::ui_kit::BackingTooltipExt as _;
    let _ = dot.backing_on_hover_help(solidcraft_ui_text::format("manufacture.default_value", &[("value", text.as_str())]));
}

/// After all rows of the window were drawn: what the menu asked for that needs the whole window.
pub(crate) fn after_rows(app: &SolveApp, c: &Operation, inputs: &[SelInput]) {
    if !SAVE_ALL.with(|flag| flag.replace(false)) {
        return;
    }
    let found = capture(app, c, inputs);
    let op = c.kind.command_id();
    change(|defaults| {
        for (id, value) in found {
            defaults.set(op, &id, value);
        }
        true
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dialogs::Kind;
    use crate::dialogs_manufacture::start;
    use crate::scenario::Harness;
    use serde_json::json;

    const ROUGH: &str = "ui.manufacture.op.rough";

    fn rough_window() -> (Harness, Box<Operation>, Vec<SelInput>) {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        h.app
            .run("machining.setup", json!({"name":"Top","work_origin":[0,0,10],"stock":{"min":[-2,-2,0],"max":[42,32,11]},"material":"C45"}))
            .unwrap();
        h.app.manufacture.library = vec![json!({"number":7,"kind":"flat_endmill","diameter":10.0,"flute_length":22.0,"flutes":4,
            "presets":[{"name":"C45","material":"c45","cutting_speed":120.0,"feed_per_tooth":0.05}]})];
        // Nothing of an earlier test's folder is in the cache.
        CACHE.with(|cache| *cache.borrow_mut() = None);
        let Some((Kind::Manufacture(c), inputs)) = start(&h.app, ROUGH) else { panic!("no window") };
        (h, c, inputs)
    }

    /// The file keeps what it understands, drops what it does not, and writes back what it did not read.
    #[test]
    fn the_file_is_read_tolerantly_and_written_back_whole() {
        let text = r#"{"version":1,"future":{"a":1},"ops":{"ui.manufacture.op.rough":{"manufacture_pace":80.0,"manufacture_entry":2,
            "manufacture_link_distance":"3 mm","manufacture_stay_down":true,"nested":{"x":1},"list":[1],"nothing":null},"ui.other":"bad","empty":{}}}"#;
        let d = Defaults::parse(text);
        assert_eq!(d.get(ROUGH, "manufacture_pace"), Some(&json!(80.0)));
        assert_eq!(d.get(ROUGH, "manufacture_link_distance"), Some(&json!("3 mm")));
        assert!(d.get(ROUGH, "nested").is_none() && d.get(ROUGH, "list").is_none() && d.get(ROUGH, "nothing").is_none());
        assert!(!d.has_any("ui.other") && !d.has_any("empty"));
        let back = Defaults::parse(&d.to_json().to_string());
        assert_eq!(back, d);
        assert_eq!(d.to_json()["future"], json!({"a":1}));
        assert_eq!(Defaults::parse("not json"), Defaults::default());
        assert_eq!(Defaults::parse("[1,2]"), Defaults::default());
        // A file of a newer layout is never overwritten.
        assert!(Defaults::parse(r#"{"version":9}"#).version > VERSION);
    }

    /// A saved value is in the file, comes back after the cache is gone, and a reset removes it from both.
    #[test]
    fn saved_defaults_survive_a_restart_and_reset() {
        let (_h, _c, _inputs) = rough_window();
        change(|d| {
            d.set(ROUGH, "manufacture_pace", json!(70.0));
            true
        });
        let path = file().expect("the test's settings folder");
        let on_disk = std::fs::read_to_string(&path).expect("the file was written");
        assert!(on_disk.contains("manufacture_pace") && on_disk.contains("\"version\": 1"), "{on_disk}");
        CACHE.with(|cache| *cache.borrow_mut() = None);
        assert_eq!(store(|d| d.get(ROUGH, "manufacture_pace").cloned()), Some(json!(70.0)));
        change(|d| d.remove(ROUGH, "manufacture_pace"));
        CACHE.with(|cache| *cache.borrow_mut() = None);
        assert!(!store(|d| d.has_any(ROUGH)));
        let on_disk = std::fs::read_to_string(&path).expect("the file stays");
        assert!(!on_disk.contains("manufacture_pace"), "{on_disk}");
    }

    /// A new operation starts from the saved rows and from nothing else; the part's and the
    /// machine's rows are never taken; another kind of operation is not touched.
    #[test]
    fn a_new_operation_starts_from_the_saved_defaults_only() {
        let (h, built_in, _) = rough_window();
        assert!(built_in.rough.pace == 50.0 && built_in.rough.entry == 0 && built_in.rough.stay_down == 80.0);
        change(|d| {
            d.set(ROUGH, "manufacture_pace", json!(80.0));
            d.set(ROUGH, "manufacture_entry", json!(2));
            d.set(ROUGH, "manufacture_stock", json!("0.5 mm"));
            d.set(ROUGH, "manufacture_stay_down", json!(30.0));
            d.set(ROUGH, "manufacture_stepdown", json!("7 mm"));
            // The part's and the machine's rows, and a value no row can take.
            d.set(ROUGH, "manufacture_rough_mode", json!(1));
            d.set(ROUGH, "manufacture_tool", json!(3));
            d.set(ROUGH, "manufacture_entry_angle", json!(true));
            d.set("ui.manufacture.op.pocket", "manufacture_stepdown", json!("9 mm"));
            true
        });
        let Some((Kind::Manufacture(c), _)) = start(&h.app, ROUGH) else { panic!("no window") };
        assert_eq!((c.rough.pace, c.rough.entry, c.rough.stay_down), (80.0, 2, 30.0));
        assert_eq!((c.stock_to_leave.as_str(), c.stepdown.as_str()), ("0.5 mm", "7 mm"));
        assert!(c.rough.model && c.chosen == 0, "the part's rows are not defaults");
        // What was not saved is what it was.
        assert_eq!(c.stock_axial, built_in.stock_axial);
        assert!(!c.detail, "the window starts simple, as before");
        let Some((Kind::Manufacture(pocket), _)) = start(&h.app, "ui.manufacture.op.pocket") else { panic!("no window") };
        assert_eq!(pocket.stepdown, "9 mm");
        let Some((Kind::Manufacture(face), _)) = start(&h.app, "ui.manufacture.op.face") else { panic!("no window") };
        assert_ne!(face.stepdown, "7 mm");
        assert_ne!(face.stepdown, "9 mm");
    }

    /// "Save all" reads every row of every page, in the detail mode, and leaves the rows that are not
    /// defaults and the empty ones out; "reset all" empties the operation's defaults.
    #[test]
    fn saving_all_parameters_reads_every_page() {
        let (h, mut c, inputs) = rough_window();
        c.rough.pace = 70.0;
        c.rough.entry = 3;
        c.rough.stay_down = 40.0;
        c.stepdown = "4 mm".into();
        c.stock_to_leave = "0.2 mm".into();
        let found = capture(&h.app, &c, &inputs);
        assert_eq!(found.get("manufacture_pace"), Some(&json!(70.0)));
        assert_eq!(found.get("manufacture_entry"), Some(&json!(3)));
        assert_eq!(found.get("manufacture_stay_down"), Some(&json!(40.0)));
        assert_eq!(found.get("manufacture_stepdown"), Some(&json!("4 mm")));
        assert_eq!(found.get("manufacture_stock"), Some(&json!("0.2 mm")));
        assert!(found.get("manufacture_detail").is_none() && found.get("manufacture_tool").is_none());
        assert!(found.get("manufacture_rough_mode").is_none() && found.get("manufacture_max_deflection").is_none(), "empty rows are not pinned");
        // The chosen menu entry does it for the window it was chosen in.
        SAVE_ALL.with(|flag| flag.set(true));
        after_rows(&h.app, &c, &inputs);
        assert!(!SAVE_ALL.with(Cell::get));
        assert_eq!(store(|d| d.get(ROUGH, "manufacture_pace").cloned()), Some(json!(70.0)));
        let again = apply_to_new(&h.app, &mut Operation::clone(&c), &inputs);
        assert_eq!(again, 0, "a window already holding the defaults changes nothing");
        change(|d| d.clear_op(ROUGH));
        assert!(!store(|d| d.has_any(ROUGH)));
    }

    /// The right-click menu belongs to the operation windows' rows that can be a default.
    #[test]
    fn only_the_defaultable_rows_of_an_operation_window_have_the_menu() {
        let _db = rough_window();
        let mut text = String::from("3 mm");
        let row = Field::expr("manufacture_stepdown", "Depth", &mut text, "");
        assert!(probe(row.id, &row.element).is_none(), "outside an operation window");
        let _scope = Scope::enter(OpKind::Rough);
        assert!(probe(row.id, &row.element).is_some_and(|p| p.text_row && p.saved.is_none() && p.value == json!("3 mm")));
        let mut other = String::new();
        let tool = Field::expr("manufacture_tool", "Tool", &mut other, "");
        assert!(probe(tool.id, &tool.element).is_none(), "the tool is not a default");
        let mut at = 0usize;
        let heights = Field::choice("manufacture_top_from", "Top", &mut at, &["a", "b"]);
        assert!(probe(heights.id, &heights.element).is_none(), "a height reference is not a default");
        let mut on = false;
        let toggle = Field::toggle("manufacture_stay_down", "Stay down", &mut on);
        assert!(probe(toggle.id, &toggle.element).is_some_and(|p| !p.text_row && p.value == json!(false)));
        change(|d| {
            d.set(OpKind::Rough.command_id(), "manufacture_stepdown", json!("5 mm"));
            true
        });
        assert!(probe(row.id, &row.element).is_some_and(|p| p.saved_text.as_deref() == Some("5 mm")));
    }
}
