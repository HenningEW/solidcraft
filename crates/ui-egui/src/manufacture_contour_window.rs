//! The window that edits what an operation follows (its contour) or must not leave (its limit).
//!
//! A right click on the operation's Contour or Limit row in the Browser opens it. It lists the picked
//! elements (edges, faces, the profiles and curves of a sketch) with a button to take each out, takes the
//! current selection, switches picking in the model on and off, shows the side of the tool and its
//! direction, and applies the change with a message that says what happened.
//!
//! The picks are those of the operation's own window, which this window opens on the operation: OK
//! there is Apply here, so nothing is stored a second way.

use serde_json::Value;
use solidcraft_engine::Sel;

use crate::SolveApp;
use crate::dialogs::Kind;
use crate::dialogs_manufacture::{OpKind, SIDE_AUTO, limit_at};
use crate::selection::SelInput;
use crate::ui_kit;

/// The open window.
#[derive(Clone, Debug)]
pub(crate) struct Window {
    setup: String,
    name: String,
    /// The limit's window, else the contour's.
    limit: bool,
    /// Apply was asked with this many elements: the operation's window has not answered yet.
    applying: Option<usize>,
    message: Option<(String, bool)>,
    /// The side the engine found for the stored contour, for the design revision it was worked out for.
    detected: Option<(String, Option<Value>)>,
}

/// One list of picks the window shows.
struct Section {
    /// The input of the operation's window the list is.
    input: usize,
    head: String,
    rows: Vec<String>,
    pick: String,
    picking: bool,
}

/// What the operation's window holds, read for one frame.
struct Snap {
    sections: Vec<Section>,
    /// The side of the tool (outside, inside, on, and for picked edges auto) and, for edges with the tool on the
    /// path, left, right or on.
    side: Option<usize>,
    edges: bool,
    path: Option<usize>,
    tool: Option<usize>,
    /// The operation's window refused OK: its text.
    error: Option<String>,
    /// OK was asked and has not been taken yet.
    waiting: bool,
    count: usize,
}

/// What the window asked this frame.
#[derive(Default)]
struct Asked {
    remove: Option<(usize, usize)>,
    pick: Option<(usize, bool)>,
    add: bool,
    clear: bool,
    reverse: bool,
    side: Option<usize>,
    path: Option<usize>,
    tool: Option<usize>,
}

/// Is the operation's own window the one open on `setup` / `name`?
fn is_open_on(app: &SolveApp, setup: &str, name: &str) -> bool {
    app.dialog.as_ref().is_some_and(|d| matches!(&d.kind, Kind::Manufacture(c) if c.setup == setup && c.name == name && c.editing))
}

/// The inputs of the operation's window that a contour's window lists (faces, edges) and a limit's (faces and
/// sketch elements, open edges).
fn inputs_of(limit: bool, inputs: &[SelInput]) -> [usize; 2] {
    if limit {
        let at = limit_at(inputs);
        [at, at + 1]
    } else {
        [1, 0]
    }
}

/// Open the window for the contour or the limit of the operation `name` of `setup`, opening the operation's
/// own window first (the status line says why when that cannot be).
pub(crate) fn open(app: &mut SolveApp, setup: &str, name: &str, limit: bool) {
    if !is_open_on(app, setup, name) {
        crate::manufacture::edit_operation(app, setup, name);
    }
    if !is_open_on(app, setup, name) {
        return;
    }
    if let Some(d) = app.dialog.as_mut() {
        if let Kind::Manufacture(c) = &mut d.kind {
            c.tab = crate::dialogs_manufacture::GEOMETRY;
        }
        let [first, _] = inputs_of(limit, &d.inputs);
        // The contour's edges first; faces when those are what the operation follows.
        let faces_only = !limit && d.inputs.get(1).is_some_and(|i| i.items.is_empty()) && d.inputs.first().is_some_and(|i| !i.items.is_empty());
        d.active = if faces_only { 0 } else { first };
        d.awaiting_pick = true;
    }
    app.manufacture.contour_window =
        Some(Window { setup: setup.to_owned(), name: name.to_owned(), limit, applying: None, message: None, detected: None });
}

/// A picked element as the list shows it.
fn label(app: &SolveApp, sel: &Sel) -> String {
    let sketch_name = |id: u64| {
        app.session.doc.feature(id).map(|f| f.name.clone()).unwrap_or_else(|| tr!(app, "browser.sketch_name", number = &id.to_string()).to_string())
    };
    match sel {
        Sel::Edge { body, index, .. } => tr!(app, "manufacture.contour_window.edge_item", n = &(index + 1).to_string(), body = body).to_string(),
        Sel::Face { body, index, .. } => tr!(app, "manufacture.contour_window.face_item", n = &(index + 1).to_string(), body = body).to_string(),
        Sel::Profile { sketch, index } => {
            tr!(app, "manufacture.contour_window.profile_item", n = &(index + 1).to_string(), sketch = &sketch_name(*sketch)).to_string()
        }
        Sel::ExternalSketchCurve { sketch, id } | Sel::SketchCurve { id, sketch: Some(sketch) } => {
            tr!(app, "manufacture.contour_window.curve_item", id = id, sketch = &sketch_name(*sketch)).to_string()
        }
        _ => String::new(),
    }
}

/// Read the operation's window for this frame; `None` when it is gone.
fn snapshot(app: &SolveApp, window: &Window) -> Option<Snap> {
    let d = app.dialog.as_ref()?;
    let Kind::Manufacture(c) = &d.kind else { return None };
    let [first, second] = inputs_of(window.limit, &d.inputs);
    let heads = if window.limit {
        ["manufacture.contour_window.limit_items", "manufacture.contour_window.open_edges"]
    } else {
        ["manufacture.contour_window.edges", "manufacture.contour_window.faces"]
    };
    let mut sections = Vec::new();
    let mut count = 0;
    for (input, head) in [first, second].into_iter().zip(heads) {
        let items = crate::selection::items(&d.inputs, input);
        if !window.limit || input == first {
            count += items.len();
        }
        sections.push(Section {
            input,
            head: app.tr_by_id(head).to_owned(),
            rows: items.iter().map(|sel| label(app, sel)).collect(),
            pick: app.tr_by_id("manufacture.contour_window.pick").to_owned(),
            picking: d.active == input && d.awaiting_pick,
        });
    }
    let edges_picked = !window.limit && !crate::selection::items(&d.inputs, 1).is_empty();
    let contour = !window.limit && c.kind == OpKind::Contour;
    // Faces know no Auto: it stays chosen for edges and shows as outside here.
    let side = contour.then(|| if !edges_picked && c.side == SIDE_AUTO { 0 } else { c.side });
    let path = (contour && edges_picked && c.side == 2).then_some(c.leads.path_side);
    let tool = (window.limit && count > 0).then_some(c.limit_tool);
    Some(Snap { sections, side, edges: edges_picked, path, tool, error: d.error.clone(), waiting: d.confirm, count })
}

/// Work out the side the engine finds for the stored contour once per design revision.
fn refresh_detected(app: &SolveApp, window: &mut Window, edges: bool) {
    if window.limit || !edges {
        window.detected = None;
        return;
    }
    let revision = format!("{}", app.session.revision);
    if window.detected.as_ref().is_some_and(|(have, _)| *have == revision) {
        return;
    }
    let info = solidcraft_engine::cmd::contour_side_of(&app.session, &window.setup, &window.name);
    window.detected = Some((revision, info));
}

/// What the engine found as `side_detected`, in a line: the kind of contour and where the tool stands.
fn detected_text(app: &SolveApp, info: &Value) -> Option<String> {
    let kind = match info["kind"].as_str()? {
        "outside_contour" => app.tr_by_id("manufacture.contour_window.kind_outside"),
        "inside_contour" => app.tr_by_id("manufacture.contour_window.kind_inside"),
        _ => app.tr_by_id("manufacture.contour_window.kind_open"),
    };
    let tool = match (info["kind"].as_str()?, info["tool_side"].as_str()?) {
        ("outside_contour", _) => app.tr_by_id("manufacture.contour_window.tool_outside"),
        ("inside_contour", _) => app.tr_by_id("manufacture.contour_window.tool_inside"),
        (_, "left") => app.tr_by_id("manufacture.contour_window.tool_left"),
        (_, "right") => app.tr_by_id("manufacture.contour_window.tool_right"),
        _ => app.tr_by_id("manufacture.contour_window.tool_on"),
    };
    let mut text = tr!(app, "manufacture.contour_window.detected", kind = kind, tool = tool).to_string();
    if info["ambiguous"].as_bool() == Some(true) {
        text.push(' ');
        text.push_str(app.tr_by_id("manufacture.contour_window.ambiguous"));
    }
    Some(text)
}

/// Show the window, and carry out what it asked.
pub(crate) fn show(app: &mut SolveApp, ctx: &egui::Context) {
    let Some(mut window) = app.manufacture.contour_window.take() else { return };
    let Some(snap) = snapshot(app, &window) else {
        // The operation's window has closed: OK stored the operation, else nothing changed.
        if let Some(n) = window.applying {
            let text = if window.limit {
                tr!(app, "manufacture.contour_window.done_limit", n = &n.to_string()).to_string()
            } else {
                tr!(app, "manufacture.contour_window.done_contour", n = &n.to_string()).to_string()
            };
            app.set_status(text, false);
        }
        return;
    };
    if !is_open_on(app, &window.setup, &window.name) {
        return;
    }
    // OK was refused: the window says why and Apply can be asked again.
    if window.applying.is_some()
        && !snap.waiting
        && let Some(error) = &snap.error
    {
        window.message = Some((error.clone(), true));
        window.applying = None;
    }
    refresh_detected(app, &mut window, snap.edges);
    let t = solidcraft_theme::Tokens::get();
    let mut asked = Asked::default();
    let title = if window.limit {
        tr!(app, "manufacture.contour_window.title_limit", name = &window.name).to_string()
    } else {
        tr!(app, "manufacture.contour_window.title_contour", name = &window.name).to_string()
    };
    let intro = app.tr_by_id(if window.limit { "manufacture.contour_window.intro_limit" } else { "manufacture.contour_window.intro_contour" });
    let (remove, stop, empty) = (
        app.tr_by_id("manufacture.contour_window.remove"),
        app.tr_by_id("manufacture.contour_window.stop"),
        app.tr_by_id("manufacture.contour_window.empty"),
    );
    let status = match snap.sections.iter().find(|s| s.picking) {
        Some(section) => tr!(app, "manufacture.contour_window.picking", what = &section.head).to_string(),
        None => app.tr_by_id("manufacture.contour_window.not_picking").to_owned(),
    };
    let path_labels = [app.tr_by_id("manufacture.side_left"), app.tr_by_id("manufacture.side_right"), app.tr_by_id("manufacture.on")];
    let side_labels = [
        app.tr_by_id("manufacture.outside"),
        app.tr_by_id("manufacture.inside"),
        app.tr_by_id("manufacture.on"),
        app.tr_by_id("manufacture.side_auto"),
    ];
    let side_labels = if snap.edges { &side_labels[..] } else { &side_labels[..3] };
    let detected = window.detected.as_ref().and_then(|(_, info)| info.as_ref()).and_then(|info| detected_text(app, info));
    let tool_labels = [
        app.tr_by_id("manufacture.limit_tool_inside"),
        app.tr_by_id("manufacture.limit_tool_center"),
        app.tr_by_id("manufacture.limit_tool_outside"),
    ];
    let (add_label, clear_label, reverse_label) = (
        app.tr_by_id("manufacture.contour_window.add_selection"),
        app.tr_by_id("manufacture.contour_window.clear"),
        app.tr_by_id("manufacture.contour_window.reverse"),
    );
    let waiting = window.applying.is_some();
    let busy = app.tr_by_id("manufacture.contour_window.applying");
    let message = window.message.clone();
    let at = ctx.content_rect().right_top() + egui::vec2(-t.space_24, t.space_24 * 4.0);
    let (closed, action) = ui_kit::Window::new(egui::Id::new("sc_manufacture_contour_window"), "settings", &title)
        .fields()
        .keep_open_on_escape()
        .placed(egui::Align2::RIGHT_TOP, at)
        .actions(app.tr_by_id("manufacture.contour_window.apply"), app.tr_by_id("manufacture.contour_window.cancel"), None)
        .show(ctx, !waiting && snap.count > 0, |ui| {
            ui.weak(intro);
            ui.weak(&status);
            for section in &snap.sections {
                ui.add_space(t.space_6);
                ui.weak(&section.head);
                egui::ScrollArea::vertical().id_salt(section.input).max_height(ui_kit::table_row_height() * 5.0).auto_shrink([false, true]).show(
                    ui,
                    |ui| {
                        if section.rows.is_empty() {
                            ui.weak(empty);
                        }
                        for (i, row) in section.rows.iter().enumerate() {
                            ui.horizontal(|ui| {
                                ui_kit::text(ui, row, ui_kit::Text::Cell);
                                if ui_kit::button(ui, remove, ui_kit::Button::Normal).clicked() {
                                    asked.remove = Some((section.input, i));
                                }
                            });
                        }
                    },
                );
                let label = if section.picking { stop } else { section.pick.as_str() };
                if ui_kit::button(ui, label, ui_kit::Button::Normal).clicked() {
                    asked.pick = Some((section.input, !section.picking));
                }
            }
            ui.horizontal(|ui| {
                asked.add = ui_kit::button(ui, add_label, ui_kit::Button::Normal).clicked();
                asked.clear = ui_kit::button(ui, clear_label, ui_kit::Button::Enabled(snap.count > 0)).clicked();
            });
            if let Some(value) = snap.side {
                let mut side = value;
                ui_kit::choice_row(ui, app.tr_by_id("manufacture.side"), "manufacture_contour_window_side", &mut side, side_labels);
                if side != value {
                    asked.side = Some(side);
                }
                if let Some(text) = &detected {
                    ui.weak(text);
                }
            }
            if let Some(value) = snap.path {
                let mut path = value;
                ui_kit::choice_row(ui, app.tr_by_id("manufacture.path_side"), "manufacture_contour_window_path", &mut path, &path_labels);
                if path != value {
                    asked.path = Some(path);
                }
                asked.reverse = ui_kit::button(ui, reverse_label, ui_kit::Button::Enabled(value < 2)).clicked();
            }
            if let Some(value) = snap.tool {
                let mut tool = value;
                ui_kit::choice_row(ui, app.tr_by_id("manufacture.limit_tool"), "manufacture_contour_window_tool", &mut tool, &tool_labels);
                if tool != value {
                    asked.tool = Some(tool);
                }
            }
            if waiting {
                ui.weak(busy);
            }
            if let Some((text, error)) = &message {
                if *error {
                    ui.colored_label(t.error, text);
                } else {
                    ui.weak(text);
                }
            }
        });
    carry_out(app, &mut window, &asked);
    if closed || action == ui_kit::Action::Cancel {
        // Cancel here is Cancel of the operation's window: nothing of what was picked is kept.
        crate::dialogs::cancel(app);
        return;
    }
    if action == ui_kit::Action::Ok && window.applying.is_none() {
        window.applying = Some(snap.count);
        window.message = None;
        crate::dialogs::confirm(app);
    }
    app.manufacture.contour_window = Some(window);
}

/// Where a selected item goes, if the list takes it: the index of the input among the window's two.
fn route(limit: bool, sel: &Sel) -> Option<usize> {
    match sel {
        Sel::Edge { .. } => Some(if limit { 1 } else { 0 }),
        Sel::Face { .. } => Some(if limit { 0 } else { 1 }),
        Sel::Profile { .. } | Sel::ExternalSketchCurve { .. } | Sel::SketchCurve { sketch: Some(_), .. } if limit => Some(0),
        _ => None,
    }
}

/// Carry out what the window asked on the operation's window.
fn carry_out(app: &mut SolveApp, window: &mut Window, asked: &Asked) {
    let selection = if asked.add { app.session.selection.clone() } else { Vec::new() };
    let limit = window.limit;
    let mut note = None;
    {
        let Some(d) = app.dialog.as_mut() else { return };
        let [first, second] = inputs_of(limit, &d.inputs);
        let at = [first, second];
        if let Some((input, i)) = asked.remove
            && let Some(sel) = d.inputs.get(input).and_then(|inp| inp.items.get(i)).cloned()
        {
            d.inputs[input].toggle(vec![sel]);
            window.message = None;
        }
        if let Some((input, start)) = asked.pick {
            d.active = input;
            d.awaiting_pick = start;
            window.message = None;
        }
        if asked.clear {
            for input in at {
                if let Some(inp) = d.inputs.get_mut(input) {
                    let all = inp.items.clone();
                    if !all.is_empty() {
                        inp.toggle(all);
                    }
                }
            }
            window.message = None;
        }
        if asked.add {
            let mut added = 0;
            for sel in selection {
                let sel = match sel {
                    Sel::SketchCurve { id, sketch: Some(sketch) } => Sel::ExternalSketchCurve { sketch, id },
                    other => other,
                };
                let Some(which) = route(limit, &sel) else { continue };
                let input = at[which];
                let Some(inp) = d.inputs.get_mut(input) else { continue };
                if !inp.items.iter().any(|have| crate::selection::same_item(have, &sel)) {
                    inp.toggle(vec![sel]);
                    added += 1;
                }
            }
            note = Some(added);
        }
        if let Kind::Manufacture(c) = &mut d.kind {
            if asked.reverse {
                c.leads.path_side = match c.leads.path_side {
                    0 => 1,
                    1 => 0,
                    other => other,
                };
            }
            if let Some(side) = asked.side {
                c.side = side;
            }
            if let Some(path) = asked.path {
                c.leads.path_side = path;
            }
            if let Some(tool) = asked.tool {
                c.limit_tool = tool;
            }
        }
    }
    if let Some(added) = note {
        let text = if added > 0 {
            tr!(app, "manufacture.contour_window.added", n = &added.to_string()).to_string()
        } else {
            app.tr_by_id("manufacture.contour_window.nothing_added").to_owned()
        };
        window.message = Some((text, added == 0));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_selection_goes_to_the_list_that_takes_it() {
        let edge = Sel::Edge { body: "B".into(), index: 0, point: cad_values::Vec3::new(0.0, 0.0, 0.0) };
        let face = Sel::Face { body: "B".into(), index: 0, point: cad_values::Vec3::new(0.0, 0.0, 0.0) };
        let profile = Sel::Profile { sketch: 3, index: 0 };
        let curve = Sel::ExternalSketchCurve { sketch: 3, id: "c1".into() };
        // A contour: edges first, faces second; sketch elements are not for it.
        assert_eq!(route(false, &edge), Some(0));
        assert_eq!(route(false, &face), Some(1));
        assert_eq!(route(false, &profile), None);
        // A limit: faces and sketch elements first, the open edges second.
        assert_eq!(route(true, &face), Some(0));
        assert_eq!(route(true, &profile), Some(0));
        assert_eq!(route(true, &curve), Some(0));
        assert_eq!(route(true, &edge), Some(1));
        assert_eq!(route(true, &Sel::Body { name: "B".into() }), None);
    }

    #[test]
    fn the_contour_and_the_limit_list_their_own_inputs_of_the_operation_window() {
        let mut inputs = vec![SelInput::new("faces", crate::selection::PLANAR_FACES, true), SelInput::new("edges", crate::selection::EDGES, true)];
        inputs.extend((0..7).map(|_| SelInput::new("x", crate::selection::EDGES, true)));
        assert_eq!(inputs_of(false, &inputs), [1, 0]);
        let [faces, open] = inputs_of(true, &inputs);
        assert_eq!(open, faces + 1);
    }
}
