//! The CAM section of the Browser in the Manufacture workspace: a folder with each setup and,
//! under it, its operations in program order. Each row has an eye for its toolpaths
//! (`machining.visibility`), a double-click opens its window, and its menu edits, deletes, hides
//! and (operations) moves it (`machining.op.move`).

use serde_json::json;
use solidcraft_engine::doc::ProfileSel;
use solidcraft_engine::doc::machining::{CamDrillCycle, CamDrivenKind, CamGeometry, CamOperation, CamSettings};

use crate::SolveApp;
use crate::browser::Actions;
use crate::ui_kit::Item;
use crate::ui_kit::Mark;
use crate::ui_kit::browser::{Event, Node, NodeMenu, Rows};

/// What a CAM row stands for.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Target {
    Setup(String),
    Op {
        setup: String,
        name: String,
    },
    /// The picked contour (`limit` false) or the limit of an operation: its row opens the window that edits it.
    Geometry {
        setup: String,
        name: String,
        limit: bool,
    },
}

/// One CAM row as the Browser draws it (the folder row above them aside).
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct CamRow {
    pub key: String,
    pub depth: usize,
    pub icon: &'static str,
    pub label: String,
    /// The eye: is it drawn in the view (an operation of a hidden setup is not)?
    pub shown: bool,
    pub target: Target,
    /// For a contour or limit row: how many elements it holds.
    pub count: usize,
}

const FOLDER: &str = "cam";

/// The icon of an operation: its ribbon button's.
pub(crate) fn op_icon(op: &CamOperation) -> &'static str {
    match op {
        CamOperation::Contour { .. } => "cam_contour",
        CamOperation::Pocket { .. } => "cam_pocket",
        CamOperation::Adaptive { .. } => "cam_adaptive",
        CamOperation::Rough { .. } => "cam_rough",
        CamOperation::Face { .. } => "cam_face",
        CamOperation::Drill { params, .. } if params.cycle == CamDrillCycle::Tap => "cam_tap",
        CamOperation::Drill { .. } => "cam_drill",
        CamOperation::Chamfer { .. } => "cam_chamfer",
        CamOperation::Thread { .. } => "cam_tap",
        CamOperation::Measure { .. } => "measure",
        CamOperation::TurnFace { .. } => "cam_turn_face",
        CamOperation::TurnRough { .. } => "cam_turn_rough",
        CamOperation::TurnFinish { .. } => "cam_turn_finish",
        CamOperation::TurnGroove { .. } => "cam_turn_groove",
        CamOperation::TurnPart { .. } => "cam_turn_part",
        CamOperation::TurnDrill { .. } => "cam_turn_drill",
        CamOperation::TurnThread { .. } => "cam_turn_thread",
        CamOperation::TurnDriven { params, .. } => match params.kind {
            CamDrivenKind::FaceDrill | CamDrivenKind::LateralDrill => "cam_drill",
            CamDrivenKind::FaceMill | CamDrivenKind::LateralMill => "cam_contour",
        },
    }
}

/// How many elements the picked contour and the limit of `op` hold: `None` for an operation that has none of
/// them (or whose contour is not picked at the model).
fn geometry_counts(op: &CamOperation) -> (Option<usize>, Option<usize>) {
    if !matches!(op, CamOperation::Contour { .. } | CamOperation::Pocket { .. } | CamOperation::Adaptive { .. } | CamOperation::Rough { .. }) {
        return (None, None);
    }
    let contour = match op.mill_geometry() {
        CamGeometry::Edges { edges } => Some(edges.len()),
        CamGeometry::Faces { faces } => Some(faces.len()),
        _ => None,
    };
    let limit = op.mill_cut().limit.as_ref().map(|limit| match &limit.geometry {
        CamGeometry::Faces { faces } => faces.len(),
        CamGeometry::Sketch { profiles: ProfileSel::Indices { indices }, .. } => indices.len(),
        CamGeometry::Sketch { profiles: ProfileSel::Curves { loops, .. }, .. } => loops.iter().map(Vec::len).sum(),
        _ => 1,
    });
    (contour, limit)
}

/// Can the operation have a limit (the milling operations that cut an area)?
fn takes_limit(op: &CamOperation) -> bool {
    matches!(op, CamOperation::Contour { .. } | CamOperation::Pocket { .. } | CamOperation::Adaptive { .. } | CamOperation::Rough { .. })
}

/// The rows under the CAM folder, setups and their operations in program order. `machine_name`
/// gives the name of a machine by its id.
pub(crate) fn cam_rows(cam: &CamSettings, zero_name: impl Fn(u32) -> String, machine_name: impl Fn(&str) -> Option<String>) -> Vec<CamRow> {
    let mut rows = Vec::new();
    for setup in &cam.setups {
        let mut label = format!("{} · {}", setup.name, zero_name(u32::from(setup.work_offset)));
        if let Some(id) = &setup.machine {
            label.push_str(" · ");
            label.push_str(&machine_name(id).unwrap_or_else(|| id.clone()));
        }
        rows.push(CamRow {
            key: format!("{FOLDER}:setup:{}", setup.name),
            depth: 1,
            icon: "cam_setup",
            label,
            shown: cam.setup_shown(&setup.name),
            target: Target::Setup(setup.name.clone()),
            count: 0,
        });
        for op in &setup.operations {
            rows.push(CamRow {
                key: format!("{FOLDER}:op:{}:{}", setup.name, op.name()),
                depth: 2,
                icon: op_icon(op),
                label: format!("{}  T{}", op.name(), op.tool()),
                shown: cam.op_shown(&setup.name, op.name()),
                target: Target::Op { setup: setup.name.clone(), name: op.name().to_owned() },
                count: 0,
            });
            let (contour, limit) = geometry_counts(op);
            for (limit_row, count) in [(false, contour), (true, limit)] {
                let Some(count) = count else { continue };
                rows.push(CamRow {
                    key: format!("{FOLDER}:geo:{}:{}:{}", setup.name, op.name(), if limit_row { "limit" } else { "contour" }),
                    depth: 3,
                    icon: if limit_row { "cam_pocket" } else { "cam_contour" },
                    label: String::new(),
                    shown: cam.op_shown(&setup.name, op.name()),
                    target: Target::Geometry { setup: setup.name.clone(), name: op.name().to_owned(), limit: limit_row },
                    count,
                });
            }
        }
    }
    rows
}

/// Does the row of `target` stand for what the Browser last picked?
fn picked(app: &SolveApp, target: &Target) -> bool {
    let (setup, op) = match target {
        Target::Setup(setup) => (setup, None),
        Target::Op { setup, name } | Target::Geometry { setup, name, .. } => (setup, Some(name)),
    };
    app.manufacture.picked.as_ref().is_some_and(|(s, o)| s == setup && o.as_ref() == op)
}

/// Draw the CAM folder and, while it is open, its rows.
pub(crate) fn show(app: &mut SolveApp, rows: &mut Rows<'_>, _acts: &mut Actions) {
    if app.session.doc.machining.setups.is_empty() {
        return;
    }
    let label = app.tr_by_id("manufacture.browser.folder").to_string();
    let open = crate::browser::is_open(app, FOLDER, true);
    let hit = rows.row(Node {
        id: crate::browser::node_id(FOLDER),
        key: FOLDER,
        row: crate::ui_kit::Row { fold: Some(open), icon: "cam_setup", label: &label, name: true, ..Default::default() },
        click_folds: true,
        ..Node::default()
    });
    for event in hit.events {
        if let Event::Fold { .. } = event {
            crate::browser::toggle(app, FOLDER, true);
        }
    }
    if !open {
        return;
    }
    let cam = &app.session.doc.machining;
    let machines = &app.manufacture.machines;
    let model = cam_rows(
        cam,
        |n| tr!(app, "manufacture.zero_n", n = &n.to_string()).to_string(),
        |id| machines.iter().find(|m| m["id"].as_str() == Some(id)).and_then(|m| m["name"].as_str()).map(str::to_owned),
    );
    let mut skip_ops = false;
    let mut commands: Vec<(String, serde_json::Value)> = Vec::new();
    let mut edit: Option<Target> = None;
    let mut pick: Option<Target> = None;
    for row in &model {
        // Under a folded setup only its own row shows.
        if !matches!(row.target, Target::Setup(_)) && skip_ops {
            continue;
        }
        let fold = matches!(row.target, Target::Setup(_)).then(|| crate::browser::is_open(app, &row.key, true));
        if let Some(open) = fold {
            skip_ops = !open;
        }
        let (position, count) = position_of(&app.session.doc.machining, &row.target);
        let items = menu_items(app, row, position, count);
        let items = move || items.clone();
        // An operation's tooltip gives its cutting length; one whose toolpath cannot be made is
        // marked, and its tooltip says why.
        let path = match &row.target {
            Target::Op { setup, name } => crate::manufacture::shown_op(app, setup, name),
            Target::Setup(_) | Target::Geometry { .. } => None,
        };
        let mut trouble = path.filter(|op| op.error.is_some() || !op.warnings.is_empty()).map(|op| crate::ui_kit::StatusTip {
            head: row.label.clone(),
            error: op.error.clone(),
            warning: Some(op.warnings.join("\n")).filter(|w| !w.is_empty()),
            ..Default::default()
        });
        // A saved toolpath that no longer stands is marked (the notice offers to recalculate it).
        let stale = match &row.target {
            Target::Op { setup, name } => app.manufacture.stale.iter().any(|s| &s.setup == setup && &s.op == name),
            Target::Setup(_) | Target::Geometry { .. } => false,
        };
        if stale && trouble.is_none() {
            trouble = Some(crate::ui_kit::StatusTip {
                head: row.label.clone(),
                warning: Some(tr!(app, "manufacture.stale.tip").to_string()),
                ..Default::default()
            });
        }
        let stale_label = tr!(app, "manufacture.stale.label").to_string();
        let length = path.map(|op| {
            let time = op.minutes.map(|m| format!("  ·  {m:.1} min")).unwrap_or_default();
            let rate = op.removal_rate.map(|(mean, peak)| format!("  ·  Q {mean:.1} (≤ {peak:.1}) cm³/min")).unwrap_or_default();
            format!("{}  ·  {:.0} mm{time}{rate}", row.label, op.cut_length)
        });
        // The time of an operation stands in its row, the setup's row has the sum of its operations.
        let minutes = match &row.target {
            Target::Geometry { .. } => None,
            Target::Op { .. } => path.and_then(|op| op.total_minutes),
            Target::Setup(setup) => {
                let times: Vec<f64> = app.manufacture.shown.iter().filter(|op| &op.setup == setup).filter_map(|op| op.total_minutes).collect();
                (!times.is_empty()).then(|| times.iter().sum())
            }
        };
        let time = minutes.map(duration_text).unwrap_or_default();
        let label = match &row.target {
            Target::Geometry { limit: false, .. } => tr!(app, "manufacture.browser.contour_row", n = &row.count.to_string()).to_string(),
            Target::Geometry { limit: true, .. } => tr!(app, "manufacture.browser.limit_row", n = &row.count.to_string()).to_string(),
            _ => row.label.clone(),
        };
        let geometry = matches!(row.target, Target::Geometry { .. });
        let ui_row = crate::ui_kit::Row {
            count: if time.is_empty() && stale { &stale_label } else { &time },
            status: trouble.as_ref().map(|t| if t.error.is_some() { crate::ui_kit::Status::Error } else { crate::ui_kit::Status::Warning }),
            status_tip: trouble.as_ref(),
            tip: length.as_deref(),
            depth: row.depth,
            fold,
            eye: (!geometry).then_some(row.shown),
            icon: row.icon,
            label: &label,
            name: true,
            selected: picked(app, &row.target),
            mark: if picked(app, &row.target) { Mark::Here } else { Mark::None },
            ..Default::default()
        };
        let hit =
            rows.row(Node { id: crate::browser::node_id(&row.key), key: &row.key, row: ui_row, menu: NodeMenu::Items(&items), ..Node::default() });
        for event in hit.events {
            match event {
                Event::Fold { .. } => crate::browser::toggle(app, &row.key, true),
                Event::Click(_) | Event::Select { .. } => pick = Some(row.target.clone()),
                Event::Open(_) => {
                    pick = Some(row.target.clone());
                    edit = Some(row.target.clone());
                }
                Event::Eye { visible, .. } => commands.push(("machining.visibility".into(), visibility_params(&row.target, Some(visible)))),
                Event::Action { action, .. } => match action.as_str() {
                    "edit" => edit = Some(row.target.clone()),
                    "edit_contour" | "edit_limit" => {
                        if let Target::Op { setup, name } = &row.target {
                            edit = Some(Target::Geometry { setup: setup.clone(), name: name.clone(), limit: action == "edit_limit" });
                        }
                    }
                    "toggle" => commands.push(("machining.visibility".into(), visibility_params(&row.target, Some(!row.shown)))),
                    "up" | "down" => {
                        if let Target::Op { setup, name } = &row.target {
                            commands.push(("machining.op.move".into(), json!({"setup": setup, "name": name, "direction": action})));
                        }
                    }
                    "delete" => match &row.target {
                        Target::Setup(setup) => commands.push(("machining.setup".into(), json!({"name": setup, "delete": true}))),
                        Target::Op { setup, name } => commands.push(("machining.op.remove".into(), json!({"setup": setup, "name": name}))),
                        Target::Geometry { .. } => {}
                    },
                    _ => {}
                },
                _ => {}
            }
        }
    }
    if let Some(target) = pick {
        app.manufacture.picked = Some(match target {
            Target::Setup(setup) => (setup, None),
            Target::Op { setup, name } | Target::Geometry { setup, name, .. } => (setup, Some(name)),
        });
    }
    for (id, params) in commands {
        crate::manufacture::run_browser_command(app, &id, params);
    }
    if let Some(target) = edit {
        crate::manufacture::edit_target(app, &target);
    }
}

/// A time as the machinist reads it: `45 s`, `12.5 min`, `1 h 05 min`.
pub(crate) fn duration_text(minutes: f64) -> String {
    if !minutes.is_finite() || minutes < 0.0 {
        return String::new();
    }
    if minutes < 1.0 {
        return format!("{:.0} s", (minutes * 60.0).round());
    }
    if minutes < 60.0 {
        return format!("{minutes:.1} min");
    }
    let total = minutes.round() as u64;
    format!("{} h {:02} min", total / 60, total % 60)
}

fn visibility_params(target: &Target, visible: Option<bool>) -> serde_json::Value {
    match target {
        Target::Setup(setup) => json!({"setup": setup, "visible": visible}),
        Target::Op { setup, name } | Target::Geometry { setup, name, .. } => json!({"setup": setup, "op": name, "visible": visible}),
    }
}

/// The place of an operation in its setup (0) and how many operations the setup has; zeros for a
/// setup.
fn position_of(cam: &CamSettings, target: &Target) -> (usize, usize) {
    let Target::Op { setup, name } = target else { return (0, 0) };
    let Some(setup) = cam.setup(setup) else { return (0, 0) };
    (setup.operations.iter().position(|op| op.name() == name).unwrap_or(0), setup.operations.len())
}

/// The row's context menu: edit, hide or show, delete, and for an operation move up and down.
fn menu_items(app: &SolveApp, row: &CamRow, position: usize, count: usize) -> Vec<Item> {
    // A contour or limit row has the one thing to do: edit it in its window.
    if let Target::Geometry { limit, .. } = &row.target {
        let id = if *limit { "manufacture.browser.edit_limit" } else { "manufacture.browser.edit_contour" };
        return vec![Item::action("edit", app.tr_by_id(id), "edit")];
    }
    let mut items = vec![
        Item::action("edit", app.tr_by_id("manufacture.browser.edit"), "edit"),
        Item::action("toggle", app.tr_by_id(if row.shown { "manufacture.browser.hide" } else { "manufacture.browser.show" }), "eye"),
    ];
    if let Target::Op { setup, name } = &row.target {
        let op = app.session.doc.machining.setup(setup).and_then(|s| s.operations.iter().find(|op| op.name() == name));
        let (contour, _) = op.map_or((None, None), geometry_counts);
        if contour.is_some() || op.is_some_and(takes_limit) {
            items.push(Item::sep());
        }
        if contour.is_some() {
            items.push(Item::action("edit_contour", app.tr_by_id("manufacture.browser.edit_contour"), "edit"));
        }
        if op.is_some_and(takes_limit) {
            items.push(Item::action("edit_limit", app.tr_by_id("manufacture.browser.edit_limit"), "edit"));
        }
        let mut up = Item::action("up", app.tr_by_id("manufacture.browser.up"), "move");
        up.enabled = position > 0;
        let mut down = Item::action("down", app.tr_by_id("manufacture.browser.down"), "move");
        down.enabled = position + 1 < count;
        items.extend([up, down]);
    }
    let mut delete = Item::action("delete", app.tr_by_id("manufacture.browser.delete"), "delete");
    delete.danger = true;
    items.extend([Item::sep(), delete]);
    items
}

#[cfg(test)]
mod tests {
    use serde_json::json;
    use solidcraft_engine::Session;

    use super::*;

    fn run(s: &mut Session, id: &str, p: serde_json::Value) {
        if let Err(e) = s.execute(id, &p) {
            panic!("{id} {p}: {e}");
        }
    }

    fn design() -> Session {
        let mut s = Session::new(Default::default());
        run(&mut s, "machining.tool.define", json!({"number": 1, "kind": "flat_endmill", "diameter": 4, "flute_length": 10}));
        run(&mut s, "machining.setup", json!({"name": "Setup 1", "stock": {"min": [0, 0, -10], "max": [40, 30, 0]}}));
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Setup 1", "name": "1 Contour", "tool": 1, "outer": [[5, 5], [20, 5], [20, 15], [5, 15]], "bottom": -2}),
        );
        run(&mut s, "machining.op.face", json!({"setup": "Setup 1", "name": "2 Face", "tool": 1, "bottom": -1}));
        s
    }

    #[test]
    fn times_read_in_seconds_minutes_and_hours() {
        assert_eq!(duration_text(0.5), "30 s");
        assert_eq!(duration_text(12.54), "12.5 min");
        assert_eq!(duration_text(65.2), "1 h 05 min");
        assert_eq!(duration_text(f64::NAN), "");
    }

    #[test]
    fn the_cam_rows_list_setups_and_operations_in_program_order() {
        let s = design();
        let rows = cam_rows(&s.doc.machining, |n| format!("Zero {n}"), |_| None);
        let got: Vec<_> = rows.iter().map(|r| (r.depth, r.icon, r.label.as_str(), r.shown)).collect();
        assert_eq!(got, [(1, "cam_setup", "Setup 1 · Zero 1", true), (2, "cam_contour", "1 Contour  T1", true), (2, "cam_face", "2 Face  T1", true)]);
        assert_eq!(rows[2].target, Target::Op { setup: "Setup 1".into(), name: "2 Face".into() });
    }

    #[test]
    fn a_hidden_operation_has_no_path_in_what_the_view_paints() {
        let mut s = design();
        run(&mut s, "machining.visibility", json!({"setup": "Setup 1", "op": "1 Contour", "visible": false}));
        let rows = cam_rows(&s.doc.machining, |n| format!("Zero {n}"), |_| None);
        assert_eq!(rows.iter().map(|r| r.shown).collect::<Vec<_>>(), [true, false, true]);
        let shown: Vec<_> = crate::manufacture::visible_ops(&s.doc.machining, &["1 Contour", "2 Face"].map(|n| ("Setup 1", n))).collect();
        assert_eq!(shown, [1]);
        run(&mut s, "machining.visibility", json!({"setup": "Setup 1", "visible": false}));
        assert_eq!(crate::manufacture::visible_ops(&s.doc.machining, &[("Setup 1", "2 Face")]).count(), 0);
        let rows = cam_rows(&s.doc.machining, |n| format!("Zero {n}"), |_| None);
        assert_eq!(rows.iter().map(|r| r.shown).collect::<Vec<_>>(), [false, false, false]);
    }
}
