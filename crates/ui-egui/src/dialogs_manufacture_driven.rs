//! The driven-tool part of the turning window ([`crate::dialogs_manufacture_turn`]): drilling and milling with a live tool on
//! the end face or on the cylinder (the C axis positions the work). Only the few fields that matter are shown: one hole or a
//! bolt circle, one place on the cylinder or a line of two, a circle to mill. What the window has no field for (more holes,
//! more line points, a rectangle or polygon, leads, sections) stays as it was stored when an operation is edited.

use std::collections::BTreeMap;

use serde_json::{Map, Value, json};
use solidcraft_engine::doc::expr::Kind as ValueKind;

use crate::SolveApp;
use crate::dialogs::tool_body::ToolBody;
use crate::dialogs_manufacture_turn::{GEOMETRY, HEIGHTS, OPTIONS, Row, STEPS, TOOL, Turn, Vk, convert, needed, row, write_rows};
use crate::tool_form::Field;

/// The kinds, by the order of the choice and the command's name.
const KINDS: [&str; 4] = ["face_drill", "face_mill", "lateral_drill", "lateral_mill"];

/// The fields that are not keys of the command but are made into its lists and shape.
const VIRTUAL: [&str; 12] = ["hole_x", "hole_y", "bc_count", "bc_pcd", "bc_start", "place_z", "place_c", "place2_z", "place2_c", "diameter", "center_x", "center_y"];

/// What the driven window holds besides the number fields.
#[derive(Clone, Debug)]
pub(crate) struct Driven {
    /// An index into face drilling, face milling, radial drilling, cylinder milling.
    pub kind: usize,
    /// Face milling: clear the whole shape.
    pub pocket: bool,
    /// The parameters of the stored operation this window was opened on, and its kind.
    stored: Option<(usize, Map<String, Value>)>,
}

impl Driven {
    pub(crate) fn new() -> Driven {
        Driven { kind: 0, pocket: false, stored: None }
    }

    pub(crate) fn start(&mut self, values: &mut BTreeMap<&'static str, String>) {
        values.insert("depth", "3 mm".into());
    }

    /// Fill the window from the parameters of a stored operation.
    pub(crate) fn load(&mut self, params: &Value, values: &mut BTreeMap<&'static str, String>) {
        let Some(map) = params.as_object() else { return };
        self.kind = KINDS.iter().position(|k| Some(*k) == map.get("kind").and_then(Value::as_str)).unwrap_or(0);
        self.pocket = map.get("pocket").and_then(Value::as_bool).unwrap_or(false);
        let text = |vk: Vk, v: Option<&Value>| match v {
            Some(Value::String(s)) => crate::dialogs_manufacture_turn::shown_text(vk, s),
            Some(Value::Number(n)) => n.to_string(),
            _ => String::new(),
        };
        for r in every() {
            if !VIRTUAL.contains(&r.key) {
                values.insert(r.key, text(r.vk, map.get(r.key)));
            }
        }
        let first = |list: &str, i: usize, key: &str| map.get(list).and_then(|l| l.get(i)).and_then(|p| p.get(key));
        values.insert("hole_x", text(Vk::Length, first("holes", 0, "x")));
        values.insert("hole_y", text(Vk::Length, first("holes", 0, "y")));
        values.insert("place_z", text(Vk::Length, first("places", 0, "z")));
        values.insert("place_c", text(Vk::Angle, first("places", 0, "c")));
        values.insert("place2_z", text(Vk::Length, first("places", 1, "z")));
        values.insert("place2_c", text(Vk::Angle, first("places", 1, "c")));
        if let Some(bc) = map.get("bolt_circle") {
            values.insert("bc_count", text(Vk::Plain, bc.get("count")));
            values.insert("bc_pcd", text(Vk::Length, bc.get("pcd")));
            values.insert("bc_start", text(Vk::Angle, bc.get("start_angle")));
        }
        if let Some(shape) = map.get("shape").filter(|s| s["shape"] == "circle") {
            values.insert("diameter", text(Vk::Length, shape.get("diameter")));
            values.insert("center_x", text(Vk::Length, shape.get("center").and_then(|c| c.get("x"))));
            values.insert("center_y", text(Vk::Length, shape.get("center").and_then(|c| c.get("y"))));
        }
        self.stored = Some((self.kind, map.clone()));
    }

    /// How many entries of a stored list there are.
    fn stored_len(&self, list: &str) -> usize {
        self.stored.as_ref().and_then(|(_, m)| m.get(list)).and_then(Value::as_array).map_or(0, Vec::len)
    }
}

/// The command of a kind.
pub(crate) fn command(kind: usize) -> &'static str {
    match kind {
        1 => "machining.turn.driven.face_mill",
        2 => "machining.turn.driven.lateral_drill",
        3 => "machining.turn.driven.lateral_mill",
        _ => "machining.turn.driven.face_drill",
    }
}

const SPEED: Row = row("speed", "manufacture.turn.live_speed", "rev/min", Vk::Plain);
const FEED: Row = row("feed", "manufacture.turn.live_feed", "mm/min", Vk::LengthBare);
const PLUNGE: Row = row("plunge_feed", "manufacture.turn.live_plunge", "mm/min", Vk::LengthBare);
const CLEARANCE: Row = row("clearance", "manufacture.turn.clearance", "", Vk::Length);
const RETRACT: Row = row("retract", "manufacture.turn.retract", "", Vk::Length);
const DEPTH: Row = needed("depth", "manufacture.turn.driven_depth", "", Vk::Length);
const PECK: Row = row("peck", "manufacture.turn.peck", "", Vk::Length);
const DWELL: Row = row("dwell", "manufacture.turn.dwell", "s", Vk::Plain);
const STEPDOWN: Row = row("stepdown", "manufacture.turn.stepdown", "", Vk::Length);
const STEPOVER: Row = row("stepover", "manufacture.turn.stepover", "", Vk::Length);
const Y_OFFSET: Row = row("y_offset", "manufacture.turn.y_offset", "", Vk::Length);
const HOLE_X: Row = row("hole_x", "manufacture.turn.hole_x", "", Vk::Length);
const HOLE_Y: Row = row("hole_y", "manufacture.turn.hole_y", "", Vk::Length);
const BC_COUNT: Row = row("bc_count", "manufacture.turn.bc_count", "", Vk::Plain);
const BC_PCD: Row = row("bc_pcd", "manufacture.turn.bc_pcd", "", Vk::Length);
const BC_START: Row = row("bc_start", "manufacture.turn.bc_start", "", Vk::Angle);
const PLACE_Z: Row = needed("place_z", "manufacture.turn.place_z", "", Vk::Length);
const PLACE_C: Row = needed("place_c", "manufacture.turn.place_c", "", Vk::Angle);
const PLACE2_Z: Row = needed("place2_z", "manufacture.turn.place2_z", "", Vk::Length);
const PLACE2_C: Row = needed("place2_c", "manufacture.turn.place2_c", "", Vk::Angle);
const DIAMETER: Row = needed("diameter", "manufacture.turn.shape_diameter", "", Vk::Length);
const CENTER_X: Row = row("center_x", "manufacture.turn.center_x", "", Vk::Length);
const CENTER_Y: Row = row("center_y", "manufacture.turn.center_y", "", Vk::Length);

/// The fields of one page for the driven kind `kind`.
pub(crate) fn table(kind: usize, page: usize) -> Vec<Row> {
    match (page, kind) {
        (TOOL, _) => vec![SPEED, FEED, PLUNGE],
        (HEIGHTS, _) => vec![CLEARANCE, RETRACT],
        (GEOMETRY, 0) => vec![HOLE_X, HOLE_Y, BC_COUNT, BC_PCD, BC_START],
        (GEOMETRY, 1) => vec![DIAMETER, CENTER_X, CENTER_Y],
        (GEOMETRY, 2) => vec![PLACE_Z, PLACE_C, Y_OFFSET],
        (GEOMETRY, _) => vec![PLACE_Z, PLACE_C, PLACE2_Z, PLACE2_C, Y_OFFSET],
        (STEPS, 0 | 2) => vec![DEPTH, PECK, DWELL],
        (STEPS, 1) => vec![DEPTH, STEPDOWN, STEPOVER],
        (STEPS, _) => vec![DEPTH, STEPDOWN],
        _ => Vec::new(),
    }
}

/// Every driven field of every kind.
pub(crate) fn every() -> Vec<Row> {
    (0..4).flat_map(|k| (0..=OPTIONS).flat_map(move |p| table(k, p))).collect()
}

/// The choice of what the tool does, at the top of the Tool page.
pub(crate) fn kind_row(app: &SolveApp, host: &mut impl ToolBody, c: &mut Turn) {
    let kinds = [tr!(app, "manufacture.turn.driven_face_drill"), tr!(app, "manufacture.turn.driven_face_mill"), tr!(app, "manufacture.turn.driven_lateral_drill"), tr!(app, "manufacture.turn.driven_lateral_mill")];
    host.show([Field::choice("manufacture_turn_driven_kind", tr!(app, "manufacture.turn.driven_kind"), &mut c.driven.kind, &kinds)]);
}

/// The options page of a driven operation.
pub(crate) fn option_rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Turn) -> bool {
    if c.driven.kind == 1 {
        return host.show([Field::toggle("manufacture_turn_pocket", tr!(app, "manufacture.turn.pocket"), &mut c.driven.pocket)]);
    }
    host.show([Field::hint("manufacture_turn_no_options", tr!(app, "manufacture.turn.no_options"))])
}

/// The command parameters of a driven window, on top of the stored ones when it was opened on an operation of this kind.
pub(crate) fn write(app: &SolveApp, c: &Turn, params: &mut Value) -> Result<(), String> {
    let d = &c.driven;
    let kind = d.kind;
    let all: Vec<Row> = (0..=OPTIONS).flat_map(|p| table(kind, p)).collect();
    let real: Vec<Row> = all.iter().copied().filter(|r| !VIRTUAL.contains(&r.key)).collect();
    // What the window cannot show stays: the stored operation's other keys.
    if let Some((k, stored)) = &d.stored
        && *k == kind
    {
        for (key, v) in stored {
            if !matches!(key.as_str(), "kind" | "pocket") && !all.iter().any(|r| r.key == key) && params.get(key).is_none() {
                params[key.as_str()] = v.clone();
            }
        }
    }
    write_rows(app, &c.values, &real, params)?;
    let get = |key: &str| c.values.get(key).map_or("", |s| s.trim());
    let rowof = |key: &str| all.iter().copied().find(|r| r.key == key);
    let conv = |key: &str| -> Result<Value, String> {
        let r = rowof(key).ok_or_else(|| key.to_owned())?;
        convert(app, &r, get(key))
    };
    let has = |keys: &[&str]| keys.iter().all(|k| !get(k).is_empty());
    let map = params.as_object_mut().ok_or_else(|| "parameters".to_owned())?;
    let point = |a: &str, b: &str, ka: &str, kb: &str| -> Result<Value, String> { Ok(json!({ka: conv(a)?, kb: conv(b)?})) };
    match kind {
        0 => {
            if d.stored_len("holes") <= 1 {
                map.remove("holes");
                if has(&["hole_x", "hole_y"]) {
                    map.insert("holes".into(), json!([point("hole_x", "hole_y", "x", "y")?]));
                }
            }
            if has(&["bc_count", "bc_pcd"]) {
                let mut bc = json!({"count": conv("bc_count")?, "pcd": conv("bc_pcd")?});
                if !get("bc_start").is_empty() {
                    bc["start_angle"] = conv("bc_start")?;
                }
                if let Some(center) = d.stored.as_ref().and_then(|(_, m)| m.get("bolt_circle")).and_then(|b| b.get("center")) {
                    bc["center"] = center.clone();
                }
                map.insert("bolt_circle".into(), bc);
            } else {
                map.remove("bolt_circle");
            }
            if !map.contains_key("holes") && !map.contains_key("bolt_circle") {
                return Err(tr!(app, "manufacture.turn.driven_needs_holes").to_owned());
            }
        }
        1 => {
            let keep = d.stored.as_ref().is_some_and(|(_, m)| m.get("shape").is_some_and(|s| s["shape"] != "circle"));
            if !keep {
                let mut shape = json!({"shape": "circle", "diameter": conv("diameter")?});
                if has(&["center_x", "center_y"]) {
                    shape["center"] = point("center_x", "center_y", "x", "y")?;
                }
                map.insert("shape".into(), shape);
            }
            map.insert("pocket".into(), json!(d.pocket));
        }
        2 => {
            map.insert("places".into(), json!([point("place_z", "place_c", "z", "c")?]));
        }
        _ => {
            map.insert("places".into(), json!([point("place_z", "place_c", "z", "c")?, point("place2_z", "place2_c", "z", "c")?]));
        }
    }
    let _ = ValueKind::Length;
    Ok(())
}
