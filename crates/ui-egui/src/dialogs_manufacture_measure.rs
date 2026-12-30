//! The window of the measuring operation (`ui.manufacture.op.measure`): a touch probe measures an edge, a surface, a bore or a boss, and
//! the result is only recorded, sets a work offset, or sets the offset of a tool. The window holds the machine-neutral task and runs
//! `machining.op.measure`; the post writes the measuring cycle of the machine's control. The probe's calibration is determined on the
//! machine, so nothing of it is typed here. One page, top to bottom: setup and probe, what is measured and where, how, the result.

use std::collections::BTreeMap;

use serde_json::{Value, json};
use solidcraft_engine::doc::machining::{CamOperation, CamSetup};

use crate::SolveApp;
use crate::dialogs::Kind;
use crate::dialogs::tool_body::ToolBody;
use crate::dialogs_manufacture::{ToolChoice, decimal, define_command, number, tool_choices};
use crate::selection::SelInput;
use crate::tool_form::Field;

/// The ribbon button that opens the window.
pub const BUTTON: &str = "ui.manufacture.op.measure";

/// What is measured, by the command's words.
const KINDS: [&str; 4] = ["edge_x", "edge_y", "edge_z", "circle"];
const KIND_LABELS: [&str; 4] =
    ["manufacture.measure.kind_edge_x", "manufacture.measure.kind_edge_y", "manufacture.measure.kind_edge_z", "manufacture.measure.kind_circle"];
const TARGETS: [&str; 3] = ["report", "origin", "tool_offset"];
const TARGET_LABELS: [&str; 3] = ["manufacture.measure.target_report", "manufacture.measure.target_origin", "manufacture.measure.target_tool_offset"];

/// The number fields by their keys.
const X: &str = "x";
const Y: &str = "y";
const Z: &str = "z";
const DIAMETER: &str = "diameter";
const TRAVEL: &str = "travel";
const FEED: &str = "feed";
const CLEARANCE: &str = "clearance";
const TOLERANCE: &str = "tolerance";
const OFFSET: &str = "offset";
const TOOL: &str = "tool";

/// What the measuring window holds.
#[derive(Clone, Debug)]
pub struct Measure {
    pub setup: String,
    pub name: String,
    /// The operation in the setup this window replaces.
    pub editing: bool,
    pub tools: Vec<ToolChoice>,
    pub chosen: usize,
    /// An index into [`KINDS`].
    pub kind: usize,
    /// An edge: the probe comes from the positive side (else from the negative one).
    pub from_positive: bool,
    /// A circle: a bore (else a boss).
    pub inside: bool,
    /// An index into [`TARGETS`].
    pub target: usize,
    /// A tool offset: the radius (else the length), and as wear (else as geometry).
    pub radius: bool,
    pub wear: bool,
    pub values: BTreeMap<&'static str, String>,
}

impl Measure {
    fn new(setup: &str, name: String, tools: Vec<ToolChoice>) -> Measure {
        let mut values = BTreeMap::new();
        for (key, text) in [
            (X, "0"),
            (Y, "0"),
            (Z, "0"),
            (DIAMETER, ""),
            (TRAVEL, "5"),
            (FEED, "100"),
            (CLEARANCE, "10"),
            (TOLERANCE, "0"),
            (OFFSET, "1"),
            (TOOL, ""),
        ] {
            values.insert(key, text.to_owned());
        }
        Measure {
            setup: setup.to_owned(),
            name,
            editing: false,
            tools,
            chosen: 0,
            kind: 0,
            from_positive: true,
            inside: true,
            target: 0,
            radius: false,
            wear: false,
            values,
        }
    }

    fn tool(&self) -> Option<&ToolChoice> {
        self.tools.get(self.chosen)
    }

    fn circle(&self) -> bool {
        KINDS.get(self.kind).is_some_and(|k| *k == "circle")
    }

    fn normalise_decimals(&mut self) {
        for text in self.values.values_mut() {
            if text.contains(',') {
                *text = decimal(text);
            }
        }
    }
}

/// A name for a new operation that no operation of `setup` has.
fn fresh_name(setup: &CamSetup, label: &str) -> String {
    let taken = |name: &str| setup.operations.iter().any(|op| op.name() == name);
    let mut count = setup.operations.len() + 1;
    while taken(&format!("{count} {label}")) {
        count += 1;
    }
    format!("{count} {label}")
}

/// Only touch probes measure.
fn probes(app: &SolveApp) -> Vec<ToolChoice> {
    let mut tools = tool_choices(app);
    tools.retain(|t| t.tool["kind"].as_str() == Some("probe"));
    tools
}

/// The window for the button `id`, in the first setup.
pub fn start(app: &SolveApp, id: &str) -> Option<(Kind, Vec<SelInput>)> {
    if id != BUTTON {
        return None;
    }
    let setup = app.session.doc.machining.setups.first()?;
    let label = app.tr_by_id("manufacture.measure.name").to_owned();
    let c = Measure::new(&setup.name, fresh_name(setup, &label), probes(app));
    Some((Kind::ManufactureMeasure(Box::new(c)), Vec::new()))
}

/// The window opened on the stored measuring operation `name` of `setup`; OK replaces it.
pub fn for_operation(app: &SolveApp, setup: Option<&str>, name: &str) -> Result<(Kind, Vec<SelInput>), String> {
    let s = &app.session;
    let setup = match setup {
        Some(setup) => s.doc.machining.setup(setup),
        None => s.doc.machining.setups.first(),
    }
    .ok_or_else(|| tr!(app, "manufacture.setup_first").to_owned())?;
    let op = setup.operations.iter().find(|op| op.name() == name).ok_or_else(|| tr!(app, "manufacture.no_such_operation").to_owned())?;
    let CamOperation::Measure { params, tool, .. } = op else { return Err(tr!(app, "manufacture.edit_faces_only").to_owned()) };
    let mut c = Measure::new(&setup.name, name.to_owned(), probes(app));
    c.editing = true;
    c.chosen = c.tools.iter().position(|t| t.number() == u64::from(*tool)).unwrap_or(0);
    // The probe of the operation is the design's own: when the list lacks it, it is put first.
    if c.tools.get(c.chosen).map(|t| t.number()) != Some(u64::from(*tool))
        && let Some(found) = s.doc.machining.tool(*tool).and_then(|t| serde_json::to_value(t).ok())
    {
        c.tools.insert(0, ToolChoice { tool: found, library: false, replaces: false });
        c.chosen = 0;
    }
    c.kind = KINDS.iter().position(|k| *k == params.kind.key()).unwrap_or(0);
    c.from_positive = params.from_positive;
    c.inside = params.inside;
    let text = |v: f64| format!("{v}");
    for (key, v) in [
        (X, params.position[0]),
        (Y, params.position[1]),
        (Z, params.position[2]),
        (TRAVEL, params.travel),
        (FEED, params.feed),
        (CLEARANCE, params.clearance),
        (TOLERANCE, params.tolerance),
    ] {
        c.values.insert(key, text(v));
    }
    if params.diameter > 0.0 {
        c.values.insert(DIAMETER, text(params.diameter));
    }
    match params.target {
        solidcraft_machining::MeasureTarget::Report => c.target = 0,
        solidcraft_machining::MeasureTarget::Origin { offset } => {
            c.target = 1;
            c.values.insert(OFFSET, offset.to_string());
        }
        solidcraft_machining::MeasureTarget::ToolOffset { tool, value, wear } => {
            c.target = 2;
            c.values.insert(TOOL, tool.to_string());
            c.radius = value == solidcraft_machining::ToolValue::Radius;
            c.wear = wear;
        }
    }
    Ok((Kind::ManufactureMeasure(Box::new(c)), Vec::new()))
}

pub fn title(_: &Measure) -> &'static str {
    "cmd.ui_manufacture_op_measure"
}

pub fn command(_: &Measure) -> &'static str {
    BUTTON
}

/// Number fields of `values`, one expression field each: the key, the words, the unit shown behind it.
fn number_rows(
    app: &SolveApp,
    host: &mut impl ToolBody,
    values: &mut BTreeMap<&'static str, String>,
    rows: &[(&'static str, &'static str, &'static str)],
) -> bool {
    let mut refs: Vec<(usize, &(&'static str, &'static str, &'static str), &mut String)> = Vec::new();
    for (key, text) in values.iter_mut() {
        if let Some((at, r)) = rows.iter().enumerate().find(|(_, r)| r.0 == *key) {
            refs.push((at, r, text));
        }
    }
    refs.sort_by_key(|(at, ..)| *at);
    let ids: Vec<String> = refs.iter().map(|(_, r, _)| format!("manufacture_measure_{}", r.0)).collect();
    let fields: Vec<Field<'_>> = refs.into_iter().zip(&ids).map(|((_, r, text), id)| Field::expr(id, app.tr_by_id(r.1), text, r.2)).collect();
    host.show(fields)
}

/// The rows, top to bottom: setup and probe, what is measured and where, how, and what becomes of the result.
pub fn rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Measure) -> bool {
    c.normalise_decimals();
    let mut entered = false;
    // The setup, when there are several to choose from.
    let setups: Vec<&str> = app.session.doc.machining.setups.iter().map(|s| s.name.as_str()).collect();
    if setups.len() > 1 && !c.editing {
        let mut at = setups.iter().position(|n| *n == c.setup).unwrap_or(0);
        let before = at;
        host.show([Field::choice("manufacture_measure_setup", tr!(app, "manufacture.turn.setup"), &mut at, &setups)]);
        if at != before
            && let Some(setup) = app.session.doc.machining.setups.get(at)
        {
            c.setup = setup.name.clone();
            let label = app.tr_by_id("manufacture.measure.name").to_owned();
            c.name = fresh_name(setup, &label);
        }
    }
    // The probe.
    if c.tools.is_empty() {
        host.show([Field::warning("manufacture_measure_no_probe", tr!(app, "manufacture.measure.no_probe"))]);
    } else {
        let labels: Vec<String> = c
            .tools
            .iter()
            .map(|t| {
                let source = if t.library { tr!(app, "manufacture.library") } else { tr!(app, "manufacture.design") };
                let description = t.tool["description"].as_str().filter(|d| !d.is_empty()).map(|d| format!("  {d}")).unwrap_or_default();
                let ball = t.tool["diameter"].as_f64().map(|d| format!("  Ø{d} mm")).unwrap_or_default();
                format!("T{}{ball}{description}  ({source})", t.number())
            })
            .collect();
        let shown: Vec<&str> = labels.iter().map(String::as_str).collect();
        host.show([Field::choice("manufacture_measure_tool", tr!(app, "manufacture.tool"), &mut c.chosen, &shown)]);
        if let Some(tool) = c.tools.get(c.chosen)
            && tool.library
        {
            host.show([Field::hint("manufacture_measure_copies", tr!(app, "manufacture.copied_into_design"))]);
        }
    }
    // What is measured.
    let kinds: Vec<&str> = KIND_LABELS.iter().map(|k| app.tr_by_id(k)).collect();
    host.show([Field::choice("manufacture_measure_kind", tr!(app, "manufacture.measure.kind"), &mut c.kind, &kinds)]);
    // Where: the nominal point.
    let mm = "mm";
    entered |= number_rows(
        app,
        host,
        &mut c.values,
        &[(X, "manufacture.measure.x", mm), (Y, "manufacture.measure.y", mm), (Z, "manufacture.measure.z", mm)],
    );
    if c.circle() {
        let how = [tr!(app, "manufacture.measure.boss"), tr!(app, "manufacture.measure.bore")];
        // `binary` shows its first word for false: a boss, and a bore for true.
        entered |= host.show([Field::binary("manufacture_measure_inside", tr!(app, "manufacture.measure.circle_kind"), &mut c.inside, how)]);
        entered |= number_rows(app, host, &mut c.values, &[(DIAMETER, "manufacture.measure.diameter", mm)]);
    } else if KINDS.get(c.kind).is_some_and(|k| *k != "edge_z") {
        let sides = [tr!(app, "manufacture.measure.from_negative"), tr!(app, "manufacture.measure.from_positive")];
        entered |= host.show([Field::binary("manufacture_measure_side", tr!(app, "manufacture.measure.side"), &mut c.from_positive, sides)]);
    }
    // How: the travel, the feed, the height between touches, the tolerance.
    entered |= number_rows(
        app,
        host,
        &mut c.values,
        &[
            (TRAVEL, "manufacture.measure.travel", mm),
            (FEED, "manufacture.measure.feed", "mm/min"),
            (CLEARANCE, "manufacture.measure.clearance", mm),
            (TOLERANCE, "manufacture.measure.tolerance", mm),
        ],
    );
    // The result.
    let targets: Vec<&str> = TARGET_LABELS.iter().map(|k| app.tr_by_id(k)).collect();
    host.show([Field::choice("manufacture_measure_target", tr!(app, "manufacture.measure.target"), &mut c.target, &targets)]);
    match TARGETS.get(c.target).copied() {
        Some("origin") => {
            entered |= number_rows(app, host, &mut c.values, &[(OFFSET, "manufacture.measure.offset", "1…6")]);
        }
        Some("tool_offset") => {
            entered |= number_rows(app, host, &mut c.values, &[(TOOL, "manufacture.measure.tool_number", "")]);
            let values = [tr!(app, "manufacture.measure.value_length"), tr!(app, "manufacture.measure.value_radius")];
            host.show([Field::binary("manufacture_measure_value", tr!(app, "manufacture.measure.value"), &mut c.radius, values)]);
            let wears = [tr!(app, "manufacture.measure.geometry"), tr!(app, "manufacture.measure.wear")];
            host.show([Field::binary("manufacture_measure_wear", tr!(app, "manufacture.measure.wear_label"), &mut c.wear, wears)]);
        }
        _ => {}
    }
    host.show([Field::hint("manufacture_measure_note", tr!(app, "manufacture.measure.note"))]);
    c.normalise_decimals();
    entered
}

/// The commands OK runs: the library probe copied into the design when needed, then the measuring operation.
pub fn commands(app: &SolveApp, c: &Measure, _inputs: &[SelInput]) -> Result<Vec<(String, Value)>, String> {
    let tool = c.tool().ok_or_else(|| tr!(app, "manufacture.no_tool_to_pick").to_owned())?;
    let kind = KINDS.get(c.kind).copied().unwrap_or("edge_x");
    let name = match app.session.doc.machining.setup(&c.setup) {
        Some(setup) if !c.editing && setup.operations.iter().any(|op| op.name() == c.name) => {
            fresh_name(setup, app.tr_by_id("manufacture.measure.name"))
        }
        _ => c.name.clone(),
    };
    let value = |key: &str, label: &str, default: Option<f64>| -> Result<f64, String> {
        let text = c.values.get(key).map(String::as_str).unwrap_or_default();
        if text.trim().is_empty() {
            return default.ok_or_else(|| tr!(app, "manufacture.measure.needs_number", what = app.tr_by_id(label)).to_string());
        }
        number(text).ok_or_else(|| tr!(app, "manufacture.measure.needs_number", what = app.tr_by_id(label)).to_string())
    };
    let position = [value(X, "manufacture.measure.x", None)?, value(Y, "manufacture.measure.y", None)?, value(Z, "manufacture.measure.z", None)?];
    let mut params = json!({
        "setup": c.setup, "name": name, "tool": tool.number(), "kind": kind, "position": position,
        "travel": value(TRAVEL, "manufacture.measure.travel", Some(5.0))?,
        "feed": value(FEED, "manufacture.measure.feed", Some(100.0))?,
        "clearance": value(CLEARANCE, "manufacture.measure.clearance", Some(10.0))?,
        "tolerance": value(TOLERANCE, "manufacture.measure.tolerance", Some(0.0))?,
    });
    if kind == "circle" {
        params["diameter"] = json!(value(DIAMETER, "manufacture.measure.diameter", None)?);
        params["inside"] = json!(c.inside);
    } else if kind != "edge_z" {
        params["from_positive"] = json!(c.from_positive);
    }
    params["target"] = match TARGETS.get(c.target).copied() {
        Some("origin") => {
            let offset = value(OFFSET, "manufacture.measure.offset", None)?;
            json!({"what": "origin", "offset": offset as u64})
        }
        Some("tool_offset") => {
            let number = value(TOOL, "manufacture.measure.tool_number", None)?;
            json!({"what": "tool_offset", "tool": number as u64, "value": if c.radius { "radius" } else { "length" }, "wear": c.wear})
        }
        _ => json!({"what": "report"}),
    };
    let mut made: Vec<(String, Value)> = define_command(tool).into_iter().collect();
    made.push(("machining.op.measure".to_owned(), params));
    Ok(made)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario::Harness;

    #[test]
    fn the_window_makes_a_measuring_operation_and_opens_on_it_again() {
        let mut h = Harness::new();
        for (id, p) in [
            ("machining.tool.define", json!({"number": 9, "kind": "probe", "diameter": 4, "flute_length": 30})),
            ("machining.setup", json!({"name": "Top", "work_offset": 1, "stock": {"min": [0, 0, -10], "max": [40, 30, 0]}})),
        ] {
            h.app.run(id, p).unwrap_or_else(|e| panic!("{id}: {e}"));
        }
        let (kind, _) = start(&h.app, BUTTON).expect("a window");
        let Kind::ManufactureMeasure(mut c) = kind else { panic!("not the measuring window") };
        assert_eq!(c.tools.len(), 1);
        c.kind = 3;
        c.values.insert(DIAMETER, "10".into());
        c.values.insert(X, "20".into());
        c.values.insert(Y, "15".into());
        c.values.insert(Z, "-4".into());
        c.target = 1;
        c.values.insert(OFFSET, "2".into());
        let made = commands(&h.app, &c, &[]).expect("commands");
        for (id, p) in made {
            h.app.run(&id, p).unwrap_or_else(|e| panic!("{id}: {e}"));
        }
        let (again, _) = for_operation(&h.app, Some("Top"), &c.name).expect("opens on the stored operation");
        let Kind::ManufactureMeasure(again) = again else { panic!("not the measuring window") };
        assert!(again.editing && again.circle() && again.inside);
        assert_eq!((again.target, again.values.get(OFFSET).map(String::as_str)), (1, Some("2")));
        assert_eq!(again.values.get(DIAMETER).map(String::as_str), Some("10"));
    }
}
