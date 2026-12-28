//! The Heights page of an operation window: what each height is measured from, the distance above
//! that, and the levels this comes to, shown as numbers and as planes in the view.

use crate::SolveApp;
use crate::dialogs::tool_body::ToolBody;
use crate::dialogs_manufacture::{OpKind, Operation, decimal, picked, picked_edges};
use crate::selection::{ORIGIN, PLANAR_FACES, SNAP_POINTS, SelInput, VERTICES};
use crate::tool_form::Field;
use serde_json::{Value, json};
use solidcraft_engine::cmd::PlannedHeights;
use solidcraft_engine::doc::expr::Kind as ValueKind;
use solidcraft_engine::doc::machining::{CamHeightFrom, CamHeightPick, CamHeightsFrom};
use solidcraft_engine::{Sel, Session};

/// The heights, top to bottom; each has a pick of its own at the end of the window's inputs.
pub(crate) const COUNT: usize = 4;
const CLEARANCE: usize = 0;
const RETRACT: usize = 1;
const TOP: usize = 2;
const BOTTOM: usize = 3;
const KEYS: [&str; COUNT] = ["clearance", "retract", "top", "bottom"];
const LABELS: [&str; COUNT] = ["manufacture.clearance", "manufacture.retract", "manufacture.top", "manufacture.bottom"];

/// What a height can be measured from: the command's word and the shown text.
const FROM: [(&str, &str); 10] = [
    ("geometry", "manufacture.from_geometry"),
    ("point", "manufacture.from_point"),
    ("model_top", "manufacture.from_model_top"),
    ("model_bottom", "manufacture.from_model_bottom"),
    ("stock_top", "manufacture.from_stock_top"),
    ("stock_bottom", "manufacture.from_stock_bottom"),
    ("zero", "manufacture.from_zero"),
    ("top", "manufacture.from_top"),
    ("bottom", "manufacture.from_bottom"),
    ("retract", "manufacture.from_retract"),
];

fn index(word: &str) -> usize {
    FROM.iter().position(|(w, _)| *w == word).unwrap_or(0)
}

/// Whether the height `row` may be measured from `FROM[from]`: never from itself or a height that
/// is measured from it.
fn offered(row: usize, from: usize) -> bool {
    match FROM[from].0 {
        "retract" => row == CLEARANCE,
        "top" => row != TOP,
        "bottom" => row != BOTTOM,
        _ => true,
    }
}

#[derive(Clone, Debug)]
pub(crate) struct HeightsUi {
    /// An index into [`FROM`] for each height.
    from: [usize; COUNT],
    /// What the heights come to, and the parameters that was worked out for.
    asked: Option<(u64, Value)>,
    pub(crate) planned: Option<Result<PlannedHeights, String>>,
}

impl HeightsUi {
    /// A new operation works from the top of the stock to the picked geometry; a contour goes
    /// through the stock, face milling stops at the top of the part.
    pub(crate) fn new(kind: OpKind, has_stock: bool) -> HeightsUi {
        let above = if has_stock { "stock_top" } else { "model_top" };
        let bottom = match kind {
            OpKind::Contour if has_stock => "stock_bottom",
            OpKind::Contour => "model_bottom",
            OpKind::Face => "model_top",
            OpKind::Rough => "model_bottom",
            _ => "geometry",
        };
        let top = if kind == OpKind::Chamfer { "geometry" } else { above };
        HeightsUi { from: [above, above, top, bottom].map(index), asked: None, planned: None }
    }

    /// The window opened on a stored operation.
    pub(crate) fn of(from: &CamHeightsFrom) -> HeightsUi {
        let word = |from: &CamHeightFrom| match from {
            CamHeightFrom::Zero => "zero",
            CamHeightFrom::StockTop => "stock_top",
            CamHeightFrom::StockBottom => "stock_bottom",
            CamHeightFrom::ModelTop => "model_top",
            CamHeightFrom::ModelBottom => "model_bottom",
            CamHeightFrom::Geometry => "geometry",
            CamHeightFrom::Top => "top",
            CamHeightFrom::Bottom => "bottom",
            CamHeightFrom::Retract => "retract",
            CamHeightFrom::Point(_) => "point",
        };
        HeightsUi { from: [&from.clearance, &from.retract, &from.top, &from.bottom].map(|f| index(word(f))), asked: None, planned: None }
    }

    /// The heights measured from a picked point, for the rows the operation shows.
    pub(crate) fn picked(&self, kind: OpKind) -> Vec<usize> {
        let from = self.from;
        rows_of(kind).iter().copied().filter(move |row| FROM[from[*row]].0 == "point").collect()
    }

    /// Face milling switched between the stock's top and picked faces: its bottom goes along
    /// unless it was set to something else.
    pub(crate) fn face_region(&mut self, stock: bool) {
        let (old, new) = if stock { ("geometry", "model_top") } else { ("model_top", "geometry") };
        if self.from[BOTTOM] == index(old) {
            self.from[BOTTOM] = index(new);
        }
    }

    /// Roughing switched between the whole part and picked faces.
    pub(crate) fn rough_region(&mut self, model: bool) {
        let (old, new) = if model { ("geometry", "model_bottom") } else { ("model_bottom", "geometry") };
        if self.from[BOTTOM] == index(old) {
            self.from[BOTTOM] = index(new);
        }
    }

    /// How deep the operation goes, when its heights are known.
    pub(crate) fn depth(&self) -> Option<f64> {
        let heights = self.planned.as_ref()?.as_ref().ok()?.heights;
        Some(heights.top - heights.bottom)
    }

    /// Work the heights out again when the design or the window's values changed.
    pub(crate) fn refresh(&mut self, s: &Session, params: Result<Value, String>) {
        let params = match params {
            Ok(params) => params,
            Err(error) => {
                (self.asked, self.planned) = (None, Some(Err(error)));
                return;
            }
        };
        if self.asked.as_ref().is_some_and(|(revision, asked)| *revision == s.revision && *asked == params) {
            return;
        }
        self.planned = Some(solidcraft_engine::cmd::planned_heights(s, &params));
        self.asked = Some((s.revision, params));
    }

    /// `clearance_from` and its like for the operation's command.
    pub(crate) fn write(&self, app: &SolveApp, kind: OpKind, inputs: &[SelInput], params: &mut Value) -> Result<(), String> {
        let first = inputs.len().saturating_sub(COUNT);
        for &row in rows_of(kind) {
            if kind.opening_heights() && row != CLEARANCE {
                continue;
            }
            let word = FROM[self.from[row]].0;
            let from = if word == "point" {
                let what = app.tr_by_id(LABELS[row]);
                point_of(crate::selection::items(inputs, first + row))
                    .ok_or_else(|| tr!(app, "manufacture.height_needs_point", what = what).to_owned())?
            } else {
                json!(word)
            };
            params[format!("{}_from", KEYS[row])] = from;
        }
        Ok(())
    }
}

/// The heights the operation has rows for.
fn rows_of(kind: OpKind) -> &'static [usize] {
    match kind {
        OpKind::Drill | OpKind::Tap | OpKind::Thread => &[CLEARANCE, RETRACT],
        OpKind::Chamfer => &[CLEARANCE, RETRACT, TOP],
        _ => &[CLEARANCE, RETRACT, TOP, BOTTOM],
    }
}

/// Measure the height `row` from `word`.
#[cfg(test)]
pub(crate) fn choose(heights: &mut HeightsUi, row: usize, word: &str) -> bool {
    heights.from[row] = index(word);
    offered(row, heights.from[row])
}

/// One pick for each height: a corner, a point or a flat face.
pub(crate) fn inputs() -> Vec<SelInput> {
    ["manufacture.point_clearance", "manufacture.point_retract", "manufacture.point_top", "manufacture.point_bottom"]
        .map(|label| SelInput::new(label, VERTICES | SNAP_POINTS | ORIGIN | PLANAR_FACES, false))
        .into()
}

/// Pick the stored points again.
pub(crate) fn refill(s: &Session, from: &CamHeightsFrom, inputs: &mut [SelInput]) {
    for (input, from) in inputs.iter_mut().zip([&from.clearance, &from.retract, &from.top, &from.bottom]) {
        let CamHeightFrom::Point(pick) = from else { continue };
        let vec = |at: &[f64; 3]| cad_values::Vec3::new(at[0], at[1], at[2]);
        match pick {
            CamHeightPick::Face(face) => input.items.extend(
                crate::dialogs::named_refill(s, Some(&face.body), &face.name, vec(&face.at), false)
                    .or_else(|| crate::dialogs::face_sel_on(s, Some(&face.body), vec(&face.at))),
            ),
            CamHeightPick::Edge { edge, .. } => input.items.push(Sel::Vertex { body: edge.body.clone(), point: vec(&edge.at) }),
            CamHeightPick::At(at) => input.items.push(Sel::Vertex { body: String::new(), point: vec(at) }),
        }
    }
}

fn point_of(items: &[Sel]) -> Option<Value> {
    items.iter().find_map(|sel| match sel {
        Sel::Vertex { body, point } if body.is_empty() => Some(json!({"at": [point.x, point.y, point.z]})),
        Sel::Vertex { body, point } => Some(json!({"body": body, "at": [point.x, point.y, point.z]})),
        Sel::Face { body, point, .. } => Some(json!({"body": body, "at": [point.x, point.y, point.z], "kind": "face"})),
        _ => None,
    })
}

/// The part of the operation's command its heights depend on.
pub(crate) fn params(app: &SolveApp, c: &Operation, inputs: &[SelInput]) -> Result<Value, String> {
    let length = |text: &str| crate::length_input::expression(&app.session.doc, &decimal(text), ValueKind::Length);
    let mut params = json!({"setup": c.setup, "clearance": length(&c.clearance), "retract": length(&c.retract)});
    if !c.kind.opening_heights() {
        params["top"] = json!(length(&c.top));
        params["bottom"] = json!(length(if c.kind == OpKind::Chamfer { &c.top } else { &c.bottom }));
    }
    let list = |picks: Vec<(String, [f64; 3])>| -> Vec<Value> { picks.into_iter().map(|(body, at)| json!({"body": body, "at": at})).collect() };
    if c.kind.opening_heights() {
        // A boss's face says nothing about these two heights.
        let external = c.kind == OpKind::Thread && c.thread.external;
        let holes = if external { Vec::new() } else { list(picked(inputs, 0).into_iter().chain(picked(inputs, 1)).collect()) };
        if !holes.is_empty() {
            params["seeds"] = json!(holes);
        }
    } else if c.kind == OpKind::Face && c.from_stock {
        params["stock_top"] = json!(true);
    } else if c.on_part() {
        params["model"] = json!(true);
    } else {
        let edges = if c.kind.takes_edges() { list(picked_edges(inputs, 1)) } else { Vec::new() };
        let holes = if c.kind == OpKind::Chamfer { list(picked(inputs, 1)) } else { Vec::new() };
        let faces = list(picked(inputs, 0));
        for (key, picks) in [("edges", edges), ("seeds", holes), ("faces", faces)] {
            if !picks.is_empty() {
                params[key] = json!(picks);
                break;
            }
        }
    }
    c.heights.write(app, c.kind, inputs, &mut params)?;
    if c.kind == OpKind::Chamfer {
        // The edge's height is both: where the chamfer's tip goes is the kernel's business.
        params["bottom_from"] = params["top_from"].clone();
    }
    Ok(params)
}

/// The rows: for each height what it is measured from and the distance above that, then the levels.
pub(crate) fn rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation, inputs: &[SelInput]) -> bool {
    let drills = c.kind.opening_heights();
    let thread = c.kind == OpKind::Thread;
    let mut entered = false;
    for &row in rows_of(c.kind) {
        let (label, help) = match (row, c.kind) {
            (CLEARANCE, _) => (tr!(app, "manufacture.clearance"), tr!(app, "manufacture.clearance_help")),
            (RETRACT, OpKind::Thread) => (tr!(app, "manufacture.retract"), tr!(app, "manufacture.thread.retract_help")),
            (RETRACT, _) if drills => (tr!(app, "manufacture.retract_hole"), tr!(app, "manufacture.retract_hole_help")),
            (RETRACT, _) => (tr!(app, "manufacture.retract"), tr!(app, "manufacture.retract_help")),
            (TOP, OpKind::Chamfer) => (tr!(app, "manufacture.edge_height"), tr!(app, "manufacture.height_from_help")),
            (TOP, _) => (tr!(app, "manufacture.top"), tr!(app, "manufacture.height_from_help")),
            _ => (tr!(app, "manufacture.bottom"), tr!(app, "manufacture.height_from_help")),
        };
        let (from_target, target) = [
            ("manufacture_clearance_from", "manufacture_clearance"),
            ("manufacture_retract_from", "manufacture_retract"),
            ("manufacture_top_from", "manufacture_top"),
            ("manufacture_bottom_from", "manufacture_bottom"),
        ][row];
        let value = match row {
            CLEARANCE => &mut c.clearance,
            RETRACT => &mut c.retract,
            TOP => &mut c.top,
            _ => &mut c.bottom,
        };
        if drills && row == RETRACT {
            // A hole's retract height counts from its own opening.
            entered |= host.show([Field::expr(target, label, value, "").with_help(help)]);
            continue;
        }
        let shown: Vec<usize> = (0..FROM.len()).filter(|from| offered(row, *from)).collect();
        let names: Vec<&str> = shown.iter().map(|from| app.tr_by_id(FROM[*from].1)).collect();
        let mut at = shown.iter().position(|from| *from == c.heights.from[row]).unwrap_or(0);
        entered |= host.show([
            Field::choice(from_target, label, &mut at, &names).with_help(help),
            Field::expr(target, tr!(app, "manufacture.height_offset"), value, "").with_help(tr!(app, "manufacture.height_offset_help")),
        ]);
        c.heights.from[row] = shown.get(at).copied().unwrap_or(c.heights.from[row]);
    }
    let asked = params(app, c, inputs);
    c.heights.refresh(&app.session, asked);
    let text = match &c.heights.planned {
        Some(Ok(planned)) => {
            let h = planned.heights;
            let z = |v: f64| format!("{:.2}", if v.abs() < 0.005 { 0.0 } else { v });
            let ordered = h.clearance >= h.retract && h.retract >= h.top && h.top >= h.bottom;
            match (drills, c.kind, ordered) {
                (true, ..) => tr!(app, "manufacture.levels_hole", clearance = &z(h.clearance)).to_owned(),
                (_, _, false) => {
                    tr!(app, "manufacture.levels_wrong", clearance = &z(h.clearance), retract = &z(h.retract), top = &z(h.top), bottom = &z(h.bottom))
                        .to_owned()
                }
                (_, OpKind::Chamfer, _) => {
                    tr!(app, "manufacture.levels_edge", clearance = &z(h.clearance), retract = &z(h.retract), top = &z(h.top)).to_owned()
                }
                _ => tr!(app, "manufacture.levels", clearance = &z(h.clearance), retract = &z(h.retract), top = &z(h.top), bottom = &z(h.bottom))
                    .to_owned(),
            }
        }
        Some(Err(error)) => error.clone(),
        None => String::new(),
    };
    let mut fields = Vec::new();
    if thread {
        fields.push(Field::hint("manufacture_top_thread", tr!(app, "manufacture.thread.heights_from_model")));
    } else if drills {
        fields.push(Field::hint("manufacture_top_hole", tr!(app, "manufacture.top_hole")));
        fields.push(Field::hint("manufacture_bottom_hole", tr!(app, "manufacture.bottom_hole")));
    } else if c.kind == OpKind::Chamfer {
        fields.push(Field::hint("manufacture_bottom_chamfer", tr!(app, "manufacture.bottom_chamfer")));
    }
    if !text.is_empty() {
        fields.push(Field::hint("manufacture_levels", &text));
    }
    entered | host.show(fields)
}

/// A level to draw: its name, its corners in the model, and whether it bounds the cutting.
pub(crate) struct Level {
    pub(crate) label: &'static str,
    pub(crate) corners: [[f64; 3]; 4],
    pub(crate) cuts: bool,
}

/// The levels the open window's Heights page describes.
pub(crate) fn shown(c: &Operation) -> Vec<Level> {
    if !c.on_heights() {
        return Vec::new();
    }
    let Some(Ok(PlannedHeights { heights: h, outline: Some((corners, up)) })) = &c.heights.planned else { return Vec::new() };
    let z = [h.clearance, h.retract, h.top, h.bottom];
    rows_of(c.kind)
        .iter()
        .filter(|row| !(c.kind.opening_heights() && **row == RETRACT))
        .map(|&row| Level {
            label: LABELS[row],
            corners: corners.map(|p| [p.x + up.x * z[row], p.y + up.y * z[row], p.z + up.z * z[row]]),
            cuts: row >= TOP,
        })
        .collect()
}
