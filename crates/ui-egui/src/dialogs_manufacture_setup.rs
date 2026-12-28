//! The setup window of the Manufacture workspace. It reads left to right over its tabs and top to
//! bottom on each: 1. Machine (from the machine list; its post writes the G-code), 2. Work zero
//! (a point on the stock or model box, or a picked point; the zero point 1 to 6), 3. Stock
//! (a box around the model with offsets, a box, a cylinder or a tube of fixed size, or a cylinder
//! around the model; what it is made of and how hard it is), 4. Workholding (what holds the stock
//! and where; the same description for a lathe's chuck and a mill's vise), 5. Program (number or
//! name, and comment). OK runs `machining.setup`; with a setup already made the window opens on it and OK
//! replaces it, keeping its operations.

use crate::SolveApp;
use crate::dialogs::tool_body::ToolBody;
use crate::dialogs::{Dialog, Kind};
use crate::selection::{EDGES, ORIGIN, PLANAR_FACES, SNAP_POINTS, SelInput, VERTICES};
use crate::tool_form::{Control, Field};
use serde_json::{Value, json};
use solidcraft_engine::Sel;
use solidcraft_engine::cmd::{DesignMaterial, OrientationAxes, design_material, orientation_axes};
use solidcraft_engine::doc::expr::Kind as ValueKind;
use solidcraft_engine::doc::machining::{BoxAxisRef, CamAxisPick, CamStock, WcsOrientationMode, WcsOriginMode};
use solidcraft_machining::Material;
use std::ops::Range;

/// The tabs, left to right, by their stable names.
/// The tabs' symbols, in the same order; the words stay the hover text.
const TAB_ICONS: [&str; 5] = ["cam_machine", "cam_tab_zero", "cam_tab_stock", "cam_tab_axes", "cam_post"];
const TAB_TARGETS: [&str; 5] = [
    "manufacture:setup_tab:machine",
    "manufacture:setup_tab:zero",
    "manufacture:setup_tab:stock",
    "manufacture:setup_tab:workholding",
    "manufacture:setup_tab:program",
];
const MACHINE: usize = 0;
const ZERO: usize = 1;
const STOCK: usize = 2;
const WORKHOLDING: usize = 3;

/// The stock modes by index: a box around the model, a box of fixed size, a cylinder of fixed size, a
/// tube of fixed size, a cylinder around the model.
const STOCK_AROUND: usize = 0;
const STOCK_FIXED: usize = 1;
/// The index of the vise among the holder kinds (`HOLD_KINDS`).
const HOLD_VISE: usize = 3;
/// The index of the chuck among the holder kinds (`HOLD_KINDS`).
const HOLD_CHUCK: usize = 0;
const STOCK_CYLINDER: usize = 2;
const STOCK_TUBE: usize = 3;
const STOCK_ROUND: usize = 4;

/// The holders by index, as `machining.setup` names them, and the stock ends.
const HOLD_KINDS: [&str; 5] = ["chuck", "collet", "center", "vise", "other"];
const HOLD_ENDS: [&str; 2] = ["min", "max"];

/// Where the work zero is taken from: a point on the stock box, one on the model box, or a pick.
const FROM_STOCK: usize = 0;
const FROM_MODEL: usize = 1;
const FROM_PICK: usize = 2;

const POINT_LABEL: &str = "manufacture.zero_point";
const PICKS: crate::selection::Accept = VERTICES | SNAP_POINTS | ORIGIN;

/// The pick inputs, in order: the zero point, then the picks that orient the work frame.
const ZERO_IN: usize = 0;
const Z_IN: usize = 1;
const X_IN: usize = 2;
const Y_IN: usize = 3;
/// The orientations by index: the model's, Z and X, Z and Y, X and Y. Their names as `machining.setup` knows them.
const ORIENT_MODES: [&str; 4] = ["model", "z_and_x", "z_and_y", "x_and_y"];

/// The model's box when the window opened: least corner, greatest corner.
type Bounds = ([f64; 3], [f64; 3]);

#[derive(Clone, Debug)]
pub struct Setup {
    pub tab: usize,
    /// The setup this window replaces; `None` makes a new one.
    pub name: Option<String>,
    /// The machine list as `machining.machines.list` gave it, and the chosen one (0 is none).
    pub machines: Vec<Value>,
    pub machine: usize,
    pub zero_from: usize,
    /// Per axis X, Y, Z: 0 least, 1 middle, 2 greatest.
    pub point: [usize; 3],
    /// 0 to 5 for zero points 1 to 6.
    pub offset: usize,
    /// 0 box around the model, 1 box of fixed size, 2 cylinder, 3 tube, 4 cylinder around the model.
    pub stock_mode: usize,
    pub side: String,
    pub top: String,
    pub bottom: String,
    pub width: String,
    pub depth: String,
    pub height: String,
    /// Fixed box: where it lies against the part, in work X, Y and Z.
    pub stock_dx: String,
    pub stock_dy: String,
    pub stock_dz: String,
    /// Cylinder and tube: the outer diameter, the bore (tube) and the length along the work Z axis.
    pub diameter: String,
    pub bore: String,
    pub length: String,
    /// Cylinder around the model: how far it stands out radially, in front of the part and behind it.
    pub radial: String,
    pub front: String,
    pub back: String,
    /// Whether the stock is held by a holder, which one (an index of `HOLD_KINDS`), at which end
    /// (an index of `HOLD_ENDS`), and the sizes of the holder.
    pub hold: bool,
    pub hold_kind: usize,
    pub hold_end: usize,
    pub hold_length: String,
    pub hold_diameter: String,
    /// A vise's depth (its footprint is rectangular); unused for a round holder.
    pub hold_depth: String,
    /// A chuck's number of jaws; empty when not stated.
    pub hold_jaws: String,
    /// The holder library entry picked (0: none) and the one whose values were last copied in.
    pub hold_pick: usize,
    pub hold_picked: usize,
    /// One jaw's width (across) and height (radial); 0 mm when not stated.
    pub hold_jaw_width: String,
    pub hold_jaw_height: String,
    pub hold_body: String,
    pub program: String,
    pub comment: String,
    pub bounds: Option<Bounds>,
    /// 0 the model's axes, 1 Z and X, 2 Z and Y, 3 X and Y (picked in the view).
    pub orient: usize,
    /// Reverse the picked X, Y, Z.
    pub flip: [bool; 3],
    /// The library's materials, and the setup's own copy when it differs from the library's.
    pub materials: Vec<Material>,
    /// 0 the design's material, else 1 + the place in the list of materials.
    pub material: usize,
    /// The measured hardness (HB); empty for the material's usual one.
    pub hardness: String,
    design: DesignMaterial,
    /// The last of `materials` is the setup's own copy, not the library's.
    stored_material: bool,
    /// How the machine the design stores compares with the machine list: 0 no copy or the same,
    /// 1 not in the list, 2 the list's entry differs.
    machine_note: u8,
    /// Kept from the setup being changed.
    multiple_offsets: bool,
}

fn mm(value: f64) -> String {
    format!("{} mm", (value * 1.0e4).round() / 1.0e4)
}

fn axis_ref(index: usize) -> BoxAxisRef {
    match index {
        0 => BoxAxisRef::Negative,
        1 => BoxAxisRef::Center,
        _ => BoxAxisRef::Positive,
    }
}

fn axis_index(r: BoxAxisRef) -> usize {
    match r {
        BoxAxisRef::Negative => 0,
        BoxAxisRef::Center => 1,
        BoxAxisRef::Positive => 2,
    }
}

fn along(lo: f64, hi: f64, index: usize) -> f64 {
    match index {
        0 => lo,
        1 => (lo + hi) / 2.0,
        _ => hi,
    }
}

fn model_bounds(app: &SolveApp) -> Option<Bounds> {
    let b = crate::viewport::view_bounds(app);
    (!b.is_empty()).then_some(([b.min.x, b.min.y, b.min.z], [b.max.x, b.max.y, b.max.z]))
}

fn dot(a: [f64; 3], b: cad_values::Vec3) -> f64 {
    a[0] * b.x + a[1] * b.y + a[2] * b.z
}

/// A point of the work frame (origin at the model's origin) in the model.
fn to_model(axes: Option<&OrientationAxes>, p: [f64; 3]) -> [f64; 3] {
    match axes {
        None => p,
        Some(a) => [0, 1, 2].map(|i| [a.x.x, a.x.y, a.x.z][i] * p[0] + [a.y.x, a.y.y, a.y.z][i] * p[1] + [a.z.x, a.z.y, a.z.z][i] * p[2]),
    }
}

/// A model point in the work frame (origin at the model's origin).
fn to_work(axes: &OrientationAxes, p: [f64; 3]) -> [f64; 3] {
    [dot(p, axes.x), dot(p, axes.y), dot(p, axes.z)]
}

fn face_sel(app: &SolveApp, body: &str, name: &str, at: [f64; 3]) -> Option<Sel> {
    let state = app.session.model.state();
    let model = state.body(body)?;
    let (index, _) = solidcraft_engine::doc::naming::face_on_body(model, name, cad_values::Vec3::new(at[0], at[1], at[2]))?;
    Some(Sel::Face { body: body.to_owned(), index, point: cad_values::Vec3::new(at[0], at[1], at[2]) })
}

fn edge_sel(app: &SolveApp, body: &str, name: &str, at: [f64; 3]) -> Option<Sel> {
    let state = app.session.model.state();
    let model = state.body(body)?;
    let hit = solidcraft_engine::doc::naming::locate_edge(model, name, cad_values::Vec3::new(at[0], at[1], at[2])).ok()?;
    Some(Sel::Edge { body: body.to_owned(), index: hit.edge, point: cad_values::Vec3::new(at[0], at[1], at[2]) })
}

/// One pick as `machining.setup` takes it.
fn pick_json(sel: &Sel, faces: bool) -> Option<Value> {
    match sel {
        Sel::Face { body, point, .. } if faces => Some(json!({"kind": "face", "body": body, "at": [point.x, point.y, point.z]})),
        Sel::Edge { body, point, .. } => Some(json!({"kind": "edge", "body": body, "at": [point.x, point.y, point.z]})),
        _ => None,
    }
}

/// The `orientation` the window describes, picks and reversals included.
fn orientation_json(c: &Setup, inputs: &[SelInput]) -> Value {
    let mut o =
        json!({"mode": ORIENT_MODES.get(c.orient).copied().unwrap_or("model"), "flip_x": c.flip[0], "flip_y": c.flip[1], "flip_z": c.flip[2]});
    for (key, input, faces) in [("z", Z_IN, true), ("x", X_IN, false), ("y", Y_IN, false)] {
        if let Some(pick) = crate::selection::items(inputs, input).first().and_then(|sel| pick_json(sel, faces)) {
            o[key] = pick;
        }
    }
    o
}

impl Setup {
    /// The material that counts: the chosen one, else the design's.
    fn workpiece(&self) -> Option<&Material> {
        match self.material.checked_sub(1) {
            Some(i) => self.materials.get(i),
            None => self.design.known.as_ref(),
        }
    }

    /// The work frame the picks give; `None` with the model's own axes, `Err` while the picks do not give one.
    fn axes(&self, app: &SolveApp, inputs: &[SelInput]) -> Result<Option<OrientationAxes>, String> {
        if self.orient == 0 {
            return Ok(None);
        }
        orientation_axes(&app.session, &orientation_json(self, inputs)).map(Some)
    }

    /// The model's box in the work frame (its origin at the model's origin): the model's own
    /// box with the model's axes.
    fn bounds_in(&self, axes: Option<&OrientationAxes>) -> Option<Bounds> {
        let (lo, hi) = self.bounds?;
        let Some(a) = axes else { return Some((lo, hi)) };
        let (mut least, mut most) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for i in 0..8usize {
            let corner = [if i & 1 == 0 { lo[0] } else { hi[0] }, if i & 2 == 0 { lo[1] } else { hi[1] }, if i & 4 == 0 { lo[2] } else { hi[2] }];
            let w = to_work(a, corner);
            for k in 0..3 {
                least[k] = least[k].min(w[k]);
                most[k] = most[k].max(w[k]);
            }
        }
        Some((least, most))
    }

    /// Copy a holder library entry's description into the holder fields; the setup keeps the copy.
    fn take_holder(&mut self, hold: &Value) {
        let text = |key: &str| hold[key].as_f64().map_or_else(|| "0 mm".to_owned(), mm);
        self.hold = true;
        self.hold_kind = HOLD_KINDS.iter().position(|k| hold["kind"].as_str() == Some(k)).unwrap_or(HOLD_CHUCK);
        self.hold_end = usize::from(hold["end"].as_str() == Some("max"));
        (self.hold_length, self.hold_diameter, self.hold_body) = (text("length"), text("diameter"), text("body_length"));
        (self.hold_jaw_width, self.hold_jaw_height) = (text("jaw_width"), text("jaw_height"));
        if hold["depth"].as_f64().is_some_and(|d| d > 0.0) {
            self.hold_depth = text("depth");
        }
        self.hold_jaws = hold["jaws"].as_u64().filter(|n| *n > 0).map_or_else(String::new, |n| n.to_string());
    }

    /// The chuck's number of jaws: 0 when the field is empty, else a whole number from 2 to 12.
    fn jaws(&self, app: &SolveApp) -> Result<u8, String> {
        let text = self.hold_jaws.trim();
        if text.is_empty() {
            return Ok(0);
        }
        text.parse::<u8>()
            .ok()
            .filter(|n| (2..=solidcraft_machining::workholding::MOST_JAWS).contains(n))
            .ok_or_else(|| tr!(app, "manufacture.needs_number", what = app.tr_by_id("manufacture.hold_jaws")).to_owned())
    }

    /// A length that may be negative (a shift along an axis), in mm.
    fn signed(&self, app: &SolveApp, text: &str, key: &str) -> Result<f64, String> {
        crate::length_input::eval(&app.session.doc, &crate::dialogs_manufacture::decimal(text), ValueKind::Length)
            .ok()
            .filter(|v| v.is_finite())
            .ok_or_else(|| tr!(app, "manufacture.needs_number", what = app.tr_by_id(key)).to_owned())
    }

    /// A length the window holds as an expression (a parameter, a unit, a sum), in mm; `positive`
    /// asks for more than 0, else 0 is allowed.
    fn value(&self, app: &SolveApp, text: &str, key: &str, positive: bool) -> Result<f64, String> {
        crate::length_input::eval(&app.session.doc, &crate::dialogs_manufacture::decimal(text), ValueKind::Length)
            .ok()
            .filter(|v| v.is_finite() && if positive { *v > 0.0 } else { *v >= 0.0 })
            .ok_or_else(|| tr!(app, "manufacture.needs_number", what = app.tr_by_id(key)).to_owned())
    }

    /// The stock box the window describes in the work frame (origin at the model's origin), or what is wrong with its values.
    /// A cylinder or tube stands on the middle of the model's box with its axis along work Z, so its box is the square about
    /// the axis; the turning commands read the round stock from the setup's `stock_spec`.
    fn stock_box(&self, app: &SolveApp, axes: Option<&OrientationAxes>) -> Result<Bounds, String> {
        let (lo, hi) = self.bounds_in(axes).ok_or_else(|| tr!(app, "manufacture.no_model").to_owned())?;
        let value = |text: &str, key: &str, positive: bool| self.value(app, text, key, positive);
        let (cx, cy) = ((lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0);
        match self.stock_mode {
            STOCK_AROUND => {
                let (side, top, bottom) = (
                    value(&self.side, "manufacture.stock_side", false)?,
                    value(&self.top, "manufacture.stock_top", false)?,
                    value(&self.bottom, "manufacture.stock_bottom", false)?,
                );
                Ok(([lo[0] - side, lo[1] - side, lo[2] - bottom], [hi[0] + side, hi[1] + side, hi[2] + top]))
            }
            STOCK_FIXED => {
                let (w, d, h) = (
                    value(&self.width, "manufacture.stock_width", true)?,
                    value(&self.depth, "manufacture.stock_depth", true)?,
                    value(&self.height, "manufacture.stock_height", true)?,
                );
                let (dx, dy, dz) = (
                    self.signed(app, &self.stock_dx, "manufacture.stock_offset_x")?,
                    self.signed(app, &self.stock_dy, "manufacture.stock_offset_y")?,
                    self.signed(app, &self.stock_dz, "manufacture.stock_offset_z")?,
                );
                let (cx, cy, z) = (cx + dx, cy + dy, lo[2] + dz);
                Ok(([cx - w / 2.0, cy - d / 2.0, z], [cx + w / 2.0, cy + d / 2.0, z + h]))
            }
            STOCK_CYLINDER | STOCK_TUBE => {
                let (d, h) = (value(&self.diameter, "manufacture.stock_diameter", true)?, value(&self.length, "manufacture.stock_length", true)?);
                if self.stock_mode == STOCK_TUBE && value(&self.bore, "manufacture.stock_bore", false)? >= d {
                    return Err(tr!(app, "manufacture.stock_bore_wide").to_owned());
                }
                Ok(([cx - d / 2.0, cy - d / 2.0, lo[2]], [cx + d / 2.0, cy + d / 2.0, lo[2] + h]))
            }
            _ => {
                let (radial, front, back) = (
                    value(&self.radial, "manufacture.stock_cyl_radial", false)?,
                    value(&self.front, "manufacture.stock_front", false)?,
                    value(&self.back, "manufacture.stock_back", false)?,
                );
                // The part's reach from the axis is at most the half diagonal of its box.
                let (dx, dy) = (hi[0] - lo[0], hi[1] - lo[1]);
                let reach = (dx * dx + dy * dy).sqrt() / 2.0 + radial;
                Ok(([cx - reach, cy - reach, lo[2] - back], [cx + reach, cy + reach, hi[2] + front]))
            }
        }
    }

    /// The stock as `machining.setup`'s `stock_spec` takes it.
    fn stock_spec(&self, app: &SolveApp) -> Result<Value, String> {
        let value = |text: &str, key: &str, positive: bool| self.value(app, text, key, positive);
        Ok(match self.stock_mode {
            STOCK_AROUND => {
                json!({"kind": "relative_box", "mode": "sides_and_top_bottom", "side_offset": value(&self.side, "manufacture.stock_side", false)?,
                                   "top_offset": value(&self.top, "manufacture.stock_top", false)?, "bottom_offset": value(&self.bottom, "manufacture.stock_bottom", false)?, "round_up": 0.0})
            }
            STOCK_FIXED => {
                json!({"kind": "box", "width": value(&self.width, "manufacture.stock_width", true)?, "depth": value(&self.depth, "manufacture.stock_depth", true)?,
                                  "height": value(&self.height, "manufacture.stock_height", true)?,
                                  "offset": [self.signed(app, &self.stock_dx, "manufacture.stock_offset_x")?, self.signed(app, &self.stock_dy, "manufacture.stock_offset_y")?,
                                             self.signed(app, &self.stock_dz, "manufacture.stock_offset_z")?]})
            }
            STOCK_CYLINDER => {
                json!({"kind": "cylinder", "diameter": value(&self.diameter, "manufacture.stock_diameter", true)?, "height": value(&self.length, "manufacture.stock_length", true)?})
            }
            STOCK_TUBE => json!({"kind": "tube", "outer_diameter": value(&self.diameter, "manufacture.stock_diameter", true)?,
                                 "inner_diameter": value(&self.bore, "manufacture.stock_bore", false)?, "height": value(&self.length, "manufacture.stock_length", true)?}),
            _ => {
                json!({"kind": "relative_cylinder", "radial_offset": value(&self.radial, "manufacture.stock_cyl_radial", false)?, "front_offset": value(&self.front, "manufacture.stock_front", false)?,
                        "back_offset": value(&self.back, "manufacture.stock_back", false)?, "round_up": 0.0})
            }
        })
    }

    /// The holder the window describes, or `None` for none or values that do not hold yet.
    fn holder(&self, app: &SolveApp) -> Option<solidcraft_machining::workholding::Workholding> {
        serde_json::from_value(self.workholding(app).ok()?).ok()
    }

    /// The holder as `machining.setup`'s `workholding` takes it: `null` for none.
    fn workholding(&self, app: &SolveApp) -> Result<Value, String> {
        if !self.hold {
            return Ok(Value::Null);
        }
        Ok(json!({
            "kind": HOLD_KINDS.get(self.hold_kind).copied().unwrap_or("chuck"),
            "end": HOLD_ENDS.get(self.hold_end).copied().unwrap_or("min"),
            "length": self.value(app, &self.hold_length, "manufacture.hold_length", true)?,
            "diameter": self.value(app, &self.hold_diameter, if self.hold_kind == HOLD_VISE { "manufacture.hold_width" } else { "manufacture.hold_diameter" }, true)?,
            "jaws": if self.hold_kind == HOLD_CHUCK { self.jaws(app)? } else { 0 },
            "jaw_width": if self.hold_kind == HOLD_CHUCK { self.value(app, &self.hold_jaw_width, "manufacture.hold_jaw_width", false)? } else { 0.0 },
            "jaw_height": if self.hold_kind == HOLD_CHUCK { self.value(app, &self.hold_jaw_height, "manufacture.hold_jaw_height", false)? } else { 0.0 },
            "depth": if self.hold_kind == HOLD_VISE { self.value(app, &self.hold_depth, "manufacture.hold_depth", true)? } else { 0.0 },
            "body_length": self.value(app, &self.hold_body, "manufacture.hold_body", false)?,
        }))
    }

    /// Part zero in the model: a point on a box (of the work frame), or the picked point.
    fn origin(&self, app: &SolveApp, inputs: &[SelInput]) -> Result<[f64; 3], String> {
        let axes = self.axes(app, inputs)?;
        let pick = |(lo, hi): Bounds| to_model(axes.as_ref(), [0, 1, 2].map(|i| along(lo[i], hi[i], self.point[i])));
        match self.zero_from {
            FROM_STOCK => self.stock_box(app, axes.as_ref()).map(pick),
            FROM_MODEL => self.bounds_in(axes.as_ref()).map(pick).ok_or_else(|| tr!(app, "manufacture.no_model").to_owned()),
            _ => crate::selection::items(inputs, ZERO_IN)
                .iter()
                .find_map(|sel| match sel {
                    Sel::Vertex { point, .. } => Some([point.x, point.y, point.z]),
                    _ => None,
                })
                .ok_or_else(|| tr!(app, "manufacture.zero_pick_needed").to_owned()),
        }
    }

    /// The stock as the setup keeps it: in the model with the model's axes, else relative to the
    /// zero in the picked frame.
    fn stock(&self, app: &SolveApp, inputs: &[SelInput]) -> Result<Bounds, String> {
        let axes = self.axes(app, inputs)?;
        let (lo, hi) = self.stock_box(app, axes.as_ref())?;
        let Some(a) = axes else { return Ok((lo, hi)) };
        let zero = to_work(&a, self.origin(app, inputs)?);
        Ok(([0, 1, 2].map(|i| lo[i] - zero[i]), [0, 1, 2].map(|i| hi[i] - zero[i])))
    }
}

/// The stock box the open window describes, for the 3D view; `None` while its values are not
/// numbers (the view then shows the stored stock).
pub(crate) fn stock_of_window(app: &SolveApp, c: &Setup, inputs: &[SelInput]) -> Option<Bounds> {
    c.stock(app, inputs).ok()
}

/// The holder the open window describes, for the 3D view; `None` without one or while its values are not numbers.
pub(crate) fn holder_of_window(app: &SolveApp, c: &Setup) -> Option<solidcraft_machining::workholding::Workholding> {
    c.holder(app)
}

/// The picked work frame the open window describes (zero, X, Y, Z axes), for the 3D view; `None`
/// with the model's axes or while the picks give no frame.
pub(crate) fn frame_of_window(app: &SolveApp, c: &Setup, inputs: &[SelInput]) -> Option<[[f64; 3]; 4]> {
    let a = c.axes(app, inputs).ok().flatten()?;
    let o = c.origin(app, inputs).ok()?;
    Some([o, [a.x.x, a.x.y, a.x.z], [a.y.x, a.y.y, a.y.z], [a.z.x, a.z.y, a.z.z]])
}

/// The work zero and the number of its zero point (54 for the first) the open window describes, for the 3D
/// view; `None` while its values do not give a point (the view then shows the stored zero).
pub(crate) fn zero_of_window(app: &SolveApp, c: &Setup, inputs: &[SelInput]) -> Option<([f64; 3], u32)> {
    let offset = 54 + u32::try_from(c.offset).ok()?;
    c.origin(app, inputs).ok().map(|origin| (origin, offset))
}

/// The window for the first setup (or a new one), on the model shown. `Err` says why it cannot
/// open: nothing to make a setup around.
pub fn open(app: &SolveApp) -> Result<(Kind, Vec<SelInput>), String> {
    open_setup(app, None)
}

/// [`open`] on the setup `name` (the first setup without one).
pub fn open_setup(app: &SolveApp, name: Option<&str>) -> Result<(Kind, Vec<SelInput>), String> {
    let bounds = model_bounds(app);
    let existing = match name {
        Some(name) => app.session.doc.machining.setup(name),
        None => app.session.doc.machining.setups.first(),
    };
    if bounds.is_none() && existing.is_none() {
        return Err(tr!(app, "manufacture.no_model").to_owned());
    }
    let machines = app.manufacture.machines.clone();
    let materials = crate::manufacture_materials::listed(app);
    let design = design_material(&app.session, existing.map_or(&[], |s| s.model_bodies.as_slice()), &materials);
    let size = |axis: usize| bounds.map_or(100.0, |(lo, hi)| (hi[axis] - lo[axis]).max(1.0));
    let mut c = Setup {
        tab: MACHINE,
        name: existing.map(|s| s.name.clone()),
        machines,
        machine: 0,
        // What "Setup from model" made: zero at the model's least X and Y, on its top face, and
        // stock one millimetre larger at the sides and top.
        zero_from: FROM_MODEL,
        point: [0, 0, 2],
        offset: 0,
        stock_mode: STOCK_AROUND,
        side: "1 mm".into(),
        top: "1 mm".into(),
        bottom: "0 mm".into(),
        width: mm(size(0) + 2.0),
        depth: mm(size(1) + 2.0),
        height: mm(size(2) + 1.0),
        stock_dx: "0 mm".into(),
        stock_dy: "0 mm".into(),
        stock_dz: "0 mm".into(),
        diameter: mm(((size(0) * size(0) + size(1) * size(1)).sqrt() + 2.0).ceil()),
        bore: "0 mm".into(),
        length: mm(size(2) + 1.0),
        radial: "1 mm".into(),
        front: "1 mm".into(),
        back: "0 mm".into(),
        hold: false,
        hold_kind: 0,
        hold_end: 0,
        hold_length: "20 mm".into(),
        hold_diameter: "100 mm".into(),
        hold_depth: "100 mm".into(),
        hold_jaws: "3".into(),
        hold_pick: 0,
        hold_picked: 0,
        hold_jaw_width: "0 mm".into(),
        hold_jaw_height: "0 mm".into(),
        hold_body: "0 mm".into(),
        program: "1001".into(),
        comment: String::new(),
        bounds,
        orient: 0,
        flip: [false; 3],
        materials,
        material: 0,
        hardness: String::new(),
        design,
        stored_material: false,
        machine_note: 0,
        multiple_offsets: false,
    };
    let mut inputs = vec![
        SelInput::new(POINT_LABEL, PICKS, false),
        SelInput::new("manufacture.orient_z", PLANAR_FACES | EDGES, false),
        SelInput::new("manufacture.orient_x", EDGES, false),
        SelInput::new("manufacture.orient_y", EDGES, false),
    ];
    if let Some(setup) = existing {
        c.offset = usize::from(setup.work_offset.clamp(1, 6) - 1);
        c.point = [axis_index(setup.box_point.x), axis_index(setup.box_point.y), axis_index(setup.box_point.z)];
        c.zero_from = match setup.wcs_origin_mode {
            WcsOriginMode::StockBoxPoint => FROM_STOCK,
            WcsOriginMode::ModelBoxPoint => FROM_MODEL,
            WcsOriginMode::SelectedPoint | WcsOriginMode::ModelOrigin => FROM_PICK,
        };
        c.orient = match setup.wcs_orientation {
            WcsOrientationMode::ZAndX => 1,
            WcsOrientationMode::ZAndY => 2,
            WcsOrientationMode::XAndY => 3,
            _ => 0,
        };
        c.flip = [setup.flip_x, setup.flip_y, setup.flip_z];
        if c.orient != 0 {
            let z = setup.wcs_picks.z.as_ref().and_then(|z| match z {
                CamAxisPick::Face(f) => face_sel(app, &f.body, &f.name, f.at),
                CamAxisPick::Edge(e) => edge_sel(app, &e.body, &e.name, e.at),
            });
            let edge = |e: &Option<solidcraft_engine::doc::machining::CamEdgeRef>| e.as_ref().and_then(|e| edge_sel(app, &e.body, &e.name, e.at));
            for (slot, sel) in [(Z_IN, z), (X_IN, edge(&setup.wcs_picks.x)), (Y_IN, edge(&setup.wcs_picks.y))] {
                inputs[slot].items.extend(sel);
            }
        }
        if c.zero_from == FROM_PICK {
            let o = setup.work_origin;
            inputs[0].items.push(Sel::Vertex { body: String::new(), point: cad_values::Vec3::new(o[0], o[1], o[2]) });
        }
        match &setup.stock_spec {
            CamStock::RelativeBox { side_offset, top_offset, bottom_offset, .. } => {
                (c.side, c.top, c.bottom) = (mm(*side_offset), mm(*top_offset), mm(*bottom_offset));
            }
            CamStock::Box { width, depth, height, offset } => {
                c.stock_mode = STOCK_FIXED;
                (c.width, c.depth, c.height) = (mm(*width), mm(*depth), mm(*height));
                (c.stock_dx, c.stock_dy, c.stock_dz) = (mm(offset[0]), mm(offset[1]), mm(offset[2]));
            }
            CamStock::Cylinder { diameter, height } => {
                c.stock_mode = STOCK_CYLINDER;
                (c.diameter, c.length) = (mm(*diameter), mm(*height));
            }
            CamStock::Tube { outer_diameter, inner_diameter, height } => {
                c.stock_mode = STOCK_TUBE;
                (c.diameter, c.bore, c.length) = (mm(*outer_diameter), mm(*inner_diameter), mm(*height));
            }
            CamStock::RelativeCylinder { radial_offset, front_offset, back_offset, .. } => {
                c.stock_mode = STOCK_ROUND;
                (c.radial, c.front, c.back) = (mm(*radial_offset), mm(*front_offset), mm(*back_offset));
            }
            _ => {}
        }
        if let Some(hold) = &setup.workholding {
            use solidcraft_machining::workholding::{HoldEnd, HoldKind};
            c.hold = true;
            c.hold_kind = match hold.kind {
                HoldKind::Chuck => 0,
                HoldKind::Collet => 1,
                HoldKind::Center => 2,
                HoldKind::Vise => 3,
                HoldKind::Other => 4,
            };
            c.hold_end = usize::from(hold.end == HoldEnd::Max);
            (c.hold_length, c.hold_diameter, c.hold_body) = (mm(hold.length), mm(hold.diameter), mm(hold.body_length));
            if hold.depth > 0.0 {
                c.hold_depth = mm(hold.depth);
            }
            (c.hold_jaw_width, c.hold_jaw_height) = (mm(hold.jaw_width), mm(hold.jaw_height));
            c.hold_jaws = if hold.jaws > 0 { hold.jaws.to_string() } else { String::new() };
        }
        c.program = setup.post_opts.program_name.clone();
        c.comment = setup.post_opts.program_comment.clone();
        if let Some(own) = &setup.material {
            let at = c.materials.iter().position(|m| m == own).unwrap_or_else(|| {
                c.materials.push(own.clone());
                c.stored_material = true;
                c.materials.len() - 1
            });
            c.material = at + 1;
        }
        c.hardness = setup.hardness.map(|h| h.to_string()).unwrap_or_default();
        c.multiple_offsets = setup.post_opts.multiple_wcs_offsets;
        if let Some(id) = &setup.machine {
            let mut at = c.machines.iter().position(|m| m["id"].as_str() == Some(id));
            // The design carries the machine it was worked out with: a list without it must not lose it.
            if let Some(own) = setup.machine_data.as_ref().filter(|m| &m.id == id).and_then(|m| serde_json::to_value(m).ok()) {
                match at {
                    None => {
                        c.machines.push(own);
                        at = Some(c.machines.len() - 1);
                        c.machine_note = 1;
                    }
                    Some(i) if c.machines[i] != own => c.machine_note = 2,
                    Some(_) => {}
                }
            }
            c.machine = at.map_or(0, |i| i + 1);
        }
    }
    Ok((Kind::ManufactureSetup(Box::new(c)), inputs))
}

pub fn command(_: &Setup) -> &'static str {
    "ui.manufacture.setup"
}

pub fn title(_: &Setup) -> &'static str {
    "cmd.ui_manufacture_setup"
}

/// The tab strip, the first thing the window shows. The pick of the work zero follows it when the
/// zero is a picked point.
pub fn tabs(app: &SolveApp, host: &mut impl ToolBody, d: &mut Dialog) -> Vec<Range<usize>> {
    let Kind::ManufactureSetup(c) = &mut d.kind else { return Vec::new() };
    let labels = [
        tr!(app, "manufacture.setup_tab.machine"),
        tr!(app, "manufacture.setup_tab.zero"),
        tr!(app, "manufacture.setup_tab.stock"),
        tr!(app, "manufacture.setup_tab.workholding"),
        tr!(app, "manufacture.setup_tab.program"),
    ];
    host.show([Field::control(
        "manufacture_setup_tabs",
        Control::Tabs { labels: &labels, targets: &TAB_TARGETS, icons: &TAB_ICONS, selected: &mut c.tab },
    )]);
    let mut shown = Vec::new();
    if c.tab == ZERO {
        // The orientation first (what the work axes are), its picks below it, then the zero's point.
        let modes = [
            tr!(app, "manufacture.orient_model"),
            tr!(app, "manufacture.orient_zx"),
            tr!(app, "manufacture.orient_zy"),
            tr!(app, "manufacture.orient_xy"),
        ];
        host.show([Field::choice("manufacture_orient", tr!(app, "manufacture.orient"), &mut c.orient, &modes)]);
        if matches!(c.orient, 1 | 2) {
            shown.push(Z_IN..Z_IN + 1);
        }
        if matches!(c.orient, 1 | 3) {
            shown.push(X_IN..X_IN + 1);
        }
        if matches!(c.orient, 2 | 3) {
            shown.push(Y_IN..Y_IN + 1);
        }
        if c.zero_from == FROM_PICK {
            shown.push(ZERO_IN..ZERO_IN + 1);
        }
    }
    shown
}

/// The rows of the page the strip shows, top to bottom.
pub fn rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Setup, inputs: &[SelInput]) -> bool {
    match c.tab {
        MACHINE => machine_page(app, host, c),
        ZERO => zero_page(app, host, c, inputs),
        STOCK => stock_page(app, host, c, inputs),
        WORKHOLDING => workholding_page(app, host, c),
        _ => host.show([
            Field::text("manufacture_program", tr!(app, "manufacture.program_name"), &mut c.program, "1001")
                .with_help(tr!(app, "manufacture.program_name_help")),
            Field::text("manufacture_program_comment", tr!(app, "manufacture.program_comment"), &mut c.comment, ""),
        ]),
    }
}

fn machine_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Setup) -> bool {
    let none = tr!(app, "manufacture.machine_none").to_owned();
    let mut labels = vec![none];
    labels.extend(c.machines.iter().map(|m| m["name"].as_str().unwrap_or_default().to_owned()));
    let shown: Vec<&str> = labels.iter().map(String::as_str).collect();
    let (chosen, any) = (c.machine, !c.machines.is_empty());
    let info = match chosen.checked_sub(1).and_then(|i| c.machines.get(i)) {
        Some(m) => {
            let text = |key: &str| m[key].as_str().filter(|t| !t.is_empty()).map(str::to_owned);
            let post = text("post").unwrap_or_else(|| tr!(app, "manufacture.machine_no_post").to_owned());
            let rotary: Vec<&str> = m["rotary_axes"].as_array().into_iter().flatten().filter_map(Value::as_str).collect();
            let axes = if rotary.is_empty() { "3".to_owned() } else { format!("3+{} ({})", rotary.len(), rotary.join(", ")) };
            Some((post, axes, text("controller").unwrap_or_default()))
        }
        None => None,
    };
    let mut fields = vec![Field::choice("manufacture_machine", tr!(app, "manufacture.machine"), &mut c.machine, &shown)];
    if !any {
        fields.push(Field::hint("manufacture_no_machines", tr!(app, "manufacture.no_machines")));
        return host.show(fields);
    }
    match c.machine_note {
        1 if chosen > 0 => fields.push(Field::hint("manufacture_machine_note", tr!(app, "manufacture.machine_not_in_library"))),
        2 if chosen > 0 => fields.push(Field::hint("manufacture_machine_note", tr!(app, "manufacture.machine_differs"))),
        _ => {}
    }
    match &info {
        Some((post, axes, controller)) => {
            fields.push(Field::value("manufacture_machine_post", tr!(app, "manufacture.post_label"), post));
            fields.push(Field::value("manufacture_machine_axes", tr!(app, "manufacture.axes"), axes));
            if !controller.is_empty() {
                fields.push(Field::value("manufacture_machine_controller", tr!(app, "manufacture.controller"), controller));
            }
            fields.push(Field::hint("manufacture_machine_hint", tr!(app, "manufacture.machine_hint")));
        }
        None => fields.push(Field::hint("manufacture_machine_hint", tr!(app, "manufacture.machine_hint"))),
    }
    host.show(fields)
}

fn zero_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Setup, inputs: &[SelInput]) -> bool {
    let modes = [tr!(app, "manufacture.zero_stock"), tr!(app, "manufacture.zero_model"), tr!(app, "manufacture.zero_pick")];
    let places = [tr!(app, "manufacture.box_min"), tr!(app, "manufacture.box_center"), tr!(app, "manufacture.box_max")];
    let offset_names: Vec<String> = (1..=6).map(|n| tr!(app, "manufacture.zero_n", n = &n.to_string()).to_string()).collect();
    let offsets: Vec<&str> = offset_names.iter().map(String::as_str).collect();
    let origin = c
        .origin(app, inputs)
        .ok()
        .map(|o| format!("X {}  Y {}  Z {}", mm(o[0]).trim_end_matches(" mm"), mm(o[1]).trim_end_matches(" mm"), mm(o[2]).trim_end_matches(" mm")));
    let from_pick = c.zero_from == FROM_PICK;
    let axes = c.axes(app, inputs);
    let orient = c.orient;
    let [px, py, pz] = &mut c.point;
    let mut fields = vec![Field::choice("manufacture_zero_from", tr!(app, "manufacture.zero_from"), &mut c.zero_from, &modes)];
    if from_pick {
        fields.push(Field::hint("manufacture_zero_pick_hint", tr!(app, "manufacture.zero_pick_hint")));
    } else {
        fields.push(Field::choice("manufacture_zero_x", tr!(app, "manufacture.zero_x"), px, &places));
        fields.push(Field::choice("manufacture_zero_y", tr!(app, "manufacture.zero_y"), py, &places));
        fields.push(Field::choice("manufacture_zero_z", tr!(app, "manufacture.zero_z"), pz, &places));
    }
    fields.push(Field::choice("manufacture_work_offset", tr!(app, "manufacture.work_offset"), &mut c.offset, &offsets));
    let [fx, fy, fz] = &mut c.flip;
    if matches!(orient, 1 | 2) {
        fields.insert(1, Field::toggle("manufacture_flip_z", tr!(app, "manufacture.flip_z"), fz));
    }
    if matches!(orient, 1 | 3) {
        fields.insert(1, Field::toggle("manufacture_flip_x", tr!(app, "manufacture.flip_x"), fx));
    }
    if matches!(orient, 2 | 3) {
        fields.insert(1, Field::toggle("manufacture_flip_y", tr!(app, "manufacture.flip_y"), fy));
    }
    let axes_text = match &axes {
        Ok(Some(a)) => {
            let v = |v: cad_values::Vec3| format!("({:.3}, {:.3}, {:.3})", v.x, v.y, v.z);
            Some(format!("X {}  Y {}  Z {}", v(a.x), v(a.y), v(a.z)))
        }
        Ok(None) => None,
        Err(message) => Some(message.clone()),
    };
    fields.push(Field::value("manufacture_tool_axis", tr!(app, "manufacture.tool_axis"), axes_text.as_deref().unwrap_or("+Z")));
    if let Some(origin) = &origin {
        fields.push(Field::value("manufacture_zero_at", tr!(app, "manufacture.zero"), origin));
    }
    host.show(fields)
}

fn stock_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Setup, inputs: &[SelInput]) -> bool {
    let modes = [
        tr!(app, "manufacture.stock_around"),
        tr!(app, "manufacture.stock_fixed"),
        tr!(app, "manufacture.stock_cylinder"),
        tr!(app, "manufacture.stock_tube"),
        tr!(app, "manufacture.stock_round"),
    ];
    let size = c.axes(app, inputs).and_then(|a| c.stock_box(app, a.as_ref())).ok().map(|(lo, hi)| {
        format!(
            "{} × {} × {} mm",
            mm(hi[0] - lo[0]).trim_end_matches(" mm"),
            mm(hi[1] - lo[1]).trim_end_matches(" mm"),
            mm(hi[2] - lo[2]).trim_end_matches(" mm")
        )
    });
    let mode = c.stock_mode;
    let mut fields = vec![Field::choice("manufacture_stock_mode", tr!(app, "manufacture.stock_mode"), &mut c.stock_mode, &modes)];
    match mode {
        STOCK_AROUND => {
            fields.push(Field::expr("manufacture_stock_side", tr!(app, "manufacture.stock_side"), &mut c.side, ""));
            fields.push(Field::expr("manufacture_stock_top", tr!(app, "manufacture.stock_top"), &mut c.top, ""));
            fields.push(Field::expr("manufacture_stock_bottom", tr!(app, "manufacture.stock_bottom"), &mut c.bottom, ""));
        }
        STOCK_FIXED => {
            fields.push(Field::expr("manufacture_stock_width", tr!(app, "manufacture.stock_width"), &mut c.width, ""));
            fields.push(Field::expr("manufacture_stock_depth", tr!(app, "manufacture.stock_depth"), &mut c.depth, ""));
            fields.push(Field::expr("manufacture_stock_height", tr!(app, "manufacture.stock_height"), &mut c.height, ""));
            fields.push(Field::expr("manufacture_stock_offset_x", tr!(app, "manufacture.stock_offset_x"), &mut c.stock_dx, ""));
            fields.push(Field::expr("manufacture_stock_offset_y", tr!(app, "manufacture.stock_offset_y"), &mut c.stock_dy, ""));
            fields.push(Field::expr("manufacture_stock_offset_z", tr!(app, "manufacture.stock_offset_z"), &mut c.stock_dz, ""));
            fields.push(Field::hint("manufacture_stock_fixed_hint", tr!(app, "manufacture.stock_fixed_hint")));
        }
        STOCK_CYLINDER | STOCK_TUBE => {
            fields.push(Field::expr("manufacture_stock_diameter", tr!(app, "manufacture.stock_diameter"), &mut c.diameter, ""));
            if mode == STOCK_TUBE {
                fields.push(Field::expr("manufacture_stock_bore", tr!(app, "manufacture.stock_bore"), &mut c.bore, ""));
            }
            fields.push(Field::expr("manufacture_stock_length", tr!(app, "manufacture.stock_length"), &mut c.length, ""));
            fields.push(Field::hint("manufacture_stock_axis_hint", tr!(app, "manufacture.stock_axis_hint")));
        }
        _ => {
            fields.push(Field::expr("manufacture_stock_cyl_radial", tr!(app, "manufacture.stock_cyl_radial"), &mut c.radial, ""));
            fields.push(Field::expr("manufacture_stock_front", tr!(app, "manufacture.stock_front"), &mut c.front, ""));
            fields.push(Field::expr("manufacture_stock_back", tr!(app, "manufacture.stock_back"), &mut c.back, ""));
            fields.push(Field::hint("manufacture_stock_axis_hint", tr!(app, "manufacture.stock_axis_hint")));
        }
    }
    if let Some(size) = &size {
        fields.push(Field::value("manufacture_stock_size", tr!(app, "manufacture.stock_size"), size));
    }
    let changed = host.show(fields);
    material_rows(app, host, c) || changed
}

/// The holder of the stock: what takes hold, at which end, how far and how big. The same description
/// serves a chuck on a lathe and a vise on a mill; the 3D view draws what it locks.
fn workholding_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Setup) -> bool {
    let kinds = [
        tr!(app, "manufacture.hold_chuck"),
        tr!(app, "manufacture.hold_collet"),
        tr!(app, "manufacture.hold_center"),
        tr!(app, "manufacture.hold_vise"),
        tr!(app, "manufacture.hold_other"),
    ];
    let ends = [tr!(app, "manufacture.hold_end_min"), tr!(app, "manufacture.hold_end_max")];
    // A holder picked from the library is copied into the fields first; the setup keeps the copy.
    if c.hold && c.hold_pick != c.hold_picked {
        c.hold_picked = c.hold_pick;
        if let Some(entry) = c.hold_pick.checked_sub(1).and_then(|i| app.manufacture.holders.get(i)) {
            let hold = entry["hold"].clone();
            c.take_holder(&hold);
        }
    }
    let on = c.hold;
    let vise = c.hold_kind == HOLD_VISE;
    let chuck = c.hold_kind == HOLD_CHUCK;
    let mut fields = vec![Field::toggle("manufacture_hold_on", tr!(app, "manufacture.hold_on"), &mut c.hold)];
    let library: Vec<String> = app.manufacture.holders.iter().filter_map(|h| h["name"].as_str().map(str::to_owned)).collect();
    let mut library_names = vec![tr!(app, "manufacture.hold_library_none")];
    library_names.extend(library.iter().map(String::as_str));
    if on {
        if !library.is_empty() {
            fields.push(Field::choice("manufacture_hold_library", tr!(app, "manufacture.hold_library"), &mut c.hold_pick, &library_names));
        }
        fields.push(Field::choice("manufacture_hold_kind", tr!(app, "manufacture.hold_kind"), &mut c.hold_kind, &kinds));
        fields.push(Field::choice("manufacture_hold_end", tr!(app, "manufacture.hold_end"), &mut c.hold_end, &ends));
        fields.push(
            Field::expr("manufacture_hold_length", tr!(app, "manufacture.hold_length"), &mut c.hold_length, "")
                .with_help(tr!(app, "manufacture.hold_length_help")),
        );
        // A vise is rectangular: its footprint is a width across the jaws and a depth, not a diameter.
        if vise {
            fields.push(
                Field::expr("manufacture_hold_width", tr!(app, "manufacture.hold_width"), &mut c.hold_diameter, "")
                    .with_help(tr!(app, "manufacture.hold_width_help")),
            );
            fields.push(Field::expr("manufacture_hold_depth", tr!(app, "manufacture.hold_depth"), &mut c.hold_depth, ""));
        } else {
            fields.push(
                Field::expr("manufacture_hold_diameter", tr!(app, "manufacture.hold_diameter"), &mut c.hold_diameter, "")
                    .with_help(tr!(app, "manufacture.hold_diameter_help")),
            );
        }
        if chuck {
            fields.push(
                Field::expr("manufacture_hold_jaws", tr!(app, "manufacture.hold_jaws"), &mut c.hold_jaws, "")
                    .with_help(tr!(app, "manufacture.hold_jaws_help")),
            );
            fields.push(
                Field::expr("manufacture_hold_jaw_width", tr!(app, "manufacture.hold_jaw_width"), &mut c.hold_jaw_width, "")
                    .with_help(tr!(app, "manufacture.hold_jaw_size_help")),
            );
            fields.push(Field::expr("manufacture_hold_jaw_height", tr!(app, "manufacture.hold_jaw_height"), &mut c.hold_jaw_height, ""));
        }
        fields.push(
            Field::expr("manufacture_hold_body", tr!(app, "manufacture.hold_body"), &mut c.hold_body, "")
                .with_help(tr!(app, "manufacture.hold_body_help")),
        );
    }
    fields.push(Field::hint("manufacture_hold_hint", tr!(app, "manufacture.hold_hint")));
    host.show(fields)
}

/// What the workpiece is made of and how hard it is. The design's material is the first choice;
/// any other can be chosen here without changing the design.
fn material_rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Setup) -> bool {
    let names = c.design.names.join(", ");
    let from_design = match &c.design.known {
        Some(m) => tr!(app, "manufacture.material_design_is", name = &m.name).to_owned(),
        None => tr!(app, "manufacture.material_design").to_owned(),
    };
    let names_listed: Vec<String> = c
        .materials
        .iter()
        .enumerate()
        .map(|(i, m)| {
            // The setup's own copy, where the library has another version of it or none.
            let stored = i + 1 == c.materials.len() && c.stored_material;
            if stored { tr!(app, "manufacture.material_stored", name = &m.name).to_owned() } else { m.name.clone() }
        })
        .collect();
    let mut labels = vec![from_design.as_str()];
    labels.extend(names_listed.iter().map(String::as_str));
    let before = c.material;
    let mut changed = host.show([Field::choice("manufacture_material", tr!(app, "manufacture.material"), &mut c.material, &labels)]);
    if c.material != before {
        // A measured hardness belongs to the material it was measured on.
        c.hardness.clear();
    }
    // The design's own copy next to a library entry of the same id: the library differs.
    if c.stored_material
        && c.material == c.materials.len()
        && c.materials.len() > 1
        && c.materials[..c.materials.len() - 1].iter().any(|m| m.id == c.materials[c.materials.len() - 1].id)
    {
        changed |= host.show([Field::hint("manufacture_material_differs", tr!(app, "manufacture.material_differs"))]);
    }
    let Some(material) = c.workpiece().cloned() else {
        let why = match c.design.names.len() {
            0 => tr!(app, "manufacture.material_unset").to_owned(),
            1 => tr!(app, "manufacture.material_unknown", name = &names).to_owned(),
            _ => tr!(app, "manufacture.material_mixed", name = &names).to_owned(),
        };
        return host.show([Field::hint("manufacture_material_hint", &why)]) || changed;
    };
    let usual = material.hardness.map(|h| h.to_string()).unwrap_or_default();
    changed |= host.show([Field::text("manufacture_hardness", tr!(app, "manufacture.hardness"), &mut c.hardness, &usual)
        .with_help(tr!(app, "manufacture.hardness_help"))]);
    let hardness = if c.hardness.trim().is_empty() { material.hardness } else { crate::dialogs_manufacture::number(&c.hardness) };
    if let Some((factor, inside)) = hardness.and_then(|h| material.speed_factor(h)) {
        let factor = format!("{:.0} %", factor * 100.0);
        host.show([Field::value("manufacture_hardness_factor", tr!(app, "manufacture.hardness_factor"), &factor)]);
        if !inside {
            host.show([Field::warning("manufacture_hardness_outside", tr!(app, "manufacture.hardness_outside"))]);
        }
    }
    changed
}

/// The command OK runs: `machining.setup` with every value of the window.
pub fn commands(app: &SolveApp, c: &Setup, inputs: &[SelInput]) -> Result<Vec<(String, Value)>, String> {
    let origin = c.origin(app, inputs)?;
    let axes = c.axes(app, inputs)?;
    let (lo, hi) = c.stock(app, inputs)?;
    let stock_spec = c.stock_spec(app)?;
    let workholding = c.workholding(app)?;
    let mode = ["stock_box_point", "model_box_point", "selected_point"].get(c.zero_from).copied().unwrap_or("selected_point");
    let machine = c.machine.checked_sub(1).and_then(|i| c.machines.get(i)).and_then(|m| m["id"].as_str());
    let program = c.program.trim();
    let hardness = match c.hardness.trim() {
        "" => None,
        // Without a material the row is not shown.
        _ if c.workpiece().is_none() => None,
        text => Some(
            crate::dialogs_manufacture::number(text)
                .filter(|h| (10.0..=1000.0).contains(h))
                .ok_or_else(|| tr!(app, "manufacture.needs_number", what = tr!(app, "manufacture.hardness")).to_owned())?,
        ),
    };
    let mut params = json!({
        "work_offset": c.offset + 1, "work_origin": origin, "orientation": orientation_json(c, inputs),
        "stock": {"min": lo, "max": hi}, "stock_spec": stock_spec, "workholding": workholding,
        "wcs_origin_mode": mode,
        "box_point": {"x": axis_ref(c.point[0]), "y": axis_ref(c.point[1]), "z": axis_ref(c.point[2])},
        "machine": machine,
        "material": c.material.checked_sub(1).and_then(|i| c.materials.get(i)), "hardness": hardness,
        "post_opts": {"program_name": if program.is_empty() { "1001" } else { program }, "program_comment": c.comment.trim(),
                      "wcs_offset": c.offset + 1, "multiple_wcs_offsets": c.multiple_offsets},
    });
    if axes.is_none() {
        params["tool_axis"] = json!([0, 0, 1]);
    }
    if let Some(name) = &c.name {
        params["name"] = json!(name);
    }
    Ok(vec![("machining.setup".to_owned(), params)])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario::Harness;

    fn setup_window(kind: Kind) -> Box<Setup> {
        let Kind::ManufactureSetup(c) = kind else { panic!("not the setup window") };
        c
    }

    /// OK with the defaults makes what "Setup from model" made; reopened, the window shows the
    /// stored values and its OK replaces the setup, keeping what it holds.
    #[test]
    fn manufacture_setup_window_makes_and_edits_a_setup() {
        let mut h = Harness::new();
        assert!(open(&h.app).is_err(), "no model, no setup");
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        let (kind, inputs) = open(&h.app).unwrap();
        let c = setup_window(kind);
        assert!(c.name.is_none() && c.machine == 0 && c.program == "1001");
        for (id, params) in commands(&h.app, &c, &inputs).unwrap() {
            h.app.run(&id, params).unwrap();
        }
        let setup = h.app.session.doc.machining.setups[0].clone();
        assert_eq!(setup.work_origin, [0.0, 0.0, 10.0]);
        assert_eq!(setup.wcs.origin, [0.0, 0.0, 10.0]);
        let stock = setup.stock.unwrap();
        assert_eq!((stock.min, stock.max), ([-1.0, -1.0, 0.0], [41.0, 31.0, 11.0]));
        assert_eq!((setup.work_offset, setup.post_opts.program_name.as_str(), setup.machine.as_deref()), (1, "1001", None));
        h.app.run("machining.tool.define", json!({"number": 1, "diameter": 6, "flute_length": 20})).unwrap();
        h.app
            .run(
                "machining.op.contour",
                json!({"setup": setup.name, "name": "Outside", "tool": 1, "outer": [[0,0],[40,0],[40,30],[0,30]], "bottom": -6}),
            )
            .unwrap();

        // Reopened, it shows what is stored; the centre of the stock top, G55 and a program name.
        let (kind, inputs) = open(&h.app).unwrap();
        let mut again = setup_window(kind);
        assert_eq!((again.name.as_deref(), again.zero_from, again.point, again.offset), (Some(setup.name.as_str()), FROM_MODEL, [0, 0, 2], 0));
        again.zero_from = FROM_STOCK;
        again.point = [1, 1, 2];
        again.offset = 1;
        again.program = "2002".into();
        again.comment = "plate".into();
        again.stock_mode = 1;
        again.width = "50 mm".into();
        again.depth = "40 mm".into();
        again.height = "12 mm".into();
        for (id, params) in commands(&h.app, &again, &inputs).unwrap() {
            h.app.run(&id, params).unwrap();
        }
        assert_eq!(h.app.session.doc.machining.setups.len(), 1);
        let setup = &h.app.session.doc.machining.setups[0];
        assert_eq!(setup.operations.len(), 1, "the operations stay");
        let stock = setup.stock.unwrap();
        assert_eq!((stock.min, stock.max), ([-5.0, -5.0, 0.0], [45.0, 35.0, 12.0]));
        assert_eq!(setup.work_origin, [20.0, 15.0, 12.0]);
        assert_eq!((setup.work_offset, setup.post_opts.program_name.as_str(), setup.post_opts.program_comment.as_str()), (2, "2002", "plate"));
        // Posting writes the program name and comment into the header, and G55.
        let posted = h
            .app
            .run("machining.post", json!({"setup": setup.name, "posts_dir": concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/machining/posts")}))
            .unwrap();
        let code = posted["code"].as_str().unwrap();
        assert!(code.contains("(2002)") && code.contains("(plate)") && code.contains("G55"), "{code}");

        // A picked point needs a pick; with one, it is the zero.
        let (kind, mut inputs) = open(&h.app).unwrap();
        let mut picked = setup_window(kind);
        assert_eq!(picked.zero_from, FROM_STOCK);
        picked.zero_from = FROM_PICK;
        inputs[0].items.clear();
        assert!(commands(&h.app, &picked, &inputs).is_err());
        inputs[0].items.push(Sel::Vertex { body: String::new(), point: cad_values::Vec3::new(40.0, 30.0, 10.0) });
        for (id, params) in commands(&h.app, &picked, &inputs).unwrap() {
            h.app.run(&id, params).unwrap();
        }
        assert_eq!(h.app.session.doc.machining.setups[0].work_origin, [40.0, 30.0, 10.0]);
    }

    /// The design's material is the first choice; another one can always be chosen, with a measured
    /// hardness, and the design keeps its own.
    #[test]
    fn manufacture_setup_window_overrides_the_designs_material() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10,"body_name":"Part"})).unwrap();
        h.app.session.doc_mut().materials.insert("Part".into(), "Aluminum".into());
        let ok = |h: &mut Harness, c: &Setup, inputs: &[SelInput]| {
            for (id, params) in commands(&h.app, c, inputs).unwrap() {
                h.app.run(&id, params).unwrap();
            }
        };
        let (kind, inputs) = open(&h.app).unwrap();
        let mut c = setup_window(kind);
        assert_eq!((c.material, c.workpiece().map(|m| m.id.as_str())), (0, Some("aluminium")));
        ok(&mut h, &c, &inputs);
        assert_eq!(h.app.session.doc.machining.setups[0].material, None, "follows the design");
        c = setup_window(open(&h.app).unwrap().0);
        c.material = c.materials.iter().position(|m| m.id == "42crmo4").unwrap() + 1;
        c.hardness = "260".into();
        ok(&mut h, &c, &inputs);
        let setup = &h.app.session.doc.machining.setups[0];
        assert_eq!((setup.material.as_ref().map(|m| m.id.as_str()), setup.hardness), (Some("42crmo4"), Some(260.0)));
        assert!(!setup_window(open(&h.app).unwrap().0).stored_material, "the library has it");
        h.app.manufacture.materials = Some(Vec::new());
        let without = setup_window(open(&h.app).unwrap().0);
        assert_eq!((without.stored_material, without.workpiece().map(|m| m.id.as_str())), (true, Some("42crmo4")), "the design has its own copy");
        h.app.manufacture.materials = None;
        assert_eq!(h.app.session.doc.materials["Part"], "Aluminum", "the design keeps its material");
        let mut again = setup_window(open(&h.app).unwrap().0);
        assert_eq!((again.workpiece().map(|m| m.id.as_str()), again.hardness.as_str()), (Some("42crmo4"), "260"));
        again.hardness = "weich".into();
        assert!(commands(&h.app, &again, &inputs).is_err());
        // Back to the design's.
        (again.material, again.hardness) = (0, String::new());
        ok(&mut h, &again, &inputs);
        let setup = &h.app.session.doc.machining.setups[0];
        assert_eq!((setup.material.as_ref(), setup.hardness), (None, None));
    }

    /// The 3D view's stock is the setup's stored box (bounding box plus offsets, what the planner
    /// reads), follows the open window live, and is a glass block that is not picked.
    #[test]
    fn manufacture_stock_is_shown_as_glass_and_follows_the_window() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        assert!(crate::manufacture::stock_preview(&h.app).is_none(), "not in the workspace");
        crate::manufacture::enter(&mut h.app, true).unwrap();
        assert!(crate::manufacture::stock_preview(&h.app).is_none(), "no setup yet");
        let (kind, inputs) = open(&h.app).unwrap();
        let mut c = setup_window(kind);
        for (id, params) in commands(&h.app, &c, &inputs).unwrap() {
            h.app.run(&id, params).unwrap();
        }
        assert_eq!(crate::manufacture::stock_preview(&h.app), Some(([-1.0, -1.0, 0.0], [41.0, 31.0, 11.0])));
        let mut sc = crate::gpu::GpuScene::default();
        crate::manufacture::draw_stock(&mut sc, &h.app);
        assert_eq!(sc.guide_trans.len(), 36 * crate::gpu::TRI_SIZE, "six faces of two triangles");
        assert_eq!(sc.guide_lines.len(), 12 * crate::gpu::LINE_SIZE, "twelve edges");
        assert!(sc.tris.is_empty() && sc.trans.is_empty(), "no opaque or pickable geometry");
        // A highlight kept from outside the workspace does not bring its colours along: the glass
        // stays glass (it once came out in the X axis's opaque red).
        let glass = |h: &Harness| {
            let sc = crate::viewport::build_highlight(&h.app);
            let at = sc.guide_trans.len() - crate::gpu::TRI_SIZE + 24;
            let index = u32::from_le_bytes(sc.guide_trans[at..at + 4].try_into().unwrap());
            sc.palette.entries()[index as usize]
        };
        let fresh = glass(&h);
        assert!(fresh[3] < 100, "{fresh:?}");
        crate::manufacture::enter(&mut h.app, false).unwrap();
        let _ = crate::viewport::build_highlight(&h.app);
        crate::manufacture::enter(&mut h.app, true).unwrap();
        assert_eq!(glass(&h), fresh);
        // The open window changes the shown box before OK.
        let (kind, inputs) = open(&h.app).unwrap();
        c = setup_window(kind);
        c.side = "4 mm".into();
        h.app.dialog = Some(crate::dialogs::Dialog::new(Kind::ManufactureSetup(c), inputs));
        assert_eq!(crate::manufacture::stock_preview(&h.app), Some(([-4.0, -4.0, 0.0], [44.0, 34.0, 11.0])));
    }

    /// The program zero is a triad in the guide layer with its work offset, shown only in the
    /// workspace, and the open window moves it live.
    #[test]
    fn manufacture_zero_is_shown_as_a_triad_and_follows_the_window() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        assert!(crate::manufacture::zero_preview(&h.app).is_none(), "not in the workspace");
        crate::manufacture::enter(&mut h.app, true).unwrap();
        assert!(crate::manufacture::zero_preview(&h.app).is_none(), "no setup yet");
        let (kind, inputs) = open(&h.app).unwrap();
        let mut c = setup_window(kind);
        for (id, params) in commands(&h.app, &c, &inputs).unwrap() {
            h.app.run(&id, params).unwrap();
        }
        assert_eq!(crate::manufacture::zero_preview(&h.app), Some(([0.0, 0.0, 10.0], 54)));
        let mut sc = crate::gpu::GpuScene::default();
        crate::manufacture::draw_zero(&mut sc, &h.app);
        assert_eq!(sc.guide_lines.len(), 3 * crate::gpu::LINE_SIZE, "three axes");
        let (kind, inputs) = open(&h.app).unwrap();
        c = setup_window(kind);
        c.zero_from = FROM_MODEL;
        c.point = [2, 2, 0];
        c.offset = 1;
        h.app.dialog = Some(crate::dialogs::Dialog::new(Kind::ManufactureSetup(c), inputs));
        assert_eq!(crate::manufacture::zero_preview(&h.app), Some(([40.0, 30.0, 0.0], 55)));
    }

    /// Z is the +X side face's normal and X the edge along the part's height: the window shows the
    /// oriented stock and triad live, OK stores the frame and the picks, and the window reopens on them.
    #[test]
    fn manufacture_setup_window_orients_the_work_frame_by_picks() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10,"body_name":"Block"})).unwrap();
        crate::manufacture::enter(&mut h.app, true).unwrap();
        let (kind, mut inputs) = open(&h.app).unwrap();
        let mut c = setup_window(kind);
        (c.orient, c.side, c.top, c.bottom) = (1, "0 mm".into(), "0 mm".into(), "0 mm".into());
        assert!(commands(&h.app, &c, &inputs).is_err(), "the picks are missing");
        inputs[Z_IN].items.push(Sel::Face { body: "Block".into(), index: 0, point: cad_values::Vec3::new(40.0, 15.0, 5.0) });
        inputs[X_IN].items.push(Sel::Edge { body: "Block".into(), index: 0, point: cad_values::Vec3::new(40.0, 0.0, 5.0) });
        h.app.dialog = Some(crate::dialogs::Dialog::new(Kind::ManufactureSetup(Box::new((*c).clone())), inputs.clone()));
        let frame = crate::manufacture::frame_preview(&h.app).expect("the picks give a frame");
        assert_eq!(frame[3], [1.0, 0.0, 0.0]);
        assert_eq!(frame[0], [40.0, 30.0, 0.0], "zero on the side face, at the work-frame minimum corner (work Y is model -Y): {frame:?}");
        let (lo, hi) = crate::manufacture::stock_preview(&h.app).unwrap();
        let dims = [0, 1, 2].map(|i| hi[i] - lo[i]);
        assert!((dims[0] - 10.0).abs() < 1e-9 && (dims[1] - 30.0).abs() < 1e-9 && (dims[2] - 40.0).abs() < 1e-9, "{dims:?}");
        assert!(hi[2].abs() < 1e-9, "the stock's top is the zero");
        let mut sc = crate::gpu::GpuScene::default();
        crate::manufacture::draw_stock(&mut sc, &h.app);
        assert_eq!(sc.guide_trans.len(), 36 * crate::gpu::TRI_SIZE);
        crate::manufacture::draw_zero(&mut sc, &h.app);
        // OK stores it.
        for (id, params) in commands(&h.app, &c, &inputs).unwrap() {
            h.app.run(&id, params).unwrap();
        }
        let setup = h.app.session.doc.machining.setups[0].clone();
        assert_eq!((setup.wcs_orientation, setup.tool_axis), (WcsOrientationMode::ZAndX, [1.0, 0.0, 0.0]));
        assert!(setup.wcs_picks.z.is_some() && setup.wcs_picks.x.is_some());
        h.app.dialog = None;
        assert_eq!(crate::manufacture::frame_preview(&h.app).map(|f| f[3]), Some([1.0, 0.0, 0.0]));
        // Reopened it shows the picks.
        let (kind, inputs) = open(&h.app).unwrap();
        let again = setup_window(kind);
        assert_eq!(again.orient, 1);
        assert_eq!((inputs[Z_IN].items.len(), inputs[X_IN].items.len(), inputs[Y_IN].items.len()), (1, 1, 0));
    }

    /// Runs the window's commands and returns the setup they made or changed.
    fn store(h: &mut Harness, c: &Setup, inputs: &[SelInput]) -> solidcraft_engine::doc::machining::CamSetup {
        for (id, params) in commands(&h.app, c, inputs).unwrap() {
            h.app.run(&id, params).unwrap();
        }
        h.app.session.doc.machining.setups[0].clone()
    }

    /// A cylinder, a tube and a cylinder around the model: the setup keeps the kind and the sizes the
    /// expressions give, the box is the square about the axis through the middle of the model's box
    /// (the 40 × 30 × 10 block's middle is x 20, y 15), and a reopened window shows them.
    #[test]
    fn manufacture_setup_window_makes_round_stock() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        let (kind, inputs) = open(&h.app).unwrap();
        let mut c = setup_window(kind);
        // The default diameter holds the part's diagonal (50) plus 2 mm, the length its height plus 1.
        assert_eq!((c.diameter.as_str(), c.length.as_str()), ("52 mm", "11 mm"));
        c.stock_mode = STOCK_CYLINDER;
        c.diameter = "30 mm + 6 mm".into();
        c.length = "55".into();
        let setup = store(&mut h, &c, &inputs);
        assert_eq!(setup.stock_spec, CamStock::Cylinder { diameter: 36.0, height: 55.0 });
        let stock = setup.stock.unwrap();
        assert_eq!((stock.min, stock.max), ([2.0, -3.0, 0.0], [38.0, 33.0, 55.0]));
        let reopened = setup_window(open(&h.app).unwrap().0);
        assert_eq!((reopened.stock_mode, reopened.diameter.as_str(), reopened.length.as_str()), (STOCK_CYLINDER, "36 mm", "55 mm"));

        // A tube needs a bore smaller than its outer diameter.
        let mut tube = reopened;
        tube.stock_mode = STOCK_TUBE;
        tube.bore = "36 mm".into();
        assert!(commands(&h.app, &tube, &inputs).is_err());
        tube.bore = "12 mm".into();
        let setup = store(&mut h, &tube, &inputs);
        assert_eq!(setup.stock_spec, CamStock::Tube { outer_diameter: 36.0, inner_diameter: 12.0, height: 55.0 });
        let reopened = setup_window(open(&h.app).unwrap().0);
        assert_eq!((reopened.stock_mode, reopened.bore.as_str()), (STOCK_TUBE, "12 mm"));

        // Around the model: the half diagonal of the box is 25, plus 2 mm: reach 27 about (20, 15).
        let mut round = reopened;
        round.stock_mode = STOCK_ROUND;
        (round.radial, round.front, round.back) = ("2 mm".into(), "1 mm".into(), "3 mm".into());
        let setup = store(&mut h, &round, &inputs);
        assert_eq!(setup.stock_spec, CamStock::RelativeCylinder { radial_offset: 2.0, front_offset: 1.0, back_offset: 3.0, round_up: 0.0 });
        let stock = setup.stock.unwrap();
        assert_eq!((stock.min, stock.max), ([-7.0, -12.0, -3.0], [47.0, 42.0, 11.0]));
        // Hostile values are refused with the field named.
        for bad in ["0", "-4 mm", "abc", ""] {
            let mut c = setup_window(open(&h.app).unwrap().0);
            c.stock_mode = STOCK_CYLINDER;
            c.diameter = bad.into();
            assert!(commands(&h.app, &c, &inputs).is_err(), "{bad:?}");
        }
    }

    /// The holder goes into the setup with its kind, end and sizes, a reopened window shows it, switching it
    /// off clears it, and zero or unreadable sizes are refused.
    #[test]
    fn manufacture_setup_window_sets_the_workholding() {
        use solidcraft_machining::workholding::{HoldEnd, HoldKind, Workholding};
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        let (kind, inputs) = open(&h.app).unwrap();
        let mut c = setup_window(kind);
        assert!(!c.hold, "no holder until asked for");
        assert!(store(&mut h, &c, &inputs).workholding.is_none());
        // Reopened on the setup it made, so that OK changes it and makes no second one.
        c = setup_window(open(&h.app).unwrap().0);
        c.hold = true;
        (c.hold_kind, c.hold_end) = (1, 1);
        (c.hold_length, c.hold_diameter, c.hold_body) = ("10 mm + 5 mm".into(), "60 mm".into(), "0 mm".into());
        let setup = store(&mut h, &c, &inputs);
        assert_eq!(
            setup.workholding,
            Some(Workholding {
                kind: HoldKind::Collet,
                end: HoldEnd::Max,
                length: 15.0,
                diameter: 60.0,
                depth: 0.0,
                jaws: 0,
                jaw_width: 0.0,
                jaw_height: 0.0,
                body_length: 0.0
            })
        );
        let reopened = setup_window(open(&h.app).unwrap().0);
        assert_eq!((reopened.hold, reopened.hold_kind, reopened.hold_end), (true, 1, 1));
        assert_eq!((reopened.hold_length.as_str(), reopened.hold_diameter.as_str(), reopened.hold_body.as_str()), ("15 mm", "60 mm", "0 mm"));
        for (length, diameter, body) in [("0 mm", "60 mm", "0 mm"), ("15 mm", "x", "0 mm"), ("15 mm", "60 mm", "-1 mm")] {
            let mut bad = reopened.clone();
            (bad.hold_length, bad.hold_diameter, bad.hold_body) = (length.into(), diameter.into(), body.into());
            assert!(commands(&h.app, &bad, &inputs).is_err(), "{length} {diameter} {body}");
        }
        let mut off = reopened;
        off.hold = false;
        assert!(store(&mut h, &off, &inputs).workholding.is_none(), "switched off");
    }
}
