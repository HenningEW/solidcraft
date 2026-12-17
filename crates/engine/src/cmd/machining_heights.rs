//! The heights of an operation: each is a distance above something (the work zero, the stock, the
//! part, the picked geometry, a picked point, another height), worked out anew from the model
//! whenever the operation is planned.

use cad_values::{Vec2, Vec3};
use serde_json::Value;
use solidcraft_doc::Expr;
use solidcraft_doc::machining::{
    CamCut, CamEdgeRef, CamFaceRef, CamGeometry, CamHeightFrom, CamHeightPick, CamHeightsFrom, CamSetup, default_cut,
};
use solidcraft_geom::prelude::*;
use solidcraft_machining::Heights;

use super::machining::{WorkFrame, eval_len, geometry_param, holes_geometry, live_setup, model_span, picked_holes, stock_local, work_frame};
use crate::params::{bad, bool_, expr, str_, vec3};
use crate::{Result, Session};

type Found<T> = std::result::Result<T, String>;

/// The names `clearance_from` and its like take, besides a picked point.
const NAMES: [(&str, CamHeightFrom); 9] = [
    ("zero", CamHeightFrom::Zero),
    ("stock_top", CamHeightFrom::StockTop),
    ("stock_bottom", CamHeightFrom::StockBottom),
    ("model_top", CamHeightFrom::ModelTop),
    ("model_bottom", CamHeightFrom::ModelBottom),
    ("geometry", CamHeightFrom::Geometry),
    ("top", CamHeightFrom::Top),
    ("bottom", CamHeightFrom::Bottom),
    ("retract", CamHeightFrom::Retract),
];

/// The points of an edge that tell its height: start, middle, end (model coordinates).
fn edge_points(s: &Session, edge: &CamEdgeRef) -> Found<[Vec3; 3]> {
    let state = s.model.state();
    let body = state.body(&edge.body).ok_or_else(|| format!("body `{}` is gone", edge.body))?;
    let hit = solidcraft_doc::naming::locate_edge(body, &edge.name, edge.at_vec()).map_err(|err| format!("an edge of `{}` is gone: {err}", edge.body))?;
    let curve = body.body.edge_curve(hit.edge).ok_or("a picked edge has no exact curve")?;
    let [t0, t1] = curve.interval();
    let at = |t: f64| curve.point(t).ok_or("a picked edge does not evaluate");
    Ok([at(t0)?, at((t0 + t1) * 0.5)?, at(t1)?])
}

/// The height of a picked point, face or point of an edge.
fn pick_height(s: &Session, frame: &WorkFrame, pick: &CamHeightPick) -> Found<f64> {
    match pick {
        CamHeightPick::At(at) => Ok(frame.local(Vec3::new(at[0], at[1], at[2])).z),
        CamHeightPick::Face(face) => {
            let state = s.model.state();
            let body = state.body(&face.body).ok_or_else(|| format!("body `{}` is gone", face.body))?;
            let (_, point) =
                solidcraft_doc::naming::face_on_body(body, &face.name, face.at_vec()).ok_or_else(|| format!("its face on `{}` is gone", face.body))?;
            Ok(frame.local(point).z)
        }
        CamHeightPick::Edge { edge, along } => {
            let [start, middle, end] = edge_points(s, edge)?;
            let point = if *along < 0.25 {
                start
            } else if *along > 0.75 {
                end
            } else {
                middle
            };
            Ok(frame.local(point).z)
        }
    }
}

/// The lowest and the highest point of what the operation works on.
fn geometry_span(s: &Session, setup: &CamSetup, frame: &WorkFrame, geometry: &CamGeometry) -> Found<[f64; 2]> {
    let state = s.model.state();
    let heights: Vec<f64> = match geometry {
        CamGeometry::Polygons { .. } => vec![0.0],
        CamGeometry::StockTop => vec![stock_local(setup, frame).ok_or("the setup has no stock")?.1[2]],
        CamGeometry::Model => model_span(s, setup, frame).ok_or("the setup has no part")?.to_vec(),
        CamGeometry::Sketch { sketch, .. } => {
            let sketch = state.sketch(*sketch).ok_or("its sketch is not built (deleted, rolled back, suppressed or failed)")?;
            vec![frame.local(sketch.plane.to_world(Vec2::new(0.0, 0.0))).z]
        }
        CamGeometry::Faces { faces } => {
            faces.iter().map(|face| pick_height(s, frame, &CamHeightPick::Face(face.clone()))).collect::<Found<_>>()?
        }
        CamGeometry::Edges { edges } => {
            let mut out = Vec::new();
            for edge in edges {
                out.extend(edge_points(s, edge)?.map(|p| frame.local(p).z));
            }
            out
        }
        CamGeometry::Holes { .. } => picked_holes(s, setup, geometry)?.iter().flat_map(|h| [h.floor_z, h.top_z]).collect(),
    };
    let low = heights.iter().copied().fold(f64::INFINITY, f64::min);
    let high = heights.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if low.is_finite() && high.is_finite() { Ok([low, high]) } else { Err("nothing is picked to measure the height from".into()) }
}

/// The heights of an operation in work Z.
pub(super) fn resolve(s: &Session, setup: &CamSetup, geometry: &CamGeometry, cut: &CamCut) -> Found<Heights> {
    cut.from.validate().map_err(|e| e.to_string())?;
    let frame = work_frame(setup)?;
    // Where a height is measured from, when that is not another height.
    let base = |from: &CamHeightFrom, lowest: bool| -> Found<f64> {
        let side = |span: [f64; 2], top: bool| if top { span[1] } else { span[0] };
        match from {
            CamHeightFrom::Zero => Ok(0.0),
            CamHeightFrom::StockTop | CamHeightFrom::StockBottom => {
                let (lo, hi) = stock_local(setup, &frame).ok_or("the setup has no stock to measure a height from")?;
                Ok(side([lo[2], hi[2]], *from == CamHeightFrom::StockTop))
            }
            CamHeightFrom::ModelTop | CamHeightFrom::ModelBottom => {
                let span = model_span(s, setup, &frame).ok_or("the setup has no part to measure a height from")?;
                Ok(side(span, *from == CamHeightFrom::ModelTop))
            }
            CamHeightFrom::Geometry => geometry_span(s, setup, &frame, geometry).map(|span| side(span, !lowest)),
            CamHeightFrom::Point(pick) => pick_height(s, &frame, pick),
            CamHeightFrom::Top | CamHeightFrom::Bottom | CamHeightFrom::Retract => Err("a height is measured from itself".into()),
        }
    };
    let above = |e, key: &str| eval_len(s, e, key);
    let (top, bottom) = if cut.from.top == CamHeightFrom::Bottom {
        let bottom = base(&cut.from.bottom, true)? + above(&cut.bottom, "bottom")?;
        (bottom + above(&cut.top, "top")?, bottom)
    } else {
        let top = base(&cut.from.top, false)? + above(&cut.top, "top")?;
        let from = if cut.from.bottom == CamHeightFrom::Top { top } else { base(&cut.from.bottom, true)? };
        (top, from + above(&cut.bottom, "bottom")?)
    };
    let retract = match &cut.from.retract {
        CamHeightFrom::Top => top,
        CamHeightFrom::Bottom => bottom,
        from => base(from, false)?,
    } + above(&cut.retract, "retract")?;
    let clearance = match &cut.from.clearance {
        CamHeightFrom::Top => top,
        CamHeightFrom::Bottom => bottom,
        CamHeightFrom::Retract => retract,
        from => base(from, false)?,
    } + above(&cut.clearance, "clearance")?;
    Ok(Heights { clearance, retract, top, bottom })
}

/// The heights an operation window describes, for showing them while it is open.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlannedHeights {
    /// In work Z.
    pub heights: Heights,
    /// The stock's outline at work Z 0, in the model, and the direction of work Z: where to draw
    /// the levels. `None` without stock.
    pub outline: Option<([Vec3; 4], Vec3)>,
}

/// The heights of an operation command's parameters (`setup`, its geometry, the four heights and
/// what they are measured from), without making the operation.
pub fn planned_heights(s: &Session, p: &Value) -> Found<PlannedHeights> {
    let cmd = "machining.op";
    let text = |e: crate::EngineError| e.to_string();
    let setup = live_setup(s, str_(p, "setup").unwrap_or_default())?;
    let geometry = if ["seed", "seeds"].iter().any(|k| p.get(*k).is_some()) {
        holes_geometry(s, cmd, p, &setup).map_err(text)?
    } else if ["faces", "edges", "sketch", "outer", "regions"].iter().any(|k| p.get(*k).is_some()) {
        geometry_param(s, cmd, p).map_err(text)?
    } else if bool_(p, "stock_top") == Some(true) {
        CamGeometry::StockTop
    } else if bool_(p, "model") == Some(true) {
        CamGeometry::Model
    } else {
        CamGeometry::Faces { faces: Vec::new() }
    };
    let height = |key: &str| expr(p, key).unwrap_or_else(|| Expr::new("0 mm"));
    let mut cut = default_cut(height("bottom"), Expr::new("1 mm"));
    (cut.clearance, cut.retract, cut.top, cut.from) = (height("clearance"), height("retract"), height("top"), params(s, cmd, p).map_err(text)?);
    let heights = resolve(s, &setup, &geometry, &cut)?;
    let frame = work_frame(&setup)?;
    let outline = stock_local(&setup, &frame).map(|(lo, hi)| {
        let at = |x: f64, y: f64| frame.o + frame.x * x + frame.y * y;
        ([at(lo[0], lo[1]), at(hi[0], lo[1]), at(hi[0], hi[1]), at(lo[0], hi[1])], frame.z)
    });
    Ok(PlannedHeights { heights, outline })
}

/// A picked point as it is stored: the face or the edge it lies on, so it follows the model.
fn pick_param(s: &Session, cmd: &str, v: &Value) -> Result<CamHeightPick> {
    let at = v.get("at").and_then(vec3).ok_or_else(|| bad(cmd, "a picked height needs `at` ([x, y, z])"))?;
    let stored = [at.x, at.y, at.z];
    let Some(name) = str_(v, "body").filter(|b| !b.is_empty()) else { return Ok(CamHeightPick::At(stored)) };
    let state = s.model.state();
    let body = state.body(name).ok_or_else(|| bad(cmd, format!("no body `{name}`")))?;
    if str_(v, "kind") == Some("face") {
        let face = solidcraft_doc::naming::face_name_at_body(body, at).ok_or_else(|| bad(cmd, format!("no face of `{name}` at the point given")))?;
        return Ok(CamHeightPick::Face(CamFaceRef { body: name.to_owned(), name: face, at: stored }));
    }
    if let Some(edge) = solidcraft_doc::naming::edge_names_at(body, &[at]).into_iter().find(|n| !n.is_empty()) {
        let edge = CamEdgeRef { body: name.to_owned(), name: edge, at: stored };
        let points = edge_points(s, &edge).map_err(|e| bad(cmd, e))?;
        for (point, along) in points.into_iter().zip([0.0, 0.5, 1.0]) {
            if (point - at).length() < 1.0e-3 {
                return Ok(CamHeightPick::Edge { edge, along });
            }
        }
    }
    Ok(CamHeightPick::At(stored))
}

fn from_param(s: &Session, cmd: &str, key: &str, v: &Value) -> Result<CamHeightFrom> {
    match v {
        Value::String(name) => NAMES
            .iter()
            .find(|(n, _)| n == name)
            .map(|(_, from)| from.clone())
            .ok_or_else(|| bad(cmd, format!("`{key}` must be one of {} or a picked point (not `{name}`)", NAMES.map(|(n, _)| n).join(", ")))),
        Value::Object(_) => Ok(CamHeightFrom::Point(pick_param(s, cmd, v)?)),
        _ => Err(bad(cmd, format!("`{key}` must be a name or {{body, at, kind?}}"))),
    }
}

/// `clearance_from`, `retract_from`, `top_from` and `bottom_from`; a missing one is the work zero.
pub(super) fn params(s: &Session, cmd: &str, src: &Value) -> Result<CamHeightsFrom> {
    let read = |key: &str| src.get(key).filter(|v| !v.is_null()).map_or(Ok(CamHeightFrom::Zero), |v| from_param(s, cmd, key, v));
    let from = CamHeightsFrom { clearance: read("clearance_from")?, retract: read("retract_from")?, top: read("top_from")?, bottom: read("bottom_from")? };
    from.validate().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(from)
}
