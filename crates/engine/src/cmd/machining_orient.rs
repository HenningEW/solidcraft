//! A setup's work frame from picks on the model: Z a planar face (its outward normal) or a linear
//! edge, X or Y a linear edge. Faces and edges are read from the exact body (its plane, its
//! curve), never from a mesh; the picks are stored as persistent names with a point and found
//! again whenever the setup is used.

use cad_values::Vec3;
use serde_json::Value;
use solidcraft_doc::machining::{CamAxisPick, CamEdgeRef, CamFaceRef, CamSetup, WcsOrientationMode, WcsPicks, WorkCoordinateSystem};
use solidcraft_geom::prelude::*;
use solidcraft_kernel::EdgeCurveKind;

use crate::params::{bad, bool_, str_, vec3};
use crate::{Result, Session};

/// The resolved axes of a work frame, unit vectors in model coordinates.
#[derive(Clone, Copy, Debug)]
pub struct Axes {
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
}

/// The direction of a linear edge, from its start to its end.
fn edge_direction(s: &Session, e: &CamEdgeRef) -> std::result::Result<Vec3, String> {
    let state = s.model.state();
    let body = state.body(&e.body).ok_or_else(|| format!("body `{}` is gone", e.body))?;
    let hit = solidcraft_doc::naming::locate_edge(body, &e.name, e.at_vec()).map_err(|err| format!("an edge of `{}` is gone: {err}", e.body))?;
    let curve = body.body.edge_curve(hit.edge).ok_or("a picked edge has no exact curve")?;
    if !matches!(curve.kind(), EdgeCurveKind::Line) {
        return Err("an axis needs a straight edge".into());
    }
    let [t0, t1] = curve.interval();
    let (Some(p0), Some(p1)) = (curve.point(t0), curve.point(t1)) else { return Err("a picked edge has no end points".into()) };
    (p1 - p0).normalized().filter(|d| d.is_finite()).ok_or_else(|| "a picked edge has no length".to_owned())
}

/// The outward normal of a planar face.
pub(super) fn face_normal(s: &Session, f: &CamFaceRef) -> std::result::Result<Vec3, String> {
    let state = s.model.state();
    let body = state.body(&f.body).ok_or_else(|| format!("body `{}` is gone", f.body))?;
    let (index, ..) = solidcraft_doc::naming::face_on_body(body, &f.name, f.at_vec()).ok_or_else(|| format!("its face on `{}` is gone", f.body))?;
    let plane = body.body.planar_face(index).ok_or("the face for Z is not planar (pick a plane or a straight edge)")?;
    plane.normal().normalized().filter(|n| n.is_finite()).ok_or_else(|| "the face has no normal".to_owned())
}

/// `v` without its part along the unit vector `n`, as a unit vector.
fn square_to(v: Vec3, n: Vec3, what: &str) -> std::result::Result<Vec3, String> {
    (v - n * v.dot(n))
        .normalized()
        .filter(|w| w.is_finite() && (v.dot(n)).abs() < 1.0 - 1e-6)
        .ok_or_else(|| format!("the {what} edge is parallel to the axis it must be square to"))
}

fn signed(v: Vec3, flip: bool) -> Vec3 {
    if flip { v * -1.0 } else { v }
}

/// The frame the picks give: right-handed, orthonormal. `flip` reverses the picked X, Y, Z.
pub fn resolve(s: &Session, mode: WcsOrientationMode, picks: &WcsPicks, flip: [bool; 3]) -> std::result::Result<Axes, String> {
    let need = |what: &str| format!("pick {what} for the setup's orientation");
    let z_dir = |s: &Session| -> std::result::Result<Vec3, String> {
        match picks.z.as_ref().ok_or_else(|| need("a face or an edge for Z"))? {
            CamAxisPick::Face(f) => face_normal(s, f),
            CamAxisPick::Edge(e) => edge_direction(s, e),
        }
    };
    let x_dir = |s: &Session| edge_direction(s, picks.x.as_ref().ok_or_else(|| need("an edge for X"))?);
    let y_dir = |s: &Session| edge_direction(s, picks.y.as_ref().ok_or_else(|| need("an edge for Y"))?);
    let (x, y, z) = match mode {
        WcsOrientationMode::ZAndX => {
            let z = signed(z_dir(s)?, flip[2]);
            let x = square_to(signed(x_dir(s)?, flip[0]), z, "X")?;
            (x, z.cross(x), z)
        }
        WcsOrientationMode::ZAndY => {
            let z = signed(z_dir(s)?, flip[2]);
            let y = square_to(signed(y_dir(s)?, flip[1]), z, "Y")?;
            (y.cross(z), y, z)
        }
        WcsOrientationMode::XAndY => {
            let x = signed(x_dir(s)?, flip[0]);
            let y = square_to(signed(y_dir(s)?, flip[1]), x, "Y")?;
            let z = x.cross(y);
            // With X and Y given, reversing Z turns the frame half way round X.
            if flip[2] { (x, y * -1.0, z * -1.0) } else { (x, y, z) }
        }
        WcsOrientationMode::ModelOrientation | WcsOrientationMode::CoordinateSystem => return Err("this orientation takes no picks".into()),
    };
    let unit = |v: Vec3| v.normalized().filter(|v| v.is_finite()).ok_or_else(|| "the picks do not give a frame".to_owned());
    Ok(Axes { x: unit(x)?, y: unit(y)?, z: unit(z)? })
}

/// The setup with its frame resolved from its picks again (the model may have changed since). A
/// setup without picked axes is returned as it is.
pub fn refreshed(s: &Session, setup: &CamSetup) -> std::result::Result<CamSetup, String> {
    let mut out = setup.clone();
    if setup.wcs_orientation.from_picks() {
        let a = resolve(s, setup.wcs_orientation, &setup.wcs_picks, [setup.flip_x, setup.flip_y, setup.flip_z])?;
        apply(&mut out, a);
    }
    Ok(out)
}

/// Store a resolved frame in the setup's tool axis, X axis and WCS.
pub fn apply(setup: &mut CamSetup, a: Axes) {
    setup.tool_axis = [a.z.x, a.z.y, a.z.z];
    setup.x_axis = Some([a.x.x, a.x.y, a.x.z]);
    setup.wcs = WorkCoordinateSystem { origin: setup.work_origin, x_axis: [a.x.x, a.x.y, a.x.z], y_axis: [a.y.x, a.y.y, a.y.z] };
}

fn point_param(cmd: &str, v: &Value) -> Result<Vec3> {
    v.get("at").and_then(vec3).ok_or_else(|| bad(cmd, "a pick needs `at` ([x, y, z], a point on the edge or face)"))
}

fn body_param<'a>(cmd: &str, v: &'a Value) -> Result<&'a str> {
    str_(v, "body").filter(|b| !b.is_empty()).ok_or_else(|| bad(cmd, "a pick needs `body`"))
}

fn edge_pick(s: &Session, cmd: &str, v: &Value) -> Result<CamEdgeRef> {
    let body = body_param(cmd, v)?.to_owned();
    let at = point_param(cmd, v)?;
    let state = s.model.state();
    let model = state.body(&body).ok_or_else(|| bad(cmd, format!("no body `{body}`")))?;
    let name = match str_(v, "name").filter(|n| !n.is_empty()) {
        Some(n) => n.to_owned(),
        None => solidcraft_doc::naming::edge_names_at(model, &[at])
            .into_iter()
            .find(|n| !n.is_empty())
            .ok_or_else(|| bad(cmd, format!("no edge of `{body}` at [{}, {}, {}]", at.x, at.y, at.z)))?,
    };
    Ok(CamEdgeRef { body, name, at: [at.x, at.y, at.z] })
}

pub(super) fn face_pick(s: &Session, cmd: &str, v: &Value) -> Result<CamFaceRef> {
    let body = body_param(cmd, v)?.to_owned();
    let at = point_param(cmd, v)?;
    let state = s.model.state();
    let model = state.body(&body).ok_or_else(|| bad(cmd, format!("no body `{body}`")))?;
    let name = match str_(v, "name").filter(|n| !n.is_empty()) {
        Some(n) => n.to_owned(),
        None => solidcraft_doc::naming::face_name_at_body(model, at).ok_or_else(|| bad(cmd, format!("no face of `{body}` at the point given")))?,
    };
    Ok(CamFaceRef { body, name, at: [at.x, at.y, at.z] })
}

/// `orientation: {mode, z?: {kind: face|edge, body, at, name?}, x?, y?: {body, at, name?}, flip_x?,
/// flip_y?, flip_z?}` onto the setup: its mode, picks and reversals. The frame itself is resolved
/// by the caller.
pub fn read_orientation(s: &Session, cmd: &str, v: &Value, setup: &mut CamSetup) -> Result<()> {
    let mode = match str_(v, "mode") {
        None | Some("model") => WcsOrientationMode::ModelOrientation,
        Some("z_and_x") => WcsOrientationMode::ZAndX,
        Some("z_and_y") => WcsOrientationMode::ZAndY,
        Some("x_and_y") => WcsOrientationMode::XAndY,
        Some(other) => return Err(bad(cmd, format!("`orientation.mode` must be model, z_and_x, z_and_y or x_and_y (not `{other}`)"))),
    };
    setup.wcs_orientation = mode;
    setup.flip_x = bool_(v, "flip_x").unwrap_or(false);
    setup.flip_y = bool_(v, "flip_y").unwrap_or(false);
    setup.flip_z = bool_(v, "flip_z").unwrap_or(false);
    let mut picks = WcsPicks::default();
    if let Some(z) = v.get("z").filter(|z| !z.is_null()) {
        picks.z = Some(match str_(z, "kind") {
            Some("edge") => CamAxisPick::Edge(edge_pick(s, cmd, z)?),
            Some("face") | None => CamAxisPick::Face(face_pick(s, cmd, z)?),
            Some(other) => return Err(bad(cmd, format!("`orientation.z.kind` must be face or edge (not `{other}`)"))),
        });
    }
    for (key, slot) in [("x", &mut picks.x), ("y", &mut picks.y)] {
        if let Some(e) = v.get(key).filter(|e| !e.is_null()) {
            *slot = Some(edge_pick(s, cmd, e)?);
        }
    }
    setup.wcs_picks = if mode.from_picks() { picks } else { WcsPicks::default() };
    Ok(())
}

/// The frame an `orientation` object (as `machining.setup` takes it) gives: what the setup window
/// shows live while picking. `Err` says what is missing or wrong.
pub fn orientation_axes(s: &Session, orientation: &Value) -> std::result::Result<Axes, String> {
    let mut scratch = CamSetup::new("window");
    read_orientation(s, "machining.setup", orientation, &mut scratch).map_err(|e| e.to_string())?;
    resolve(s, scratch.wcs_orientation, &scratch.wcs_picks, [scratch.flip_x, scratch.flip_y, scratch.flip_z])
}
