//! The half section of a turned part: `machining.turn.profile` reads the model's faces (exact
//! lines and arcs, never a mesh), the setup's stock and its workholding, and gives the profile,
//! the stock profile, the locked zones and the sizes a turning operation starts from. The turning
//! axis is the setup's work Z axis, the work zero is the face. Read only.

use cad_values::{Plane, Vec3};
use serde_json::Value;
use solidcraft_doc::ModelBody;
use solidcraft_doc::machining::{CamSetup, CamStock};
use solidcraft_geom::prelude::*;
use solidcraft_kernel::{AxialPiece, CommonAxis, PointClass, common_axis, faces_about_axis, revolution_axis, revolved_face_section};
use solidcraft_machining::turn_profile::{self, Dimensions, Kind, ProfileSeg, Rect, Role, Section};
use solidcraft_machining::workholding::{HoldEnd, HoldKind, ZoneRole};

use super::CommandSpec;
use super::machining::{WorkFrame, box_corners, live_setup, part_box, stock_local, work_frame};
use crate::params::bad;
use crate::schema::machining::{
    TurnClamp, TurnDimensions, TurnFrame, TurnLoop, TurnOffFace, TurnProfileParams, TurnProfileResult, TurnSegment, TurnStock, TurnZone,
};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const CONTRACT: TypedContract<TurnProfileParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[CommandSpec::new("machining.turn.profile", "Turning Profile", crate::checked!("machining.turn.profile", profile_cmd))
    .icon("settings")
    .noundo()
    .contract(&CONTRACT)
    .output(output_schema_for::<TurnProfileResult>)
    .params(
        "setup; body?: only this body → {setup, frame: {o, x, y, z} (the work frame in the model), bodies, symmetric, profile_from: section|hull, profile: [{segments: [{kind: line|arc, role: outer|inner|face|axis, from: [r,z], to, centre?, radius?, sweep?}]}], \
         dimensions?: {outer_diameter, length, z_min, z_max, min_inner_diameter?}, stock?: {kind, profile, dimensions}, \
         clamp?: {kind, end, length, diameter, body_length, zones: [{role: grip|jaws|body, r_min, r_max, z_min, z_max}], free_z?}, off_axis_faces: [{body, face, near, far}], warnings}. \
         The half section in (r, z) with r from the work Z axis and z along it, read from the model's exact faces; the stock from the setup's stock kind (a cylinder or tube gives a rectangle, \
         a box its hull cylinder, with a warning); the workholding from the setup (`machining.setup` workholding). Faces not turned about the axis are listed and the profile is the part's hull then",
    )];

/// The angle of the section plane about the axis (radians): not along work X, where seams lie.
const BASE_ANGLE: f64 = 0.7;
/// How far from the axis a point may be and still be on it (mm).
const ON_AXIS: f64 = 1e-3;

/// What the faces of one body give.
struct Extract {
    sections: Vec<Section>,
    off: Vec<TurnOffFace>,
    symmetric: bool,
    notes: Vec<String>,
}

fn dir_at(frame: &WorkFrame, angle: f64) -> Vec3 {
    let (s, c) = cad_geom::det::sin_cos(angle);
    frame.x * c + frame.y * s
}

fn to_rz(frame: &WorkFrame, u: Vec3, p: [f64; 3]) -> [f64; 2] {
    let d = Vec3::new(p[0], p[1], p[2]) - frame.o;
    [d.dot(u), d.dot(frame.z)]
}

fn plane_at(frame: &WorkFrame, angle: f64) -> Plane {
    Plane { origin: frame.o, x: dir_at(frame, angle), y: frame.z }
}

fn pieces_at(body: &ModelBody, face: usize, frame: &WorkFrame, angle: f64) -> Option<Vec<Section>> {
    let u = dir_at(frame, angle);
    let pieces = revolved_face_section(&body.body, face, &plane_at(frame, angle)).ok()??;
    Some(
        pieces
            .into_iter()
            .map(|p| match p {
                AxialPiece::Line { start, end } => Section::Line { a: to_rz(frame, u, start), b: to_rz(frame, u, end) },
                AxialPiece::Arc { centre, start, end } => {
                    Section::Arc { centre: to_rz(frame, u, centre), start: to_rz(frame, u, start), end: to_rz(frame, u, end) }
                }
                AxialPiece::Circle { centre, radius } => Section::Circle { centre: to_rz(frame, u, centre), radius },
            })
            .collect(),
    )
}

fn length_of(sections: &[Section]) -> f64 {
    sections
        .iter()
        .map(|s| match *s {
            Section::Line { a, b } => (b[0] - a[0]).abs() + (b[1] - a[1]).abs(),
            Section::Arc { start, end, .. } => (end[0] - start[0]).abs() + (end[1] - start[1]).abs() + 1e-3,
            Section::Circle { radius, .. } => radius,
        })
        .sum()
}

/// Whether face `face` is turned about the work Z axis: a plane square to it, or a surface of
/// revolution about it.
fn turned(body: &ModelBody, face: usize, frame: &WorkFrame) -> bool {
    if let Some(plane) = body.body.planar_face(face) {
        return plane.x.cross(plane.y).dot(frame.z).abs() > 1.0 - 1e-9;
    }
    match common_axis(&[(&body.body, face)]) {
        Ok(CommonAxis::About { origin, axis, .. }) => {
            let (o, a) = (Vec3::new(origin[0], origin[1], origin[2]), Vec3::new(axis[0], axis[1], axis[2]));
            let v = o - frame.o;
            a.dot(frame.z).abs() > 1.0 - 1e-9 && (v - frame.z * v.dot(frame.z)).len() < ON_AXIS
        }
        // A sphere gives no axis: its circles must be centred on the axis, seen from two sides.
        Ok(CommonAxis::Undetermined) => [BASE_ANGLE, BASE_ANGLE + std::f64::consts::FRAC_PI_2].iter().all(|&angle| {
            pieces_at(body, face, frame, angle).is_some_and(|ps| {
                let centres: Vec<f64> = ps
                    .iter()
                    .filter_map(|s| match *s {
                        Section::Arc { centre, .. } | Section::Circle { centre, .. } => Some(centre[0].abs()),
                        Section::Line { .. } => None,
                    })
                    .collect();
                !centres.is_empty() && centres.iter().all(|c| *c < ON_AXIS)
            })
        }),
        _ => false,
    }
}

fn extract(body: &ModelBody, frame: &WorkFrame) -> std::result::Result<Extract, String> {
    if body.body.is_mesh() {
        return Err(format!("`{}` is a mesh body: a turning profile needs exact faces", body.name));
    }
    let mut notes = Vec::new();
    let symmetric = match revolution_axis(&body.body) {
        Ok(Some((p, d))) => {
            let (p, d) = (Vec3::new(p[0], p[1], p[2]), Vec3::new(d[0], d[1], d[2]));
            let v = p - frame.o;
            let offset = (v - frame.z * v.dot(frame.z)).len();
            let lean = d.dot(frame.z).abs();
            if lean > 1.0 - 1e-9 && offset < ON_AXIS {
                true
            } else {
                let tilt = cad_geom::det::acos(lean.min(1.0)).to_degrees();
                notes.push(format!("`{}` is round about another axis than the work Z axis (offset {offset:.3} mm, tilt {tilt:.2}°)", body.name));
                false
            }
        }
        Ok(None) => false,
        Err(e) => return Err(format!("`{}`: {e}", body.name)),
    };
    // A part not round about the axis may have a face cut short at one angle: look from four.
    let angles: Vec<f64> =
        if symmetric { vec![BASE_ANGLE] } else { (0..4).map(|k| BASE_ANGLE + f64::from(k) * std::f64::consts::FRAC_PI_2).collect() };
    let (mut sections, mut off) = (Vec::new(), Vec::new());
    for face in 0..body.body.face_count() {
        if !turned(body, face, frame) {
            let spread = faces_about_axis(&body.body, &[face], frame.o, frame.z).map_err(|e| format!("`{}` face {face}: {e}", body.name))?;
            off.push(TurnOffFace { body: body.name.clone(), face, near: spread.near, far: spread.far });
            continue;
        }
        let best = angles.iter().filter_map(|&a| pieces_at(body, face, frame, a)).max_by(|a, b| length_of(a).total_cmp(&length_of(b)));
        match best {
            Some(found) => sections.extend(found),
            None => notes.push(format!("`{}` face {face} is turned about the axis but has no exact section", body.name)),
        }
    }
    Ok(Extract { sections, off, symmetric, notes })
}

/// The box of the bodies turned about the axis: the farthest corner and the Z range.
fn hull(bodies: &[&ModelBody], frame: &WorkFrame) -> Option<Rect> {
    let (mut r, mut lo, mut hi) = (0.0f64, f64::INFINITY, f64::NEG_INFINITY);
    for body in bodies {
        let b = body.body.exact_bounds().ok().filter(|b| !b.is_empty())?;
        for c in box_corners([b.min.x, b.min.y, b.min.z], [b.max.x, b.max.y, b.max.z]) {
            let w = frame.local(c);
            r = r.max((w.x * w.x + w.y * w.y).sqrt());
            lo = lo.min(w.z);
            hi = hi.max(w.z);
        }
    }
    let rect = Rect { r0: 0.0, r1: r, z0: lo, z1: hi };
    rect.is_valid().then_some(rect)
}

fn dims_json(d: &Dimensions) -> TurnDimensions {
    TurnDimensions { outer_diameter: d.outer_diameter, length: d.length, z_min: d.z_min, z_max: d.z_max, min_inner_diameter: d.min_inner_diameter }
}

fn loop_json(segs: &[ProfileSeg]) -> TurnLoop {
    TurnLoop {
        segments: segs
            .iter()
            .map(|s| TurnSegment {
                kind: match s.kind {
                    Kind::Line => "line",
                    Kind::Arc => "arc",
                }
                .into(),
                role: match s.role {
                    Role::Outer => "outer",
                    Role::Inner => "inner",
                    Role::Face => "face",
                    Role::Axis => "axis",
                }
                .into(),
                from: s.from,
                to: s.to,
                centre: s.centre,
                radius: s.radius,
                sweep: s.sweep,
            })
            .collect(),
    }
}

/// The stock as a rectangle of the half section, with what kind it is and why it is not exact.
fn stock_rect(
    setup: &CamSetup,
    frame: &WorkFrame,
    part: Option<&Dimensions>,
    part_box: Option<([f64; 3], [f64; 3])>,
    notes: &mut Vec<String>,
) -> Option<(&'static str, Rect)> {
    let part_z = part.map(|d| (d.z_min, d.z_max)).or(part_box.map(|(lo, hi)| (lo[2], hi[2])));
    let part_r = part.map(|d| 0.5 * d.outer_diameter);
    let (kind, rect) = match &setup.stock_spec {
        CamStock::Cylinder { diameter, height } => {
            let z0 = part_z?.0;
            ("cylinder", Rect { r0: 0.0, r1: 0.5 * diameter, z0, z1: z0 + height })
        }
        CamStock::Tube { outer_diameter, inner_diameter, height } => {
            let z0 = part_z?.0;
            ("tube", Rect { r0: 0.5 * inner_diameter, r1: 0.5 * outer_diameter, z0, z1: z0 + height })
        }
        CamStock::RelativeCylinder { radial_offset, front_offset, back_offset, .. } => {
            let (z0, z1) = part_z?;
            ("relative_cylinder", Rect { r0: 0.0, r1: part_r? + radial_offset, z0: z0 - back_offset, z1: z1 + front_offset })
        }
        _ => {
            let Some((lo, hi)) = stock_local(setup, frame) else {
                notes.push("the setup has no stock".into());
                return None;
            };
            let (x, y) = (lo[0].abs().max(hi[0].abs()), lo[1].abs().max(hi[1].abs()));
            notes.push("the stock is a box: the profile is its hull cylinder, the farthest corner from the axis".into());
            ("hull_of_box", Rect { r0: 0.0, r1: (x * x + y * y).sqrt(), z0: lo[2], z1: hi[2] })
        }
    };
    if !rect.is_valid() {
        notes.push("the stock's size is not usable for a turning profile".into());
        return None;
    }
    Some((kind, rect))
}

/// What the model and the setup give a turning operation: the loops of the half section in `(r, z)`,
/// the stock and what the profile command warns about.
pub(super) struct TurnGeometry {
    pub(super) bodies: Vec<String>,
    pub(super) symmetric: bool,
    pub(super) from: &'static str,
    pub(super) loops: Vec<Vec<ProfileSeg>>,
    pub(super) dims: Option<Dimensions>,
    pub(super) stock: Option<(&'static str, Rect)>,
    pub(super) off: Vec<TurnOffFace>,
    pub(super) warnings: Vec<String>,
}

/// Reads the half section of the part and the stock of `setup` (the work of `machining.turn.profile`,
/// shared with the turning operations so both see the same part).
pub(super) fn turn_geometry(s: &Session, setup: &CamSetup, only: Option<&str>) -> std::result::Result<TurnGeometry, String> {
    let frame = work_frame(setup)?;
    let state = s.model.state();
    let bodies: Vec<&ModelBody> = state
        .bodies
        .iter()
        .filter(|b| match only {
            Some(n) => b.name == n,
            None => setup.model_bodies.is_empty() || setup.model_bodies.contains(&b.name),
        })
        .collect();
    if bodies.is_empty() {
        return Err("no body to turn: name one with `body`, or give the setup model bodies".into());
    }
    let mut warnings = Vec::new();
    let (mut sections, mut off, mut symmetric) = (Vec::new(), Vec::new(), true);
    for body in &bodies {
        let found = extract(body, &frame)?;
        sections.extend(found.sections);
        off.extend(found.off);
        symmetric &= found.symmetric;
        warnings.extend(found.notes);
    }
    if !symmetric || !off.is_empty() {
        warnings.push(format!(
            "the part is not a solid of revolution about the work Z axis ({} faces are not turned about it): turning works on its hull profile, the features off the axis are only reported (a later milling operation with driven tools machines them)",
            off.len()
        ));
    }
    let inside = |q: [f64; 2]| bodies.iter().any(|b| b.body.classify_point(frame.o + frame.z * q[1]).is_ok_and(|c| c == PointClass::Inside));
    let mut from = "section";
    let mut loops = match turn_profile::loops(&sections, &inside) {
        Ok(l) if !l.is_empty() => l,
        Ok(_) => Vec::new(),
        Err(e) => {
            warnings.push(format!("the faces make no closed profile ({e})"));
            Vec::new()
        }
    };
    let mut dims = turn_profile::dimensions(&loops);
    // Off-axis faces that reach beyond the profile, or no profile: the hull of the box.
    let reaches = dims.is_some_and(|d| off.iter().any(|f| f.far > 0.5 * d.outer_diameter + 1e-6));
    if loops.is_empty() || reaches {
        match hull(&bodies, &frame) {
            Some(rect) => {
                warnings.push(
                    "the profile is the hull cylinder of the part's box (the farthest corner from the axis): it is larger than the part".into(),
                );
                loops = vec![turn_profile::rect_loop(&rect)];
                dims = turn_profile::dimensions(&loops);
                from = "hull";
            }
            None => return Err("the part has no exact box to turn".into()),
        }
    }
    let box_of_part = part_box(s, setup, &frame);
    let stock = stock_rect(setup, &frame, dims.as_ref(), box_of_part, &mut warnings);
    if let (Some(d), Some((_, r))) = (&dims, &stock) {
        if 0.5 * d.outer_diameter > r.r1 + 1e-6 || d.z_min < r.z0 - 1e-6 || d.z_max > r.z1 + 1e-6 {
            warnings.push("the stock does not contain the part".into());
        }
        if r.r0 > 0.0 && d.min_inner_diameter.is_none_or(|i| i < 2.0 * r.r0 - 1e-6) {
            warnings.push("the stock's bore is wider than the part's smallest bore".into());
        }
    }
    Ok(TurnGeometry { bodies: bodies.iter().map(|b| b.name.clone()).collect(), symmetric, from, loops, dims, stock, off, warnings })
}

fn profile_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.turn.profile";
    let params: TurnProfileParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let setup = live_setup(s, &params.setup).map_err(|e| bad(cmd, e))?;
    let TurnGeometry { bodies, symmetric, from, loops, dims, stock, off, mut warnings } =
        turn_geometry(s, &setup, params.body.as_deref()).map_err(|e| bad(cmd, e))?;
    let clamp = match (&setup.workholding, &stock) {
        (Some(hold), Some((_, rect))) => {
            let zones = hold.zones(rect);
            let free = hold.free(rect);
            if free.is_none() {
                warnings.push("the holder takes hold of the whole stock: nothing is left to cut".into());
            }
            if let (Some(d), Some(grip)) = (&dims, zones.iter().find(|z| z.role == ZoneRole::Grip)) {
                let into = match hold.end {
                    HoldEnd::Min => grip.rect.z1 - d.z_min,
                    HoldEnd::Max => d.z_max - grip.rect.z0,
                };
                if into > 1e-6 {
                    warnings.push(format!("the part reaches {into:.3} mm into the clamped zone"));
                }
            }
            Some(TurnClamp {
                kind: match hold.kind {
                    HoldKind::Chuck => "chuck",
                    HoldKind::Collet => "collet",
                    HoldKind::Center => "center",
                    HoldKind::Vise => "vise",
                    HoldKind::Other => "other",
                }
                .into(),
                end: if hold.end == HoldEnd::Min { "min" } else { "max" }.into(),
                length: hold.length,
                diameter: hold.diameter,
                body_length: hold.body_length,
                zones: zones
                    .iter()
                    .map(|z| TurnZone {
                        role: match z.role {
                            ZoneRole::Grip => "grip",
                            ZoneRole::Jaws => "jaws",
                            ZoneRole::Body => "body",
                        }
                        .into(),
                        r_min: z.rect.r0,
                        r_max: z.rect.r1,
                        z_min: z.rect.z0,
                        z_max: z.rect.z1,
                    })
                    .collect(),
                free_z: free.map(|(a, b)| [a, b]),
            })
        }
        (Some(_), None) => {
            warnings.push("the workholding needs a stock to hold: the setup has none the profile can use".into());
            None
        }
        _ => None,
    };
    let stock_json = stock.map(|(kind, rect)| {
        let l = turn_profile::rect_loop(&rect);
        let dimensions = turn_profile::dimensions(std::slice::from_ref(&l)).map(|d| dims_json(&d));
        dimensions.map(|dimensions| TurnStock { kind: kind.into(), profile: loop_json(&l), dimensions })
    });
    let frame = work_frame(&setup).map_err(|e| bad(cmd, e))?;
    let result = TurnProfileResult {
        setup: params.setup.clone(),
        frame: TurnFrame {
            o: [frame.o.x, frame.o.y, frame.o.z],
            x: [frame.x.x, frame.x.y, frame.x.z],
            y: [frame.y.x, frame.y.y, frame.y.z],
            z: [frame.z.x, frame.z.y, frame.z.z],
        },
        bodies,
        symmetric,
        profile_from: from.into(),
        profile: loops.iter().map(|l| loop_json(l)).collect(),
        dimensions: dims.as_ref().map(dims_json),
        stock: stock_json.flatten(),
        clamp,
        off_axis_faces: off,
        warnings,
    };
    serde_json::to_value(result).map_err(|e| bad(cmd, e.to_string()))
}

#[cfg(test)]
mod tests {
    use serde_json::{Value, json};

    use crate::Session;

    fn run(s: &mut Session, id: &str, p: Value) -> Value {
        match s.execute(id, &p) {
            Ok(v) => v,
            Err(e) => panic!("{id} {p}: {e}"),
        }
    }

    /// A solid of revolution about Z from a closed section in `[r, z]`.
    fn turned(s: &mut Session, name: &str, section: Value) {
        run(s, "sketch.create", json!({"plane": {"origin": [0, 0, 0], "x_dir": [1, 0, 0], "y_dir": [0, 0, 1]}}));
        run(s, "sketch.line", json!({"points": section, "closed": true}));
        run(s, "sketch.finish", json!({}));
        run(s, "solid.revolve", json!({"axis": "Z", "angle": "360 deg", "body_name": name}));
    }

    /// Zero at the face (z 0), the part towards -Z: a Ø25 end 20 long with an R3 round on its edge, a
    /// Ø40 part 30 long behind it with a 2 x 45° chamfer on the shoulder, and a Ø10 bore 12 deep.
    fn shaft() -> Session {
        let mut s = Session::default();
        let section = json!([[5, 0], [12.5, 0], [12.5, -20], [18, -20], [20, -22], [20, -50], [0, -50], [0, -12], [5, -12]]);
        turned(&mut s, "Shaft", section);
        run(&mut s, "solid.fillet", json!({"edges": [[12.5, 0, 0]], "radius": 3}));
        s
    }

    fn near(a: &Value, b: f64) -> bool {
        a.as_f64().is_some_and(|a| (a - b).abs() < 1e-6)
    }

    fn all(profile: &Value) -> Vec<Value> {
        profile.as_array().unwrap().iter().flat_map(|l| l["segments"].as_array().unwrap().clone()).collect()
    }

    #[test]
    fn a_stepped_shaft_with_a_bore_gives_its_profile_stock_and_clamp() {
        let mut s = shaft();
        // Stock 2 mm over the part's radius, 30 mm more towards the chuck and 1 mm over the face.
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Turn", "stock_spec": {"kind": "relative_cylinder", "radial_offset": 2, "front_offset": 1, "back_offset": 30, "round_up": 0},
                   "workholding": {"kind": "chuck", "end": "min", "length": 20, "diameter": 100, "body_length": 30}}),
        );
        let r = run(&mut s, "machining.turn.profile", json!({"setup": "Turn"}));
        assert_eq!(r["symmetric"], true, "{r}");
        assert_eq!(r["profile_from"], "section");
        assert_eq!(r["warnings"].as_array().unwrap().len(), 0, "{r}");
        // The work frame: zero at the model's origin, the model's axes (the setup's tool axis is +Z).
        let f = &r["frame"];
        assert!(near(&f["o"][2], 0.0) && near(&f["x"][0], 1.0) && near(&f["y"][1], 1.0) && near(&f["z"][2], 1.0), "{f}");
        let d = &r["dimensions"];
        assert!(near(&d["outer_diameter"], 40.0) && near(&d["length"], 50.0) && near(&d["z_min"], -50.0) && near(&d["z_max"], 0.0), "{d}");
        assert!(near(&d["min_inner_diameter"], 10.0), "the Ø10 bore: {d}");
        let segs = all(&r["profile"]);
        assert_eq!(r["profile"].as_array().unwrap().len(), 1);
        // The R3 round stays an arc of radius 3 about (9.5, -3).
        let arc = segs.iter().find(|g| g["kind"] == "arc").expect("an arc");
        assert!(near(&arc["radius"], 3.0) && near(&arc["centre"][0], 9.5) && near(&arc["centre"][1], -3.0), "{arc}");
        assert_eq!(arc["role"], "outer");
        // The chamfer is a line between (18, -20) and (20, -22), an outer wall; the loop runs
        // counter-clockwise, so it goes from the Ø40 wall back to the shoulder.
        let chamfer = segs.iter().find(|g| near(&g["from"][0], 20.0) && near(&g["to"][0], 18.0)).expect("the chamfer");
        assert!(near(&chamfer["from"][1], -22.0) && near(&chamfer["to"][1], -20.0) && chamfer["role"] == "outer", "{chamfer}");
        // The bore wall is the one inner contour, 12 deep (it runs down, material on its left); the axis closes the loop below the bore.
        let inner: Vec<&Value> = segs.iter().filter(|g| g["role"] == "inner").collect();
        assert_eq!(inner.len(), 1);
        assert!(near(&inner[0]["from"][0], 5.0) && near(&inner[0]["from"][1], 0.0) && near(&inner[0]["to"][1], -12.0), "{:?}", inner[0]);
        assert_eq!(segs.iter().filter(|g| g["role"] == "axis").count(), 1);
        // The stock: Ø44 from z -80 to 1, a rectangle of the half section.
        let st = &r["stock"];
        assert_eq!(st["kind"], "relative_cylinder");
        assert!(
            near(&st["dimensions"]["outer_diameter"], 44.0) && near(&st["dimensions"]["z_min"], -80.0) && near(&st["dimensions"]["z_max"], 1.0),
            "{st}"
        );
        // The chuck holds z -80..-60 over the Ø44 stock; its jaws and body are locked too.
        let c = &r["clamp"];
        let zone = |role: &str| c["zones"].as_array().unwrap().iter().find(|z| z["role"] == role).cloned().unwrap_or_else(|| panic!("{role} in {c}"));
        let grip = zone("grip");
        assert!(near(&grip["z_min"], -80.0) && near(&grip["z_max"], -60.0) && near(&grip["r_max"], 22.0), "{grip}");
        let jaws = zone("jaws");
        assert!(near(&jaws["r_min"], 22.0) && near(&jaws["r_max"], 50.0), "{jaws}");
        let body = zone("body");
        assert!(near(&body["z_min"], -110.0) && near(&body["z_max"], -80.0), "{body}");
        assert!(near(&c["free_z"][0], -60.0) && near(&c["free_z"][1], 1.0), "{c}");
        assert!(r["off_axis_faces"].as_array().unwrap().is_empty());
    }

    #[test]
    fn a_fixed_cylinder_stock_anchors_at_the_part_and_a_part_in_the_clamp_warns() {
        let mut s = shaft();
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Turn", "stock_spec": {"kind": "cylinder", "diameter": 42, "height": 55}, "workholding": {"kind": "collet", "length": 20, "diameter": 60}}),
        );
        let r = run(&mut s, "machining.turn.profile", json!({"setup": "Turn"}));
        assert_eq!(r["stock"]["kind"], "cylinder");
        assert!(near(&r["stock"]["dimensions"]["z_min"], -50.0) && near(&r["stock"]["dimensions"]["z_max"], 5.0), "{r}");
        let text = r["warnings"].to_string();
        assert!(text.contains("reaches 20.000 mm into the clamped zone"), "the Ø40 part lies in the jaws: {text}");
        // A box stock is turned to its hull cylinder, with a warning.
        run(&mut s, "machining.setup", json!({"name": "Box", "stock": {"min": [-30, -20, -55], "max": [30, 20, 2]}}));
        let b = run(&mut s, "machining.turn.profile", json!({"setup": "Box"}));
        assert_eq!(b["stock"]["kind"], "hull_of_box");
        assert!(near(&b["stock"]["dimensions"]["outer_diameter"], 2.0 * 1300f64.sqrt()), "{b}");
        assert!(b["warnings"].to_string().contains("hull cylinder"), "{b}");
    }

    #[test]
    fn a_tube_has_no_axis_and_its_bore_is_the_smallest_inner_diameter() {
        let mut s = Session::default();
        turned(&mut s, "Tube", json!([[10, 0], [15, 0], [15, -40], [10, -40]]));
        run(
            &mut s,
            "machining.setup",
            json!({"name": "T", "stock_spec": {"kind": "tube", "outer_diameter": 32, "inner_diameter": 18, "height": 42}}),
        );
        let r = run(&mut s, "machining.turn.profile", json!({"setup": "T"}));
        let segs = all(&r["profile"]);
        assert!(segs.iter().all(|g| g["role"] != "axis"));
        assert!(
            near(&r["dimensions"]["outer_diameter"], 30.0)
                && near(&r["dimensions"]["length"], 40.0)
                && near(&r["dimensions"]["min_inner_diameter"], 20.0),
            "{r}"
        );
        assert_eq!(r["stock"]["kind"], "tube");
        assert!(near(&r["stock"]["dimensions"]["min_inner_diameter"], 18.0) && near(&r["stock"]["dimensions"]["length"], 42.0), "{r}");
        assert_eq!(r["warnings"].as_array().unwrap().len(), 0, "{r}");
    }

    #[test]
    fn a_keyway_is_reported_and_a_box_turns_to_its_hull() {
        let mut s = Session::default();
        turned(&mut s, "Shaft", json!([[0, 0], [15, 0], [15, -50], [0, -50]]));
        run(&mut s, "solid.box", json!({"corner": [-3, 10, -30], "length": 6, "width": 10, "height": 20, "operation": "cut", "targets": ["Shaft"]}));
        run(&mut s, "machining.setup", json!({"name": "T"}));
        let r = run(&mut s, "machining.turn.profile", json!({"setup": "T"}));
        assert_eq!(r["symmetric"], false, "{r}");
        assert!(r["off_axis_faces"].as_array().unwrap().len() >= 3, "the slot's walls: {r}");
        assert!(r["warnings"].to_string().contains("not a solid of revolution"), "{r}");
        // The turned faces still close a profile: the keyway is only reported.
        assert_eq!(r["profile_from"], "section", "{r}");
        assert!(near(&r["dimensions"]["outer_diameter"], 30.0) && near(&r["dimensions"]["length"], 50.0), "{r}");
        // A 60 x 40 box centred on Z: no turned side faces, the profile is the hull, r = sqrt(30² + 20²).
        let mut b = Session::default();
        run(&mut b, "solid.box", json!({"corner": [-30, -20, -50], "length": 60, "width": 40, "height": 50, "body_name": "Block"}));
        run(&mut b, "machining.setup", json!({"name": "T"}));
        let h = run(&mut b, "machining.turn.profile", json!({"setup": "T"}));
        assert_eq!(h["profile_from"], "hull", "{h}");
        assert!(near(&h["dimensions"]["outer_diameter"], 2.0 * 1300f64.sqrt()) && near(&h["dimensions"]["length"], 50.0), "{h}");
        assert_eq!(h["symmetric"], false);
    }

    #[test]
    fn the_zero_and_the_axis_direction_decide_the_coordinates() {
        let mut s = shaft();
        // Zero at the other end of the part: the face is at z 50.
        run(&mut s, "machining.setup", json!({"name": "Back", "work_origin": [0, 0, -50]}));
        let r = run(&mut s, "machining.turn.profile", json!({"setup": "Back"}));
        assert!(near(&r["dimensions"]["z_min"], 0.0) && near(&r["dimensions"]["z_max"], 50.0), "{r}");
        // Looking from below: Z runs the other way.
        run(&mut s, "machining.setup", json!({"name": "Below", "tool_axis": [0, 0, -1]}));
        let r = run(&mut s, "machining.turn.profile", json!({"setup": "Below"}));
        assert!(near(&r["dimensions"]["z_min"], 0.0) && near(&r["dimensions"]["z_max"], 50.0), "{r}");
        assert!(near(&r["dimensions"]["outer_diameter"], 40.0), "{r}");
        // A zero off the axis: the part is round about another axis.
        run(&mut s, "machining.setup", json!({"name": "Off", "work_origin": [5, 0, 0]}));
        let r = run(&mut s, "machining.turn.profile", json!({"setup": "Off"}));
        assert_eq!(r["symmetric"], false);
        assert!(r["warnings"].to_string().contains("another axis than the work Z axis (offset 5.000 mm"), "{r}");
    }

    #[test]
    fn the_workholding_survives_a_second_setup_call_and_hostile_values_are_refused() {
        let mut s = shaft();
        let hold = json!({"kind": "vise", "end": "max", "length": 15, "diameter": 80});
        run(&mut s, "machining.setup", json!({"name": "T", "workholding": hold}));
        // The setup window sends everything but the workholding: it stays.
        run(&mut s, "machining.setup", json!({"name": "T", "work_offset": 2, "stock": {"min": [-20, -20, -50], "max": [20, 20, 0]}}));
        let kept = run(&mut s, "machining.setup", json!({"name": "T"}));
        assert_eq!(kept["setup"]["workholding"]["kind"], "vise", "{kept}");
        assert!(near(&kept["setup"]["workholding"]["length"], 15.0));
        for bad in [
            json!({"length": -1, "diameter": 50}),
            json!({"length": 10, "diameter": 0}),
            json!({"length": 1e12, "diameter": 5}),
            json!({"kind": "magnet", "length": 1, "diameter": 1}),
            json!(5),
        ] {
            assert!(s.execute("machining.setup", &json!({"name": "T", "workholding": bad})).is_err(), "{bad}");
        }
        let cleared = run(&mut s, "machining.setup", json!({"name": "T", "workholding": null}));
        assert!(cleared["setup"]["workholding"].is_null(), "{cleared}");
        // Errors: no such setup, no such body.
        assert!(s.execute("machining.turn.profile", &json!({"setup": "Nope"})).is_err());
        assert!(s.execute("machining.turn.profile", &json!({"setup": "T", "body": "Nope"})).is_err());
    }
}
