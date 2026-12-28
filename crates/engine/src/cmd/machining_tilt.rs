//! 3+2 in the engine: a milling operation can work in a tilted plane. The operation's [`CamOrientation`]
//! (angles, or a face of the part) is resolved against the setup's machine into an
//! [`solidcraft_machining::Orientation`], and the operation is planned in a copy of the setup whose work
//! frame is that tilted plane, so every strategy works unchanged (the same as a setup of its own on that
//! plane). The program then carries the angles with the operation; the moves are in the tilted plane,
//! relative to the work zero, which is what the machine runs when its rotary axes pass through the point
//! the operation turns about (see `solidcraft_machining::kinematics`).
//!
//! Material taken by earlier operations is not subtracted in a tilted plane (and a tilted operation's cuts
//! are not subtracted from later operations): the material simulation of such an operation is not made.

use cad_values::Vec3;
use serde_json::{Value, json};
use solidcraft_doc::machining::{
    CamApproach, CamOperation, CamOrientation, CamOrientationSource, CamOutput, CamSetup, StockBox, WcsOrientationMode, WorkCoordinateSystem,
};
use solidcraft_machining::kinematics as kin;
use solidcraft_machining::{Machine, Orientation, PathOutput};

use super::CommandSpec;
use super::machining::{WorkFrame, box_corners, eval_len, stock_local, work_frame};
use super::machining_machines::for_setup;
use crate::params::{bad, str_, vec3};
use crate::schema::machining::{OrientationFromFaceParams, OrientationFromFaceResult};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const FROM_FACE: TypedContract<OrientationFromFaceParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[CommandSpec::new("machining.orientation.from_face", "Tool Axis from Face", crate::checked!("machining.orientation.from_face", from_face))
    .icon("cut")
    .noundo()
    .contract(&FROM_FACE)
    .output(output_schema_for::<OrientationFromFaceResult>)
    .params(
        "setup; body; at: [x, y, z] (a point on a planar face of the body); name? (the face's persistent name); fixed? ({axis: degrees}: axes held at an angle while the others turn; needed beyond two rotary axes) → {face, normal (model coordinates), normal_in_setup, solutions: [{angles: [{axis, degrees}], within_limits, singular}], note?}: the rotary angles of the setup's machine that turn the tool along the face's outward normal (one solution for a 4th axis, up to two with two axes, those inside the travel first). Use a solution as `orientation: {face: {body, at, name?}, solution: 0|1}` of a milling operation, or its angles as `orientation: {angles: {A: …}}`.",
    )];

fn eval_deg(s: &Session, e: &solidcraft_doc::Expr, key: &str) -> std::result::Result<f64, String> {
    s.doc.eval(e.as_str(), solidcraft_doc::expr::Kind::Angle).map(f64::to_degrees).map_err(|err| format!("{key}: {err}"))
}

fn machine_with_axes(setup: &CamSetup) -> std::result::Result<Machine, String> {
    let machine = for_setup(setup).ok_or("a tilted operation needs a machine with rotary axes: choose one in the setup")?;
    if !machine.rotary.can_tilt() {
        return Err(format!(
            "machine `{}` has no rotary axes set up for a tilted plane: tick 3+2 or the 4th axis and describe the axes in the machine window",
            machine.name
        ));
    }
    Ok(machine)
}

/// A direction in model coordinates as the setup's own work coordinates.
pub(super) fn to_setup(frame: &WorkFrame, n: Vec3) -> [f64; 3] {
    [
        n.x * frame.x.x + n.y * frame.x.y + n.z * frame.x.z,
        n.x * frame.y.x + n.y * frame.y.y + n.z * frame.y.z,
        n.x * frame.z.x + n.y * frame.z.y + n.z * frame.z.z,
    ]
}

/// The angles (degrees, in the machine's axis order) and what to tell about them.
fn angles_of(s: &Session, setup: &CamSetup, machine: &Machine, o: &CamOrientation) -> std::result::Result<(Vec<f64>, Vec<String>), String> {
    let axes = &machine.rotary.axes;
    match o.source {
        CamOrientationSource::Untilted => Ok((vec![0.0; axes.len()], Vec::new())),
        CamOrientationSource::Angles => {
            if let Some(a) = o.angles.iter().find(|a| !axes.iter().any(|x| x.name == a.axis)) {
                return Err(format!("machine `{}` has no axis {}", machine.name, a.axis));
            }
            let mut out = Vec::new();
            for axis in axes {
                out.push(match o.angles.iter().find(|a| a.axis == axis.name) {
                    Some(a) => eval_deg(s, &a.angle, &format!("angle {}", axis.name))?,
                    None => 0.0,
                });
            }
            Ok((out, Vec::new()))
        }
        CamOrientationSource::Face => {
            let face = o.face.as_ref().ok_or("a tilt from a face needs the face")?;
            let normal = super::machining_orient::face_normal(s, face)?;
            let frame = work_frame(setup)?;
            let target = to_setup(&frame, normal);
            let chain = machine.rotary.chain();
            // Axes whose angle is given stay there; the others turn the tool to the face (at most two of them).
            let mut fixed = Vec::new();
            for axis in axes {
                fixed.push(match o.angles.iter().find(|a| a.axis == axis.name) {
                    Some(a) => Some(eval_deg(s, &a.angle, &format!("angle {}", axis.name))?),
                    None => None,
                });
            }
            let found = kin::solve_fixed(&chain, target, &fixed).map_err(|e| e.to_string())?;
            let pick = found.get(usize::from(o.solution)).ok_or_else(|| {
                if found.is_empty() {
                    format!("the rotary axes of `{}` cannot turn the tool to that face (it does not lie in what the axes reach)", machine.name)
                } else {
                    format!("the face has only {} way(s) to reach it with the axes of `{}`", found.len(), machine.name)
                }
            })?;
            let mut notes = Vec::new();
            if pick.singular {
                notes.push("the tool axis lies along a rotary axis: one angle is free and was set to 0 (a 5-axis path may flip there)".to_owned());
            }
            if found.len() == 2 {
                notes.push(format!("this face can be reached in two ways; solution {} of 2 is used", u32::from(o.solution) + 1));
            }
            Ok((pick.angles.clone(), notes))
        }
    }
}

/// The tilted plane `o` gives for `setup` (the setup as the operations see it, with its frame resolved).
pub(super) fn resolve(s: &Session, setup: &CamSetup, o: &CamOrientation) -> std::result::Result<(Orientation, Vec<String>), String> {
    let machine = machine_with_axes(setup)?;
    let (angles, notes) = angles_of(s, setup, &machine, o)?;
    // Without a rotation point of its own the plane turns about the machine's axes (their own points).
    let pivot = match &o.pivot {
        Some([x, y, z]) => Some([eval_len(s, x, "pivot x")?, eval_len(s, y, "pivot y")?, eval_len(s, z, "pivot z")?]),
        None => None,
    };
    let mut tilt = Orientation::build(&machine.rotary.axes, &angles, pivot).map_err(|e| e.to_string())?;
    let mut notes = notes;
    if o.output == CamOutput::Polar {
        tilt.output = PathOutput::Polar;
        notes.push("polar output is asked for: a milling machine writes its rotary axes as tilt angles, the conversion to a radial and a rotary axis is made for the end face of a lathe with driven tools only; the program is written cartesian".to_owned());
    }
    Ok((tilt, notes))
}

/// The work frame of the tilted plane, in model coordinates.
pub(super) fn tilted_frame(base: &WorkFrame, o: &Orientation) -> WorkFrame {
    let dir = |v: [f64; 3]| base.x * v[0] + base.y * v[1] + base.z * v[2];
    WorkFrame { o: base.o + dir(o.origin), x: dir(o.frame[0]), y: dir(o.frame[1]), z: dir(o.frame[2]) }
}

/// A copy of `base` whose work frame is the tilted plane `t` (`frame` is base's own), with the stock boxed again in it.
pub(super) fn t_setup(base: &CamSetup, frame: &WorkFrame, t: &WorkFrame) -> CamSetup {
    let mut eff = base.clone();
    eff.tool_axis = [t.z.x, t.z.y, t.z.z];
    eff.x_axis = Some([t.x.x, t.x.y, t.x.z]);
    eff.work_origin = [t.o.x, t.o.y, t.o.z];
    eff.wcs = WorkCoordinateSystem { origin: eff.work_origin, x_axis: [t.x.x, t.x.y, t.x.z], y_axis: [t.y.x, t.y.y, t.y.z] };
    if let Some((lo, hi)) = stock_local(base, frame) {
        let (mut lo2, mut hi2) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for c in box_corners(lo, hi) {
            let model = frame.o + frame.x * c.x + frame.y * c.y + frame.z * c.z;
            let w = t.local(model);
            for (i, v) in [w.x, w.y, w.z].into_iter().enumerate() {
                lo2[i] = lo2[i].min(v);
                hi2[i] = hi2[i].max(v);
            }
        }
        eff.stock = Some(StockBox { min: lo2, max: hi2 });
        // The stock is now a box in work coordinates, as with a picked orientation.
        eff.wcs_orientation = WcsOrientationMode::ZAndX;
    }
    eff
}

/// The setup an operation is planned in and the tilt it carries: `None` when it is untilted (and for every operation
/// that is not milling).
pub(super) fn plan_in(s: &Session, setup: &CamSetup, op: &CamOperation) -> std::result::Result<Option<(CamSetup, Orientation, Vec<String>)>, String> {
    let Some(cut) = op.cut() else { return Ok(None) };
    plan_with(s, setup, cut.orientation.as_ref()).map_err(|e| format!("operation `{}`: {e}", op.name()))
}

/// [`plan_in`] for an orientation `own` that is not in an operation yet: the operation's, else the setup's default.
pub(super) fn plan_with(
    s: &Session,
    setup: &CamSetup,
    own: Option<&CamOrientation>,
) -> std::result::Result<Option<(CamSetup, Orientation, Vec<String>)>, String> {
    // A lathe with driven tools: every milling operation works in a plane of the workpiece (the end face unless it says
    // otherwise), also the one without an orientation, so this never returns `None` there and `output: polar` is not lost.
    if super::machining_mill_turn::applies(setup).is_some() {
        return super::machining_mill_turn::plan(s, setup, own).map(Some);
    }
    let Some(o) = own.or(setup.default_orientation.as_ref()) else { return Ok(None) };
    // Only a machine that can do polar output may be asked for it.
    if o.output == CamOutput::Polar && !for_setup(setup).is_some_and(|m| m.rotary.polar) {
        return Err("polar output needs a machine that can do it: tick it in the machine window".to_owned());
    }
    if o.source == CamOrientationSource::Untilted {
        return Ok(None);
    }
    let (tilt, notes) = resolve(s, setup, o)?;
    let base = work_frame(setup)?;
    let eff = t_setup(setup, &base, &tilted_frame(&base, &tilt));
    Ok(Some((eff, tilt, notes)))
}

/// A warning when the clearance height lies inside the stock in the tilted plane (the stock's top there can be higher
/// than in the setup's own plane).
pub(super) fn clearance_warning(s: &Session, eff: &CamSetup, op: &CamOperation) -> Option<String> {
    let cut = op.cut()?;
    let frame = work_frame(eff).ok()?;
    let (_, hi) = stock_local(eff, &frame)?;
    let clearance = eval_len(s, &cut.clearance, "clearance").ok()?;
    (cut.from.is_default() && clearance < hi[2] + 1.0e-9)
        .then(|| format!("in the tilted plane the clearance height ({clearance:.1} mm) is not above the stock (its top is at {:.1} mm): the tool can drag through the stock on the way between cuts", hi[2]))
}

/// A tilted plane from a command's `orientation` object: `{angles?: {A: 90, C: "30 deg"} | [{axis, angle}], face?: {body, at,
/// name?}, solution?: 0|1, pivot?: [x, y, z], output?: cartesian|polar, source?: angles|face|untilted}`. A face wins over
/// angles (angles given with a face hold those axes while the others turn to the face).
pub(super) fn read(s: &Session, cmd: &str, v: &Value) -> Result<CamOrientation> {
    let Some(map) = v.as_object() else { return Err(bad(cmd, "`orientation` must be an object (or null for none)")) };
    if let Some(k) = map.keys().find(|k| !["angles", "face", "solution", "pivot", "output", "source", "approach"].contains(&k.as_str())) {
        return Err(bad(cmd, format!("`orientation` has no field `{k}` (angles, face, solution, pivot, output, source, approach)")));
    }
    let angle = |what: &str, v: &Value| -> Result<solidcraft_doc::Expr> {
        match v {
            Value::Number(n) if n.as_f64().is_some_and(|x| x.is_finite() && x.abs() <= 1.0e6) => Ok(solidcraft_doc::Expr::new(format!("{} deg", n))),
            Value::String(t) if !t.trim().is_empty() && t.len() <= 4096 => Ok(solidcraft_doc::Expr::new(t.trim())),
            _ => Err(bad(cmd, format!("{what} must be a number (degrees) or an expression"))),
        }
    };
    let mut out = CamOrientation::default();
    match map.get("angles") {
        None | Some(Value::Null) => {}
        Some(Value::Object(a)) => {
            for (axis, value) in a {
                out.angles.push(solidcraft_doc::machining::CamAxisAngle {
                    axis: axis.to_ascii_uppercase(),
                    angle: angle(&format!("angle {axis}"), value)?,
                });
            }
        }
        Some(Value::Array(list)) => {
            for item in list {
                let axis = str_(item, "axis").ok_or_else(|| bad(cmd, "an angle needs `axis`"))?;
                out.angles.push(solidcraft_doc::machining::CamAxisAngle {
                    axis: axis.to_ascii_uppercase(),
                    angle: angle("angle", item.get("angle").unwrap_or(&Value::Null))?,
                });
            }
        }
        Some(_) => return Err(bad(cmd, "`orientation.angles` must be {A: degrees, …} or [{axis, angle}]")),
    }
    out.angles.sort_by(|a, b| a.axis.cmp(&b.axis));
    if let Some(f) = map.get("face").filter(|f| !f.is_null()) {
        out.face = Some(super::machining_orient::face_pick(s, cmd, f)?);
        out.source = CamOrientationSource::Face;
    }
    match map.get("source").and_then(Value::as_str) {
        None => {}
        Some("angles") if out.face.is_none() => {}
        Some("face") if out.face.is_some() => {}
        Some("untilted") => out = CamOrientation::untilted(),
        Some(other) => return Err(bad(cmd, format!("`orientation.source` `{other}` does not fit the other fields (angles, face or untilted)"))),
    }
    let output = match map.get("output").filter(|o| !o.is_null()).map(|o| o.as_str()) {
        None => None,
        Some(Some("cartesian")) => Some(CamOutput::Cartesian),
        Some(Some("polar")) => Some(CamOutput::Polar),
        Some(_) => return Err(bad(cmd, "`orientation.output` is cartesian or polar")),
    };
    match map.get("approach").filter(|a| !a.is_null()).map(|a| a.as_str()) {
        None => {}
        Some(Some("axial")) => out.approach = CamApproach::Axial,
        Some(Some("radial")) => out.approach = CamApproach::Radial,
        Some(_) => return Err(bad(cmd, "`orientation.approach` is axial or radial")),
    }
    if let Some(n) = map.get("solution") {
        out.solution = match n.as_u64() {
            Some(0) => 0,
            Some(1) => 1,
            _ => return Err(bad(cmd, "`orientation.solution` is 0 or 1")),
        };
    }
    if let Some(p) = map.get("pivot").filter(|p| !p.is_null()) {
        let list = p.as_array().filter(|l| l.len() == 3).ok_or_else(|| bad(cmd, "`orientation.pivot` must be [x, y, z]"))?;
        let e = |i: usize| -> Result<solidcraft_doc::Expr> {
            match &list[i] {
                Value::Number(n) if n.as_f64().is_some_and(|x| x.is_finite() && x.abs() <= 1.0e9) => Ok(solidcraft_doc::Expr::new(format!("{n} mm"))),
                Value::String(t) if !t.trim().is_empty() && t.len() <= 4096 => Ok(solidcraft_doc::Expr::new(t.trim())),
                _ => Err(bad(cmd, "`orientation.pivot` must be numbers (mm) or expressions")),
            }
        };
        out.pivot = Some([e(0)?, e(1)?, e(2)?]);
    }
    if let Some(o) = output {
        out.output = o;
    }
    out.validate().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(out)
}

/// `machining.orientation.from_face`: what a face of the part asks of the rotary axes of the setup's machine.
fn from_face(s: &mut Session, p: &Value) -> Result<Value> {
    face_orientation(s, p)
}

fn face_orientation(s: &Session, p: &Value) -> Result<Value> {
    let cmd = "machining.orientation.from_face";
    let setup_name = str_(p, "setup").map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "`setup` is required"))?;
    let setup = super::machining::live_setup(s, setup_name).map_err(|e| bad(cmd, e))?;
    let face = super::machining_orient::face_pick(s, cmd, p)?;
    let normal = super::machining_orient::face_normal(s, &face).map_err(|e| bad(cmd, e))?;
    let frame = work_frame(&setup).map_err(|e| bad(cmd, e))?;
    let in_setup = to_setup(&frame, normal);
    let mut reply = json!({"face": face, "normal": [normal.x, normal.y, normal.z], "normal_in_setup": in_setup, "solutions": []});
    let machine = match machine_with_axes(&setup) {
        Ok(m) => m,
        Err(e) => {
            reply["note"] = json!(e);
            return Ok(reply);
        }
    };
    let names: Vec<&str> = machine.rotary.names();
    let mut fixed: Vec<Option<f64>> = vec![None; names.len()];
    if let Some(map) = p.get("fixed").filter(|v| !v.is_null()) {
        let map = map.as_object().ok_or_else(|| bad(cmd, "`fixed` is an object {axis: degrees}"))?;
        for (axis, v) in map {
            let i = names.iter().position(|n| n == axis).ok_or_else(|| bad(cmd, format!("the machine has no rotary axis `{axis}`")))?;
            fixed[i] = Some(v.as_f64().filter(|d| d.is_finite()).ok_or_else(|| bad(cmd, format!("`fixed.{axis}` must be a number of degrees")))?);
        }
    }
    let found = kin::solve_fixed(&machine.rotary.chain(), in_setup, &fixed).map_err(|e| bad(cmd, e.to_string()))?;
    reply["solutions"] = json!(
        found
            .iter()
            .map(|f| json!({
                "angles": names.iter().zip(&f.angles).map(|(n, a)| json!({"axis": n, "degrees": a})).collect::<Vec<_>>(),
                "within_limits": f.within_limits, "singular": f.singular,
            }))
            .collect::<Vec<_>>()
    );
    if found.is_empty() {
        reply["note"] = json!("the rotary axes cannot turn the tool to that face");
    }
    if let Some(at) = p.get("at").and_then(vec3) {
        reply["at"] = json!([at.x, at.y, at.z]);
    }
    Ok(reply)
}

/// [`from_face`] for a window: the same reply, the error as text.
pub fn orientation_from_face(s: &Session, p: &Value) -> std::result::Result<Value, String> {
    face_orientation(s, p).map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(s: &mut Session, id: &str, p: Value) -> Value {
        match s.execute(id, &p) {
            Ok(v) => v,
            Err(e) => panic!("{id} {p}: {e}"),
        }
    }

    const POSTS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/machining/posts");

    /// A 40 x 30 x 10 block, a 6 mm tool and a mill with an A table (about +X, within 120 degrees).
    fn mill() -> Session {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 30, "height": 10, "body_name": "Block"}));
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 1}),
        );
        // The machine list is the test run's own (never the user's).
        run(
            &mut s,
            "machining.machines.save",
            json!({"id": "mini", "name": "Minimill", "post": "linuxcnc", "rotary": {"positioned": true, "fourth": true, "axes": [{"name": "A", "direction": "x", "kind": "table", "min": -120, "max": 120}]}}),
        );
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Top", "machine": "mini", "work_origin": [0, 0, 10], "stock": {"min": [0, 0, 0], "max": [40, 30, 10]}}),
        );
        s
    }

    fn lines(code: &str) -> Vec<&str> {
        code.lines().collect()
    }

    /// The face of the part decides the angle: the +Y face asks for A -90 (a derived value: the tool axis +Y is the
    /// tool's +Z turned about +X by -90 degrees); the top face asks for none; a face the axes cannot reach says so.
    #[test]
    fn a_face_gives_the_angle_of_the_machines_axis() {
        let mut s = mill();
        let side = run(&mut s, "machining.orientation.from_face", json!({"setup": "Top", "body": "Block", "at": [20, 30, 5]}));
        assert_eq!(side["normal_in_setup"], json!([0.0, 1.0, 0.0]), "{side}");
        let first = &side["solutions"][0];
        assert!((first["angles"][0]["degrees"].as_f64().unwrap() + 90.0).abs() < 1e-9 && first["within_limits"] == json!(true), "{side}");
        assert_eq!(side["solutions"].as_array().unwrap().len(), 1, "a 4th axis has one way");
        let top = run(&mut s, "machining.orientation.from_face", json!({"setup": "Top", "body": "Block", "at": [20, 15, 10]}));
        assert!(top["solutions"][0]["angles"][0]["degrees"].as_f64().unwrap().abs() < 1e-9, "{top}");
        // The face a table about X cannot turn up (the -X face needs a turn about Y or Z): no way, and a note.
        let none = run(&mut s, "machining.orientation.from_face", json!({"setup": "Top", "body": "Block", "at": [0, 15, 5]}));
        assert!(none["solutions"].as_array().unwrap().is_empty() && none["note"].is_string(), "{none}");
        // A setup without a machine with rotary axes explains instead of failing.
        run(&mut s, "machining.setup", json!({"name": "Plain", "machine": null, "work_origin": [0, 0, 10]}));
        let plain = run(&mut s, "machining.orientation.from_face", json!({"setup": "Plain", "body": "Block", "at": [20, 30, 5]}));
        assert!(plain["solutions"].as_array().unwrap().is_empty() && plain["note"].is_string(), "{plain}");
    }

    /// A machine with three rotary axes (C table about Z, A table about X, B head about Y) and one with a swivel at 45
    /// degrees: the angles of a face come out per axis name, the third axis is held, and an oblique axis is accepted.
    /// Derived: with C held at 0, R_A(a) R_B(b) z = (sin b, -cos b sin a, cos b cos a); the +Y face (0, 1, 0) needs
    /// sin b = 0 and cos b sin a = -1: (a, b) = (-90, 0) or (90, 180).
    #[test]
    fn a_machine_with_three_free_axes_holds_one_and_names_its_axes_freely() {
        let mut s = mill();
        run(
            &mut s,
            "machining.machines.save",
            json!({"id": "tri", "name": "Tri", "post": "linuxcnc", "rotary": {"positioned": true, "fourth": true, "simultaneous": true, "tcp": true, "axes": [
                {"name": "C", "direction": "z", "kind": "table", "endless": true},
                {"name": "A", "direction": [1, 0, 0], "kind": "table", "offset": [0, 0, -20]},
                {"name": "B", "direction": "y", "kind": "head"}]}}),
        );
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Tri", "machine": "tri", "work_origin": [0, 0, 10], "stock": {"min": [0, 0, 0], "max": [40, 30, 10]}}),
        );
        let at = json!({"setup": "Tri", "body": "Block", "at": [20, 30, 5]});
        assert!(s.execute("machining.orientation.from_face", &at).is_err(), "three free axes cannot be solved");
        let mut held = at.clone();
        held["fixed"] = json!({"C": 0});
        let r = run(&mut s, "machining.orientation.from_face", held);
        let sols = r["solutions"].as_array().unwrap();
        assert_eq!(sols.len(), 2, "{r}");
        let angle =
            |sol: &Value, axis: &str| sol["angles"].as_array().unwrap().iter().find(|a| a["axis"] == axis).unwrap()["degrees"].as_f64().unwrap();
        assert!(angle(&sols[0], "C").abs() < 1e-9 && (angle(&sols[0], "A") + 90.0).abs() < 1e-9 && angle(&sols[0], "B").abs() < 1e-9, "{r}");
        assert!((angle(&sols[1], "A") - 90.0).abs() < 1e-9 && (angle(&sols[1], "B").abs() - 180.0).abs() < 1e-9, "{r}");
        let mut bad = at.clone();
        bad["fixed"] = json!({"Q": 1});
        assert!(s.execute("machining.orientation.from_face", &bad).is_err());
        // An axis name the post would take for something else is refused when the machine is saved.
        assert!(
            s.execute(
                "machining.machines.save",
                &json!({"id": "bad", "name": "Bad", "rotary": {"positioned": true, "axes": [{"name": "X", "direction": "x"}]}})
            )
            .is_err()
        );
        assert!(
            s.execute(
                "machining.machines.save",
                &json!({"id": "bad", "name": "Bad", "rotary": {"positioned": true, "axes": [{"name": "A", "direction": [0, 0, 0]}]}})
            )
            .is_err()
        );
    }

    /// Polar output (X/C) is a field of the operation's orientation: refused for a machine that cannot do it, kept for one
    /// that can (also upright), shown to the post as `output`. A milling machine writes its rotary axes as tilt angles: the conversion to a
    /// radial and a rotary axis exists for the end face of a lathe with driven tools only (machining_mill_turn), so the planner says that here.
    #[test]
    fn polar_output_needs_a_machine_that_can_and_is_kept_with_the_operation() {
        let mut s = mill();
        let outer = json!([[2, 2], [38, 2], [38, 8], [2, 8]]);
        let op = |s: &mut Session, setup: &str, name: &str, orientation: Value| {
            s.execute("machining.op.contour", &json!({"setup": setup, "name": name, "tool": 1, "outer": outer, "side": "on", "bottom": -1, "stepdown": 1, "orientation": orientation}))
        };
        let err = op(&mut s, "Top", "P", json!({"angles": {"A": -90}, "output": "polar"})).unwrap_err().to_string();
        assert!(err.contains("polar"), "{err}");
        assert!(
            op(&mut s, "Top", "U", json!({"source": "untilted", "output": "polar"})).is_err(),
            "upright polar is refused too on a machine that cannot"
        );
        run(
            &mut s,
            "machining.machines.save",
            json!({"id": "turnmill", "name": "Turnmill", "post": "linuxcnc", "rotary": {"positioned": true, "fourth": true, "polar": true, "axes": [{"name": "A", "direction": "x", "kind": "table", "min": -120, "max": 120}]}}),
        );
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Pol", "machine": "turnmill", "work_origin": [0, 0, 10], "stock": {"min": [0, 0, 0], "max": [40, 30, 10]}}),
        );
        let r = op(&mut s, "Pol", "P", json!({"angles": {"A": -90}, "output": "polar"})).unwrap();
        assert!(
            r.to_string().contains("polar output") && r.to_string().contains("lathe with driven tools"),
            "the planner says where the conversion is made: {r}"
        );
        assert!(op(&mut s, "Pol", "U", json!({"source": "untilted", "output": "polar"})).is_ok());
        let saved = serde_json::to_value(s.doc.machining.setup("Pol").unwrap()).unwrap();
        assert!(saved.to_string().contains("\"output\":\"polar\""), "{saved}");
        assert!(op(&mut s, "Pol", "X", json!({"angles": {"A": -90}, "output": "elliptic"})).is_err());
    }

    /// The decisive run: an upright cut, one in the plane of the +Y face, and an upright one again. The program turns
    /// the A table only between them, retracts first, and goes back to A0; the read-back accepts it.
    #[test]
    fn an_operation_on_the_side_face_turns_the_table_and_back() {
        let mut s = mill();
        // In the tilted plane the +Y face is the stock's top at z 30 (the part is 10 deep there, y 0 to 10): 1 mm into it.
        let outline = json!([[2, 2], [38, 2], [38, 8], [2, 8]]);
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Top", "name": "Upright", "tool": 1, "outer": [[2, 2], [38, 2], [38, 28], [2, 28]], "side": "on", "bottom": -1, "stepdown": 1}),
        );
        let reply = run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Top", "name": "Side", "tool": 1, "outer": outline, "side": "on", "top": 30, "bottom": 29, "clearance": 40, "retract": 35, "stepdown": 1, "orientation": {"face": {"body": "Block", "at": [20, 30, 5]}}}),
        );
        assert!(reply["error"].is_null(), "{reply}");
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Top", "name": "Upright again", "tool": 1, "outer": [[4, 4], [36, 4], [36, 26], [4, 26]], "side": "on", "bottom": -2, "stepdown": 1}),
        );
        let posted = run(&mut s, "machining.post", json!({"setup": "Top", "posts_dir": POSTS}));
        let code = posted["code"].as_str().unwrap();
        let all = lines(code);
        let angle_lines: Vec<usize> =
            all.iter().enumerate().filter(|(_, l)| l.starts_with("G0 A") || l.starts_with("G0 A-")).map(|(i, _)| i).collect();
        assert_eq!(angle_lines.len(), 2, "A turns once and returns once:\n{code}");
        assert!(all[angle_lines[0]].contains("A-90"), "{code}");
        assert!(all[angle_lines[1]].contains("A0"), "{code}");
        for i in &angle_lines {
            assert!(all[i - 1].contains("G53"), "retract before turning the table:\n{code}");
        }
        // Nothing before the first turn mentions an angle word: the upright operation is unchanged.
        assert!(
            !all[..angle_lines[0]].iter().any(|l| l
                .split_whitespace()
                .any(|w| w.starts_with('A') && w.len() > 1 && w[1..].chars().all(|c| c.is_ascii_digit() || c == '-' || c == '.'))),
            "{code}"
        );
        assert_eq!(posted["readback"]["within"], json!(true), "{posted}");
        // The shown toolpath of the tilted operation says how it is tilted and that its material removal is simulated (with the tilted tool axis).
        let shown = run(&mut s, "machining.toolpaths", json!({"setup": "Top"}));
        assert!(shown["operations"][0]["tilt"].is_null() && shown["operations"][2]["tilt"].is_null(), "{shown}");
        assert_eq!(shown["operations"][1]["tilt"]["simulated"], json!(true), "{shown}");
        assert!((shown["operations"][1]["tilt"]["angles"][0]["degrees"].as_f64().unwrap() + 90.0).abs() < 1e-9, "{shown}");
        // An upright program through the same machine has no angle words at all.
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Flat", "machine": "mini", "work_origin": [0, 0, 10], "stock": {"min": [0, 0, 0], "max": [40, 30, 10]}}),
        );
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Flat", "name": "Upright", "tool": 1, "outer": [[2, 2], [38, 2], [38, 28], [2, 28]], "side": "on", "bottom": -1, "stepdown": 1}),
        );
        let flat = run(&mut s, "machining.post", json!({"setup": "Flat", "posts_dir": POSTS}));
        assert!(!flat["code"].as_str().unwrap().contains("G53"), "{flat}");
    }

    /// The setup's default orientation applies to operations without their own, `null` overrides it, and angles
    /// beyond the machine's travel are refused with the axis named.
    #[test]
    fn the_setup_default_is_inherited_overridden_and_the_travel_is_checked() {
        let mut s = mill();
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Top", "machine": "mini", "work_origin": [0, 0, 10], "stock": {"min": [0, 0, 0], "max": [40, 30, 10]}, "default_orientation": {"angles": {"A": -90}}}),
        );
        let first = run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Top", "name": "Inherits", "tool": 1, "outer": [[2, 2], [38, 2], [38, 8], [2, 8]], "side": "on", "top": 30, "bottom": 29, "clearance": 40, "retract": 35, "stepdown": 1}),
        );
        assert!(first["error"].is_null(), "{first}");
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Top", "name": "Upright", "tool": 1, "outer": [[2, 2], [38, 2], [38, 28], [2, 28]], "side": "on", "bottom": -1, "stepdown": 1, "orientation": null}),
        );
        let shown = run(&mut s, "machining.toolpaths", json!({"setup": "Top"}));
        assert_eq!(shown["operations"][0]["tilt"]["simulated"], json!(true), "{shown}");
        assert!(shown["operations"][1]["tilt"].is_null(), "{shown}");
        let err = s.execute("machining.op.contour", &json!({"setup": "Top", "name": "Far", "tool": 1, "outer": [[2, 2], [38, 2], [38, 28]], "side": "on", "bottom": -1, "orientation": {"angles": {"A": 150}}})).unwrap_err().to_string();
        assert!(err.contains('A') && (err.contains("travel") || err.contains("limit")), "{err}");
        // A machine without rotary axes refuses any tilt.
        run(&mut s, "machining.setup", json!({"name": "Plain", "machine": null, "work_origin": [0, 0, 10]}));
        assert!(s.execute("machining.op.contour", &json!({"setup": "Plain", "name": "No axes", "tool": 1, "outer": [[2, 2], [38, 2], [38, 28]], "side": "on", "bottom": -1, "orientation": {"angles": {"A": 30}}})).is_err());
    }

    /// Hostile `orientation` values are errors, never panics.
    #[test]
    fn hostile_orientations_are_errors() {
        let mut s = mill();
        let base = json!({"setup": "Top", "name": "H", "tool": 1, "outer": [[2, 2], [38, 2], [38, 28]], "side": "on", "bottom": -1});
        for bad in [
            json!(3),
            json!("A"),
            json!([]),
            json!({"angles": 5}),
            json!({"angles": {"A": "x +"}}),
            json!({"angles": {"A": 1e300}}),
            json!({"angles": {"Q": 10}}),
            json!({"angles": {"A": 10, "B": 10, "C": 10}}),
            json!({"face": {"body": "nope", "at": [0, 0, 0]}}),
            json!({"face": 7}),
            json!({"solution": 5}),
            json!({"solution": -1}),
            json!({"pivot": [1, 2]}),
            json!({"pivot": ["a", 0, 0]}),
            json!({"source": "face"}),
            json!({"unknown": true}),
            json!({"angles": {"A": f64::NAN}}),
        ] {
            let mut p = base.clone();
            p["orientation"] = bad.clone();
            let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| s.execute("machining.op.contour", &p)));
            assert!(outcome.is_ok(), "panicked on {bad}");
        }
        for at in [json!([0, 0]), json!("x"), json!([1e300, 0, 0]), json!(null)] {
            let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                s.execute("machining.orientation.from_face", &json!({"setup": "Top", "body": "Block", "at": at}))
            }));
            assert!(r.is_ok(), "panicked on {at}");
        }
    }
}
