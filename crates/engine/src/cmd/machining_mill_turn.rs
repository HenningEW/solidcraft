//! Milling operations on a lathe with driven tools: the normal milling operations (contour, pocket, drilling, …) of a setup whose
//! machine mills with driven tools work in a plane of the turned workpiece, and the program gets them as the paths of a driven tool.
//!
//! The operation's `orientation` says where its plane lies: the end face (default; `angles: {C: …}` indexes it), a side plane at a C
//! angle (`approach: radial`), or the plane of a planar face of the part (its normal along the axis: the end face; radial: a side plane).
//! `output: polar` writes the end face as a radius and a C angle (the machine must be able to), otherwise X and Y go to the post (the
//! control converts) where the machine can, else this converts. The planning is the strategies' own, in a copy of the setup whose work
//! frame is that plane; [`finish`] turns the finished plane path into the driven path (see `solidcraft_machining::mill_turn`). The
//! material removal of these operations is not simulated.

use serde_json::{Value, json};
use solidcraft_doc::machining::{CamApproach, CamOperation, CamOrientation, CamOrientationSource, CamOutput, CamSetup, StockBox, WcsOrientationMode};
use solidcraft_machining::mill_turn::{self, FaceOutput, Place, Stock};
use solidcraft_machining::turn_driven::{check_speed, permit};
use solidcraft_machining::{DrivenWork, Machine, Orientation, PathOutput, RotaryKind, TiltAxis, Toolpath};

use super::machining::{WorkFrame, eval_len, work_frame};
use super::machining_machines::for_setup;
use super::machining_tilt::{t_setup, tilted_frame, to_setup};
use super::machining_turn::turn_geometry;
use crate::Session;

/// How closely the polar path follows the true one (mm).
const POLAR_TOLERANCE: f64 = 0.005;

/// The machine of `setup` when it mills with driven tools (a lathe): its milling operations are driven-tool operations.
pub(super) fn applies(setup: &CamSetup) -> Option<Machine> {
    for_setup(setup).filter(Machine::mills_with_driven_tools)
}

/// What is known of the stock of the setup.
struct Held {
    stock: Stock,
    chuck_at_max_z: bool,
    z0: f64,
    z1: f64,
    r1: f64,
    warnings: Vec<String>,
}

fn held(s: &Session, setup: &CamSetup, clearance: f64) -> std::result::Result<Held, String> {
    let geo = turn_geometry(s, setup, None)?;
    let (_, rect) =
        geo.stock.ok_or("the setup has no stock the turning profile can use: define a cylinder or tube stock (or a box) with machining.setup")?;
    let (free, chuck_at_max_z) = match &setup.workholding {
        Some(hold) => {
            let free = hold.free(&rect).ok_or("the holder takes hold of the whole stock: nothing is left to cut")?;
            (free, hold.end == solidcraft_machining::workholding::HoldEnd::Max)
        }
        None => ((rect.z0, rect.z1), false),
    };
    let z_face = if chuck_at_max_z { rect.z0 } else { rect.z1 };
    let height = clearance.max(1.0);
    let stock = Stock { r0: rect.r0, r1: rect.r1, free, z_face, safe_radius: rect.r1 + height, safe_height: height };
    Ok(Held { stock, chuck_at_max_z, z0: rect.z0, z1: rect.z1, r1: rect.r1, warnings: geo.warnings })
}

/// The clearance of an operation (mm); 5 for one that has none.
fn clearance_of(s: &Session, op: Option<&CamOperation>) -> f64 {
    op.and_then(CamOperation::cut).and_then(|c| eval_len(s, &c.clearance, "clearance").ok()).filter(|v| v.is_finite() && *v >= 0.0).unwrap_or(5.0)
}

fn angle_of(s: &Session, o: &CamOrientation, machine: &Machine) -> std::result::Result<f64, String> {
    let spin = machine.spin_axis().ok_or_else(|| format!("machine `{}` has no C axis", machine.name))?;
    let mut c = 0.0;
    for a in &o.angles {
        if a.axis != spin {
            return Err(format!("machine `{}` turns the workpiece about {spin} only: no angle for axis {}", machine.name, a.axis));
        }
        c = s.doc.eval(a.angle.as_str(), solidcraft_doc::expr::Kind::Angle).map(f64::to_degrees).map_err(|e| format!("angle {}: {e}", a.axis))?;
    }
    if !c.is_finite() || c.abs() > 1.0e6 {
        return Err("the C angle must be a finite number of degrees".into());
    }
    Ok(c)
}

/// The place `o` names on the workpiece of `held`, and the output.
fn place_of(
    s: &Session,
    setup: &CamSetup,
    machine: &Machine,
    o: Option<&CamOrientation>,
    held: &Held,
    notes: &mut Vec<String>,
) -> std::result::Result<(Place, FaceOutput), String> {
    let out = if held.chuck_at_max_z { -1.0 } else { 1.0 };
    let default = CamOrientation::untilted();
    let o = o.unwrap_or(&default);
    let place = match o.source {
        CamOrientationSource::Face => {
            let face = o.face.as_ref().ok_or("a plane from a face needs the face")?;
            if !o.angles.is_empty() {
                return Err("a plane from a face is not combined with a C angle".into());
            }
            let n = super::machining_orient::face_normal(s, face)?;
            let frame = work_frame(setup)?;
            mill_turn::place_of_normal(to_setup(&frame, n), held.chuck_at_max_z).map_err(|e| e.to_string())?
        }
        CamOrientationSource::Angles | CamOrientationSource::Untilted => {
            let c = if o.source == CamOrientationSource::Angles { angle_of(s, o, machine)? } else { 0.0 };
            match o.approach {
                CamApproach::Axial => Place::Face { c, out },
                CamApproach::Radial => Place::Side { c },
            }
        }
    };
    let how = match (o.output, place) {
        (CamOutput::Polar, Place::Face { .. }) => {
            if !machine.can_polar() {
                return Err(format!(
                    "polar output needs a machine that can do it: machine `{}` does not (tick polar in the machine window; it needs a C axis)",
                    machine.name
                ));
            }
            FaceOutput::Polar
        }
        (CamOutput::Polar, Place::Side { .. }) => {
            notes.push("polar output has no meaning on a side plane (the tool works at one C angle): ignored".into());
            FaceOutput::Cartesian
        }
        // A side plane is written the same either way.
        (CamOutput::Cartesian, Place::Side { .. }) => FaceOutput::Cartesian,
        // The machine converts where it can; else it is converted here.
        (CamOutput::Cartesian, _) if machine.can_polar() => FaceOutput::Cartesian,
        (CamOutput::Cartesian, _) => {
            notes.push("this machine has no polar interpolation: the end face is written as a radius and a C angle (converted by SolidCraft)".into());
            FaceOutput::Polar
        }
    };
    Ok((place, how))
}

/// The plane of `place` as the carrier of what [`finish`] needs: the frame (setup coordinates), the C angle as the one axis, the output.
fn carrier(place: Place, machine: &Machine, z_face: f64, how: FaceOutput) -> Orientation {
    let frame = mill_turn::frame_of(place, z_face);
    let c = match place {
        Place::Face { c, .. } | Place::Side { c } => c,
    };
    Orientation {
        axes: vec![TiltAxis {
            name: machine.spin_axis().unwrap_or_else(|| "C".to_owned()),
            degrees: c,
            direction: [0.0, 0.0, 1.0],
            kind: RotaryKind::Table,
        }],
        tool_axis: frame.z,
        frame: [frame.x, frame.y, frame.z],
        origin: frame.origin,
        pivot: [0.0; 3],
        output: if how == FaceOutput::Polar { PathOutput::Polar } else { PathOutput::Cartesian },
    }
}

/// The setup the operation is planned in (the plane as work frame, the stock as a box in it), the carrier and what to tell.
/// Errors name the reason.
pub(super) fn plan(s: &Session, setup: &CamSetup, own: Option<&CamOrientation>) -> std::result::Result<(CamSetup, Orientation, Vec<String>), String> {
    let machine = applies(setup).ok_or("the setup's machine does not mill with driven tools")?;
    let o = own.or(setup.default_orientation.as_ref());
    let held = held(s, setup, 5.0)?;
    let mut notes: Vec<String> = Vec::new();
    let (place, how) = place_of(s, setup, &machine, o, &held, &mut notes)?;
    let tilt = carrier(place, &machine, held.stock.z_face, how);
    let base: WorkFrame = work_frame(setup)?;
    let mut eff = t_setup(setup, &base, &tilted_frame(&base, &tilt));
    // The stock as a box in the plane: a cylinder's box. On the end face the plane is square to the axis; on a side plane Z' is the radius.
    let (r, depth) = (held.r1, held.z1 - held.z0);
    let (lo, hi): ([f64; 3], [f64; 3]) = match place {
        Place::Face { .. } => ([-r, -r, -depth], [r, r, 0.0]),
        Place::Side { .. } => ([-held.z1, -r, -r], [-held.z0, r, r]),
    };
    eff.stock = Some(StockBox { min: lo, max: hi });
    eff.wcs_orientation = WcsOrientationMode::ZAndX;
    notes.extend(held.warnings.iter().filter(|w| w.contains("hull")).cloned());
    Ok((eff, tilt, notes))
}

/// A finished operation as a driven tool's.
pub(super) struct Converted {
    pub(super) path: Toolpath,
    pub(super) shown: Toolpath,
    pub(super) work: DrivenWork,
    pub(super) rpm: f64,
    pub(super) warnings: Vec<String>,
    pub(super) info: Value,
}

/// Turns the plane path of `op` (planned in the setup [`plan`] made, `rpm` the tool's speed) into the path of the driven tool.
pub(super) fn finish(
    s: &Session,
    setup: &CamSetup,
    op: &CamOperation,
    plane: &Toolpath,
    rpm: f64,
    tilt: &Orientation,
) -> std::result::Result<Converted, String> {
    let machine = applies(setup).ok_or("the setup's machine does not mill with driven tools")?;
    let tool = s.doc.machining.tool(op.tool()).ok_or_else(|| format!("there is no tool {}", op.tool()))?;
    permit(tool, Some(&machine), 0.0).map_err(|e| e.to_string())?;
    check_speed(rpm, Some(&machine)).map_err(|e| e.to_string())?;
    let held = held(s, setup, clearance_of(s, Some(op)))?;
    let c = tilt.axes.first().map_or(0.0, |a| a.degrees);
    let radial = tilt.frame[2][2].abs() < 0.5;
    let mut warnings = Vec::new();
    let (driven, mode_key) = if radial {
        let out = if held.chuck_at_max_z { -1.0 } else { 1.0 };
        (mill_turn::side_to_driven(plane, c, &held.stock, held.stock.z_face + out * held.stock.safe_height).map_err(|e| e.to_string())?, "side")
    } else {
        let frame = mill_turn::PlaneFrame { x: tilt.frame[0], y: tilt.frame[1], z: tilt.frame[2], origin: tilt.origin };
        let how = if tilt.output == PathOutput::Polar { FaceOutput::Polar } else { FaceOutput::Cartesian };
        let range = machine.rotary.axes.iter().find(|a| Some(&a.name) == machine.spin_axis().as_ref()).filter(|a| !a.endless).map(|a| (a.min, a.max));
        (mill_turn::face_to_driven(plane, &frame, how, &held.stock, range, POLAR_TOLERANCE).map_err(|e| e.to_string())?, "face")
    };
    warnings.extend(driven.warnings.iter().cloned());
    warnings.push("driven-tool milling: the material removal is not simulated, and the clearance to the turret and the chuck is not checked".into());
    let info = json!({"mode": driven.work.mode.key(), "plane": mode_key, "c": c, "rpm": rpm, "simulated": false});
    Ok(Converted { path: driven.path, shown: driven.shown, work: driven.work, rpm, warnings, info })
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

    fn fails(s: &mut Session, id: &str, p: Value) -> String {
        match s.execute(id, &p) {
            Ok(v) => panic!("{id} {p} should fail: {v}"),
            Err(e) => e.to_string(),
        }
    }

    /// The Ø25 / Ø40 shaft in a Ø44 stock (the free end at z 1, held from -80 to -60), a lathe with driven tools and a C axis
    /// (`polar`: its control also interpolates X and C), a driven end mill (7), an end mill of the spindle line (9).
    fn lathe(polar: bool, driven: bool) -> Session {
        let mut s = Session::default();
        run(&mut s, "sketch.create", json!({"plane": {"origin": [0, 0, 0], "x_dir": [1, 0, 0], "y_dir": [0, 0, 1]}}));
        run(&mut s, "sketch.line", json!({"points": [[0, 0], [12.5, 0], [12.5, -20], [20, -20], [20, -50], [0, -50]], "closed": true}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.revolve", json!({"axis": "Z", "angle": "360 deg", "body_name": "Shaft"}));
        let mut machine = json!({"id": if polar { "live-polar" } else if driven { "live" } else { "live-plain" }, "name": "Live", "post": "haas-lathe", "technologies": {"turning": true}, "lathe": {"driven_tools": driven, "c_axis": true, "constant_surface_speed": true, "css_rpm_limit": 3000, "turrets": 1, "stations_per_turret": 12}});
        if polar {
            machine["rotary"] = json!({"positioned": true, "polar": true, "axes": [{"name": "C", "direction": "z", "kind": "table", "endless": true, "min": -360, "max": 360}]});
        }
        run(&mut s, "machining.machines.save", machine);
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Turn", "machine": if polar { "live-polar" } else if driven { "live" } else { "live-plain" }, "stock_spec": {"kind": "relative_cylinder", "radial_offset": 2, "front_offset": 1, "back_offset": 30, "round_up": 0},
                   "workholding": {"kind": "chuck", "end": "min", "length": 20, "diameter": 100, "body_length": 30}}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 7, "kind": "flat_endmill", "diameter": 4, "flute_length": 12, "flutes": 2, "spindle_rpm": 6000, "feed": 400, "plunge_feed": 100, "driven": true, "station": 7}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 9, "kind": "flat_endmill", "diameter": 4, "flute_length": 12, "flutes": 2, "spindle_rpm": 6000, "feed": 400, "plunge_feed": 100}),
        );
        s
    }

    fn square(tool: u32, orientation: Option<Value>) -> Value {
        let mut p = json!({"setup": "Turn", "name": "Sq", "tool": tool, "outer": [[5, 5], [10, 5], [10, 10], [5, 10]], "side": "on", "bottom": -3, "stepdown": 3});
        if let Some(o) = orientation {
            p["orientation"] = o;
        }
        p
    }

    /// The C words of the lines of a program text (not its comments).
    fn c_words(text: &str) -> Vec<f64> {
        text.lines()
            .filter(|l| !l.starts_with('(') && !l.starts_with(';'))
            .filter_map(|l| l.split_whitespace().find_map(|w| w.strip_prefix('C')).and_then(|v| v.trim_end_matches('.').parse::<f64>().ok()))
            .collect()
    }

    /// A contour of a square in the first quadrant (X and Y from 5 to 10) on the end face of a lathe that cannot interpolate X and C
    /// itself: the program holds radius, C and Z. Every point of the square is at C between atan2(5, 10) = 26.57 and atan2(10, 5) = 63.43
    /// degrees (a lead-in or an overrun leaves the quadrant never), at a radius from 7.07 to 14.14 mm.
    #[test]
    fn a_contour_on_the_end_face_is_written_as_radius_and_angle_where_the_machine_cannot_interpolate() {
        let mut s = lathe(false, true);
        let made = run(&mut s, "machining.op.contour", square(7, None));
        assert!(made.to_string().contains("radius and a C angle"), "the note says SolidCraft converts: {made}");
        let t = run(&mut s, "machining.toolpaths", json!({"setup": "Turn"}));
        let op = &t["operations"][0];
        assert!(op.get("error").is_none(), "{op}");
        assert_eq!((op["mill_turn"]["mode"].as_str(), op["mill_turn"]["simulated"].as_bool()), (Some("polar"), Some(false)), "{op}");
        let post = run(&mut s, "machining.post", json!({"setup": "Turn", "post": "haas-lathe"}));
        let text = post["code"].as_str().unwrap();
        assert!(text.lines().any(|l| l == "P6000 M133") && !text.contains("G112"), "{text}");
        let angles = c_words(text);
        assert!(angles.len() > 8, "the square is cut into many short pieces: {text}");
        assert!(angles.iter().all(|c| *c > 0.0 && *c < 90.0), "{angles:?}");
    }

    /// The same contour on a machine whose control converts: X and Y are written (D7 face mode); asked for polar output it is converted here.
    #[test]
    fn a_machine_that_can_polar_writes_the_face_cartesian_unless_polar_output_is_asked() {
        let mut s = lathe(true, true);
        run(&mut s, "machining.op.contour", square(7, None));
        let t = run(&mut s, "machining.toolpaths", json!({"setup": "Turn"}));
        assert_eq!(t["operations"][0]["mill_turn"]["mode"], "face", "{t}");
        let text = run(&mut s, "machining.post", json!({"setup": "Turn", "post": "haas-lathe"}))["code"].as_str().unwrap().to_owned();
        assert!(text.lines().any(|l| l == "G112") && text.lines().any(|l| l == "G113"), "{text}");
        run(&mut s, "machining.op.remove", json!({"setup": "Turn", "name": "Sq"}));
        run(&mut s, "machining.op.contour", square(7, Some(json!({"output": "polar"}))));
        let t = run(&mut s, "machining.toolpaths", json!({"setup": "Turn"}));
        assert_eq!(t["operations"][0]["mill_turn"]["mode"], "polar", "{t}");
        let text = run(&mut s, "machining.post", json!({"setup": "Turn", "post": "haas-lathe"}))["code"].as_str().unwrap().to_owned();
        assert!(!text.contains("G112") && c_words(&text).iter().all(|c| *c > 0.0 && *c < 90.0), "{text}");
    }

    /// What cannot be done is refused when the operation is made, with the reason.
    #[test]
    fn what_the_machine_the_tool_or_the_plane_cannot_do_is_refused() {
        let mut s = lathe(false, true);
        assert!(fails(&mut s, "machining.op.contour", square(9, None)).contains("not a driven tool"));
        assert!(fails(&mut s, "machining.op.contour", square(7, Some(json!({"output": "polar"})))).contains("polar output needs a machine"));
        // A side plane reaches the centre line of the surface only: a square beside it needs a Y axis.
        let e = fails(&mut s, "machining.op.contour", square(7, Some(json!({"angles": {"C": 90}, "approach": "radial"}))));
        assert!(e.contains("Y axis"), "{e}");
        assert!(fails(&mut s, "machining.op.contour", square(7, Some(json!({"angles": {"A": 90}})))).contains("only"));
        assert!(fails(&mut s, "machining.op.contour", square(7, Some(json!({"approach": "sideways"})))).contains("axial or radial"));
        let mut plain = lathe(false, false);
        assert!(fails(&mut plain, "machining.op.contour", square(7, None)).contains("cannot mill"));
    }
}
