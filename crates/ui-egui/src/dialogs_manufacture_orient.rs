//! The Orientation tab of a milling operation window: the tilted plane (3+2) the operation works in.
//! The tab is there only when the setup's machine has rotary axes. The operation takes the setup's
//! default, works upright, works at typed angles, or follows a face of the part that is clicked in
//! the view (the tool then points out of the face, and the window shows the angles that do it; with
//! two rotary axes there are two ways, and the window offers both). The angles are for the machine's
//! axes, in the order the machine lists them. `machining.orientation.from_face` finds the angles
//! of a face; the operation commands take `orientation` and plan the path in the tilted plane.

use crate::SolveApp;
use crate::dialogs::tool_body::ToolBody;
use crate::dialogs_manufacture::{Operation, picked};
use crate::selection::{PLANAR_FACES, SelInput};
use crate::tool_form::Field;
use serde_json::{Value, json};
use solidcraft_engine::doc::machining::{CamApproach, CamOrientation, CamOrientationSource, CamOutput};
use solidcraft_machining::{RotaryCaps, kinematics};

/// The face input's label.
const FACE_LABEL: &str = "manufacture.orient.face";

/// Which way the operation's plane comes: an index into [`MODES`].
const SETUP: usize = 0;
const UPRIGHT: usize = 1;
const ANGLES: usize = 2;
const FACE: usize = 3;

/// The pick of the face the tool follows.
pub(crate) fn input() -> SelInput {
    SelInput::new(FACE_LABEL, PLANAR_FACES, false)
}

/// What the Orientation tab holds.
#[derive(Clone, Debug, Default)]
pub(crate) struct OrientUi {
    /// An index into as the setup, upright, angles, face.
    pub mode: usize,
    /// The angle typed for each rotary axis: its name and the text.
    pub angles: Vec<(String, String)>,
    /// Which of the (up to two) ways to a face is taken.
    pub solution: usize,
    /// Polar output (radial and rotary axis) instead of cartesian; only for a machine that can.
    pub polar: bool,
    /// A lathe with driven tools: 0 the end face, 1 a side plane (the tool along a radius).
    pub radial: usize,
    /// What `machining.orientation.from_face` last answered, and for which picks.
    asked: Option<(String, Result<Value, String>)>,
}

impl OrientUi {
    /// The tab as an edited operation holds it.
    pub(crate) fn of(o: Option<&CamOrientation>) -> OrientUi {
        let Some(o) = o else { return OrientUi::default() };
        let mode = match o.source {
            CamOrientationSource::Untilted => UPRIGHT,
            CamOrientationSource::Face => FACE,
            CamOrientationSource::Angles => ANGLES,
        };
        OrientUi {
            mode,
            angles: o.angles.iter().map(|a| (a.axis.clone(), a.angle.as_str().to_owned())).collect(),
            solution: usize::from(o.solution),
            polar: o.output == CamOutput::Polar,
            radial: usize::from(o.approach == CamApproach::Radial),
            asked: None,
        }
    }

    /// The face pick is what the operation follows.
    pub(crate) fn picks_face(&self) -> bool {
        self.mode == FACE
    }

    /// One angle per axis of the machine, keeping what was typed for an axis of the same name.
    fn sync(&mut self, names: &[String]) {
        let old = std::mem::take(&mut self.angles);
        self.angles =
            names.iter().map(|n| (n.clone(), old.iter().find(|(o, _)| o == n).map_or_else(|| "0 deg".to_owned(), |(_, t)| t.clone()))).collect();
    }
}

/// The rotary axes of the machine of the operation's setup, as the machine file lists them.
fn caps(app: &SolveApp, c: &Operation) -> Option<RotaryCaps> {
    let id = c.setup_machine(app)?;
    let machine = app.manufacture.machines.iter().find(|m| m["id"].as_str() == Some(id.as_str()))?;
    serde_json::from_value::<RotaryCaps>(machine["rotary"].clone()).ok().filter(RotaryCaps::can_tilt)
}

/// What a lathe with driven tools offers: its C axis' word and whether it can write polar output.
struct LatheView {
    spin: String,
    polar: bool,
}

/// The setup's machine when it mills with driven tools on a C axis (a lathe): its milling operations work on the end face
/// or on a side plane of the workpiece instead of in a tilted plane.
fn lathe(app: &SolveApp, c: &Operation) -> Option<LatheView> {
    let id = c.setup_machine(app)?;
    let json = app.manufacture.machines.iter().find(|m| m["id"].as_str() == Some(id.as_str()))?;
    let machine = serde_json::from_value::<solidcraft_machining::Machine>(json.clone()).ok()?;
    if !machine.mills_with_driven_tools() {
        return None;
    }
    Some(LatheView { spin: machine.spin_axis()?, polar: machine.can_polar() })
}

/// Whether the window has the tab: the setup's machine can tilt, or is a lathe with driven tools.
pub(crate) fn offered(app: &SolveApp, c: &Operation) -> bool {
    caps(app, c).is_some() || lathe(app, c).is_some()
}

/// The index of the face input among the inputs: just before the heights' points.
pub(crate) fn input_at(inputs: &[SelInput]) -> usize {
    inputs.len().saturating_sub(crate::dialogs_manufacture_heights::COUNT + 1)
}

/// An angle as the command takes it: a plain number is degrees, anything else an expression.
fn angle_value(text: &str) -> Value {
    match text.trim().parse::<f64>() {
        Ok(v) if v.is_finite() => json!(v),
        _ => json!(text.trim()),
    }
}

/// The degrees of a typed angle, when it can be worked out.
fn degrees(app: &SolveApp, text: &str) -> Option<f64> {
    match text.trim().parse::<f64>() {
        Ok(v) => Some(v).filter(|v| v.is_finite()),
        _ => app.session.doc.eval(text.trim(), solidcraft_engine::doc::expr::Kind::Angle).ok().map(f64::to_degrees),
    }
}

/// The axes a face pick holds at their typed angles: with more than two rotary axes only two can turn the tool to a
/// face, so the others (the first ones of the chain) keep the angle typed for them.
fn held(app: &SolveApp, caps: &RotaryCaps, o: &OrientUi) -> Vec<(String, f64)> {
    let names = caps.names();
    let keep = names.len().saturating_sub(2);
    names
        .iter()
        .take(keep)
        .map(|n| ((*n).to_owned(), o.angles.iter().find(|(a, _)| a == n).and_then(|(_, t)| degrees(app, t)).unwrap_or(0.0)))
        .collect()
}

/// What the face pick asks of the machine (cached while the design and the pick stay).
fn face_reply(app: &SolveApp, c: &mut Operation, inputs: &[SelInput]) -> Option<Result<Value, String>> {
    let (body, at) = picked(inputs, input_at(inputs)).into_iter().next()?;
    let fixed: serde_json::Map<String, Value> =
        caps(app, c).map(|k| held(app, &k, &c.orient)).unwrap_or_default().into_iter().map(|(n, d)| (n, json!(d))).collect();
    let key = format!("{}|{}|{body}|{at:?}|{fixed:?}", app.session.revision, c.setup);
    if c.orient.asked.as_ref().is_none_or(|(k, _)| *k != key) {
        let reply = solidcraft_engine::cmd::orientation_from_face(&app.session, &json!({"setup": c.setup, "body": body, "at": at, "fixed": fixed}));
        c.orient.asked = Some((key, reply));
    }
    c.orient.asked.as_ref().map(|(_, r)| r.clone())
}

/// The ways to the picked face, as the words of the choice, and the index of those inside the travel.
fn solution_labels(app: &SolveApp, reply: &Value) -> Vec<String> {
    reply["solutions"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|s| {
            let angles: Vec<String> = s["angles"]
                .as_array()
                .into_iter()
                .flatten()
                .map(|a| format!("{} {:.2}°", a["axis"].as_str().unwrap_or("?"), a["degrees"].as_f64().unwrap_or_default()))
                .collect();
            let mut text = angles.join(", ");
            if s["within_limits"] == json!(false) {
                text = format!("{text} ({})", tr!(app, "manufacture.orient.outside_travel"));
            }
            if s["singular"] == json!(true) {
                text = format!("{text} ({})", tr!(app, "manufacture.orient.singular"));
            }
            text
        })
        .collect()
}

/// The `orientation` parameter of the operation's command: `None` leaves it out (the setup's
/// default counts), `null` is upright, an object is a plane.
pub(crate) fn params(app: &SolveApp, c: &Operation, inputs: &[SelInput]) -> Result<Option<Value>, String> {
    if let Some(l) = lathe(app, c) {
        return lathe_params(app, c, inputs, &l);
    }
    let base = plane_params(app, c, inputs)?;
    // Polar output belongs to the plane the operation names itself: upright (an explicit one) or tilted.
    let polar = caps(app, c).is_some_and(|k| k.polar) && c.orient.polar && c.orient.mode != SETUP;
    Ok(match (base, polar) {
        (Some(Value::Null), true) => Some(json!({"source": "untilted", "output": "polar"})),
        (Some(Value::Object(mut map)), true) => {
            map.insert("output".into(), json!("polar"));
            Some(Value::Object(map))
        }
        (other, _) => other,
    })
}

fn plane_params(app: &SolveApp, c: &Operation, inputs: &[SelInput]) -> Result<Option<Value>, String> {
    let Some(caps) = caps(app, c) else { return Ok(None) };
    let o = &c.orient;
    match o.mode {
        UPRIGHT => Ok(Some(Value::Null)),
        ANGLES => {
            let mut angles = serde_json::Map::new();
            for name in caps.names() {
                let text = o.angles.iter().find(|(n, _)| n == name).map_or("0 deg", |(_, t)| t.as_str());
                if text.trim().is_empty() {
                    let what = tr!(app, "manufacture.orient.angle", axis = name);
                    return Err(tr!(app, "manufacture.needs_number", what = &what).to_owned());
                }
                angles.insert(name.to_owned(), angle_value(text));
            }
            Ok(Some(json!({"angles": angles})))
        }
        FACE => {
            let (body, at) =
                picked(inputs, input_at(inputs)).into_iter().next().ok_or_else(|| tr!(app, "manufacture.orient.pick_face").to_owned())?;
            let hold: serde_json::Map<String, Value> = held(app, &caps, o).into_iter().map(|(n, d)| (n, json!(d))).collect();
            Ok(Some(json!({"face": {"body": body, "at": at}, "solution": o.solution.min(1), "angles": hold})))
        }
        _ => Ok(None),
    }
}

/// The `orientation` of an operation on a lathe: the plane on the workpiece, `None` leaves it to the setup.
fn lathe_params(app: &SolveApp, c: &Operation, inputs: &[SelInput], l: &LatheView) -> Result<Option<Value>, String> {
    let o = &c.orient;
    let mut plane = match o.mode {
        ANGLES => {
            let text = o.angles.iter().find(|(n, _)| *n == l.spin).map_or("0 deg", |(_, t)| t.as_str());
            if text.trim().is_empty() {
                let what = tr!(app, "manufacture.orient.angle", axis = l.spin.as_str());
                return Err(tr!(app, "manufacture.needs_number", what = &what).to_owned());
            }
            let mut angles = serde_json::Map::new();
            angles.insert(l.spin.clone(), angle_value(text));
            json!({"angles": angles, "approach": if o.radial == 1 { "radial" } else { "axial" }})
        }
        FACE => {
            let (body, at) =
                picked(inputs, input_at(inputs)).into_iter().next().ok_or_else(|| tr!(app, "manufacture.orient.pick_face").to_owned())?;
            json!({"face": {"body": body, "at": at}})
        }
        _ => return Ok(None),
    };
    // Polar output belongs to the end face, where the machine can write it.
    if l.polar && o.polar && !(o.mode == ANGLES && o.radial == 1) {
        plane["output"] = json!("polar");
    }
    Ok(Some(plane))
}

/// The rows of the Orientation tab of a lathe's operation.
fn lathe_rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation, l: &LatheView) -> bool {
    c.orient.sync(std::slice::from_ref(&l.spin));
    let modes = [tr!(app, "manufacture.orient.mode_setup"), tr!(app, "manufacture.orient.mode_plane"), tr!(app, "manufacture.orient.mode_face")];
    let mut shown = match c.orient.mode {
        SETUP => 0,
        FACE => 2,
        _ => 1,
    };
    let mut entered = host.show([Field::choice("manufacture_orient_mode", tr!(app, "manufacture.orient.mode"), &mut shown, &modes)
        .with_help(tr!(app, "manufacture.orient.lathe_mode_help"))]);
    c.orient.mode = [SETUP, ANGLES, FACE][shown.min(2)];
    match c.orient.mode {
        ANGLES => {
            let places = [tr!(app, "manufacture.orient.place_end_face"), tr!(app, "manufacture.orient.place_side")];
            entered |= host.show([Field::choice("manufacture_orient_place", tr!(app, "manufacture.orient.place"), &mut c.orient.radial, &places)
                .with_help(tr!(app, "manufacture.orient.place_help"))]);
            c.orient.radial = c.orient.radial.min(1);
            let label = if c.orient.radial == 1 {
                tr!(app, "manufacture.orient.c_side", axis = l.spin.as_str())
            } else {
                tr!(app, "manufacture.orient.c_index", axis = l.spin.as_str())
            };
            if let Some((_, text)) = c.orient.angles.first_mut() {
                entered |= host.show([Field::expr(ANGLE_IDS[0], &label, text, "0 deg").with_help(tr!(app, "manufacture.orient.angle_help"))]);
            }
        }
        FACE => entered |= host.show([Field::hint("manufacture_orient_pick", tr!(app, "manufacture.orient.lathe_face_hint"))]),
        _ => entered |= host.show([Field::hint("manufacture_orient_setup", tr!(app, "manufacture.orient.lathe_setup_hint"))]),
    }
    // The end face can be written as a radius and an angle where the machine can; else the reason is said.
    if c.orient.mode != SETUP && !(c.orient.mode == ANGLES && c.orient.radial == 1) {
        if l.polar {
            let options = [tr!(app, "manufacture.orient.output_cartesian"), tr!(app, "manufacture.orient.output_polar")];
            entered |= host.show([Field::binary("manufacture_orient_output", tr!(app, "manufacture.orient.output"), &mut c.orient.polar, options)
                .with_help(tr!(app, "manufacture.orient.output_help"))]);
        } else {
            c.orient.polar = false;
            entered |= host.show([Field::hint("manufacture_orient_polar_off", tr!(app, "manufacture.orient.polar_off"))]);
        }
    }
    entered |= host.show([Field::hint("manufacture_orient_sim", tr!(app, "manufacture.orient.not_simulated"))]);
    entered
}

/// The rows of the Orientation tab.
pub(crate) fn rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation, inputs: &[SelInput]) -> bool {
    if let Some(l) = lathe(app, c) {
        return lathe_rows(app, host, c, &l);
    }
    let Some(caps) = caps(app, c) else { return false };
    let names: Vec<String> = caps.names().into_iter().map(str::to_owned).collect();
    c.orient.sync(&names);
    let modes = [
        tr!(app, "manufacture.orient.mode_setup"),
        tr!(app, "manufacture.orient.mode_upright"),
        tr!(app, "manufacture.orient.mode_angles"),
        tr!(app, "manufacture.orient.mode_face"),
    ];
    let mut entered = host.show([Field::choice("manufacture_orient_mode", tr!(app, "manufacture.orient.mode"), &mut c.orient.mode, &modes)
        .with_help(tr!(app, "manufacture.orient.mode_help"))]);
    let chain = caps.chain();
    // The output kind is offered only where the machine can do polar output (and the plane is the operation's own).
    if caps.polar && c.orient.mode != SETUP {
        let options = [tr!(app, "manufacture.orient.output_cartesian"), tr!(app, "manufacture.orient.output_polar")];
        entered |= host.show([Field::binary("manufacture_orient_output", tr!(app, "manufacture.orient.output"), &mut c.orient.polar, options)
            .with_help(tr!(app, "manufacture.orient.output_help"))]);
    } else {
        c.orient.polar = false;
    }
    match c.orient.mode {
        ANGLES => {
            let labels: Vec<String> = names.iter().map(|n| tr!(app, "manufacture.orient.angle", axis = n).to_owned()).collect();
            let mut fields = Vec::new();
            for (i, (label, (_, text))) in labels.iter().zip(c.orient.angles.iter_mut()).enumerate() {
                fields.push(
                    Field::expr(ANGLE_IDS[i.min(ANGLE_IDS.len() - 1)], label, text, "0 deg").with_help(tr!(app, "manufacture.orient.angle_help")),
                );
            }
            entered |= host.show(fields);
            let typed: Option<Vec<f64>> = c.orient.angles.iter().map(|(_, t)| degrees(app, t)).collect();
            if let Some(axis) = typed.and_then(|a| kinematics::tool_axis(&chain, &a).ok()) {
                let text = format!("({:.3}, {:.3}, {:.3})", axis[0], axis[1], axis[2]);
                entered |= host.show([Field::value("manufacture_orient_axis", tr!(app, "manufacture.orient.tool_axis"), &text)]);
            }
        }
        FACE => {
            let reply = {
                // Beyond two rotary axes the first ones are held at the angles typed here.
                let hold = held(app, &caps, &c.orient);
                if !hold.is_empty() {
                    let labels: Vec<String> = hold.iter().map(|(n, _)| tr!(app, "manufacture.orient.angle", axis = n).to_owned()).collect();
                    let mut fields = Vec::new();
                    for (i, (label, (_, text))) in labels.iter().zip(c.orient.angles.iter_mut()).enumerate() {
                        fields.push(
                            Field::expr(ANGLE_IDS[i.min(ANGLE_IDS.len() - 1)], label, text, "0 deg")
                                .with_help(tr!(app, "manufacture.orient.angle_help")),
                        );
                    }
                    entered |= host.show(fields);
                }
                face_reply(app, c, inputs)
            };
            match reply {
                None => entered |= host.show([Field::hint("manufacture_orient_pick", tr!(app, "manufacture.orient.pick_face"))]),
                Some(Err(e)) => entered |= host.show([Field::error_status("manufacture_orient_error", &e)]),
                Some(Ok(reply)) => {
                    let labels = solution_labels(app, &reply);
                    if labels.is_empty() {
                        let note = reply["note"].as_str().map_or_else(|| tr!(app, "manufacture.orient.no_solution").to_owned(), str::to_owned);
                        entered |= host.show([Field::warning("manufacture_orient_none", &note)]);
                    } else {
                        c.orient.solution = c.orient.solution.min(labels.len() - 1);
                        let shown: Vec<&str> = labels.iter().map(String::as_str).collect();
                        if labels.len() > 1 {
                            entered |= host.show([Field::choice(
                                "manufacture_orient_solution",
                                tr!(app, "manufacture.orient.solution"),
                                &mut c.orient.solution,
                                &shown,
                            )
                            .with_help(tr!(app, "manufacture.orient.solution_help"))]);
                        } else {
                            entered |= host.show([Field::value("manufacture_orient_solution", tr!(app, "manufacture.orient.solution"), shown[0])]);
                        }
                        let n =
                            reply["normal_in_setup"].as_array().map(|a| a.iter().filter_map(Value::as_f64).collect::<Vec<_>>()).unwrap_or_default();
                        if let [x, y, z] = n[..] {
                            let text = format!("({x:.3}, {y:.3}, {z:.3})");
                            entered |= host.show([Field::value("manufacture_orient_axis", tr!(app, "manufacture.orient.tool_axis"), &text)]);
                        }
                        if reply["solutions"][c.orient.solution]["within_limits"] == json!(false) {
                            entered |=
                                host.show([Field::warning("manufacture_orient_travel", tr!(app, "manufacture.orient.outside_travel_warning"))]);
                        }
                    }
                }
            }
        }
        SETUP => entered |= host.show([Field::hint("manufacture_orient_setup", tr!(app, "manufacture.orient.setup_hint"))]),
        _ => {}
    }
    if c.orient.mode != UPRIGHT {
        entered |= host.show([Field::hint("manufacture_orient_sim", tr!(app, "manufacture.orient.not_simulated"))]);
    }
    entered
}

/// A stable id per angle row (the last one serves any further axis).
const ANGLE_IDS: [&str; 6] = [
    "manufacture_orient_angle_1",
    "manufacture_orient_angle_2",
    "manufacture_orient_angle_3",
    "manufacture_orient_angle_4",
    "manufacture_orient_angle_5",
    "manufacture_orient_angle_6",
];
