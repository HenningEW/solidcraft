//! Loading a post and running a program through it.

use cad_values::Vec3;
use serde_json::{Map, Value, json};
use solidcraft_machining::{CamError, CompMode, Move, Operation, Program, Tool, ToolKind, Units, arc_sweep, arc_sweep_xz, work_offset_code};

use crate::engine::{HOST, Sandbox};
use crate::{Limits, PostInfo};

/// Most operations in one program (as the declarative post allows).
const MAX_OPERATIONS: usize = 10_000;

/// A sandbox with the host functions and the user's script loaded.
fn boot(source: &str, limits: &Limits) -> Result<Sandbox, CamError> {
    let mut sandbox = Sandbox::new(limits);
    sandbox.run("post host", HOST)?;
    sandbox.run("post script", source)?;
    Ok(sandbox)
}

pub(crate) fn read_info(source: &str, limits: &Limits) -> Result<PostInfo, CamError> {
    let mut sandbox = boot(source, limits)?;
    let json = sandbox.run("post script", "__host.meta()")?.unwrap_or_default();
    PostInfo::from_json(&json)
}

/// Which arcs of a path are the lead arcs of a compensation the controller makes (1: the lead-in, 2: the lead-out), by index:
/// the arc that follows the switching on after one straight move and runs on in the same direction, and the arc that ends
/// where the switching off is, with a straight move going on from it in its direction. A contour arc beside a straight lead is not.
fn lead_arcs(moves: &[Move]) -> Vec<u8> {
    let mut out = vec![0u8; moves.len()];
    let mut before: Vec<Option<Vec3>> = Vec::with_capacity(moves.len());
    let mut at: Option<Vec3> = None;
    for m in moves {
        before.push(at);
        if let Some(to) = m.target() {
            at = Some(to);
        }
    }
    // Whether the arc `m` from `from` leaves (or, with `end`, arrives) along `dir` (x, y).
    let along = |m: &Move, from: Vec3, end: bool, dir: (f64, f64)| -> bool {
        let Move::Arc { to, center, ccw, .. } = *m else { return false };
        let p = if end { to } else { from };
        let (rx, ry) = (p.x - center.x, p.y - center.y);
        let turn = if ccw { 1.0 } else { -1.0 };
        let tangent = (-ry * turn, rx * turn);
        let (lt, ld) = ((tangent.0 * tangent.0 + tangent.1 * tangent.1).sqrt(), (dir.0 * dir.0 + dir.1 * dir.1).sqrt());
        if !(lt > 1e-9) || !(ld > 1e-9) {
            return false;
        }
        let (cross, dot) = (tangent.0 * dir.1 - tangent.1 * dir.0, tangent.0 * dir.0 + tangent.1 * dir.1);
        dot > 0.0 && (cross / (lt * ld)).abs() < 1e-3
    };
    for (i, m) in moves.iter().enumerate() {
        let Move::Compensate { mode, .. } = *m else { continue };
        if mode == CompMode::Off {
            // The arc before the switching off, a straight move after it.
            let (Some(prev), Some(Move::Feed { to: next, .. })) = (i.checked_sub(1).and_then(|k| moves.get(k)), moves.get(i + 1)) else { continue };
            let (Some(Some(start)), Some(end)) = (i.checked_sub(1).and_then(|k| before.get(k)), prev.target()) else { continue };
            if along(prev, *start, true, (next.x - end.x, next.y - end.y))
                && let Some(slot) = i.checked_sub(1).and_then(|k| out.get_mut(k))
            {
                *slot = 2;
            }
        } else if let (Some(Move::Feed { to: q, .. }), Some(arc), Some(Some(p))) = (moves.get(i + 1), moves.get(i + 2), before.get(i + 1)) {
            // A straight move after the switching on, then the arc that goes on in its direction.
            if along(arc, *q, false, (q.x - p.x, q.y - p.y))
                && let Some(slot) = out.get_mut(i + 2)
            {
                *slot = 1;
            }
        }
    }
    out
}

fn unsafe_input(why: String) -> CamError {
    CamError::Unsafe(why)
}

fn kind(k: ToolKind) -> &'static str {
    match k {
        ToolKind::FlatEndmill => "flat_endmill",
        ToolKind::BallEndmill => "ball_endmill",
        ToolKind::BullEndmill => "bull_endmill",
        ToolKind::ChamferMill => "chamfer_mill",
        ToolKind::FaceMill => "face_mill",
        ToolKind::Drill => "drill",
        ToolKind::SpotDrill => "spot_drill",
        ToolKind::Tap => "tap",
        ToolKind::ThreadMill => "thread_mill",
        ToolKind::TurningTool => "turning_tool",
        ToolKind::GroovingTool => "grooving_tool",
        ToolKind::PartingTool => "parting_tool",
        ToolKind::ThreadTurningTool => "thread_turning_tool",
        ToolKind::Probe => "probe",
    }
}

fn tool_json(tool: &Tool, per: f64) -> Value {
    let mut json = json!({
        "number": tool.number, "kind": kind(tool.kind), "kindLabel": tool.kind.label(),
        "diameter": tool.diameter / per, "fluteLength": tool.flute_length / per,
        "flutes": tool.flutes, "description": tool.description, "driven": tool.driven,
    });
    if let Some(map) = json.as_object_mut() {
        if let Some(turning) = &tool.turning {
            map.insert("turning".into(), turning_json(turning, per));
        }
        // Where the tool sits on a lathe, only what is set.
        for (key, value) in [
            ("turret", tool.turret.map(f64::from)),
            ("station", tool.station.map(f64::from)),
            ("offsetX", tool.offset_x.map(|v| v / per)),
            ("offsetZ", tool.offset_z.map(|v| v / per)),
        ] {
            if let Some(v) = value {
                map.insert(key.into(), json!(v));
            }
        }
    }
    json
}

/// What a turning tool says to a post (lengths in the post's units, angles in degrees as the
/// maker prints them): the insert, the holder, the turret place and the offsets. Only what is set.
fn turning_json(t: &solidcraft_machining::turning::TurningData, per: f64) -> Value {
    let (i, h) = (&t.insert, &t.holder);
    let c = |v: Option<f64>| v.map(|v| v / per);
    let name = |v: Option<serde_json::Value>| v.unwrap_or(Value::Null);
    let mut map = Map::new();
    let mut put = |key: &str, value: Value| {
        if !value.is_null() {
            map.insert(key.into(), value);
        }
    };
    put("insertCode", Some(i.code.clone()).filter(|c| !c.is_empty()).map_or(Value::Null, Value::from));
    put("insertShape", name(i.shape.and_then(|s| serde_json::to_value(s).ok())));
    put("clearance", json!(i.clearance));
    put("edgeLength", json!(c(i.edge_length)));
    put("thickness", json!(c(i.thickness)));
    put("cornerRadius", json!(c(i.corner_radius)));
    put("insertMaterial", name(i.material.and_then(|m| serde_json::to_value(m).ok())));
    put("coating", Some(i.coating.clone()).filter(|c| !c.is_empty()).map_or(Value::Null, Value::from));
    put("holderStyle", name(h.style.and_then(|s| serde_json::to_value(s).ok())));
    put("hand", name(h.hand.and_then(|s| serde_json::to_value(s).ok())));
    put("approachAngle", json!(h.approach_angle));
    put("tipOrientation", json!(h.tip_orientation));
    put("internal", json!(h.internal));
    put("minBore", json!(c(h.min_bore)));
    put("grooveWidth", json!(c(t.groove_width)));
    put("threadProfile", name(t.thread_profile.and_then(|s| serde_json::to_value(s).ok())));
    put("maxCutDepth", json!(c(t.max_cut_depth())));
    without_nulls(Value::Object(map))
}

/// `value` with every `null` member of an object left out, so a post sees `undefined`.
fn without_nulls(value: Value) -> Value {
    match value {
        Value::Object(map) => Value::Object(map.into_iter().filter(|(_, v)| !v.is_null()).map(|(k, v)| (k, without_nulls(v))).collect()),
        other => other,
    }
}

/// What a machine can do, for `program.machine` of a post: its name, technologies and axes, and for
/// a lathe the capabilities, so a post can write what the control of this machine takes. Lengths in
/// the post's units; a number the machine record does not have is left out.
pub(crate) fn machine_json(m: &solidcraft_machining::Machine, per: f64) -> Value {
    let t = &m.technologies;
    let l = &m.lathe;
    let mut map = Map::new();
    let mut put = |key: &str, value: Value| {
        if !value.is_null() {
            map.insert(key.into(), value);
        }
    };
    put("id", json!(m.id));
    put("name", json!(m.name));
    put("controller", Some(m.controller.clone()).filter(|c| !c.is_empty()).map_or(Value::Null, Value::from));
    put("technologies", json!({"milling": t.milling, "turning": t.turning, "cutting": t.cutting, "printing": t.printing}));
    put("rotaryAxes", json!(m.axis_names()));
    if !m.rotary.is_default() {
        let axes: Vec<Value> = m
            .rotary
            .axes
            .iter()
            .map(|a| {
                let d = a.direction.vector();
                json!({
                    "name": a.name, "direction": {"x": d[0], "y": d[1], "z": d[2]}, "kind": match a.kind {
                        solidcraft_machining::RotaryKind::Table => "table",
                        solidcraft_machining::RotaryKind::Head => "head",
                    },
                    "endless": a.endless, "min": a.min, "max": a.max, "offset": {"x": a.offset[0] / per, "y": a.offset[1] / per, "z": a.offset[2] / per},
                })
            })
            .collect();
        put(
            "rotary",
            json!({"positioned": m.rotary.positioned, "fourth": m.rotary.fourth, "simultaneous": m.rotary.simultaneous, "tcp": m.rotary.tcp, "polar": m.rotary.polar, "axes": axes}),
        );
    }
    put("maxSpindleRpm", json!(m.max_spindle_rpm));
    put("toolPositions", json!(m.tool_positions));
    put("travel", json!({"x": m.travel_x.map(|v| v / per), "y": m.travel_y.map(|v| v / per), "z": m.travel_z.map(|v| v / per)}));
    put(
        "lathe",
        json!({
            "drivenTools": l.driven_tools, "cAxis": l.c_axis, "yAxis": l.y_axis, "subSpindle": l.sub_spindle, "tailstock": l.tailstock,
            "constantSurfaceSpeed": l.constant_surface_speed, "turrets": l.turrets, "stationsPerTurret": l.stations_per_turret,
            "subSpindleMaxRpm": l.sub_spindle_max_rpm, "cssRpmLimit": l.css_rpm_limit, "drivenMaxRpm": l.driven_max_rpm,
        }),
    );
    without_nulls(Value::Object(map))
}

fn operation_json(
    index: usize,
    op: &Operation,
    previous: Option<u32>,
    before: Option<&solidcraft_machining::Orientation>,
    per: f64,
) -> Result<String, CamError> {
    op.tool.validate()?;
    // A touch probe does not turn: only the other operations need a spindle speed.
    if op.measure.is_none() && (!(op.spindle_rpm > 0.0) || !(op.spindle_rpm <= 1.0e6)) {
        return Err(CamError::Invalid(format!("operation `{}`: the spindle speed must be above 0", op.name)));
    }
    let finite = |to: Vec3| to.x.is_finite() && to.y.is_finite() && to.z.is_finite();
    let driven = op.lathe.and_then(|l| l.driven);
    let lateral = driven.is_some_and(|d| d.mode.unrolled());
    let mut pos: Option<Vec3> = None;
    let mut moves: Vec<Value> = Vec::with_capacity(op.path.moves.len());
    let lead_arcs = lead_arcs(&op.path.moves);
    for (index, m) in op.path.moves.iter().enumerate() {
        if m.target().is_some_and(|to| !finite(to)) {
            return Err(unsafe_input(format!("operation `{}` has a coordinate that is not a finite number", op.name)));
        }
        let c = |v: f64| v / per;
        // On the cylinder of a driven operation `y` is the C angle in degrees: it is never scaled to inches.
        let cy = |v: f64| if lateral { v } else { v / per };
        match *m {
            Move::Rapid { to } => moves.push(json!([0, c(to.x), cy(to.y), c(to.z)])),
            Move::Feed { to, feed } | Move::Arc { to, feed, .. } | Move::ArcXz { to, feed, .. } if !(feed > 0.0) || !feed.is_finite() => {
                let _ = to;
                return Err(unsafe_input(format!("operation `{}` has a feed that is not above 0", op.name)));
            }
            Move::Feed { to, feed } => moves.push(json!([1, c(to.x), cy(to.y), c(to.z), c(feed)])),
            Move::Arc { to, center, ccw, feed } => {
                let Some(from) = pos else { return Err(unsafe_input("an arc before the first positioning move".into())) };
                if !center.x.is_finite() || !center.y.is_finite() {
                    return Err(unsafe_input(format!("operation `{}` has an arc centre that is not a finite number", op.name)));
                }
                moves.push(json!([
                    2,
                    c(to.x),
                    c(to.y),
                    c(to.z),
                    c(feed),
                    c(center.x),
                    c(center.y),
                    u8::from(ccw),
                    c(center.x - from.x),
                    c(center.y - from.y),
                    arc_sweep(from, to, center, ccw),
                    lead_arcs.get(index).copied().unwrap_or(0)
                ]));
            }
            Move::ArcXz { to, center, ccw, feed } => {
                let Some(from) = pos else { return Err(unsafe_input("an arc before the first positioning move".into())) };
                if !center.x.is_finite() || !center.y.is_finite() || to.y.abs() > 1e-9 {
                    return Err(unsafe_input(format!(
                        "operation `{}` has a turning arc with a centre that is not a finite number, or outside the X-Z plane",
                        op.name
                    )));
                }
                // [6, x, y, z, feed, centre X, centre Z, ccw, I (radius), K, sweep (from +X towards +Z)]
                moves.push(json!([
                    6,
                    c(to.x),
                    c(to.y),
                    c(to.z),
                    c(feed),
                    c(center.x),
                    c(center.y),
                    u8::from(ccw),
                    c(center.x - from.x),
                    c(center.y - from.z),
                    arc_sweep_xz(from, to, center, ccw)
                ]));
            }
            Move::Thread { to, lead } => {
                if !(lead > 0.0) || !lead.is_finite() || to.y.abs() > 1e-9 {
                    return Err(unsafe_input(format!("operation `{}` has a thread whose lead is not above 0", op.name)));
                }
                moves.push(json!([7, c(to.x), c(to.y), c(to.z), c(lead)]));
            }
            Move::Dwell { seconds } => {
                if !(seconds >= 0.0) || !seconds.is_finite() {
                    return Err(unsafe_input("a dwell must be 0 seconds or longer".into()));
                }
                moves.push(json!([3, seconds]));
            }
            Move::Spindle { rpm } => {
                if !(rpm > 0.0) || !(rpm <= 1.0e6) {
                    return Err(unsafe_input(format!("operation `{}`: the spindle speed must be above 0", op.name)));
                }
                moves.push(json!([5, rpm]));
            }
            Move::Compensate { mode, d } => {
                let code = match mode {
                    CompMode::Left => 1,
                    CompMode::Right => 2,
                    CompMode::Off => 0,
                };
                moves.push(json!([4, code, d]));
            }
        }
        if let Some(to) = m.target() {
            pos = Some(to);
        }
    }
    let cycles = cycles_json(op, per)?;
    let tilt = tilt_json(op, before, per)?;
    let mut value = json!({
        "index": index, "name": op.name, "technology": op.technology().key(), "cycles": cycles, "previousTool": previous, "tool": tool_json(&op.tool, per),
        "spindleRpm": op.spindle_rpm, "coolant": !op.coolant.is_off(), "coolantMode": op.coolant.key(), "moves": moves,
    });
    if let (Some(t), Some(map)) = (tilt, value.as_object_mut()) {
        map.insert("tilt".into(), t);
    }
    // A measuring operation: the machine-neutral task for the post's `onMeasure` (lengths in the post's units).
    if let (Some(task), Some(map)) = (&op.measure, value.as_object_mut()) {
        task.validate()?;
        map.insert("measure".into(), measure_json(task, per));
    }
    // A turning operation: how its spindle runs. Cutting speed in m/min, and in the post's units (feet per minute for inch).
    if let (Some(l), Some(map)) = (&op.lathe, value.as_object_mut()) {
        let mut lathe = json!({"rpmLimit": l.rpm_limit});
        if let (Some(v), Some(m)) = (l.css, lathe.as_object_mut()) {
            m.insert("css".into(), json!(v));
            m.insert("speed".into(), json!(if per == 1.0 { v } else { v / 0.3048 }));
        }
        if let (Some(d), Some(m)) = (l.driven, lathe.as_object_mut()) {
            // A driven tool at work: where, the Y offset and the stock diameter the control's C feed is taken at (post units), where the first move is.
            let first_z = op.path.moves.iter().find_map(|m| m.target()).map_or(0.0, |t| t.z);
            let mode = d.mode.key();
            m.insert("driven".into(), json!({"mode": mode, "yOffset": d.y_offset / per, "diameter": d.diameter / per, "firstZ": first_z / per}));
        }
        map.insert("lathe".into(), without_nulls(lathe));
    }
    serde_json::to_string(&value).map_err(|e| CamError::Invalid(e.to_string()))
}

/// The task of a measuring operation for the post's `onMeasure`: `kind` (`edge_x`, `edge_y`, `edge_z`, `circle`), the nominal point `x`, `y`, `z`,
/// `start` (where the probing move starts), `fromPositive`, `diameter`, `inside`, `travel`, `feed`, `clearance`, `tolerance` and the
/// `target` (`what`: `report`, `origin` with `offset` 1 to 6, or `tool_offset` with `tool`, `value` `length` or `radius`, `wear`).
fn measure_json(m: &solidcraft_machining::MeasureParams, per: f64) -> Value {
    let s = m.start();
    let target = serde_json::to_value(m.target).unwrap_or(Value::Null);
    json!({
        "kind": m.kind.key(), "x": m.position[0] / per, "y": m.position[1] / per, "z": m.position[2] / per,
        "start": {"x": s.x / per, "y": s.y / per, "z": s.z / per}, "fromPositive": m.from_positive,
        "diameter": m.diameter / per, "inside": m.inside, "travel": m.travel / per, "feed": m.feed / per,
        "clearance": m.clearance / per, "tolerance": m.tolerance / per, "target": target,
    })
}

/// A tilted work plane for the post's `onOrientation`: `changes` (the axes that turn, each `{ axis, degrees, direction, kind }`),
/// `axes` (every axis in use with its angle), `reset` (the plane goes back to the setup's), `toolAxis`, the tilted plane's
/// `x`, `y`, `z` axes, its `origin` and the `pivot` (lengths in the post's units), all in setup coordinates. Only when the
/// operation or the one before is tilted; `None` otherwise.
fn tilt_json(op: &Operation, before: Option<&solidcraft_machining::Orientation>, per: f64) -> Result<Option<Value>, CamError> {
    if let Some(o) = &op.orientation {
        o.validate()?;
    }
    if op.orientation.is_none() && before.is_none() {
        return Ok(None);
    }
    let changes = solidcraft_machining::Orientation::changes(before, op.orientation.as_ref());
    let axis = |a: &solidcraft_machining::TiltAxis| {
        json!({"axis": a.name, "degrees": a.degrees, "direction": a.direction, "kind": match a.kind {
            solidcraft_machining::RotaryKind::Table => "table",
            solidcraft_machining::RotaryKind::Head => "head",
        }})
    };
    let v = |p: [f64; 3]| json!({"x": p[0] / per, "y": p[1] / per, "z": p[2] / per});
    let dir = |p: [f64; 3]| json!({"x": p[0], "y": p[1], "z": p[2]});
    let mut out = json!({"changes": changes.iter().map(axis).collect::<Vec<_>>(), "reset": op.orientation.is_none()});
    if let (Some(o), Some(map)) = (&op.orientation, out.as_object_mut()) {
        map.insert("axes".into(), json!(o.axes.iter().map(axis).collect::<Vec<_>>()));
        map.insert("toolAxis".into(), dir(o.tool_axis));
        map.insert("x".into(), dir(o.frame[0]));
        map.insert("y".into(), dir(o.frame[1]));
        map.insert("z".into(), dir(o.frame[2]));
        map.insert("origin".into(), v(o.origin));
        map.insert("pivot".into(), v(o.pivot));
        map.insert("output".into(), json!(o.output.key()));
    }
    Ok(Some(out))
}

/// The operation's canned cycles for the post's `onCycle`: lengths in the post's units, and
/// `repeat` when the hole follows the previous one directly with the same settings.
fn cycles_json(op: &Operation, per: f64) -> Result<Vec<Value>, CamError> {
    let mut out = Vec::with_capacity(op.cycles.len());
    let mut end = 0usize;
    for (i, c) in op.cycles.iter().enumerate() {
        let finite = [c.x, c.y, c.clearance, c.retract, c.top, c.bottom, c.peck, c.chip_retract, c.dwell, c.feed];
        if !finite.iter().all(|v| v.is_finite()) || !(c.feed > 0.0) {
            return Err(unsafe_input(format!("operation `{}` has a cycle with a value that is not a finite number", op.name)));
        }
        let last = c.first_move.checked_add(c.move_count).filter(|e| *e <= op.path.moves.len() && c.move_count > 0 && c.first_move >= end);
        let Some(last) = last else {
            return Err(unsafe_input(format!("operation `{}` has a cycle that does not match its moves", op.name)));
        };
        let repeat = i > 0 && c.first_move == end && op.cycles.get(i - 1).is_some_and(|p| p.same_settings(c));
        end = last;
        out.push(json!({
            "type": c.kind.name(), "gCode": c.kind.g_code(),
            "x": c.x / per, "y": c.y / per, "clearance": c.clearance / per, "retract": c.retract / per, "top": c.top / per,
            "bottom": c.bottom / per, "peck": c.peck / per, "retractAmount": c.chip_retract / per, "dwell": c.dwell,
            "feed": c.feed / per, "pitch": c.pitch.map(|p| p / per), "returnToR": c.return_to_r, "endZ": c.end_z() / per,
            "first": c.first_move, "count": c.move_count, "repeat": repeat, "expanded": c.expanded,
        }));
    }
    Ok(out)
}

pub(crate) fn encode(
    source: &str,
    info: &PostInfo,
    program: &Program,
    machine: Option<&solidcraft_machining::Machine>,
    properties: &Map<String, Value>,
    limits: &Limits,
) -> Result<(String, Vec<[usize; 2]>), CamError> {
    if program.operations.is_empty() {
        return Err(CamError::Invalid("the program has no operation".into()));
    }
    if program.operations.len() > MAX_OPERATIONS {
        return Err(CamError::TooLarge(format!("more than {MAX_OPERATIONS} operations")));
    }
    let per = match info.units {
        Units::Mm => 1.0,
        Units::Inch => 25.4,
    };
    let offset = program.work_offset.unwrap_or(1);
    work_offset_code(offset)?;
    if let (true, Some(m)) = (program.turns(), machine) {
        if !m.technologies.turning {
            return Err(CamError::Unsupported(format!("machine `{}` cannot turn: its technologies do not include turning", m.name)));
        }
        if program.operations.iter().any(|op| op.lathe.is_some_and(|l| l.css.is_some())) && !m.lathe.constant_surface_speed {
            return Err(CamError::Unsupported(format!("machine `{}` has no constant surface speed", m.name)));
        }
    }
    if let (true, Some(m)) = (program.tilts(), machine)
        && !m.rotary.can_tilt()
    {
        return Err(CamError::Unsupported(format!("machine `{}` has no rotary axes set up for a tilted work plane (3+2)", m.name)));
    }
    // The tilted plane's coordinates are those of a table that turns the workpiece. With a head axis (the tool swivels) the linear axes do
    // not turn with it, so a post that writes the angles as axis words would move the tool to the wrong place: refused until the tool tip is computed.
    if info.orientation_event
        && info.angle_words
        && program
            .operations
            .iter()
            .filter_map(|op| op.orientation.as_ref())
            .any(|o| o.axes.iter().any(|a| a.kind == solidcraft_machining::RotaryKind::Head))
    {
        return Err(CamError::Unsupported(
            "a rotary axis that swivels the tool (a head axis) is not written by a post that gives the angles as axis words: the coordinates of the tilted plane would be wrong for it (use a post that sets a tilted plane by a control function, or a table axis)".into(),
        ));
    }
    let cfg = json!({ "maxLines": limits.max_lines, "maxBytes": limits.max_output, "props": properties });
    let mut prog = json!({
        "name": program.name, "comment": program.comment, "workOffset": offset, "operationCount": program.operations.len(),
        "units": if per == 1.0 { "mm" } else { "inch" },
    });
    if let (Some(machine), Some(map)) = (machine, prog.as_object_mut()) {
        map.insert("machine".into(), machine_json(machine, per));
    }
    if let (Some(stock), Some(map)) = (&program.stock, prog.as_object_mut()) {
        let scaled = |v: [f64; 3]| json!([v[0] / per, v[1] / per, v[2] / per]);
        let mut value = json!({"min": scaled(stock.min), "max": scaled(stock.max)});
        if let (Some((d, m)), Some(obj)) = (stock.cylinder, value.as_object_mut()) {
            obj.insert("cylinder".into(), json!({"diameter": d / per, "x": m[0] / per, "y": m[1] / per}));
        }
        map.insert("stock".into(), value);
    }
    let mut sandbox = boot(source, limits)?;
    sandbox.set_text("__cfg", &cfg.to_string())?;
    sandbox.set_text("__prog", &prog.to_string())?;
    sandbox.run("post script", "__host.begin(__cfg, __prog)")?;
    let mut previous = None;
    let mut before: Option<&solidcraft_machining::Orientation> = None;
    for (index, op) in program.operations.iter().enumerate() {
        let json = operation_json(index, op, previous, before, per)?;
        before = op.orientation.as_ref();
        sandbox.set_text("__op", &json)?;
        sandbox.run("post script", "__host.operation(__op)")?;
        previous = Some(op.tool.number);
    }
    let text = sandbox.run("post script", "__host.end()")?.unwrap_or_default();
    let marks = sandbox.run("post script", "__host.marks()")?.unwrap_or_default();
    let marks: Vec<[usize; 2]> =
        serde_json::from_str(&marks).map_err(|e| CamError::Invalid(format!("the post's line marks could not be read: {e}")))?;
    Ok((printable(&text), marks))
}

/// Controllers read printable ASCII: a tab is a space, any other character becomes `?`.
fn printable(text: &str) -> String {
    text.chars()
        .map(|c| match c {
            '\n' | ' '..='~' => c,
            '\t' => ' ',
            _ => '?',
        })
        .collect()
}
