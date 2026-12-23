//! Loading a post and running a program through it.

use serde_json::{Map, Value, json};
use cad_values::Vec3;
use solidcraft_machining::{CamError, CompMode, Move, Operation, Program, Tool, ToolKind, Units, arc_sweep, work_offset_code};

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
    }
}

fn tool_json(tool: &Tool, per: f64) -> Value {
    json!({
        "number": tool.number, "kind": kind(tool.kind), "kindLabel": tool.kind.label(),
        "diameter": tool.diameter / per, "fluteLength": tool.flute_length / per,
        "flutes": tool.flutes, "description": tool.description,
    })
}

fn operation_json(index: usize, op: &Operation, previous: Option<u32>, per: f64) -> Result<String, CamError> {
    op.tool.validate()?;
    if !(op.spindle_rpm > 0.0) || !(op.spindle_rpm <= 1.0e6) {
        return Err(CamError::Invalid(format!("operation `{}`: the spindle speed must be above 0", op.name)));
    }
    let finite = |to: Vec3| to.x.is_finite() && to.y.is_finite() && to.z.is_finite();
    let mut pos: Option<Vec3> = None;
    let mut moves: Vec<Value> = Vec::with_capacity(op.path.moves.len());
    for m in &op.path.moves {
        if m.target().is_some_and(|to| !finite(to)) {
            return Err(unsafe_input(format!("operation `{}` has a coordinate that is not a finite number", op.name)));
        }
        let c = |v: f64| v / per;
        match *m {
            Move::Rapid { to } => moves.push(json!([0, c(to.x), c(to.y), c(to.z)])),
            Move::Feed { to, feed } | Move::Arc { to, feed, .. } if !(feed > 0.0) || !feed.is_finite() => {
                let _ = to;
                return Err(unsafe_input(format!("operation `{}` has a feed that is not above 0", op.name)));
            }
            Move::Feed { to, feed } => moves.push(json!([1, c(to.x), c(to.y), c(to.z), c(feed)])),
            Move::Arc { to, center, ccw, feed } => {
                let Some(from) = pos else { return Err(unsafe_input("an arc before the first positioning move".into())) };
                if !center.x.is_finite() || !center.y.is_finite() {
                    return Err(unsafe_input(format!("operation `{}` has an arc centre that is not a finite number", op.name)));
                }
                moves.push(json!([
                    2, c(to.x), c(to.y), c(to.z), c(feed), c(center.x), c(center.y), u8::from(ccw),
                    c(center.x - from.x), c(center.y - from.y), arc_sweep(from, to, center, ccw)
                ]));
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
    let value = json!({
        "index": index, "name": op.name, "cycles": cycles, "previousTool": previous, "tool": tool_json(&op.tool, per),
        "spindleRpm": op.spindle_rpm, "coolant": !op.coolant.is_off(), "coolantMode": op.coolant.key(), "moves": moves,
    });
    serde_json::to_string(&value).map_err(|e| CamError::Invalid(e.to_string()))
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

pub(crate) fn encode(source: &str, info: &PostInfo, program: &Program, properties: &Map<String, Value>, limits: &Limits) -> Result<String, CamError> {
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
    let cfg = json!({ "maxLines": limits.max_lines, "maxBytes": limits.max_output, "props": properties });
    let prog = json!({
        "name": program.name, "comment": program.comment, "workOffset": offset, "operationCount": program.operations.len(),
        "units": if per == 1.0 { "mm" } else { "inch" },
    });
    let mut sandbox = boot(source, limits)?;
    sandbox.set_text("__cfg", &cfg.to_string())?;
    sandbox.set_text("__prog", &prog.to_string())?;
    sandbox.run("post script", "__host.begin(__cfg, __prog)")?;
    let mut previous = None;
    for (index, op) in program.operations.iter().enumerate() {
        let json = operation_json(index, op, previous, per)?;
        sandbox.set_text("__op", &json)?;
        sandbox.run("post script", "__host.operation(__op)")?;
        previous = Some(op.tool.number);
    }
    let text = sandbox.run("post script", "__host.end()")?.unwrap_or_default();
    Ok(printable(&text))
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
