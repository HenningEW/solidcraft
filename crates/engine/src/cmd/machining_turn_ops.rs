//! The turning operations `machining.turn.face`, `machining.turn.rough` and `machining.turn.finish`:
//! they work on the setup's turning profile (the half section of the part and the stock, the same
//! as `machining.turn.profile` reads) with a turning tool, and are planned by
//! `solidcraft_machining::plan_turning`. The path is in the work coordinate system as moves in the
//! `(X = radius, Z)` plane with Y = 0, feeds in mm per revolution; the post turns the radius into a
//! diameter. Posting is not part of this: `machining.post` refuses a setup with a turning
//! operation.

use serde_json::Value;
use solidcraft_doc::machining::{
    CamOperation, CamSetup, CamTurnDirection, CamTurnLead, CamTurnLeadKind, CamTurnParams, CamTurnRelief, CamTurnSection, CamTurnSectionFeed,
    CamTurnSide, CamTurnStrategy, MAX_OPS,
};
use solidcraft_machining::turn_tool::TurnSide;
use solidcraft_machining::{
    Dir, Lead, LeadKind, Relief, RoughStrategy, Section, SectionFeed, SectionRange, TurnBase, TurnKind, TurnParams, TurnRequest, plan_turning,
};

use super::CommandSpec;
use solidcraft_doc::Expr;
use solidcraft_doc::expr::Kind;

use super::machining::{coolant_param, eval_len, live_setup, setup_material};
use super::machining_turn::turn_geometry;
use crate::params::{bad, num, str_};
use crate::schema::machining::{TurnOpParams, TurnOpResult, TurnPlanInfo, TurnReliefSpan};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const CONTRACT: TypedContract<TurnOpParams> = TypedContract::new();

const PARAMS: &str = "setup; name; tool (number of a turning tool; a boring bar for side inside); side?: outside|inside (default outside; inside and outside are the same operation); \
     direction?: forward (towards the chuck, default)|backward; strategy?: longitudinal (default)|contour_parallel (roughing); \
     relief?: ignore|follow|follow_offset (default; what the path does where the insert's edges cannot follow the contour: ignore goes along the contour and reports the gouge, follow keeps the path at the limit angle and leaves the rest as material, follow_offset adds a margin), relief_offset? (degrees, default 3); \
     depth? (mm per pass; left out: from the insert's largest depth of cut, with a safety factor); allowance?, allowance_axial? (mm left on the contour, roughing default 0.3); \
     feed? (mm/rev), speed? (m/min) (left out: from the tool's data for the setup's material), rpm_limit? (rev/min, a limit of the spindle speed for this operation besides the machine's); clearance? (default 2 mm), retract? (default 1 mm); \
     lead_in?, lead_out?: {kind?: auto|none|arc|line, size? (mm)} (default auto: an arc as large as fits); contour?: [first piece, last piece] of the finished contour (default all); \
     sections?: [{from?, to? (mm along the finished contour from the front face) | piece_from?, piece_to? | angle_from?, angle_to? (degrees, the slope of the contour), direction?: forward|backward, feed?: {mode: absolute|percent, value}}]; \
     face_z? (facing: Z to face to, default the end of the part); coolant? \
     → {setup, operation, warnings, plan: {depth, feed, speed, css, rpm_limit, runs, levels, relief: [{from, to, degrees}], contour_length, minutes}}. \
     The path is written as single moves in the (radius, Z) plane of the work coordinate system (Y = 0), feed in mm/rev; it needs the setup's stock and the part's turning profile (machining.turn.profile)";

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("machining.turn.face", "Turn Facing", crate::checked!("machining.turn.face", face_cmd))
        .icon("settings")
        .contract(&CONTRACT)
        .output(output_schema_for::<TurnOpResult>)
        .params(PARAMS),
    CommandSpec::new("machining.turn.rough", "Turn Roughing", crate::checked!("machining.turn.rough", rough_cmd))
        .icon("settings")
        .contract(&CONTRACT)
        .output(output_schema_for::<TurnOpResult>)
        .params(PARAMS),
    CommandSpec::new("machining.turn.finish", "Turn Finishing", crate::checked!("machining.turn.finish", finish_cmd))
        .icon("settings")
        .contract(&CONTRACT)
        .output(output_schema_for::<TurnOpResult>)
        .params(PARAMS),
];

fn face_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    op_cmd(s, p, "machining.turn.face", TurnKind::Face)
}

fn rough_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    op_cmd(s, p, "machining.turn.rough", TurnKind::Rough)
}

fn finish_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    op_cmd(s, p, "machining.turn.finish", TurnKind::Finish)
}

fn op_cmd(s: &mut Session, p: &Value, cmd: &str, kind: TurnKind) -> Result<Value> {
    // The typed contract: unknown keys and wrong types are refused with a message that names them.
    serde_json::from_value::<TurnOpParams>(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let setup_name = str_(p, "setup").map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "`setup` is required"))?.to_string();
    let name = str_(p, "name").map(str::trim).filter(|n| !n.is_empty() && n.len() <= 128).ok_or_else(|| bad(cmd, "`name` is required"))?.to_string();
    let tool_n = num(p, "tool")
        .filter(|n| *n >= 1.0 && n.fract() == 0.0 && *n < 1.0e9)
        .map(|n| n as u32)
        .ok_or_else(|| bad(cmd, "`tool` must be a tool number"))?;
    let tool = s.doc.machining.tool(tool_n).cloned().ok_or_else(|| bad(cmd, format!("no tool {tool_n} (machining.tool.define first)")))?;
    if !tool.kind.turns() {
        return Err(bad(cmd, format!("tool {tool_n} is a {}: a turning operation needs a turning tool", tool.kind.label())));
    }
    let mut rest = p.clone();
    if let Some(m) = rest.as_object_mut() {
        for k in ["setup", "name", "tool", "coolant"] {
            m.remove(k);
        }
    }
    let params: CamTurnParams = serde_json::from_value(rest).map_err(|e| bad(cmd, e.to_string()))?;
    let setup = live_setup(s, &setup_name).map_err(|e| bad(cmd, e))?;
    let coolant = coolant_param(cmd, p, tool.coolant)?;
    let (name2, params2) = (name.clone(), params);
    let op = match kind {
        TurnKind::Face => CamOperation::TurnFace { name: name2, tool: tool_n, params: params2, coolant },
        TurnKind::Rough => CamOperation::TurnRough { name: name2, tool: tool_n, params: params2, coolant },
        TurnKind::Finish => CamOperation::TurnFinish { name: name2, tool: tool_n, params: params2, coolant },
    };
    op.validate().map_err(|e| bad(cmd, e.to_string()))?;
    let built = build(s, &setup, &op).map_err(|e| bad(cmd, e))?;
    let doc = s.doc_mut();
    let setup = doc.machining.setup_mut(&setup_name).ok_or_else(|| bad(cmd, format!("no setup `{setup_name}` (machining.setup first)")))?;
    if let Some(slot) = setup.operations.iter_mut().find(|o| o.name() == name) {
        *slot = op;
    } else {
        if setup.operations.len() >= MAX_OPS {
            return Err(bad(cmd, format!("a setup has at most {MAX_OPS} operations")));
        }
        setup.operations.push(op);
    }
    let result = TurnOpResult { setup: setup_name, operation: name, warnings: built.warnings, plan: Some(built.info) };
    serde_json::to_value(result).map_err(|e| bad(cmd, e.to_string()))
}

/// A planned turning operation.
pub(super) struct TurnBuilt {
    pub(super) path: solidcraft_machining::Toolpath,
    pub(super) warnings: Vec<String>,
    pub(super) info: TurnPlanInfo,
}

/// A length of the operation (in the design's unit, to mm).
pub(super) fn len(s: &Session, e: &Expr, key: &str) -> std::result::Result<f64, String> {
    eval_len(s, e, key).and_then(|v| finite_of(v, key))
}

/// A number with no unit.
pub(super) fn plain(s: &Session, e: &Expr, key: &str) -> std::result::Result<f64, String> {
    s.doc.eval(e.as_str(), Kind::Unitless).map_err(|err| format!("{key}: {err}")).and_then(|v| finite_of(v, key))
}

/// An angle, in radians (the evaluation's own unit).
pub(super) fn angle(s: &Session, e: &Expr, key: &str) -> std::result::Result<f64, String> {
    s.doc.eval(e.as_str(), Kind::Angle).map_err(|err| format!("{key}: {err}")).and_then(|v| finite_of(v, key))
}

fn finite_of(v: f64, key: &str) -> std::result::Result<f64, String> {
    if v.is_finite() && v.abs() < 1.0e9 { Ok(v) } else { Err(format!("{key} must be a number between -1e9 and 1e9")) }
}

/// A length that must be above 0 (`min_zero`: 0 is allowed).
pub(super) fn positive(s: &Session, e: &Option<Expr>, key: &str, min_zero: bool) -> std::result::Result<Option<f64>, String> {
    e.as_ref()
        .map(|e| {
            let v = len(s, e, key)?;
            if v < 0.0 || v > 1.0e4 || (v == 0.0 && !min_zero) {
                Err(format!("{key} must be {} 0 and at most 10000 (got {v})", if min_zero { "at least" } else { "above" }))
            } else {
                Ok(v)
            }
        })
        .transpose()
}

fn lead_of(s: &Session, l: &CamTurnLead, key: &str) -> std::result::Result<Option<Lead>, String> {
    let size = positive(s, &l.size, &format!("{key} size"), false)?;
    Ok(match l.kind {
        CamTurnLeadKind::Auto => size.map(|size| Lead { kind: LeadKind::Arc, size, extension: 0.0 }),
        CamTurnLeadKind::None => Some(Lead { kind: LeadKind::None, size: 0.0, extension: 0.0 }),
        CamTurnLeadKind::Arc => Some(Lead { kind: LeadKind::Arc, size: size.unwrap_or(1.0), extension: 0.0 }),
        CamTurnLeadKind::Line => Some(Lead { kind: LeadKind::Linear, size: size.unwrap_or(1.0), extension: 0.0 }),
    })
}

fn dir_of(d: CamTurnDirection) -> Dir {
    match d {
        CamTurnDirection::Forward => Dir::Forward,
        CamTurnDirection::Backward => Dir::Backward,
    }
}

/// The sections of an operation as the planner takes them: lengths in mm, angles in radians, the
/// feed an absolute one in mm/rev (mm/min for milling) or a percentage. The ranges of the numbers
/// are checked here, after the evaluation.
pub(super) fn sections_of(s: &Session, sections: &[CamTurnSection], most_feed: f64) -> std::result::Result<Vec<Section>, String> {
    let mut out = Vec::new();
    for (i, sec) in sections.iter().enumerate() {
        let at = |what: &str| format!("section {} {what}", i + 1);
        let range = if let (Some(from), Some(to)) = (&sec.from, &sec.to) {
            let (a, b) = (len(s, from, &at("from"))?, len(s, to, &at("to"))?);
            if a < 0.0 || b <= a {
                return Err(at("runs from a length of 0 or more to a larger one"));
            }
            SectionRange::Length { from: a, to: b }
        } else if let (Some(from), Some(to)) = (sec.piece_from, sec.piece_to) {
            if from > to {
                return Err(at("runs from a lower to a higher piece"));
            }
            SectionRange::Pieces { from: from as usize, to: to as usize }
        } else if let (Some(from), Some(to)) = (&sec.angle_from, &sec.angle_to) {
            let (a, b) = (angle(s, from, &at("angle_from"))?, angle(s, to, &at("angle_to"))?);
            if a.abs() > std::f64::consts::PI || b.abs() > std::f64::consts::PI {
                return Err(at("angles lie between -180 and 180 degrees"));
            }
            SectionRange::Angle { from: a, to: b }
        } else {
            return Err(at("needs lengths, pieces or angles"));
        };
        let feed = match &sec.feed {
            None => None,
            Some(CamTurnSectionFeed::Absolute { value }) => {
                let v = len(s, value, &at("feed"))?;
                if v <= 0.0 || v > most_feed {
                    return Err(at(&format!("feed must be above 0 and at most {most_feed}")));
                }
                Some(SectionFeed::Absolute(v))
            }
            Some(CamTurnSectionFeed::Percent { value }) => {
                let v = plain(s, value, &at("feed percentage"))?;
                if !(v > 0.0 && v <= 1.0e4) {
                    return Err(at("feed percentage must be above 0 and at most 10000"));
                }
                Some(SectionFeed::Percent(v))
            }
        };
        out.push(Section { range, direction: sec.direction.map(dir_of), feed });
    }
    Ok(out)
}

/// The planner's parameters for an operation: every expression evaluated, then the ranges checked.
pub(super) fn planner_params(s: &Session, kind: TurnKind, p: &CamTurnParams) -> std::result::Result<TurnParams, String> {
    let side = match p.side {
        CamTurnSide::Outside => TurnSide::Outside,
        CamTurnSide::Inside => TurnSide::Inside,
    };
    let mut t = TurnParams::new(kind, side);
    t.direction = dir_of(p.direction);
    t.relief = match p.relief {
        CamTurnRelief::Ignore => Relief::Ignore,
        CamTurnRelief::Follow => Relief::Follow,
        CamTurnRelief::FollowOffset => Relief::FollowOffset,
    };
    let offset = angle(s, &p.relief_offset, "relief_offset")?;
    if !(0.0..=28.0_f64.to_radians()).contains(&offset) {
        return Err("relief_offset must be between 0 and 28 degrees".into());
    }
    t.relief_offset = offset;
    t.strategy = match p.strategy {
        CamTurnStrategy::Longitudinal => RoughStrategy::Longitudinal,
        CamTurnStrategy::ContourParallel => RoughStrategy::ContourParallel,
    };
    t.depth = positive(s, &p.depth, "depth", false)?;
    let allowance = positive(s, &p.allowance, "allowance", true)?;
    let axial = positive(s, &p.allowance_axial, "allowance_axial", true)?;
    if let Some(a) = allowance {
        t.allowance = a;
        t.allowance_axial = axial.unwrap_or(a);
    } else if let Some(a) = axial {
        t.allowance_axial = a;
    }
    t.feed = positive(s, &p.feed, "feed", false)?;
    t.speed = p.speed.as_ref().map(|e| plain(s, e, "speed")).transpose()?;
    if t.speed.is_some_and(|v| v <= 0.0 || v > 1.0e4) {
        return Err("speed must be above 0 and at most 10000".into());
    }
    t.rpm_limit = p.rpm_limit.as_ref().map(|e| plain(s, e, "rpm_limit")).transpose()?;
    if t.rpm_limit.is_some_and(|v| !(v > 0.0 && v <= 1.0e6)) {
        return Err("rpm_limit must be above 0 and at most 1000000".into());
    }
    if let Some(c) = positive(s, &p.clearance, "clearance", true)? {
        t.clearance = c;
    }
    if let Some(r) = positive(s, &p.retract, "retract", true)? {
        t.retract = r;
    }
    t.lead_in = lead_of(s, &p.lead_in, "lead_in")?;
    t.lead_out = lead_of(s, &p.lead_out, "lead_out")?;
    t.contour = p.contour.map(|c| (c[0] as usize, c[1] as usize));
    t.face_z = p.face_z.as_ref().map(|e| len(s, e, "face_z")).transpose()?;
    t.sections = sections_of(s, &p.sections, 1.0e4)?;
    Ok(t)
}

/// Plans a turning operation of `setup` from the model's profile and the setup's stock.
pub(super) fn build(s: &Session, setup: &CamSetup, op: &CamOperation) -> std::result::Result<TurnBuilt, String> {
    let tool = s.doc.machining.tool(op.tool()).ok_or_else(|| format!("there is no tool {}", op.tool()))?;
    if !tool.kind.turns() && matches!(op, CamOperation::TurnFace { .. } | CamOperation::TurnRough { .. } | CamOperation::TurnFinish { .. }) {
        return Err(format!("tool {} is a {}: a turning operation needs a turning tool", op.tool(), tool.kind.label()));
    }
    let geo = turn_geometry(s, setup, None)?;
    let (_, rect) =
        geo.stock.ok_or("the setup has no stock the turning profile can use: define a cylinder or tube stock (or a box) with machining.setup")?;
    let (free_z, chuck_at_max_z) = match &setup.workholding {
        Some(hold) => {
            let free = hold.free(&rect).ok_or("the holder takes hold of the whole stock: nothing is left to cut")?;
            (Some(free), hold.end == solidcraft_machining::workholding::HoldEnd::Max)
        }
        None => (None, false),
    };
    let material = setup_material(s, setup, &super::machining_materials::library().materials);
    let machine = super::machining_machines::for_setup(setup);
    // A setup on a machine that does not turn cannot hold a turning operation; a setup with no machine at all can (the
    // machine is chosen later, and the post says what it lacks).
    if let Some(m) = machine.as_ref().filter(|m| !m.technologies.turning) {
        return Err(format!(
            "the machine `{}` cannot turn: a turning operation needs a setup on a machine with the technology turning (or on none yet)",
            m.name
        ));
    }
    let mut plan = match op {
        CamOperation::TurnFace { params, .. } | CamOperation::TurnRough { params, .. } | CamOperation::TurnFinish { params, .. } => {
            let kind = match op {
                CamOperation::TurnFace { .. } => TurnKind::Face,
                CamOperation::TurnRough { .. } => TurnKind::Rough,
                _ => TurnKind::Finish,
            };
            let tp = planner_params(s, kind, params)?;
            let req = TurnRequest {
                part: &geo.loops,
                stock: rect,
                free_z,
                chuck_at_max_z,
                tool,
                material: material.as_ref().map(|m| m.id.as_str()),
                machine: machine.as_ref(),
                params: tp,
            };
            plan_turning(&req).map_err(|e| e.to_string())?
        }
        _ => {
            let base =
                TurnBase { stock: rect, free_z, chuck_at_max_z, tool, material: material.as_ref().map(|m| m.id.as_str()), machine: machine.as_ref() };
            super::machining_turn_more::plan(s, op, base, &geo.loops)?
        }
    };
    if let Some(max) = machine.as_ref().and_then(|m| m.max_feed) {
        plan.check_machine_feed(max);
    }
    let rapid_rate = super::machining_rough::machine(setup).2.unwrap_or(5000.0);
    let stats = plan.path.stats();
    let minutes = plan.minutes + stats.rapid_length / rapid_rate.max(1.0);
    let mut warnings = geo.warnings;
    warnings.extend(plan.warnings.iter().cloned());
    if material.is_none() {
        warnings.push("the setup has no material: the cutting data comes from the tool alone".into());
    }
    let info = TurnPlanInfo {
        depth: plan.depth,
        feed: plan.cutting.feed,
        speed: plan.cutting.speed,
        css: plan.cutting.css,
        rpm_limit: plan.cutting.rpm_limit,
        runs: plan.runs as u32,
        levels: plan.levels.clone(),
        relief: plan.relief.iter().map(|n| TurnReliefSpan { from: n.s0, to: n.s1, degrees: n.amount }).collect(),
        contour_length: plan.chain_length,
        minutes,
    };
    Ok(TurnBuilt { path: plan.path, warnings, info })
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

    fn near(a: &Value, b: f64) -> bool {
        a.as_f64().is_some_and(|a| (a - b).abs() < 1e-6)
    }

    /// A Ø25 x 20 end and a Ø40 x 30 part behind it, zero at the face, in a Ø44 stock held at the far end.
    fn lathe() -> Session {
        let mut s = Session::default();
        run(&mut s, "sketch.create", json!({"plane": {"origin": [0, 0, 0], "x_dir": [1, 0, 0], "y_dir": [0, 0, 1]}}));
        run(&mut s, "sketch.line", json!({"points": [[0, 0], [12.5, 0], [12.5, -20], [20, -20], [20, -50], [0, -50]], "closed": true}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.revolve", json!({"axis": "Z", "angle": "360 deg", "body_name": "Shaft"}));
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Turn", "stock_spec": {"kind": "relative_cylinder", "radial_offset": 2, "front_offset": 1, "back_offset": 30, "round_up": 0},
                   "workholding": {"kind": "chuck", "end": "min", "length": 20, "diameter": 100, "body_length": 30}}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "kind": "turning_tool", "cutting_speed": 200, "turning": {"insert": {"code": "DNMG150408"}, "holder": {"hand": "right", "approach_angle": 93}}}),
        );
        s
    }

    #[test]
    fn a_roughing_and_a_finishing_operation_are_planned_stored_and_shown() {
        let mut s = lathe();
        let r = run(&mut s, "machining.turn.rough", json!({"setup": "Turn", "name": "Rough", "tool": 1, "depth": 2.5, "allowance": 0.5}));
        assert_eq!(r["operation"], "Rough");
        // Stock Ø44, the lowest surface is the axis (the front face): 22 / 2.5 = 8.8 -> 9 levels of 2.444 mm.
        assert_eq!(r["plan"]["levels"].as_array().unwrap().len(), 9, "{r}");
        assert!(near(&r["plan"]["feed"], 0.5 * 0.8), "{r}");
        let f = run(
            &mut s,
            "machining.turn.finish",
            json!({"setup": "Turn", "name": "Finish", "tool": 1, "sections": [{"angle_from": 80, "angle_to": 100, "feed": {"mode": "percent", "value": 50}}]}),
        );
        assert!(f["plan"]["runs"].as_u64().unwrap() >= 1, "{f}");
        // Both are shown by machining.toolpaths with their own time; the turning path is in the (X, Z) plane.
        let t = run(&mut s, "machining.toolpaths", json!({"setup": "Turn", "sim": true}));
        let ops = t["operations"].as_array().unwrap();
        assert_eq!(ops.len(), 2);
        for op in ops {
            assert!(op.get("error").is_none(), "{op}");
            assert!(op["total_minutes"].as_f64().unwrap() > 0.0);
            assert!(!op["feed"].as_array().unwrap().is_empty());
        }
        // Saved with the design and read again.
        let back = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
        assert_eq!(back.doc.machining.setups[0].operations.len(), 2);
        assert!(back.doc.format_pending.iter().any(|n| n == "machining-turn-ops"));
        // Posting: a lathe post writes it (without a machine the speed is fixed, so G97), a milling post says it cannot.
        // (It was refused before the lathe posts existed; the lathe's G-code is the point of the operations.)
        let posted = run(&mut s, "machining.post", json!({"setup": "Turn", "post": "haas-lathe"}));
        let text = posted["code"].as_str().unwrap();
        assert!(text.contains("G97 S") && text.contains("G99") && text.contains("T0101"), "{text}");
        assert!(posted["readback"]["within"].as_bool().unwrap(), "{}", posted["readback"]);
        let e = s.execute("machining.post", &json!({"setup": "Turn", "post": "haas"})).unwrap_err().to_string();
        assert!(e.contains("turning operation"), "{e}");
    }

    /// A setup on a machine that does not turn refuses every turning command; a setup with no machine takes them (the machine
    /// is chosen later), and so does a machine that turns.
    #[test]
    fn a_machine_that_cannot_turn_refuses_turning_operations() {
        let mut s = lathe();
        run(&mut s, "machining.machines.save", json!({"id": "mill-b", "name": "Mill B"}));
        run(&mut s, "machining.machines.save", json!({"id": "turn-b", "name": "Turn B", "post": "haas-lathe", "technologies": {"turning": true}}));
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Mill", "machine": "mill-b", "stock_spec": {"kind": "relative_cylinder", "radial_offset": 2, "front_offset": 1, "back_offset": 30, "round_up": 0}}),
        );
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Lathe", "machine": "turn-b", "stock_spec": {"kind": "relative_cylinder", "radial_offset": 2, "front_offset": 1, "back_offset": 30, "round_up": 0}}),
        );
        for (id, extra) in [
            ("machining.turn.face", json!({})),
            ("machining.turn.rough", json!({})),
            ("machining.turn.finish", json!({})),
            ("machining.turn.groove", json!({"from": -30, "to": -36, "bottom": 30})),
            ("machining.turn.part", json!({"z": -50})),
        ] {
            let mut p = json!({"setup": "Mill", "name": "Op", "tool": 1});
            if id == "machining.turn.groove" || id == "machining.turn.part" {
                p["tool"] = json!(if id == "machining.turn.part" { 3 } else { 2 });
                run(
                    &mut s,
                    "machining.tool.define",
                    json!({"number": p["tool"].clone(), "kind": if id == "machining.turn.part" { "parting_tool" } else { "grooving_tool" }, "cutting_speed": 110, "feed_per_tooth": 0.07, "turning": {"insert": {"edge_length": 3.0}, "groove_width": 3.0, "holder": {"style": "blade"}}}),
                );
            }
            for (k, v) in extra.as_object().cloned().unwrap_or_default() {
                p[k] = v;
            }
            let e = s.execute(id, &p).unwrap_err().to_string();
            assert!(e.contains("cannot turn"), "{id}: {e}");
            assert!(s.doc.machining.setup("Mill").unwrap().operations.is_empty(), "{id} stored nothing");
            // The same operation on the lathe and on the setup without a machine is made.
            p["setup"] = json!("Lathe");
            run(&mut s, id, p.clone());
            p["setup"] = json!("Turn");
            run(&mut s, id, p);
        }
    }

    #[test]
    fn tools_and_parameters_are_checked() {
        let mut s = lathe();
        run(&mut s, "machining.tool.define", json!({"number": 2, "diameter": 6, "flute_length": 20}));
        let e = s.execute("machining.turn.finish", &json!({"setup": "Turn", "name": "F", "tool": 2})).unwrap_err().to_string();
        assert!(e.contains("turning tool"), "{e}");
        // A turning tool cannot be used by a milling operation.
        let e = s
            .execute("machining.op.contour", &json!({"setup": "Turn", "name": "C", "tool": 1, "outer": [[0, 0], [10, 0], [10, 10]]}))
            .unwrap_err()
            .to_string();
        assert!(e.contains("turning tool"), "{e}");
        for bad in [
            json!({"depth": -1}),
            json!({"depth": 0}),
            json!({"depth": "x"}),
            json!({"depth": "1e12"}),
            json!({"feed": -0.2}),
            json!({"speed": 0}),
            json!({"allowance": -0.1}),
            json!({"clearance": "-1 mm"}),
            json!({"relief_offset": 29}),
            json!({"sections": [{"from": 5, "to": 5, "direction": "backward"}]}),
            json!({"sections": [{"from": 0, "to": 5, "feed": {"mode": "percent", "value": 0}}]}),
            json!({"sections": [{"from": 0, "to": 5, "feed": {"mode": "absolute", "value": -1}}]}),
            json!({"sections": [{"from": 0, "to": 5, "feed": {"mode": "percent", "value": "q"}}]}),
            json!({"lead_in": {"kind": "arc", "size": -2}}),
        ] {
            let mut p = json!({"setup": "Turn", "name": "F", "tool": 1});
            p.as_object_mut().unwrap().extend(bad.as_object().unwrap().clone());
            assert!(s.execute("machining.turn.finish", &p).is_err(), "{p}");
        }
        for bad in [
            json!({"relief_offset": 90}),
            json!({"contour": [4, 1]}),
            json!({"sections": [{"feed": {"mode": "percent", "value": 50}}]}),
            json!({"nonsense": 1}),
        ] {
            let mut p = json!({"setup": "Turn", "name": "F", "tool": 1});
            p.as_object_mut().unwrap().extend(bad.as_object().unwrap().clone());
            assert!(s.execute("machining.turn.finish", &p).is_err(), "{p}");
        }
        // Overlapping sections that give the direction both ways are an error.
        let p = json!({"setup": "Turn", "name": "F", "tool": 1, "sections": [
            {"from": 0, "to": 20, "direction": "forward"}, {"from": 10, "to": 30, "direction": "backward"}]});
        assert!(s.execute("machining.turn.finish", &p).is_err());
        assert!(s.doc.machining.setups[0].operations.is_empty());
    }

    #[test]
    fn the_numbers_are_expressions_of_the_designs_parameters() {
        let mut s = lathe();
        run(&mut s, "parameters.add", json!({"name": "cut", "expression": "2.5 mm"}));
        run(&mut s, "parameters.add", json!({"name": "rest", "unit": "mm", "expression": "0.5"}));
        let e = run(&mut s, "machining.turn.rough", json!({"setup": "Turn", "name": "R", "tool": 1, "depth": "cut", "allowance": "rest * 2 / 2"}));
        let n = run(&mut s, "machining.turn.rough", json!({"setup": "Turn", "name": "N", "tool": 1, "depth": 2.5, "allowance": 0.5}));
        // The same numbers as plain numbers and as expressions give the same plan.
        assert_eq!(e["plan"]["levels"], n["plan"]["levels"], "{e}");
        assert_eq!(e["plan"]["runs"], n["plan"]["runs"]);
        // They are kept as written, so that a changed parameter changes the plan.
        let Some(solidcraft_doc::machining::CamOperation::TurnRough { params, .. }) = s.doc.machining.setups[0].operations.first() else {
            panic!("no rough")
        };
        assert_eq!(params.depth.as_ref().map(|d| d.as_str()), Some("cut"));
        run(&mut s, "parameters.change", json!({"name": "cut", "expression": "5 mm"}));
        let t = run(&mut s, "machining.toolpaths", json!({"setup": "Turn"}));
        assert!(t["operations"][0].get("error").is_none(), "{t}");
        // An angle in an expression is evaluated as an angle: 0.1 rad and 5.729578 deg are the same.
        let a = run(
            &mut s,
            "machining.turn.finish",
            json!({"setup": "Turn", "name": "A", "tool": 1, "relief_offset": "5 deg", "sections": [{"angle_from": "80 deg", "angle_to": 100, "feed": {"mode": "percent", "value": "25 * 2"}}]}),
        );
        assert!(a["plan"]["runs"].as_u64().unwrap() >= 1, "{a}");
        // A wrong expression names the field.
        let e =
            s.execute("machining.turn.finish", &json!({"setup": "Turn", "name": "B", "tool": 1, "depth": "nothing_here"})).unwrap_err().to_string();
        assert!(e.contains("depth"), "{e}");
    }

    /// Every `[x, y, z]` triple in a JSON tree.
    fn points(v: &Value, out: &mut Vec<[f64; 3]>) {
        if let Some(a) = v.as_array() {
            if a.len() == 3 && a.iter().all(Value::is_number) {
                out.push([a[0].as_f64().unwrap_or(0.0), a[1].as_f64().unwrap_or(0.0), a[2].as_f64().unwrap_or(0.0)]);
            } else {
                a.iter().for_each(|x| points(x, out));
            }
        }
    }

    /// A sleeve (Ø40 outside, a Ø20 bore through it, 40 long) cut from a tube stock Ø44 x 16 bore.
    #[test]
    fn a_bore_is_faced_roughed_and_finished_from_the_inside_on_a_real_model() {
        let mut s = Session::default();
        run(&mut s, "sketch.create", json!({"plane": {"origin": [0, 0, 0], "x_dir": [1, 0, 0], "y_dir": [0, 0, 1]}}));
        run(&mut s, "sketch.line", json!({"points": [[10, 0], [20, 0], [20, -40], [10, -40]], "closed": true}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.revolve", json!({"axis": "Z", "angle": "360 deg", "body_name": "Sleeve"}));
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Bore", "stock_spec": {"kind": "tube", "outer_diameter": 44, "inner_diameter": 16, "height": 45}}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 2, "kind": "turning_tool", "cutting_speed": 150, "turning": {"insert": {"code": "CCMT09T304"}, "holder": {"hand": "right", "approach_angle": 95, "internal": true, "tip_orientation": 2}}}),
        );
        // An outside tool is refused for the bore.
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "kind": "turning_tool", "cutting_speed": 200, "turning": {"insert": {"code": "DNMG150408"}, "holder": {"hand": "right", "approach_angle": 93}}}),
        );
        let e = s.execute("machining.turn.finish", &json!({"setup": "Bore", "name": "X", "tool": 1, "side": "inside"})).unwrap_err().to_string();
        assert!(e.contains("bor"), "{e}");
        let rough = run(
            &mut s,
            "machining.turn.rough",
            json!({"setup": "Bore", "name": "Rough", "tool": 2, "side": "inside", "depth": 0.5, "allowance": 0.2}),
        );
        let finish = run(&mut s, "machining.turn.finish", json!({"setup": "Bore", "name": "Finish", "tool": 2, "side": "inside"}));
        let face = run(&mut s, "machining.turn.face", json!({"setup": "Bore", "name": "Face", "tool": 2, "side": "inside", "depth": 1}));
        for r in [&rough, &finish, &face] {
            assert!(r["plan"]["runs"].as_u64().unwrap() >= 1, "{r}");
        }
        let t = run(&mut s, "machining.toolpaths", json!({"setup": "Bore"}));
        let ops = t["operations"].as_array().unwrap();
        assert_eq!(ops.len(), 3, "{t}");
        for op in ops {
            assert!(op.get("error").is_none(), "{op}");
            let mut pts = Vec::new();
            points(&op["feed"], &mut pts);
            assert!(!pts.is_empty(), "{op}");
            // The cutting stays in the tube wall's material and the bore: between the stock's bore and the outside.
            // Facing goes across the whole end of the tube and a little over each edge (7.95 and 22.54 here); the others stay inside.
            let (lo, hi) = if op["name"] == "Face" { (8.0 - 0.1, 22.0 + 1.0) } else { (8.0 - 1e-6, 22.0) };
            assert!(pts.iter().all(|p| p[0] >= lo && p[0] < hi), "{}: {:?}", op["name"], pts);
            match op["name"].as_str().unwrap() {
                // Roughing leaves 0.2 on the bore: the tip is never beyond r = 9.8 there.
                "Rough" => assert!(pts.iter().all(|p| p[0] <= 9.8 + 1e-6), "rough tip radii: {:?}", pts.iter().map(|p| p[0]).fold(0.0, f64::max)),
                // Finishing puts the tip on the bore: r = 10, and never into the wall beyond it.
                "Finish" => {
                    assert!(pts.iter().any(|p| (p[0] - 10.0).abs() < 1e-6 && p[2] < -30.0), "{pts:?}");
                    assert!(pts.iter().all(|p| p[0] <= 10.0 + 1e-6 || p[2] > -0.5 || p[2] < -39.5), "finishing cuts only the bore wall: {pts:?}");
                }
                _ => {}
            }
        }
    }
}
