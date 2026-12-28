//! The turning operations `machining.turn.groove`, `machining.turn.part`, `machining.turn.drill` and
//! `machining.turn.thread`: grooving (radial or axial, outside or in a bore), parting off, drilling along
//! the axis and thread turning. Like `machining.turn.face/rough/finish` they work on the setup's turning
//! profile and stock, are planned by the machining crate and store an operation of the setup; the path is
//! in `(X = radius, Y = 0, Z)` with the feed in mm per revolution (a thread move carries its lead).
//! Every number is a number or an expression of the design's parameters, evaluated when the operation
//! is planned; its range is checked then.

use serde_json::Value;
use solidcraft_doc::Expr;
use solidcraft_doc::machining::{
    CamGrooveOrientation, CamOperation, CamThreadInfeed, CamTurnDrillKind, CamTurnDrillParams, CamTurnGrooveParams, CamTurnPartParams, CamTurnSide,
    CamTurnThreadParams, MAX_OPS,
};
use solidcraft_machining::turn_profile::ProfileSeg;
use solidcraft_machining::turn_tool::TurnSide;
use solidcraft_machining::{
    GrooveParams, GrooveRequest, PartParams, PartRequest, ThreadInfeed, TurnBase, TurnDrillKind, TurnDrillParams, TurnDrillRequest, TurnPlan,
    TurnThreadParams, TurnThreadRequest, plan_groove, plan_part, plan_turn_drill, plan_turn_thread,
};

use super::CommandSpec;
use super::machining::{coolant_param, live_setup};
use super::machining_turn_ops::{angle, len, plain, positive};
use crate::params::{bad, num, str_};
use crate::schema::machining::{
    TurnDrillParams as DrillArgs, TurnGrooveParams as GrooveArgs, TurnOpResult, TurnPartParams as PartArgs, TurnThreadParams as ThreadArgs,
};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const GROOVE: TypedContract<GrooveArgs> = TypedContract::new();
const PART: TypedContract<PartArgs> = TypedContract::new();
const DRILL: TypedContract<DrillArgs> = TypedContract::new();
const THREAD: TypedContract<ThreadArgs> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("machining.turn.groove", "Turn Grooving", crate::checked!("machining.turn.groove", groove_cmd))
        .icon("settings")
        .contract(&GROOVE)
        .output(output_schema_for::<TurnOpResult>)
        .params(
            "setup; name; tool (a grooving tool; its insert width is `groove_width`; a boring bar for side inside); side?: outside|inside; orientation?: radial (default)|axial (into the end face); \
             from?, to? (the two walls: Z of a radial groove, radii of an axial one), bottom? (the floor: the diameter of a radial groove, the Z of an axial one's floor) | contour?: [first piece, last piece] of the part's contour that form the groove (walls, floor, chamfers and radii; a flat floor is needed); \
             finish_allowance? (mm left on walls and floor for the finishing cut, default 0.1; 0: none), overlap? (of the plunges of a wide groove, default 0.2), peck? (mm of depth before the tool backs off to break the chip, 0: none, default one and a half times the width), chip_retract? (default 0.5); \
             feed? (mm/rev), speed? (m/min), rpm_limit? (rev/min), clearance? (default 2); coolant?. The insert's programmed point is its front corner (the corner away from the chuck; for an axial groove the one at the smaller radius). \
             → {setup, operation, warnings, plan: {depth, feed, speed, css, rpm_limit, runs, levels, relief, contour_length, minutes}}",
        ),
    CommandSpec::new("machining.turn.part", "Turn Parting Off", crate::checked!("machining.turn.part", part_cmd))
        .icon("settings")
        .contract(&PART)
        .output(output_schema_for::<TurnOpResult>)
        .params(
            "setup; name; tool (a parting tool); z? (the face the part gets, default the part's end towards the chuck); chamfer? (45 degrees on the part's edge, mm); slow_from? (radius from which the feed is cut down, default the larger of 2 mm and the width), slow_feed_percent? (default 50); \
             pin? (stop at this radius and leave a pin to break off); feed?, speed?, rpm_limit?, clearance?, retract?; coolant?. The insert reaches from the face towards the chuck by its width; it is refused where the chuck holds the stock. \
             → {setup, operation, warnings, plan: {depth, feed, speed, css, rpm_limit, runs, levels, relief, contour_length, minutes}}",
        ),
    CommandSpec::new("machining.turn.drill", "Turn Drilling", crate::checked!("machining.turn.drill", drill_cmd))
        .icon("settings")
        .contract(&DRILL)
        .output(output_schema_for::<TurnOpResult>)
        .params(
            "setup; name; tool (a drill or centre drill); kind?: centre|drill (default)|deep; depth (of the full diameter below the start face; the point goes deeper); z? (the start face, default the front of the stock); \
             peck? (deep: default one diameter), chip_retract? (deep: back-off to break the chip; left out: out to the start after each peck), dwell? (seconds); feed? (mm/rev), speed? (m/min), clearance?; coolant?. Needs solid stock; the spindle runs at one fixed speed. \
             → {setup, operation, warnings, plan: {depth, feed, speed, css, rpm_limit, runs, levels, relief, contour_length, minutes}}",
        ),
    CommandSpec::new("machining.turn.thread", "Turn Threading", crate::checked!("machining.turn.thread", thread_cmd))
        .icon("settings")
        .contract(&THREAD)
        .output(output_schema_for::<TurnOpResult>)
        .params(
            "setup; name; tool (a thread turning tool; a boring bar for side inside); side?: outside (default)|inside; diameter (nominal); pitch? (default the tool's, else the ISO coarse pitch); z? (where the thread begins at full depth, default the front of the stock); length (towards the chuck); starts? (default 1); \
             depth? (default from the ISO profile: 0.6134 pitch outside, 0.5413 inside); infeed?: radial|flank (default); flank_reserve? (degrees less than half the flank angle, default 1); passes? (default 3 + 3 pitch, 4 to 16), spring_passes? (default 1); run_in? (default 2 pitch), run_out? (default 1 pitch; cut shorter where a shoulder stands behind); rpm? (fixed; default from the tool's cutting speed, limited by the machine); clearance?; coolant?. \
             The depth after pass i of n is depth x sqrt(i / n). A pass is one thread move with the lead (pitch x starts). \
             → {setup, operation, warnings, plan: {depth, feed, speed, css, rpm_limit, runs, levels, relief, contour_length, minutes}}",
        ),
];

#[derive(Clone, Copy, PartialEq, Eq)]
enum Which {
    Groove,
    Part,
    Drill,
    Thread,
}

fn groove_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    run(s, p, "machining.turn.groove", Which::Groove)
}

fn part_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    run(s, p, "machining.turn.part", Which::Part)
}

fn drill_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    run(s, p, "machining.turn.drill", Which::Drill)
}

fn thread_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    run(s, p, "machining.turn.thread", Which::Thread)
}

fn run(s: &mut Session, p: &Value, cmd: &str, which: Which) -> Result<Value> {
    match which {
        Which::Groove => serde_json::from_value::<GrooveArgs>(p.clone()).map(drop),
        Which::Part => serde_json::from_value::<PartArgs>(p.clone()).map(drop),
        Which::Drill => serde_json::from_value::<DrillArgs>(p.clone()).map(drop),
        Which::Thread => serde_json::from_value::<ThreadArgs>(p.clone()).map(drop),
    }
    .map_err(|e| bad(cmd, e.to_string()))?;
    let setup_name = str_(p, "setup").map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "`setup` is required"))?.to_string();
    let name = str_(p, "name").map(str::trim).filter(|n| !n.is_empty() && n.len() <= 128).ok_or_else(|| bad(cmd, "`name` is required"))?.to_string();
    let tool_n = num(p, "tool")
        .filter(|n| *n >= 1.0 && n.fract() == 0.0 && *n < 1.0e9)
        .map(|n| n as u32)
        .ok_or_else(|| bad(cmd, "`tool` must be a tool number"))?;
    let tool = s.doc.machining.tool(tool_n).cloned().ok_or_else(|| bad(cmd, format!("no tool {tool_n} (machining.tool.define first)")))?;
    if !kinds(which).contains(&tool.kind) {
        return Err(bad(
            cmd,
            format!(
                "tool {tool_n} is a {}: {} needs a {}",
                tool.kind.label(),
                what(which),
                kinds(which).iter().map(|k| k.label()).collect::<Vec<_>>().join(" or ")
            ),
        ));
    }
    let mut rest = p.clone();
    if let Some(m) = rest.as_object_mut() {
        for k in ["setup", "name", "tool", "coolant"] {
            m.remove(k);
        }
    }
    let setup = live_setup(s, &setup_name).map_err(|e| bad(cmd, e))?;
    let coolant = coolant_param(cmd, p, tool.coolant)?;
    let n = name.clone();
    let parse = |e: serde_json::Error| bad(cmd, e.to_string());
    let op = match which {
        Which::Groove => {
            CamOperation::TurnGroove { name: n, tool: tool_n, params: serde_json::from_value::<CamTurnGrooveParams>(rest).map_err(parse)?, coolant }
        }
        Which::Part => {
            CamOperation::TurnPart { name: n, tool: tool_n, params: serde_json::from_value::<CamTurnPartParams>(rest).map_err(parse)?, coolant }
        }
        Which::Drill => {
            CamOperation::TurnDrill { name: n, tool: tool_n, params: serde_json::from_value::<CamTurnDrillParams>(rest).map_err(parse)?, coolant }
        }
        Which::Thread => {
            CamOperation::TurnThread { name: n, tool: tool_n, params: serde_json::from_value::<CamTurnThreadParams>(rest).map_err(parse)?, coolant }
        }
    };
    op.validate().map_err(|e| bad(cmd, e.to_string()))?;
    let built = super::machining_turn_ops::build(s, &setup, &op).map_err(|e| bad(cmd, e))?;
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

fn kinds(which: Which) -> &'static [solidcraft_machining::ToolKind] {
    use solidcraft_machining::ToolKind as K;
    match which {
        Which::Groove => &[K::GroovingTool],
        Which::Part => &[K::PartingTool],
        Which::Drill => &[K::Drill, K::SpotDrill],
        Which::Thread => &[K::ThreadTurningTool],
    }
}

fn what(which: Which) -> &'static str {
    match which {
        Which::Groove => "grooving",
        Which::Part => "parting off",
        Which::Drill => "drilling along the axis",
        Which::Thread => "thread turning",
    }
}

fn side_of(s: CamTurnSide) -> TurnSide {
    match s {
        CamTurnSide::Outside => TurnSide::Outside,
        CamTurnSide::Inside => TurnSide::Inside,
    }
}

fn opt_len(s: &Session, e: &Option<Expr>, key: &str) -> std::result::Result<Option<f64>, String> {
    e.as_ref().map(|e| len(s, e, key)).transpose()
}

fn opt_plain(s: &Session, e: &Option<Expr>, key: &str) -> std::result::Result<Option<f64>, String> {
    e.as_ref().map(|e| plain(s, e, key)).transpose()
}

/// A speed or feed that must be above 0.
fn above_zero(v: Option<f64>, key: &str) -> std::result::Result<Option<f64>, String> {
    match v {
        Some(x) if !(x > 0.0 && x <= 1.0e5) => Err(format!("{key} must be above 0 and at most 100000 (got {x})")),
        other => Ok(other),
    }
}

/// The spindle speed limit of an operation: the same range as facing, roughing and finishing take (above 0, at most 1000000).
fn rpm_limit_of(v: Option<f64>) -> std::result::Result<Option<f64>, String> {
    match v {
        Some(x) if !(x > 0.0 && x <= 1.0e6) => Err("rpm_limit must be above 0 and at most 1000000".into()),
        other => Ok(other),
    }
}

/// Plans one of these operations: the parameters evaluated and their ranges checked, then the machining crate's planner.
pub(super) fn plan(s: &Session, op: &CamOperation, base: TurnBase, part: &[Vec<ProfileSeg>]) -> std::result::Result<TurnPlan, String> {
    match op {
        CamOperation::TurnGroove { params: g, .. } => {
            let mut p = GrooveParams::new(side_of(g.side), g.orientation == CamGrooveOrientation::Axial);
            p.contour = g.contour.map(|c| (c[0] as usize, c[1] as usize));
            p.from = opt_len(s, &g.from, "from")?;
            p.to = opt_len(s, &g.to, "to")?;
            p.bottom = opt_len(s, &g.bottom, "bottom")?;
            if let Some(v) = positive(s, &g.finish_allowance, "finish_allowance", true)? {
                p.finish_allowance = v;
            }
            if let Some(v) = positive(s, &g.overlap, "overlap", true)? {
                p.overlap = v;
            }
            p.peck = positive(s, &g.peck, "peck", true)?;
            if let Some(v) = positive(s, &g.chip_retract, "chip_retract", true)? {
                p.chip_retract = v;
            }
            p.feed = above_zero(opt_len(s, &g.feed, "feed")?, "feed")?;
            p.speed = above_zero(opt_plain(s, &g.speed, "speed")?, "speed")?;
            p.rpm_limit = rpm_limit_of(opt_plain(s, &g.rpm_limit, "rpm_limit")?)?;
            if let Some(v) = positive(s, &g.clearance, "clearance", true)? {
                p.clearance = v;
            }
            plan_groove(&GrooveRequest { part, base, params: p }).map_err(|e| e.to_string())
        }
        CamOperation::TurnPart { params: g, .. } => {
            let mut p = PartParams::new();
            p.z = opt_len(s, &g.z, "z")?;
            p.chamfer = positive(s, &g.chamfer, "chamfer", true)?;
            p.slow_from = positive(s, &g.slow_from, "slow_from", true)?;
            if let Some(v) = opt_plain(s, &g.slow_feed_percent, "slow_feed_percent")? {
                if !(v > 0.0 && v <= 100.0) {
                    return Err("slow_feed_percent must be above 0 and at most 100".into());
                }
                p.slow_percent = v;
            }
            p.pin = positive(s, &g.pin, "pin", true)?;
            p.feed = above_zero(opt_len(s, &g.feed, "feed")?, "feed")?;
            p.speed = above_zero(opt_plain(s, &g.speed, "speed")?, "speed")?;
            p.rpm_limit = rpm_limit_of(opt_plain(s, &g.rpm_limit, "rpm_limit")?)?;
            if let Some(v) = positive(s, &g.clearance, "clearance", true)? {
                p.clearance = v;
            }
            if let Some(v) = positive(s, &g.retract, "retract", true)? {
                p.retract = v;
            }
            plan_part(&PartRequest { part, base, params: p }).map_err(|e| e.to_string())
        }
        CamOperation::TurnDrill { params: g, .. } => {
            let depth = len(s, &g.depth, "depth")?;
            if !(depth > 0.0 && depth <= 1.0e4) {
                return Err("depth must be above 0 and at most 10000".into());
            }
            let mut p = TurnDrillParams::new(depth);
            p.kind = match g.kind {
                CamTurnDrillKind::Centre => TurnDrillKind::Centre,
                CamTurnDrillKind::Drill => TurnDrillKind::Drill,
                CamTurnDrillKind::Deep => TurnDrillKind::Deep,
            };
            p.z = opt_len(s, &g.z, "z")?;
            p.peck = positive(s, &g.peck, "peck", false)?;
            p.chip_retract = positive(s, &g.chip_retract, "chip_retract", true)?;
            p.dwell = opt_plain(s, &g.dwell, "dwell")?
                .map(|v| if v.is_finite() && (0.0..=1.0e4).contains(&v) { Ok(v) } else { Err("dwell must be 0 to 10000 seconds") })
                .transpose()?;
            p.feed = above_zero(opt_len(s, &g.feed, "feed")?, "feed")?;
            p.speed = above_zero(opt_plain(s, &g.speed, "speed")?, "speed")?;
            if let Some(v) = positive(s, &g.clearance, "clearance", true)? {
                p.clearance = v;
            }
            plan_turn_drill(&TurnDrillRequest { base, params: p }).map_err(|e| e.to_string())
        }
        CamOperation::TurnThread { params: g, .. } => {
            let diameter = g.diameter.as_ref().map(|e| len(s, e, "diameter")).transpose()?.ok_or("thread turning needs `diameter`")?;
            let length = len(s, &g.length, "length")?;
            if !(diameter > 0.0 && length > 0.0) {
                return Err("diameter and length must be above 0".into());
            }
            let mut p = TurnThreadParams::new(side_of(g.side), diameter, length);
            p.pitch = positive(s, &g.pitch, "pitch", false)?;
            p.z = opt_len(s, &g.z, "z")?;
            if g.starts > 0 {
                p.starts = g.starts;
            }
            p.depth = positive(s, &g.depth, "depth", false)?;
            p.infeed = match g.infeed {
                CamThreadInfeed::Radial => ThreadInfeed::Radial,
                CamThreadInfeed::Flank => ThreadInfeed::Flank,
            };
            if let Some(e) = &g.flank_reserve {
                let v = angle(s, e, "flank_reserve")?;
                if !(0.0..1.0).contains(&v) {
                    return Err("flank_reserve must be 0 to 57 degrees".into());
                }
                p.flank_reserve = v;
            }
            p.passes = g.passes;
            if let Some(n) = g.spring_passes {
                p.spring_passes = n;
            }
            p.run_in = positive(s, &g.run_in, "run_in", true)?;
            p.run_out = positive(s, &g.run_out, "run_out", true)?;
            p.rpm = above_zero(opt_plain(s, &g.rpm, "rpm")?, "rpm")?;
            if let Some(v) = positive(s, &g.clearance, "clearance", true)? {
                p.clearance = v;
            }
            plan_turn_thread(&TurnThreadRequest { part: Some(part), base, params: p }).map_err(|e| e.to_string())
        }
        _ => Err("not one of the grooving, parting, drilling or thread operations".into()),
    }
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

    /// A Ø25 end 20 long and a Ø40 part behind it, zero at the face, in a Ø44 stock, held at the far end; a turning tool (1),
    /// a grooving tool (2), a parting tool (3), a drill (4) and a thread tool (5).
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
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 2, "kind": "grooving_tool", "cutting_speed": 120, "feed_per_tooth": 0.08, "turning": {"insert": {"edge_length": 3.0, "corner_radius": 0.2}, "groove_width": 3.0, "holder": {"style": "blade"}}}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 3, "kind": "parting_tool", "cutting_speed": 110, "feed_per_tooth": 0.07, "turning": {"insert": {"edge_length": 3.0}, "groove_width": 3.0, "holder": {"style": "blade"}}}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 4, "kind": "drill", "diameter": 8, "flute_length": 40, "flutes": 2, "cutting_speed": 30, "feed_per_tooth": 0.04}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 5, "kind": "thread_turning_tool", "cutting_speed": 100, "turning": {"insert": {"edge_length": 6.0, "corner_radius": 0.1}, "thread_profile": "iso_metric", "holder": {"style": "blade"}}}),
        );
        s
    }

    fn near(a: &Value, b: f64) -> bool {
        a.as_f64().is_some_and(|a| (a - b).abs() < 1e-6)
    }

    /// The whole stepped shaft (facing, roughing, finishing, groove, thread, parting) on a lathe with constant surface speed is written by both
    /// lathe posts and read back within the post's precision; the facts worked out by hand: the first tool is T0101, the thread is
    /// G32 with F1.5 (a lead is the pitch times the starts), G96 comes with a limit G50 S3000 (the machine's), the drill and
    /// the thread run at a fixed speed (G97), and a machine that cannot turn or lacks constant surface speed is refused.
    #[test]
    fn a_stepped_shaft_is_posted_by_both_lathe_posts_and_read_back() {
        let mut s = lathe();
        run(
            &mut s,
            "machining.machines.save",
            json!({"id": "turn-a", "name": "Turn A", "post": "haas-lathe", "technologies": {"turning": true}, "lathe": {"constant_surface_speed": true, "css_rpm_limit": 3000, "turrets": 1, "stations_per_turret": 12}}),
        );
        run(&mut s, "machining.setup", json!({"name": "Turn", "machine": "turn-a"}));
        run(&mut s, "machining.turn.face", json!({"setup": "Turn", "name": "Face", "tool": 1}));
        run(&mut s, "machining.turn.rough", json!({"setup": "Turn", "name": "Rough", "tool": 1, "depth": 2.5, "allowance": 0.5}));
        run(&mut s, "machining.turn.finish", json!({"setup": "Turn", "name": "Finish", "tool": 1}));
        run(&mut s, "machining.turn.groove", json!({"setup": "Turn", "name": "Groove", "tool": 2, "from": -30, "to": -36, "bottom": 30}));
        run(
            &mut s,
            "machining.turn.thread",
            json!({"setup": "Turn", "name": "Thread", "tool": 5, "diameter": 25, "pitch": 1.5, "z": 0, "length": 15}),
        );
        run(&mut s, "machining.turn.part", json!({"setup": "Turn", "name": "Part", "tool": 3, "z": -50}));
        for post in ["haas-lathe", "sinumerik-iso-turn"] {
            let r = run(&mut s, "machining.post", json!({"setup": "Turn", "post": post}));
            let text = r["code"].as_str().unwrap();
            assert!(r["readback"]["within"].as_bool().unwrap(), "{post}: {}", r["readback"]);
            for word in ["T0101", "G50 S3000", "G96 S", "G32 X", "F1.5", "G97 S", "T0202", "T0505", "T0303"] {
                assert!(text.contains(word), "{post}: no `{word}` in\n{text}");
            }
            // Radius programming changes every X; the check uses the property too.
            let radius = run(&mut s, "machining.post", json!({"setup": "Turn", "post": post, "properties": {"diameterProgramming": false}}));
            assert_ne!(radius["code"], r["code"]);
            assert!(radius["readback"]["within"].as_bool().unwrap(), "{post}: {}", radius["readback"]);
        }
        // A machine that cannot turn, or has no constant surface speed, is refused with the reason.
        run(&mut s, "machining.machines.save", json!({"id": "mill-a", "name": "Mill A"}));
        run(&mut s, "machining.setup", json!({"name": "Turn", "machine": "mill-a"}));
        let e = s.execute("machining.post", &json!({"setup": "Turn", "post": "haas-lathe"})).unwrap_err().to_string();
        assert!(e.contains("cannot turn"), "{e}");
    }

    /// The spindle speed limit has the same range in grooving and parting as in facing, roughing and finishing: above 0, at most 1000000.
    #[test]
    fn the_spindle_limit_of_grooving_and_parting_has_an_upper_bound() {
        let mut s = lathe();
        let groove = |limit: Value| json!({"setup": "Turn", "name": "G", "tool": 2, "from": -30, "to": -36, "bottom": 30, "rpm_limit": limit});
        let part = |limit: Value| json!({"setup": "Turn", "name": "P", "tool": 3, "z": -50, "rpm_limit": limit});
        for (id, make) in [("machining.turn.groove", &groove as &dyn Fn(Value) -> Value), ("machining.turn.part", &part)] {
            for bad in [json!(2.0e6), json!(1.0e7), json!(0), json!(-5)] {
                let e = s.execute(id, &make(bad.clone())).unwrap_err().to_string();
                assert!(e.contains("rpm_limit"), "{id} {bad}: {e}");
            }
            run(&mut s, id, make(json!(2500)));
        }
    }

    #[test]
    fn grooving_parting_drilling_and_threading_are_planned_stored_and_shown() {
        let mut s = lathe();
        // A radial groove of 6 in the Ø40 part: 2 columns, the first to the floor less the allowance (r 15.1).
        let g = run(&mut s, "machining.turn.groove", json!({"setup": "Turn", "name": "Groove", "tool": 2, "from": -30, "to": -36, "bottom": 30}));
        assert_eq!(g["plan"]["levels"].as_array().unwrap().len(), 2, "{g}");
        assert!(near(&g["plan"]["levels"][0], 22.0 - 15.1) || near(&g["plan"]["levels"][0], 6.9), "{g}");
        let p = run(&mut s, "machining.turn.part", json!({"setup": "Turn", "name": "Part", "tool": 3, "z": -50, "chamfer": 0.5}));
        assert_eq!(p["plan"]["runs"], 1, "{p}");
        let d = run(
            &mut s,
            "machining.turn.drill",
            json!({"setup": "Turn", "name": "Drill", "tool": 4, "kind": "deep", "depth": 20, "peck": 5, "chip_retract": 1}),
        );
        assert_eq!(d["plan"]["levels"].as_array().unwrap().len(), 5, "{d}");
        assert_eq!(d["plan"]["css"], false);
        let t = run(
            &mut s,
            "machining.turn.thread",
            json!({"setup": "Turn", "name": "Thread", "tool": 5, "diameter": 25, "pitch": 1.5, "z": 0, "length": 15}),
        );
        // M25 x 1.5: ceil(3 + 3 x 1.5) = 8 passes and one spring pass, at the fixed speed 1000 x 100 / (pi x 25) = 1273.2 rev/min.
        assert_eq!(t["plan"]["runs"], 9, "{t}");
        assert!(near(&t["plan"]["rpm_limit"], 100_000.0 / (std::f64::consts::PI * 25.0)), "{t}");
        assert_eq!(t["plan"]["css"], false);
        assert!(near(&t["plan"]["feed"], 1.5), "the lead is the feed of a thread: {t}");
        // All four are shown with their own time; the thread moves and the spindle moves are in the list.
        let shown = run(&mut s, "machining.toolpaths", json!({"setup": "Turn"}));
        let ops = shown["operations"].as_array().unwrap();
        assert_eq!(ops.len(), 4, "{shown}");
        for op in ops {
            assert!(op.get("error").is_none(), "{op}");
            assert!(op["total_minutes"].as_f64().unwrap() > 0.0, "{op}");
            assert!(!op["feed"].as_array().unwrap().is_empty());
        }
        // Saved with the design and read again; the older kinds of operation are still there.
        let back = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
        assert_eq!(back.doc.machining.setups[0].operations.len(), 4);
        assert!(back.doc.format_pending.iter().any(|n| n == "machining-turn-ops"));
        // Posting is refused clearly.
        let e = fails(&mut s, "machining.post", json!({"setup": "Turn"}));
        assert!(e.contains("turning operation"), "{e}");
        // The same name replaces the operation.
        run(&mut s, "machining.turn.drill", json!({"setup": "Turn", "name": "Drill", "tool": 4, "depth": 10}));
        assert_eq!(s.doc.machining.setups[0].operations.len(), 4);
    }

    #[test]
    fn wrong_tools_and_hostile_parameters_are_refused_and_change_nothing() {
        let mut s = lathe();
        // Every operation wants its own kind of tool.
        for (cmd, tool, extra) in [
            ("machining.turn.groove", 1, json!({"from": -30, "to": -36, "bottom": 30})),
            ("machining.turn.groove", 3, json!({"from": -30, "to": -36, "bottom": 30})),
            ("machining.turn.part", 2, json!({})),
            ("machining.turn.drill", 1, json!({"depth": 10})),
            ("machining.turn.thread", 2, json!({"diameter": 25, "pitch": 1.5, "length": 10})),
            ("machining.turn.thread", 4, json!({"diameter": 25, "pitch": 1.5, "length": 10})),
        ] {
            let mut p = json!({"setup": "Turn", "name": "X", "tool": tool});
            p.as_object_mut().unwrap().extend(extra.as_object().unwrap().clone());
            let e = fails(&mut s, cmd, p);
            assert!(e.contains("needs a"), "{cmd} tool {tool}: {e}");
        }
        // A turning tool is no grooving tool, a grooving tool is no turning tool.
        let e = fails(&mut s, "machining.turn.finish", json!({"setup": "Turn", "name": "F", "tool": 2}));
        assert!(e.contains("turning tool") || e.contains("turning roughs"), "{e}");
        let groove = json!({"setup": "Turn", "name": "G", "tool": 2, "from": -30, "to": -36, "bottom": 30});
        for (key, bad) in [
            ("nonsense", json!(1)),
            ("from", json!(-36)),
            ("bottom", json!(-3)),
            ("bottom", json!(60)),
            ("bottom", json!("zz")),
            ("overlap", json!(3)),
            ("overlap", json!(-1)),
            ("finish_allowance", json!(-0.1)),
            ("peck", json!(-1)),
            ("feed", json!(0)),
            ("speed", json!(-5)),
            ("clearance", json!("1e12")),
            ("contour", json!([4, 1])),
            ("orientation", json!("diagonal")),
        ] {
            let mut p = groove.clone();
            p[key] = bad.clone();
            fails(&mut s, "machining.turn.groove", p);
        }
        // Too narrow for the tool, a contour with a `from`.
        let mut p = groove.clone();
        p["to"] = json!(-31);
        let e = fails(&mut s, "machining.turn.groove", p);
        assert!(e.contains("narrower"), "{e}");
        let mut p = groove.clone();
        p["contour"] = json!([0, 1]);
        fails(&mut s, "machining.turn.groove", p);
        for (cmd, p) in [
            ("machining.turn.part", json!({"slow_feed_percent": 0})),
            ("machining.turn.part", json!({"slow_feed_percent": 101})),
            ("machining.turn.part", json!({"chamfer": -1})),
            ("machining.turn.part", json!({"chamfer": 30})),
            ("machining.turn.part", json!({"z": 500})),
            ("machining.turn.drill", json!({"depth": 0})),
            ("machining.turn.drill", json!({"depth": -4})),
            ("machining.turn.drill", json!({"depth": 300})),
            ("machining.turn.drill", json!({"depth": "x"})),
            ("machining.turn.thread", json!({"diameter": 25, "length": 10, "pitch": 0})),
            ("machining.turn.thread", json!({"diameter": 25, "length": -2, "pitch": 1.5})),
            ("machining.turn.thread", json!({"diameter": 25, "length": 10, "pitch": 1.5, "starts": 9})),
            ("machining.turn.thread", json!({"diameter": 25, "length": 10, "pitch": 1.5, "flank_reserve": 80})),
            ("machining.turn.thread", json!({"diameter": 25, "length": 10, "pitch": 1.5, "rpm": 0})),
            ("machining.turn.thread", json!({"diameter": 21.3, "length": 10})),
        ] {
            let tool = if cmd.ends_with("part") {
                3
            } else if cmd.ends_with("drill") {
                4
            } else {
                5
            };
            let mut q = json!({"setup": "Turn", "name": "X", "tool": tool});
            q.as_object_mut().unwrap().extend(p.as_object().unwrap().clone());
            fails(&mut s, cmd, q);
        }
        // Thread turning needs the diameter and the length; the drill its depth.
        fails(&mut s, "machining.turn.thread", json!({"setup": "Turn", "name": "X", "tool": 5, "length": 10}));
        fails(&mut s, "machining.turn.drill", json!({"setup": "Turn", "name": "X", "tool": 4}));
        assert!(s.doc.machining.setups[0].operations.is_empty(), "nothing was stored");
    }

    #[test]
    fn the_numbers_are_expressions_of_the_designs_parameters() {
        let mut s = lathe();
        run(&mut s, "parameters.add", json!({"name": "groove_w", "expression": "6 mm"}));
        run(&mut s, "parameters.add", json!({"name": "hole", "expression": "20 mm"}));
        let a = run(
            &mut s,
            "machining.turn.groove",
            json!({"setup": "Turn", "name": "A", "tool": 2, "from": -30, "to": "-30 - groove_w", "bottom": "2 * 15"}),
        );
        let b = run(&mut s, "machining.turn.groove", json!({"setup": "Turn", "name": "B", "tool": 2, "from": -30, "to": -36, "bottom": 30}));
        assert_eq!(a["plan"]["levels"], b["plan"]["levels"], "{a} {b}");
        let d = run(&mut s, "machining.turn.drill", json!({"setup": "Turn", "name": "D", "tool": 4, "depth": "hole"}));
        assert!(d["plan"]["contour_length"].as_f64().unwrap() > 20.0, "{d}");
        // Kept as written: a changed parameter moves the plan.
        run(&mut s, "parameters.change", json!({"name": "groove_w", "expression": "9 mm"}));
        let shown = run(&mut s, "machining.toolpaths", json!({"setup": "Turn"}));
        assert!(shown["operations"].as_array().unwrap().iter().all(|o| o.get("error").is_none()), "{shown}");
        let e = fails(&mut s, "machining.turn.thread", json!({"setup": "Turn", "name": "T", "tool": 5, "diameter": "unknown_param", "length": 10}));
        assert!(e.contains("diameter"), "{e}");
    }
}
