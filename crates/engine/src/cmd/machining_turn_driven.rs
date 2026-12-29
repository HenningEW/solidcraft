//! The driven-tool operations `machining.turn.driven.face_drill`, `.face_mill`, `.lateral_drill` and `.lateral_mill`:
//! drilling and milling with a live tool in the turret on the end face (the C axis positions or interpolates the
//! workpiece) or on the cylinder (radial work at a Z and a C angle, with a Y offset where the machine has a Y axis).
//! They work on the setup's stock like the other turning operations, are planned by the machining crate's
//! `turn_driven` and store a `CamOperation::TurnDriven`. Every number is an expression of the design's parameters.

use serde_json::{Value, json};
use solidcraft_doc::Expr;
use solidcraft_doc::machining::{CamDrivenKind, CamDrivenShape, CamFacePoint, CamOperation, CamSetup, CamSide, CamTurnDrivenParams, MAX_OPS};
use solidcraft_machining::Side;
use solidcraft_machining::turn_driven::{
    DrivenBase, DrivenCommon, DrivenPlan, FaceDrillParams, FaceMillParams, FaceShape, LateralDrillParams, LateralMillParams, bolt_circle,
    plan_face_drill, plan_face_mill, plan_lateral_drill, plan_lateral_mill,
};

use super::CommandSpec;
use super::machining::{coolant_param, engine_lead, live_setup};
use super::machining_turn::turn_geometry;
use super::machining_turn_ops::{angle, len, plain, positive, sections_of};
use crate::params::{bad, num, str_};
use crate::schema::machining::{DrivenOpResult, DrivenPlanInfo, TurnDrivenParams as Args};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const FACE_DRILL: TypedContract<Args> = TypedContract::new();
const FACE_MILL: TypedContract<Args> = TypedContract::new();
const LATERAL_DRILL: TypedContract<Args> = TypedContract::new();
const LATERAL_MILL: TypedContract<Args> = TypedContract::new();

const COMMON: &str = "setup; name; tool (a drill or mill defined with `driven: true`; the setup's machine needs driven tools and a C axis); depth (below the face or the surface; a drill's point goes deeper); \
     feed? (mm/min), plunge_feed?, speed? (the live tool's rev/min; default the tool's), clearance? (default 5), retract? (default 2); coolant?. Every length is in the design's unit, angles in degrees. The path is written as single moves \
     (no canned cycle); the main spindle stops and the live tool runs. ";

const RESULT: &str = "→ {setup, operation, warnings, plan: {mode, holes, rpm, feed, depth, y_offset, minutes}}";

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("machining.turn.driven.face_drill", "Driven Face Drilling", crate::checked!("machining.turn.driven.face_drill", face_drill))
        .icon("hole")
        .contract(&FACE_DRILL)
        .output(output_schema_for::<DrivenOpResult>)
        .params(concat!(
            "setup; name; tool; holes?: [{x, y}] (positions on the end face in the work coordinates) and/or bolt_circle?: {count, pcd, start_angle? (default 0), center?: {x, y}}; depth; peck? (mm), dwell? (s); feed?, plunge_feed?, speed?, clearance?, retract?; coolant?. \
             Axial holes in the end face of the stock, parallel to the axis; the C axis turns the workpiece to each hole (Cartesian interpolation: X and Y are written, the control converts). The tool must be a driven drill; a hole must lie inside the stock, outside a bore and in the free stretch. ",
            "→ {setup, operation, warnings, plan: {mode, holes, rpm, feed, depth, y_offset, minutes}}"
        )),
    CommandSpec::new("machining.turn.driven.face_mill", "Driven Face Milling", crate::checked!("machining.turn.driven.face_mill", face_mill))
        .icon("settings")
        .contract(&FACE_MILL)
        .output(output_schema_for::<DrivenOpResult>)
        .params(concat!(
            "setup; name; tool (a driven end mill); shape: {shape: circle (center?, diameter) | rectangle (center?, width, height, angle?) | polygon (corners: [{x, y}, ...])}; pocket? (true: clear the whole shape; false: follow its edge, default), side? (outside|inside (default)|on; for a contour), \
             depth; stepdown?, stepover? (a pocket; default 0.4 of the diameter), climb? (default true), allowance?, lead_in?, lead_out? ({kind: none|linear|arc, size?, extension?}), sections? (feeds along the shape's contour, as in `machining.op.contour`); feed?, plunge_feed?, speed?, clearance?, retract?; coolant?. \
             A pocket or contour in the end face with the C axis interpolating (X, Y written, the control converts). A path must never cross the spindle axis: a shape around the centre with its pocket clearing, or an edge through it, is refused (use a contour around the centre or a shape beside it). ",
            "→ {setup, operation, warnings, plan: {mode, holes, rpm, feed, depth, y_offset, minutes}}"
        )),
    CommandSpec::new("machining.turn.driven.lateral_drill", "Driven Radial Drilling", crate::checked!("machining.turn.driven.lateral_drill", lateral_drill))
        .icon("hole")
        .contract(&LATERAL_DRILL)
        .output(output_schema_for::<DrivenOpResult>)
        .params(concat!(
            "setup; name; tool (a driven drill); places: [{z, c}] (Z along the axis and the C angle in degrees of each hole); depth (below the surface along the tool); peck?, dwell?; y_offset? (the tool's line is off the axis by this much; needs a machine with a Y axis); feed?, plunge_feed?, speed?, clearance?, retract?; coolant?. \
             Radial holes in the cylinder: the C axis positions the workpiece, X feeds. The hole must lie in the free stretch and not reach past the axis or into a bore. ",
            "→ {setup, operation, warnings, plan: {mode, holes, rpm, feed, depth, y_offset, minutes}}"
        )),
    CommandSpec::new("machining.turn.driven.lateral_mill", "Driven Cylinder Milling", crate::checked!("machining.turn.driven.lateral_mill", lateral_mill))
        .icon("settings")
        .contract(&LATERAL_MILL)
        .output(output_schema_for::<DrivenOpResult>)
        .params(concat!(
            "setup; name; tool (a driven end mill); places: [{z, c}, ...] (the tool centre's line on the unrolled cylinder, at least two points; straight between them: C and Z are interpolated at once, so a curve needs close points); depth (below the surface, along the tool); stepdown? (levels, the direction turns at each); y_offset?; feed?, plunge_feed?, speed?, clearance?, retract?; coolant?. \
             A groove or contour on the surface. ",
            "→ {setup, operation, warnings, plan: {mode, holes, rpm, feed, depth, y_offset, minutes}}"
        )),
];

fn face_drill(s: &mut Session, p: &Value) -> Result<Value> {
    run(s, p, "machining.turn.driven.face_drill", CamDrivenKind::FaceDrill)
}

fn face_mill(s: &mut Session, p: &Value) -> Result<Value> {
    run(s, p, "machining.turn.driven.face_mill", CamDrivenKind::FaceMill)
}

fn lateral_drill(s: &mut Session, p: &Value) -> Result<Value> {
    run(s, p, "machining.turn.driven.lateral_drill", CamDrivenKind::LateralDrill)
}

fn lateral_mill(s: &mut Session, p: &Value) -> Result<Value> {
    run(s, p, "machining.turn.driven.lateral_mill", CamDrivenKind::LateralMill)
}

fn run(s: &mut Session, p: &Value, cmd: &str, kind: CamDrivenKind) -> Result<Value> {
    let _ = (COMMON, RESULT);
    serde_json::from_value::<Args>(p.clone()).map(drop).map_err(|e| bad(cmd, e.to_string()))?;
    let setup_name = str_(p, "setup").map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "`setup` is required"))?.to_string();
    let name = str_(p, "name").map(str::trim).filter(|n| !n.is_empty() && n.len() <= 128).ok_or_else(|| bad(cmd, "`name` is required"))?.to_string();
    let tool_n = num(p, "tool")
        .filter(|n| *n >= 1.0 && n.fract() == 0.0 && *n < 1.0e9)
        .map(|n| n as u32)
        .ok_or_else(|| bad(cmd, "`tool` must be a tool number"))?;
    let tool = s.doc.machining.tool(tool_n).cloned().ok_or_else(|| bad(cmd, format!("no tool {tool_n} (machining.tool.define first)")))?;
    if tool.kind.turns() || !tool.driven {
        return Err(bad(cmd, format!("tool {tool_n} is not a driven tool: define a drill or a mill with `driven: true` (machining.tool.define)")));
    }
    let mut rest = p.clone();
    if let Some(m) = rest.as_object_mut() {
        for k in ["setup", "name", "tool", "coolant"] {
            m.remove(k);
        }
        m.insert("kind".into(), serde_json::to_value(kind).map_err(|e| bad(cmd, e.to_string()))?);
    }
    let setup = live_setup(s, &setup_name).map_err(|e| bad(cmd, e))?;
    let coolant = coolant_param(cmd, p, tool.coolant)?;
    let params: CamTurnDrivenParams = serde_json::from_value(rest).map_err(|e| bad(cmd, e.to_string()))?;
    let op = CamOperation::TurnDriven { name: name.clone(), tool: tool_n, params, coolant };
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
    let result = DrivenOpResult { setup: setup_name, operation: name, warnings: built.warnings, plan: built.info };
    serde_json::to_value(result).map_err(|e| bad(cmd, e.to_string()))
}

/// A planned driven operation.
pub(super) struct DrivenBuilt {
    pub(super) plan: DrivenPlan,
    pub(super) warnings: Vec<String>,
    pub(super) info: DrivenPlanInfo,
}

fn face_point(s: &Session, p: &CamFacePoint, key: &str) -> std::result::Result<[f64; 2], String> {
    Ok([len(s, &p.x, &format!("{key} x"))?, len(s, &p.y, &format!("{key} y"))?])
}

fn opt_len(s: &Session, e: &Option<Expr>, key: &str) -> std::result::Result<Option<f64>, String> {
    e.as_ref().map(|e| len(s, e, key)).transpose()
}

fn opt_plain(s: &Session, e: &Option<Expr>, key: &str) -> std::result::Result<Option<f64>, String> {
    e.as_ref().map(|e| plain(s, e, key)).transpose()
}

fn common(s: &Session, g: &CamTurnDrivenParams) -> std::result::Result<DrivenCommon, String> {
    let mut c = DrivenCommon {
        speed: opt_plain(s, &g.speed, "speed")?,
        feed: opt_len(s, &g.feed, "feed")?,
        plunge_feed: opt_len(s, &g.plunge_feed, "plunge_feed")?,
        ..DrivenCommon::default()
    };
    if let Some(v) = positive(s, &g.clearance, "clearance", true)? {
        c.clearance = v;
        c.retract = c.retract.min(v);
    }
    if let Some(v) = positive(s, &g.retract, "retract", true)? {
        c.retract = v;
    }
    Ok(c)
}

/// Plans the driven operation `op` of `setup`: the parameters evaluated and their ranges checked, then the machining crate's planner.
pub(super) fn build(s: &Session, setup: &CamSetup, op: &CamOperation) -> std::result::Result<DrivenBuilt, String> {
    let CamOperation::TurnDriven { params: g, .. } = op else { return Err("not a driven-tool operation".into()) };
    let tool = s.doc.machining.tool(op.tool()).ok_or_else(|| format!("there is no tool {}", op.tool()))?;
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
    let machine = super::machining_machines::for_setup(setup);
    let base = DrivenBase { stock: rect, free_z, chuck_at_max_z, tool, machine: machine.as_ref() };
    let c = common(s, g)?;
    let depth = len(s, &g.depth, "depth")?;
    let peck = positive(s, &g.peck, "peck", false)?;
    let dwell = opt_plain(s, &g.dwell, "dwell")?
        .map(|v| if v.is_finite() && (0.0..=1.0e4).contains(&v) { Ok(v) } else { Err("dwell must be 0 to 10000 seconds") })
        .transpose()?
        .unwrap_or(0.0);
    let y_offset = opt_len(s, &g.y_offset, "y_offset")?.unwrap_or(0.0);
    let mut warnings = geo.warnings.clone();
    let plan = match g.kind {
        CamDrivenKind::FaceDrill => {
            let mut holes = Vec::new();
            for (i, h) in g.holes.iter().enumerate() {
                holes.push(face_point(s, h, &format!("hole {}", i + 1))?);
            }
            if let Some(b) = &g.bolt_circle {
                let count = plain(s, &b.count, "count")?;
                if !((1.0..=10_000.0).contains(&count) && count.fract() == 0.0) {
                    return Err("bolt circle: the count must be a whole number from 1 to 10000".into());
                }
                let center = b.center.as_ref().map(|p| face_point(s, p, "center")).transpose()?.unwrap_or([0.0, 0.0]);
                let start = b.start_angle.as_ref().map(|e| angle(s, e, "start_angle")).transpose()?.unwrap_or(0.0).to_degrees();
                holes.extend(bolt_circle(count as usize, len(s, &b.pcd, "pcd")?, start, center).map_err(|e| e.to_string())?);
            }
            plan_face_drill(&base, &FaceDrillParams { common: c, holes, depth, peck, dwell }).map_err(|e| e.to_string())?
        }
        CamDrivenKind::FaceMill => {
            let shape = match &g.shape {
                Some(CamDrivenShape::Circle { center, diameter }) => FaceShape::Circle {
                    center: center.as_ref().map(|p| face_point(s, p, "center")).transpose()?.unwrap_or([0.0, 0.0]),
                    diameter: len(s, diameter, "diameter")?,
                },
                Some(CamDrivenShape::Rectangle { center, width, height, angle: a }) => FaceShape::Rectangle {
                    center: center.as_ref().map(|p| face_point(s, p, "center")).transpose()?.unwrap_or([0.0, 0.0]),
                    width: len(s, width, "width")?,
                    height: len(s, height, "height")?,
                    angle: a.as_ref().map(|e| angle(s, e, "angle")).transpose()?.unwrap_or(0.0).to_degrees(),
                },
                Some(CamDrivenShape::Polygon { corners }) => {
                    let mut pts = Vec::new();
                    for (i, p) in corners.iter().enumerate() {
                        pts.push(face_point(s, p, &format!("corner {}", i + 1))?);
                    }
                    FaceShape::Polygon(pts)
                }
                None => return Err("face milling needs a shape".into()),
            };
            let lead = |l: &Option<solidcraft_doc::machining::CamLead>, key: &str| {
                l.as_ref().map(|l| engine_lead(s, l, key)).transpose().map(Option::unwrap_or_default)
            };
            let sections = sections_of(s, &g.sections, 1.0e6)?;
            plan_face_mill(
                &base,
                &FaceMillParams {
                    common: c,
                    shape,
                    pocket: g.pocket,
                    side: match g.side {
                        CamSide::Outside | CamSide::Auto => Side::Outside,
                        CamSide::Inside => Side::Inside,
                        CamSide::On => Side::On,
                    },
                    depth,
                    stepdown: positive(s, &g.stepdown, "stepdown", false)?,
                    stepover: positive(s, &g.stepover, "stepover", false)?,
                    climb: g.climb,
                    allowance: positive(s, &g.allowance, "allowance", true)?.unwrap_or(0.0),
                    lead_in: lead(&g.lead_in, "lead_in")?,
                    lead_out: lead(&g.lead_out, "lead_out")?,
                    sections,
                },
            )
            .map_err(|e| e.to_string())?
        }
        CamDrivenKind::LateralDrill | CamDrivenKind::LateralMill => {
            let mut places = Vec::new();
            for (i, p) in g.places.iter().enumerate() {
                places.push([len(s, &p.z, &format!("place {} z", i + 1))?, angle(s, &p.c, &format!("place {} c", i + 1))?.to_degrees()]);
            }
            if g.kind == CamDrivenKind::LateralDrill {
                plan_lateral_drill(&base, &LateralDrillParams { common: c, holes: places, depth, peck, dwell, y_offset })
                    .map_err(|e| e.to_string())?
            } else {
                plan_lateral_mill(
                    &base,
                    &LateralMillParams { common: c, points: places, depth, stepdown: positive(s, &g.stepdown, "stepdown", false)?, y_offset },
                )
                .map_err(|e| e.to_string())?
            }
        }
    };
    solidcraft_machining::turn_driven::check_speed(plan.rpm, machine.as_ref()).map_err(|e| e.to_string())?;
    warnings.extend(plan.warnings.iter().cloned());
    warnings.push("driven operations are not shown in the turning simulation (the column model cannot hold work off the axis): `machining.turn.simulate` lists them as not simulated".into());
    let rapid_rate = super::machining_rough::machine(setup).2.unwrap_or(5000.0);
    let minutes = plan.minutes + plan.path.stats().rapid_length / rapid_rate.max(1.0);
    let info = DrivenPlanInfo {
        mode: plan.work.mode.key().into(),
        holes: plan.holes as u32,
        rpm: plan.rpm,
        feed: plan.feed,
        depth,
        y_offset: plan.work.y_offset,
        minutes,
    };
    Ok(DrivenBuilt { plan, warnings, info })
}

/// The JSON `machining.toolpaths` shows for a driven operation.
pub(super) fn info_json(info: &DrivenPlanInfo) -> Value {
    json!({"driven": {"mode": info.mode, "holes": info.holes, "rpm": info.rpm, "feed": info.feed, "depth": info.depth, "y_offset": info.y_offset, "minutes": info.minutes}})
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

    fn near(a: &Value, b: f64, tol: f64) -> bool {
        a.as_f64().is_some_and(|a| (a - b).abs() <= tol)
    }

    /// The Ø25 / Ø40 shaft in a Ø44 stock (z from -80 to 1, held from -80 to -60), a lathe with driven tools, a C axis and (`y`) a Y axis,
    /// a driven drill (6) and a driven end mill (7), a plain drill (8).
    fn lathe(c_axis: bool, y: bool) -> Session {
        let mut s = Session::default();
        run(&mut s, "sketch.create", json!({"plane": {"origin": [0, 0, 0], "x_dir": [1, 0, 0], "y_dir": [0, 0, 1]}}));
        run(&mut s, "sketch.line", json!({"points": [[0, 0], [12.5, 0], [12.5, -20], [20, -20], [20, -50], [0, -50]], "closed": true}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.revolve", json!({"axis": "Z", "angle": "360 deg", "body_name": "Shaft"}));
        run(
            &mut s,
            "machining.machines.save",
            json!({"id": format!("live-{c_axis}-{y}"), "name": "Live", "post": "haas-lathe", "technologies": {"turning": true}, "lathe": {"driven_tools": true, "c_axis": c_axis, "y_axis": y, "constant_surface_speed": true, "css_rpm_limit": 3000, "turrets": 1, "stations_per_turret": 12}}),
        );
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Turn", "machine": format!("live-{c_axis}-{y}"), "stock_spec": {"kind": "relative_cylinder", "radial_offset": 2, "front_offset": 1, "back_offset": 30, "round_up": 0},
                   "workholding": {"kind": "chuck", "end": "min", "length": 20, "diameter": 100, "body_length": 30}}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 6, "kind": "drill", "diameter": 6, "flute_length": 30, "flutes": 2, "spindle_rpm": 3000, "feed": 300, "tip_angle": 118, "driven": true, "station": 6}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 7, "kind": "flat_endmill", "diameter": 4, "flute_length": 12, "flutes": 2, "spindle_rpm": 6000, "feed": 400, "plunge_feed": 100, "driven": true, "station": 7}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 8, "kind": "drill", "diameter": 6, "flute_length": 30, "flutes": 2, "spindle_rpm": 3000, "feed": 300}),
        );
        s
    }

    #[test]
    fn a_bolt_circle_is_drilled_with_single_moves_written_with_the_live_tool_and_read_back() {
        let mut s = lathe(true, false);
        let r = run(
            &mut s,
            "machining.turn.driven.face_drill",
            json!({"setup": "Turn", "name": "Bolts", "tool": 6, "bolt_circle": {"count": 6, "pcd": 30}, "depth": 8}),
        );
        assert_eq!((r["plan"]["mode"].as_str(), r["plan"]["holes"].as_u64()), (Some("face"), Some(6)), "{r}");
        assert!(near(&r["plan"]["rpm"], 3000.0, 1e-9) && near(&r["plan"]["feed"], 300.0, 1e-9) && near(&r["plan"]["depth"], 8.0, 1e-9), "{r}");
        let post = run(&mut s, "machining.post", json!({"setup": "Turn", "post": "haas-lathe"}));
        let text = post["code"].as_str().unwrap();
        for line in ["G17", "G98", "P3000 M133", "G112", "G113", "M135", "G18"] {
            assert!(text.lines().any(|l| l == line), "no `{line}` in\n{text}");
        }
        // The first hole of the circle of diameter 30 at angle 0: X15 Y0 (derived: 15 cos 0, 15 sin 0).
        assert!(text.lines().any(|l| l.contains("X15") && l.contains("Y0")), "{text}");
        // No canned drilling cycle is written.
        assert!(!text.contains("G81") && !text.contains("G83") && !text.contains("G73"), "{text}");
        assert!(post["readback"]["within"].as_bool().unwrap(), "{}", post["readback"]);
        // Shown with its time by machining.toolpaths, and listed as not simulated by the turning simulation, with the drilled volume worked out.
        let t = run(&mut s, "machining.toolpaths", json!({"setup": "Turn"}));
        assert!(t["operations"].as_array().unwrap().iter().all(|o| o.get("error").is_none()), "{t}");
        let sim = run(&mut s, "machining.turn.simulate", json!({"setup": "Turn"}));
        let op = &sim["operations"].as_array().unwrap()[0];
        assert_eq!((op["kind"].as_str(), op["simulated"].as_bool()), (Some("driven"), Some(false)), "{op}");
        // 6 holes: pi 3^2 (8 + 1.8026 / 3) = 243.19 mm^3 each = 1459.1 mm^3.
        let note = op["notes"].to_string();
        assert!(note.contains("not simulated") && note.contains("1459."), "{note}");
        // A hole on the axis is simulated as a drilled column: pi 3^2 x 8 and the cone of the point.
        run(&mut s, "machining.op.remove", json!({"setup": "Turn", "name": "Bolts"}));
        run(
            &mut s,
            "machining.turn.driven.face_drill",
            json!({"setup": "Turn", "name": "Centre", "tool": 6, "holes": [{"x": 0, "y": 0}], "depth": 8}),
        );
        let sim = run(&mut s, "machining.turn.simulate", json!({"setup": "Turn"}));
        let op = &sim["operations"].as_array().unwrap()[0];
        assert_eq!(op["simulated"].as_bool(), Some(true), "{op}");
        // The column: pi 3^2 x 8 + the cone pi 3^2 x 1.8026 / 3 = 243.2 mm^3, within one cell of grid error.
        assert!(near(&op["removed_volume"], 243.2, 15.0), "{op}");
    }

    #[test]
    fn what_the_tool_or_the_machine_cannot_do_is_refused_with_the_reason() {
        let mut s = lathe(true, false);
        let hole = json!({"setup": "Turn", "name": "H", "tool": 6, "holes": [{"x": 10, "y": 0}], "depth": 5});
        // A tool that is not driven.
        let mut p = hole.clone();
        p["tool"] = json!(8);
        assert!(fails(&mut s, "machining.turn.driven.face_drill", p).contains("not a driven tool"));
        // A Y offset without a Y axis, and with one.
        let radial = json!({"setup": "Turn", "name": "R", "tool": 6, "places": [{"z": -40, "c": 90}], "depth": 5, "y_offset": 3});
        assert!(fails(&mut s, "machining.turn.driven.lateral_drill", radial.clone()).contains("no Y axis"));
        // A hole in the part beyond the stock, one in the chuck, a pocket path through the axis.
        let mut p = hole.clone();
        p["holes"] = json!([{"x": 21, "y": 0}]);
        assert!(fails(&mut s, "machining.turn.driven.face_drill", p).contains("beyond the stock"));
        let held = json!({"setup": "Turn", "name": "R", "tool": 6, "places": [{"z": -70, "c": 0}], "depth": 5});
        assert!(fails(&mut s, "machining.turn.driven.lateral_drill", held).contains("free stretch"));
        let through = json!({"setup": "Turn", "name": "M", "tool": 7, "shape": {"shape": "polygon", "corners": [{"x": 0, "y": 0}, {"x": 10, "y": 5}, {"x": 10, "y": -5}]}, "side": "on", "depth": 2});
        assert!(fails(&mut s, "machining.turn.driven.face_mill", through).contains("axis"));
        // A machine without a C axis or without a Y axis.
        let mut no_c = lathe(false, false);
        assert!(fails(&mut no_c, "machining.turn.driven.face_drill", hole).contains("no C axis"));
        let mut with_y = lathe(true, true);
        let r = run(&mut with_y, "machining.turn.driven.lateral_drill", radial);
        assert!(near(&r["plan"]["y_offset"], 3.0, 1e-9), "{r}");
        // Unknown and missing parameters.
        assert!(fails(&mut s, "machining.turn.driven.face_drill", json!({"setup": "Turn", "name": "X", "tool": 6, "depth": 5})).contains("holes"));
        assert!(
            fails(
                &mut s,
                "machining.turn.driven.lateral_mill",
                json!({"setup": "Turn", "name": "X", "tool": 7, "places": [{"z": -40, "c": 0}], "depth": 2})
            )
            .contains("2 or more")
        );
    }

    #[test]
    fn a_groove_and_a_face_pocket_are_written_with_c_and_read_back() {
        let mut s = lathe(true, true);
        let g = run(
            &mut s,
            "machining.turn.driven.lateral_mill",
            json!({"setup": "Turn", "name": "Groove", "tool": 7, "places": [{"z": -40, "c": 0}, {"z": -40, "c": "180 deg"}], "depth": 2, "stepdown": 1}),
        );
        assert_eq!(g["plan"]["mode"], "lateral");
        let p = run(
            &mut s,
            "machining.turn.driven.face_mill",
            json!({"setup": "Turn", "name": "Pocket", "tool": 7, "shape": {"shape": "circle", "center": {"x": 10, "y": 0}, "diameter": 12}, "pocket": true, "depth": 3, "stepdown": 1.5}),
        );
        assert_eq!(p["plan"]["mode"], "face");
        for post in ["haas-lathe", "sinumerik-iso-turn"] {
            let r = run(&mut s, "machining.post", json!({"setup": "Turn", "post": post}));
            let text = r["code"].as_str().unwrap();
            assert!(text.lines().any(|l| l.starts_with("C180")), "{post}: no C180 in\n{text}");
            assert!(r["readback"]["within"].as_bool().unwrap(), "{post}: {}", r["readback"]);
        }
        // Stored, listed and removable like the other operations.
        let list = run(&mut s, "machining.toolpaths", json!({"setup": "Turn"}));
        assert_eq!(list["operations"].as_array().unwrap().len(), 2);
    }
}
