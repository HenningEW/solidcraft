//! The measuring operation `machining.op.measure`: measuring with a touch probe (a tool of kind `probe`). The operation keeps only the
//! machine-neutral task (what is measured, where, how far and how fast the probe travels, what becomes of the result); the post writes the
//! measuring cycles of its control from it. The probe's calibration is determined on the machine and used by the control: nothing is
//! calculated with it here.

use serde_json::{Value, json};
use solidcraft_doc::machining::{CamOperation, MAX_OPS};
use solidcraft_machining::{MeasureParams, ToolKind};

use super::CommandSpec;
use super::machining::live_setup;
use crate::params::{bad, num, str_};
use crate::{Result, Session};

const CMD: &str = "machining.op.measure";

/// What the parameters may hold: anything else is a typing mistake the format would swallow.
const KEYS: &[&str] =
    &["kind", "position", "from_positive", "diameter", "inside", "travel", "feed", "clearance", "tolerance", "target", "setup", "name", "tool"];

pub static COMMANDS: &[CommandSpec] = &[CommandSpec::new(CMD, "Measure with Probe", measure_cmd).icon("measure").params(
    "setup; name; tool (a touch probe: kind `probe`); kind: edge_x|edge_y|edge_z|circle (an edge or face square to X or Y, the top surface in Z, a bore or boss); \
     position: [x, y, z] (the nominal point in work coordinates: the edge's place on its axis and where the probe goes along the others, Z the height it works at; \
     for edge_z the nominal height at x and y; for a circle its centre and the height); from_positive? (an edge: the probe comes from the positive side, default true); \
     diameter? and inside? (a circle: the nominal diameter, a bore (default true) or a boss); travel? (mm on each side of the nominal point, default 5); \
     feed? (the measuring feed, mm/min, default 100); clearance? (absolute Z the probe travels at, default 10; above everything it passes); tolerance? (mm, 0: not checked); \
     target?: {what: report (default)} | {what: origin, offset: 1…6} | {what: tool_offset, tool, value?: length|radius, wear?}. \
     The post writes the measuring cycle of its control (`onMeasure`) and uses the probe calibration of the machine. The simulation shows the probe moves and takes nothing away. → {setup, operation, moves}",
)];

fn measure_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    if let Some(map) = p.as_object()
        && let Some(unknown) = map.keys().find(|k| !KEYS.contains(&k.as_str()))
    {
        return Err(bad(CMD, format!("unknown parameter `{unknown}`")));
    }
    let setup_name = str_(p, "setup").map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| bad(CMD, "`setup` is required"))?.to_string();
    let name = str_(p, "name").map(str::trim).filter(|n| !n.is_empty() && n.len() <= 128).ok_or_else(|| bad(CMD, "`name` is required"))?.to_string();
    let tool_n = num(p, "tool")
        .filter(|n| *n >= 1.0 && n.fract() == 0.0 && *n < 1.0e9)
        .map(|n| n as u32)
        .ok_or_else(|| bad(CMD, "`tool` must be a tool number"))?;
    let tool = s.doc.machining.tool(tool_n).ok_or_else(|| bad(CMD, format!("no tool {tool_n} (machining.tool.define first)")))?;
    if tool.kind != ToolKind::Probe {
        return Err(bad(CMD, format!("tool {tool_n} is a {}: a measuring operation needs a touch probe (kind `probe`)", tool.kind.label())));
    }
    let mut rest = p.clone();
    if let Some(m) = rest.as_object_mut() {
        for k in ["setup", "name", "tool"] {
            m.remove(k);
        }
    }
    let params: MeasureParams = serde_json::from_value(rest).map_err(|e| bad(CMD, e.to_string()))?;
    let path = params.path().map_err(|e| bad(CMD, e.to_string()))?;
    live_setup(s, &setup_name).map_err(|e| bad(CMD, e))?;
    let op = CamOperation::Measure { name: name.clone(), tool: tool_n, params };
    op.validate().map_err(|e| bad(CMD, e.to_string()))?;
    let doc = s.doc_mut();
    let setup = doc.machining.setup_mut(&setup_name).ok_or_else(|| bad(CMD, format!("no setup `{setup_name}` (machining.setup first)")))?;
    if let Some(slot) = setup.operations.iter_mut().find(|o| o.name() == name) {
        *slot = op;
    } else {
        if setup.operations.len() >= MAX_OPS {
            return Err(bad(CMD, format!("a setup has at most {MAX_OPS} operations")));
        }
        setup.operations.push(op);
    }
    Ok(json!({"setup": setup_name, "operation": name, "moves": path.moves.len()}))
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

    fn session() -> Session {
        let mut s = Session::default();
        run(&mut s, "machining.tool.define", json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600}));
        run(&mut s, "machining.tool.define", json!({"number": 9, "kind": "probe", "diameter": 4, "flute_length": 30}));
        run(&mut s, "machining.setup", json!({"name": "Top", "work_offset": 1, "stock": {"min": [0, 0, -10], "max": [40, 30, 0]}}));
        s
    }

    #[test]
    fn a_measuring_operation_is_written_as_the_post_s_cycle_and_the_probe_does_not_turn() {
        let mut s = session();
        run(
            &mut s,
            "machining.op.measure",
            json!({"setup": "Top", "name": "Edge", "tool": 9, "kind": "edge_x", "position": [0, 15, -3], "travel": 5, "feed": 120, "clearance": 10,
                   "target": {"what": "origin", "offset": 1}}),
        );
        run(
            &mut s,
            "machining.op.measure",
            json!({"setup": "Top", "name": "Bore", "tool": 9, "kind": "circle", "position": [20, 15, -4], "diameter": 10, "travel": 2, "feed": 80,
                   "clearance": 10, "tolerance": 0.02, "target": {"what": "report"}}),
        );
        let posted = run(&mut s, "machining.post", json!({"setup": "Top", "post": "sinumerik-840d"}));
        let code = posted["code"].as_str().unwrap_or_default();
        assert!(code.contains("CYCLE978("), "{code}");
        assert!(code.contains("CYCLE977("), "{code}");
        assert!(code.contains("T9"), "{code}");
        // The probe is not turned: no spindle start, no coolant.
        assert!(!code.split_whitespace().any(|w| w == "M3" || w == "M8"), "{code}");
        assert_eq!(posted["readback"]["checked"], json!(false));
    }

    #[test]
    fn only_a_touch_probe_measures_and_a_probe_never_mills() {
        let mut s = session();
        let measure = |tool: u32| json!({"setup": "Top", "name": "M", "tool": tool, "kind": "edge_z", "position": [5, 5, 0], "travel": 3, "feed": 100, "clearance": 10});
        assert!(s.execute("machining.op.measure", &measure(1)).is_err());
        assert!(s.execute("machining.op.measure", &measure(9)).is_ok());
        let mill = json!({"setup": "Top", "name": "C", "tool": 9, "outer": [[0, 0], [10, 0], [10, 10], [0, 10]], "side": "outside", "bottom": -2});
        assert!(s.execute("machining.op.contour", &mill).is_err());
        // A declarative post has no measuring cycles.
        let refused = s.execute("machining.post", &json!({"setup": "Top", "post": "rs274"}));
        assert!(refused.is_err());
        // A typing mistake in a parameter is said.
        let typo = json!({"setup": "Top", "name": "T", "tool": 9, "kind": "edge_z", "position": [5, 5, 0], "feeds": 100});
        assert!(s.execute("machining.op.measure", &typo).is_err());
    }
}
