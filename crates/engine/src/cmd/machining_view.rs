//! What the Browser does with CAM setups and operations: hide or show their toolpaths in the view,
//! and move an operation within the program. Both are commands, so a script does what the rows do.

use serde_json::Value;

use super::CommandSpec;
use crate::params::bad;
use crate::schema::machining::{MoveDirection, OpMoveParams, OpMoveResult, VisibilityParams, VisibilityResult};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const VISIBILITY: TypedContract<VisibilityParams> = TypedContract::new();
const OP_MOVE: TypedContract<OpMoveParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("machining.visibility", "Hide or Show Toolpaths", crate::checked!("machining.visibility", visibility_cmd))
        .icon("eye")
        .contract(&VISIBILITY)
        .output(output_schema_for::<VisibilityResult>)
        .params(
            "setup; op?; visible? (omitted: flip) → {setup, op, visible}. A setup hides its stock, work zero and every toolpath; \
             an operation hides only its own toolpath",
        ),
    CommandSpec::new("machining.op.move", "Move CAM Operation", crate::checked!("machining.op.move", move_cmd))
        .icon("move")
        .contract(&OP_MOVE)
        .output(output_schema_for::<OpMoveResult>)
        .params("setup; name; direction?: up|down or to?: place from 0 → {setup, name, from, to}. The program (and the G-code) runs the operations in this order"),
];

fn visibility_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.visibility";
    let params: VisibilityParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let setup = s.doc.machining.setup(&params.setup).ok_or_else(|| bad(cmd, format!("no setup `{}`", params.setup)))?;
    if let Some(op) = &params.op
        && !setup.operations.iter().any(|o| o.name() == op)
    {
        return Err(bad(cmd, format!("no operation `{op}` in setup `{}`", params.setup)));
    }
    let now = match &params.op {
        Some(op) => !s.doc.machining.hidden.iter().any(|h| h.setup == params.setup && h.op.as_deref() == Some(op)),
        None => s.doc.machining.setup_shown(&params.setup),
    };
    let visible = params.visible.unwrap_or(!now);
    if visible != now {
        s.doc_mut().machining.set_shown(&params.setup, params.op.as_deref(), visible);
    }
    serde_json::to_value(VisibilityResult { setup: params.setup, op: params.op, visible }).map_err(|e| bad(cmd, e.to_string()))
}

fn move_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.op.move";
    let params: OpMoveParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let setup = s.doc.machining.setup(&params.setup).ok_or_else(|| bad(cmd, format!("no setup `{}`", params.setup)))?;
    let from = setup
        .operations
        .iter()
        .position(|o| o.name() == params.name)
        .ok_or_else(|| bad(cmd, format!("no operation `{}` in setup `{}`", params.name, params.setup)))?;
    let last = setup.operations.len() - 1;
    let to = match (params.direction, params.to) {
        (Some(_), Some(_)) | (None, None) => return Err(bad(cmd, "give `direction` or `to`")),
        (Some(MoveDirection::Up), None) => from.saturating_sub(1),
        (Some(MoveDirection::Down), None) => (from + 1).min(last),
        (None, Some(to)) => (to as usize).min(last),
    };
    if to != from {
        let doc = s.doc_mut();
        if let Some(setup) = doc.machining.setup_mut(&params.setup) {
            let op = setup.operations.remove(from);
            setup.operations.insert(to, op);
        }
    }
    serde_json::to_value(OpMoveResult { setup: params.setup, name: params.name, from: from as u32, to: to as u32 })
        .map_err(|e| bad(cmd, e.to_string()))
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    fn run(s: &mut Session, id: &str, p: Value) -> Value {
        match s.execute(id, &p) {
            Ok(v) => v,
            Err(e) => panic!("{id} {p}: {e}"),
        }
    }

    fn design() -> Session {
        let mut s = Session::new(Default::default());
        run(&mut s, "machining.tool.define", json!({"number": 1, "kind": "flat_endmill", "diameter": 4, "flute_length": 10}));
        run(&mut s, "machining.setup", json!({"name": "Top", "stock": {"min": [0, 0, -10], "max": [40, 30, 0]}}));
        for (name, x) in [("A", 5.0), ("B", 15.0), ("C", 25.0)] {
            run(
                &mut s,
                "machining.op.contour",
                json!({"setup": "Top", "name": name, "tool": 1, "outer": [[x, 5], [x + 5.0, 5], [x + 5.0, 10], [x, 10]], "bottom": -2}),
            );
        }
        s
    }

    fn order(s: &Session) -> Vec<String> {
        s.doc.machining.setup("Top").map(|t| t.operations.iter().map(|o| o.name().to_owned()).collect()).unwrap_or_default()
    }

    #[test]
    fn visibility_hides_ops_and_setups_and_undoes() {
        let mut s = design();
        let hid = run(&mut s, "machining.visibility", json!({"setup": "Top", "op": "B"}));
        assert_eq!(hid["visible"], json!(false));
        assert!(!s.doc.machining.op_shown("Top", "B") && s.doc.machining.op_shown("Top", "A"));
        let setup = run(&mut s, "machining.visibility", json!({"setup": "Top", "visible": false}));
        assert_eq!(setup["visible"], json!(false));
        assert!(!s.doc.machining.op_shown("Top", "A") && !s.doc.machining.setup_shown("Top"));
        // Setting what already is changes nothing.
        run(&mut s, "machining.visibility", json!({"setup": "Top", "visible": false}));
        assert_eq!(s.doc.machining.hidden.len(), 2);
        run(&mut s, "machining.visibility", json!({"setup": "Top", "visible": true}));
        run(&mut s, "machining.visibility", json!({"setup": "Top", "op": "B", "visible": true}));
        assert!(s.doc.machining.hidden.is_empty());
        assert!(s.execute("machining.visibility", &json!({"setup": "Nope"})).is_err());
        assert!(s.execute("machining.visibility", &json!({"setup": "Top", "op": "Nope"})).is_err());
        // The state is saved with the design.
        run(&mut s, "machining.visibility", json!({"setup": "Top", "op": "C", "visible": false}));
        let text = serde_json::to_string(&s.doc.machining).unwrap_or_default();
        assert!(text.contains("\"hidden\""), "{text}");
        let back: solidcraft_doc::machining::CamSettings = serde_json::from_str(&text).unwrap_or_default();
        assert!(!back.op_shown("Top", "C"));
        run(&mut s, "edit.undo", json!({}));
        assert!(s.doc.machining.hidden.is_empty());
    }

    #[test]
    fn removing_forgets_hidden_entries() {
        let mut s = design();
        run(&mut s, "machining.visibility", json!({"setup": "Top", "op": "A", "visible": false}));
        run(&mut s, "machining.visibility", json!({"setup": "Top", "visible": false}));
        run(&mut s, "machining.op.remove", json!({"setup": "Top", "name": "A"}));
        assert_eq!(s.doc.machining.hidden.len(), 1);
        run(&mut s, "machining.setup", json!({"name": "Top", "delete": true}));
        assert!(s.doc.machining.hidden.is_empty());
    }

    #[test]
    fn op_move_reorders_the_program() {
        let mut s = design();
        assert_eq!(order(&s), ["A", "B", "C"]);
        let r = run(&mut s, "machining.op.move", json!({"setup": "Top", "name": "C", "direction": "up"}));
        assert_eq!((r["from"].as_u64(), r["to"].as_u64()), (Some(2), Some(1)));
        assert_eq!(order(&s), ["A", "C", "B"]);
        run(&mut s, "machining.op.move", json!({"setup": "Top", "name": "A", "direction": "down"}));
        assert_eq!(order(&s), ["C", "A", "B"]);
        // The ends stay put.
        let r = run(&mut s, "machining.op.move", json!({"setup": "Top", "name": "C", "direction": "up"}));
        assert_eq!(r["to"].as_u64(), Some(0));
        run(&mut s, "machining.op.move", json!({"setup": "Top", "name": "C", "to": 99}));
        assert_eq!(order(&s), ["A", "B", "C"]);
        assert!(s.execute("machining.op.move", &json!({"setup": "Top", "name": "A"})).is_err());
        assert!(s.execute("machining.op.move", &json!({"setup": "Top", "name": "A", "direction": "up", "to": 1})).is_err());
        assert!(s.execute("machining.op.move", &json!({"setup": "Top", "name": "Z", "direction": "up"})).is_err());
        run(&mut s, "edit.undo", json!({}));
        assert_eq!(order(&s), ["C", "A", "B"]);
    }
}
