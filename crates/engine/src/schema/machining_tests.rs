use serde_json::{Value, json};

use super::PostParams;
use crate::Session;
use crate::schema::tests::{assert_keys, assert_strict_keeps_todays_errors, conforms};
use crate::schema::{ParamCheck, input_schema_for, output_schema_for};

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    s.execute(id, &p).unwrap_or_else(|e| panic!("{id} {p}: {e}"))
}

/// As in the command's own tests: one tool, a setup, a contour and a pocket
/// over a plate.
fn cam(s: &mut Session) {
    run(
        s,
        "machining.tool.define",
        json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 3}),
    );
    run(s, "machining.setup", json!({"name": "Top", "work_offset": 1}));
    run(
        s,
        "machining.op.contour",
        json!({"setup": "Top", "name": "Outside", "tool": 1, "outer": [[0,0],[40,0],[40,30],[0,30]], "side": "outside", "bottom": -6, "stepdown": 3}),
    );
    run(
        s,
        "machining.op.pocket",
        json!({"setup": "Top", "name": "Pocket", "tool": 1, "outer": [[5,5],[35,5],[35,25],[5,25]], "stepover": 2.5, "bottom": -3, "stepdown": 3}),
    );
}

#[test]
fn schemas_and_the_key_check_agree() {
    assert_keys(input_schema_for::<PostParams>(), &["comment", "post", "posts_dir", "program", "properties", "setup", "source"]);
}

#[test]
fn posts_and_machines_reply_with_their_schemas() {
    use crate::schema::machining::{MachinesListParams, MachinesRemoveParams, MachinesResult, MachinesSaveParams, PostsListParams, PostsListResult};
    assert_keys(input_schema_for::<PostsListParams>(), &["posts_dir"]);
    assert_keys(input_schema_for::<MachinesListParams>(), &["path"]);
    assert_keys(input_schema_for::<MachinesRemoveParams>(), &["id", "path"]);
    assert_keys(
        input_schema_for::<MachinesSaveParams>(),
        &[
            "acceleration",
            "block_rate",
            "controller",
            "coolants",
            "description",
            "id",
            "lathe",
            "lookahead",
            "max_feed",
            "max_rapid",
            "max_spindle_rpm",
            "name",
            "path",
            "post",
            "rotary",
            "rotary_axes",
            "spindle_power",
            "technologies",
            "tool_positions",
            "travel_x",
            "travel_y",
            "travel_z",
        ],
    );
    let mut s = Session { param_check: ParamCheck::Warn, ..Session::default() };
    let posts = output_schema_for::<PostsListResult>();
    let listed = run(&mut s, "machining.posts.list", json!({}));
    assert!(conforms(posts.as_value(), posts.as_value(), &listed), "{listed}");
    assert!(listed["posts"].as_array().is_some_and(|p| p.iter().any(|p| p["name"] == "linuxcnc" && p["description"].is_string())));
    let machines = output_schema_for::<MachinesResult>();
    let file = std::env::temp_dir().join(format!("solidcraft-machine-list-{}.json", std::process::id()));
    let path = file.to_string_lossy().into_owned();
    let saved = run(&mut s, "machining.machines.save", json!({"path": path, "name": "Bench mill", "post": "linuxcnc"}));
    assert!(conforms(machines.as_value(), machines.as_value(), &saved), "{saved}");
    assert_eq!(std::fs::read_to_string(&file).map(|t| t.contains("\"format\": 1")).ok(), Some(true));
    let _ = std::fs::remove_file(&file);
}

#[test]
fn strict_keeps_todays_errors() {
    // Type mismatches are absent on purpose: strict reports them better
    // ("`setup` must be text") than the handler, which ignored the junk.
    assert_strict_keeps_todays_errors(&[("machining.post", json!({"setup": "Nope"})), ("machining.post", json!({}))]);
}

#[test]
fn a_post_replies_with_its_schema() {
    let schema = output_schema_for::<crate::schema::machining::PostResult>();
    let matches = |r: &Value, warned: bool| {
        let schema = schema.as_value();
        assert!(conforms(schema, schema, r), "{r} doesn't match {schema}");
        assert_eq!(r.get("param_warnings").is_some(), warned, "{r}");
    };
    let mut s = Session { param_check: ParamCheck::Warn, ..Session::default() };
    cam(&mut s);
    let r = run(&mut s, "machining.post", json!({"setup": "Top"}));
    matches(&r, false);
    assert_eq!(r["format"], "gcode");
    assert_eq!(r["operations"], 2);
    assert_eq!(r["readback"]["within"], true);
    let renamed = run(&mut s, "machining.post", json!({"setup": "Top", "post": "rs274", "program": "Plate rev 2"}));
    matches(&renamed, false);
    assert_eq!(renamed["post"], "rs274");
    // A misspelt key warns in Warn mode and still posts.
    let warned = run(&mut s, "machining.post", json!({"setup": "Top", "postname": "x"}));
    matches(&warned, true);
}

#[test]
fn the_tool_library_keeps_its_tools_in_a_file() {
    use crate::schema::machining::{LibraryListParams, LibraryRemoveToolParams, LibraryResult, LibrarySaveToolParams};
    assert_keys(input_schema_for::<LibraryListParams>(), &["path"]);
    assert_keys(
        input_schema_for::<LibrarySaveToolParams>(),
        &[
            "coolant",
            "corner_radius",
            "cutting_speed",
            "description",
            "diameter",
            "driven",
            "entry_angle",
            "entry_feed_per_tooth",
            "entry_speed",
            "feed",
            "feed_per_tooth",
            "flute_length",
            "flutes",
            "kind",
            "neck_diameter",
            "neck_length",
            "number",
            "offset_x",
            "offset_z",
            "overall_length",
            "overhang",
            "path",
            "pitch",
            "plunge_feed",
            "presets",
            "shank_diameter",
            "spindle_rpm",
            "station",
            "stepdown",
            "stepover",
            "thread_teeth",
            "tip_angle",
            "tip_diameter",
            "tool_material",
            "turning",
            "turret",
        ],
    );
    assert_keys(input_schema_for::<LibraryRemoveToolParams>(), &["number", "path"]);
    let schema = output_schema_for::<LibraryResult>();
    let folder = std::env::temp_dir().join(format!("solidcraft-tool-library-{}", std::process::id()));
    let file = folder.join("tools.json");
    let path = file.to_string_lossy().into_owned();
    let mut s = Session { param_check: ParamCheck::Warn, ..Session::default() };

    // No file yet: an empty library, and nothing is made by looking.
    let empty = run(&mut s, "machining.library.list", json!({"path": path}));
    assert!(conforms(schema.as_value(), schema.as_value(), &empty), "{empty}");
    assert_eq!(empty["tools"], json!([]));
    assert!(!file.exists());

    run(
        &mut s,
        "machining.library.save_tool",
        json!({"path": path, "number": 5, "diameter": 6, "flute_length": 20, "feed": 600, "description": "6 mm 2 flute"}),
    );
    run(&mut s, "machining.library.save_tool", json!({"path": path, "number": 2, "diameter": 3, "flute_length": 10, "flutes": 3}));
    let replaced = run(&mut s, "machining.library.save_tool", json!({"path": path, "number": 5, "diameter": 8, "flute_length": 25}));
    assert_eq!(replaced["tools"].as_array().map(Vec::len), Some(2));
    let listed = run(&mut s, "machining.library.list", json!({"path": path}));
    assert_eq!(listed["tools"][0]["number"], 2);
    assert_eq!(listed["tools"][1]["diameter"], 8.0);
    // The replaced tool lost its old feed: a save replaces the tool, it does not merge.
    assert!(listed["tools"][1].get("feed").is_none());
    // The file is plain JSON a person (or Syncthing) can carry to another computer.
    let text = std::fs::read_to_string(&file).unwrap();
    let on_disk: Value = serde_json::from_str(&text).unwrap();
    assert_eq!(on_disk["format"], 1);

    // The design never changes, and a library tool reaches it through machining.tool.define.
    assert!(s.doc.machining.tools.is_empty());

    let removed = run(&mut s, "machining.library.remove_tool", json!({"path": path, "number": 2}));
    assert_eq!(removed["tools"].as_array().map(Vec::len), Some(1));
    assert!(s.execute("machining.library.remove_tool", &json!({"path": path, "number": 2})).is_err());
    assert!(s.execute("machining.library.save_tool", &json!({"path": path, "number": 0, "diameter": 3, "flute_length": 10})).is_err());
    assert!(s.execute("machining.library.save_tool", &json!({"path": path, "number": 1, "diameter": -3, "flute_length": 10})).is_err());
    assert!(s.execute("machining.library.list", &json!({"path": folder.join("tools.txt").to_string_lossy()})).is_err());

    // A file that is not a library is refused and left alone.
    std::fs::write(&file, "not json").unwrap();
    assert!(s.execute("machining.library.save_tool", &json!({"path": path, "number": 1, "diameter": 3, "flute_length": 10})).is_err());
    assert_eq!(std::fs::read_to_string(&file).unwrap(), "not json");
    let _ = std::fs::remove_dir_all(&folder);
}

#[test]
fn turning_tools_keep_their_insert_and_holder_in_the_library_and_the_design() {
    let folder = std::env::temp_dir().join(format!("solidcraft-turning-library-{}", std::process::id()));
    let file = folder.join("tools.json");
    let path = file.to_string_lossy().into_owned();
    let mut s = Session { param_check: ParamCheck::Warn, ..Session::default() };
    // The shape may be written as the maker prints it: capital letters.
    let turning = json!({"insert": {"code": "CNMG 12 04 08", "shape": "C"}, "holder": {"style": "straight", "hand": "right", "approach_angle": 95, "shank_width": 20, "shank_height": 20, "tip_orientation": 3}});
    let saved = run(
        &mut s,
        "machining.library.save_tool",
        json!({"path": path, "number": 11, "kind": "turning_tool", "description": "CNMG right", "turning": turning, "turret": 1, "station": 4, "offset_x": -0.12}),
    );
    let tool = saved["tools"][0].clone();
    // The size comes from the shank and the insert; the numbers the code gives are filled in.
    assert_eq!(
        (tool["kind"].as_str(), tool["diameter"].as_f64(), tool["flute_length"].as_f64()),
        (Some("turning_tool"), Some(20.0), Some(12.0)),
        "{tool}"
    );
    let insert = &tool["turning"]["insert"];
    assert_eq!(
        (insert["shape"].as_str(), insert["edge_length"].as_f64(), insert["thickness"].as_f64(), insert["corner_radius"].as_f64()),
        (Some("c"), Some(12.0), Some(4.76), Some(0.8)),
        "{insert}"
    );
    assert_eq!((insert["clearance"].as_f64(), insert["tolerance"].as_str()), (Some(0.0), Some("M")));
    assert_eq!(
        (tool["turret"].as_u64(), tool["station"].as_u64(), tool["offset_x"].as_f64(), tool["flutes"].as_u64()),
        (Some(1), Some(4), Some(-0.12), Some(1))
    );
    assert_eq!(saved["tools"][0]["turning"]["insert"].get("code").and_then(Value::as_str), Some("CNMG 12 04 08"));
    // The library file says it holds turning tools, so an older version refuses it.
    assert_eq!(serde_json::from_str::<Value>(&std::fs::read_to_string(&file).unwrap()).unwrap()["format"], 3);
    // A drill in the lathe has a place too; a grooving insert's maker code is free text.
    let drill = run(
        &mut s,
        "machining.library.save_tool",
        json!({"path": path, "number": 14, "kind": "drill", "diameter": 8, "flute_length": 40, "turret": 2, "station": 12, "offset_z": 1.25}),
    );
    let drill = drill["tools"].as_array().and_then(|t| t.iter().find(|t| t["number"] == 14)).cloned().unwrap_or_default();
    assert_eq!(
        (drill["turret"].as_u64(), drill["station"].as_u64(), drill["offset_z"].as_f64(), drill.get("turning").is_none()),
        (Some(2), Some(12), Some(1.25), true)
    );
    let free = run(
        &mut s,
        "machining.library.save_tool",
        json!({"path": path, "number": 15, "kind": "parting_tool", "turning": {"insert": {"code": "N151.2-300-M"}}}),
    );
    assert!(
        free["tools"].as_array().and_then(|t| t.iter().find(|t| t["number"] == 15)).is_some_and(|t| t["turning"]["insert"]["code"] == "N151.2-300-M")
    );
    // Typed numbers win over the code.
    let typed = run(
        &mut s,
        "machining.library.save_tool",
        json!({"path": path, "number": 12, "kind": "grooving_tool", "turning": {"insert": {"code": "N151.2-300", "edge_length": 3.0}, "groove_width": 3.0, "holder": {"style": "blade"}}}),
    );
    let groove = typed["tools"].as_array().and_then(|t| t.iter().find(|t| t["number"] == 12)).cloned().unwrap_or_default();
    assert_eq!(
        (groove["turning"]["groove_width"].as_f64(), groove["diameter"].as_f64(), groove["flute_length"].as_f64()),
        (Some(3.0), Some(3.0), Some(3.0)),
        "{groove}"
    );
    let typed_over = run(
        &mut s,
        "machining.library.save_tool",
        json!({"path": path, "number": 13, "kind": "turning_tool", "turning": {"insert": {"code": "CNMG120408", "thickness": 5.0}}}),
    );
    let over = typed_over["tools"].as_array().and_then(|t| t.iter().find(|t| t["number"] == 13)).cloned().unwrap_or_default();
    assert_eq!((over["turning"]["insert"]["thickness"].as_f64(), over["turning"]["insert"]["edge_length"].as_f64()), (Some(5.0), Some(12.0)));
    // A listed tool saves again unchanged.
    let listed = run(&mut s, "machining.library.list", json!({"path": path}));
    for tool in listed["tools"].as_array().cloned().unwrap_or_default() {
        let mut params = tool.clone();
        params["path"] = json!(path);
        assert_eq!(run(&mut s, "machining.library.save_tool", params)["tools"], listed["tools"], "{}", tool["number"]);
    }
    // What is refused.
    let refuse = |s: &mut Session, p: Value| assert!(s.execute("machining.library.save_tool", &p).is_err(), "{p}");
    refuse(&mut s, json!({"path": path, "number": 20, "kind": "turning_tool", "turning": {"insert": {"code": "N151.2-300"}}}));
    refuse(
        &mut s,
        json!({"path": path, "number": 20, "kind": "turning_tool", "turning": {"insert": {"code": "CNMG120408"}, "holder": {"tip_orientation": 10}}}),
    );
    refuse(&mut s, json!({"path": path, "number": 20, "kind": "turning_tool", "turning": {"insert": {"edge_length": 12}}, "turret": 0}));
    refuse(&mut s, json!({"path": path, "number": 20, "kind": "turning_tool", "turning": {"insert": {"edge_length": 12, "colour": "red"}}}));
    refuse(&mut s, json!({"path": path, "number": 20, "kind": "turning_tool", "turning": {"insert": {"edge_length": 12}, "tip": 1}}));
    refuse(
        &mut s,
        json!({"path": path, "number": 20, "kind": "flat_endmill", "diameter": 6, "flute_length": 10, "turning": {"insert": {"code": "CNMG120408"}}}),
    );
    refuse(&mut s, json!({"path": path, "number": 20, "kind": "flat_endmill"}));
    refuse(&mut s, json!({"path": path, "number": 20, "kind": "turning_tool", "turning": {"holder": {"unknown": 1}}}));
    // A milling tool carries no `turning`, and the design keeps the whole of a turning tool.
    let mill = run(&mut s, "machining.library.save_tool", json!({"path": path, "number": 1, "diameter": 6, "flute_length": 20}));
    assert!(mill["tools"].as_array().and_then(|t| t.iter().find(|t| t["number"] == 1)).is_some_and(|t| t.get("turning").is_none()));
    run(&mut s, "machining.tool.define", tool.clone());
    // Milling operations refuse a turning tool, whatever they are, and so does the post.
    for op in ["contour", "pocket", "face", "drill", "tap", "chamfer", "thread", "adaptive", "rough"] {
        let e = s.execute(&format!("machining.op.{op}"), &json!({"setup": "Top", "name": "x", "tool": 11})).unwrap_err().to_string();
        assert!(e.contains("turning tool"), "{op}: {e}");
    }
    assert_eq!(s.doc.machining.tools[0].turning.as_ref().and_then(|t| t.insert.edge_length), Some(12.0));
    assert!(
        (s.doc.machining.tools[0].turning.as_ref().and_then(|t| t.max_cut_depth()).unwrap_or(0.0) - 8.0 * cad_geom::det::sin(95.0_f64.to_radians()))
            .abs()
            < 1e-9
    );
    let cold = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
    assert_eq!(cold.doc.machining.tools, s.doc.machining.tools, "saved and opened again: equal");
    // A tool of a design from before has none of it and reads as it did.
    let old: solidcraft_machining::Tool =
        serde_json::from_value(json!({"number": 3, "kind": "flat_endmill", "diameter": 6.0, "flute_length": 10.0})).unwrap();
    assert!(old.turning.is_none());
    let _ = std::fs::remove_dir_all(&folder);
}
