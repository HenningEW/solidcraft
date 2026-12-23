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
            "acceleration", "block_rate", "controller", "coolants", "description", "id", "lookahead", "max_feed", "max_rapid", "max_spindle_rpm", "name", "path", "post", "rotary_axes", "spindle_power", "technologies", "tool_positions",
            "travel_x", "travel_y", "travel_z",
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
            "coolant", "corner_radius", "cutting_speed", "description", "diameter", "entry_angle", "entry_feed_per_tooth", "entry_speed", "feed", "feed_per_tooth", "flute_length", "flutes", "kind", "neck_diameter", "neck_length", "number",
            "overall_length", "overhang", "path", "pitch", "plunge_feed", "presets", "shank_diameter", "spindle_rpm", "stepdown", "stepover", "thread_teeth", "tip_angle", "tip_diameter", "tool_material",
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

    run(&mut s, "machining.library.save_tool", json!({"path": path, "number": 5, "diameter": 6, "flute_length": 20, "feed": 600, "description": "6 mm 2 flute"}));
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
