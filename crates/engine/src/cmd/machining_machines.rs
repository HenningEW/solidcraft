//! The machine list commands: the machines a user owns, kept in one JSON file beside the tool
//! library, outside every design. A setup names its machine; the machine names the post that
//! writes its code and says what it can do (axes, travel, speeds, changer, coolant).

use serde_json::{Value, json};
use solidcraft_machining::{Coolants, Machine, MachineLibrary, Technologies, valid_key};

use super::CommandSpec;
use super::machining_files::Library;
use crate::params::{bad, str_};
use crate::schema::machining::{MachinesListParams, MachinesRemoveParams, MachinesResult, MachinesSaveParams};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const LIST: TypedContract<MachinesListParams> = TypedContract::new();
const SAVE: TypedContract<MachinesSaveParams> = TypedContract::new();
const REMOVE: TypedContract<MachinesRemoveParams> = TypedContract::new();

const FILE: Library = Library { file: "machining-machines.json", what: "machine list" };

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("machining.machines.list", "List Machines", crate::checked!("machining.machines.list", list_cmd))
        .icon("library")
        .noundo()
        .contract(&LIST)
        .output(output_schema_for::<MachinesResult>)
        .params("path?: machine list file (.json; default machining-machines.json in the user's settings folder) → {path, machines}"),
    CommandSpec::new("machining.machines.save", "Save Machine", crate::checked!("machining.machines.save", save_cmd))
        .icon("library")
        .noundo()
        .contract(&SAVE)
        .output(output_schema_for::<MachinesResult>)
        .params(
            "path?; id? (letters, digits, -, _; made from the name when omitted); name; description?; post? (post file name, e.g. linuxcnc); \
             controller?; rotary_axes?: [A|B|C]; travel_x?, travel_y?, travel_z? (mm); max_spindle_rpm?; max_feed?, max_rapid? (mm/min); spindle_power? (kW); acceleration? (m/s²); lookahead? (lines the control reads ahead, 1-100000); block_rate? (lines per second, 1-100000); \
             tool_positions? (0 = manual change); coolants?: {flood, mist, air, through_tool}; technologies?: {milling, turning, cutting, printing} (default milling only) → adds the machine or replaces the one with its id",
        ),
    CommandSpec::new("machining.machines.remove", "Remove Machine", crate::checked!("machining.machines.remove", remove_cmd))
        .icon("delete")
        .noundo()
        .contract(&REMOVE)
        .output(output_schema_for::<MachinesResult>)
        .params("path?; id"),
];

fn list_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let path = resolve("machining.machines.list", p)?;
    reply(&path, &read("machining.machines.list", &path)?)
}

/// A key from a machine's name: lower-case letters and digits, `-` between them.
fn slug(name: &str) -> String {
    let mut out = String::new();
    for c in name.chars() {
        if c.is_ascii_alphanumeric() {
            out.push(c.to_ascii_lowercase());
        } else if !out.is_empty() && !out.ends_with('-') {
            out.push('-');
        }
    }
    let out = out.trim_end_matches('-');
    out.chars().take(48).collect()
}

fn save_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.machines.save";
    let params: MachinesSaveParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let path = resolve(cmd, p)?;
    let mut list = read(cmd, &path)?;
    let id = match params.id.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
        Some(id) => id.to_string(),
        None => {
            let base = Some(slug(&params.name)).filter(|s| !s.is_empty()).unwrap_or_else(|| "machine".into());
            (1..)
                .map(|n| if n == 1 { base.clone() } else { format!("{base}-{n}") })
                .find(|id| list.machine(id).is_none())
                .unwrap_or(base)
        }
    };
    if !valid_key(&id) {
        return Err(bad(cmd, "`id` is 1 to 64 letters, digits, `-` or `_`"));
    }
    let mut machine = Machine::new(id, params.name.trim());
    machine.description = params.description.unwrap_or_default().trim().to_string();
    machine.post = params.post.unwrap_or_default().trim().to_string();
    machine.controller = params.controller.unwrap_or_default().trim().to_string();
    machine.rotary_axes = params.rotary_axes.unwrap_or_default();
    machine.travel_x = params.travel_x;
    machine.travel_y = params.travel_y;
    machine.travel_z = params.travel_z;
    machine.max_spindle_rpm = params.max_spindle_rpm;
    machine.max_feed = params.max_feed;
    machine.max_rapid = params.max_rapid;
    machine.spindle_power = params.spindle_power;
    machine.acceleration = params.acceleration;
    machine.lookahead = params.lookahead;
    machine.block_rate = params.block_rate;
    machine.tool_positions = params.tool_positions.unwrap_or(0);
    if let Some(c) = params.coolants {
        machine.coolants = Coolants { flood: c.flood, mist: c.mist, air: c.air, through_tool: c.through_tool };
    }
    if let Some(t) = params.technologies {
        machine.technologies = Technologies { milling: t.milling, turning: t.turning, cutting: t.cutting, printing: t.printing };
    }
    list.upsert(machine).map_err(|e| bad(cmd, e.to_string()))?;
    write(cmd, &path, &list)?;
    reply(&path, &list)
}

fn remove_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.machines.remove";
    let path = resolve(cmd, p)?;
    let id = str_(p, "id").map(str::trim).filter(|s| !s.is_empty()).ok_or_else(|| bad(cmd, "`id` is required"))?;
    let mut list = read(cmd, &path)?;
    if !list.remove(id) {
        return Err(bad(cmd, format!("no machine `{id}` in the list")));
    }
    write(cmd, &path, &list)?;
    reply(&path, &list)
}

fn reply(path: &std::path::Path, list: &MachineLibrary) -> Result<Value> {
    Ok(json!({"path": path.display().to_string(), "machines": list.machines}))
}

/// The machine with `id` in the per-user list, if the list can be read and has it. Setups use it
/// to find their machine's post.
pub(super) fn find(id: &str) -> Option<Machine> {
    let path = resolve("machining.post", &json!({})).ok()?;
    read("machining.post", &path).ok()?.machine(id).cloned()
}

fn resolve(cmd: &str, p: &Value) -> Result<std::path::PathBuf> {
    FILE.resolve(cmd, p)
}

fn read(cmd: &str, path: &std::path::Path) -> Result<MachineLibrary> {
    let content: MachineLibrary = FILE.read(cmd, path)?;
    content.validate().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(content)
}

fn write(cmd: &str, path: &std::path::Path, content: &MachineLibrary) -> Result<()> {
    FILE.write(cmd, path, content)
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

    #[test]
    fn machines_are_kept_in_a_file_and_replaced_by_id() {
        let path = std::env::temp_dir().join(format!("sc-machines-{}.json", std::process::id()));
        let _ = std::fs::remove_file(&path);
        let at = path.to_string_lossy().into_owned();
        let mut s = Session::default();
        let first = run(&mut s, "machining.machines.save", json!({"path": at, "name": "Ender Router", "post": "grbl", "rotary_axes": ["A"], "travel_x": 300, "coolants": {"mist": true}}));
        assert_eq!(first["machines"][0]["id"], "ender-router");
        let second = run(&mut s, "machining.machines.save", json!({"path": at, "name": "Ender Router", "tool_positions": 8}));
        assert_eq!(second["machines"][1]["id"], "ender-router-2");
        let again = run(&mut s, "machining.machines.save", json!({"path": at, "id": "ender-router", "name": "Router", "max_spindle_rpm": 24000}));
        assert_eq!(again["machines"].as_array().map(Vec::len), Some(2));
        let listed = run(&mut s, "machining.machines.list", json!({"path": at}));
        let router = listed["machines"].as_array().and_then(|m| m.iter().find(|m| m["id"] == "ender-router")).unwrap().clone();
        assert_eq!((router["name"].as_str(), router["max_spindle_rpm"].as_f64(), router["post"].as_str()), (Some("Router"), Some(24000.0), Some("")));
        assert_eq!(router["technologies"], json!({"milling": true, "turning": false, "cutting": false, "printing": false}));
        assert!(s.execute("machining.machines.save", &json!({"path": at, "name": "x", "technologies": {}})).is_err());
        let laser = run(&mut s, "machining.machines.save", json!({"path": at, "id": "ender-router-2", "name": "Laser", "technologies": {"cutting": true}}));
        let laser = laser["machines"].as_array().and_then(|m| m.iter().find(|m| m["id"] == "ender-router-2")).unwrap().clone();
        assert_eq!(laser["technologies"], json!({"milling": false, "turning": false, "cutting": true, "printing": false}));
        assert!(s.execute("machining.machines.save", &json!({"path": at, "name": "x", "rotary_axes": ["Q"]})).is_err());
        // The lookahead is saved, listed, and 1 to 100000; a machine without it has none.
        let seen = run(&mut s, "machining.machines.save", json!({"path": at, "id": "ender-router-2", "name": "Laser", "technologies": {"cutting": true}, "lookahead": 300}));
        let by_id = |v: &Value, id: &str| v["machines"].as_array().and_then(|m| m.iter().find(|m| m["id"] == id)).cloned().unwrap_or_default();
        assert_eq!(by_id(&seen, "ender-router-2")["lookahead"], 300);
        assert!(by_id(&run(&mut s, "machining.machines.list", json!({"path": at})), "ender-router")["lookahead"].is_null());
        for bad in [0, 100_001] {
            assert!(s.execute("machining.machines.save", &json!({"path": at, "name": "x", "lookahead": bad})).is_err(), "{bad}");
        }
        let rated = run(&mut s, "machining.machines.save", json!({"path": at, "id": "ender-router-2", "name": "Laser", "technologies": {"cutting": true}, "block_rate": 1000}));
        assert_eq!(by_id(&rated, "ender-router-2")["block_rate"], 1000.0);
        for bad in [0, 100_001] {
            assert!(s.execute("machining.machines.save", &json!({"path": at, "name": "x", "block_rate": bad})).is_err(), "{bad}");
        }
        assert!(s.execute("machining.machines.save", &json!({"path": at, "name": "x", "id": "../x"})).is_err());
        assert!(s.execute("machining.machines.save", &json!({"path": "machines.txt", "name": "x"})).is_err());
        let removed = run(&mut s, "machining.machines.remove", json!({"path": at, "id": "ender-router"}));
        assert_eq!(removed["machines"].as_array().map(Vec::len), Some(1));
        assert!(s.execute("machining.machines.remove", &json!({"path": at, "id": "ender-router"})).is_err());
        let _ = std::fs::remove_file(&path);
    }

    /// The machines of the user's library (a copy in a temp folder) survive list → save with exactly
    /// the listed data, `null` fields included, so that opening one in the editor and saving works.
    #[test]
    fn a_listed_library_machine_saves_again_unchanged() {
        let path = std::env::temp_dir().join(format!("sc-machines-roundtrip-{}.json", std::process::id()));
        let library = json!({"format": 1, "machines": [
            {"id": "haas-vf2ssyt", "name": "Haas VF-2SSYT", "description": "30\" x 20\" x 20\"", "post": "", "controller": "Haas", "rotary_axes": [],
             "travel_x": 762.0, "travel_y": 508.0, "travel_z": 508.0, "max_spindle_rpm": 12000.0, "max_feed": 21200.0, "max_rapid": 35600.0,
             "spindle_power": 22.4, "acceleration": null, "tool_positions": 30,
             "coolants": {"flood": true, "mist": false, "air": false, "through_tool": false},
             "technologies": {"milling": true, "turning": false, "cutting": false, "printing": false}},
            {"id": "minifr-se", "name": "Minifräse", "description": "3040", "post": "", "controller": "Mach3", "rotary_axes": ["B"],
             "travel_x": 300.0, "travel_y": 400.0, "travel_z": 110.0, "max_spindle_rpm": 12000.0, "max_feed": 2000.0, "max_rapid": 2500.0,
             "spindle_power": 0.3, "acceleration": null, "tool_positions": 0,
             "coolants": {"flood": false, "mist": false, "air": false, "through_tool": false},
             "technologies": {"milling": true, "turning": false, "cutting": false, "printing": false}}]});
        let Ok(text) = serde_json::to_string(&library) else { return };
        assert!(std::fs::write(&path, text).is_ok());
        let at = path.to_string_lossy().into_owned();
        let mut s = Session::default();
        let listed = run(&mut s, "machining.machines.list", json!({"path": at}));
        let machines = listed["machines"].as_array().cloned().unwrap_or_default();
        assert_eq!(machines.len(), 2);
        for machine in &machines {
            let mut params = machine.clone();
            params["path"] = json!(at);
            let saved = run(&mut s, "machining.machines.save", params);
            assert_eq!(saved["machines"], listed["machines"], "{}", machine["id"]);
            // The same without the empty fields, as the editor sends them.
            let mut params = machine.clone();
            if let Some(map) = params.as_object_mut() {
                map.retain(|_, v| !v.is_null());
            }
            params["path"] = json!(at);
            assert_eq!(run(&mut s, "machining.machines.save", params)["machines"], listed["machines"]);
        }
        let _ = std::fs::remove_file(&path);
    }
}
