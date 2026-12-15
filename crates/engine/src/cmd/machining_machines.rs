//! The machine list commands: the machines a user owns, kept in one JSON file beside the tool
//! library, outside every design. A setup names its machine; the machine names the post that
//! writes its code and says what it can do (axes, travel, speeds, changer, coolant).

use serde_json::{Value, json};
use solidcraft_machining::{Coolants, Machine, MachineLibrary, valid_key};

use super::CommandSpec;
use crate::params::{bad, str_};
use crate::schema::machining::{MachinesListParams, MachinesRemoveParams, MachinesResult, MachinesSaveParams};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const LIST: TypedContract<MachinesListParams> = TypedContract::new();
const SAVE: TypedContract<MachinesSaveParams> = TypedContract::new();
const REMOVE: TypedContract<MachinesRemoveParams> = TypedContract::new();

/// The machine list's file name in the settings folder.
#[cfg(not(target_arch = "wasm32"))]
const FILE_NAME: &str = "machining-machines.json";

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
             controller?; rotary_axes?: [A|B|C]; travel_x?, travel_y?, travel_z? (mm); max_spindle_rpm?; max_feed?, max_rapid? (mm/min); \
             tool_positions? (0 = manual change); coolants?: {flood, mist, air, through_tool} → adds the machine or replaces the one with its id",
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
    machine.tool_positions = params.tool_positions.unwrap_or(0);
    if let Some(c) = params.coolants {
        machine.coolants = Coolants { flood: c.flood, mist: c.mist, air: c.air, through_tool: c.through_tool };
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

/// The list file the command works on: the `path` given, else the per-user one.
#[cfg(not(target_arch = "wasm32"))]
fn resolve(cmd: &str, p: &Value) -> Result<std::path::PathBuf> {
    match str_(p, "path").map(str::trim).filter(|s| !s.is_empty()) {
        Some(path) => {
            let path = std::path::PathBuf::from(path);
            if path.extension().and_then(|e| e.to_str()).is_none_or(|e| !e.eq_ignore_ascii_case("json")) {
                return Err(bad(cmd, "`path` must be a .json file"));
            }
            Ok(path)
        }
        None => crate::plugin::user_storage::settings_dir()
            .map(|dir| dir.join(FILE_NAME))
            .ok_or_else(|| bad(cmd, "there is no settings folder for the machine list; pass `path`")),
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn read(cmd: &str, path: &std::path::Path) -> Result<MachineLibrary> {
    // A file bigger than any sensible list is refused before it is read.
    const MAX_BYTES: u64 = 8 * 1024 * 1024;
    let text = match std::fs::metadata(path) {
        Ok(meta) if meta.len() > MAX_BYTES => return Err(bad(cmd, "the machine list file is too large")),
        Ok(_) => std::fs::read_to_string(path).map_err(|e| bad(cmd, format!("cannot read {}: {e}", path.display())))?,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(MachineLibrary::default()),
        Err(e) => return Err(bad(cmd, format!("cannot read {}: {e}", path.display()))),
    };
    let list: MachineLibrary = serde_json::from_str(&text).map_err(|e| bad(cmd, format!("{} is not a machine list: {e}", path.display())))?;
    list.validate().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(list)
}

/// Write the list beside its final name first and move it into place, so a crash or a full disk
/// never leaves half a list.
#[cfg(not(target_arch = "wasm32"))]
fn write(cmd: &str, path: &std::path::Path, list: &MachineLibrary) -> Result<()> {
    let text = serde_json::to_string_pretty(list).map_err(|e| bad(cmd, e.to_string()))?;
    if let Some(folder) = path.parent().filter(|f| !f.as_os_str().is_empty()) {
        std::fs::create_dir_all(folder).map_err(|e| bad(cmd, format!("cannot make {}: {e}", folder.display())))?;
    }
    let mut temporary = path.as_os_str().to_owned();
    temporary.push(".tmp");
    let temporary = std::path::PathBuf::from(temporary);
    std::fs::write(&temporary, text + "\n").map_err(|e| bad(cmd, format!("cannot write {}: {e}", temporary.display())))?;
    std::fs::rename(&temporary, path).map_err(|e| bad(cmd, format!("cannot write {}: {e}", path.display())))
}

#[cfg(target_arch = "wasm32")]
fn resolve(cmd: &str, _: &Value) -> Result<std::path::PathBuf> {
    Err(bad(cmd, "the machine list is a file on this computer; the web version has none"))
}

#[cfg(target_arch = "wasm32")]
fn read(cmd: &str, _: &std::path::Path) -> Result<MachineLibrary> {
    Err(bad(cmd, "the machine list is a file on this computer; the web version has none"))
}

#[cfg(target_arch = "wasm32")]
fn write(cmd: &str, _: &std::path::Path, _: &MachineLibrary) -> Result<()> {
    Err(bad(cmd, "the machine list is a file on this computer; the web version has none"))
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
        assert!(s.execute("machining.machines.save", &json!({"path": at, "name": "x", "rotary_axes": ["Q"]})).is_err());
        assert!(s.execute("machining.machines.save", &json!({"path": at, "name": "x", "id": "../x"})).is_err());
        assert!(s.execute("machining.machines.save", &json!({"path": "machines.txt", "name": "x"})).is_err());
        let removed = run(&mut s, "machining.machines.remove", json!({"path": at, "id": "ender-router"}));
        assert_eq!(removed["machines"].as_array().map(Vec::len), Some(1));
        assert!(s.execute("machining.machines.remove", &json!({"path": at, "id": "ender-router"})).is_err());
        let _ = std::fs::remove_file(&path);
    }
}
