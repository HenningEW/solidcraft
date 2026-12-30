//! The machine list commands: the machines a user owns, each in a JSON file of its own (`machines/<id>.json` in the
//! settings folder, beside the tool library), outside every design. An older single file `machining-machines.json` is
//! split into those files once and kept as a `.bak` copy. A setup names its machine; the machine names the post that
//! writes its code and says what it can do (axes, travel, speeds, changer, coolant).

use serde_json::{Value, json};
use solidcraft_doc::machining::{CamSetup, DataSource};
use solidcraft_machining::{
    AxisDirection, Coolants, LatheCaps, MAX_MACHINES, Machine, MachineLibrary, RotaryAxis, RotaryCaps, RotaryKind, Technologies, valid_key,
};

use super::CommandSpec;
use super::machining_files::Library;
use crate::params::{bad, str_};
use crate::schema::machining::{MachinesListParams, MachinesRemoveParams, MachinesResult, MachinesSaveParams, SetupRefreshParams};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const LIST: TypedContract<MachinesListParams> = TypedContract::new();
const SAVE: TypedContract<MachinesSaveParams> = TypedContract::new();
const REMOVE: TypedContract<MachinesRemoveParams> = TypedContract::new();
const REFRESH: TypedContract<SetupRefreshParams> = TypedContract::new();

const FILE: Library = Library { file: "machining-machines.json", what: "machine list" };

/// The folder of the machines' files in the settings folder.
const FOLDER: &str = "machines";

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("machining.machines.list", "List Machines", crate::checked!("machining.machines.list", list_cmd))
        .icon("library")
        .noundo()
        .contract(&LIST)
        .output(output_schema_for::<MachinesResult>)
        .params("path?: one machine list file (.json) to work on instead of the machines folder (default: one file `machines/<id>.json` per machine in the user's settings folder) → {path, machines}"),
    CommandSpec::new("machining.machines.save", "Save Machine", crate::checked!("machining.machines.save", save_cmd))
        .icon("library")
        .noundo()
        .contract(&SAVE)
        .output(output_schema_for::<MachinesResult>)
        .params(
            "path? (one list file instead of the machines folder); id? (letters, digits, -, _; made from the name when omitted; the file of the machine is `<id>.json`); name; description?; post? (post file name from js_posts of `machining.list`); \
             controller?; rotary_axes?: [A|B|C]; travel_x?, travel_y?, travel_z? (mm); max_spindle_rpm?; max_feed?, max_rapid? (mm/min); spindle_power? (kW); acceleration? (m/s²); lookahead? (lines the control reads ahead, 1-100000); block_rate? (lines per second, 1-100000); \
             tool_positions? (0 = manual change); coolants?: {water, water_through, air, air_through, high_pressure, high_pressure_through} (an operation can pick only what the machine has); technologies?: {milling, turning, cutting, printing} (default milling only); \
             lathe?: {driven_tools, c_axis, y_axis, sub_spindle, tailstock, constant_surface_speed: booleans; turrets? (0-16), stations_per_turret? (0-99); sub_spindle_max_rpm?, css_rpm_limit? (the speed limit under constant surface speed), driven_max_rpm? (highest speed of a driven tool; milling operations on a lathe are limited by it) (rev/min)} (what a turning machine can do; default none; a post reads it as program.machine.lathe); \
             rotary?: {positioned (3+2), fourth (4th axis), simultaneous (5 axes), tcp (the control keeps the tool tip in place while the axes turn), polar (the control can run a path as a radial and a rotary axis: operations may ask for polar output): booleans; axes: [{name: one letter, A|B|C|E|U|V|W; direction: x|-x|y|-y|z|-z or any vector [x, y, z]; kind?: table|head; endless? (bool: turns without end, no angle limit), min?, max? (degrees, default -360…360), offset? [x, y, z] mm}] (one or two axes listed from the workpiece to the tool; angles are ISO 841: the tool turns right-handed about the direction); default none; a post reads it as program.machine.rotary} (what a mill can do with rotary axes) → adds the machine or replaces the one with its id",
        ),
    CommandSpec::new("machining.setup.refresh_library", "Update Setup from Library", crate::checked!("machining.setup.refresh_library", refresh_cmd))
        .icon("library")
        .contract(&REFRESH)
        .params(
            "setup: setup name; machine?, material?: true (both when neither is given) → replaces the design's copy of the setup's machine / material with the library's entry of the same id \
             (the only way the design's data is changed from the library) → {setup, machine, material: \"updated\"|\"same\"|\"not_in_library\"|null}",
        ),
    CommandSpec::new("machining.machines.remove", "Remove Machine", crate::checked!("machining.machines.remove", remove_cmd))
        .icon("delete")
        .noundo()
        .contract(&REMOVE)
        .output(output_schema_for::<MachinesResult>)
        .params("path?; id"),
];

fn list_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let store = resolve("machining.machines.list", p)?;
    reply(&store, &read("machining.machines.list", &store)?)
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
    let store = resolve(cmd, p)?;
    let mut list = read(cmd, &store)?;
    let id = match params.id.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
        Some(id) => id.to_string(),
        None => {
            let base = Some(slug(&params.name)).filter(|s| !s.is_empty()).unwrap_or_else(|| "machine".into());
            (1..).map(|n| if n == 1 { base.clone() } else { format!("{base}-{n}") }).find(|id| list.machine(id).is_none()).unwrap_or(base)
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
        machine.coolants = Coolants {
            water: c.water,
            water_through: c.water_through,
            air: c.air,
            air_through: c.air_through,
            high_pressure: c.high_pressure,
            high_pressure_through: c.high_pressure_through,
        };
    }
    if let Some(t) = params.technologies {
        machine.technologies = Technologies { milling: t.milling, turning: t.turning, cutting: t.cutting, printing: t.printing };
    }
    if let Some(l) = params.lathe {
        machine.lathe = LatheCaps {
            driven_tools: l.driven_tools,
            c_axis: l.c_axis,
            y_axis: l.y_axis,
            sub_spindle: l.sub_spindle,
            tailstock: l.tailstock,
            constant_surface_speed: l.constant_surface_speed,
            turrets: l.turrets,
            stations_per_turret: l.stations_per_turret,
            sub_spindle_max_rpm: l.sub_spindle_max_rpm,
            css_rpm_limit: l.css_rpm_limit,
            driven_max_rpm: l.driven_max_rpm,
        };
    }
    if let Some(r) = params.rotary {
        let mut axes = Vec::new();
        for a in r.axes {
            let direction: AxisDirection =
                serde_json::from_value(a.direction.clone()).map_err(|e| bad(cmd, format!("rotary axis {}: {e}", a.name)))?;
            let kind = match a.kind.as_deref().unwrap_or("table") {
                "table" => RotaryKind::Table,
                "head" => RotaryKind::Head,
                other => return Err(bad(cmd, format!("rotary axis {}: `kind` must be table or head (not `{other}`)", a.name))),
            };
            let d = RotaryAxis::default();
            axes.push(RotaryAxis {
                name: a.name,
                direction,
                kind,
                endless: a.endless,
                min: a.min.unwrap_or(d.min),
                max: a.max.unwrap_or(d.max),
                offset: a.offset.unwrap_or(d.offset),
            });
        }
        machine.rotary = RotaryCaps { positioned: r.positioned, fourth: r.fourth, simultaneous: r.simultaneous, tcp: r.tcp, polar: r.polar, axes };
        if machine.rotary_axes.is_empty() {
            machine.rotary_axes = machine.rotary.names().into_iter().map(str::to_string).collect();
        }
    }
    // On a case-insensitive disk `A.json` and `a.json` are one file: two ids that differ only in case cannot both be kept.
    if matches!(store, Store::Folder(_)) && list.machines.iter().any(|m| m.id != machine.id && m.id.eq_ignore_ascii_case(&machine.id)) {
        return Err(bad(
            cmd,
            format!("a machine whose id differs from `{}` only in case exists; its file would be the same on some disks", machine.id),
        ));
    }
    let saved = machine.clone();
    list.upsert(machine).map_err(|e| bad(cmd, e.to_string()))?;
    write(cmd, &store, &list, &saved)?;
    reply(&store, &list)
}

fn remove_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.machines.remove";
    let store = resolve(cmd, p)?;
    let id = str_(p, "id").map(str::trim).filter(|s| !s.is_empty()).ok_or_else(|| bad(cmd, "`id` is required"))?;
    let mut list = read(cmd, &store)?;
    if !list.remove(id) {
        return Err(bad(cmd, format!("no machine `{id}` in the list")));
    }
    match &store {
        Store::File(path) => FILE.write(cmd, path, &list)?,
        Store::Folder(dir) => {
            let file = machine_file(dir, id);
            as_text(cmd, &file)
                .and_then(|f| solidcraft_io::vfs::remove(f).map_err(|e| bad(cmd, format!("cannot delete {}: {e}", file.display()))))?;
        }
    }
    reply(&store, &list)
}

fn reply(store: &Store, list: &MachineLibrary) -> Result<Value> {
    Ok(json!({"path": store.path().display().to_string(), "machines": list.machines}))
}

/// The machine with `id` in the per-user list, if the list can be read and has it. Setups use it
/// to find their machine's post.
pub(super) fn find(id: &str) -> Option<Machine> {
    if !valid_key(id) {
        return None;
    }
    match resolve("machining.post", &json!({})).ok()? {
        Store::File(path) => read("machining.post", &Store::File(path)).ok()?.machine(id).cloned(),
        Store::Folder(dir) => {
            migrate("machining.post", &dir).ok()?;
            let one = read_file("machining.post", &machine_file(&dir, id)).ok()?;
            one.machine(id).cloned()
        }
    }
}

/// The machine a setup is worked out with: the design's own copy when it has one, else the list's
/// entry. A computer without the machine in its list therefore calculates the same as the one that
/// made the design.
pub(super) fn for_setup(setup: &CamSetup) -> Option<Machine> {
    let id = setup.machine.as_deref()?;
    setup.machine_data.as_ref().filter(|m| m.id == id).cloned().or_else(|| find(id))
}

/// How the design's copies compare with the libraries here: per machine and material `null` (the
/// design has no copy), `same`, `differs` (the library's entry of that id is another one: the design
/// keeps its copy and says so) or `not_in_library`.
pub(super) fn library_state(setup: &CamSetup) -> Value {
    fn compare<T: PartialEq>(mine: Option<&T>, library: Option<T>) -> Value {
        match (mine, library) {
            (None, _) => Value::Null,
            (Some(_), None) => json!("not_in_library"),
            (Some(a), Some(b)) => json!(if *a == b { "same" } else { "differs" }),
        }
    }
    let machine = setup.machine_data.as_ref().map(|m| find(&m.id));
    let material = setup.material.as_ref().map(|m| super::machining_materials::library().materials.into_iter().find(|x| x.id == m.id));
    let differs = |v: &Value| v == "differs";
    let (machine, material) = (compare(setup.machine_data.as_ref(), machine.flatten()), compare(setup.material.as_ref(), material.flatten()));
    json!({"machine": machine, "material": material, "differs": differs(&machine) || differs(&material)})
}

fn refresh_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.setup.refresh_library";
    let params: SetupRefreshParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let both = params.machine.is_none() && params.material.is_none();
    let (want_machine, want_material) = (both || params.machine == Some(true), both || params.material == Some(true));
    let mut setup = s.doc.machining.setup(&params.setup).cloned().ok_or_else(|| bad(cmd, format!("no setup `{}`", params.setup)))?;
    let mut machine = Value::Null;
    if want_machine && let Some(id) = setup.machine.clone() {
        machine = match find(&id) {
            None => json!("not_in_library"),
            Some(m) if setup.machine_data.as_ref() == Some(&m) => json!("same"),
            Some(m) => {
                setup.machine_data = Some(m);
                setup.machine_source = DataSource::Library;
                json!("updated")
            }
        };
    }
    let mut material = Value::Null;
    if want_material && let Some(own) = setup.material.clone() {
        material = match super::machining_materials::library().materials.into_iter().find(|x| x.id == own.id) {
            None => json!("not_in_library"),
            Some(m) if m == own => json!("same"),
            Some(m) => {
                setup.material = Some(m);
                setup.material_source = DataSource::Library;
                json!("updated")
            }
        };
    }
    setup.validate().map_err(|e| bad(cmd, e.to_string()))?;
    if let Some(slot) = s.doc_mut().machining.setup_mut(&params.setup) {
        *slot = setup;
    }
    Ok(json!({"setup": params.setup, "machine": machine, "material": material}))
}

/// Where the machines are: one list file (a command's `path`), or the folder of one file per machine.
enum Store {
    File(std::path::PathBuf),
    Folder(std::path::PathBuf),
}

impl Store {
    fn path(&self) -> &std::path::Path {
        match self {
            Store::File(p) | Store::Folder(p) => p,
        }
    }
}

fn resolve(cmd: &str, p: &Value) -> Result<Store> {
    if str_(p, "path").map(str::trim).is_some_and(|s| !s.is_empty()) {
        return Ok(Store::File(FILE.resolve(cmd, p)?));
    }
    Ok(Store::Folder(FILE.directory(cmd, FOLDER)?))
}

fn as_text<'a>(cmd: &str, path: &'a std::path::Path) -> Result<&'a str> {
    path.to_str().ok_or_else(|| bad(cmd, format!("the path {} is not valid text", path.display())))
}

fn machine_file(dir: &std::path::Path, id: &str) -> std::path::PathBuf {
    dir.join(format!("{id}.json"))
}

/// A machine's file: a machine list holding that one machine, so the older readers can still read it.
fn read_file(cmd: &str, path: &std::path::Path) -> Result<MachineLibrary> {
    let content: MachineLibrary = FILE.read(cmd, path)?;
    content.validate().map_err(|e| bad(cmd, format!("{}: {e}", path.display())))?;
    Ok(content)
}

fn write_machine(cmd: &str, dir: &std::path::Path, machine: &Machine) -> Result<()> {
    let mut one = MachineLibrary::default();
    one.machines.push(machine.clone());
    FILE.write(cmd, &machine_file(dir, &machine.id), &one)
}

fn read(cmd: &str, store: &Store) -> Result<MachineLibrary> {
    match store {
        Store::File(path) => read_file(cmd, path),
        Store::Folder(dir) => {
            migrate(cmd, dir)?;
            read_folder(cmd, dir)
        }
    }
}

/// Every machine of the folder. Only `<id>.json` files are machines (a name with a dot before `.json`, such as a
/// sync conflict copy, is not); a file whose machine has another id than its name is refused, never guessed at.
fn read_folder(cmd: &str, dir: &std::path::Path) -> Result<MachineLibrary> {
    let files = match solidcraft_io::vfs::files_in(as_text(cmd, dir)?, MAX_MACHINES + 64) {
        Ok(files) => files,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Vec::new(),
        Err(e) => return Err(bad(cmd, format!("cannot read the folder {}: {e}", dir.display()))),
    };
    let mut files: Vec<std::path::PathBuf> = files.into_iter().map(std::path::PathBuf::from).collect();
    files.sort();
    let mut list = MachineLibrary::default();
    for file in files {
        let stem = match (file.extension().and_then(|e| e.to_str()), file.file_stem().and_then(|s| s.to_str())) {
            (Some(e), Some(stem)) if e.eq_ignore_ascii_case("json") && valid_key(stem) => stem.to_owned(),
            _ => continue,
        };
        for machine in read_file(cmd, &file)?.machines {
            if machine.id != stem {
                return Err(bad(cmd, format!("{} holds the machine `{}`; the file of a machine is named after its id", file.display(), machine.id)));
            }
            list.upsert(machine).map_err(|e| bad(cmd, e.to_string()))?;
        }
    }
    Ok(list)
}

/// Writes what a command changed: the machine's own file, or the whole list file.
fn write(cmd: &str, store: &Store, list: &MachineLibrary, saved: &Machine) -> Result<()> {
    match store {
        Store::File(path) => FILE.write(cmd, path, list),
        Store::Folder(dir) => write_machine(cmd, dir, saved),
    }
}

/// The older single file `machining-machines.json` (beside the folder) becomes one file per machine: a machine that has its
/// file already keeps it, the old file is copied to `machining-machines.json.bak` (a number is added when one exists; nothing
/// is ever overwritten), and only when the copy reads back the same is the old file taken away.
fn migrate(cmd: &str, dir: &std::path::Path) -> Result<()> {
    let Some(parent) = dir.parent() else { return Ok(()) };
    let old = parent.join(FILE.file);
    let old_text = as_text(cmd, &old)?;
    if !solidcraft_io::vfs::exists(old_text) {
        return Ok(());
    }
    let list = read_file(cmd, &old)?;
    solidcraft_io::vfs::create_dir_all(as_text(cmd, dir)?).map_err(|e| bad(cmd, format!("cannot make {}: {e}", dir.display())))?;
    for machine in &list.machines {
        if !solidcraft_io::vfs::exists(as_text(cmd, &machine_file(dir, &machine.id))?) {
            write_machine(cmd, dir, machine)?;
        }
    }
    let bytes = solidcraft_io::vfs::read(old_text, 8 * 1024 * 1024).map_err(|e| bad(cmd, format!("cannot read {}: {e}", old.display())))?;
    let backup = (0..100)
        .map(|n| parent.join(if n == 0 { format!("{}.bak", FILE.file) } else { format!("{}.bak{n}", FILE.file) }))
        .find(|p| as_text(cmd, p).is_ok_and(|t| !solidcraft_io::vfs::exists(t)))
        .ok_or_else(|| bad(cmd, format!("too many backups of {} beside it", old.display())))?;
    let backup_text = as_text(cmd, &backup)?;
    solidcraft_io::vfs::write(backup_text, &bytes).map_err(|e| bad(cmd, format!("cannot write {}: {e}", backup.display())))?;
    if solidcraft_io::vfs::read(backup_text, 8 * 1024 * 1024).ok().as_deref() != Some(&bytes[..]) {
        return Err(bad(cmd, format!("the copy {} does not match {}; the old file stays", backup.display(), old.display())));
    }
    solidcraft_io::vfs::remove(old_text).map_err(|e| bad(cmd, format!("cannot take away {}: {e}", old.display())))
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
        let first = run(
            &mut s,
            "machining.machines.save",
            json!({"path": at, "name": "Ender Router", "post": "grbl", "rotary_axes": ["A"], "travel_x": 300, "coolants": {"air": true}}),
        );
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
        let laser =
            run(&mut s, "machining.machines.save", json!({"path": at, "id": "ender-router-2", "name": "Laser", "technologies": {"cutting": true}}));
        let laser = laser["machines"].as_array().and_then(|m| m.iter().find(|m| m["id"] == "ender-router-2")).unwrap().clone();
        assert_eq!(laser["technologies"], json!({"milling": false, "turning": false, "cutting": true, "printing": false}));
        assert!(s.execute("machining.machines.save", &json!({"path": at, "name": "x", "rotary_axes": ["Q"]})).is_err());
        // The lookahead is saved, listed, and 1 to 100000; a machine without it has none.
        let seen = run(
            &mut s,
            "machining.machines.save",
            json!({"path": at, "id": "ender-router-2", "name": "Laser", "technologies": {"cutting": true}, "lookahead": 300}),
        );
        let by_id = |v: &Value, id: &str| v["machines"].as_array().and_then(|m| m.iter().find(|m| m["id"] == id)).cloned().unwrap_or_default();
        assert_eq!(by_id(&seen, "ender-router-2")["lookahead"], 300);
        assert!(by_id(&run(&mut s, "machining.machines.list", json!({"path": at})), "ender-router")["lookahead"].is_null());
        for bad in [0, 100_001] {
            assert!(s.execute("machining.machines.save", &json!({"path": at, "name": "x", "lookahead": bad})).is_err(), "{bad}");
        }
        let rated = run(
            &mut s,
            "machining.machines.save",
            json!({"path": at, "id": "ender-router-2", "name": "Laser", "technologies": {"cutting": true}, "block_rate": 1000}),
        );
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

    /// The design is the evidence: its copies of machine and material calculate the same without the
    /// libraries, a differing library entry is reported and never applied silently, and designs saved
    /// before the copies existed open as before.
    #[test]
    fn the_design_keeps_the_machine_and_material_it_was_worked_out_with() {
        use serde_json::Value;
        let mut s = Session::default();
        // The settings folder here is the test one (see `user_storage::native_settings_dir`).
        run(
            &mut s,
            "machining.machines.save",
            json!({"id": "beleg-mill", "name": "Beleg Mill", "max_spindle_rpm": 12000, "max_feed": 3000, "acceleration": 1.5, "lookahead": 40, "block_rate": 500}),
        );
        // The test's own material: the settings folder is shared by the tests running at the same time, so
        // changing the library's C45 here would change what the roughing tests read.
        run(
            &mut s,
            "machining.materials.save",
            json!({"id": "beleg-steel", "name": "Beleg Steel", "group": "unalloyed_steel", "kc1": 1500, "mc": 0.25}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top", "machine": "beleg-mill", "material": "Beleg Steel"}));
        let own = s.doc.machining.setups[0].machine_data.clone().expect("the machine is copied into the design");
        assert_eq!((own.id.as_str(), own.max_spindle_rpm, own.lookahead, own.block_rate), ("beleg-mill", Some(12000.0), Some(40), Some(500.0)));
        let at_start = (
            super::super::machining_rough::machine(&s.doc.machining.setups[0]).0.max_feed,
            super::super::machining_rough::lookahead(&s.doc.machining.setups[0]),
        );
        assert_eq!(at_start.0, Some(3000.0));
        // Saved and opened again: equal.
        let cold = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
        assert_eq!(cold.doc.machining, s.doc.machining);
        // The machine is not in the list here: the design calculates the same.
        run(&mut s, "machining.machines.remove", json!({"id": "beleg-mill"}));
        assert!(find("beleg-mill").is_none());
        let setup = &cold.doc.machining.setups[0];
        assert_eq!((super::super::machining_rough::machine(setup).0.max_feed, super::super::machining_rough::lookahead(setup)), at_start);
        assert_eq!(for_setup(setup).map(|m| m.max_spindle_rpm), Some(Some(12000.0)));
        assert_eq!(library_state(setup)["machine"], "not_in_library");
        // A later save of the setup keeps the design's copy, with the machine gone from the list.
        let r = run(&mut s, "machining.setup", json!({"name": "Top", "work_offset": 2}));
        assert_eq!(r["setup"]["machine_data"]["max_feed"], 3000.0);
        // The list has another entry with the same id: the design keeps its copy and says so.
        run(&mut s, "machining.machines.save", json!({"id": "beleg-mill", "name": "Beleg Mill", "max_spindle_rpm": 12000, "max_feed": 1500}));
        let r = run(&mut s, "machining.setup", json!({"name": "Top", "work_offset": 3}));
        assert_eq!(
            (r["setup"]["machine_data"]["max_feed"].as_f64(), &r["setup"]["library"]["machine"], &r["setup"]["library"]["differs"]),
            (Some(3000.0), &json!("differs"), &json!(true)),
            "{r}"
        );
        assert_eq!(super::super::machining_rough::machine(&s.doc.machining.setups[0]).0.max_feed, Some(3000.0));
        // Only the command takes the library's entry.
        let r = run(&mut s, "machining.setup.refresh_library", json!({"setup": "Top"}));
        assert_eq!((&r["machine"], &r["material"]), (&json!("updated"), &json!("same")), "{r}");
        assert_eq!(s.doc.machining.setups[0].machine_data.as_ref().and_then(|m| m.max_feed), Some(1500.0));
        let r = run(&mut s, "machining.setup.refresh_library", json!({"setup": "Top", "machine": true}));
        assert_eq!(r["machine"], "same");
        assert!(s.execute("machining.setup.refresh_library", &json!({"setup": "Nope"})).is_err());
        // The material's copy: a changed library entry differs, the design keeps its data.
        let mut c45 = s.doc.machining.setups[0].material.clone().expect("copy");
        assert_eq!(s.doc.machining.setups[0].material_source, solidcraft_doc::machining::DataSource::Library);
        c45.kc1 = Some(1234.0);
        run(&mut s, "machining.materials.save", json!({"id": c45.id, "name": c45.name, "group": "unalloyed_steel", "kc1": 1234, "mc": c45.mc}));
        let r = run(&mut s, "machining.setup", json!({"name": "Top"}));
        assert_eq!((&r["setup"]["library"]["material"], r["setup"]["material"]["kc1"].as_f64() == c45.kc1), (&json!("differs"), false), "{r}");
        run(&mut s, "machining.machines.remove", json!({"id": "beleg-mill"}));
        run(&mut s, "machining.materials.remove", json!({"id": "beleg-steel"}));
        // A design from before the copies: neither field, and it opens and reads its machine from the list.
        let mut old = serde_json::to_value(&s.doc.machining).unwrap();
        for setup in old["setups"].as_array_mut().unwrap() {
            for key in ["machine_data", "machine_source", "material_source"] {
                setup.as_object_mut().unwrap().remove(key);
            }
        }
        let old: solidcraft_doc::machining::CamSettings = serde_json::from_value(old).unwrap();
        assert!(old.setups[0].machine_data.is_none());
        assert_eq!(library_state(&old.setups[0])["machine"], Value::Null);
        assert!(for_setup(&old.setups[0]).is_none(), "nothing in the list, nothing in the design: as before");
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

    /// What a lathe can do is saved, listed, saved again unchanged, kept in the design's copy of the
    /// machine and compared with the library's entry like every other value of the machine; a machine
    /// without it writes nothing of it.
    #[test]
    fn lathe_capabilities_are_saved_listed_copied_and_compared() {
        let path = std::env::temp_dir().join(format!("sc-machines-lathe-{}.json", std::process::id()));
        let _ = std::fs::remove_file(&path);
        let at = path.to_string_lossy().into_owned();
        let mut s = Session::default();
        let lathe = json!({"driven_tools": true, "c_axis": true, "y_axis": true, "constant_surface_speed": true, "turrets": 3, "stations_per_turret": 12, "sub_spindle": true, "sub_spindle_max_rpm": 5000, "css_rpm_limit": 4000});
        let saved = run(
            &mut s,
            "machining.machines.save",
            json!({"path": at, "id": "lathe-a", "name": "Lathe A", "technologies": {"turning": true}, "lathe": lathe}),
        );
        let found = saved["machines"].as_array().and_then(|m| m.iter().find(|m| m["id"] == "lathe-a")).cloned().unwrap_or_default();
        assert_eq!(found["lathe"]["turrets"], 3);
        assert_eq!(
            (found["lathe"]["c_axis"].as_bool(), found["lathe"]["tailstock"].as_bool(), found["lathe"]["css_rpm_limit"].as_f64()),
            (Some(true), Some(false), Some(4000.0))
        );
        // A machine without the abilities writes no `lathe` at all, so older files stay as they are.
        let plain = run(&mut s, "machining.machines.save", json!({"path": at, "id": "plain", "name": "Plain"}));
        assert!(plain["machines"].as_array().and_then(|m| m.iter().find(|m| m["id"] == "plain")).is_some_and(|m| m.get("lathe").is_none()));
        // List, then save with exactly the listed data: nothing changes.
        let listed = run(&mut s, "machining.machines.list", json!({"path": at}));
        for machine in listed["machines"].as_array().cloned().unwrap_or_default() {
            let mut params = machine.clone();
            params["path"] = json!(at);
            assert_eq!(run(&mut s, "machining.machines.save", params)["machines"], listed["machines"], "{}", machine["id"]);
        }
        // Bad numbers are refused.
        for bad in [json!({"turrets": 17}), json!({"stations_per_turret": 100}), json!({"css_rpm_limit": 0}), json!({"sub_spindle_max_rpm": -1})] {
            assert!(s.execute("machining.machines.save", &json!({"path": at, "name": "x", "lathe": bad})).is_err(), "{bad}");
        }
        let _ = std::fs::remove_file(&path);
        // The design copies the machine with its abilities (the test settings folder holds this list)
        // and says when the library's entry is another one; only the refresh command takes it over.
        run(
            &mut s,
            "machining.machines.save",
            json!({"id": "lathe-beleg", "name": "Lathe Beleg", "technologies": {"turning": true}, "lathe": lathe}),
        );
        run(&mut s, "machining.setup", json!({"name": "Dreh", "machine": "lathe-beleg"}));
        let copy = s.doc.machining.setups[0].machine_data.clone().expect("the machine is copied into the design");
        assert!(copy.lathe.c_axis && copy.lathe.driven_tools && copy.lathe.turrets == 3 && copy.lathe.css_rpm_limit == Some(4000.0));
        assert_eq!(library_state(&s.doc.machining.setups[0])["machine"], "same");
        let cold = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
        assert_eq!(cold.doc.machining, s.doc.machining, "saved and opened again: equal");
        let mut changed = lathe.clone();
        changed["tailstock"] = json!(true);
        run(
            &mut s,
            "machining.machines.save",
            json!({"id": "lathe-beleg", "name": "Lathe Beleg", "technologies": {"turning": true}, "lathe": changed}),
        );
        assert_eq!(library_state(&s.doc.machining.setups[0])["machine"], "differs");
        assert!(!for_setup(&s.doc.machining.setups[0]).is_some_and(|m| m.lathe.tailstock), "the design keeps its own copy");
        let r = run(&mut s, "machining.setup.refresh_library", json!({"setup": "Dreh", "machine": true}));
        assert_eq!(r["machine"], "updated");
        assert!(s.doc.machining.setups[0].machine_data.as_ref().is_some_and(|m| m.lathe.tailstock));
        run(&mut s, "machining.machines.remove", json!({"id": "lathe-beleg"}));
        // A design from before: its machine copy has no `lathe` and reads as none of it.
        let mut old = serde_json::to_value(&s.doc.machining).unwrap();
        if let Some(copy) = old["setups"][0]["machine_data"].as_object_mut() {
            copy.remove("lathe");
        }
        let old: solidcraft_doc::machining::CamSettings = serde_json::from_value(old).unwrap();
        assert!(old.setups[0].machine_data.as_ref().is_some_and(|m| m.lathe.is_default()));
    }

    /// A machine has a file of its own, `machines/<id>.json`, in the settings folder. The older single file is split into those
    /// once (a machine that has its file keeps it), and kept beside as `.bak`, a number added when one exists.
    #[test]
    fn every_machine_has_a_file_of_its_own_and_an_older_single_file_is_split_and_kept() {
        let settings = std::env::temp_dir().join(format!("sc-machine-files-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&settings);
        assert!(std::fs::create_dir_all(&settings).is_ok());
        crate::plugin::user_storage::isolate_settings_dir(settings.clone());
        let (old, folder) = (settings.join("machining-machines.json"), settings.join("machines"));
        let first = r#"{"format":1,"machines":[{"id":"mill-a","name":"Mill A","acceleration":2},{"id":"router","name":"Router"}]}"#;
        assert!(std::fs::write(&old, first).is_ok());
        let mut s = Session::default();
        let ids = |listed: &Value| {
            listed["machines"].as_array().map(|a| a.iter().map(|m| m["id"].as_str().unwrap_or_default().to_owned()).collect::<Vec<_>>())
        };
        let listed = run(&mut s, "machining.machines.list", json!({}));
        assert_eq!(ids(&listed), Some(vec!["mill-a".to_owned(), "router".to_owned()]));
        assert_eq!(listed["path"].as_str(), folder.to_str());
        assert!(folder.join("mill-a.json").is_file() && folder.join("router.json").is_file());
        assert!(!old.exists(), "the old file is taken away");
        assert_eq!(std::fs::read_to_string(settings.join("machining-machines.json.bak")).ok().as_deref(), Some(first), "and kept as it was");
        // A new machine: its own file, and the old file does not come back.
        run(&mut s, "machining.machines.save", json!({"id": "laser", "name": "Laser", "technologies": {"cutting": true}}));
        assert!(folder.join("laser.json").is_file() && !old.exists());
        // A machine's file holds a machine list of that one machine.
        let text = std::fs::read_to_string(folder.join("laser.json")).unwrap_or_default();
        let one: MachineLibrary = serde_json::from_str(&text).unwrap_or_default();
        assert_eq!(one.machines.iter().map(|m| m.id.as_str()).collect::<Vec<_>>(), ["laser"]);
        // Two ids that differ only in case would be one file on some disks.
        assert!(s.execute("machining.machines.save", &json!({"id": "Laser", "name": "x"})).is_err());
        // What is not `<id>.json` is no machine (a sync conflict copy).
        assert!(std::fs::write(folder.join("laser.sync-conflict-1.json"), "not json").is_ok());
        assert_eq!(ids(&run(&mut s, "machining.machines.list", json!({}))), Some(vec!["laser".to_owned(), "mill-a".to_owned(), "router".to_owned()]));
        // A file named for another machine than it holds is refused, not guessed at.
        assert!(std::fs::write(folder.join("odd.json"), r#"{"format":1,"machines":[{"id":"other","name":"Other"}]}"#).is_ok());
        assert!(s.execute("machining.machines.list", &json!({})).is_err());
        assert!(std::fs::remove_file(folder.join("odd.json")).is_ok());
        // Removing a machine takes its file away, and no other.
        let left = run(&mut s, "machining.machines.remove", json!({"id": "router"}));
        assert_eq!(ids(&left), Some(vec!["laser".to_owned(), "mill-a".to_owned()]));
        assert!(!folder.join("router.json").exists() && folder.join("mill-a.json").is_file());
        // An old file found again (an older version ran): the machines that have a file keep it, the file is kept as `.bak1`.
        let again = r#"{"format":1,"machines":[{"id":"mill-a","name":"Changed"},{"id":"router","name":"Router back"}]}"#;
        assert!(std::fs::write(&old, again).is_ok());
        let listed = run(&mut s, "machining.machines.list", json!({}));
        let name = |id: &str| {
            listed["machines"].as_array().and_then(|a| a.iter().find(|m| m["id"] == id)).and_then(|m| m["name"].as_str().map(str::to_owned))
        };
        assert_eq!((name("mill-a").as_deref(), name("router").as_deref()), (Some("Mill A"), Some("Router back")));
        assert_eq!(std::fs::read_to_string(settings.join("machining-machines.json.bak1")).ok().as_deref(), Some(again));
        assert_eq!(
            std::fs::read_to_string(settings.join("machining-machines.json.bak")).ok().as_deref(),
            Some(first),
            "the first copy is never overwritten"
        );
        let _ = std::fs::remove_dir_all(&settings);
    }
}
