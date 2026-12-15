//! The tool library commands: the cutting tools a machine or a user owns, kept in one JSON file
//! outside every design (so it can be shared between computers). An operation takes a tool from it
//! with `machining.tool.define`, which copies the tool into the design.

use serde_json::{Value, json};
use solidcraft_machining::ToolLibrary;

use super::CommandSpec;
use crate::params::{bad, num, str_};
use crate::schema::machining::{LibraryListParams, LibraryRemoveToolParams, LibraryResult, LibrarySaveToolParams};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const LIST: TypedContract<LibraryListParams> = TypedContract::new();
const SAVE: TypedContract<LibrarySaveToolParams> = TypedContract::new();
const REMOVE: TypedContract<LibraryRemoveToolParams> = TypedContract::new();

/// The library file's name in the settings folder.
const FILE_NAME: &str = "machining-tools.json";

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("machining.library.list", "List Tool Library", crate::checked!("machining.library.list", list_cmd))
        .icon("library")
        .noundo()
        .contract(&LIST)
        .output(output_schema_for::<LibraryResult>)
        .params("path?: library file (.json; default machining-tools.json in the user's settings folder) → {path, tools}"),
    CommandSpec::new("machining.library.save_tool", "Save Tool to Library", crate::checked!("machining.library.save_tool", save_cmd))
        .icon("library")
        .noundo()
        .contract(&SAVE)
        .output(output_schema_for::<LibraryResult>)
        .params(
            "path?; number (1…9999); kind?: flat_endmill|ball_endmill|bull_endmill|chamfer_mill|face_mill|drill|spot_drill|tap; diameter (mm); \
             flute_length (mm); description?; flutes?; spindle_rpm?; feed?; plunge_feed?; stepdown?; stepover?; cutting_speed?; \
             feed_per_tooth?; coolant?; overall_length?; shank_diameter?; corner_radius?; tip_angle?; tip_diameter?; pitch? → adds the tool or replaces the one with its number",
        ),
    CommandSpec::new("machining.library.remove_tool", "Remove Tool from Library", crate::checked!("machining.library.remove_tool", remove_cmd))
        .icon("delete")
        .noundo()
        .contract(&REMOVE)
        .output(output_schema_for::<LibraryResult>)
        .params("path?; number"),
];

fn list_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let path = resolve("machining.library.list", p)?;
    reply(&path, &read("machining.library.list", &path)?)
}

fn save_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.library.save_tool";
    let path = resolve(cmd, p)?;
    let tool = super::machining::tool_from_params(cmd, p)?;
    let mut library = read(cmd, &path)?;
    library.upsert(tool).map_err(|e| bad(cmd, e.to_string()))?;
    write(cmd, &path, &library)?;
    reply(&path, &library)
}

fn remove_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.library.remove_tool";
    let path = resolve(cmd, p)?;
    let number = num(p, "number").filter(|n| *n >= 1.0 && *n <= 9999.0 && n.fract() == 0.0).map(|n| n as u32).ok_or_else(|| bad(cmd, "`number` must be an integer 1…9999"))?;
    let mut library = read(cmd, &path)?;
    if !library.remove(number) {
        return Err(bad(cmd, format!("no tool {number} in the library")));
    }
    write(cmd, &path, &library)?;
    reply(&path, &library)
}

fn reply(path: &std::path::Path, library: &ToolLibrary) -> Result<Value> {
    Ok(json!({"path": path.display().to_string(), "tools": library.tools}))
}

/// The library file the command works on: the `path` given, else the per-user one.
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
            .ok_or_else(|| bad(cmd, "there is no settings folder for the tool library; pass `path`")),
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn read(cmd: &str, path: &std::path::Path) -> Result<ToolLibrary> {
    // A file bigger than any sensible library is refused before it is read.
    const MAX_BYTES: u64 = 8 * 1024 * 1024;
    let text = match std::fs::metadata(path) {
        Ok(meta) if meta.len() > MAX_BYTES => return Err(bad(cmd, "the tool library file is too large")),
        Ok(_) => std::fs::read_to_string(path).map_err(|e| bad(cmd, format!("cannot read {}: {e}", path.display())))?,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(ToolLibrary::default()),
        Err(e) => return Err(bad(cmd, format!("cannot read {}: {e}", path.display()))),
    };
    let library: ToolLibrary = serde_json::from_str(&text).map_err(|e| bad(cmd, format!("{} is not a tool library: {e}", path.display())))?;
    library.validate().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(library)
}

/// Write the library beside its final name first and move it into place, so a crash or a full
/// disk never leaves half a library (a file that Syncthing could then spread).
#[cfg(not(target_arch = "wasm32"))]
fn write(cmd: &str, path: &std::path::Path, library: &ToolLibrary) -> Result<()> {
    let text = serde_json::to_string_pretty(library).map_err(|e| bad(cmd, e.to_string()))?;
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
    Err(bad(cmd, "the tool library is a file on this computer; the web version has none"))
}

#[cfg(target_arch = "wasm32")]
fn read(cmd: &str, _: &std::path::Path) -> Result<ToolLibrary> {
    Err(bad(cmd, "the tool library is a file on this computer; the web version has none"))
}

#[cfg(target_arch = "wasm32")]
fn write(cmd: &str, _: &std::path::Path, _: &ToolLibrary) -> Result<()> {
    Err(bad(cmd, "the tool library is a file on this computer; the web version has none"))
}
