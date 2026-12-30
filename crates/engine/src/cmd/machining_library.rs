//! The tool library commands: the cutting tools a machine or a user owns, kept in one JSON file
//! outside every design (so it can be shared between computers). An operation takes a tool from it
//! with `machining.tool.define`, which copies the tool into the design.

use serde_json::{Value, json};
use solidcraft_machining::ToolLibrary;

use super::CommandSpec;
use super::machining_files::Library;
use crate::params::{bad, num};
use crate::schema::machining::{LibraryListParams, LibraryRemoveToolParams, LibraryResult, LibrarySaveToolParams};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const LIST: TypedContract<LibraryListParams> = TypedContract::new();
const SAVE: TypedContract<LibrarySaveToolParams> = TypedContract::new();
const REMOVE: TypedContract<LibraryRemoveToolParams> = TypedContract::new();

const FILE: Library = Library { file: "machining-tools.json", what: "tool library" };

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
            "path?; number (1…9999); kind?: flat_endmill|ball_endmill|bull_endmill|chamfer_mill|face_mill|drill|spot_drill|tap|thread_mill|probe; diameter (mm); \
             flute_length (mm); description?; flutes?; spindle_rpm?; feed?; plunge_feed?; stepdown?; stepover?; cutting_speed?; \
             feed_per_tooth?; hmax?; entry_speed?; entry_feed_per_tooth?; entry_angle?; coolant?; overall_length?; shank_diameter?; corner_radius?; tip_angle?; tip_diameter?; pitch?; thread_teeth? (required for a thread mill), neck_diameter?, neck_length?, overhang?, tool_material?; presets?: [{name, material?, trochoidal?, cutting_speed?, feed_per_tooth?, hmax?, spindle_rpm?, feed?, plunge_feed?, stepdown?, stepover?, entry_speed?, entry_feed_per_tooth?, entry_angle?, coolant?}] → adds the tool or replaces the one with its number",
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
    let number = num(p, "number")
        .filter(|n| *n >= 1.0 && *n <= 9999.0 && n.fract() == 0.0)
        .map(|n| n as u32)
        .ok_or_else(|| bad(cmd, "`number` must be an integer 1…9999"))?;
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

fn resolve(cmd: &str, p: &Value) -> Result<std::path::PathBuf> {
    FILE.resolve(cmd, p)
}

fn read(cmd: &str, path: &std::path::Path) -> Result<ToolLibrary> {
    let content: ToolLibrary = FILE.read(cmd, path)?;
    content.validate().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(content)
}

fn write(cmd: &str, path: &std::path::Path, content: &ToolLibrary) -> Result<()> {
    FILE.write(cmd, path, content)
}
