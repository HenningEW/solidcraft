//! The material library commands: the workpiece materials a user mills, kept in one JSON file beside
//! the tool library, outside every design. It starts with common steels, stainless steels and
//! aluminium. A setup takes its material from it and keeps a copy; a tool's cutting data presets
//! name the material they are for.

use serde_json::{Value, json};
use solidcraft_machining::{CuttingRange, Material, MaterialGroup, MaterialLibrary};

use super::CommandSpec;
use super::machining_files::Library;
use crate::params::{bad, str_};
use crate::schema::machining::{MaterialsListParams, MaterialsRemoveParams, MaterialsResult, MaterialsSaveParams};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const LIST: TypedContract<MaterialsListParams> = TypedContract::new();
const SAVE: TypedContract<MaterialsSaveParams> = TypedContract::new();
const REMOVE: TypedContract<MaterialsRemoveParams> = TypedContract::new();

const FILE: Library = Library { file: "machining-materials.json", what: "material library" };

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("machining.materials.list", "List Workpiece Materials", crate::checked!("machining.materials.list", list_cmd))
        .icon("library")
        .noundo()
        .contract(&LIST)
        .output(output_schema_for::<MaterialsResult>)
        .params("path?: material library file (.json; default machining-materials.json in the user's settings folder) → {path, materials}"),
    CommandSpec::new("machining.materials.save", "Save Workpiece Material", crate::checked!("machining.materials.save", save_cmd))
        .icon("library")
        .noundo()
        .contract(&SAVE)
        .output(output_schema_for::<MaterialsResult>)
        .params(
            "path?; id? (letters, digits, ., -, _; made from the name when omitted); name; aliases?: [other names]; \
             group?: aluminium|unalloyed_steel|low_alloy_steel|stainless_steel|other (default other); hardness? (HB the data is for); \
             kc1? (N/mm²), mc? (default the group's); speed?: [from, to] m/min, feed_per_tooth?: [from, to], width?: [from, to] (shares of the \
             diameter): trochoidal starting ranges, all three or none; notes? → adds the material or replaces the one with its id",
        ),
    CommandSpec::new("machining.materials.remove", "Remove Workpiece Material", crate::checked!("machining.materials.remove", remove_cmd))
        .icon("delete")
        .noundo()
        .contract(&REMOVE)
        .output(output_schema_for::<MaterialsResult>)
        .params("path?; id"),
];

/// The user's materials, or the starting ones when the file is missing or cannot be read.
pub(super) fn library() -> MaterialLibrary {
    let cmd = "machining.materials.list";
    FILE.resolve(cmd, &json!({})).and_then(|path| read(cmd, &path)).unwrap_or_default()
}

fn read(cmd: &str, path: &std::path::Path) -> Result<MaterialLibrary> {
    let content: MaterialLibrary = FILE.read(cmd, path)?;
    content.validate().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(content)
}

fn reply(path: &std::path::Path, library: &MaterialLibrary) -> Result<Value> {
    Ok(json!({"path": path.display().to_string(), "materials": library.materials}))
}

fn list_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.materials.list";
    let path = FILE.resolve(cmd, p)?;
    reply(&path, &read(cmd, &path)?)
}

/// A key from a material's name: its letters, digits, dots and underscores in lower case, `-` between.
fn slug(name: &str) -> String {
    let mut out = String::new();
    for c in name.trim().chars().take(48) {
        if c.is_ascii_alphanumeric() || matches!(c, '.' | '_') {
            out.push(c.to_ascii_lowercase());
        } else if !out.is_empty() && !out.ends_with('-') {
            out.push('-');
        }
    }
    out.trim_end_matches('-').to_owned()
}

fn save_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.materials.save";
    let params: MaterialsSaveParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let path = FILE.resolve(cmd, p)?;
    let mut library = read(cmd, &path)?;
    let id = match params.id.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
        Some(id) => id.to_owned(),
        None => {
            let id = Some(slug(&params.name)).filter(|s| !s.is_empty()).unwrap_or_else(|| "material".into());
            if library.materials.iter().any(|m| m.id == id) {
                return Err(bad(cmd, format!("the library already has a material `{id}`; pass its `id` to replace it")));
            }
            id
        }
    };
    let group = match params.group.as_deref() {
        None => MaterialGroup::Other,
        Some(g) => MaterialGroup::ALL.into_iter().find(|x| x.id() == g).ok_or_else(|| bad(cmd, format!("unknown material group `{g}`")))?,
    };
    let range = match (params.speed, params.feed_per_tooth, params.width) {
        (None, None, None) => None,
        (Some([a, b]), Some([c, d]), Some([e, f])) => Some(CuttingRange { speed: (a, b), feed_per_tooth: (c, d), width: (e, f) }),
        _ => return Err(bad(cmd, "the trochoidal range needs `speed`, `feed_per_tooth` and `width` together")),
    };
    let usual = group.force();
    library
        .upsert(Material {
            id,
            name: params.name.trim().to_owned(),
            aliases: params.aliases.unwrap_or_default().iter().map(|a| a.trim().to_owned()).filter(|a| !a.is_empty()).collect(),
            group,
            hardness: params.hardness,
            kc1: params.kc1.or(usual.map(|u| u.0)),
            mc: params.mc.or(usual.map(|u| u.1)),
            range,
            notes: params.notes.unwrap_or_default().trim().to_owned(),
        })
        .map_err(|e| bad(cmd, e.to_string()))?;
    FILE.write(cmd, &path, &library)?;
    reply(&path, &library)
}

fn remove_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.materials.remove";
    let path = FILE.resolve(cmd, p)?;
    let id = str_(p, "id").map(str::trim).filter(|s| !s.is_empty()).ok_or_else(|| bad(cmd, "`id` is required"))?;
    let mut library = read(cmd, &path)?;
    if !library.remove(id) {
        return Err(bad(cmd, format!("no material `{id}` in the library")));
    }
    FILE.write(cmd, &path, &library)?;
    reply(&path, &library)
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
    fn materials_start_with_the_common_ones_and_are_kept_in_a_file() {
        let path = std::env::temp_dir().join(format!("sc-materials-{}.json", std::process::id()));
        let _ = std::fs::remove_file(&path);
        let at = path.to_string_lossy().into_owned();
        let mut s = Session::default();
        let count = |r: &Value| r["materials"].as_array().map_or(0, Vec::len);
        assert_eq!(count(&run(&mut s, "machining.materials.list", json!({"path": at}))), 8);
        assert!(!path.exists(), "listing writes nothing");
        let saved = run(
            &mut s,
            "machining.materials.save",
            json!({"path": at, "name": "16MnCr5", "aliases": ["1.7131"], "group": "low_alloy_steel", "hardness": 180}),
        );
        let new = saved["materials"].as_array().unwrap().iter().find(|m| m["id"] == "16mncr5").unwrap();
        assert_eq!((count(&saved), &new["kc1"], &new["group"]), (9, &json!(1725.0), &json!("low_alloy_steel")), "{new}");
        let changed = run(
            &mut s,
            "machining.materials.save",
            json!({"path": at, "id": "16mncr5", "name": "16MnCr5", "kc1": 1600, "mc": 0.25, "speed": [300, 400], "feed_per_tooth": [0.01, 0.015], "width": [0.1, 0.12]}),
        );
        assert_eq!(count(&changed), 9);
        for bad in [
            json!({"name": "16MnCr5"}),
            json!({"name": "x", "group": "wood"}),
            json!({"name": "x", "speed": [1, 2]}),
            json!({"name": "x", "aliases": ["C45"]}),
            json!({"name": "x", "hardness": -1}),
        ] {
            let mut p = bad.clone();
            p["path"] = json!(at);
            assert!(s.execute("machining.materials.save", &p).is_err(), "{bad}");
        }
        assert_eq!(count(&run(&mut s, "machining.materials.remove", json!({"path": at, "id": "16mncr5"}))), 8);
        assert!(s.execute("machining.materials.remove", &json!({"path": at, "id": "16mncr5"})).is_err());
        let _ = std::fs::remove_file(&path);
    }
}
