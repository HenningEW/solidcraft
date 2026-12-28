//! The holder library commands: the chucks, collets and vises a user clamps with, kept in one JSON file beside
//! the other libraries, outside every design. A setup takes its holder from it and keeps a copy (its `workholding`),
//! so a design works out the same on a computer without the library.

use serde_json::{Value, json};
use solidcraft_machining::workholding::{HolderEntry, HolderLibrary, Workholding};

use super::CommandSpec;
use super::machining_files::Library;
use crate::params::{bad, str_};
use crate::schema::machining::{HoldersListParams, HoldersRemoveParams, HoldersResult, HoldersSaveParams};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const LIST: TypedContract<HoldersListParams> = TypedContract::new();
const SAVE: TypedContract<HoldersSaveParams> = TypedContract::new();
const REMOVE: TypedContract<HoldersRemoveParams> = TypedContract::new();

const FILE: Library = Library { file: "machining-holders.json", what: "holder library" };

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("machining.holders.list", "List Holders", crate::checked!("machining.holders.list", list_cmd))
        .icon("library")
        .noundo()
        .contract(&LIST)
        .output(output_schema_for::<HoldersResult>)
        .params("path?: holder library file (.json; default machining-holders.json in the user's settings folder) → {path, holders: [{id, name, notes, hold}]}"),
    CommandSpec::new("machining.holders.save", "Save Holder", crate::checked!("machining.holders.save", save_cmd))
        .icon("library")
        .noundo()
        .contract(&SAVE)
        .output(output_schema_for::<HoldersResult>)
        .params(
            "path?; id? (letters, digits, ., -, _; made from the name when omitted); name; notes?; \
             hold: {kind?: chuck|collet|center|vise|other, end?: min|max, length (how far it takes hold, mm), diameter (a vise: its width, mm), depth? (a vise), \
             jaws? (a chuck, 2 to 12; one on C0 = work X+), jaw_width?, jaw_height?, body_length?} \u{2192} adds the holder or replaces the one with its id",
        ),
    CommandSpec::new("machining.holders.remove", "Remove Holder", crate::checked!("machining.holders.remove", remove_cmd))
        .icon("delete")
        .noundo()
        .contract(&REMOVE)
        .output(output_schema_for::<HoldersResult>)
        .params("path?; id"),
];

fn read(cmd: &str, path: &std::path::Path) -> Result<HolderLibrary> {
    let content: HolderLibrary = FILE.read(cmd, path)?;
    content.validate().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(content)
}

fn reply(path: &std::path::Path, library: &HolderLibrary) -> Result<Value> {
    Ok(json!({"path": path.display().to_string(), "holders": library.holders}))
}

fn list_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.holders.list";
    let path = FILE.resolve(cmd, p)?;
    reply(&path, &read(cmd, &path)?)
}

/// A key from a holder's name: its letters, digits, dots and underscores in lower case, `-` between.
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
    let cmd = "machining.holders.save";
    let params: HoldersSaveParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let path = FILE.resolve(cmd, p)?;
    let mut library = read(cmd, &path)?;
    let id = match params.id.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
        Some(id) => id.to_owned(),
        None => {
            let id = Some(slug(&params.name)).filter(|s| !s.is_empty()).unwrap_or_else(|| "holder".into());
            if library.holders.iter().any(|h| h.id == id) {
                return Err(bad(cmd, format!("the library already has a holder `{id}`; pass its `id` to replace it")));
            }
            id
        }
    };
    let hold: Workholding = serde_json::from_value(params.hold).map_err(|e| bad(cmd, format!("`hold` is not a holder: {e}")))?;
    library
        .upsert(HolderEntry { id, name: params.name.trim().to_owned(), notes: params.notes.unwrap_or_default().trim().to_owned(), hold })
        .map_err(|e| bad(cmd, e.to_string()))?;
    FILE.write(cmd, &path, &library)?;
    reply(&path, &library)
}

fn remove_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.holders.remove";
    let path = FILE.resolve(cmd, p)?;
    let id = str_(p, "id").map(str::trim).filter(|s| !s.is_empty()).ok_or_else(|| bad(cmd, "`id` is required"))?;
    let mut library = read(cmd, &path)?;
    if !library.remove(id) {
        return Err(bad(cmd, format!("no holder `{id}` in the library")));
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
    fn holders_are_kept_in_a_file_and_a_bad_one_is_refused() {
        let path = std::env::temp_dir().join(format!("sc-holders-{}.json", std::process::id()));
        let _ = std::fs::remove_file(&path);
        let at = path.to_string_lossy().into_owned();
        let mut s = Session::default();
        let count = |r: &Value| r["holders"].as_array().map_or(0, Vec::len);
        assert_eq!(count(&run(&mut s, "machining.holders.list", json!({"path": at}))), 0);
        assert!(!path.exists(), "listing writes nothing");
        let chuck = json!({"kind": "chuck", "end": "min", "length": 20, "diameter": 160, "jaws": 3, "jaw_width": 25, "jaw_height": 30});
        let saved = run(&mut s, "machining.holders.save", json!({"path": at, "name": "3-jaw 160", "hold": chuck}));
        assert_eq!(count(&saved), 1);
        assert_eq!(saved["holders"][0]["id"], "3-jaw-160");
        assert_eq!(saved["holders"][0]["hold"]["jaws"], 3);
        let vise = json!({"kind": "vise", "length": 12, "diameter": 150, "depth": 90});
        assert_eq!(count(&run(&mut s, "machining.holders.save", json!({"path": at, "name": "Vise 150", "hold": vise}))), 2);
        let again = run(&mut s, "machining.holders.list", json!({"path": at}));
        assert_eq!(again["holders"][1]["hold"]["depth"], 90.0);
        for bad in [
            json!({"name": "3-jaw 160", "hold": chuck}),
            json!({"name": "x", "hold": {"kind": "chuck", "length": 0, "diameter": 100}}),
            json!({"name": "x", "hold": {"kind": "chuck", "length": 5, "diameter": 100, "jaws": 40}}),
            json!({"name": "x", "hold": {"kind": "magic", "length": 5, "diameter": 100}}),
            json!({"name": " ", "hold": chuck}),
        ] {
            let mut p = bad.clone();
            p["path"] = json!(at);
            assert!(s.execute("machining.holders.save", &p).is_err(), "{bad}");
        }
        assert_eq!(count(&run(&mut s, "machining.holders.remove", json!({"path": at, "id": "vise-150"}))), 1);
        assert!(s.execute("machining.holders.remove", &json!({"path": at, "id": "vise-150"})).is_err());
        let _ = std::fs::remove_file(&path);
    }
}
