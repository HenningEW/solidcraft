//! The files of the Manufacture workspace's libraries (tools, machines, materials): one JSON file
//! each in the user's settings folder, or wherever a command's `path` says.

use std::path::{Path, PathBuf};

use serde::Serialize;
use serde::de::DeserializeOwned;
use serde_json::Value;

use crate::Result;
use crate::params::{bad, str_};

/// One library: its file's name in the settings folder, and what messages call it.
pub(super) struct Library {
    pub file: &'static str,
    pub what: &'static str,
}

#[cfg(not(target_arch = "wasm32"))]
impl Library {
    /// The file the command works on: the `path` given, else the per-user one.
    pub fn resolve(&self, cmd: &str, p: &Value) -> Result<PathBuf> {
        match str_(p, "path").map(str::trim).filter(|s| !s.is_empty()) {
            Some(path) => {
                let path = PathBuf::from(path);
                if path.extension().and_then(|e| e.to_str()).is_none_or(|e| !e.eq_ignore_ascii_case("json")) {
                    return Err(bad(cmd, "`path` must be a .json file"));
                }
                Ok(path)
            }
            None => {
                let dir = crate::plugin::user_storage::settings_dir()
                    .ok_or_else(|| bad(cmd, format!("there is no settings folder for the {}; pass `path`", self.what)))?;
                refuse_users_folder(cmd, &dir)?;
                Ok(dir.join(self.file))
            }
        }
    }

    /// A folder of the per-user settings (`machines`): where a library that keeps one file per entry has them.
    pub fn directory(&self, cmd: &str, name: &str) -> Result<PathBuf> {
        let dir = crate::plugin::user_storage::settings_dir()
            .ok_or_else(|| bad(cmd, format!("there is no settings folder for the {}; pass `path`", self.what)))?;
        refuse_users_folder(cmd, &dir)?;
        Ok(dir.join(name))
    }

    /// The file's content, or the starting one when there is no file yet. The caller validates it.
    pub fn read<T: DeserializeOwned + Default>(&self, cmd: &str, path: &Path) -> Result<T> {
        // A file bigger than any sensible library is refused before it is read.
        const MAX_BYTES: u64 = 8 * 1024 * 1024;
        let name = path.to_str().ok_or_else(|| bad(cmd, format!("the path {} is not valid text", path.display())))?;
        let text = match solidcraft_io::vfs::read(name, MAX_BYTES as usize) {
            Ok(bytes) => String::from_utf8(bytes).map_err(|e| bad(cmd, format!("cannot read {}: {e}", path.display())))?,
            Err(e) if e.kind() == std::io::ErrorKind::InvalidData => return Err(bad(cmd, format!("the {} file is too large", self.what))),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(T::default()),
            Err(e) => return Err(bad(cmd, format!("cannot read {}: {e}", path.display()))),
        };
        serde_json::from_str(&text).map_err(|e| bad(cmd, format!("{} is not a {}: {e}", path.display(), self.what)))
    }

    /// Write the file beside its final name first and move it into place, so a crash or a full disk
    /// never leaves half a library (a file that Syncthing could then spread).
    pub fn write<T: Serialize>(&self, cmd: &str, path: &Path, content: &T) -> Result<()> {
        let text = serde_json::to_string_pretty(content).map_err(|e| bad(cmd, e.to_string()))?;
        let name = path.to_str().ok_or_else(|| bad(cmd, format!("the path {} is not valid text", path.display())))?;
        if let Some(folder) = path.parent().filter(|f| !f.as_os_str().is_empty()) {
            let folder_name = folder.to_str().ok_or_else(|| bad(cmd, format!("the path {} is not valid text", folder.display())))?;
            solidcraft_io::vfs::create_dir_all(folder_name).map_err(|e| bad(cmd, format!("cannot make {}: {e}", folder.display())))?;
        }
        // `vfs::write` puts the bytes in a temporary file of its own beside the file and moves it into place in one rename,
        // so a crash or a full disk never leaves half a library (a file that Syncthing could then spread), and writers of
        // one library at the same moment (tests in parallel, two windows) never share a temporary file.
        solidcraft_io::vfs::write(name, (text + "\n").as_bytes()).map_err(|e| bad(cmd, format!("cannot write {}: {e}", path.display())))
    }
}

/// A test of the engine never works on the user's own libraries: without a `path` it gets its own folder (see
/// `user_storage`), and one that would land in the real one is refused.
#[cfg(all(test, not(target_arch = "wasm32")))]
fn refuse_users_folder(cmd: &str, dir: &Path) -> Result<()> {
    match crate::plugin::user_storage::real_settings_dir() {
        Some(real) if dir.starts_with(&real) => Err(bad(cmd, "a test must not work on the user's libraries: pass `path`")),
        _ => Ok(()),
    }
}

#[cfg(all(not(test), not(target_arch = "wasm32")))]
fn refuse_users_folder(_: &str, _: &Path) -> Result<()> {
    Ok(())
}

#[cfg(target_arch = "wasm32")]
impl Library {
    fn none<T>(&self, cmd: &str) -> Result<T> {
        Err(bad(cmd, format!("the {} is a file on this computer; the web version has none", self.what)))
    }

    pub fn resolve(&self, cmd: &str, _: &Value) -> Result<PathBuf> {
        self.none(cmd)
    }

    pub fn directory(&self, cmd: &str, _: &str) -> Result<PathBuf> {
        self.none(cmd)
    }

    pub fn read<T: DeserializeOwned + Default>(&self, cmd: &str, _: &Path) -> Result<T> {
        self.none(cmd)
    }

    pub fn write<T: Serialize>(&self, cmd: &str, _: &Path, _: &T) -> Result<()> {
        self.none(cmd)
    }
}

#[cfg(all(test, not(target_arch = "wasm32")))]
mod tests {
    use super::*;
    use serde_json::json;

    const LIBRARY: Library = Library { file: "guard-test.json", what: "test list" };

    /// Without a `path` a test works in its own folder, never in the user's: a path in the real folder is refused, and a
    /// machine saved without `path` is not in the user's machine list afterwards.
    #[test]
    fn a_command_without_a_path_never_touches_the_users_folder() {
        let real = crate::plugin::user_storage::real_settings_dir().expect("a user folder on this computer");
        let own = LIBRARY.resolve("test", &json!({})).expect("the test's own folder");
        assert!(!own.starts_with(&real), "{} is in {}", own.display(), real.display());
        assert!(refuse_users_folder("test", &real.join("machining-machines.json")).is_err(), "the user's folder is refused");
        assert!(refuse_users_folder("test", &own).is_ok());
        let mut s = crate::Session::default();
        s.execute("machining.machines.save", &json!({"id": "guard-test-machine", "name": "Guard test machine"}))
            .expect("saved in the test's own folder");
        let users = std::fs::read_to_string(real.join("machining-machines.json")).unwrap_or_default();
        assert!(!users.contains("guard-test-machine"), "the user's machine list was written");
        assert!(!real.join("machines").join("guard-test-machine.json").exists(), "a machine file was written in the user's folder");
    }

    /// Writers of one file at the same moment each have a temporary file of their own: none fails because another moved it.
    #[test]
    fn parallel_writers_of_one_library_do_not_share_a_temporary_file() {
        let path = solidcraft_io::vfs::temp_dir().join(format!("solidcraft-write-test-{}.json", std::process::id()));
        std::thread::scope(|scope| {
            for writer in 0..8u32 {
                let path = &path;
                scope.spawn(move || {
                    for round in 0..40u32 {
                        LIBRARY.write("test", path, &[writer, round]).unwrap_or_else(|e| panic!("writer {writer} round {round}: {e}"));
                    }
                });
            }
        });
        let back: Vec<u32> = LIBRARY.read("test", &path).expect("a whole file");
        assert_eq!(back.len(), 2);
        let _ = std::fs::remove_file(&path);
        let leftovers = std::fs::read_dir(path.parent().unwrap())
            .unwrap()
            .flatten()
            .filter(|e| e.file_name().to_string_lossy().starts_with(&format!("solidcraft-write-test-{}.json.", std::process::id())))
            .count();
        assert_eq!(leftovers, 0, "no temporary file is left");
    }
}
