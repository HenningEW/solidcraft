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
            None => crate::plugin::user_storage::settings_dir()
                .map(|dir| dir.join(self.file))
                .ok_or_else(|| bad(cmd, format!("there is no settings folder for the {}; pass `path`", self.what))),
        }
    }

    /// The file's content, or the starting one when there is no file yet. The caller validates it.
    pub fn read<T: DeserializeOwned + Default>(&self, cmd: &str, path: &Path) -> Result<T> {
        // A file bigger than any sensible library is refused before it is read.
        const MAX_BYTES: u64 = 8 * 1024 * 1024;
        let text = match std::fs::metadata(path) {
            Ok(meta) if meta.len() > MAX_BYTES => return Err(bad(cmd, format!("the {} file is too large", self.what))),
            Ok(_) => std::fs::read_to_string(path).map_err(|e| bad(cmd, format!("cannot read {}: {e}", path.display())))?,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(T::default()),
            Err(e) => return Err(bad(cmd, format!("cannot read {}: {e}", path.display()))),
        };
        serde_json::from_str(&text).map_err(|e| bad(cmd, format!("{} is not a {}: {e}", path.display(), self.what)))
    }

    /// Write the file beside its final name first and move it into place, so a crash or a full disk
    /// never leaves half a library (a file that Syncthing could then spread).
    pub fn write<T: Serialize>(&self, cmd: &str, path: &Path, content: &T) -> Result<()> {
        let text = serde_json::to_string_pretty(content).map_err(|e| bad(cmd, e.to_string()))?;
        if let Some(folder) = path.parent().filter(|f| !f.as_os_str().is_empty()) {
            std::fs::create_dir_all(folder).map_err(|e| bad(cmd, format!("cannot make {}: {e}", folder.display())))?;
        }
        let mut temporary = path.as_os_str().to_owned();
        temporary.push(".tmp");
        let temporary = PathBuf::from(temporary);
        std::fs::write(&temporary, text + "\n").map_err(|e| bad(cmd, format!("cannot write {}: {e}", temporary.display())))?;
        std::fs::rename(&temporary, path).map_err(|e| bad(cmd, format!("cannot write {}: {e}", path.display())))
    }
}

#[cfg(target_arch = "wasm32")]
impl Library {
    fn none<T>(&self, cmd: &str) -> Result<T> {
        Err(bad(cmd, format!("the {} is a file on this computer; the web version has none", self.what)))
    }

    pub fn resolve(&self, cmd: &str, _: &Value) -> Result<PathBuf> {
        self.none(cmd)
    }

    pub fn read<T: DeserializeOwned + Default>(&self, cmd: &str, _: &Path) -> Result<T> {
        self.none(cmd)
    }

    pub fn write<T: Serialize>(&self, cmd: &str, _: &Path, _: &T) -> Result<()> {
        self.none(cmd)
    }
}
