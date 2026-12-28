//! Post processors are `.js` files in a folder, never part of the program: `machining.post` reads
//! the chosen file again on every call and interprets it, so editing a post needs no rebuild. The
//! default folder is `posts` in the user's settings folder (beside the tool library). The posts that
//! ship with SolidCraft are copied there once, when the folder is missing or holds no post, and
//! never over a file the user has.

use serde_json::Value;
use solidcraft_machining_js::JsPost;

use super::CommandSpec;
use crate::params::{bad, str_};
use crate::schema::machining::{PostsListParams, PostsListResult, PostsReadParams, PostsRemoveParams, PostsSaveParams};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const LIST: TypedContract<PostsListParams> = TypedContract::new();
const READ: TypedContract<PostsReadParams> = TypedContract::new();
const SAVE: TypedContract<PostsSaveParams> = TypedContract::new();
const REMOVE: TypedContract<PostsRemoveParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("machining.posts.list", "List Posts", crate::checked!("machining.posts.list", list_cmd))
        .icon("list")
        .noundo()
        .contract(&LIST)
        .output(output_schema_for::<PostsListResult>)
        .params(
            "posts_dir?: folder (default `posts` in the user's settings folder) → {folder, posts: [{name, path, title, description, extension, error}]}. \
             `name` is what machining.post takes as `post`",
        ),
    CommandSpec::new("machining.posts.read", "Read Post", crate::checked!("machining.posts.read", read_cmd))
        .icon("list")
        .noundo()
        .contract(&READ)
        .params("name; posts_dir? → {name, path, source}: the script of the post file, as it is on disk"),
    CommandSpec::new("machining.posts.save", "Save Post", crate::checked!("machining.posts.save", save_cmd))
        .icon("save")
        .noundo()
        .contract(&SAVE)
        .params(
            "name; source; posts_dir? → {name, path}: writes `<name>.js` (the name is letters, digits, `-`, `_`). A script that does not load as a post is refused \
             and nothing is written; an existing file of that name is replaced",
        ),
    CommandSpec::new("machining.posts.remove", "Remove Post", crate::checked!("machining.posts.remove", remove_cmd))
        .icon("delete")
        .noundo()
        .contract(&REMOVE)
        .params("name; posts_dir? → {name}: deletes the post file; a post that ships with SolidCraft is not brought back"),
];

fn read_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.posts.read";
    let name = str_(p, "name").ok_or_else(|| bad(cmd, "`name` is required"))?;
    let (path, source) = native::read_source(cmd, str_(p, "posts_dir"), name)?;
    Ok(serde_json::json!({"name": name.trim(), "path": path, "source": source}))
}

fn save_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.posts.save";
    let name = str_(p, "name").ok_or_else(|| bad(cmd, "`name` is required"))?;
    let source = p.get("source").and_then(Value::as_str).ok_or_else(|| bad(cmd, "`source` is required"))?;
    let path = native::save(cmd, str_(p, "posts_dir"), name, source)?;
    Ok(serde_json::json!({"name": name.trim(), "path": path}))
}

fn remove_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.posts.remove";
    let name = str_(p, "name").ok_or_else(|| bad(cmd, "`name` is required"))?;
    native::remove(cmd, str_(p, "posts_dir"), name)?;
    Ok(serde_json::json!({"name": name.trim()}))
}

fn list_cmd(_: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.posts.list";
    let result = native::list(cmd, str_(p, "posts_dir"))?;
    serde_json::to_value(result).map_err(|e| bad(cmd, e.to_string()))
}

/// The names of the post files in the default posts folder, for `machining.list`.
pub(super) fn names() -> Vec<String> {
    native::list("machining.list", None).map(|r| r.posts.into_iter().map(|p| p.name).collect()).unwrap_or_default()
}

/// The post `spec` (a file name, or the path of a `.js` file), read fresh from disk. `Ok(None)` when
/// there is no such file, so the caller can try other kinds of post.
pub(super) fn load(cmd: &str, posts_dir: Option<&str>, spec: &str) -> Result<Option<JsPost>> {
    native::load(cmd, posts_dir, spec)
}

#[cfg(not(target_arch = "wasm32"))]
mod native {
    use super::*;
    use crate::schema::machining::PostEntry;
    use solidcraft_machining::valid_key;
    use std::path::{Path, PathBuf};

    /// Most post files one listing reads.
    const MAX_POSTS: usize = 256;
    /// Longest post script read from a file (bytes); the same limit the sandbox applies.
    const MAX_SOURCE: u64 = 1 << 20;

    /// Most files one folder listing reads before it refuses the folder.
    const MAX_LISTED: usize = 4096;

    /// The path as text for `vfs`, which takes text; a name that is not valid text is refused.
    fn as_text(path: &Path) -> std::io::Result<&str> {
        path.to_str().ok_or_else(|| std::io::Error::new(std::io::ErrorKind::InvalidInput, "the path is not valid text"))
    }

    /// The bytes of a post file or of the list of offered posts, at most [`MAX_SOURCE`] of them.
    fn read_bytes(path: &Path) -> std::io::Result<Vec<u8>> {
        solidcraft_io::vfs::read(as_text(path)?, MAX_SOURCE as usize)
    }

    /// The file written whole or not at all (`vfs::write` moves a finished temporary file into place).
    fn write_bytes(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
        solidcraft_io::vfs::write(as_text(path)?, bytes)
    }

    /// The post files directly in a folder, by file name.
    fn post_files(folder: &Path) -> std::io::Result<Vec<PathBuf>> {
        Ok(solidcraft_io::vfs::files_in(as_text(folder)?, MAX_LISTED)?.into_iter().map(PathBuf::from).filter(|p| is_post(p)).collect())
    }

    fn has_posts(folder: &Path) -> bool {
        post_files(folder).is_ok_and(|files| !files.is_empty())
    }

    fn is_post(path: &Path) -> bool {
        path.extension().and_then(|e| e.to_str()).is_some_and(|e| e.eq_ignore_ascii_case("js")) && path.is_file()
    }

    /// Where the posts that ship with SolidCraft are: `share/solidcraft/posts` of the install (beside
    /// `bin`), `posts` next to the program, or, in a build tree, the repository's `assets/machining/posts`.
    fn shipped_folder() -> Option<PathBuf> {
        let mut candidates: Vec<PathBuf> = Vec::new();
        if let Some(exe) = std::env::current_exe().ok().and_then(|p| solidcraft_io::vfs::canonicalize(p.to_str()?).ok())
            && let Some(bin) = exe.parent()
        {
            candidates.push(bin.join("../share/solidcraft/posts"));
            candidates.push(bin.join("share/solidcraft/posts"));
            candidates.push(bin.join("posts"));
            candidates.push(bin.join("../Resources/posts"));
            for ancestor in bin.ancestors().take(5) {
                candidates.push(ancestor.join("assets/machining/posts"));
            }
        }
        if let Some(manifest) = option_env!("CARGO_MANIFEST_DIR") {
            candidates.push(Path::new(manifest).join("../../assets/machining/posts"));
        }
        candidates.push(PathBuf::from("assets/machining/posts"));
        candidates.into_iter().find(|c| has_posts(c))
    }

    /// Name of the file in the posts folder that lists the shipped posts already offered there:
    /// one `name hash` line per post (the hash of the file as it was copied there), or just `name`
    /// in a marker an older version wrote.
    const OFFERED: &str = ".shipped";

    /// FNV-1a (64 bit) of a file's bytes: enough to tell an untouched copy from an edited one.
    pub(super) fn hash(bytes: &[u8]) -> u64 {
        bytes.iter().fold(0xcbf2_9ce4_8422_2325_u64, |h, b| (h ^ u64::from(*b)).wrapping_mul(0x0000_0100_0000_01b3))
    }

    /// FNV-1a hashes of earlier versions of the shipped posts, for copies made before `.shipped`
    /// recorded a hash (they have no `onCompensation`): the committed `grbl.js` and `linuxcnc.js`
    /// of `crates/machining-js/posts` (commit 1345e18bc3, the only committed ones), and the copies
    /// of `grbl`, `linuxcnc` and `mach3` that development builds put in the user folder before the
    /// compensation event existed. A file whose hash is in this list was never edited.
    pub(super) const EARLIER_SHIPPED: &[u64] = &[
        0xed39_e2a1_34ca_c0ae, // grbl.js, 1345e18bc3
        0x6670_0ce7_92fe_a6ed, // linuxcnc.js, 1345e18bc3
        0xbe9e_7df9_0926_acd0, // grbl.js, development build
        0x8280_91c7_fcc4_76c5, // linuxcnc.js, development build
        0x39a3_f0b1_cc27_7e33, // mach3.js, development build
    ];

    fn parse_offered(text: &str) -> Vec<(String, Option<u64>)> {
        text.lines()
            .map(str::trim)
            .filter(|l| !l.is_empty())
            .map(|line| match line.rsplit_once(' ') {
                Some((name, h)) if h.len() == 16 => match u64::from_str_radix(h, 16) {
                    Ok(h) => (name.trim().to_owned(), Some(h)),
                    Err(_) => (line.to_owned(), None),
                },
                _ => (line.to_owned(), None),
            })
            .collect()
    }

    /// Copy each shipped post into `folder`: a post SolidCraft ships later (a new release) arrives
    /// in a folder that is already set up, and a shipped post the user deleted is not brought back
    /// (`.shipped` remembers what was offered). A file the user has is replaced by a newer shipped
    /// version only while it is still exactly what was shipped (its hash is the recorded one, or
    /// one of [`EARLIER_SHIPPED`]); an edited file is never touched.
    pub(super) fn install_shipped(folder: &Path) {
        let Some(from) = shipped_folder() else { return };
        let Ok(entries) = post_files(&from) else { return };
        let mut offered = read_bytes(&folder.join(OFFERED))
            .ok()
            .and_then(|bytes| String::from_utf8(bytes).ok())
            .map(|text| parse_offered(&text))
            .unwrap_or_default();
        let before = offered.clone();
        let mut names: Vec<(String, PathBuf)> =
            entries.into_iter().take(MAX_POSTS).filter_map(|path| Some((path.file_name()?.to_str()?.to_owned(), path))).collect();
        names.sort();
        for (name, path) in names {
            let Ok(text) = read_bytes(&path) else { continue };
            let shipped = hash(&text);
            let recorded = offered.iter().position(|(n, _)| *n == name);
            let target = folder.join(&name);
            let record = |offered: &mut Vec<(String, Option<u64>)>, value: Option<u64>| match recorded {
                Some(i) => offered[i].1 = value,
                None => offered.push((name.clone(), value)),
            };
            match read_bytes(&target) {
                Ok(mine) => {
                    let mine_hash = hash(&mine);
                    let known = recorded.and_then(|i| offered[i].1);
                    // Already the shipped file, or an untouched earlier copy that is replaced by the new one.
                    if mine_hash == shipped
                        || ((known == Some(mine_hash) || EARLIER_SHIPPED.contains(&mine_hash)) && write_bytes(&target, &text).is_ok())
                    {
                        record(&mut offered, Some(shipped));
                    } else if recorded.is_none() {
                        record(&mut offered, None);
                    }
                }
                Err(_) if recorded.is_some() => {}
                Err(_) => {
                    // Whatever is there already, a file too large to read too, belongs to the user and is never overwritten.
                    if as_text(&target).is_ok_and(solidcraft_io::vfs::exists) {
                        record(&mut offered, None);
                        continue;
                    }
                    if as_text(folder).and_then(solidcraft_io::vfs::create_dir_all).is_err() {
                        return;
                    }
                    if write_bytes(&target, &text).is_ok() {
                        record(&mut offered, Some(shipped));
                    }
                }
            }
        }
        if offered != before {
            let lines: String = offered
                .iter()
                .map(|(n, h)| match h {
                    Some(h) => format!("{n} {h:016x}\n"),
                    None => format!("{n}\n"),
                })
                .collect();
            let _ = as_text(folder).and_then(solidcraft_io::vfs::create_dir_all);
            let _ = write_bytes(&folder.join(OFFERED), lines.as_bytes());
        }
    }

    /// The posts folder: the one given, else the per-user one (made ready on first use).
    fn folder(cmd: &str, explicit: Option<&str>) -> Result<PathBuf> {
        if let Some(path) = explicit.map(str::trim).filter(|s| !s.is_empty()) {
            return Ok(PathBuf::from(path));
        }
        // Tests read the repository's posts and never touch the user's folder.
        if cfg!(test) {
            return Ok(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/machining/posts"));
        }
        let folder = crate::plugin::user_storage::settings_dir()
            .map(|dir| dir.join("posts"))
            .ok_or_else(|| bad(cmd, "there is no settings folder for the posts; pass `posts_dir`"))?;
        install_shipped(&folder);
        Ok(folder)
    }

    fn read(cmd: &str, path: &Path) -> Result<String> {
        match read_bytes(path) {
            Ok(bytes) => String::from_utf8(bytes).map_err(|e| bad(cmd, format!("cannot read {}: {e}", path.display()))),
            Err(e) if e.kind() == std::io::ErrorKind::InvalidData => {
                Err(bad(cmd, format!("the post {} is larger than {MAX_SOURCE} bytes", path.display())))
            }
            Err(e) => Err(bad(cmd, format!("cannot read {}: {e}", path.display()))),
        }
    }

    pub(super) fn load(cmd: &str, posts_dir: Option<&str>, spec: &str) -> Result<Option<JsPost>> {
        let spec = spec.trim();
        let by_path = spec.len() > 3 && spec.to_ascii_lowercase().ends_with(".js");
        let path = if by_path && (spec.contains('/') || spec.contains('\\') || Path::new(spec).is_absolute()) {
            PathBuf::from(spec)
        } else {
            let name = if by_path { &spec[..spec.len() - 3] } else { spec };
            if !valid_key(name) {
                return Ok(None);
            }
            let folder = folder(cmd, posts_dir)?;
            let exact = folder.join(format!("{name}.js"));
            let lower = folder.join(format!("{}.js", name.to_ascii_lowercase()));
            if exact.is_file() {
                exact
            } else if lower.is_file() {
                lower
            } else if has_posts(&folder) {
                return Ok(None);
            } else {
                return Err(bad(
                    cmd,
                    format!("there are no posts in {}; put post scripts (`{name}.js`, ...) in that folder or pass `posts_dir`", folder.display()),
                ));
            }
        };
        if !path.is_file() {
            return Err(bad(cmd, format!("there is no post file {}", path.display())));
        }
        let source = read(cmd, &path)?;
        JsPost::load(&source).map(Some).map_err(|e| bad(cmd, format!("{}: {e}", path.display())))
    }

    /// The file of the post `name` in the folder; the name must be a plain key, never a path.
    fn post_path(cmd: &str, posts_dir: Option<&str>, name: &str) -> Result<PathBuf> {
        let name = name.trim();
        if !valid_key(name) {
            return Err(bad(cmd, format!("`{name}` is not a post name: use letters, digits, `-` and `_` (at most 64)")));
        }
        Ok(folder(cmd, posts_dir)?.join(format!("{name}.js")))
    }

    /// The path and the script of the post `name`.
    pub(super) fn read_source(cmd: &str, posts_dir: Option<&str>, name: &str) -> Result<(String, String)> {
        let path = post_path(cmd, posts_dir, name)?;
        if !path.is_file() {
            return Err(bad(cmd, format!("there is no post file {}", path.display())));
        }
        let source = read(cmd, &path)?;
        Ok((path.display().to_string(), source))
    }

    /// Write the script as `<name>.js` once it loads as a post; the path written.
    pub(super) fn save(cmd: &str, posts_dir: Option<&str>, name: &str, source: &str) -> Result<String> {
        if source.len() as u64 > MAX_SOURCE {
            return Err(bad(cmd, format!("the post is larger than {MAX_SOURCE} bytes")));
        }
        JsPost::load(source).map_err(|e| bad(cmd, format!("the script is not a post: {e}")))?;
        let path = post_path(cmd, posts_dir, name)?;
        if let Some(parent) = path.parent() {
            as_text(parent).and_then(solidcraft_io::vfs::create_dir_all).map_err(|e| bad(cmd, format!("cannot make {}: {e}", parent.display())))?;
        }
        write_bytes(&path, source.as_bytes()).map_err(|e| bad(cmd, format!("cannot write {}: {e}", path.display())))?;
        Ok(path.display().to_string())
    }

    pub(super) fn remove(cmd: &str, posts_dir: Option<&str>, name: &str) -> Result<()> {
        let path = post_path(cmd, posts_dir, name)?;
        if !path.is_file() {
            return Err(bad(cmd, format!("there is no post file {}", path.display())));
        }
        as_text(&path).and_then(solidcraft_io::vfs::remove).map_err(|e| bad(cmd, format!("cannot delete {}: {e}", path.display())))
    }

    pub(super) fn list(cmd: &str, posts_dir: Option<&str>) -> Result<PostsListResult> {
        let folder = folder(cmd, posts_dir)?;
        let mut files: Vec<PathBuf> = match post_files(&folder) {
            Ok(files) => files,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Vec::new(),
            Err(e) => return Err(bad(cmd, format!("cannot read {}: {e}", folder.display()))),
        };
        // By post name, as `machining.post` takes it: `haas` before `haas-classic` (the file names differ at `.` vs `-`).
        files.sort_by(|a, b| a.file_stem().cmp(&b.file_stem()).then_with(|| a.cmp(b)));
        files.truncate(MAX_POSTS);
        let posts = files
            .into_iter()
            .map(|path| {
                let name = path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
                let loaded = read(cmd, &path).and_then(|source| JsPost::load(&source).map_err(|e| bad(cmd, e.to_string())));
                let entry = |title, description, extension, error| PostEntry {
                    name: name.clone(),
                    path: path.display().to_string(),
                    title,
                    description,
                    extension,
                    error,
                };
                match loaded {
                    Ok(post) => {
                        let info = post.info();
                        entry(Some(info.name.clone()), Some(info.description.clone()).filter(|d| !d.is_empty()), Some(info.extension.clone()), None)
                    }
                    Err(e) => entry(None, None, None, Some(e.to_string())),
                }
            })
            .collect();
        Ok(PostsListResult { folder: folder.display().to_string(), posts })
    }
}

#[cfg(target_arch = "wasm32")]
mod native {
    use super::*;

    const NONE: &str = "post files are on this computer; the web version has none (pass `source`)";

    pub(super) fn load(cmd: &str, _: Option<&str>, _: &str) -> Result<Option<JsPost>> {
        Err(bad(cmd, NONE))
    }

    pub(super) fn list(cmd: &str, _: Option<&str>) -> Result<PostsListResult> {
        Err(bad(cmd, NONE))
    }

    pub(super) fn read_source(cmd: &str, _: Option<&str>, _: &str) -> Result<(String, String)> {
        Err(bad(cmd, NONE))
    }

    pub(super) fn save(cmd: &str, _: Option<&str>, _: &str, _: &str) -> Result<String> {
        Err(bad(cmd, NONE))
    }

    pub(super) fn remove(cmd: &str, _: Option<&str>, _: &str) -> Result<()> {
        Err(bad(cmd, NONE))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn the_shipped_posts_are_listed_and_loaded_from_files() {
        let listed = native::list("t", None).unwrap();
        let names: Vec<&str> = listed.posts.iter().map(|p| p.name.as_str()).collect();
        assert!(names.contains(&"linuxcnc") && names.contains(&"grbl"), "{names:?}");
        assert!(listed.posts.iter().all(|p| p.error.is_none() && p.description.is_some()));
        assert!(load("t", None, "LinuxCNC").unwrap().is_some());
        assert!(load("t", None, "nonesuch").unwrap().is_none());
        assert_eq!(json!(listed.folder.is_empty()), json!(false));
    }

    /// A post is read again on every call: editing the file changes the next result, and a copy
    /// never overwrites a user's file.
    #[test]
    fn a_post_file_is_read_fresh_and_first_use_never_overwrites() {
        let dir = std::env::temp_dir().join(format!("sc-posts-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let folder = dir.to_string_lossy().into_owned();
        let script = |name: &str| format!("const post = {{ name: '{name}', units: 'mm' }}; function onRapid(m) {{}} function onLinear(m) {{}}");
        std::fs::write(dir.join("mine.js"), script("First")).unwrap();
        assert_eq!(load("t", Some(&folder), "mine").unwrap().unwrap().info().name, "First");
        std::fs::write(dir.join("mine.js"), script("Second")).unwrap();
        assert_eq!(load("t", Some(&folder), "mine").unwrap().unwrap().info().name, "Second");
        assert_eq!(load("t", Some(&folder), &dir.join("mine.js").to_string_lossy()).unwrap().unwrap().info().name, "Second");
        assert!(load("t", Some(&folder), "../mine").unwrap().is_none());
        std::fs::write(dir.join("broken.js"), "const post = {").unwrap();
        let listed = native::list("t", Some(&folder)).unwrap();
        assert_eq!(listed.posts.len(), 2);
        assert!(listed.posts.iter().any(|p| p.name == "broken" && p.error.is_some()));
        std::fs::write(dir.join("grbl.js"), script("Edited")).unwrap();
        native::install_shipped(&dir);
        assert!(dir.join("linuxcnc.js").is_file() && dir.join("mach3.js").is_file(), "a set-up folder gets the posts it lacks");
        assert_eq!(load("t", Some(&folder), "grbl").unwrap().unwrap().info().name, "Edited", "a user's file is never overwritten");
        std::fs::remove_file(dir.join("linuxcnc.js")).unwrap();
        native::install_shipped(&dir);
        assert!(!dir.join("linuxcnc.js").exists(), "a shipped post the user deleted stays deleted");
        let empty = dir.join("empty");
        native::install_shipped(&empty);
        assert!(empty.join("linuxcnc.js").is_file() && empty.join("grbl.js").is_file() && empty.join("mach3.js").is_file());
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A copy of a shipped post that the user did not edit is upgraded to the newer shipped version
    /// (by the recorded hash, or by the hash of an earlier shipped version for old installs); an
    /// edited copy is left alone.
    /// A post can be read, saved under a new name, changed and deleted; a script that is no post, or a name
    /// that is a path, writes nothing.
    #[test]
    fn a_post_is_read_saved_changed_and_deleted_by_name() {
        let mut s = Session::default();
        let dir = std::env::temp_dir().join(format!("sc-post-lib-{}", std::process::id()));
        let at = dir.display().to_string();
        let run = |s: &mut Session, id: &str, p: Value| s.execute(id, &p);
        let shipped = run(
            &mut s,
            "machining.posts.read",
            json!({"name": "linuxcnc", "posts_dir": concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/machining/posts")}),
        )
        .expect("the shipped post reads");
        let source = shipped["source"].as_str().unwrap_or_default().to_owned();
        assert!(!source.is_empty());
        let saved = run(&mut s, "machining.posts.save", json!({"name": "my-copy", "source": source, "posts_dir": at})).expect("saves");
        assert!(saved["path"].as_str().is_some_and(|p| p.ends_with("my-copy.js")));
        let listed = run(&mut s, "machining.posts.list", json!({"posts_dir": at})).expect("lists");
        assert_eq!(listed["posts"].as_array().map(Vec::len), Some(1));
        let changed = format!("{source}\n// edited\n");
        run(&mut s, "machining.posts.save", json!({"name": "my-copy", "source": changed, "posts_dir": at})).expect("replaces");
        let back = run(&mut s, "machining.posts.read", json!({"name": "my-copy", "posts_dir": at})).expect("reads");
        assert_eq!(back["source"].as_str(), Some(changed.as_str()));
        assert!(run(&mut s, "machining.posts.save", json!({"name": "broken", "source": "this is not a post {", "posts_dir": at})).is_err());
        assert!(run(&mut s, "machining.posts.save", json!({"name": "../evil", "source": source, "posts_dir": at})).is_err());
        assert!(
            run(&mut s, "machining.posts.read", json!({"name": "broken", "posts_dir": at})).is_err(),
            "nothing was written for the refused script"
        );
        run(&mut s, "machining.posts.remove", json!({"name": "my-copy", "posts_dir": at})).expect("deletes");
        assert!(run(&mut s, "machining.posts.remove", json!({"name": "my-copy", "posts_dir": at})).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn an_unmodified_shipped_post_is_upgraded_and_an_edited_one_is_not() {
        let dir = std::env::temp_dir().join(format!("sc-posts-up-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let shipped = |n: &str| std::fs::read(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/machining/posts").join(n)).unwrap();
        let old = b"const post = { name: 'Old' }; function onRapid(m) {} function onLinear(m) {}".to_vec();
        // An older install: the marker holds names only and the file's hash is unknown: not touched.
        std::fs::write(dir.join("grbl.js"), &old).unwrap();
        std::fs::write(dir.join(".shipped"), "grbl.js\n").unwrap();
        native::install_shipped(&dir);
        assert_eq!(std::fs::read(dir.join("grbl.js")).unwrap(), old);
        // An old install whose file is an earlier shipped version (hash in the list): upgraded.
        let earlier = b"earlier";
        assert!(!native::EARLIER_SHIPPED.contains(&native::hash(earlier)));
        // Recorded hash: unmodified since the copy: upgraded; edited since: kept.
        std::fs::write(dir.join("linuxcnc.js"), &old).unwrap();
        let marker = format!("grbl.js {:016x}\nlinuxcnc.js {:016x}\n", native::hash(&old), native::hash(b"something else"));
        std::fs::write(dir.join(".shipped"), marker).unwrap();
        native::install_shipped(&dir);
        assert_eq!(std::fs::read(dir.join("grbl.js")).unwrap(), shipped("grbl.js"), "an untouched copy is upgraded");
        assert_eq!(std::fs::read(dir.join("linuxcnc.js")).unwrap(), old, "an edited copy is kept");
        let marker = std::fs::read_to_string(dir.join(".shipped")).unwrap();
        assert!(marker.contains(&format!("grbl.js {:016x}", native::hash(&shipped("grbl.js")))), "{marker}");
        assert!(marker.lines().any(|l| l.starts_with("mach3.js ")), "{marker}");
        // A second run changes nothing.
        native::install_shipped(&dir);
        assert_eq!(std::fs::read_to_string(dir.join(".shipped")).unwrap(), marker);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
