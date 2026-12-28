//! The G-code window of the Manufacture workspace, a tool window as an operation's is: the setup,
//! the post (the setup's machine's, and changeable) and the file, top to bottom, then OK makes the
//! code and writes it. The posts offered are the `.js` files of the posts folder
//! (`machining.posts.list`); the chosen one is read again on every run, so editing a post needs
//! no restart.

use serde_json::{Value, json};

use crate::SolveApp;
use crate::dialogs::tool_body::ToolBody;
use crate::dialogs::{Dialog, Kind};
use crate::tool_form::{Content, Field};

/// What the G-code window holds.
#[derive(Clone, Debug)]
pub struct Output {
    /// The design's setups, and the one the code is made for.
    setups: Vec<String>,
    setup: usize,
    /// The setup `post` was last chosen for: another setup starts with its own machine's post.
    post_for: usize,
    /// The post files as `machining.posts.list` gave them, and the chosen one.
    posts: Vec<Value>,
    post: usize,
    path: String,
    /// The path the window proposed last: while `path` is still it, it follows the setup and post.
    proposed: String,
    /// Why the posts folder could not be read.
    trouble: Option<String>,
}

/// Read the posts folder again; the folder's path, or why it cannot be read.
pub(crate) fn refresh_posts(app: &mut SolveApp) -> Result<String, String> {
    match app.run("machining.posts.list", json!({})) {
        Ok(reply) => {
            app.manufacture.posts = reply["posts"].as_array().into_iter().flatten().filter(|p| p["error"].is_null()).cloned().collect();
            Ok(reply["folder"].as_str().unwrap_or_default().to_owned())
        }
        Err(error) => {
            app.manufacture.posts.clear();
            Err(error)
        }
    }
}

/// The post a setup starts with: its own, else its machine's, else `linuxcnc`, when the folder has it.
fn starting_post(app: &SolveApp, setup: &str) -> String {
    let Some(setup) = app.session.doc.machining.setup(setup) else { return String::new() };
    let machine = setup.machine.as_deref().and_then(|id| app.manufacture.machines.iter().find(|m| m["id"].as_str() == Some(id)));
    let wanted = setup.post.clone().or_else(|| machine.and_then(|m| m["post"].as_str().filter(|p| !p.is_empty()).map(str::to_owned)));
    let have = |name: &str| app.manufacture.posts.iter().any(|p| p["name"].as_str() == Some(name));
    wanted
        .filter(|w| have(w))
        .or_else(|| have("linuxcnc").then(|| "linuxcnc".to_owned()))
        .or_else(|| app.manufacture.posts.first().and_then(|p| p["name"].as_str().map(str::to_owned)))
        .unwrap_or_default()
}

/// The ribbon button: open the window on the setup the Browser picked, else the first.
pub(crate) fn open(app: &mut SolveApp) {
    if app.dialog.is_some() || app.tool.is_some() {
        let text = tr!(app, "manufacture.finish_first_edit").to_owned();
        app.set_status(text, true);
        return;
    }
    let setups: Vec<String> = app.session.doc.machining.setups.iter().map(|s| s.name.clone()).collect();
    if setups.is_empty() {
        let text = tr!(app, "manufacture.setup_first").to_owned();
        app.set_status(text, true);
        return;
    }
    let setup = app.manufacture.picked.as_ref().and_then(|(picked, _)| setups.iter().position(|s| s == picked)).unwrap_or(0);
    // A machine list that cannot be read only leaves the machine's post out.
    let _ = crate::manufacture_machines::refresh(app);
    let trouble = refresh_posts(app).err();
    let mut output = Output {
        setups,
        setup,
        post_for: setup,
        posts: app.manufacture.posts.clone(),
        post: 0,
        path: String::new(),
        proposed: String::new(),
        trouble,
    };
    output.take_starting_post(app);
    output.propose_path(app);
    app.dialog = Some(Dialog::new(Kind::ManufacturePost(Box::new(output)), Vec::new()));
    app.view_windows.start_tool_panel(app.docs.current_tab());
}

/// Where code of `extension` goes by default: beside the design (or in the home folder for a design
/// never saved), named after the design and the setup.
#[cfg(not(target_arch = "wasm32"))]
fn default_path(app: &SolveApp, setup: &str, extension: &str) -> String {
    let design = app.session.path.as_ref().map(std::path::PathBuf::from);
    let Some(folder) = design
        .as_ref()
        .and_then(|p| p.parent().map(std::path::Path::to_path_buf))
        .or_else(|| std::env::var_os("HOME").or_else(|| std::env::var_os("USERPROFILE")).map(std::path::PathBuf::from))
    else {
        return String::new();
    };
    let stem = design.as_ref().and_then(|p| p.file_stem()).map_or_else(|| "solidcraft".to_owned(), |s| s.to_string_lossy().into_owned());
    let safe: String = setup.chars().map(|c| if c.is_alphanumeric() || c == '-' { c } else { '_' }).collect();
    folder.join(format!("{stem}_{safe}.{extension}")).display().to_string()
}

#[cfg(target_arch = "wasm32")]
fn default_path(_: &SolveApp, _: &str, _: &str) -> String {
    String::new()
}

#[cfg(not(target_arch = "wasm32"))]
fn write_file(path: &str, code: &str) -> Result<(), String> {
    std::fs::write(path, code).map_err(|e| format!("{path}: {e}"))
}

#[cfg(target_arch = "wasm32")]
fn write_file(_: &str, _: &str) -> Result<(), String> {
    Ok(())
}

impl Output {
    fn setup_name(&self) -> &str {
        self.setups.get(self.setup).map_or("", String::as_str)
    }

    fn post_text(&self, key: &str) -> Option<&str> {
        self.posts.get(self.post).and_then(|p| p[key].as_str()).filter(|text| !text.is_empty())
    }

    /// Choose the post the setup starts with.
    fn take_starting_post(&mut self, app: &SolveApp) {
        let name = starting_post(app, self.setup_name());
        self.post = self.posts.iter().position(|p| p["name"].as_str() == Some(name.as_str())).unwrap_or(0);
        self.post_for = self.setup;
    }

    /// Let the path follow the setup and the post's extension until the user types one.
    fn propose_path(&mut self, app: &SolveApp) {
        let next = default_path(app, self.setup_name(), self.post_text("extension").unwrap_or("nc"));
        if self.path == self.proposed {
            self.path.clone_from(&next);
        }
        self.proposed = next;
    }
}

/// The window's rows, top to bottom.
pub(crate) fn rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Output) -> bool {
    if c.post_for != c.setup {
        c.take_starting_post(app);
    }
    c.propose_path(app);
    let description = c.post_text("description").map(str::to_owned);
    let titles: Vec<String> = c
        .posts
        .iter()
        .map(|p| {
            let name = p["name"].as_str().unwrap_or_default();
            format!("{}  ({name}.js)", p["title"].as_str().unwrap_or(name))
        })
        .collect();
    let titles: Vec<&str> = titles.iter().map(String::as_str).collect();
    let setups: Vec<&str> = c.setups.iter().map(String::as_str).collect();
    let mut fields = vec![Field::choice("manufacture_post_setup", tr!(app, "manufacture.setup"), &mut c.setup, &setups)];
    if titles.is_empty() {
        fields.push(Field::content("manufacture_no_posts", Content::Error(c.trouble.as_deref().unwrap_or(tr!(app, "manufacture.no_posts")))));
    } else {
        fields.push(Field::choice("manufacture_post", tr!(app, "manufacture.post_label"), &mut c.post, &titles));
    }
    if let Some(description) = &description {
        fields.push(Field::hint("manufacture_post_description", description));
    }
    fields.push(Field::text("manufacture_post_file", tr!(app, "manufacture.output_file"), &mut c.path, ""));
    host.show(fields)
}

/// OK: make the code with the chosen post and write it to the path. An error keeps the window open.
pub(crate) fn run(app: &mut SolveApp, c: &Output) -> Result<(), String> {
    let Some(post) = c.post_text("name") else { return Err(tr!(app, "manufacture.no_post_chosen").to_owned()) };
    let path = c.path.trim();
    if path.is_empty() {
        return Err(tr!(app, "manufacture.no_output_file").to_owned());
    }
    let reply = app.run("machining.post", json!({"setup": c.setup_name(), "post": post}))?;
    write_file(path, reply["code"].as_str().unwrap_or_default())?;
    let text = format!("{}: {path}", tr!(app, "manufacture.posted"));
    app.set_localized_status(text, false);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario::Harness;

    /// The ribbon button opens a tool window; OK writes the checked code to the file, and the
    /// proposed file follows the setup and the post until a path is typed.
    #[test]
    fn manufacture_post_window_writes_the_code_of_the_chosen_setup() {
        let mut h = Harness::new();
        crate::manufacture::enter(&mut h.app, true).unwrap();
        open(&mut h.app);
        assert!(h.app.dialog.is_none(), "no setup, no window");
        h.app.run("machining.tool.define", json!({"number": 1, "diameter": 6, "flute_length": 20})).unwrap();
        for name in ["Top", "Back"] {
            h.app.run("machining.setup", json!({"name": name, "stock": {"min": [0, 0, -10], "max": [40, 30, 0]}})).unwrap();
        }
        h.app
            .run("machining.op.contour", json!({"setup": "Back", "name": "Outside", "tool": 1, "outer": [[5,5],[30,5],[30,20],[5,20]], "bottom": -2}))
            .unwrap();
        h.app.manufacture.picked = Some(("Back".into(), None));
        open(&mut h.app);
        let Some(Dialog { kind: Kind::ManufacturePost(mut c), .. }) = h.app.dialog.take() else { panic!("not the G-code window") };
        assert_eq!(c.setup_name(), "Back", "the picked setup");
        assert!(c.path.contains("Back"), "{}", c.path);
        c.setup = 0;
        c.propose_path(&h.app);
        assert!(c.path.contains("Top"), "{}", c.path);
        c.setup = 1;
        c.path = String::new();
        assert!(run(&mut h.app, &c).is_err(), "a file is needed");
        let file = std::env::temp_dir().join(format!("sc-post-window-{}.nc", std::process::id()));
        c.path = file.display().to_string();
        c.propose_path(&h.app);
        assert_eq!(c.path, file.display().to_string(), "a typed path stays");
        run(&mut h.app, &c).unwrap();
        let code = std::fs::read_to_string(&file).unwrap();
        let _ = std::fs::remove_file(&file);
        assert!(code.contains("G54") && code.contains("M30"), "{code}");
    }
}
