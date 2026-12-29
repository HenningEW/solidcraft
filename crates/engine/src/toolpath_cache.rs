//! The toolpaths a design saves with it. The Manufacture view plans each setup's toolpaths
//! (`machining.toolpaths`) and keeps what it shows of every operation here, with fingerprints of
//! what the path was planned from: the model, the operation (with its setup, its tool and the
//! operations before it, which roughing looks at) and the build. Saving writes them beside the
//! design (`cache/toolpaths.*`, [`solidcraft_io::ToolpathEntry`]); opening reads them back. A
//! saved path whose fingerprints still stand is shown as it is, never planned again. One that no
//! longer stands is not planned on its own either: it is reported ([`Session::stale_toolpaths`])
//! and the person decides ([`Session::release_toolpaths`]).
use std::collections::BTreeMap;
use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};
use std::sync::Arc;

use serde_json::{Value, json};
use solidcraft_io::ToolpathEntry;

use crate::Session;

/// The saved toolpaths of a session and the setups kept as they were opened.
#[derive(Clone, Default)]
pub struct ToolpathStore {
    entries: Arc<Vec<ToolpathEntry>>,
    /// Setups opened with paths that no longer stand: not planned again until released. The value
    /// is what the setup's inputs hashed to when it was opened; once it differs (the design was
    /// edited) the hold ends and the setup is planned as it always was.
    held: Arc<BTreeMap<String, u64>>,
    /// How many times the planner was asked for a setup's paths (counts what a cache did not serve).
    planned: usize,
}

impl ToolpathStore {
    fn find(&self, setup: &str, op: &str) -> Option<&ToolpathEntry> {
        self.entries.iter().find(|e| e.setup == setup && e.op == op)
    }

    fn put(&mut self, entry: ToolpathEntry) {
        let entries = Arc::make_mut(&mut self.entries);
        match entries.iter_mut().find(|e| e.setup == entry.setup && e.op == entry.op) {
            Some(old) => *old = entry,
            None => entries.push(entry),
        }
    }

    /// How many times planned paths were stored since the session began (saved paths served do not count).
    pub fn planned(&self) -> usize {
        self.planned
    }
}

/// Why a saved path is not current.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Standing {
    /// Saved, and made from what the design is now.
    Current,
    /// Never planned (or not saved).
    NotPlanned,
    /// The model changed since the path was planned.
    ModelChanged,
    /// Another build planned it.
    BuildChanged,
    /// The operation, its setup, its tool or an operation before it changed.
    InputsChanged,
}

/// An operation whose saved path no longer stands.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StaleToolpath {
    pub setup: String,
    pub op: String,
    pub reason: Standing,
}

fn build_id() -> String {
    format!("{}/{}", solidcraft_io::source_commit_set().unwrap_or("unset"), env!("CARGO_PKG_VERSION"))
}

fn hash_of(parts: &[&str]) -> u64 {
    let mut h = DefaultHasher::new();
    for part in parts {
        part.hash(&mut h);
    }
    h.finish()
}

/// (model, inputs) of one operation.
type Print = (u64, u64);

impl Session {
    /// The fingerprint of the model as the planner sees it: every feature's fingerprint (each
    /// holds the features before it), the parameters and the unit.
    fn toolpath_model_print(&self) -> u64 {
        let mut h = DefaultHasher::new();
        for result in &self.model.results {
            result.fingerprint().hash(&mut h);
        }
        serde_json::to_string(&self.doc.params).unwrap_or_default().hash(&mut h);
        self.doc.units.hash(&mut h);
        h.finish()
    }

    /// Each operation of `setup` with its fingerprints, in program order.
    fn toolpath_prints(&self, setup: &str) -> Option<Vec<(String, Print)>> {
        let setup = self.doc.machining.setup(setup)?;
        let model = self.toolpath_model_print();
        let mut out = Vec::with_capacity(setup.operations.len());
        for (i, op) in setup.operations.iter().enumerate() {
            let mut upto = setup.clone();
            upto.operations.truncate(i + 1);
            let mut tools = String::new();
            for earlier in &upto.operations {
                if let Some(tool) = self.doc.machining.tool(earlier.tool()) {
                    tools.push_str(&serde_json::to_string(tool).unwrap_or_default());
                }
            }
            let text = serde_json::to_string(&upto).unwrap_or_default();
            out.push((op.name().to_owned(), (model, hash_of(&[text.as_str(), tools.as_str()]))));
        }
        Some(out)
    }

    /// The setup's inputs hashed together (what a hold is kept against).
    fn toolpath_setup_print(&self, setup: &str) -> u64 {
        let mut h = DefaultHasher::new();
        for (name, (model, inputs)) in self.toolpath_prints(setup).unwrap_or_default() {
            (name, model, inputs).hash(&mut h);
        }
        h.finish()
    }

    /// Whether the saved path of `op` in `setup` stands.
    fn toolpath_standing(&self, setup: &str, op: &str, print: Print) -> Standing {
        let Some(entry) = self.toolpaths.find(setup, op) else { return Standing::NotPlanned };
        if entry.model != print.0 {
            Standing::ModelChanged
        } else if entry.build != build_id() {
            Standing::BuildChanged
        } else if entry.inputs != print.1 {
            Standing::InputsChanged
        } else {
            Standing::Current
        }
    }

    /// Keeps what `machining.toolpaths` showed of `setup` (`reply`) as the saved paths of its
    /// operations, with what they were planned from. An operation that has an error is not kept.
    pub fn store_toolpaths(&mut self, setup: &str, reply: &Value) {
        let Some(prints) = self.toolpath_prints(setup) else { return };
        let build = build_id();
        self.toolpaths.planned += 1;
        for shown in reply.get("operations").and_then(Value::as_array).into_iter().flatten() {
            if shown.get("error").is_some() {
                continue;
            }
            let Some(name) = shown.get("name").and_then(Value::as_str) else { continue };
            let Some((_, (model, inputs))) = prints.iter().find(|(op, _)| op == name) else { continue };
            self.toolpaths.put(ToolpathEntry {
                setup: setup.to_owned(),
                op: name.to_owned(),
                model: *model,
                inputs: *inputs,
                build: build.clone(),
                shown: shown.clone(),
            });
        }
    }

    /// The reply `machining.toolpaths` would give for `setup`, from the saved paths, when every
    /// operation of it has one that stands; `None` when any has not (the setup must be planned).
    pub fn cached_toolpaths(&self, setup: &str) -> Option<Value> {
        let prints = self.toolpath_prints(setup)?;
        if prints.is_empty() {
            return None;
        }
        let mut operations = Vec::with_capacity(prints.len());
        for (op, print) in prints {
            if self.toolpath_standing(setup, &op, print) != Standing::Current {
                return None;
            }
            operations.push(self.toolpaths.find(setup, &op)?.shown.clone());
        }
        Some(json!({ "setup": setup, "operations": operations }))
    }

    /// Takes the toolpaths a design file held ([`solidcraft_io::read_design_toolpaths_file`]). A
    /// setup with saved paths of which some no longer stand is held: its paths are not planned
    /// again by themselves.
    pub fn adopt_saved_toolpaths(&mut self, entries: Vec<ToolpathEntry>) {
        let mut held = BTreeMap::new();
        let mut names: Vec<String> = entries.iter().map(|e| e.setup.clone()).collect();
        names.sort();
        names.dedup();
        self.toolpaths = ToolpathStore { entries: Arc::new(entries), held: Arc::new(BTreeMap::new()), planned: 0 };
        for setup in names {
            let Some(prints) = self.toolpath_prints(&setup) else { continue };
            let stale = prints.iter().any(|(op, print)| self.toolpath_standing(&setup, op, *print) != Standing::Current);
            if stale {
                held.insert(setup.clone(), self.toolpath_setup_print(&setup));
            }
        }
        self.toolpaths.held = Arc::new(held);
    }

    /// Whether the paths of `setup` are kept as they were opened: some no longer stand and nothing
    /// was edited since.
    pub fn toolpaths_held(&self, setup: &str) -> bool {
        self.toolpaths.held.get(setup).is_some_and(|print| *print == self.toolpath_setup_print(setup))
    }

    /// The operations of the held setups whose paths do not stand, with why.
    pub fn stale_toolpaths(&self) -> Vec<StaleToolpath> {
        let mut out = Vec::new();
        for setup in self.toolpaths.held.keys().filter(|setup| self.toolpaths_held(setup)) {
            for (op, print) in self.toolpath_prints(setup).unwrap_or_default() {
                let reason = self.toolpath_standing(setup, &op, print);
                if reason != Standing::Current {
                    out.push(StaleToolpath { setup: setup.clone(), op, reason });
                }
            }
        }
        out
    }

    /// Ends the hold: the paths are planned again, as an edit would have them.
    pub fn release_toolpaths(&mut self) {
        self.toolpaths.held = Arc::default();
    }

    /// The paths a save writes: every operation that is still in the design.
    pub fn toolpaths_to_save(&self) -> Vec<ToolpathEntry> {
        self.toolpaths
            .entries
            .iter()
            .filter(|e| self.doc.machining.setup(&e.setup).is_some_and(|s| s.operations.iter().any(|op| op.name() == e.op)))
            .cloned()
            .collect()
    }

    /// How many setups the planner made paths for (not served from saved paths).
    pub fn toolpaths_planned(&self) -> usize {
        self.toolpaths.planned()
    }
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

    /// A plate with a tool and a setup holding a contour and a pocket.
    fn session() -> Session {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 30, "height": 10}));
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 12, "flutes": 3, "cutting_speed": 120, "feed_per_tooth": 0.05}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top", "work_origin": [0, 0, 10], "stock": {"min": [-3, -3, 0], "max": [43, 33, 11]}}));
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Top", "name": "Outside", "tool": 1, "outer": [[0, 0], [40, 0], [40, 30], [0, 30]], "side": "outside", "bottom": -6, "stepdown": 3}),
        );
        run(
            &mut s,
            "machining.op.pocket",
            json!({"setup": "Top", "name": "Pocket", "tool": 1, "outer": [[5, 5], [35, 5], [35, 25], [5, 25]], "stepover": 2.5, "bottom": -3, "stepdown": 3}),
        );
        s
    }

    fn plan(s: &mut Session) -> Value {
        // The command keeps what it shows with the design.
        run(s, "machining.toolpaths", json!({"setup": "Top"}))
    }

    fn saved(s: &Session) -> Vec<u8> {
        s.design_container(solidcraft_io::DesignCompression::Fast, false, true).unwrap()
    }

    fn opened(bytes: &[u8]) -> Session {
        let mut s = Session::new(solidcraft_io::read_design(bytes).unwrap());
        s.adopt_saved_toolpaths(solidcraft_io::read_design_toolpaths(bytes));
        s
    }

    /// Saved toolpaths come back identical and are served without planning.
    #[test]
    fn saved_toolpaths_are_shown_again_without_planning() {
        let mut s = session();
        let reply = plan(&mut s);
        assert_eq!(s.toolpaths_planned(), 1);
        assert!(reply["operations"].as_array().is_some_and(|ops| ops.len() == 2 && ops.iter().all(|op| op.get("error").is_none())), "{reply}");
        let bytes = saved(&s);
        assert_eq!(solidcraft_io::read_design_toolpaths(&bytes).len(), 2);
        let again = opened(&bytes);
        assert!(again.stale_toolpaths().is_empty() && !again.toolpaths_held("Top"));
        let got = again.cached_toolpaths("Top").expect("cached");
        fn diff(path: &str, a: &Value, b: &Value, out: &mut Vec<String>) {
            match (a, b) {
                (Value::Object(x), Value::Object(y)) => {
                    for k in x.keys().chain(y.keys()) {
                        diff(&format!("{path}.{k}"), x.get(k).unwrap_or(&Value::Null), y.get(k).unwrap_or(&Value::Null), out);
                    }
                }
                (Value::Array(x), Value::Array(y)) if x.len() == y.len() => {
                    for (i, (p, q)) in x.iter().zip(y).enumerate() {
                        diff(&format!("{path}[{i}]"), p, q, out);
                    }
                }
                _ if a != b => out.push(format!("{path}: {a} vs {b}")),
                _ => {}
            }
        }
        let mut differences = Vec::new();
        diff("", &reply, &got, &mut differences);
        differences.truncate(10);
        assert!(differences.is_empty(), "{differences:#?}");
        assert_eq!(got, reply, "the same paths, as saved");
        assert_eq!(again.toolpaths_planned(), 0, "nothing was planned");
    }

    /// A changed model keeps the saved paths out of use and names the operations.
    #[test]
    fn a_changed_model_lists_the_operations_to_recalculate() {
        let mut s = session();
        plan(&mut s);
        let bytes = saved(&s);
        let mut changed = Session::new(solidcraft_io::read_design(&bytes).unwrap());
        run(&mut changed, "solid.box", json!({"corner": [100, 0, 0], "length": 10, "width": 10, "height": 10}));
        changed.adopt_saved_toolpaths(solidcraft_io::read_design_toolpaths(&bytes));
        assert!(changed.cached_toolpaths("Top").is_none());
        assert!(changed.toolpaths_held("Top"));
        let stale = changed.stale_toolpaths();
        let names: Vec<&str> = stale.iter().map(|s| s.op.as_str()).collect();
        assert_eq!(names, ["Outside", "Pocket"]);
        assert!(stale.iter().all(|s| s.reason == Standing::ModelChanged));
        changed.release_toolpaths();
        assert!(!changed.toolpaths_held("Top") && changed.stale_toolpaths().is_empty());
    }

    /// An edit of an operation makes its path and the ones after it stale, not the ones before it.
    #[test]
    fn an_edited_operation_makes_itself_and_later_ones_stale() {
        let mut s = session();
        plan(&mut s);
        let bytes = saved(&s);
        let mut edited = Session::new(solidcraft_io::read_design(&bytes).unwrap());
        run(
            &mut edited,
            "machining.op.pocket",
            json!({"setup": "Top", "name": "Pocket", "tool": 1, "outer": [[5, 5], [35, 5], [35, 25], [5, 25]], "stepover": 2.0, "bottom": -3, "stepdown": 3}),
        );
        edited.adopt_saved_toolpaths(solidcraft_io::read_design_toolpaths(&bytes));
        let names: Vec<String> = edited.stale_toolpaths().into_iter().map(|s| s.op).collect();
        assert_eq!(names, ["Pocket"]);
    }

    /// Paths of an operation that was removed are not saved.
    #[test]
    fn removed_operations_are_not_saved() {
        let mut s = session();
        plan(&mut s);
        run(&mut s, "machining.op.remove", json!({"setup": "Top", "name": "Pocket"}));
        let names: Vec<String> = s.toolpaths_to_save().into_iter().map(|e| e.op).collect();
        assert_eq!(names, ["Outside"]);
    }
}
