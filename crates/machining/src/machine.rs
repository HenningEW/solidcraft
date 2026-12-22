//! The machine list: the machines one user owns, kept in a file of their own beside the tool
//! library (shareable between computers) outside every design. A setup names its machine, and the
//! machine says which post writes its code and what the machine can do.

use serde::{Deserialize, Serialize};

use crate::{Result, invalid};

/// The file format version [`MachineLibrary`] writes. A file with a higher one is refused rather
/// than read wrongly.
pub const MACHINES_FORMAT: u32 = 1;
/// Most machines one list holds.
pub const MAX_MACHINES: usize = 256;
/// The rotary axes a machine can have besides its three linear ones.
pub const ROTARY_AXES: [&str; 3] = ["A", "B", "C"];

/// Which coolants a machine has.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct Coolants {
    pub flood: bool,
    pub mist: bool,
    pub air: bool,
    pub through_tool: bool,
}

/// The manufacturing technologies a machine supports. A machine without the field (an older
/// file) mills only.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Technologies {
    #[serde(default)]
    pub milling: bool,
    #[serde(default)]
    pub turning: bool,
    /// Laser or plasma cutting.
    #[serde(default)]
    pub cutting: bool,
    /// 3D printing.
    #[serde(default)]
    pub printing: bool,
}

impl Default for Technologies {
    fn default() -> Self {
        Technologies { milling: true, turning: false, cutting: false, printing: false }
    }
}

/// One machine: what it is, which post writes its code, and what it can do.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Machine {
    /// A stable key (letters, digits, `-` and `_`); a setup refers to the machine by it.
    pub id: String,
    pub name: String,
    pub description: String,
    /// The post file's name in the posts folder (`linuxcnc` for `linuxcnc.js`), or empty for none.
    pub post: String,
    /// Free text for the controller (`LinuxCNC 2.9`, `GRBL 1.1`, ...).
    pub controller: String,
    /// The rotary axes besides X, Y and Z: any of `A`, `B`, `C`.
    pub rotary_axes: Vec<String>,
    /// Travel along X, Y and Z (mm); `None` when not known.
    pub travel_x: Option<f64>,
    pub travel_y: Option<f64>,
    pub travel_z: Option<f64>,
    pub max_spindle_rpm: Option<f64>,
    /// Fastest cutting feed (mm/min).
    pub max_feed: Option<f64>,
    /// Rapid traverse speed (mm/min).
    pub max_rapid: Option<f64>,
    /// Power the spindle can cut with for long (kW).
    pub spindle_power: Option<f64>,
    /// How fast the axes speed up (m/s²).
    pub acceleration: Option<f64>,
    /// How many lines (blocks) the control reads ahead; `None` when not known. A file without the
    /// field loads as `None`.
    #[serde(default)]
    pub lookahead: Option<u32>,
    /// How many lines per second the control gets through (1 to 100000); `None` when not known.
    #[serde(default)]
    pub block_rate: Option<f64>,
    /// Places in the tool changer; 0 changes tools by hand.
    pub tool_positions: u32,
    pub coolants: Coolants,
    /// What the machine can do: milling, turning, cutting, 3D printing.
    pub technologies: Technologies,
}

/// A name that can be a file name stem or a key: no separators, no dots, not empty.
pub fn valid_key(text: &str) -> bool {
    !text.is_empty() && text.len() <= 64 && text.chars().all(|c| c.is_ascii_alphanumeric() || c == '-' || c == '_')
}

impl Machine {
    /// A machine with nothing but its key and name.
    pub fn new(id: impl Into<String>, name: impl Into<String>) -> Machine {
        Machine { id: id.into(), name: name.into(), ..Machine::default() }
    }

    /// `3`, `3+1 (A)`, `3+2 (A, C)`: the axes in words.
    pub fn axes_label(&self) -> String {
        if self.rotary_axes.is_empty() {
            "3".into()
        } else {
            format!("3+{} ({})", self.rotary_axes.len(), self.rotary_axes.join(", "))
        }
    }

    pub fn validate(&self) -> Result<()> {
        if !valid_key(&self.id) {
            return invalid("a machine id is 1 to 64 letters, digits, `-` or `_`");
        }
        if self.name.trim().is_empty() || self.name.chars().count() > 128 {
            return invalid("a machine needs a name of at most 128 characters");
        }
        if self.description.chars().count() > 1024 || self.controller.chars().count() > 128 {
            return invalid("the machine's description or controller text is too long");
        }
        if !self.post.is_empty() && !valid_key(&self.post) {
            return invalid("the machine's post is the name of a post file (letters, digits, `-`, `_`), without folder or `.js`");
        }
        for (i, axis) in self.rotary_axes.iter().enumerate() {
            if !ROTARY_AXES.contains(&axis.as_str()) {
                return invalid(format!("unknown rotary axis `{axis}` (A, B, C)"));
            }
            if self.rotary_axes[..i].contains(axis) {
                return invalid(format!("rotary axis {axis} appears twice"));
            }
        }
        for (what, value) in [
            ("travel X", self.travel_x),
            ("travel Y", self.travel_y),
            ("travel Z", self.travel_z),
            ("the spindle speed", self.max_spindle_rpm),
            ("the cutting feed", self.max_feed),
            ("the rapid speed", self.max_rapid),
            ("the spindle power", self.spindle_power),
            ("the acceleration", self.acceleration),
        ] {
            if let Some(v) = value
                && !(v.is_finite() && v > 0.0 && v <= 1.0e7)
            {
                return invalid(format!("{what} must be a positive number"));
            }
        }
        if let Some(n) = self.lookahead
            && !(1..=100_000).contains(&n)
        {
            return invalid("the lookahead is 1 to 100000 lines");
        }
        if let Some(r) = self.block_rate
            && !(r.is_finite() && (1.0..=100_000.0).contains(&r))
        {
            return invalid("the block rate is 1 to 100000 lines per second");
        }
        if self.technologies == (Technologies { milling: false, turning: false, cutting: false, printing: false }) {
            return invalid("a machine supports at least one technology");
        }
        if self.tool_positions > 999 {
            return invalid("a tool changer has at most 999 positions");
        }
        Ok(())
    }
}

/// The machine file's content: a version and the machines, ordered by name.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MachineLibrary {
    #[serde(default = "format")]
    pub format: u32,
    #[serde(default)]
    pub machines: Vec<Machine>,
}

fn format() -> u32 {
    MACHINES_FORMAT
}

impl Default for MachineLibrary {
    fn default() -> Self {
        MachineLibrary { format: MACHINES_FORMAT, machines: Vec::new() }
    }
}

impl MachineLibrary {
    /// Check the version, every machine, and that no id repeats.
    pub fn validate(&self) -> Result<()> {
        if self.format == 0 || self.format > MACHINES_FORMAT {
            return invalid(format!("the machine list has format {}; this version reads formats up to {MACHINES_FORMAT}", self.format));
        }
        if self.machines.len() > MAX_MACHINES {
            return invalid(format!("a machine list has at most {MAX_MACHINES} machines"));
        }
        for (i, machine) in self.machines.iter().enumerate() {
            machine.validate()?;
            if self.machines[..i].iter().any(|m| m.id == machine.id) {
                return invalid(format!("machine id `{}` appears twice in the list", machine.id));
            }
        }
        Ok(())
    }

    pub fn machine(&self, id: &str) -> Option<&Machine> {
        self.machines.iter().find(|m| m.id == id)
    }

    /// Add `machine`, or replace the one with its id. The machines stay ordered by name.
    pub fn upsert(&mut self, machine: Machine) -> Result<()> {
        machine.validate()?;
        match self.machines.iter_mut().find(|m| m.id == machine.id) {
            Some(slot) => *slot = machine,
            None => {
                if self.machines.len() >= MAX_MACHINES {
                    return invalid(format!("a machine list has at most {MAX_MACHINES} machines"));
                }
                self.machines.push(machine);
            }
        }
        self.machines.sort_by(|a, b| a.name.to_lowercase().cmp(&b.name.to_lowercase()).then_with(|| a.id.cmp(&b.id)));
        Ok(())
    }

    /// Take the machine with `id` out; `false` when there was none.
    pub fn remove(&mut self, id: &str) -> bool {
        let before = self.machines.len();
        self.machines.retain(|m| m.id != id);
        self.machines.len() != before
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn upsert_replaces_by_id_and_keeps_name_order() {
        let mut list = MachineLibrary::default();
        list.upsert(Machine::new("b", "Router")).unwrap();
        list.upsert(Machine::new("a", "Mill")).unwrap();
        let mut again = Machine::new("b", "Router 2");
        again.rotary_axes = vec!["A".into()];
        list.upsert(again).unwrap();
        assert_eq!(list.machines.iter().map(|m| m.id.as_str()).collect::<Vec<_>>(), ["a", "b"]);
        assert_eq!(list.machine("b").map(Machine::axes_label).as_deref(), Some("3+1 (A)"));
        assert!(list.remove("a") && !list.remove("a"));
        list.validate().unwrap();
    }

    #[test]
    fn lookahead_is_optional_and_one_to_a_hundred_thousand() {
        let list: MachineLibrary = serde_json::from_str(r#"{"format":1,"machines":[{"id":"a","name":"Mill","acceleration":2}]}"#).unwrap();
        list.validate().unwrap();
        assert_eq!(list.machines[0].lookahead, None);
        let mut m = Machine::new("a", "x");
        for ok in [1, 400, 100_000] {
            m.lookahead = Some(ok);
            m.validate().unwrap();
        }
        for bad in [0, 100_001] {
            m.lookahead = Some(bad);
            assert!(m.validate().is_err(), "{bad}");
        }
        m.lookahead = None;
        for ok in [1.0, 1000.0, 100_000.0] {
            m.block_rate = Some(ok);
            m.validate().unwrap();
        }
        for bad in [0.0, 0.5, 100_001.0, f64::NAN, f64::INFINITY, -5.0] {
            m.block_rate = Some(bad);
            assert!(m.validate().is_err(), "{bad}");
        }
        m.block_rate = None;
        m.lookahead = Some(250);
        let again: Machine = serde_json::from_str(&serde_json::to_string(&m).unwrap()).unwrap();
        assert_eq!(again.lookahead, Some(250));
    }

    #[test]
    fn a_machine_file_without_technologies_mills_only() {
        let list: MachineLibrary = serde_json::from_str(r#"{"format":1,"machines":[{"id":"a","name":"Mill"}]}"#).unwrap();
        list.validate().unwrap();
        assert_eq!(list.machines[0].technologies, Technologies { milling: true, turning: false, cutting: false, printing: false });
        let mut none = Machine::new("a", "x");
        none.technologies.milling = false;
        assert!(none.validate().is_err());
        none.technologies.cutting = true;
        none.validate().unwrap();
    }

    #[test]
    fn refuses_bad_machines_repeats_and_newer_formats() {
        let mut list = MachineLibrary::default();
        assert!(list.upsert(Machine::new("", "x")).is_err());
        assert!(list.upsert(Machine::new("../x", "x")).is_err());
        assert!(list.upsert(Machine::new("a", " ")).is_err());
        let mut bad = Machine::new("a", "x");
        bad.rotary_axes = vec!["A".into(), "A".into()];
        assert!(list.upsert(bad).is_err());
        let mut bad = Machine::new("a", "x");
        bad.travel_x = Some(-1.0);
        assert!(list.upsert(bad).is_err());
        let mut bad = Machine::new("a", "x");
        bad.post = "dir/post".into();
        assert!(list.upsert(bad).is_err());
        list.machines = vec![Machine::new("a", "x"), Machine::new("a", "y")];
        assert!(list.validate().is_err());
        list.machines.clear();
        list.format = MACHINES_FORMAT + 1;
        assert!(list.validate().is_err());
    }
}
