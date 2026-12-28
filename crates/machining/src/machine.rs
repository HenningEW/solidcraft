//! The machine list: the machines one user owns, kept in a file of their own beside the tool
//! library (shareable between computers) outside every design. A setup names its machine, and the
//! machine says which post writes its code and what the machine can do.

use serde::{Deserialize, Serialize};

use crate::coolant::Coolants;
use crate::{Result, invalid};

/// The file format version [`MachineLibrary`] writes. A file with a higher one is refused rather
/// than read wrongly.
pub const MACHINES_FORMAT: u32 = 1;
/// Most machines one list holds.
pub const MAX_MACHINES: usize = 256;
/// The letters a rotary axis may be called: the address words the post and the read-back do not
/// use for something else (`G M N O F S T`, the linear `X Y Z`, the arc `I J K R`, `P Q D H L` of
/// cycles and offsets). Machines name their rotary axes freely among the rest (`A B C E U V W`).
pub fn valid_axis_name(name: &str) -> bool {
    let mut chars = name.chars();
    matches!((chars.next(), chars.next()), (Some(c), None) if c.is_ascii_uppercase() && !"GMNOFSTXYZIJKRPQDHL".contains(c))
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

/// What a turning machine can do beyond turning itself. Only meaningful where
/// [`Technologies::turning`] is set; every flag and number is off or unknown by default, and a file
/// without the field reads as that.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LatheCaps {
    /// Tool stations that drive their tool (milling and drilling on the lathe).
    pub driven_tools: bool,
    /// A C axis: the spindle can be positioned and turned as a rotary axis.
    pub c_axis: bool,
    /// A Y axis (a tool station that moves across the spindle axis).
    pub y_axis: bool,
    /// A second (counter) spindle.
    pub sub_spindle: bool,
    /// A tailstock.
    pub tailstock: bool,
    /// Constant surface speed (G96): the spindle speed follows the diameter.
    pub constant_surface_speed: bool,
    /// How many turrets the machine has (0 where not known).
    pub turrets: u32,
    /// Stations of each turret (0 where not known).
    pub stations_per_turret: u32,
    /// Highest speed of the counter spindle (rev/min); `None` where not known.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sub_spindle_max_rpm: Option<f64>,
    /// The speed limit for constant surface speed (G50 or G92 S, rev/min); `None` where not known.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub css_rpm_limit: Option<f64>,
    /// Highest speed of a driven (live) tool (rev/min); `None` where not known. `Machine::max_spindle_rpm` is the main
    /// spindle's: a milling operation on a driven tool is limited by this one instead (see [`Machine::milling_rpm_limit`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub driven_max_rpm: Option<f64>,
}

/// Most turrets a machine record holds.
pub const MAX_TURRETS: u32 = 16;
/// Most stations one turret holds.
pub const MAX_STATIONS: u32 = 99;

impl LatheCaps {
    pub fn is_default(&self) -> bool {
        *self == LatheCaps::default()
    }

    fn validate(&self) -> Result<()> {
        if self.turrets > MAX_TURRETS {
            return invalid(format!("a machine has at most {MAX_TURRETS} turrets"));
        }
        if self.stations_per_turret > MAX_STATIONS {
            return invalid(format!("a turret has at most {MAX_STATIONS} stations"));
        }
        for (what, value) in [
            ("the counter spindle speed", self.sub_spindle_max_rpm),
            ("the constant surface speed limit", self.css_rpm_limit),
            ("the driven tool speed", self.driven_max_rpm),
        ] {
            if let Some(v) = value
                && !(v.is_finite() && v > 0.0 && v <= 1.0e7)
            {
                return invalid(format!("{what} must be a positive number"));
            }
        }
        Ok(())
    }
}

/// How a rotary axis of a mill is built: a table turns the workpiece, a head turns the tool.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RotaryKind {
    #[default]
    Table,
    Head,
}

/// The direction a rotary axis turns about (right-handed, ISO 841 sense; see [`crate::kinematics`]):
/// any non-zero vector in the machine's frame, not only along X, Y or Z (a swivel axis at 45 degrees
/// is `[0, 0.7071, 0.7071]`). Its sign is the sense of turning: `-X` is the axis of a machine whose A
/// turns the other way. It is normalised where it is used. In a file it is three numbers, or one of
/// `x`, `-x`, `y`, `-y`, `z`, `-z`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct AxisDirection(pub [f64; 3]);

impl AxisDirection {
    pub const X: AxisDirection = AxisDirection([1.0, 0.0, 0.0]);
    pub const NEG_X: AxisDirection = AxisDirection([-1.0, 0.0, 0.0]);
    pub const Y: AxisDirection = AxisDirection([0.0, 1.0, 0.0]);
    pub const NEG_Y: AxisDirection = AxisDirection([0.0, -1.0, 0.0]);
    pub const Z: AxisDirection = AxisDirection([0.0, 0.0, 1.0]);
    pub const NEG_Z: AxisDirection = AxisDirection([0.0, 0.0, -1.0]);

    /// The direction as a unit vector (the stored vector when it has no length, which a valid
    /// machine never has).
    pub fn vector(self) -> [f64; 3] {
        let [x, y, z] = self.0;
        let l = cad_geom::det::sqrt(x * x + y * y + z * z);
        if l.is_finite() && l > 1.0e-12 { [x / l, y / l, z / l] } else { self.0 }
    }

    /// Whether it is a usable direction: finite, not tiny, not absurdly large.
    pub fn is_valid(self) -> bool {
        let [x, y, z] = self.0;
        self.0.iter().all(|v| v.is_finite() && v.abs() <= 1.0e6) && cad_geom::det::sqrt(x * x + y * y + z * z) >= 1.0e-6
    }

    /// `X`, `-X`, `Y`... for the six plain directions, else the vector in numbers.
    pub fn label(self) -> String {
        for (d, name) in [(Self::X, "X"), (Self::NEG_X, "-X"), (Self::Y, "Y"), (Self::NEG_Y, "-Y"), (Self::Z, "Z"), (Self::NEG_Z, "-Z")] {
            if d.0 == self.0 {
                return name.into();
            }
        }
        let [x, y, z] = self.0;
        format!("({x:.4}, {y:.4}, {z:.4})")
    }
}

impl Default for AxisDirection {
    fn default() -> Self {
        AxisDirection::X
    }
}

impl<'de> Deserialize<'de> for AxisDirection {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> std::result::Result<Self, D::Error> {
        #[derive(Deserialize)]
        #[serde(untagged)]
        enum Form {
            Word(String),
            Vector([f64; 3]),
        }
        match Form::deserialize(d)? {
            Form::Vector(v) => Ok(AxisDirection(v)),
            Form::Word(w) => match w.trim().to_ascii_lowercase().as_str() {
                "x" | "+x" => Ok(Self::X),
                "-x" => Ok(Self::NEG_X),
                "y" | "+y" => Ok(Self::Y),
                "-y" => Ok(Self::NEG_Y),
                "z" | "+z" => Ok(Self::Z),
                "-z" => Ok(Self::NEG_Z),
                other => Err(serde::de::Error::custom(format!("a rotary axis direction is three numbers or x, -x, y, -y, z, -z, not `{other}`"))),
            },
        }
    }
}

fn full_turn_min() -> f64 {
    -360.0
}

fn full_turn_max() -> f64 {
    360.0
}

/// One rotary axis of a mill.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RotaryAxis {
    /// The word the control calls it: `A`, `B` or `C`.
    pub name: String,
    /// What it turns about (any direction, see [`AxisDirection`]).
    pub direction: AxisDirection,
    pub kind: RotaryKind,
    /// The axis turns without end (a spindle-like C): the travel below does not apply and every
    /// angle can be reached.
    pub endless: bool,
    /// Least and greatest angle (degrees).
    #[serde(default = "full_turn_min")]
    pub min: f64,
    #[serde(default = "full_turn_max")]
    pub max: f64,
    /// A point on the axis, relative to the work zero with all axes at 0 (mm, X, Y, Z). The axes need
    /// not meet: the tilted plane turns about these lines, each carried by the axes before it in the
    /// chain. An operation that names its own rotation point turns about that point instead (all
    /// axes through it).
    pub offset: [f64; 3],
}

impl Default for RotaryAxis {
    fn default() -> Self {
        RotaryAxis {
            name: "A".into(),
            direction: AxisDirection::X,
            kind: RotaryKind::Table,
            endless: false,
            min: full_turn_min(),
            max: full_turn_max(),
            offset: [0.0; 3],
        }
    }
}

/// Most rotary axes one machine is described with: a bound against hostile files, not a design limit
/// (machines have one to three).
pub const MAX_ROTARY_AXES: usize = 6;

/// What a mill can do with rotary axes. Everything is off by default, and a machine file without
/// it reads as a 3-axis machine. The axes are listed **from the workpiece to the tool** (see
/// [`crate::kinematics`]).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RotaryCaps {
    /// 3+2: the axes are positioned (and clamped) between cuts.
    pub positioned: bool,
    /// A 4th axis (one rotary axis).
    pub fourth: bool,
    /// Two rotary axes move together with the linear ones.
    pub simultaneous: bool,
    /// The control keeps the tool tip where the program says while the axes turn (TCP / RTCP: `G43.4`,
    /// `G234`, `TRAORI`). A post may then write tool tip coordinates and angles; without it the
    /// coordinates are those of the machine's axes. SolidCraft's own 3+2 does not need it.
    pub tcp: bool,
    /// The control can run a path as a radial axis and a rotary axis (X/C polar interpolation: `G112`, `G12.1`,
    /// `TRANSMIT`): an operation may ask for polar output. On a lathe with driven tools SolidCraft converts the end face itself (`crate::polar`); elsewhere the request is only carried to the post.
    pub polar: bool,
    pub axes: Vec<RotaryAxis>,
}

impl RotaryCaps {
    pub fn is_default(&self) -> bool {
        *self == RotaryCaps::default()
    }

    /// Whether a tilted work plane can be set up (an axis and a capability that positions it).
    pub fn can_tilt(&self) -> bool {
        !self.axes.is_empty() && (self.positioned || self.fourth || self.simultaneous)
    }

    /// The axes as a kinematic chain.
    pub fn chain(&self) -> Vec<crate::kinematics::ChainAxis> {
        self.axes.iter().map(RotaryAxis::chain_axis).collect()
    }

    pub fn names(&self) -> Vec<&str> {
        self.axes.iter().map(|a| a.name.as_str()).collect()
    }

    fn validate(&self) -> Result<()> {
        if self.axes.len() > MAX_ROTARY_AXES {
            return invalid(format!("a machine has at most {MAX_ROTARY_AXES} rotary axes"));
        }
        if !self.axes.is_empty() && !(self.positioned || self.fourth || self.simultaneous) {
            return invalid("rotary axes need at least one of 3+2, 4th axis or 5 axes simultaneous");
        }
        if self.axes.is_empty() && (self.positioned || self.fourth || self.simultaneous || self.tcp || self.polar) {
            return invalid("3+2, 4th axis, 5 axes, TCP and polar output need rotary axes: describe them");
        }
        if self.simultaneous && self.axes.len() < 2 {
            return invalid("5 axes simultaneous needs two rotary axes");
        }
        for (i, axis) in self.axes.iter().enumerate() {
            if !valid_axis_name(&axis.name) {
                return invalid(format!(
                    "`{}` cannot name a rotary axis: one capital letter that is no other address word (A, B, C, E, U, V, W)",
                    axis.name
                ));
            }
            if self.axes[..i].iter().any(|o| o.name == axis.name) {
                return invalid(format!("rotary axis {} appears twice", axis.name));
            }
            if !axis.direction.is_valid() {
                return invalid(format!("axis {}: the direction must be three finite numbers that are not all 0", axis.name));
            }
            if !(axis.min.is_finite() && axis.max.is_finite() && axis.min <= axis.max && axis.min >= -3600.0 && axis.max <= 3600.0) {
                return invalid(format!("axis {}: the travel is a least and a greatest angle in degrees (-3600 to 3600)", axis.name));
            }
            if !axis.offset.iter().all(|v| v.is_finite() && v.abs() <= 1.0e6) {
                return invalid(format!("axis {}: the offset must be finite numbers", axis.name));
            }
            // The list runs from the workpiece to the tool: what carries the workpiece comes first.
            if axis.kind == RotaryKind::Table && self.axes[..i].iter().any(|o| o.kind == RotaryKind::Head) {
                return invalid(format!("axis {}: table axes come before head axes in the list (it runs from the workpiece to the tool)", axis.name));
            }
        }
        Ok(())
    }
}

impl RotaryAxis {
    /// This axis as a link of a kinematic chain.
    pub fn chain_axis(&self) -> crate::kinematics::ChainAxis {
        crate::kinematics::ChainAxis { direction: self.direction.vector(), min: self.min, max: self.max, endless: self.endless, point: self.offset }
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
    /// What a lathe can do besides turning (driven tools, C and Y axis, counter spindle, tailstock,
    /// constant surface speed, turrets and their stations). A file without it has none of it.
    #[serde(skip_serializing_if = "LatheCaps::is_default")]
    pub lathe: LatheCaps,
    /// Rotary axes of a mill (3+2, 4th axis, 5 axes): which, how built, their travel. A file
    /// without it has none.
    #[serde(skip_serializing_if = "RotaryCaps::is_default")]
    pub rotary: RotaryCaps,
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
        let names = self.axis_names();
        if names.is_empty() { "3".into() } else { format!("3+{} ({})", names.len(), names.join(", ")) }
    }

    /// The rotary axes' names: the described axes' (`rotary`), else the plain list `rotary_axes`.
    pub fn axis_names(&self) -> Vec<String> {
        if self.rotary.axes.is_empty() { self.rotary_axes.clone() } else { self.rotary.axes.iter().map(|a| a.name.clone()).collect() }
    }

    /// Whether the machine can mill: a milling machine, or a turning machine whose tool stations drive their tool.
    pub fn can_mill(&self) -> bool {
        self.technologies.milling || (self.technologies.turning && self.lathe.driven_tools)
    }

    /// Whether tools sit in stations that move along the work (a lathe's driven tools) and not in a spindle that
    /// changes them: milling there is done with driven tools.
    pub fn mills_with_driven_tools(&self) -> bool {
        self.technologies.turning && self.lathe.driven_tools
    }

    /// The word of the rotary axis that turns the workpiece about the tool axis (Z): a described table axis
    /// along ±Z, else `C` where the machine says it has a C axis. `None`: the workpiece cannot be positioned about Z.
    pub fn spin_axis(&self) -> Option<String> {
        let about_z = |a: &&RotaryAxis| {
            let [x, y, z] = a.direction.vector();
            a.kind == RotaryKind::Table && x.abs() < 1.0e-6 && y.abs() < 1.0e-6 && z.abs() > 1.0 - 1.0e-6
        };
        self.rotary.axes.iter().find(about_z).map(|a| a.name.clone()).or_else(|| self.lathe.c_axis.then(|| "C".to_owned()))
    }

    /// Whether the workpiece can be positioned or turned about Z (see [`Machine::spin_axis`]).
    pub fn has_c(&self) -> bool {
        self.spin_axis().is_some()
    }

    /// Whether an operation may ask for polar output: the machine says so and has the axis (a path as radius and angle).
    pub fn can_polar(&self) -> bool {
        self.rotary.polar && self.has_c()
    }

    /// The highest speed (rev/min) a milling operation may run at: the driven tools' on a machine that mills with
    /// them, else the spindle's. `None` where not known.
    pub fn milling_rpm_limit(&self) -> Option<f64> {
        if self.mills_with_driven_tools() { self.lathe.driven_max_rpm } else { self.max_spindle_rpm }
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
            if !valid_axis_name(axis) {
                return invalid(format!("`{axis}` cannot name a rotary axis (A, B, C, E, U, V, W)"));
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
        self.lathe.validate()?;
        self.rotary.validate()?;
        if self.rotary.can_tilt() && !self.can_mill() {
            return invalid("rotary axes for tilting are for a machine that mills (a milling machine, or a lathe with driven tools)");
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
    fn lathe_capabilities_default_off_read_old_files_and_round_trip() {
        let old: MachineLibrary =
            serde_json::from_str(r#"{"format":1,"machines":[{"id":"a","name":"Mill","technologies":{"turning":true}}]}"#).unwrap();
        old.validate().unwrap();
        assert_eq!(old.machines[0].lathe, LatheCaps::default());
        // Nothing is written for a machine without the capabilities: older files stay as they were.
        assert!(!serde_json::to_string(&old.machines[0]).unwrap().contains("lathe"));
        let mut m = Machine::new("sprint", "Sprint");
        m.technologies.turning = true;
        m.lathe = LatheCaps {
            driven_tools: true,
            c_axis: true,
            y_axis: true,
            sub_spindle: true,
            turrets: 3,
            stations_per_turret: 12,
            sub_spindle_max_rpm: Some(5000.0),
            css_rpm_limit: Some(4000.0),
            ..LatheCaps::default()
        };
        m.validate().unwrap();
        let text = serde_json::to_string(&m).unwrap();
        let back: Machine = serde_json::from_str(&text).unwrap();
        assert_eq!(back, m);
        assert!(text.contains(r#""turrets":3"#) && !text.contains("tailstock\":true"));
        // A partly written block reads the rest as off.
        let part: Machine = serde_json::from_str(r#"{"id":"a","name":"x","lathe":{"tailstock":true}}"#).unwrap();
        assert!(part.lathe.tailstock && !part.lathe.c_axis && part.lathe.turrets == 0);
        for bad in [f64::NAN, 0.0, -1.0, f64::INFINITY] {
            let mut x = m.clone();
            x.lathe.css_rpm_limit = Some(bad);
            assert!(x.validate().is_err(), "{bad}");
            let mut x = m.clone();
            x.lathe.sub_spindle_max_rpm = Some(bad);
            assert!(x.validate().is_err(), "{bad}");
        }
        let mut x = m.clone();
        x.lathe.turrets = MAX_TURRETS + 1;
        assert!(x.validate().is_err());
        x.lathe.turrets = 1;
        x.lathe.stations_per_turret = MAX_STATIONS + 1;
        assert!(x.validate().is_err());
    }

    fn c_table() -> RotaryAxis {
        RotaryAxis { name: "C".into(), direction: AxisDirection::Z, kind: RotaryKind::Table, endless: true, ..RotaryAxis::default() }
    }

    /// A lathe whose tool stations drive their tool: the main spindle's limit is not the driven tool's, and the workpiece
    /// turns about Z by a C axis (described as a rotary axis, or only said to exist).
    #[test]
    fn a_lathe_with_driven_tools_mills_with_its_own_speed_limit_and_finds_its_c_axis() {
        let mut m = Machine::new("sprint", "Sprint");
        m.technologies = Technologies { milling: false, turning: true, cutting: false, printing: false };
        m.max_spindle_rpm = Some(4000.0);
        m.lathe = LatheCaps { driven_tools: true, c_axis: true, driven_max_rpm: Some(6000.0), ..LatheCaps::default() };
        m.validate().unwrap();
        assert!(m.can_mill() && m.mills_with_driven_tools() && m.has_c());
        // Derived: the driven tools reach 6000, the main spindle's 4000 does not limit them.
        assert_eq!(m.milling_rpm_limit(), Some(6000.0));
        m.lathe.driven_max_rpm = None;
        assert_eq!(m.milling_rpm_limit(), None, "unknown is unknown: never the main spindle's limit");
        // Without driven tools a turning machine does not mill; a mill's limit is its spindle's.
        m.lathe.driven_tools = false;
        assert!(!m.can_mill() && !m.mills_with_driven_tools());
        let mut mill = Machine::new("m", "Mill");
        mill.max_spindle_rpm = Some(12000.0);
        assert_eq!(mill.milling_rpm_limit(), Some(12000.0));
        assert!(!mill.has_c() && !mill.can_polar());
        // The C axis described as a table axis about +Z or -Z is found by its direction, whatever its name.
        let mut described = Machine::new("d", "Described");
        described.technologies = Technologies { milling: false, turning: true, cutting: false, printing: false };
        described.lathe.driven_tools = true;
        described.rotary = RotaryCaps {
            positioned: true,
            fourth: true,
            polar: true,
            axes: vec![RotaryAxis { name: "W".into(), direction: AxisDirection::NEG_Z, ..c_table() }],
            ..RotaryCaps::default()
        };
        described.validate().unwrap();
        assert_eq!(described.spin_axis().as_deref(), Some("W"));
        assert!(described.can_polar());
        // A table axis about X is no spin axis; polar needs the spin axis.
        described.rotary.axes = vec![RotaryAxis { name: "A".into(), direction: AxisDirection::X, ..RotaryAxis::default() }];
        assert!(described.spin_axis().is_none() && !described.can_polar());
        // A head axis about Z is not a table that turns the workpiece.
        described.rotary.axes = vec![RotaryAxis { kind: RotaryKind::Head, ..c_table() }];
        assert!(described.spin_axis().is_none());
    }

    #[test]
    fn the_driven_tool_speed_is_checked_written_only_when_set_and_old_files_load() {
        let old: Machine = serde_json::from_str(r#"{"id":"a","name":"x","technologies":{"turning":true},"lathe":{"driven_tools":true}}"#).unwrap();
        old.validate().unwrap();
        assert_eq!(old.lathe.driven_max_rpm, None);
        assert!(!serde_json::to_string(&old).unwrap().contains("driven_max_rpm"));
        let mut m = old.clone();
        m.lathe.driven_max_rpm = Some(5000.0);
        let back: Machine = serde_json::from_str(&serde_json::to_string(&m).unwrap()).unwrap();
        assert_eq!(back.lathe.driven_max_rpm, Some(5000.0));
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY, 2.0e7] {
            m.lathe.driven_max_rpm = Some(bad);
            assert!(m.validate().is_err(), "{bad}");
        }
        // A lathe with driven tools may describe rotary axes for positioning (a C axis); without them it may not.
        let mut turning_only = Machine::new("t", "T");
        turning_only.technologies = Technologies { milling: false, turning: true, cutting: false, printing: false };
        turning_only.rotary = RotaryCaps { positioned: true, axes: vec![c_table()], ..RotaryCaps::default() };
        assert!(turning_only.validate().is_err(), "a lathe without driven tools has nothing to tilt");
        turning_only.lathe.driven_tools = true;
        turning_only.validate().unwrap();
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
