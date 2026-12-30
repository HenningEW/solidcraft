//! The machine-agnostic program: tools, how they turn and where they go.
//! What a backend writes for it — G-code today, another machine language
//! tomorrow — is a [`MachineOutput`] away from the same IR.

use serde::{Deserialize, Serialize};

use crate::Result;
use crate::coolant::Coolant;
use crate::cycle::Cycle;
use crate::path::Toolpath;
use crate::post::Post;
use crate::tool::Tool;

/// One operation of a program: a tool, how it turns, and where it goes.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Operation {
    pub name: String,
    pub tool: Tool,
    /// Spindle speed (rev/min), clockwise.
    pub spindle_rpm: f64,
    /// What cools the operation.
    #[serde(default, skip_serializing_if = "Coolant::is_off")]
    pub coolant: Coolant,
    pub path: Toolpath,
    /// The canned cycles inside `path` (drilling): which of its moves belong to which hole. A
    /// post that knows canned cycles writes these; every other writes the plain moves.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cycles: Vec<Cycle>,
    /// How a turning operation runs its spindle. `Some` marks the operation as a turning one: its
    /// path is in (radius, 0, Z), its feeds are mm per revolution, and only a lathe post writes it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lathe: Option<LatheSpindle>,
    /// A tilted work plane (3+2): the rotary angles the machine sets before this operation, and the plane
    /// they give. `None`: the operation works in the setup's own plane, with every rotary axis at 0. The
    /// path of a tilted operation is in the tilted plane's coordinates (see [`Orientation`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub orientation: Option<Orientation>,
    /// A measuring operation (the tool is a touch probe): what is measured. `path` is what the probe travels; a post writes the
    /// measuring cycle of its control from this and not the moves, and the operation has no spindle speed or coolant.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub measure: Option<crate::MeasureParams>,
}

/// How the path of an operation is written for the control: as X, Y, Z (with the rotary axes of a tilted plane), or
/// as a radial axis and a rotary axis (X/C polar interpolation). The field is carried to the post (`onOrientation`'s
/// `o.output`); the conversion of a path to radius and C angle is made by [`crate::polar`] for the end face of a lathe with driven tools
/// (see [`DrivenMode::Polar`]), a milling machine's program is still written cartesian.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PathOutput {
    #[default]
    Cartesian,
    Polar,
}

impl PathOutput {
    pub fn key(self) -> &'static str {
        match self {
            PathOutput::Cartesian => "cartesian",
            PathOutput::Polar => "polar",
        }
    }
}

/// One rotary axis of a tilted work plane at its angle.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TiltAxis {
    /// The axis word (one letter, as the machine names it).
    pub name: String,
    /// Its angle (degrees, ISO 841 sense, see [`crate::kinematics`]).
    pub degrees: f64,
    /// The axis' signed direction (unit vector, setup coordinates).
    pub direction: [f64; 3],
    pub kind: crate::machine::RotaryKind,
}

/// A tilted work plane, the design of 3+2 in the program: the setup's work frame turned by the rotary
/// angles. The coordinates of the operation's moves are those of the tilted plane, **relative to
/// the work zero**: they are what a machine whose rotary axes pass through [`Orientation::pivot`]
/// is programmed with (the table or head turned by `axes`, the work zero unchanged), and what a
/// control's tilted-plane function (`CYCLE800`, `G68.2`, `G254`...) takes with `origin`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Orientation {
    /// The axes in the machine's chain order (workpiece to tool).
    pub axes: Vec<TiltAxis>,
    /// The tool axis in setup coordinates (the tilted plane's Z').
    pub tool_axis: [f64; 3],
    /// X', Y' and Z' of the tilted plane in setup coordinates.
    pub frame: [[f64; 3]; 3],
    /// The tilted plane's origin in setup coordinates (mm), relative to the work zero.
    pub origin: [f64; 3],
    /// The point the plane is turned about (setup coordinates, mm): where the rotary axes lie.
    pub pivot: [f64; 3],
    /// Cartesian or polar output (see [`PathOutput`]).
    #[serde(default)]
    pub output: PathOutput,
}

impl Orientation {
    /// The tilted plane the machine's rotary `axes` (in chain order) make at `angles` (degrees, one per axis).
    /// Each axis turns about its own line (its offset, carried by the axes before it); with `pivot` every axis
    /// goes through that point (setup coordinates, mm) instead. The angles are checked against each axis' travel.
    pub fn build(axes: &[crate::machine::RotaryAxis], angles: &[f64], pivot: Option<[f64; 3]>) -> Result<Orientation> {
        let chain: Vec<crate::kinematics::ChainAxis> = axes.iter().map(crate::machine::RotaryAxis::chain_axis).collect();
        let names: Vec<&str> = axes.iter().map(|a| a.name.as_str()).collect();
        let (m, origin) = crate::kinematics::chain_pose(&chain, angles, pivot)?;
        crate::kinematics::check_travel(&chain, &names, angles)?;
        Ok(Orientation {
            axes: axes
                .iter()
                .zip(angles)
                .map(|(a, d)| TiltAxis { name: a.name.clone(), degrees: *d, direction: a.direction.vector(), kind: a.kind })
                .collect(),
            tool_axis: crate::kinematics::column(&m, 2),
            frame: [crate::kinematics::column(&m, 0), crate::kinematics::column(&m, 1), crate::kinematics::column(&m, 2)],
            origin,
            pivot: pivot.or_else(|| axes.first().map(|a| a.offset)).unwrap_or([0.0; 3]),
            output: PathOutput::Cartesian,
        })
    }

    /// The angle of axis `name`, 0 where this tilt does not use it.
    pub fn angle(&self, name: &str) -> f64 {
        self.axes.iter().find(|a| a.name == name).map_or(0.0, |a| a.degrees)
    }

    /// The axes that change when the machine goes from `prev` to `next` (`None` is every axis at 0),
    /// each with its new angle, in the chain's order. Empty: nothing to write.
    pub fn changes(prev: Option<&Orientation>, next: Option<&Orientation>) -> Vec<TiltAxis> {
        let mut out: Vec<TiltAxis> = Vec::new();
        let mut take = |axis: &TiltAxis, new: f64| {
            if (axis.degrees - new).abs() > 1.0e-6 && !out.iter().any(|a| a.name == axis.name) {
                out.push(TiltAxis { degrees: new, ..axis.clone() });
            }
        };
        if let Some(n) = next {
            for axis in &n.axes {
                take(&TiltAxis { degrees: prev.map_or(0.0, |p| p.angle(&axis.name)), ..axis.clone() }, axis.degrees);
            }
        }
        if let Some(p) = prev {
            for axis in &p.axes {
                take(axis, next.map_or(0.0, |n| n.angle(&axis.name)));
            }
        }
        out
    }

    /// Finite numbers everywhere (a program from outside is checked before it is written).
    pub fn validate(&self) -> Result<()> {
        let finite = self.axes.iter().all(|a| a.degrees.is_finite() && a.direction.iter().all(|v| v.is_finite()))
            && self.tool_axis.iter().chain(self.origin.iter()).chain(self.pivot.iter()).chain(self.frame.iter().flatten()).all(|v| v.is_finite());
        if !finite || self.axes.is_empty() || self.axes.len() > crate::kinematics::MAX_CHAIN {
            return Err(crate::CamError::Unsafe(format!(
                "a tilted work plane has 1 to {} rotary axes and finite numbers",
                crate::kinematics::MAX_CHAIN
            )));
        }
        if self.axes.iter().any(|a| !crate::machine::valid_axis_name(&a.name)) {
            return Err(crate::CamError::Unsafe("a rotary axis is named by one letter that is no other address word".into()));
        }
        Ok(())
    }
}

/// The spindle of a turning operation: constant surface speed (G96) or a fixed speed, and the limit
/// for the first.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LatheSpindle {
    /// Constant surface speed (m/min) when the speed follows the diameter; `None`: the fixed speed
    /// `spindle_rpm` of the operation (and its `Move::Spindle` moves).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub css: Option<f64>,
    /// The highest spindle speed (rev/min) for constant surface speed (G50 or the like).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rpm_limit: Option<f64>,
    /// A driven (live) tool works on the stopped, C-clamped or C-positioned workpiece: how it works. The path of such an operation is not in
    /// `(radius, 0, Z)` but as [`DrivenWork::mode`] says, its feeds are mm per minute, and `Operation::spindle_rpm` is the speed of the tool's own spindle.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub driven: Option<DrivenWork>,
}

/// Where a driven tool works, which sets what the coordinates of its path mean.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DrivenMode {
    /// On the end face: the path is Cartesian in the face plane, `(x, y, z)` in the work coordinates (Z along the axis, out of the face). The control turns
    /// it into X and C (Haas: `G112`), the tool stands parallel to the axis.
    Face,
    /// On the cylinder: the path is `(radius, C angle in degrees, Z)`, the tool stands along the radius, a straight line in it is a straight line on the
    /// unrolled surface (the control interpolates C and Z, and X for the depth).
    Lateral,
    /// On the end face, worked out by SolidCraft: the path is `(radius, C angle in degrees, Z)` like [`DrivenMode::Lateral`], but the tool stands
    /// parallel to the axis. The Cartesian path of the face was turned into a radial and a rotary axis (see [`crate::polar`]), every move a short
    /// straight line in them, so the control needs no polar interpolation of its own. The C angle runs on past a full turn where the path goes round.
    Polar,
}

impl DrivenMode {
    /// Whether the path is `(radius, C degrees, Z)` and not Cartesian: the cylinder's, and the face's once it is turned into polar coordinates.
    pub fn unrolled(self) -> bool {
        matches!(self, DrivenMode::Lateral | DrivenMode::Polar)
    }

    /// The word a post is told.
    pub fn key(self) -> &'static str {
        match self {
            DrivenMode::Face => "face",
            DrivenMode::Lateral => "lateral",
            DrivenMode::Polar => "polar",
        }
    }
}

/// How a driven tool works.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DrivenWork {
    pub mode: DrivenMode,
    /// The tool is held off the axis by this much along Y (mm; [`DrivenMode::Lateral`] only, needs a Y axis); 0 on the axis.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub y_offset: f64,
    /// The diameter of the stock at the surface the C axis feeds at (mm): the control's feed on C moves is taken at this diameter (Haas setting 102).
    pub diameter: f64,
}

fn is_zero(v: &f64) -> bool {
    *v == 0.0
}

impl LatheSpindle {
    /// Fixed spindle speed.
    pub fn fixed() -> LatheSpindle {
        LatheSpindle { css: None, rpm_limit: None, driven: None }
    }

    /// Constant surface speed `speed` (m/min) with a speed limit.
    pub fn css(speed: f64, rpm_limit: Option<f64>) -> LatheSpindle {
        LatheSpindle { css: Some(speed), rpm_limit, driven: None }
    }

    /// A driven tool at work.
    pub fn driven(work: DrivenWork) -> LatheSpindle {
        LatheSpindle { css: None, rpm_limit: None, driven: Some(work) }
    }
}

/// What an operation is made with, the label a post changes its mode by: a mill's tool in a spindle (`Milling`), a turning tool (`Turning`),
/// or a tool that turns by itself and works on the workpiece the C axis holds (`Driven`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OpTechnology {
    Milling,
    Turning,
    Driven,
}

impl OpTechnology {
    pub fn key(self) -> &'static str {
        match self {
            OpTechnology::Milling => "milling",
            OpTechnology::Turning => "turning",
            OpTechnology::Driven => "driven",
        }
    }
}

impl Operation {
    /// The technology the operation is made with.
    pub fn technology(&self) -> OpTechnology {
        match &self.lathe {
            None => OpTechnology::Milling,
            Some(l) if l.driven.is_some() => OpTechnology::Driven,
            Some(_) => OpTechnology::Turning,
        }
    }
}

impl Program {
    /// Whether the program has milling operations together with turning or driven ones: a machine that does both and a post that changes
    /// its mode between them (a lathe's driven tools alone do not make it mixed: they are part of the lathe's own program).
    pub fn mixed(&self) -> bool {
        let milling = self.operations.iter().any(|op| op.technology() == OpTechnology::Milling);
        milling && self.turns()
    }

    /// Whether an operation works in a tilted plane (and so wants a post that sets rotary axes).
    pub fn tilts(&self) -> bool {
        self.operations.iter().any(|op| op.orientation.is_some())
    }

    /// Whether the program has turning operations (and so wants a lathe post).
    pub fn turns(&self) -> bool {
        self.operations.iter().any(|op| op.lathe.is_some())
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Program {
    pub name: String,
    /// A free comment for the program header (the setup's program comment); may be empty.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub comment: String,
    pub operations: Vec<Operation>,
    /// The work coordinate system the program runs in, numbered 1 to 6. Each
    /// backend maps the number to its own convention (a G-code post writes
    /// `G54` to `G59`); left out, the first.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub work_offset: Option<u8>,
    /// The raw part as a box in the program's work coordinates (mm), for a post that declares it to the control's
    /// simulation; `None` when the setup has no stock.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock: Option<StockBounds>,
}

/// The corners of a box (work coordinates, mm): lowest and highest X, Y and Z.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StockBounds {
    pub min: [f64; 3],
    pub max: [f64; 3],
    /// A round bar standing along the work Z axis inside the box: its diameter and middle (X, Y).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cylinder: Option<(f64, [f64; 2])>,
}

/// The machine code a backend wrote for a program: the text plus how it is
/// tagged. Backends that speak a binary language will grow a payload beside
/// the text; consumers that need op-to-line maps for progress will find
/// them here too.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MachineCode {
    /// What language the text speaks, lower-case (`"gcode"`).
    pub format: String,
    /// File extension without the dot.
    pub extension: String,
    /// The machine code text.
    pub text: String,
}

/// A backend that writes machine code for a program. Shaped like raygeo's
/// `Encoder` so the two can converge: the G-code post is today's
/// implementation, and read-back verification stays tied to it (it parses
/// the text it wrote).
pub trait MachineOutput {
    /// The backend's name, as a saved post or driver names it.
    fn name(&self) -> &str;
    /// File extension without the dot.
    fn extension(&self) -> &str;
    /// The machine code for `program`.
    fn encode(&self, program: &Program) -> Result<MachineCode>;
}

impl MachineOutput for Post {
    fn name(&self) -> &str {
        &self.name
    }

    fn extension(&self) -> &str {
        &self.extension
    }

    fn encode(&self, program: &Program) -> Result<MachineCode> {
        Ok(MachineCode { format: "gcode".into(), extension: self.extension.clone(), text: crate::gcode::emit(program, self)? })
    }
}
