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

impl Program {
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
