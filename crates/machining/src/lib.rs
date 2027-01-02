//! Manufacturing (CAM) foundation for SolidCraft: cutting tools, toolpaths, 2D contour and
//! pocket milling of planar regions, machine code through declarative post processors (G-code
//! today), and a reader that checks what was written against the toolpaths it was written from.
//!
//! Everything here works in a setup's work coordinates: millimetres, tool axis along +Z, feeds
//! in mm/min. The crate knows nothing of documents or the B-rep kernel; the engine hands it
//! regions.
//!
//! raygeo is the motion authority: it plans and generates every cut, walks the requested cut
//! direction, feeds the moves, and links its passes machinist-readably (SafeZ travel). This
//! crate prepares the regions, verifies every path on its own terms, and owns the machine
//! output: a format-tagged [`program`] behind a [`MachineOutput`] seam, with the G-code post
//! as its first backend. Its own exact line-and-arc offsetting survives as the oracle: the
//! translator clamps clearing moves against it, and it prepares the stock to leave.
#![deny(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::unimplemented, clippy::todo, clippy::unreachable)]
#![forbid(unsafe_code)]

mod arcfit;
mod auto;
mod chain;
mod chamfer;
mod check;
mod chipfeed;
mod clear;
mod coolant;
mod cutting;
mod cycle;
mod dexel;
mod drill;
mod entry;
mod face;
mod field;
mod gcode;
mod gcode_turn;
pub mod kinematics;
mod lead;
mod library;
mod limit;
mod link;
mod load;
mod machine;
mod material;
mod measure;
pub mod mill_turn;
mod offset;
mod ops;
mod parallel;
mod params;
mod passes;
mod path;
mod piece;
mod planner;
pub mod polar;
mod post;
mod program;
pub mod progress;
mod readback;
mod rough;
mod rough_link;
pub mod section_feed;
pub mod silhouette;
mod skeleton;
mod stiffness;
mod thin;
mod thread;
mod tool;
mod trochoid;
mod turn_drill;
pub mod turn_driven;
mod turn_geom;
pub mod turn_groove;
mod turn_pen;
mod turn_plan;
pub mod turn_profile;
mod turn_relief;
pub mod turn_thread;
pub mod turn_tool;
pub mod turning;
pub mod workholding;

pub use auto::{AutoData, AutoNote, MachineLimits, Typed, rough_data, rough_stepdown};
pub use chain::{Chain, contour_chains};
pub use chamfer::{ChamferPlan, chamfer, plan as chamfer_plan};
pub use check::{verify, verify_linked, verify_proven};
pub use chipfeed::{ChipFeed, ChipFeeds, MOST_FASTER};
pub use clear::{ClearParams, Cleared, Strategy, clear};
pub use coolant::{Coolant, Coolants};
pub use cutting::{Cutting, chip_thickness, feed_for_chip, feed_for_roughness, roughness_of_feed, solve};
pub use cycle::{CHIP_RETRACT, Cycle, CycleKind, PECK_CLEARANCE, expand as expand_cycle};
pub use dexel::{Band, Collision, DexelError, Dexels, MAX_COLUMNS, SimReport, SurfaceMesh, ToolShape};
pub use drill::{check_tool as check_drill_tool, drill, hole_depth, tip_length, tool_warning as drill_tool_warning};
pub use entry::{Entry, EntryKind};
pub use face::face;
pub use field::{Field, Removal};
pub use gcode::{emit, parse, work_offset_code};
pub use gcode_turn::{Spin, TurnRead, parse_turn};
pub use library::{LIBRARY_FORMAT, MAX_LIBRARY_TOOLS, ToolLibrary};
pub use limit::{Gate, Limit, ToolPosition, Trimmed, trim as trim_to_limit};
pub use load::{LoadReport, deepest_engagement, engagement_for, feed_factor, mean_chip, overload};
pub use machine::{
    AxisDirection, LatheCaps, MACHINES_FORMAT, MAX_MACHINES, MAX_ROTARY_AXES, MAX_STATIONS, MAX_TURRETS, Machine, MachineLibrary, RotaryAxis,
    RotaryCaps, RotaryKind, Technologies, valid_axis_name, valid_key,
};
pub use material::{CuttingRange, MATERIALS_FORMAT, MAX_MATERIALS, Material, MaterialGroup, MaterialLibrary, Start, valid_material_id};
pub use measure::{MeasureKind, MeasureParams, MeasureTarget, ToolValue};
pub use offset::offset_regions;
pub use ops::{Planned, adaptive, adaptive_outside, contour, contour_notes, pocket, pocket_outside};
pub use params::{
    AdaptiveParams, ChamferParams, Compensation, ContourOptions, ContourParams, Cut, DepthMode, DrillHole, DrillParams, FaceParams, FaceStrategy,
    Feeds, Heights, Lead, LeadKind, Linking, PathSide, PocketParams, Side, SidePasses,
};
pub use path::{CompMode, Move, PathStats, Toolpath, arc_sweep, arc_sweep_xz};
pub use post::{CommentStyle, LathePost, LineNumbers, LiveCodes, Post, RotaryPost, Units};
pub use program::{
    DrivenMode, DrivenWork, LatheSpindle, MachineCode, MachineOutput, OpTechnology, Operation, Orientation, PathOutput, Program, StockBounds,
    TiltAxis,
};
pub use readback::{Readback, allowed_deviation, readback, turn_mismatches};
pub use rough::{RoughLevel, Roughed, rough};
pub use stiffness::{CORE, MAX_DEFLECTION, ROUGH_DEFLECTION, ToolMaterial, bending_length, core_moment, deflection, force_limit, stiffness};
pub use thin::{ThinLimits, Thinned, thin_path};
pub use thread::{ISO_COARSE, ThreadParams, ThreadTarget, iso_coarse_pitch, minor_external, minor_internal, teeth_of, thread_mill};
pub use tool::{CuttingPreset, MAX_PRESETS, Tool, ToolKind};

#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum CamError {
    #[error("invalid value: {0}")]
    Invalid(String),
    #[error("not supported yet: {0}")]
    Unsupported(String),
    #[error("too large: {0}")]
    TooLarge(String),
    /// There is no way down into the material at this point (seen from above): the area is left and reported.
    #[error("there is no room to wind down into the material near X{0:.0} Y{1:.0}")]
    NoRoom(f64, f64),
    /// A toolpath that breaks a safety rule (a rapid through material, a cut below the
    /// bottom). Operations check their own output, so this reports a defect rather than bad input.
    #[error("unsafe toolpath: {0}")]
    Unsafe(String),
    #[error("G-code line {0}: {1}")]
    Parse(usize, String),
}

pub type Result<T> = std::result::Result<T, CamError>;

pub(crate) fn invalid<T>(why: impl Into<String>) -> Result<T> {
    Err(CamError::Invalid(why.into()))
}

#[cfg(test)]
mod tests;

pub use turn_drill::{DrillKind as TurnDrillKind, DrillParams as TurnDrillParams, DrillRequest as TurnDrillRequest, plan_drill as plan_turn_drill};
pub use turn_groove::{GrooveParams, GrooveRequest, PartParams, PartRequest, columns as groove_columns, plan_groove, plan_part};
pub use turn_pen::Base as TurnBase;
pub use turn_plan::{Dir, RoughStrategy, Section, SectionFeed, SectionRange, TurnKind, TurnParams, TurnPlan, TurnRequest, plan as plan_turning};
pub use turn_relief::{Kind as ReliefKind, Relief, ReliefNote};
pub use turn_thread::{
    Infeed as ThreadInfeed, ThreadParams as TurnThreadParams, ThreadRequest as TurnThreadRequest, bore_for as thread_bore, core_of as thread_core,
    iso_depth as thread_iso_depth, pass_depths as thread_pass_depths, plan_thread as plan_turn_thread,
};

#[cfg(test)]
mod turn_driven_tests;
#[cfg(test)]
mod turn_sim;
pub mod turn_simulate;
#[cfg(test)]
mod turn_tests;
