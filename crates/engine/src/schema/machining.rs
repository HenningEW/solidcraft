//! Contract and result types for the commands in `cmd/machining.rs`.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use super::types::{AngleExpr, LengthExpr, NumberExpr};

/// The Manufacture ribbon's buttons take no parameters: the app acts on the design and the faces picked.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct ManufactureUiParams {}

/// Headless sessions refuse the Manufacture ribbon's buttons and produce no result.
#[derive(Debug, Serialize, JsonSchema)]
pub struct ManufactureUiResult {}

/// Post a setup's operations to machine code.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PostParams {
    /// The setup whose operations are posted.
    pub setup: String,
    /// A post file: its name in the posts folder (a name reads the `.js` file of that name) or the
    /// path of a `.js` file. The file is read again on every call. The name of a post saved
    /// on the design, or of a declarative engine post (`rs274`), also works.
    /// Default: the post of the setup, else of the setup's machine, else the standard post.
    #[serde(default)]
    pub post: Option<String>,
    /// The folder the post is read from. Default: `posts` in the user's settings folder.
    #[serde(default)]
    pub posts_dir: Option<String>,
    /// The JavaScript text of a custom post. It wins over `post`. The script
    /// runs in a sandbox with fixed limits and no access to files, network or
    /// clock; see the machining-js crate for the API.
    #[serde(default)]
    pub source: Option<String>,
    /// Options of a JavaScript post that override the defaults in its
    /// `post.properties` (an unknown name is an error).
    #[serde(default)]
    pub properties: Option<serde_json::Map<String, serde_json::Value>>,
    /// The program's name or number. Default: the setup's program name, else the setup's name.
    #[serde(default)]
    pub program: Option<String>,
    /// The program's comment for the header. Default: the setup's program comment.
    #[serde(default)]
    pub comment: Option<String>,
}

/// List the post files that can write G-code.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PostsListParams {
    /// The folder to list. Default: `posts` in the user's settings folder; on first use the
    /// posts shipped with SolidCraft are copied there when it holds none.
    #[serde(default)]
    pub posts_dir: Option<String>,
}

/// Read the script of one post.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PostsReadParams {
    /// The post's name, as `machining.posts.list` gives it (the file name without `.js`).
    pub name: String,
    /// The folder the post is in. Default: `posts` in the user's settings folder.
    #[serde(default)]
    pub posts_dir: Option<String>,
}

/// Write the script of a post: a new one, or the new text of an existing one.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PostsSaveParams {
    /// The post's name: letters, digits, `-` and `_`; the file is `<name>.js`.
    pub name: String,
    /// The post script. It must load as a post; a script that does not is refused and no file is written.
    pub source: String,
    /// The folder to write to. Default: `posts` in the user's settings folder.
    #[serde(default)]
    pub posts_dir: Option<String>,
}

/// Delete a post file.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PostsRemoveParams {
    /// The post's name.
    pub name: String,
    /// The folder the post is in. Default: `posts` in the user's settings folder.
    #[serde(default)]
    pub posts_dir: Option<String>,
}

/// One post file.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PostEntry {
    /// The file name without `.js`; what `machining.post` takes as `post`.
    pub name: String,
    pub path: String,
    /// The post's own name (`post.name`).
    pub title: Option<String>,
    /// What the script says about itself (`post.description`).
    pub description: Option<String>,
    /// The file extension of the code it writes.
    pub extension: Option<String>,
    /// Why the script cannot be used, when it cannot be loaded.
    pub error: Option<String>,
}

/// The posts folder and what is in it.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PostsListResult {
    /// The folder the posts were read from.
    pub folder: String,
    pub posts: Vec<PostEntry>,
}

/// Where the machines are: `path` (one list file), else one file `machines/<id>.json` per machine in the
/// user's settings folder.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct MachinesListParams {
    /// A machine list file (`.json`). Default: the per-user list.
    #[serde(default)]
    pub path: Option<String>,
}

/// Which coolants a machine has.
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct CoolantsParams {
    /// Water or emulsion from outside (an older file's `flood`).
    #[serde(default, alias = "flood")]
    pub water: bool,
    /// Water through the spindle (an older file's `through_tool`).
    #[serde(default, alias = "through_tool")]
    pub water_through: bool,
    #[serde(default)]
    pub air: bool,
    #[serde(default)]
    pub air_through: bool,
    #[serde(default)]
    pub high_pressure: bool,
    #[serde(default)]
    pub high_pressure_through: bool,
}

/// The manufacturing technologies a machine supports.
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct TechnologiesParams {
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

/// Add a machine to the list, or replace the one with the same id.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct MachinesSaveParams {
    /// A machine list file (`.json`). Default: the per-user list.
    #[serde(default)]
    pub path: Option<String>,
    /// The machine's key (letters, digits, `-`, `_`). Default: made from the name. A setup
    /// refers to its machine by it.
    #[serde(default)]
    pub id: Option<String>,
    pub name: String,
    #[serde(default)]
    pub description: Option<String>,
    /// The post file's name in the posts folder, used for the machine's program.
    #[serde(default)]
    pub post: Option<String>,
    /// Free text for the controller.
    #[serde(default)]
    pub controller: Option<String>,
    /// Rotary axes besides X, Y, Z: any of `A`, `B`, `C`.
    #[serde(default)]
    pub rotary_axes: Option<Vec<String>>,
    /// Travel in X (mm).
    #[serde(default)]
    pub travel_x: Option<f64>,
    #[serde(default)]
    pub travel_y: Option<f64>,
    #[serde(default)]
    pub travel_z: Option<f64>,
    /// Highest spindle speed (rev/min).
    #[serde(default)]
    pub max_spindle_rpm: Option<f64>,
    /// Fastest cutting feed (mm/min).
    #[serde(default)]
    pub max_feed: Option<f64>,
    /// Rapid traverse (mm/min).
    #[serde(default)]
    pub max_rapid: Option<f64>,
    /// Power the spindle can cut with for long (kW).
    #[serde(default)]
    pub spindle_power: Option<f64>,
    /// How fast the axes speed up (m/s²).
    #[serde(default)]
    pub acceleration: Option<f64>,
    /// Lines (blocks) the control reads ahead, 1 to 100000.
    #[serde(default)]
    pub lookahead: Option<u32>,
    /// Lines per second the control gets through, 1 to 100000: roughing segments are at least the feed over this long.
    #[serde(default)]
    pub block_rate: Option<f64>,
    /// Places in the tool changer; 0 changes tools by hand.
    #[serde(default)]
    pub tool_positions: Option<u32>,
    #[serde(default)]
    pub coolants: Option<CoolantsParams>,
    /// What the machine can do, at least one. Default: milling only.
    #[serde(default)]
    pub technologies: Option<TechnologiesParams>,
    /// What a lathe can do besides turning; only meaningful with `technologies.turning`. Default: none of it.
    #[serde(default)]
    pub lathe: Option<LatheParams>,
    /// What a mill can do with rotary axes (3+2, 4th axis, 5 axes); default none: a 3-axis machine.
    #[serde(default)]
    pub rotary: Option<RotaryParams>,
}

/// The rotary axes of a mill.
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct RotaryParams {
    /// 3+2: the axes are positioned (and clamped) between cuts.
    #[serde(default)]
    pub positioned: bool,
    /// A 4th axis (one rotary axis).
    #[serde(default)]
    pub fourth: bool,
    /// Rotary axes move together with the linear ones (5 axes).
    #[serde(default)]
    pub simultaneous: bool,
    /// The control keeps the tool tip in place while the axes turn (TCP / RTCP).
    #[serde(default)]
    pub tcp: bool,
    /// The control can run a path as a radial and a rotary axis (X/C polar interpolation): operations may ask for polar output.
    #[serde(default)]
    pub polar: bool,
    /// The rotary axes, listed from the workpiece to the tool (table axes first, then head axes).
    #[serde(default)]
    pub axes: Vec<RotaryAxisParams>,
}

/// One rotary axis.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct RotaryAxisParams {
    /// The axis word: one capital letter that is no other address word (A, B, C, E, U, V, W).
    pub name: String,
    /// The direction it turns about, right-handed: `x`, `-x`, `y`, `-y`, `z`, `-z`, or any vector `[x, y, z]`.
    pub direction: serde_json::Value,
    /// `table` (turns the workpiece) or `head` (turns the tool). Default `table`.
    #[serde(default)]
    pub kind: Option<String>,
    /// The axis turns without end: its angles have no limit.
    #[serde(default)]
    pub endless: bool,
    /// Least angle (degrees, default -360).
    #[serde(default)]
    pub min: Option<f64>,
    /// Greatest angle (degrees, default 360).
    #[serde(default)]
    pub max: Option<f64>,
    /// A point on the axis relative to the work zero [x, y, z] (mm), all axes at 0: the axes need not meet.
    #[serde(default)]
    pub offset: Option<[f64; 3]>,
}

/// What a turning machine can do beyond turning itself. Everything is off or unknown unless given.
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct LatheParams {
    /// Tool stations that drive their tool (milling and drilling on the lathe).
    #[serde(default)]
    pub driven_tools: bool,
    /// A C axis: the spindle can be positioned and turned as a rotary axis.
    #[serde(default)]
    pub c_axis: bool,
    /// A Y axis.
    #[serde(default)]
    pub y_axis: bool,
    /// A counter (second) spindle.
    #[serde(default)]
    pub sub_spindle: bool,
    /// A tailstock.
    #[serde(default)]
    pub tailstock: bool,
    /// Constant surface speed.
    #[serde(default)]
    pub constant_surface_speed: bool,
    /// How many turrets (0 to 16).
    #[serde(default)]
    pub turrets: u32,
    /// Stations of each turret (0 to 99).
    #[serde(default)]
    pub stations_per_turret: u32,
    /// Highest speed of the counter spindle (rev/min).
    #[serde(default)]
    pub sub_spindle_max_rpm: Option<f64>,
    /// The speed limit for constant surface speed (rev/min).
    #[serde(default)]
    pub css_rpm_limit: Option<f64>,
    /// Highest speed of a driven tool (rev/min): the limit of milling operations on a lathe.
    #[serde(default)]
    pub driven_max_rpm: Option<f64>,
}

/// Take a machine out of the list.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct MachinesRemoveParams {
    /// A machine list file (`.json`). Default: the per-user list.
    #[serde(default)]
    pub path: Option<String>,
    /// The machine's id.
    pub id: String,
}

/// Update the library copies kept in a setup.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct SetupRefreshParams {
    /// The setup's name.
    pub setup: String,
    /// Update the machine copy (both are updated when neither is given).
    #[serde(default)]
    pub machine: Option<bool>,
    /// Update the material copy.
    #[serde(default)]
    pub material: Option<bool>,
}

/// The machine list.
#[derive(Debug, Serialize, JsonSchema)]
pub struct MachinesResult {
    /// The file read or written.
    pub path: String,
    /// The machines, ordered by name.
    pub machines: Vec<serde_json::Value>,
}

/// The machine code block one posted operation produced, checked against
/// its toolpaths.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PostReadback {
    /// Largest distance between a cutting move as written and as planned (mm).
    pub max_deviation: f64,
    /// How far the post's own precision lets the two differ (mm).
    pub allowed: f64,
    /// Distance at feed as written (mm).
    pub cut_length: f64,
    /// Time at feed as written, dwells included (minutes).
    pub cut_minutes: f64,
    /// Whether the written program stays within the post's precision. `false` too where the program could not be checked (see `checked`).
    pub within: bool,
    /// Whether the code was read back and compared with the toolpaths. `false` for a program that changes between technologies
    /// (milling and turning): the readers know one technology each, so nothing was compared; `unchecked` says why.
    #[serde(default = "checked_default")]
    pub checked: bool,
    /// Why the code was not checked; absent when it was.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub unchecked: Option<String>,
}

fn checked_default() -> bool {
    true
}

/// What `machining.post` returns: the machine code, how it is tagged, and the
/// read-back check that gates it. Always verified: a reply means the code
/// stayed within the post's own precision of the toolpaths.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PostResult {
    /// The machine code language, lower-case (`"gcode"` today).
    pub format: String,
    /// File extension for the code, without the dot.
    pub extension: String,
    /// The machine code text.
    pub code: String,
    /// The post processor that wrote it.
    pub post: String,
    /// How many operations were posted.
    pub operations: u64,
    /// The work coordinate system the program runs in, 1 to 6.
    pub work_offset: u8,
    /// The written code held against the toolpaths it was written from.
    pub readback: PostReadback,
    /// One note per roughing operation that was thinned for the machine's lookahead or block rate;
    /// absent when the machine has neither.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub thinning: Vec<ThinNote>,
    /// Things worth knowing about the program, e.g. an operation asks for a coolant the setup's
    /// machine does not have; absent when there are none.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
}

/// What thinning a roughing path for the machine's lookahead or block rate did to one operation.
#[derive(Debug, Clone, Serialize, JsonSchema)]
pub struct ThinNote {
    /// The operation's name.
    pub operation: String,
    /// Moves (G-code lines of cutting) before and after.
    pub before: u64,
    pub after: u64,
    /// How far the thinned path may be from the planned one (mm): the larger of 0.01 and a tenth of the sideways stock to leave.
    pub tolerance: f64,
    /// The largest distance of a replacement from the planned path (mm).
    pub max_deviation: f64,
    /// Set when windows of the machine's lookahead still span less than the braking distance: the machine may run slower than the feed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub warning: Option<String>,
}

/// Where the tool library file is: `path`, else `machining-tools.json` in the user's settings
/// folder (`SOLIDCRAFT_SETTINGS_DIR` moves it).
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct LibraryListParams {
    /// A library file (`.json`). Default: the per-user library.
    #[serde(default)]
    pub path: Option<String>,
}

/// A tool's cutting data for one material, as its catalogue gives it.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct CuttingPresetParams {
    /// Its name, used once per tool.
    pub name: String,
    /// The `id` of the material in the material library it is for.
    #[serde(default)]
    pub material: Option<String>,
    /// The maker's values for trochoidal milling, used only there.
    #[serde(default)]
    pub trochoidal: Option<bool>,
    /// Cutting speed (m/min).
    #[serde(default)]
    pub cutting_speed: Option<f64>,
    /// Feed per tooth (mm).
    #[serde(default)]
    pub feed_per_tooth: Option<f64>,
    /// Spindle speed (rev/min).
    #[serde(default)]
    pub spindle_rpm: Option<f64>,
    /// Cutting feed (mm/min).
    #[serde(default)]
    pub feed: Option<f64>,
    /// Plunge feed (mm/min).
    #[serde(default)]
    pub plunge_feed: Option<f64>,
    /// Depth per pass (mm).
    #[serde(default)]
    pub stepdown: Option<f64>,
    /// Distance between passes (mm).
    #[serde(default)]
    pub stepover: Option<f64>,
    /// Cutting speed (m/min) for going down into full material. Default: roughing works it out.
    #[serde(default)]
    pub entry_speed: Option<f64>,
    /// Feed per tooth (mm) for going down into full material.
    #[serde(default)]
    pub entry_feed_per_tooth: Option<f64>,
    /// The steepest way down into full material (degrees).
    #[serde(default)]
    pub entry_angle: Option<f64>,
    #[serde(default)]
    pub coolant: Option<serde_json::Value>,
}

/// Where the material library file is: `path`, else `machining-materials.json` in the user's
/// settings folder.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct MaterialsListParams {
    /// A material library file (`.json`). Default: the per-user library.
    #[serde(default)]
    pub path: Option<String>,
}

/// Add a workpiece material to the library, or replace the one with the same id.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct MaterialsSaveParams {
    /// A material library file (`.json`). Default: the per-user library.
    #[serde(default)]
    pub path: Option<String>,
    /// The material's key (letters, digits, `.`, `-`, `_`). Default: made from the name.
    #[serde(default)]
    pub id: Option<String>,
    pub name: String,
    /// Other names it is found by (`1.7225` for `42CrMo4`).
    #[serde(default)]
    pub aliases: Option<Vec<String>>,
    /// `aluminium`, `unalloyed_steel`, `low_alloy_steel`, `stainless_steel` or `other` (default).
    #[serde(default)]
    pub group: Option<String>,
    /// The Brinell hardness (HB) the data is for.
    #[serde(default)]
    pub hardness: Option<f64>,
    /// Specific cutting force kc1.1 (N/mm²). Default: the group's.
    #[serde(default)]
    pub kc1: Option<f64>,
    /// How the specific cutting force grows with thinner chips. Default: the group's.
    #[serde(default)]
    pub mc: Option<f64>,
    /// Trochoidal milling: cutting speed from, to (m/min).
    #[serde(default)]
    pub speed: Option<[f64; 2]>,
    /// Trochoidal milling: feed per tooth from, to (share of the diameter).
    #[serde(default)]
    pub feed_per_tooth: Option<[f64; 2]>,
    /// Trochoidal milling: width of cut from, to (share of the diameter).
    #[serde(default)]
    pub width: Option<[f64; 2]>,
    /// Where the values come from, and remarks.
    #[serde(default)]
    pub notes: Option<String>,
}

/// Take a material out of the library.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct MaterialsRemoveParams {
    /// A material library file (`.json`). Default: the per-user library.
    #[serde(default)]
    pub path: Option<String>,
    /// The material's key.
    pub id: String,
}

/// The materials in the library.
#[derive(Debug, Serialize, JsonSchema)]
pub struct MaterialsResult {
    /// The library file read or written.
    pub path: String,
    /// Each with id, name, aliases, group, hardness, kc1, mc, range and notes.
    pub materials: Vec<serde_json::Value>,
}

/// The holders in the holder library.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HoldersListParams {
    /// A holder library file (`.json`). Default: the per-user library.
    #[serde(default)]
    pub path: Option<String>,
}

/// Add a holder to the library, or replace the one with the same id.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HoldersSaveParams {
    /// A holder library file (`.json`). Default: the per-user library.
    #[serde(default)]
    pub path: Option<String>,
    /// The holder's key (letters, digits, `.`, `-`, `_`). Default: made from the name.
    #[serde(default)]
    pub id: Option<String>,
    pub name: String,
    /// Remarks: what it is for, where its sizes come from.
    #[serde(default)]
    pub notes: Option<String>,
    /// The holder as a setup's `workholding` takes it: `kind`, `end`, `length`, `diameter` (a vise: its width), `depth`, `jaws`,
    /// `jaw_width`, `jaw_height` and `body_length`.
    pub hold: serde_json::Value,
}

/// Take a holder out of the library.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HoldersRemoveParams {
    /// A holder library file (`.json`). Default: the per-user library.
    #[serde(default)]
    pub path: Option<String>,
    /// The holder's id.
    pub id: String,
}

/// The holders in the library.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HoldersResult {
    /// The library file read or written.
    pub path: String,
    /// Each with id, name, notes and hold.
    pub holders: Vec<serde_json::Value>,
}

/// Add a tool to the library, or replace the one with the same number.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct LibrarySaveToolParams {
    /// A library file (`.json`). Default: the per-user library.
    #[serde(default)]
    pub path: Option<String>,
    /// The tool number, 1 to 9999. It names the tool in the library and in the machine's changer.
    pub number: u32,
    /// `flat_endmill` (default), `ball_endmill`, `bull_endmill`, `chamfer_mill`, `face_mill`, `drill`, `spot_drill`, `tap`, `thread_mill`,
    /// `probe` (a touch probe: measures, never cuts), or for the lathe `turning_tool`, `grooving_tool`, `parting_tool` or `thread_turning_tool`.
    #[serde(default)]
    pub kind: Option<String>,
    /// Cutting diameter (mm). Required, except for a turning tool, where it defaults to its shank size.
    #[serde(default)]
    pub diameter: Option<f64>,
    /// Length of the cutting edges (mm). Required, except for a turning tool, where it defaults to its cutting edge length.
    #[serde(default)]
    pub flute_length: Option<f64>,
    #[serde(default)]
    pub description: Option<String>,
    #[serde(default)]
    pub flutes: Option<u32>,
    /// Spindle speed (rev/min) operations start from.
    #[serde(default)]
    pub spindle_rpm: Option<f64>,
    /// Cutting feed (mm/min) operations start from.
    #[serde(default)]
    pub feed: Option<f64>,
    /// Plunge feed (mm/min) operations start from.
    #[serde(default)]
    pub plunge_feed: Option<f64>,
    /// Depth per pass (mm) operations start from.
    #[serde(default)]
    pub stepdown: Option<f64>,
    /// Distance between passes (mm) operations start from.
    #[serde(default)]
    pub stepover: Option<f64>,
    /// Cutting speed at the edge (m/min).
    #[serde(default)]
    pub cutting_speed: Option<f64>,
    /// Feed per tooth (mm).
    #[serde(default)]
    pub feed_per_tooth: Option<f64>,
    /// Cutting speed (m/min) for going down into full material. Default: roughing works it out.
    #[serde(default)]
    pub entry_speed: Option<f64>,
    /// Feed per tooth (mm) for going down into full material.
    #[serde(default)]
    pub entry_feed_per_tooth: Option<f64>,
    /// The steepest way down into full material (degrees).
    #[serde(default)]
    pub entry_angle: Option<f64>,
    /// Whether operations start with coolant on.
    /// The coolant operations start with: `true` (water from outside, or the first kind the machine has), `false` or a kind (water, water_through, air, air_through, high_pressure, high_pressure_through).
    pub coolant: Option<serde_json::Value>,
    /// Overall length from the holder (mm).
    #[serde(default)]
    pub overall_length: Option<f64>,
    /// Shank diameter (mm).
    #[serde(default)]
    pub shank_diameter: Option<f64>,
    /// Corner radius of a bull nose mill (mm).
    #[serde(default)]
    pub corner_radius: Option<f64>,
    /// Full tip angle of a chamfer mill, spot drill or drill (degrees).
    #[serde(default)]
    pub tip_angle: Option<f64>,
    /// Diameter of the flat at the tip of a chamfer mill (mm).
    #[serde(default)]
    pub tip_diameter: Option<f64>,
    /// Thread pitch of a tap, or of the teeth of a thread mill with several (mm).
    #[serde(default)]
    pub pitch: Option<f64>,
    /// Teeth of a thread mill one above the other (1: single point).
    #[serde(default)]
    pub thread_teeth: Option<u32>,
    /// Diameter of the neck above a thread mill's teeth (mm).
    #[serde(default)]
    pub neck_diameter: Option<f64>,
    /// How far the tool reaches from its tip to its shank (mm).
    #[serde(default)]
    pub neck_length: Option<f64>,
    /// How far the tool reaches out of its holder (mm).
    #[serde(default)]
    pub overhang: Option<f64>,
    /// `carbide` or `hss`.
    #[serde(default)]
    pub tool_material: Option<String>,
    /// Cutting data for single materials, besides the general data above.
    #[serde(default)]
    pub presets: Option<Vec<CuttingPresetParams>>,
    /// Where the tool sits on a lathe: the turret and the station in it (1 to 99). Any kind of tool can have a place.
    #[serde(default)]
    pub turret: Option<u32>,
    #[serde(default)]
    pub station: Option<u32>,
    /// A driven (live) tool: a mill or a drill that turns in its turret station, for the `machining.turn.driven.*` operations.
    #[serde(default)]
    pub driven: Option<bool>,
    /// The tool's measured offsets (mm): X as the machine counts it, and Z.
    #[serde(default)]
    pub offset_x: Option<f64>,
    #[serde(default)]
    pub offset_z: Option<f64>,
    /// For a turning tool: `{insert: {code? (ISO 1832, e.g. CNMG120408), shape?, clearance?, tolerance?, edge_length?, thickness?, corner_radius?, material?, coating?, wiper?},
    /// holder: {style?, hand?, approach_angle?, shank_width?, shank_height?, tip_orientation? (1-9), internal?, min_bore?},
    /// groove_width?, thread_profile?}`. What the insert code gives is filled in where it is not typed.
    #[serde(default)]
    pub turning: Option<serde_json::Value>,
}

/// Take a tool out of the library.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct LibraryRemoveToolParams {
    /// A library file (`.json`). Default: the per-user library.
    #[serde(default)]
    pub path: Option<String>,
    /// The number of the tool to remove.
    pub number: u32,
}

/// The library's tools, as `machining.tool.define` takes them.
#[derive(Debug, Serialize, JsonSchema)]
pub struct LibraryResult {
    /// The library file read or written.
    pub path: String,
    /// The tools, ordered by number.
    pub tools: Vec<serde_json::Value>,
}

/// A hole or boss picked for thread milling.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct ThreadPick {
    /// The body it is on.
    pub body: String,
    /// A point on the cylindrical face (model mm).
    #[serde(default)]
    pub at: Option<[f64; 3]>,
    /// The face's name, instead of or besides `at`.
    #[serde(default)]
    pub name: Option<String>,
    /// Holes only: every reachable hole of this diameter too (default true).
    #[serde(default)]
    pub same_diameter: Option<bool>,
}

/// Mill internal threads in picked holes, or external ones on picked bosses.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct ThreadOpParams {
    /// The setup the operation belongs to.
    pub setup: String,
    /// The operation's name; an operation of that name is replaced.
    pub name: String,
    /// The number of a thread mill.
    pub tool: u32,
    /// Internal threads: points on hole walls.
    #[serde(default)]
    pub seeds: Option<Vec<ThreadPick>>,
    /// Internal threads: one point on a hole wall.
    #[serde(default)]
    pub seed: Option<ThreadPick>,
    /// The same as `seeds`.
    #[serde(default)]
    pub faces: Option<Vec<ThreadPick>>,
    /// External threads: the cylindrical faces of bosses.
    #[serde(default)]
    pub bosses: Option<Vec<ThreadPick>>,
    /// Every reachable hole of a picked hole's diameter (default true).
    #[serde(default)]
    pub same_diameter: Option<bool>,
    #[serde(default)]
    pub diameter_tolerance: Option<f64>,
    /// Holes taken out again: the centres of their openings.
    #[serde(default)]
    pub excluded: Option<Vec<[f64; 3]>>,
    /// Holes taken out again, by a point on the wall.
    #[serde(default)]
    pub exclude_seeds: Option<Vec<ThreadPick>>,
    /// Nominal (major) diameter of the thread.
    #[serde(default)]
    pub diameter: Option<LengthExpr>,
    #[serde(default)]
    pub pitch: Option<LengthExpr>,
    /// Length of thread from the top.
    #[serde(default)]
    pub length: Option<LengthExpr>,
    /// `right` or `left`.
    #[serde(default)]
    pub hand: Option<String>,
    #[serde(default)]
    pub climb: Option<bool>,
    /// Radial passes (default 2).
    #[serde(default)]
    pub passes: Option<u32>,
    #[serde(default)]
    pub spring_passes: Option<u32>,
    /// Added to the radial depth.
    #[serde(default)]
    pub allowance: Option<LengthExpr>,
    /// How far outside a boss the lead-in starts.
    #[serde(default)]
    pub lead_clearance: Option<LengthExpr>,
    /// The tilted plane (3+2): `{angles?: {A: degrees}, face?: {body, at, name?}, solution?: 0|1, pivot?: [x, y, z], output?: cartesian|polar, source?}`; null: none; omitted: the setup's default.
    #[serde(default)]
    pub orientation: Option<serde_json::Value>,
    /// The heights and feeds as one object, instead of the fields below.
    #[serde(default)]
    pub cut: Option<serde_json::Map<String, serde_json::Value>>,
    #[serde(default)]
    pub clearance: Option<LengthExpr>,
    #[serde(default)]
    pub retract: Option<LengthExpr>,
    #[serde(default)]
    pub top: Option<LengthExpr>,
    /// Not used: the threads end where the hole or boss says.
    #[serde(default)]
    pub bottom: Option<LengthExpr>,
    #[serde(default)]
    pub clearance_from: Option<serde_json::Value>,
    #[serde(default)]
    pub retract_from: Option<serde_json::Value>,
    #[serde(default)]
    pub top_from: Option<serde_json::Value>,
    #[serde(default)]
    pub bottom_from: Option<serde_json::Value>,
    #[serde(default)]
    pub stepdown: Option<LengthExpr>,
    #[serde(default)]
    pub stay_down: Option<bool>,
    #[serde(default)]
    pub lift_height: Option<LengthExpr>,
    #[serde(default)]
    pub lift_at_feed: Option<bool>,
    /// The window shows every field.
    #[serde(default)]
    pub detail: Option<bool>,
    /// Feed at the cutting edge (mm/min).
    #[serde(default)]
    pub feed: Option<NumberExpr>,
    #[serde(default)]
    pub plunge_feed: Option<NumberExpr>,
    #[serde(default)]
    pub spindle_rpm: Option<f64>,
    /// `true` (water from outside), `false`, or `water`, `water_through`, `air`, `air_through`,
    /// `high_pressure`, `high_pressure_through`. Default: the tool's. A kind the setup's machine does
    /// not have is warned about.
    #[serde(default)]
    pub coolant: Option<serde_json::Value>,
}

/// The operation made.
#[derive(Debug, Serialize, JsonSchema)]
pub struct ThreadOpResult {
    pub setup: String,
    pub operation: String,
    pub warnings: Vec<String>,
}

/// Which side of the contour a turning operation works on.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TurnSideArg {
    Outside,
    Inside,
}

/// Which way the tool travels along the part.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TurnDirectionArg {
    /// Towards the chuck.
    Forward,
    /// Away from the chuck.
    Backward,
}

/// How roughing takes its material off.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TurnStrategyArg {
    Longitudinal,
    ContourParallel,
}

/// What the path does where the insert cannot follow the contour.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TurnReliefArg {
    /// The path follows the contour; the insert may gouge (reported).
    Ignore,
    /// The path follows the insert's limit angles; the rest stays as material.
    Follow,
    /// As `follow`, with a margin angle (`relief_offset`).
    FollowOffset,
}

/// The kind of a lead-in or lead-out.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TurnLeadKindArg {
    Auto,
    None,
    Arc,
    Line,
}

/// A lead-in or lead-out; without a size the planner chooses.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
#[serde(deny_unknown_fields)]
pub struct TurnLeadArg {
    #[serde(default)]
    pub kind: Option<TurnLeadKindArg>,
    /// Radius or length (mm).
    #[serde(default)]
    pub size: Option<LengthExpr>,
}

/// A feed of a section: a value in mm/rev or a percentage of the operation's feed.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum TurnSectionFeedArg {
    Absolute { value: LengthExpr },
    Percent { value: NumberExpr },
}

/// A stretch of the contour with its own direction and/or feed, named by lengths (`from`, `to`),
/// by pieces (`piece_from`, `piece_to`) or by the slope of the contour (`angle_from`, `angle_to`).
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
#[serde(deny_unknown_fields)]
pub struct TurnSectionArg {
    /// Length along the finished contour (mm) where it starts: from the front face towards the chuck.
    #[serde(default)]
    pub from: Option<LengthExpr>,
    #[serde(default)]
    pub to: Option<LengthExpr>,
    /// Pieces of the contour chain (0-based, inclusive).
    #[serde(default)]
    pub piece_from: Option<u32>,
    #[serde(default)]
    pub piece_to: Option<u32>,
    /// Slope of the contour (degrees): 0 along the axis, 90 a wall the tool comes up to.
    #[serde(default)]
    pub angle_from: Option<AngleExpr>,
    #[serde(default)]
    pub angle_to: Option<AngleExpr>,
    #[serde(default)]
    pub direction: Option<TurnDirectionArg>,
    #[serde(default)]
    pub feed: Option<TurnSectionFeedArg>,
}

/// A turning operation: facing, roughing or finishing of the setup's turning profile.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
#[serde(deny_unknown_fields)]
pub struct TurnOpParams {
    /// The setup the operation belongs to.
    pub setup: String,
    /// The operation's name; an operation of that name is replaced.
    pub name: String,
    /// The number of a turning tool (a boring bar for `inside`).
    pub tool: u32,
    #[serde(default)]
    pub side: Option<TurnSideArg>,
    #[serde(default)]
    pub direction: Option<TurnDirectionArg>,
    /// Roughing only: `longitudinal` (default) or `contour_parallel`.
    #[serde(default)]
    pub strategy: Option<TurnStrategyArg>,
    /// Default `follow_offset`.
    #[serde(default)]
    pub relief: Option<TurnReliefArg>,
    /// The margin angle of `follow_offset` (degrees, default 3).
    #[serde(default)]
    pub relief_offset: Option<AngleExpr>,
    /// Depth of a pass (mm); left out: from the insert.
    #[serde(default)]
    pub depth: Option<LengthExpr>,
    /// What is left on the contour across the axis (mm); roughing default 0.3.
    #[serde(default)]
    pub allowance: Option<LengthExpr>,
    /// What is left along the axis (mm); roughing default 0.3.
    #[serde(default)]
    pub allowance_axial: Option<LengthExpr>,
    /// Feed per revolution (mm/rev); left out: from the tool and the material.
    #[serde(default)]
    pub feed: Option<LengthExpr>,
    /// Cutting speed (m/min); left out: from the tool's data for the material.
    #[serde(default)]
    pub speed: Option<NumberExpr>,
    /// A limit of the spindle speed (rev/min) of this operation; the machine's limits hold besides it.
    #[serde(default)]
    pub rpm_limit: Option<NumberExpr>,
    #[serde(default)]
    pub clearance: Option<LengthExpr>,
    #[serde(default)]
    pub retract: Option<LengthExpr>,
    #[serde(default)]
    pub lead_in: Option<TurnLeadArg>,
    #[serde(default)]
    pub lead_out: Option<TurnLeadArg>,
    /// The profile pieces to work on, first and last (inclusive); left out: the whole contour.
    #[serde(default)]
    pub contour: Option<[u32; 2]>,
    #[serde(default)]
    pub sections: Option<Vec<TurnSectionArg>>,
    /// Facing: Z of the face to turn to (default the end of the part).
    #[serde(default)]
    pub face_z: Option<LengthExpr>,
    /// `true|false|water|…`, as for the milling operations.
    #[serde(default)]
    pub coolant: Option<serde_json::Value>,
}

/// What the planner worked out.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnPlanInfo {
    /// Depth of a pass used (mm).
    pub depth: f64,
    /// Feed per revolution of the operation (mm/rev).
    pub feed: f64,
    /// Cutting speed (m/min); constant surface speed when `css`.
    pub speed: f64,
    pub css: bool,
    /// Highest spindle speed (rev/min), where known.
    pub rpm_limit: Option<f64>,
    /// Number of cutting runs.
    pub runs: u32,
    /// The levels of the passes (mm).
    pub levels: Vec<f64>,
    /// Spans of the contour the insert cannot follow: where, how many degrees beyond its limit.
    pub relief: Vec<TurnReliefSpan>,
    /// Length of the contour worked on (mm).
    pub contour_length: f64,
    /// Time at feed and rapid (minutes).
    pub minutes: f64,
}

/// A span of the contour the insert's edges cannot follow.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnReliefSpan {
    pub from: f64,
    pub to: f64,
    pub degrees: f64,
}

/// Whether a groove is cut across the axis or along it.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TurnGrooveOrientationArg {
    /// Into the outside, or into a bore for `side: inside`.
    Radial,
    /// Into the end face.
    Axial,
}

/// What a drill in the spindle does.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TurnDrillKindArg {
    /// Centre or spot drilling: one stroke, a short dwell.
    Centre,
    /// One stroke.
    Drill,
    /// Pecks.
    Deep,
}

/// How a thread is fed in.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TurnThreadInfeedArg {
    /// Straight in: both flanks cut.
    Radial,
    /// Along the flank, less a reserve: one flank cuts.
    Flank,
}

/// Grooving: a radial groove in the outside or a bore, an axial one in the end face. The groove is `from`, `to` and
/// `bottom`, or the pieces of the part's contour that form it (with chamfers and radii).
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
#[serde(deny_unknown_fields)]
pub struct TurnGrooveParams {
    pub setup: String,
    pub name: String,
    /// The number of a grooving tool (a boring bar for `inside`).
    pub tool: u32,
    #[serde(default)]
    pub side: Option<TurnSideArg>,
    #[serde(default)]
    pub orientation: Option<TurnGrooveOrientationArg>,
    /// The pieces of the part's contour that form the groove, first and last (inclusive).
    #[serde(default)]
    pub contour: Option<[u32; 2]>,
    /// The walls: Z of a radial groove, radii of an axial one.
    #[serde(default)]
    pub from: Option<LengthExpr>,
    #[serde(default)]
    pub to: Option<LengthExpr>,
    /// The floor: the diameter of a radial groove, the Z of an axial one's floor.
    #[serde(default)]
    pub bottom: Option<LengthExpr>,
    /// What the roughing leaves on the walls and the floor (mm, default 0.1).
    #[serde(default)]
    pub finish_allowance: Option<LengthExpr>,
    /// The overlap of the plunges of a wide groove (mm, default 0.2).
    #[serde(default)]
    pub overlap: Option<LengthExpr>,
    /// Depth of a peck (mm); 0: none; left out: one and a half times the tool's width.
    #[serde(default)]
    pub peck: Option<LengthExpr>,
    /// How far the tool backs off at a peck (mm, default 0.5).
    #[serde(default)]
    pub chip_retract: Option<LengthExpr>,
    #[serde(default)]
    pub feed: Option<LengthExpr>,
    #[serde(default)]
    pub speed: Option<NumberExpr>,
    /// A limit of the spindle speed (rev/min) of this operation; the machine's limits hold besides it.
    #[serde(default)]
    pub rpm_limit: Option<NumberExpr>,
    #[serde(default)]
    pub clearance: Option<LengthExpr>,
    #[serde(default)]
    pub coolant: Option<serde_json::Value>,
}

/// Parting off.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
#[serde(deny_unknown_fields)]
pub struct TurnPartParams {
    pub setup: String,
    pub name: String,
    /// The number of a parting tool.
    pub tool: u32,
    /// Z of the face the part gets; left out: the part's end towards the chuck.
    #[serde(default)]
    pub z: Option<LengthExpr>,
    /// A 45 degree chamfer on the part's edge (mm).
    #[serde(default)]
    pub chamfer: Option<LengthExpr>,
    /// From this radius on the feed is cut down (mm); left out: the larger of 2 mm and the insert's width.
    #[serde(default)]
    pub slow_from: Option<LengthExpr>,
    /// The feed there, as a percentage of the cutting feed (default 50).
    #[serde(default)]
    pub slow_feed_percent: Option<NumberExpr>,
    /// Stop at this radius and leave a pin that breaks off (mm).
    #[serde(default)]
    pub pin: Option<LengthExpr>,
    #[serde(default)]
    pub feed: Option<LengthExpr>,
    #[serde(default)]
    pub speed: Option<NumberExpr>,
    /// A limit of the spindle speed (rev/min) of this operation; the machine's limits hold besides it.
    #[serde(default)]
    pub rpm_limit: Option<NumberExpr>,
    #[serde(default)]
    pub clearance: Option<LengthExpr>,
    #[serde(default)]
    pub retract: Option<LengthExpr>,
    #[serde(default)]
    pub coolant: Option<serde_json::Value>,
}

/// Drilling along the turning axis.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
#[serde(deny_unknown_fields)]
pub struct TurnDrillParams {
    pub setup: String,
    pub name: String,
    /// The number of a drill or centre drill.
    pub tool: u32,
    #[serde(default)]
    pub kind: Option<TurnDrillKindArg>,
    /// Depth of the full diameter below the start face (mm).
    pub depth: LengthExpr,
    /// Z of the start face; left out: the front of the stock.
    #[serde(default)]
    pub z: Option<LengthExpr>,
    /// Depth of a peck (`deep`; default one diameter).
    #[serde(default)]
    pub peck: Option<LengthExpr>,
    /// Back-off of a chip-breaking peck (mm); left out: the tool goes out to the start after each peck.
    #[serde(default)]
    pub chip_retract: Option<LengthExpr>,
    /// Dwell at the bottom (seconds).
    #[serde(default)]
    pub dwell: Option<NumberExpr>,
    #[serde(default)]
    pub feed: Option<LengthExpr>,
    #[serde(default)]
    pub speed: Option<NumberExpr>,
    #[serde(default)]
    pub clearance: Option<LengthExpr>,
    #[serde(default)]
    pub coolant: Option<serde_json::Value>,
}

/// Thread turning, outside or in a bore.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
#[serde(deny_unknown_fields)]
pub struct TurnThreadParams {
    pub setup: String,
    pub name: String,
    /// The number of a thread turning tool (a boring bar for `inside`).
    pub tool: u32,
    #[serde(default)]
    pub side: Option<TurnSideArg>,
    /// The nominal diameter (mm).
    pub diameter: LengthExpr,
    /// The pitch (mm); left out: the tool's, else the ISO coarse pitch of the diameter.
    #[serde(default)]
    pub pitch: Option<LengthExpr>,
    /// Z where the thread begins at full depth; left out: the front of the stock.
    #[serde(default)]
    pub z: Option<LengthExpr>,
    /// Length of the thread towards the chuck (mm).
    pub length: LengthExpr,
    /// Number of starts (default 1).
    #[serde(default)]
    pub starts: Option<u32>,
    /// Depth of the thread (mm); left out: from the standard profile.
    #[serde(default)]
    pub depth: Option<LengthExpr>,
    #[serde(default)]
    pub infeed: Option<TurnThreadInfeedArg>,
    /// Half the flank angle less this is the angle of the flank infeed (default 1 degree).
    #[serde(default)]
    pub flank_reserve: Option<AngleExpr>,
    /// Number of cutting passes; left out: from the pitch.
    #[serde(default)]
    pub passes: Option<u32>,
    /// Passes at full depth after the last (default 1).
    #[serde(default)]
    pub spring_passes: Option<u32>,
    #[serde(default)]
    pub run_in: Option<LengthExpr>,
    #[serde(default)]
    pub run_out: Option<LengthExpr>,
    /// Spindle speed (rev/min), fixed for the whole thread.
    #[serde(default)]
    pub rpm: Option<NumberExpr>,
    #[serde(default)]
    pub clearance: Option<LengthExpr>,
    #[serde(default)]
    pub coolant: Option<serde_json::Value>,
}

/// The operation made.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnOpResult {
    pub setup: String,
    pub operation: String,
    pub warnings: Vec<String>,
    pub plan: Option<TurnPlanInfo>,
}

/// A place on the end face (work coordinates).
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
#[serde(deny_unknown_fields)]
pub struct DrivenFacePoint {
    pub x: LengthExpr,
    pub y: LengthExpr,
}

/// A place on the unrolled cylinder: Z along the axis and the C angle.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
#[serde(deny_unknown_fields)]
pub struct DrivenLateralPoint {
    pub z: LengthExpr,
    /// The C angle in degrees.
    pub c: AngleExpr,
}

/// Holes on a bolt circle.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
#[serde(deny_unknown_fields)]
pub struct DrivenBoltCircle {
    pub count: NumberExpr,
    /// Diameter of the circle.
    pub pcd: LengthExpr,
    /// Angle of the first hole in degrees (default 0, from +X towards +Y).
    #[serde(default)]
    pub start_angle: Option<AngleExpr>,
    /// Centre of the circle (default the axis).
    #[serde(default)]
    pub center: Option<DrivenFacePoint>,
}

/// The shape milled in the end face.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
#[serde(deny_unknown_fields)]
pub struct DrivenShapeArg {
    /// `circle` (centre, diameter), `rectangle` (centre, width, height, angle) or `polygon` (corners).
    pub shape: DrivenShapeKind,
    #[serde(default)]
    pub center: Option<DrivenFacePoint>,
    #[serde(default)]
    pub diameter: Option<LengthExpr>,
    #[serde(default)]
    pub width: Option<LengthExpr>,
    #[serde(default)]
    pub height: Option<LengthExpr>,
    /// A rectangle's turn about its centre (degrees).
    #[serde(default)]
    pub angle: Option<AngleExpr>,
    #[serde(default)]
    pub corners: Option<Vec<DrivenFacePoint>>,
}

#[derive(Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum DrivenShapeKind {
    Circle,
    Rectangle,
    Polygon,
}

/// A lead-in or lead-out of a face contour.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
#[serde(deny_unknown_fields)]
pub struct DrivenLeadArg {
    /// `none`, `linear` or `arc`.
    #[serde(default)]
    pub kind: Option<DrivenLeadKind>,
    /// An arc's radius or a line's length (default 3 mm).
    #[serde(default)]
    pub size: Option<LengthExpr>,
    #[serde(default)]
    pub extension: Option<LengthExpr>,
}

#[derive(Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum DrivenLeadKind {
    None,
    Linear,
    Arc,
}

#[derive(Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum DrivenSideArg {
    Outside,
    Inside,
    On,
}

/// Drilling or milling with a driven (live) tool on the end face or the cylinder: the parameters of the four
/// `machining.turn.driven.*` commands (which of them each takes is in the command's text).
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
#[serde(deny_unknown_fields)]
pub struct TurnDrivenParams {
    pub setup: String,
    pub name: String,
    /// The number of a driven tool (a drill or a mill defined with `driven: true`).
    pub tool: u32,
    /// Face drilling: the hole positions.
    #[serde(default)]
    pub holes: Option<Vec<DrivenFacePoint>>,
    /// Face drilling: holes on a bolt circle (together with `holes` or alone).
    #[serde(default)]
    pub bolt_circle: Option<DrivenBoltCircle>,
    /// Lateral drilling: the holes (z, C angle); lateral milling: the points of the line (z, C angle), at least two.
    #[serde(default)]
    pub places: Option<Vec<DrivenLateralPoint>>,
    /// Face milling: the shape.
    #[serde(default)]
    pub shape: Option<DrivenShapeArg>,
    /// Depth below the face or the surface (mm).
    pub depth: LengthExpr,
    #[serde(default)]
    pub peck: Option<LengthExpr>,
    #[serde(default)]
    pub dwell: Option<NumberExpr>,
    /// Lateral operations: the tool's line is this far off the axis along Y (needs a Y axis).
    #[serde(default)]
    pub y_offset: Option<LengthExpr>,
    /// Face milling: clear the whole shape.
    #[serde(default)]
    pub pocket: Option<bool>,
    #[serde(default)]
    pub side: Option<DrivenSideArg>,
    #[serde(default)]
    pub stepdown: Option<LengthExpr>,
    #[serde(default)]
    pub stepover: Option<LengthExpr>,
    #[serde(default)]
    pub climb: Option<bool>,
    #[serde(default)]
    pub allowance: Option<LengthExpr>,
    #[serde(default)]
    pub lead_in: Option<DrivenLeadArg>,
    #[serde(default)]
    pub lead_out: Option<DrivenLeadArg>,
    #[serde(default)]
    pub sections: Option<Vec<TurnSectionArg>>,
    /// Cutting feed (mm/min).
    #[serde(default)]
    pub feed: Option<LengthExpr>,
    #[serde(default)]
    pub plunge_feed: Option<LengthExpr>,
    /// The live tool's speed (rev/min).
    #[serde(default)]
    pub speed: Option<NumberExpr>,
    #[serde(default)]
    pub clearance: Option<LengthExpr>,
    #[serde(default)]
    pub retract: Option<LengthExpr>,
    #[serde(default)]
    pub coolant: Option<serde_json::Value>,
}

/// What a driven-tool operation worked out.
#[derive(Debug, Serialize, JsonSchema)]
pub struct DrivenPlanInfo {
    /// `face` or `lateral`.
    pub mode: String,
    /// Holes drilled (0 for milling).
    pub holes: u32,
    /// The live tool's speed (rev/min).
    pub rpm: f64,
    /// Cutting feed (mm/min).
    pub feed: f64,
    /// The depth (mm).
    pub depth: f64,
    /// The tool's offset along Y (mm; 0 on the axis).
    pub y_offset: f64,
    /// Time at feed and rapid (minutes).
    pub minutes: f64,
}

/// The driven-tool operation made.
#[derive(Debug, Serialize, JsonSchema)]
pub struct DrivenOpResult {
    pub setup: String,
    pub operation: String,
    pub warnings: Vec<String>,
    pub plan: DrivenPlanInfo,
}

/// Simulation of the turning operations of a setup on the stock as a solid of revolution.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
#[serde(deny_unknown_fields)]
pub struct TurnSimulateParams {
    /// The setup whose turning operations run in order on its stock.
    pub setup: String,
    /// Stop after this operation (default: all of them).
    #[serde(default)]
    pub until: Option<String>,
    /// Width of a column along the axis (mm); default 0.1, coarser for a very long stock.
    #[serde(default)]
    pub cell: Option<LengthExpr>,
    /// How deep a cutter or holder may stand in material or the chuck before it is a collision (mm, default 0.05).
    #[serde(default)]
    pub tolerance: Option<LengthExpr>,
    /// How far from the allowance or the contour a deviation is reported (mm); default 0.15, never below the column width.
    #[serde(default)]
    pub deviation_tolerance: Option<LengthExpr>,
    /// The material that is meant to be left on the contour (mm). Default: the allowance of the last operation when it is a roughing, else 0.
    #[serde(default)]
    pub allowance: Option<LengthExpr>,
    /// How far an insert holder reaches behind the cutting tip (mm, default 50): an assumption, the tool data has no head geometry.
    #[serde(default)]
    pub holder_length: Option<LengthExpr>,
    /// Most runs of equal columns per operation in the reply (default 300, at most 5000).
    #[serde(default)]
    pub max_runs: Option<u32>,
    /// Give the profile and the runs after every operation (default true); false: only after the last.
    #[serde(default)]
    pub steps: Option<bool>,
}

/// A stretch of the stock with the same rings of material.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnSimRun {
    pub z_from: f64,
    pub z_to: f64,
    /// `[r_in, r_out]` of each ring of material (mm).
    pub rings: Vec<[f64; 2]>,
}

/// One operation of the simulation.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnSimOp {
    pub name: String,
    pub kind: String,
    pub tool: u32,
    /// False when it was not simulated (no path could be planned): `error` says why.
    pub simulated: bool,
    pub error: Option<String>,
    /// Material this operation took (mm^3) and what is left after it.
    pub removed_volume: f64,
    pub volume_after: f64,
    pub collisions: u32,
    /// The outside of the material after the operation as a polyline of `[z, r]` (mm); the bore's as `bore` where there is one.
    pub outline: Vec<[f64; 2]>,
    pub bore: Vec<[f64; 2]>,
    pub runs: Vec<TurnSimRun>,
    pub notes: Vec<String>,
    /// The outline of the cutter as the simulation checks it; none when it was not simulated.
    pub cutter: Option<TurnCutterOutline>,
}

/// The cutter's outline, as offsets `[dr, dz]` (mm) from the programmed point in the machine's `(r, z)`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnCutterOutline {
    /// The cutting body: the insert as far as it is checked, the blade, the drill.
    pub body: Vec<[f64; 2]>,
    /// The holder behind it; empty where it is not described.
    pub holder: Vec<[f64; 2]>,
}

/// A collision of the cutter or the holder.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnSimCollision {
    pub operation: String,
    /// The move of the operation's path (0-based).
    pub move_index: u32,
    /// `rapid_in_material`, `holder_in_material`, `tool_in_grip`, `tool_in_jaws`, `tool_in_chuck_body`,
    /// `holder_in_grip`, `holder_in_jaws` or `holder_in_chuck_body`.
    pub kind: String,
    pub rapid: bool,
    /// The programmed point `[r, z]` (mm).
    pub at: [f64; 2],
    pub depth: f64,
    pub message: String,
}

/// A stretch where the material deviates from the finished contour.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnSimRegion {
    /// `rest` or `overcut`.
    pub kind: String,
    pub z_from: f64,
    pub z_to: f64,
    pub max: f64,
    pub at: [f64; 2],
}

/// The material against the finished contour after the last operation.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnSimDeviation {
    pub allowance: f64,
    pub tolerance: f64,
    pub max_rest: f64,
    pub rest_at: Option<[f64; 2]>,
    pub max_overcut: f64,
    pub overcut_at: Option<[f64; 2]>,
    pub rest_volume: f64,
    pub overcut_volume: f64,
    /// The Z range that was compared, and the stretches left out (clamped, threaded).
    pub compared_z: [f64; 2],
    pub skipped_z: Vec<[f64; 2]>,
    pub regions: Vec<TurnSimRegion>,
    pub regions_truncated: bool,
}

/// What `machining.turn.simulate` found.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnSimulateResult {
    pub setup: String,
    pub cell: f64,
    pub stock_volume: f64,
    pub remaining_volume: f64,
    pub removed_volume: f64,
    /// The stock before the first operation.
    pub stock: TurnSimRun,
    pub operations: Vec<TurnSimOp>,
    pub collisions: Vec<TurnSimCollision>,
    pub collisions_truncated: bool,
    pub deviation: Option<TurnSimDeviation>,
    pub warnings: Vec<String>,
}

#[cfg(test)]
#[path = "machining_tests.rs"]
mod tests;

/// A point on the wall of the hole to start from.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HoleSeed {
    /// The body the hole is in.
    pub body: String,
    /// A point on the hole's wall (model mm), as picked in the view.
    pub at: [f64; 3],
    /// Select every reachable hole with this hole's diameter, not only this one (default true).
    #[serde(default = "yes")]
    pub same_diameter: bool,
}

fn yes() -> bool {
    true
}

/// Find the holes of a setup's model: full cylindrical inner faces, with the counterbore or
/// countersink and the drill point round the same axis counted as part of the hole.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HolesFindParams {
    /// The setup: its tool axis says which holes the tool can reach, its work zero where they are.
    pub setup: String,
    /// Only the holes of this body. Default: the setup's model bodies, else every body.
    #[serde(default)]
    pub body: Option<String>,
    /// A picked hole: every reachable hole with its diameter is marked `selected`.
    #[serde(default)]
    pub seed: Option<HoleSeed>,
    /// More picked holes; the selection is what the operation would drill.
    #[serde(default)]
    pub seeds: Vec<HoleSeed>,
    /// Holes taken out of the selection again: the centre of their opening (model mm).
    #[serde(default)]
    pub excluded: Vec<[f64; 3]>,
    /// Largest difference of diameters still counted the same (mm, default 0.01).
    #[serde(default)]
    pub diameter_tolerance: Option<f64>,
}

/// One hole.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HoleInfo {
    /// The body it is in.
    pub body: String,
    /// The centre of its opening in model coordinates (mm).
    pub position: [f64; 3],
    /// The same point in the setup's work coordinates: X, Y, and Z of the opening.
    pub position_work: [f64; 3],
    /// Unit direction out of the opening, in model coordinates.
    pub axis: [f64; 3],
    /// Diameter of the narrowest full-round bore: the drill's diameter (mm).
    pub diameter: f64,
    /// Depth of the full-diameter bore below the opening (mm).
    pub depth: f64,
    /// Depth including the drill point's cone (mm).
    pub depth_with_tip: f64,
    pub through: bool,
    /// Work Z of the opening, of the bottom (with the point) and of the end of the full bore.
    pub top_z: f64,
    pub bottom_z: f64,
    pub floor_z: f64,
    /// `plain`, `counterbore`, `countersink` or `threaded` (a thread feature sits on the hole).
    pub kind: String,
    /// The thread's designation when `kind` is `threaded`.
    pub thread: Option<String>,
    /// The tool can drill it: its axis is the tool axis, its opening faces the spindle and no body
    /// is above the opening.
    pub reachable: bool,
    /// Why it cannot be reached.
    pub reason: Option<String>,
    /// With a `seed`: the hole has the seed's diameter (and is reachable).
    pub selected: bool,
}

#[derive(Debug, Serialize, JsonSchema)]
pub struct HolesFindResult {
    pub setup: String,
    /// The first seed's diameter, when a seed was given and found.
    pub seed_diameter: Option<f64>,
    pub holes: Vec<HoleInfo>,
}

/// Hide or show a CAM setup or one of its operations in the view.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct VisibilityParams {
    /// The setup. Without `op`, its stock, work zero and all its toolpaths are hidden or shown.
    pub setup: String,
    /// One operation of the setup: only its toolpath is hidden or shown.
    #[serde(default)]
    pub op: Option<String>,
    /// `true` shows, `false` hides. Omitted, the current state flips.
    #[serde(default)]
    pub visible: Option<bool>,
}

/// What `machining.visibility` set.
#[derive(Debug, Serialize, JsonSchema)]
pub struct VisibilityResult {
    pub setup: String,
    pub op: Option<String>,
    /// Whether the setup or operation itself is shown now (an operation of a hidden setup is
    /// still not drawn).
    pub visible: bool,
}

/// Which way an operation moves in the program.
#[derive(Clone, Copy, Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum MoveDirection {
    /// One place earlier.
    Up,
    /// One place later.
    Down,
}

/// Move an operation within its setup's program.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct OpMoveParams {
    pub setup: String,
    /// The operation's name.
    pub name: String,
    /// One place earlier or later. Give this or `to`.
    #[serde(default)]
    pub direction: Option<MoveDirection>,
    /// The operation's new place in the program, counted from 0 (clamped to the last place).
    #[serde(default)]
    pub to: Option<u32>,
}

/// Where the operation is after `machining.op.move`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct OpMoveResult {
    pub setup: String,
    pub name: String,
    /// The place it was at, from 0.
    pub from: u32,
    /// The place it is at now.
    pub to: u32,
}

/// The half section of a turned part: what `machining.turn.profile` reads from the model, the
/// setup's stock and the setup's workholding. Read only.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct TurnProfileParams {
    /// The setup: its work Z axis is the turning axis, its work zero the face.
    pub setup: String,
    /// Only this body. Default: the setup's model bodies, else every body.
    #[serde(default)]
    pub body: Option<String>,
}

/// One line or arc of the profile, in `[r, z]` (mm) of the half section, in the direction of
/// travel with the material on its left.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnSegment {
    /// `line` or `arc`.
    pub kind: String,
    /// `outer` (a wall facing away from the axis), `inner` (a bore wall), `face` (square to the
    /// axis) or `axis` (the axis, where the part is solid on it: not a contour).
    pub role: String,
    pub from: [f64; 2],
    pub to: [f64; 2],
    /// An arc's centre, radius and signed sweep in radians (positive: counter-clockwise in `[r, z]`).
    pub centre: Option<[f64; 2]>,
    pub radius: Option<f64>,
    pub sweep: Option<f64>,
}

/// A closed chain of segments.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnLoop {
    pub segments: Vec<TurnSegment>,
}

/// Size of a profile.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnDimensions {
    pub outer_diameter: f64,
    pub length: f64,
    pub z_min: f64,
    pub z_max: f64,
    /// The smallest bore wall's diameter; none without a bore.
    pub min_inner_diameter: Option<f64>,
}

/// The stock as a profile.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnStock {
    /// `cylinder`, `tube`, `relative_cylinder` (from the setup's stock kinds), or `hull_of_box`
    /// (a box turned about the axis: its farthest corner decides the diameter).
    pub kind: String,
    pub profile: TurnLoop,
    pub dimensions: TurnDimensions,
}

/// A locked zone of the workholding.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnZone {
    /// `grip` (stock inside the holder: no cut), `jaws` (around it) or `body` (behind the stock end).
    pub role: String,
    pub r_min: f64,
    pub r_max: f64,
    pub z_min: f64,
    pub z_max: f64,
}

/// The workholding on the stock.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnClamp {
    pub kind: String,
    pub end: String,
    pub length: f64,
    pub diameter: f64,
    pub body_length: f64,
    /// Everything the holder locks: no cut goes there, and the tool must not touch it.
    pub zones: Vec<TurnZone>,
    /// The stretch of the stock along Z that is free to cut, `[z_min, z_max]`.
    pub free_z: Option<[f64; 2]>,
}

/// A face that is not turned about the work Z axis.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnOffFace {
    pub body: String,
    pub face: usize,
    /// Its least and greatest distance from the axis (mm), sampled.
    pub near: f64,
    pub far: f64,
}

/// The work frame of the setup in model coordinates: the zero and the three axes. The profile's `(r, z)`
/// is a point `o + r * x + z * z` in the half plane at angle 0.
#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnFrame {
    pub o: [f64; 3],
    pub x: [f64; 3],
    pub y: [f64; 3],
    pub z: [f64; 3],
}

#[derive(Debug, Serialize, JsonSchema)]
pub struct TurnProfileResult {
    pub setup: String,
    pub frame: TurnFrame,
    pub bodies: Vec<String>,
    /// Whether the part is a solid of revolution about the work Z axis.
    pub symmetric: bool,
    /// `section` (the exact lines and arcs of the faces) or `hull` (the farthest corner of the
    /// part's box turned about the axis, when the faces make no closed profile).
    pub profile_from: String,
    /// The profile: closed loops, the widest first. Empty when there is none.
    pub profile: Vec<TurnLoop>,
    pub dimensions: Option<TurnDimensions>,
    pub stock: Option<TurnStock>,
    pub clamp: Option<TurnClamp>,
    /// Faces that are not turned about the axis, with how far from it they reach.
    pub off_axis_faces: Vec<TurnOffFace>,
    pub warnings: Vec<String>,
}

/// The rotary angles that turn the tool along the outward normal of a face of the part.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct OrientationFromFaceParams {
    /// The setup whose machine and work frame the angles are for.
    pub setup: String,
    /// The body the face belongs to.
    pub body: String,
    /// A point on the face (model coordinates, mm).
    pub at: [f64; 3],
    /// The face's persistent name (found from `at` when omitted).
    #[serde(default)]
    pub name: Option<String>,
    /// Axes held at an angle while the others turn to the face, `{"C": 90}` (degrees): needed when the machine has more
    /// than two rotary axes, as at most two can turn freely.
    #[serde(default)]
    pub fixed: Option<std::collections::BTreeMap<String, f64>>,
}

/// What the rotary axes must do to face the tool along a face's normal.
#[derive(Debug, Serialize, JsonSchema)]
pub struct OrientationFromFaceResult {
    /// The face as an operation stores it (`{body, name, at}`).
    pub face: serde_json::Value,
    /// The face's outward normal in model coordinates.
    pub normal: [f64; 3],
    /// The same in the setup's work coordinates.
    pub normal_in_setup: [f64; 3],
    /// The ways to reach it: `{angles: [{axis, degrees}], within_limits, singular}`; empty when there is none or the setup's
    /// machine has no rotary axes (then `note` says why).
    pub solutions: Vec<serde_json::Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub at: Option<[f64; 3]>,
}
