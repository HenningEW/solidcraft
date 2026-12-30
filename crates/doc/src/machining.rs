//! CAM setups persisted on the design: tools, setups and 2D milling operations.
//! Toolpaths are never stored; they are computed when posting (`machining.post`).
//!
//! Operation geometry is a sketch profile or a planar face (resolved when posting), not a
//! copied polygon, so toolpaths follow the design. Depths, feeds and stepdowns are [`Expr`]
//! values, mapped onto `solidcraft-machining` only at post time.

use cad_values::{Loop2, Region2, Vec2, Vec3};
use serde::{Deserialize, Serialize};
use solidcraft_geom::prelude::*;
use solidcraft_machining::{Machine, Material, Post, Tool, workholding::Workholding};

use crate::{DocError, Expr, ProfileSel, Result};

/// Most tools in one design.
pub const MAX_TOOLS: usize = 256;
/// Most setups in one design.
pub const MAX_SETUPS: usize = 64;
/// Most operations in one setup.
pub const MAX_OPS: usize = 256;
/// Most vertices on one polygon loop.
pub const MAX_LOOP_POINTS: usize = 10_000;
/// Most holes in one region.
pub const MAX_HOLES: usize = 1_000;
/// Most regions in one operation.
pub const MAX_REGIONS: usize = 256;

/// The design's CAM data: tools, setups and optional named posts.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CamSettings {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tools: Vec<Tool>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub setups: Vec<CamSetup>,
    /// Named posts saved with the design. Absent means the built-in RS-274 post at post time.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub posts: Vec<Post>,
    /// Setups and operations whose toolpaths the view does not draw (their eye in the Browser).
    /// A setup's entry also hides its stock and work zero.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub hidden: Vec<CamHidden>,
}

/// A setup (`op` absent) or one of its operations hidden in the view.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CamHidden {
    pub setup: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub op: Option<String>,
}

impl CamSettings {
    pub fn is_empty(&self) -> bool {
        self.tools.is_empty() && self.setups.is_empty() && self.posts.is_empty() && self.hidden.is_empty()
    }

    /// Is the setup itself shown (its stock, work zero and, unless hidden singly, its toolpaths)?
    pub fn setup_shown(&self, setup: &str) -> bool {
        !self.hidden.iter().any(|h| h.op.is_none() && h.setup == setup)
    }

    /// Are the toolpaths of operation `op` of `setup` drawn? A hidden setup draws none.
    pub fn op_shown(&self, setup: &str, op: &str) -> bool {
        self.setup_shown(setup) && !self.hidden.iter().any(|h| h.setup == setup && h.op.as_deref() == Some(op))
    }

    /// Hide or show a setup (`op` None) or one of its operations. Returns whether it changed.
    pub fn set_shown(&mut self, setup: &str, op: Option<&str>, shown: bool) -> bool {
        let at = self.hidden.iter().position(|h| h.setup == setup && h.op.as_deref() == op);
        match (at, shown) {
            (Some(i), true) => {
                self.hidden.remove(i);
                true
            }
            (None, false) => {
                self.hidden.push(CamHidden { setup: setup.to_owned(), op: op.map(str::to_owned) });
                true
            }
            _ => false,
        }
    }

    /// Forget the hidden entries of a removed setup (`op` None) or operation.
    pub fn forget_hidden(&mut self, setup: &str, op: Option<&str>) {
        self.hidden.retain(|h| h.setup != setup || (op.is_some() && h.op.as_deref() != op));
    }

    pub fn tool(&self, number: u32) -> Option<&Tool> {
        self.tools.iter().find(|t| t.number == number)
    }

    pub fn setup(&self, name: &str) -> Option<&CamSetup> {
        self.setups.iter().find(|s| s.name == name)
    }

    pub fn setup_mut(&mut self, name: &str) -> Option<&mut CamSetup> {
        self.setups.iter_mut().find(|s| s.name == name)
    }

    pub fn post(&self, name: &str) -> Option<&Post> {
        self.posts.iter().find(|p| p.name == name)
    }

    /// Next unused `Setup 1`, `Setup 2`, … so a ribbon click can create a setup without typing.
    pub fn unused_setup_name(&self) -> String {
        for i in 1..=MAX_SETUPS {
            let name = format!("Setup {i}");
            if self.setup(&name).is_none() {
                return name;
            }
        }
        "Setup".into()
    }
}

/// One machining setup: ISO 841 work frame, RS-274 work offset, optional stock, and operations.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamSetup {
    pub name: String,
    /// Work offset 1…6 (`G54`…`G59`).
    #[serde(default = "one")]
    pub work_offset: u8,
    /// Programmed +Z (spindle) in model coordinates. Default `[0, 0, 1]`.
    #[serde(default = "tool_axis_z", skip_serializing_if = "is_tool_axis_z")]
    pub tool_axis: [f64; 3],
    /// Optional programmed +X in model coordinates. Omitted, derived from [`Self::tool_axis`].
    /// Must be square to the tool axis. Y is tool_axis × x_axis.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub x_axis: Option<[f64; 3]>,
    /// Part zero in model coordinates (mm). Default origin.
    #[serde(default, skip_serializing_if = "is_origin")]
    pub work_origin: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock: Option<StockBox>,
    /// Stock definition from the Setup dialog (relative box, cylinder, …).
    #[serde(default, skip_serializing_if = "is_default_stock")]
    pub stock_spec: CamStock,
    /// Right-handed work frame. `work_origin` / `tool_axis` / `x_axis` stay the post-time ISO 841 copy.
    #[serde(default, skip_serializing_if = "is_default_wcs")]
    pub wcs: WorkCoordinateSystem,
    #[serde(default)]
    pub wcs_orientation: WcsOrientationMode,
    #[serde(default)]
    pub wcs_origin_mode: WcsOriginMode,
    #[serde(default)]
    pub box_point: BoxPoint,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub flip_z: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub flip_x: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub flip_y: bool,
    /// The picks that orient the work frame (with the `ZAndX`, `ZAndY` and `XAndY` orientations):
    /// re-resolved against the model whenever the setup is used. With such an orientation `stock`
    /// is a box in work coordinates relative to the zero.
    #[serde(default, skip_serializing_if = "WcsPicks::is_empty")]
    pub wcs_picks: WcsPicks,
    /// Bodies that define this setup's work area. Empty is not a valid "machine everything".
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub model_bodies: Vec<String>,
    #[serde(default)]
    pub operation_type: SetupOperationType,
    #[serde(default, skip_serializing_if = "is_default_post_opts")]
    pub post_opts: SetupPostOpts,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub machine: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub post: Option<String>,
    /// The workpiece's material, a copy of the material library's. Absent: the library's material the
    /// design gives the setup's bodies.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<Material>,
    /// The workpiece's Brinell hardness (HB). Absent: the one the material's cutting data is for.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hardness: Option<f64>,
    /// The machine the setup was worked out with, a copy of the machine list's entry (axes, travel,
    /// spindle, feed, lookahead and block rate). Calculation uses this copy, not the list, so the
    /// design gives the same result on a computer that lacks the machine. Absent in older designs
    /// (then the list's entry is used) and when the list had none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub machine_data: Option<Machine>,
    /// Where `machine_data` came from. Written only when not the library.
    #[serde(default, skip_serializing_if = "DataSource::is_library")]
    pub machine_source: DataSource,
    /// Where `material` came from. Written only when not the library.
    #[serde(default, skip_serializing_if = "DataSource::is_library")]
    pub material_source: DataSource,
    /// How the workpiece is held (chuck, collet, center, vise): the clamped end and length, and the
    /// holder's diameter. The same for every technology. Absent: not described.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub workholding: Option<Workholding>,
    /// The tilted work plane (3+2) the milling operations of this setup start from when they name none of their
    /// own. Absent: the setup's own plane.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub default_orientation: Option<CamOrientation>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub operations: Vec<CamOperation>,
}

/// Where the copy of a library entry in a setup comes from: a library (a later shared or cloud one
/// would be named here too) or the design itself (made or changed in the file).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DataSource {
    #[default]
    Library,
    File,
}

impl DataSource {
    pub fn is_library(&self) -> bool {
        *self == DataSource::Library
    }
}

fn one() -> u8 {
    1
}

fn tool_axis_z() -> [f64; 3] {
    [0.0, 0.0, 1.0]
}

fn is_tool_axis_z(v: &[f64; 3]) -> bool {
    *v == [0.0, 0.0, 1.0]
}

fn is_origin(v: &[f64; 3]) -> bool {
    *v == [0.0, 0.0, 0.0]
}

fn profile_all() -> ProfileSel {
    ProfileSel::All
}

impl CamSetup {
    pub fn new(name: impl Into<String>) -> CamSetup {
        CamSetup {
            name: name.into(),
            work_offset: 1,
            tool_axis: [0.0, 0.0, 1.0],
            x_axis: None,
            work_origin: [0.0, 0.0, 0.0],
            stock: None,
            stock_spec: CamStock::default(),
            wcs: WorkCoordinateSystem::default(),
            wcs_orientation: WcsOrientationMode::default(),
            wcs_origin_mode: WcsOriginMode::SelectedPoint,
            box_point: BoxPoint::default(),
            flip_z: false,
            flip_x: false,
            flip_y: false,
            wcs_picks: WcsPicks::default(),
            model_bodies: Vec::new(),
            operation_type: SetupOperationType::Milling,
            post_opts: SetupPostOpts::default(),
            machine: None,
            post: None,
            material: None,
            hardness: None,
            machine_data: None,
            machine_source: DataSource::Library,
            material_source: DataSource::Library,
            workholding: None,
            default_orientation: None,
            operations: Vec::new(),
        }
    }

    pub fn validate(&self) -> Result<()> {
        if self.name.is_empty() || self.name.len() > 128 {
            return Err(DocError::Invalid("a CAM setup name must be 1 to 128 characters".into()));
        }
        if !(1..=6).contains(&self.work_offset) {
            return Err(DocError::Invalid("the zero point must be 1 to 6".into()));
        }
        if self.tool_axis.iter().any(|x| !x.is_finite()) || self.tool_axis == [0.0, 0.0, 0.0] {
            return Err(DocError::Invalid("the tool axis must be a finite non-zero vector".into()));
        }
        if self.work_origin.iter().any(|x| !x.is_finite() || x.abs() > 1.0e6) {
            return Err(DocError::Invalid("the work origin must be finite and within 1e6 mm".into()));
        }
        if let Some(x) = self.x_axis {
            if x.iter().any(|v| !v.is_finite()) || x == [0.0, 0.0, 0.0] {
                return Err(DocError::Invalid("the X axis must be a finite non-zero vector".into()));
            }
            let z = self.tool_axis_vec();
            let xv = Vec3::new(x[0], x[1], x[2]);
            let zlen = (z.x * z.x + z.y * z.y + z.z * z.z).sqrt();
            let xlen = (xv.x * xv.x + xv.y * xv.y + xv.z * xv.z).sqrt();
            if zlen > 0.0 && xlen > 0.0 && (z.dot(xv) / (zlen * xlen)).abs() > 1e-6 {
                return Err(DocError::Invalid("the X axis must be square to the tool axis".into()));
            }
        }
        if self.operations.len() > MAX_OPS {
            return Err(DocError::Invalid(format!("a CAM setup has at most {MAX_OPS} operations")));
        }
        if let Some(material) = &self.material {
            material.validate().map_err(|e| DocError::Invalid(e.to_string()))?;
        }
        if let Some(machine) = &self.machine_data {
            machine.validate().map_err(|e| DocError::Invalid(e.to_string()))?;
        }
        if self.hardness.is_some_and(|h| !(10.0..=1000.0).contains(&h)) {
            return Err(DocError::Invalid("the workpiece hardness must be 10 to 1000 HB".into()));
        }
        if self.model_bodies.len() > 256 {
            return Err(DocError::Invalid("a CAM setup has at most 256 model bodies".into()));
        }
        if let Some(stock) = &self.stock {
            stock.validate()?;
        }
        self.stock_spec.validate()?;
        if let Some(hold) = &self.workholding {
            hold.validate().map_err(|e| DocError::Invalid(e.to_string()))?;
        }
        self.wcs.validate()?;
        if let Some(o) = &self.default_orientation {
            o.validate()?;
        }
        for op in &self.operations {
            op.validate()?;
        }
        Ok(())
    }

    pub fn tool_axis_vec(&self) -> Vec3 {
        Vec3::new(self.tool_axis[0], self.tool_axis[1], self.tool_axis[2])
    }

    pub fn work_origin_vec(&self) -> Vec3 {
        Vec3::new(self.work_origin[0], self.work_origin[1], self.work_origin[2])
    }
}

/// Axis-aligned stock box in work coordinates (mm).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StockBox {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

/// How relative-box stock offsets are applied.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StockOffsetMode {
    #[default]
    NoAdditional,
    SidesAndTopBottom,
    AllSides,
}

impl StockOffsetMode {
    pub fn label(self) -> &'static str {
        match self {
            StockOffsetMode::NoAdditional => "No additional stock",
            StockOffsetMode::SidesAndTopBottom => "Add stock to sides and top-bottom",
            StockOffsetMode::AllSides => "Add stock to all sides",
        }
    }
}

fn no_offset(offset: &[f64; 3]) -> bool {
    offset.iter().all(|v| *v == 0.0)
}

/// The raw material for a setup (Setup → Stock).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum CamStock {
    Box {
        width: f64,
        depth: f64,
        height: f64,
        /// Where the box lies against the part, in work X, Y and Z: `[0, 0, 0]` centres it on the part's
        /// extent in X and Y with its bottom at the part's lowest point. Designs saved before have none.
        #[serde(default, skip_serializing_if = "no_offset")]
        offset: [f64; 3],
    },
    RelativeBox {
        mode: StockOffsetMode,
        side_offset: f64,
        top_offset: f64,
        bottom_offset: f64,
        round_up: f64,
        #[serde(default)]
        ground_at_model_origin: bool,
    },
    Cylinder {
        diameter: f64,
        height: f64,
    },
    RelativeCylinder {
        radial_offset: f64,
        front_offset: f64,
        back_offset: f64,
        round_up: f64,
    },
    Tube {
        outer_diameter: f64,
        inner_diameter: f64,
        height: f64,
    },
    FromPreceding {
        continue_rest: bool,
    },
    FromSolid {
        body: String,
    },
}

impl Default for CamStock {
    fn default() -> Self {
        Self::RelativeBox {
            mode: StockOffsetMode::NoAdditional,
            side_offset: 0.0,
            top_offset: 0.0,
            bottom_offset: 0.0,
            round_up: 0.0,
            ground_at_model_origin: false,
        }
    }
}

impl CamStock {
    pub fn mode_label(&self) -> &'static str {
        match self {
            CamStock::Box { .. } => "Fixed size box",
            CamStock::RelativeBox { .. } => "Relative size box",
            CamStock::Cylinder { .. } => "Fixed size cylinder",
            CamStock::RelativeCylinder { .. } => "Relative size cylinder",
            CamStock::Tube { .. } => "Fixed size tube",
            CamStock::FromPreceding { .. } => "From preceding setup",
            CamStock::FromSolid { .. } => "From solid",
        }
    }

    pub fn validate(&self) -> Result<()> {
        let ok = |n: f64| n.is_finite() && (0.0..=1.0e6).contains(&n);
        match self {
            CamStock::Box { width, depth, height, offset }
                if offset.iter().all(|v| v.is_finite() && v.abs() <= 1.0e6)
                    && ok(*width)
                    && *width > 0.0
                    && ok(*depth)
                    && *depth > 0.0
                    && ok(*height)
                    && *height > 0.0 =>
            {
                Ok(())
            }
            CamStock::RelativeBox { side_offset, top_offset, bottom_offset, round_up, .. }
                if ok(*side_offset) && ok(*top_offset) && ok(*bottom_offset) && ok(*round_up) =>
            {
                Ok(())
            }
            CamStock::Cylinder { diameter, height } if ok(*diameter) && *diameter > 0.0 && ok(*height) && *height > 0.0 => Ok(()),
            CamStock::RelativeCylinder { radial_offset, front_offset, back_offset, round_up }
                if ok(*radial_offset) && ok(*front_offset) && ok(*back_offset) && ok(*round_up) =>
            {
                Ok(())
            }
            CamStock::Tube { outer_diameter, inner_diameter, height }
                if ok(*outer_diameter)
                    && *outer_diameter > 0.0
                    && ok(*inner_diameter)
                    && *inner_diameter < *outer_diameter
                    && ok(*height)
                    && *height > 0.0 =>
            {
                Ok(())
            }
            CamStock::FromPreceding { .. } => Ok(()),
            CamStock::FromSolid { body } if body.len() <= 128 => Ok(()),
            _ => Err(DocError::Invalid("stock sizes must be finite and non-negative".into())),
        }
    }
}

fn is_default_stock(stock: &CamStock) -> bool {
    *stock == CamStock::default()
}

/// How the WCS axes are chosen.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WcsOrientationMode {
    #[default]
    ModelOrientation,
    ZAndX,
    ZAndY,
    XAndY,
    CoordinateSystem,
}

impl WcsOrientationMode {
    /// The orientations that take their axes from picks on the model.
    pub fn from_picks(self) -> bool {
        matches!(self, WcsOrientationMode::ZAndX | WcsOrientationMode::ZAndY | WcsOrientationMode::XAndY)
    }

    pub fn label(self) -> &'static str {
        match self {
            WcsOrientationMode::ModelOrientation => "Model orientation",
            WcsOrientationMode::ZAndX => "Select Z axis/plane & X axis",
            WcsOrientationMode::ZAndY => "Select Z axis/plane & Y axis",
            WcsOrientationMode::XAndY => "Select X & Y axes",
            WcsOrientationMode::CoordinateSystem => "Select coordinate system",
        }
    }
}

/// How part zero is located.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WcsOriginMode {
    #[default]
    ModelOrigin,
    SelectedPoint,
    StockBoxPoint,
    ModelBoxPoint,
}

impl WcsOriginMode {
    pub fn label(self) -> &'static str {
        match self {
            WcsOriginMode::ModelOrigin => "Model origin",
            WcsOriginMode::SelectedPoint => "Selected point",
            WcsOriginMode::StockBoxPoint => "Stock box point",
            WcsOriginMode::ModelBoxPoint => "Model box point",
        }
    }
}

/// Axis reference on a stock/model box.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BoxAxisRef {
    #[default]
    Negative,
    Center,
    Positive,
}

impl BoxAxisRef {
    pub fn label(self) -> &'static str {
        match self {
            BoxAxisRef::Negative => "−",
            BoxAxisRef::Center => "Center",
            BoxAxisRef::Positive => "+",
        }
    }
}

/// Corner / face-centre pick on a bounding box.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct BoxPoint {
    pub x: BoxAxisRef,
    pub y: BoxAxisRef,
    pub z: BoxAxisRef,
}

impl Default for BoxPoint {
    fn default() -> Self {
        Self { x: BoxAxisRef::Negative, y: BoxAxisRef::Positive, z: BoxAxisRef::Positive }
    }
}

/// Operation type selected with the machine (Setup).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SetupOperationType {
    #[default]
    Milling,
    Turning,
    Cutting,
    Additive,
}

impl SetupOperationType {
    pub fn label(self) -> &'static str {
        match self {
            SetupOperationType::Milling => "Milling",
            SetupOperationType::Turning => "Turning / Mill-Turn",
            SetupOperationType::Cutting => "Cutting (waterjet / laser / plasma)",
            SetupOperationType::Additive => "Additive",
        }
    }
}

/// Post Process tab on the Setup dialog.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SetupPostOpts {
    pub program_name: String,
    pub program_comment: String,
    pub wcs_offset: u32,
    pub multiple_wcs_offsets: bool,
}

impl Default for SetupPostOpts {
    fn default() -> Self {
        Self { program_name: "1001".into(), program_comment: String::new(), wcs_offset: 1, multiple_wcs_offsets: false }
    }
}

fn is_default_post_opts(opts: &SetupPostOpts) -> bool {
    *opts == SetupPostOpts::default()
}

/// What gives the work Z: a planar face (its outward normal) or a linear edge (its direction).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum CamAxisPick {
    Face(CamFaceRef),
    Edge(CamEdgeRef),
}

/// The picks that orient a setup's work frame. X and Y are linear edges.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct WcsPicks {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub z: Option<CamAxisPick>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub x: Option<CamEdgeRef>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub y: Option<CamEdgeRef>,
}

impl WcsPicks {
    pub fn is_empty(&self) -> bool {
        *self == WcsPicks::default()
    }
}

/// A right-handed orthonormal frame in model space (mm).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct WorkCoordinateSystem {
    pub origin: [f64; 3],
    pub x_axis: [f64; 3],
    pub y_axis: [f64; 3],
}

impl Default for WorkCoordinateSystem {
    fn default() -> Self {
        Self { origin: [0.0; 3], x_axis: [1.0, 0.0, 0.0], y_axis: [0.0, 1.0, 0.0] }
    }
}

impl WorkCoordinateSystem {
    pub fn validate(&self) -> Result<()> {
        let norm2 = |v: [f64; 3]| v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        for (label, v) in [("x_axis", self.x_axis), ("y_axis", self.y_axis)] {
            if !v.iter().all(|x| x.is_finite()) || (norm2(v) - 1.0).abs() > 1e-6 {
                return Err(DocError::Invalid(format!("the WCS {label} must be a finite unit vector")));
            }
        }
        if dot(self.x_axis, self.y_axis).abs() > 1e-6 {
            return Err(DocError::Invalid("the WCS X and Y axes must be orthogonal".into()));
        }
        if !self.origin.iter().all(|x| x.is_finite() && x.abs() <= 1e6) {
            return Err(DocError::Invalid("the WCS origin must be finite and within 1e6 mm".into()));
        }
        Ok(())
    }

    pub fn z_axis(&self) -> [f64; 3] {
        [
            self.x_axis[1] * self.y_axis[2] - self.x_axis[2] * self.y_axis[1],
            self.x_axis[2] * self.y_axis[0] - self.x_axis[0] * self.y_axis[2],
            self.x_axis[0] * self.y_axis[1] - self.x_axis[1] * self.y_axis[0],
        ]
    }
}

fn is_default_wcs(wcs: &WorkCoordinateSystem) -> bool {
    *wcs == WorkCoordinateSystem::default()
}

impl StockBox {
    pub fn validate(&self) -> Result<()> {
        for (a, b) in self.min.iter().zip(self.max.iter()) {
            if !a.is_finite() || !b.is_finite() || !(b > a) {
                return Err(DocError::Invalid("stock min must be below max on each axis".into()));
            }
            if a.abs() > 1.0e6 || b.abs() > 1.0e6 {
                return Err(DocError::Invalid("stock coordinates must be within 1e6 mm".into()));
            }
        }
        Ok(())
    }
}

/// A planar region as polygon loops (outer CCW, holes CW), work XY in mm.
/// Used only when a command passes explicit polylines instead of a sketch or face.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PolygonRegion {
    pub outer: Vec<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub holes: Vec<Vec<[f64; 2]>>,
}

impl PolygonRegion {
    pub fn validate(&self) -> Result<()> {
        validate_loop(&self.outer, "outer")?;
        if self.holes.len() > MAX_HOLES {
            return Err(DocError::Invalid(format!("a region has at most {MAX_HOLES} holes")));
        }
        for (i, hole) in self.holes.iter().enumerate() {
            validate_loop(hole, &format!("hole {i}"))?;
        }
        Ok(())
    }

    pub fn to_region(&self) -> Result<Region2> {
        self.validate()?;
        let outer = Loop2::polygon(&self.outer.iter().map(|p| Vec2::new(p[0], p[1])).collect::<Vec<_>>());
        let holes = self.holes.iter().map(|h| Loop2::polygon(&h.iter().map(|p| Vec2::new(p[0], p[1])).collect::<Vec<_>>())).collect();
        Ok(Region2 { outer, holes })
    }
}

fn validate_loop(pts: &[[f64; 2]], label: &str) -> Result<()> {
    if pts.len() < 3 || pts.len() > MAX_LOOP_POINTS {
        return Err(DocError::Invalid(format!("a {label} loop needs 3 to {MAX_LOOP_POINTS} points")));
    }
    if pts.iter().any(|p| !p[0].is_finite() || !p[1].is_finite() || p[0].abs() > 1.0e6 || p[1].abs() > 1.0e6) {
        return Err(DocError::Invalid(format!("a {label} loop has non-finite or huge coordinates")));
    }
    Ok(())
}

/// Where an operation's regions come from. Resolved against the evaluated model at post time.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum CamGeometry {
    /// Closed profiles of a sketch (true lines and arcs, not a tessellated copy).
    Sketch {
        sketch: u64,
        #[serde(default = "profile_all")]
        profiles: ProfileSel,
    },
    /// Outlines of planar body faces (inner loops are islands).
    Faces { faces: Vec<CamFaceRef> },
    /// Explicit polylines in work XY (tests and commands that do not name a sketch).
    Polygons { regions: Vec<PolygonRegion> },
    /// The outline of the setup's stock seen along the tool axis (face milling's default).
    StockTop,
    /// The setup's part: its bodies, cut in slices. Roughing clears everything around and inside them.
    Model,
    /// Single body edges, joined end to end into open or closed chains (a contour operation
    /// follows them; the tool is on the left or right of their direction).
    Edges { edges: Vec<CamEdgeRef> },
    /// Holes picked by a face of their wall, recognised again from the model at post time: the
    /// seeds, and with `same_diameter` every reachable hole of the same diameter. `points` are the
    /// holes as last recognised, used when no seed resolves any more.
    Holes {
        seeds: Vec<CamHoleSeed>,
        /// Largest difference of diameters still counted the same (mm).
        #[serde(default = "hole_tolerance")]
        tolerance: f64,
        /// Holes taken out of the selection again: the model point at the centre of their opening.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        excluded: Vec<[f64; 3]>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        points: Vec<CamHolePoint>,
    },
}

fn hole_tolerance() -> f64 {
    0.01
}

/// A hole picked by a face of its wall.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamHoleSeed {
    pub face: CamFaceRef,
    /// Select every reachable hole with this hole's diameter, not only this one.
    #[serde(default = "true_val")]
    pub same_diameter: bool,
}

/// A hole as recognised once (model coordinates, mm): the fallback when the model has changed so
/// much that the picked faces are gone.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamHolePoint {
    /// Centre of the opening.
    pub at: [f64; 3],
    pub diameter: f64,
    /// Depth of the full-diameter bore below the opening.
    pub depth: f64,
    #[serde(default)]
    pub through: bool,
}

/// A body face: persistent name `name` on `body`, else the piece nearest `at`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamFaceRef {
    pub body: String,
    pub name: String,
    #[serde(default)]
    pub at: [f64; 3],
}

/// A body edge: persistent name `name` on `body`, else the edge nearest `at`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamEdgeRef {
    pub body: String,
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub at: [f64; 3],
}

impl CamEdgeRef {
    pub fn at_vec(&self) -> Vec3 {
        Vec3::new(self.at[0], self.at[1], self.at[2])
    }
}

impl CamFaceRef {
    pub fn at_vec(&self) -> Vec3 {
        Vec3::new(self.at[0], self.at[1], self.at[2])
    }
}

impl CamGeometry {
    pub fn validate(&self) -> Result<()> {
        match self {
            CamGeometry::Sketch { .. } => Ok(()),
            CamGeometry::Faces { faces } => {
                if faces.is_empty() || faces.len() > MAX_REGIONS {
                    return Err(DocError::Invalid(format!("an operation needs 1 to {MAX_REGIONS} faces")));
                }
                for f in faces {
                    if f.body.is_empty() || f.body.len() > 128 || f.name.is_empty() || f.name.len() > 128 {
                        return Err(DocError::Invalid("each face needs a body and a persistent name".into()));
                    }
                    if f.at.iter().any(|x| !x.is_finite() || x.abs() > 1.0e6) {
                        return Err(DocError::Invalid("face point must be finite and within 1e6 mm".into()));
                    }
                }
                Ok(())
            }
            CamGeometry::Polygons { regions } => {
                if regions.is_empty() || regions.len() > MAX_REGIONS {
                    return Err(DocError::Invalid(format!("an operation needs 1 to {MAX_REGIONS} regions")));
                }
                for r in regions {
                    r.validate()?;
                }
                Ok(())
            }
            CamGeometry::StockTop | CamGeometry::Model => Ok(()),
            CamGeometry::Edges { edges } => {
                if edges.is_empty() || edges.len() > MAX_REGIONS {
                    return Err(DocError::Invalid(format!("an operation needs 1 to {MAX_REGIONS} edges")));
                }
                for e in edges {
                    if e.body.is_empty() || e.body.len() > 128 || e.name.len() > 512 || e.at.iter().any(|x| !x.is_finite() || x.abs() > 1.0e6) {
                        return Err(DocError::Invalid("each edge needs a body and a finite point".into()));
                    }
                }
                Ok(())
            }
            CamGeometry::Holes { seeds, tolerance, excluded, points } => {
                if seeds.len() + points.len() > MAX_REGIONS || (seeds.is_empty() && points.is_empty()) {
                    return Err(DocError::Invalid(format!("an operation needs 1 to {MAX_REGIONS} picked holes")));
                }
                for f in seeds.iter().map(|s| &s.face) {
                    if f.body.is_empty() || f.body.len() > 128 || f.name.len() > 128 || f.at.iter().any(|x| !x.is_finite() || x.abs() > 1.0e6) {
                        return Err(DocError::Invalid("each picked hole needs a body and a finite face point".into()));
                    }
                }
                let finite = |v: &[f64]| v.iter().all(|x| x.is_finite() && x.abs() <= 1.0e6);
                if !tolerance.is_finite() || !(0.0..=10.0).contains(tolerance) || excluded.len() > MAX_REGIONS || !excluded.iter().all(|e| finite(e))
                {
                    return Err(DocError::Invalid("the hole tolerance must be 0 to 10 mm and the excluded holes finite points".into()));
                }
                if points.iter().any(|p| !finite(&p.at) || !(p.diameter > 0.0) || !(p.depth > 0.0) || !finite(&[p.diameter, p.depth])) {
                    return Err(DocError::Invalid("a stored hole needs a finite position, a diameter and a depth above 0".into()));
                }
                Ok(())
            }
        }
    }
}

/// Which side of a contour the tool rides.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamSide {
    #[default]
    Outside,
    Inside,
    On,
    /// The tool stands on the side without part material (found from the body; for picked edges).
    /// On outlines of faces or a sketch it acts as `Outside`.
    Auto,
}

/// Contour settings held as expressions so the file format is not the cam crate's param struct.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamContourParams {
    #[serde(default)]
    pub side: CamSide,
    #[serde(default = "true_val")]
    pub climb: bool,
    #[serde(default = "zero_mm")]
    pub stock_to_leave: Expr,
    /// Material left on the floor: the final depth is the bottom plus this.
    #[serde(default = "zero_mm")]
    pub stock_to_leave_axial: Expr,
    #[serde(default = "tol_mm")]
    pub tolerance: Expr,
    #[serde(default = "zero_deg")]
    pub ramp_angle: Expr,
    /// The approach to the contour.
    #[serde(default)]
    pub lead_in: CamLead,
    /// The departure; absent: the same as the approach.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lead_out: Option<CamLead>,
    /// How far a closed contour runs on past its start point.
    #[serde(default = "zero_mm")]
    pub overlap: Expr,
    #[serde(default)]
    pub compensation: CamCompensation,
    /// The tool's side of a chain of picked edges.
    #[serde(default)]
    pub path_side: CamPathSide,
    /// Passes beside the contour, the last one on it; 0 or 1: only that one.
    #[serde(default, skip_serializing_if = "is_zero_count")]
    pub passes: u32,
    /// From one side pass to the next.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pass_step: Option<Expr>,
    /// What the last pass takes; absent or 0: a full step.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub finish_allowance: Option<Expr>,
    /// Go from one closed pass into the next at depth instead of approaching each anew.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub connect_passes: bool,
    /// How often the last pass is run again without a further step.
    #[serde(default, skip_serializing_if = "is_zero_count")]
    pub spring_passes: u32,
    /// The feed of the spring passes; absent: the cutting feed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spring_feed: Option<Expr>,
    /// Stretches of the contour cut at another feed (mm/min): by length along the contour, by piece
    /// of it or by its slope; the feed changes at the start of a stretch.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sections: Vec<CamTurnSection>,
}

fn is_zero_count(n: &u32) -> bool {
    *n == 0
}

/// The shape of an approach or departure.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamLeadKind {
    #[default]
    None,
    Linear,
    Arc,
}

/// A lead-in or lead-out: its shape, its size (an arc's radius, a line's length) and the straight
/// run square to the contour ahead of an arc.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamLead {
    #[serde(default)]
    pub kind: CamLeadKind,
    #[serde(default = "lead_size")]
    pub size: Expr,
    #[serde(default = "zero_mm")]
    pub extension: Expr,
}

impl Default for CamLead {
    fn default() -> Self {
        CamLead { kind: CamLeadKind::None, size: lead_size(), extension: zero_mm() }
    }
}

fn lead_size() -> Expr {
    Expr::new("3 mm")
}

/// Who offsets a contour by the tool radius.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamCompensation {
    /// SolidCraft: the program holds the path of the tool centre.
    #[default]
    Tool,
    /// The controller (G41/G42): the program holds the part contour.
    Control,
}

/// The tool's side of a chain of picked edges, looking along the chain.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamPathSide {
    #[default]
    Left,
    Right,
    On,
}

/// Where a pocket or adaptive operation clears.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamClearRegion {
    /// Inside the picked outlines (they are the pockets).
    #[default]
    Pocket,
    /// Around the picked outlines (they are the parts that stay): the setup's stock outline minus
    /// the parts, entered from the open side.
    Outside,
}

impl CamClearRegion {
    pub fn is_pocket(&self) -> bool {
        *self == CamClearRegion::Pocket
    }
}

/// Pocket settings held as expressions.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamPocketParams {
    pub stepover: Expr,
    #[serde(default = "true_val")]
    pub climb: bool,
    #[serde(default = "zero_mm")]
    pub stock_to_leave: Expr,
    /// Material left on the floor: the final depth is the bottom plus this.
    #[serde(default = "zero_mm")]
    pub stock_to_leave_axial: Expr,
    #[serde(default = "tol_mm")]
    pub tolerance: Expr,
    #[serde(default = "zero_deg")]
    pub ramp_angle: Expr,
    /// Inside the outlines or around them.
    #[serde(default, skip_serializing_if = "CamClearRegion::is_pocket")]
    pub region: CamClearRegion,
}

/// Adaptive-clearing settings held as expressions. There is no ramp angle:
/// the engine enters through its own helical entries.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamAdaptiveParams {
    pub stepover: Expr,
    #[serde(default = "true_val")]
    pub climb: bool,
    #[serde(default = "zero_mm")]
    pub stock_to_leave: Expr,
    /// Material left on the floor: the final depth is the bottom plus this.
    #[serde(default = "zero_mm")]
    pub stock_to_leave_axial: Expr,
    #[serde(default = "tol_mm")]
    pub tolerance: Expr,
    /// Inside the outlines or around them (outside roughing from the stock boundary inwards).
    #[serde(default, skip_serializing_if = "CamClearRegion::is_pocket")]
    pub region: CamClearRegion,
}

/// How a roughing operation gets down into full material.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamEntryKind {
    /// The gentlest that fits: where there is no material, then winding down, then a ramp.
    #[default]
    Auto,
    Helix,
    Ramp,
    /// Beside the stock, or into a bore that is already there.
    Open,
    Plunge,
}

/// Roughing: cutting data and path are worked out from the tool, the material and the pace. The values
/// held here as `Option` are the ones typed instead of the worked out ones.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamRoughParams {
    /// From 0 (gentle: a weak clamping, a fragile part) to 1 (fast: a firm one).
    pub pace: f64,
    #[serde(default = "true_val")]
    pub climb: bool,
    #[serde(default = "zero_mm")]
    pub stock_to_leave: Expr,
    #[serde(default = "zero_mm")]
    pub stock_to_leave_axial: Expr,
    #[serde(default = "tol_mm")]
    pub tolerance: Expr,
    /// Picked outlines: inside them or around them.
    #[serde(default, skip_serializing_if = "CamClearRegion::is_pocket")]
    pub region: CamClearRegion,
    /// Cut only what the operations before it have left of the stock.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub rest: bool,
    /// The part's slopes: levels this far apart are cut upwards after every full depth.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_up: Option<Expr>,
    #[serde(default)]
    pub entry: CamEntryKind,
    /// How steep the way down is; absent: the tool's, else 3 degrees.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub entry_angle: Option<Expr>,
    /// The winding way down widens towards the top by this angle.
    pub taper: Expr,
    /// m/min, mm
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cutting_speed: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feed_per_tooth: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub entry_speed: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub entry_feed_per_tooth: Option<f64>,
    /// The feed between two places of work (mm/min); absent: three times the cutting feed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub link_feed: Option<f64>,
    /// From 0 (lift for the ways between places of work that are longer than `link_distance`) to 1 (stay down in
    /// cleared ground whatever the distance); absent: 0.3.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stay_down: Option<f64>,
    /// Ways up to this long stay down; absent: two tool radii.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub link_distance: Option<Expr>,
    /// Finish one area through all its depths before the next, instead of level by level.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub area_by_area: bool,
    /// How far the cutter may bend sideways (mm); absent: 0.01.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_deflection: Option<f64>,
}

impl CamRoughParams {
    fn validate(&self) -> Result<()> {
        if !(0.0..=1.0).contains(&self.pace) {
            return Err(DocError::Invalid("the pace must be between 0 (gentle) and 1 (fast)".into()));
        }
        check_expr(&self.stock_to_leave, "stock_to_leave")?;
        check_expr(&self.stock_to_leave_axial, "stock_to_leave_axial")?;
        check_expr(&self.tolerance, "tolerance")?;
        check_expr(&self.taper, "taper")?;
        for (e, label) in [(&self.step_up, "step_up"), (&self.entry_angle, "entry_angle"), (&self.link_distance, "link_distance")] {
            if let Some(e) = e {
                check_expr(e, label)?;
            }
        }
        if self.stay_down.is_some_and(|v| !(0.0..=1.0).contains(&v)) {
            return Err(DocError::Invalid("stay_down must be between 0 (lift) and 1 (stay down)".into()));
        }
        if self.max_deflection.is_some_and(|v| !(v > 0.0) || !(v <= 10.0)) {
            return Err(DocError::Invalid("max_deflection must be above 0 and at most 10 mm".into()));
        }
        if self.link_feed.is_some_and(|v| !(v > 0.0) || !(v <= 1.0e6)) {
            return Err(DocError::Invalid("link_feed must be above 0".into()));
        }
        if [self.cutting_speed, self.feed_per_tooth, self.entry_speed, self.entry_feed_per_tooth]
            .iter()
            .flatten()
            .any(|v| !(*v > 0.0) || !(*v <= 1.0e6))
        {
            return Err(DocError::Invalid("cutting speeds and feeds per tooth must be above 0".into()));
        }
        Ok(())
    }
}

/// Default roughing params: the middle of the slider.
pub fn default_rough_params() -> CamRoughParams {
    CamRoughParams {
        pace: 0.5,
        climb: true,
        stock_to_leave: zero_mm(),
        stock_to_leave_axial: zero_mm(),
        tolerance: tol_mm(),
        region: CamClearRegion::Pocket,
        rest: false,
        step_up: None,
        entry: CamEntryKind::Auto,
        entry_angle: None,
        taper: Expr::new("3 deg"),
        cutting_speed: None,
        feed_per_tooth: None,
        entry_speed: None,
        entry_feed_per_tooth: None,
        link_feed: None,
        stay_down: None,
        link_distance: None,
        area_by_area: false,
        max_deflection: None,
    }
}

/// How face milling covers its region.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamFaceStrategy {
    #[default]
    Zigzag,
    OneWay,
    Spiral,
}

/// Face-milling settings held as expressions.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamFaceParams {
    #[serde(default)]
    pub strategy: CamFaceStrategy,
    pub stepover: Expr,
    #[serde(default = "zero_deg")]
    pub angle: Expr,
    /// How far the tool passes beyond the region's boundary.
    pub overrun: Expr,
    #[serde(default = "zero_mm")]
    pub stock_to_leave: Expr,
    /// Depth of the last pass; absent or zero: none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub finish_stepdown: Option<Expr>,
    #[serde(default = "true_val")]
    pub climb: bool,
    #[serde(default = "tol_mm")]
    pub tolerance: Expr,
}

/// The canned cycle a drilling operation runs in each hole.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamDrillCycle {
    /// Feed to depth, rapid out.
    #[default]
    Drill,
    /// As drill, with a dwell at the bottom.
    Dwell,
    /// Pecks, each retracting fully (deep hole).
    Peck,
    /// Pecks, each lifting a little to break the chip.
    ChipBreak,
    /// Rigid tapping: feed in, reverse, feed out.
    Tap,
    /// Feed in, feed out (boring, reaming).
    Bore,
}

/// How a drilling operation is written.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamDrillOutput {
    /// As a canned cycle where the post has one.
    #[default]
    Cycle,
    /// As single blocks: plain moves, whatever the post can do.
    Expanded,
}

impl CamDrillOutput {
    pub fn is_cycle(&self) -> bool {
        *self == CamDrillOutput::Cycle
    }
}

/// How deep a drilling operation goes.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum CamDepthMode {
    /// The tool tip reaches the bottom of the hole.
    Bottom,
    /// The full diameter reaches the bottom: the tip's cone goes deeper.
    FullDiameter,
    /// As `full_diameter`, and in a through hole `breakthrough` further.
    Through { breakthrough: Expr },
    /// A fixed depth below the opening of each hole.
    Depth { depth: Expr },
}

/// Drilling settings held as expressions.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamDrillParams {
    #[serde(default)]
    pub cycle: CamDrillCycle,
    pub depth: CamDepthMode,
    /// Depth of one peck.
    #[serde(default = "peck_mm")]
    pub peck: Expr,
    /// Lift of a chip-break cycle.
    #[serde(default = "chip_mm")]
    pub chip_retract: Expr,
    /// Dwell at the bottom (seconds).
    #[serde(default)]
    pub dwell: f64,
    /// Visit the holes nearest first from the setup's zero.
    #[serde(default = "true_val")]
    pub order: bool,
    /// Return to the R plane between holes.
    #[serde(default)]
    pub return_to_r: bool,
    /// A canned cycle or single blocks.
    #[serde(default, skip_serializing_if = "CamDrillOutput::is_cycle")]
    pub output: CamDrillOutput,
}

/// Which way a milled thread turns.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamThreadHand {
    Right,
    Left,
}

/// Thread milling settings. The geometry says which threads: picked holes are internal threads,
/// picked cylindrical faces (bosses) external ones.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamThreadParams {
    /// Nominal (major) diameter; absent: from the model's thread, else the ISO metric coarse size
    /// the hole or boss fits.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub diameter: Option<Expr>,
    /// Absent: the model's thread's, else the coarse pitch of the diameter.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pitch: Option<Expr>,
    /// Length of thread from the top; absent: as far as the hole or boss allows.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub length: Option<Expr>,
    /// Absent: the model's thread's, else right.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hand: Option<CamThreadHand>,
    #[serde(default = "true_val")]
    pub climb: bool,
    /// Radial passes to the full depth.
    #[serde(default = "two_passes")]
    pub passes: u32,
    /// Repeats of the last pass.
    #[serde(default)]
    pub spring_passes: u32,
    /// Added to the radial depth.
    #[serde(default = "zero_mm")]
    pub allowance: Expr,
    /// How far outside a boss the lead-in starts.
    #[serde(default = "lead_mm")]
    pub lead_clearance: Expr,
}

fn two_passes() -> u32 {
    2
}

fn lead_mm() -> Expr {
    Expr::new("1 mm")
}

/// Default thread milling params: climb, two radial passes, sizes from the model.
pub fn default_thread_params() -> CamThreadParams {
    CamThreadParams {
        diameter: None,
        pitch: None,
        length: None,
        hand: None,
        climb: true,
        passes: two_passes(),
        spring_passes: 0,
        allowance: zero_mm(),
        lead_clearance: lead_mm(),
    }
}

/// Chamfering and deburring settings held as expressions.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamChamferParams {
    /// Width of the chamfer on the face.
    pub width: Expr,
    /// How far the tool's tip goes below the chamfer.
    #[serde(default = "zero_mm")]
    pub tip_offset: Expr,
    /// The chamfer's angle from the face the user wants; the chamfer follows the tool's own angle,
    /// so this only checks the tool (a warning when they differ).
    #[serde(default = "angle_45")]
    pub angle: Expr,
    /// `outside`: the picked outline is the part; `inside`: it is an opening.
    #[serde(default)]
    pub side: CamSide,
    #[serde(default = "true_val")]
    pub climb: bool,
    #[serde(default = "tol_mm")]
    pub tolerance: Expr,
    /// Stretches of the edge cut at another feed, as for a contour.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sections: Vec<CamTurnSection>,
}

fn angle_45() -> Expr {
    Expr::new("45 deg")
}

fn peck_mm() -> Expr {
    Expr::new("3 mm")
}

fn chip_mm() -> Expr {
    Expr::new("0.5 mm")
}

/// A picked height on the model. It is found again whenever the operation is planned, so it
/// follows the model.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamHeightPick {
    Face(CamFaceRef),
    /// A point of an edge: `along` runs from 0 (its start) to 1 (its end).
    Edge {
        edge: CamEdgeRef,
        along: f64,
    },
    /// A fixed point in the model, for a point that belongs to no body.
    At([f64; 3]),
}

/// What a height of an operation is measured from, along the setup's tool axis.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamHeightFrom {
    /// The setup's work zero.
    #[default]
    Zero,
    /// The raw stock.
    StockTop,
    StockBottom,
    /// The finished part.
    ModelTop,
    ModelBottom,
    /// The geometry the operation works on: its lowest point for the bottom height, its highest
    /// point for the others.
    Geometry,
    /// Other heights of the same operation.
    Top,
    Bottom,
    Retract,
    Point(CamHeightPick),
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CamHeightsFrom {
    #[serde(default)]
    pub clearance: CamHeightFrom,
    #[serde(default)]
    pub retract: CamHeightFrom,
    #[serde(default)]
    pub top: CamHeightFrom,
    #[serde(default)]
    pub bottom: CamHeightFrom,
}

impl CamHeightsFrom {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// A height may only be measured from one below it in the list clearance, retract, top,
    /// bottom, or the bottom from the top: never from itself or in a circle.
    pub fn validate(&self) -> Result<()> {
        use CamHeightFrom as From;
        if self.retract == From::Retract || matches!(self.top, From::Top | From::Retract) || matches!(self.bottom, From::Bottom | From::Retract) {
            return Err(DocError::Invalid("a CAM height is measured from itself or from a height above it".into()));
        }
        if self.top == From::Bottom && self.bottom == From::Top {
            return Err(DocError::Invalid("the top and the bottom height are measured from each other".into()));
        }
        for from in [&self.clearance, &self.retract, &self.top, &self.bottom] {
            let fine = match from {
                From::Point(CamHeightPick::At(at)) => at.iter().all(|v| v.is_finite()),
                From::Point(CamHeightPick::Face(face)) => !face.body.is_empty() && face.at.iter().all(|v| v.is_finite()),
                From::Point(CamHeightPick::Edge { edge, along }) => {
                    !edge.body.is_empty() && edge.at.iter().all(|v| v.is_finite()) && (0.0..=1.0).contains(along)
                }
                _ => true,
            };
            if !fine {
                return Err(DocError::Invalid("a picked CAM height is not valid".into()));
            }
        }
        Ok(())
    }
}

/// Heights and feeds as expressions (`depth + 1 mm`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamCut {
    #[serde(default = "clearance_mm")]
    pub clearance: Expr,
    #[serde(default = "retract_mm")]
    pub retract: Expr,
    #[serde(default = "zero_mm")]
    pub top: Expr,
    pub bottom: Expr,
    /// What each height is measured from; the height's expression is the distance above it.
    #[serde(default, skip_serializing_if = "CamHeightsFrom::is_default")]
    pub from: CamHeightsFrom,
    pub stepdown: Expr,
    #[serde(default = "feed_mm")]
    pub feed: Expr,
    #[serde(default = "plunge_mm")]
    pub plunge_feed: Expr,
    /// Linking. The clearance height is where the tool travels between operations, the retract
    /// height is where an ordinary link between cuts rises to. `stay_down`: a link that stays in
    /// ground already cleared is made at the cutting level, at feed, instead.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub stay_down: bool,
    /// The lift height (above the current cutting level) of a link that cannot stay down but need
    /// not rise to the retract height; absent: always the retract height.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lift_height: Option<Expr>,
    /// The sideways move of a lifted link is a feed move; otherwise a rapid.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub lift_at_feed: bool,
    /// The window shows every field (true) or only the few that matter with the sliders (false).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub detail: bool,
    /// The area the tool must not leave (every operation): see [`CamLimit`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limit: Option<CamLimit>,
    /// The feed follows the cut: from the thickest chip the tool takes (`hmax`) and, for the wall of a
    /// contour, the roughness `wall_rz`. Off: the feed is the one given.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub auto_feed: bool,
    /// The roughness (Rz) asked of the wall of a contour; counts with `auto_feed`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wall_rz: Option<Expr>,
    /// The tilted work plane the operation works in (3+2). Absent: the setup's default
    /// ([`CamSetup::default_orientation`]), else the setup's own plane. Kept here, with the other things every
    /// milling operation has, so no operation kind needs a field of its own.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub orientation: Option<CamOrientation>,
}

/// Where the tool stands to the edge of a limit.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamLimitTool {
    /// The whole tool stays inside.
    #[default]
    Inside,
    /// The tool centre stays inside, it may run on the edge.
    Center,
    /// The tool may go over the edge until it only touches the area.
    Outside,
}

/// The limit of an operation: its paths are cut off at the outline of the picked faces or sketch
/// (only the outer loops count). Edges listed in `open` are no limit.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamLimit {
    pub geometry: CamGeometry,
    #[serde(default)]
    pub tool: CamLimitTool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub open: Vec<CamEdgeRef>,
}

fn true_val() -> bool {
    true
}

fn zero_mm() -> Expr {
    Expr::new("0 mm")
}

fn tol_mm() -> Expr {
    Expr::new("0.01 mm")
}

fn zero_deg() -> Expr {
    Expr::new("0 deg")
}

fn clearance_mm() -> Expr {
    Expr::new("10 mm")
}

fn retract_mm() -> Expr {
    Expr::new("2 mm")
}

fn feed_mm() -> Expr {
    Expr::new("600 mm")
}

fn plunge_mm() -> Expr {
    Expr::new("200 mm")
}

fn check_expr(e: &Expr, label: &str) -> Result<()> {
    let s = e.as_str().trim();
    if s.is_empty() || s.len() > 4096 {
        return Err(DocError::Invalid(format!("{label} must be a non-empty expression")));
    }
    Ok(())
}

/// A 2D milling operation. Geometry is linked; numeric cam-crate params are produced at post time.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum CamOperation {
    Contour {
        name: String,
        tool: u32,
        geometry: CamGeometry,
        params: CamContourParams,
        cut: CamCut,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        spindle_rpm: Option<f64>,
        #[serde(default, skip_serializing_if = "solidcraft_machining::Coolant::is_off")]
        coolant: solidcraft_machining::Coolant,
    },
    Pocket {
        name: String,
        tool: u32,
        geometry: CamGeometry,
        params: CamPocketParams,
        cut: CamCut,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        spindle_rpm: Option<f64>,
        #[serde(default, skip_serializing_if = "solidcraft_machining::Coolant::is_off")]
        coolant: solidcraft_machining::Coolant,
    },
    Adaptive {
        name: String,
        tool: u32,
        geometry: CamGeometry,
        params: CamAdaptiveParams,
        cut: CamCut,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        spindle_rpm: Option<f64>,
        #[serde(default, skip_serializing_if = "solidcraft_machining::Coolant::is_off")]
        coolant: solidcraft_machining::Coolant,
    },
    Rough {
        name: String,
        tool: u32,
        geometry: CamGeometry,
        params: CamRoughParams,
        cut: CamCut,
        #[serde(default, skip_serializing_if = "solidcraft_machining::Coolant::is_off")]
        coolant: solidcraft_machining::Coolant,
    },
    Face {
        name: String,
        tool: u32,
        geometry: CamGeometry,
        params: CamFaceParams,
        cut: CamCut,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        spindle_rpm: Option<f64>,
        #[serde(default, skip_serializing_if = "solidcraft_machining::Coolant::is_off")]
        coolant: solidcraft_machining::Coolant,
    },
    Drill {
        name: String,
        tool: u32,
        geometry: CamGeometry,
        params: CamDrillParams,
        cut: CamCut,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        spindle_rpm: Option<f64>,
        #[serde(default, skip_serializing_if = "solidcraft_machining::Coolant::is_off")]
        coolant: solidcraft_machining::Coolant,
    },
    Chamfer {
        name: String,
        tool: u32,
        geometry: CamGeometry,
        params: CamChamferParams,
        cut: CamCut,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        spindle_rpm: Option<f64>,
        #[serde(default, skip_serializing_if = "solidcraft_machining::Coolant::is_off")]
        coolant: solidcraft_machining::Coolant,
    },
    Thread {
        name: String,
        tool: u32,
        geometry: CamGeometry,
        params: CamThreadParams,
        cut: CamCut,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        spindle_rpm: Option<f64>,
        #[serde(default, skip_serializing_if = "solidcraft_machining::Coolant::is_off")]
        coolant: solidcraft_machining::Coolant,
    },
    /// Measuring with a touch probe (the tool is a probe): what is measured and where the result goes. Machine neutral: the post writes the
    /// measuring cycle of the control. It has no spindle speed, coolant, cut data or geometry of its own; every number is a plain millimetre value.
    Measure { name: String, tool: u32, params: solidcraft_machining::MeasureParams },
    /// Facing on a lathe: passes square to the axis down to the end face of the part.
    TurnFace {
        name: String,
        tool: u32,
        params: CamTurnParams,
        #[serde(default, skip_serializing_if = "solidcraft_machining::Coolant::is_off")]
        coolant: solidcraft_machining::Coolant,
    },
    /// Roughing on a lathe: longitudinal passes or passes parallel to the contour.
    TurnRough {
        name: String,
        tool: u32,
        params: CamTurnParams,
        #[serde(default, skip_serializing_if = "solidcraft_machining::Coolant::is_off")]
        coolant: solidcraft_machining::Coolant,
    },
    /// Finishing on a lathe: the contour itself with the corner radius taken off.
    TurnFinish {
        name: String,
        tool: u32,
        params: CamTurnParams,
        #[serde(default, skip_serializing_if = "solidcraft_machining::Coolant::is_off")]
        coolant: solidcraft_machining::Coolant,
    },
    /// Grooving on a lathe: radial or axial, outside or in a bore.
    TurnGroove {
        name: String,
        tool: u32,
        params: CamTurnGrooveParams,
        #[serde(default, skip_serializing_if = "solidcraft_machining::Coolant::is_off")]
        coolant: solidcraft_machining::Coolant,
    },
    /// Parting off on a lathe.
    TurnPart {
        name: String,
        tool: u32,
        params: CamTurnPartParams,
        #[serde(default, skip_serializing_if = "solidcraft_machining::Coolant::is_off")]
        coolant: solidcraft_machining::Coolant,
    },
    /// Drilling along the turning axis with a drill in the turret.
    TurnDrill {
        name: String,
        tool: u32,
        params: CamTurnDrillParams,
        #[serde(default, skip_serializing_if = "solidcraft_machining::Coolant::is_off")]
        coolant: solidcraft_machining::Coolant,
    },
    /// Thread turning, outside or inside.
    TurnThread {
        name: String,
        tool: u32,
        params: CamTurnThreadParams,
        #[serde(default, skip_serializing_if = "solidcraft_machining::Coolant::is_off")]
        coolant: solidcraft_machining::Coolant,
    },
    /// Drilling or milling with a driven (live) tool on the end face or the cylinder of the workpiece the C axis holds.
    TurnDriven {
        name: String,
        tool: u32,
        params: CamTurnDrivenParams,
        #[serde(default, skip_serializing_if = "solidcraft_machining::Coolant::is_off")]
        coolant: solidcraft_machining::Coolant,
    },
}

pub use crate::machining_tilt::*;
pub use crate::machining_turn::*;

static NO_MILLING: std::sync::LazyLock<(CamGeometry, CamCut)> =
    std::sync::LazyLock::new(|| (CamGeometry::StockTop, default_cut(Expr::from("0 mm"), Expr::from("1 mm"))));

impl CamOperation {
    pub fn name(&self) -> &str {
        match self {
            CamOperation::Contour { name, .. }
            | CamOperation::Pocket { name, .. }
            | CamOperation::Adaptive { name, .. }
            | CamOperation::Rough { name, .. }
            | CamOperation::Face { name, .. }
            | CamOperation::Drill { name, .. }
            | CamOperation::Chamfer { name, .. }
            | CamOperation::Thread { name, .. }
            | CamOperation::TurnFace { name, .. }
            | CamOperation::TurnRough { name, .. }
            | CamOperation::TurnFinish { name, .. }
            | CamOperation::TurnGroove { name, .. }
            | CamOperation::TurnPart { name, .. }
            | CamOperation::TurnDrill { name, .. }
            | CamOperation::TurnThread { name, .. }
            | CamOperation::TurnDriven { name, .. }
            | CamOperation::Measure { name, .. } => name,
        }
    }

    pub fn tool(&self) -> u32 {
        match self {
            CamOperation::Contour { tool, .. }
            | CamOperation::Pocket { tool, .. }
            | CamOperation::Adaptive { tool, .. }
            | CamOperation::Rough { tool, .. }
            | CamOperation::Face { tool, .. }
            | CamOperation::Drill { tool, .. }
            | CamOperation::Chamfer { tool, .. }
            | CamOperation::Thread { tool, .. }
            | CamOperation::TurnFace { tool, .. }
            | CamOperation::TurnRough { tool, .. }
            | CamOperation::TurnFinish { tool, .. }
            | CamOperation::TurnGroove { tool, .. }
            | CamOperation::TurnPart { tool, .. }
            | CamOperation::TurnDrill { tool, .. }
            | CamOperation::TurnThread { tool, .. }
            | CamOperation::TurnDriven { tool, .. }
            | CamOperation::Measure { tool, .. } => *tool,
        }
    }

    /// The turning parameters of a turning operation.
    pub fn turn(&self) -> Option<&CamTurnParams> {
        match self {
            CamOperation::TurnFace { params, .. } | CamOperation::TurnRough { params, .. } | CamOperation::TurnFinish { params, .. } => Some(params),
            _ => None,
        }
    }

    /// A lathe operation: it works on the turning profile of its setup, not on picked geometry.
    pub fn is_turning(&self) -> bool {
        matches!(
            self,
            CamOperation::TurnFace { .. }
                | CamOperation::TurnRough { .. }
                | CamOperation::TurnFinish { .. }
                | CamOperation::TurnGroove { .. }
                | CamOperation::TurnPart { .. }
                | CamOperation::TurnDrill { .. }
                | CamOperation::TurnThread { .. }
                | CamOperation::TurnDriven { .. }
        )
    }

    /// The coolant of the operation.
    pub fn coolant(&self) -> solidcraft_machining::Coolant {
        match self {
            CamOperation::Contour { coolant, .. }
            | CamOperation::Pocket { coolant, .. }
            | CamOperation::Adaptive { coolant, .. }
            | CamOperation::Rough { coolant, .. }
            | CamOperation::Face { coolant, .. }
            | CamOperation::Drill { coolant, .. }
            | CamOperation::Chamfer { coolant, .. }
            | CamOperation::Thread { coolant, .. }
            | CamOperation::TurnFace { coolant, .. }
            | CamOperation::TurnRough { coolant, .. }
            | CamOperation::TurnFinish { coolant, .. }
            | CamOperation::TurnGroove { coolant, .. }
            | CamOperation::TurnPart { coolant, .. }
            | CamOperation::TurnDrill { coolant, .. }
            | CamOperation::TurnThread { coolant, .. }
            | CamOperation::TurnDriven { coolant, .. } => *coolant,
            CamOperation::Measure { .. } => solidcraft_machining::Coolant::Off,
        }
    }

    /// The geometry a milling operation works on; none for a turning operation.
    pub fn geometry(&self) -> Option<&CamGeometry> {
        match self {
            CamOperation::Contour { geometry, .. }
            | CamOperation::Pocket { geometry, .. }
            | CamOperation::Adaptive { geometry, .. }
            | CamOperation::Rough { geometry, .. }
            | CamOperation::Face { geometry, .. }
            | CamOperation::Drill { geometry, .. }
            | CamOperation::Chamfer { geometry, .. }
            | CamOperation::Thread { geometry, .. } => Some(geometry),
            _ => None,
        }
    }

    /// The geometry of a milling operation. A turning operation has none: it gets a placeholder (the
    /// stock's outline), so code that has already sent turning operations its own way cannot panic.
    pub fn mill_geometry(&self) -> &CamGeometry {
        self.geometry().unwrap_or(&NO_MILLING.0)
    }

    /// The heights and feeds of a milling operation, or a placeholder for a turning operation.
    pub fn mill_cut(&self) -> &CamCut {
        self.cut().unwrap_or(&NO_MILLING.1)
    }

    /// The heights and feeds of a milling operation; none for a turning operation.
    pub fn cut(&self) -> Option<&CamCut> {
        match self {
            CamOperation::Contour { cut, .. }
            | CamOperation::Pocket { cut, .. }
            | CamOperation::Adaptive { cut, .. }
            | CamOperation::Rough { cut, .. }
            | CamOperation::Face { cut, .. }
            | CamOperation::Drill { cut, .. }
            | CamOperation::Chamfer { cut, .. }
            | CamOperation::Thread { cut, .. } => Some(cut),
            _ => None,
        }
    }

    pub fn validate(&self) -> Result<()> {
        let name = self.name();
        if name.is_empty() || name.len() > 128 {
            return Err(DocError::Invalid("a CAM operation name must be 1 to 128 characters".into()));
        }
        match self {
            CamOperation::TurnFace { params, .. } | CamOperation::TurnRough { params, .. } | CamOperation::TurnFinish { params, .. } => {
                return params.validate();
            }
            CamOperation::TurnGroove { params, .. } => return params.validate(),
            CamOperation::TurnPart { params, .. } => return params.validate(),
            CamOperation::TurnDrill { params, .. } => return params.validate(),
            CamOperation::TurnThread { params, .. } => return params.validate(),
            CamOperation::TurnDriven { params, .. } => return params.validate(),
            CamOperation::Measure { params, .. } => return params.validate().map_err(|e| DocError::Invalid(e.to_string())),
            _ => {}
        }
        let (Some(geometry), Some(cut)) = (self.geometry(), self.cut()) else { return Ok(()) };
        geometry.validate()?;
        cut.from.validate()?;
        if let Some(o) = &cut.orientation {
            o.validate()?;
        }
        check_expr(&cut.clearance, "clearance")?;
        check_expr(&cut.retract, "retract")?;
        check_expr(&cut.top, "top")?;
        check_expr(&cut.bottom, "bottom")?;
        check_expr(&cut.stepdown, "stepdown")?;
        check_expr(&cut.feed, "feed")?;
        check_expr(&cut.plunge_feed, "plunge_feed")?;
        match self {
            CamOperation::TurnFace { .. }
            | CamOperation::TurnRough { .. }
            | CamOperation::TurnFinish { .. }
            | CamOperation::TurnGroove { .. }
            | CamOperation::TurnPart { .. }
            | CamOperation::TurnDrill { .. }
            | CamOperation::TurnThread { .. }
            | CamOperation::TurnDriven { .. }
            | CamOperation::Measure { .. } => {}
            CamOperation::Contour { params, spindle_rpm, .. } => {
                check_expr(&params.stock_to_leave, "stock_to_leave")?;
                check_expr(&params.stock_to_leave_axial, "stock_to_leave_axial")?;
                check_expr(&params.tolerance, "tolerance")?;
                check_expr(&params.ramp_angle, "ramp_angle")?;
                check_expr(&params.overlap, "overlap")?;
                for lead in std::iter::once(&params.lead_in).chain(params.lead_out.iter()) {
                    check_expr(&lead.size, "lead size")?;
                    check_expr(&lead.extension, "lead extension")?;
                }
                for (e, label) in
                    [(&params.pass_step, "pass_step"), (&params.finish_allowance, "finish_allowance"), (&params.spring_feed, "spring_feed")]
                {
                    if let Some(e) = e {
                        check_expr(e, label)?;
                    }
                }
                validate_sections(&params.sections, false)?;
                if params.passes > 100 || params.spring_passes > 20 {
                    return Err(DocError::Invalid("a contour takes at most 100 side passes and 20 spring passes".into()));
                }
                check_spindle(*spindle_rpm)?;
            }
            CamOperation::Pocket { params, spindle_rpm, .. } => {
                check_expr(&params.stepover, "stepover")?;
                check_expr(&params.stock_to_leave, "stock_to_leave")?;
                check_expr(&params.stock_to_leave_axial, "stock_to_leave_axial")?;
                check_expr(&params.tolerance, "tolerance")?;
                check_expr(&params.ramp_angle, "ramp_angle")?;
                check_spindle(*spindle_rpm)?;
            }
            CamOperation::Adaptive { params, spindle_rpm, .. } => {
                check_expr(&params.stepover, "stepover")?;
                check_expr(&params.stock_to_leave, "stock_to_leave")?;
                check_expr(&params.stock_to_leave_axial, "stock_to_leave_axial")?;
                check_expr(&params.tolerance, "tolerance")?;
                check_spindle(*spindle_rpm)?;
            }
            CamOperation::Rough { params, geometry, .. } => {
                params.validate()?;
                if *geometry == CamGeometry::Model && params.region == CamClearRegion::Outside {
                    return Err(DocError::Invalid("roughing the part has no outline to stay outside of".into()));
                }
            }
            CamOperation::Drill { params, spindle_rpm, .. } => {
                check_expr(&params.peck, "peck")?;
                check_expr(&params.chip_retract, "chip_retract")?;
                match &params.depth {
                    CamDepthMode::Through { breakthrough } => check_expr(breakthrough, "breakthrough")?,
                    CamDepthMode::Depth { depth } => check_expr(depth, "depth")?,
                    CamDepthMode::Bottom | CamDepthMode::FullDiameter => {}
                }
                if !params.dwell.is_finite() || !(0.0..=3600.0).contains(&params.dwell) {
                    return Err(DocError::Invalid("the dwell must be 0 to 3600 seconds".into()));
                }
                check_spindle(*spindle_rpm)?;
            }
            CamOperation::Chamfer { params, spindle_rpm, .. } => {
                check_expr(&params.width, "width")?;
                check_expr(&params.tip_offset, "tip_offset")?;
                check_expr(&params.angle, "angle")?;
                check_expr(&params.tolerance, "tolerance")?;
                validate_sections(&params.sections, false)?;
                if params.side == CamSide::On {
                    return Err(DocError::Invalid("a chamfer is on the outside or the inside of its outline".into()));
                }
                check_spindle(*spindle_rpm)?;
            }
            CamOperation::Thread { params, geometry, spindle_rpm, .. } => {
                if !matches!(geometry, CamGeometry::Holes { .. } | CamGeometry::Faces { .. }) {
                    return Err(DocError::Invalid("thread milling works on picked holes or cylindrical faces".into()));
                }
                for (e, label) in [(&params.diameter, "diameter"), (&params.pitch, "pitch"), (&params.length, "length")] {
                    if let Some(e) = e {
                        check_expr(e, label)?;
                    }
                }
                check_expr(&params.allowance, "allowance")?;
                check_expr(&params.lead_clearance, "lead_clearance")?;
                if !(1..=20).contains(&params.passes) || params.spring_passes > 10 {
                    return Err(DocError::Invalid("a thread takes 1 to 20 radial passes and at most 10 spring passes".into()));
                }
                check_spindle(*spindle_rpm)?;
            }
            CamOperation::Face { params, spindle_rpm, .. } => {
                check_expr(&params.stepover, "stepover")?;
                check_expr(&params.angle, "angle")?;
                check_expr(&params.overrun, "overrun")?;
                check_expr(&params.stock_to_leave, "stock_to_leave")?;
                if let Some(finish) = &params.finish_stepdown {
                    check_expr(finish, "finish_stepdown")?;
                }
                check_expr(&params.tolerance, "tolerance")?;
                check_spindle(*spindle_rpm)?;
            }
        }
        Ok(())
    }
}

fn check_spindle(spindle: Option<f64>) -> Result<()> {
    if let Some(rpm) = spindle
        && (!(rpm > 0.0) || !rpm.is_finite() || rpm > 1.0e6)
    {
        return Err(DocError::Invalid("spindle_rpm must be above 0".into()));
    }
    Ok(())
}

/// Default contour params.
pub fn default_contour_params() -> CamContourParams {
    CamContourParams {
        side: CamSide::Outside,
        climb: true,
        stock_to_leave: zero_mm(),
        stock_to_leave_axial: zero_mm(),
        tolerance: tol_mm(),
        ramp_angle: zero_deg(),
        lead_in: CamLead::default(),
        lead_out: None,
        overlap: zero_mm(),
        compensation: CamCompensation::Tool,
        path_side: CamPathSide::Left,
        passes: 0,
        pass_step: None,
        finish_allowance: None,
        connect_passes: false,
        spring_passes: 0,
        spring_feed: None,
        sections: Vec::new(),
    }
}

/// Default pocket params; `stepover` must still be set by the caller.
pub fn default_pocket_params(stepover: Expr) -> CamPocketParams {
    CamPocketParams {
        stepover,
        climb: true,
        stock_to_leave: zero_mm(),
        stock_to_leave_axial: zero_mm(),
        tolerance: tol_mm(),
        ramp_angle: zero_deg(),
        region: CamClearRegion::Pocket,
    }
}

/// Default adaptive-clearing params; `stepover` must still be set by the caller.
pub fn default_adaptive_params(stepover: Expr) -> CamAdaptiveParams {
    CamAdaptiveParams {
        stepover,
        climb: true,
        stock_to_leave: zero_mm(),
        stock_to_leave_axial: zero_mm(),
        tolerance: tol_mm(),
        region: CamClearRegion::Pocket,
    }
}

/// Default face-milling params; `stepover` and `overrun` must still be set by the caller.
pub fn default_face_params(stepover: Expr, overrun: Expr) -> CamFaceParams {
    CamFaceParams {
        strategy: CamFaceStrategy::Zigzag,
        stepover,
        angle: zero_deg(),
        overrun,
        stock_to_leave: zero_mm(),
        finish_stepdown: None,
        climb: true,
        tolerance: tol_mm(),
    }
}

/// Default drilling params: a plain drill cycle to the full diameter at the bottom of each hole.
pub fn default_drill_params() -> CamDrillParams {
    CamDrillParams {
        cycle: CamDrillCycle::Drill,
        depth: CamDepthMode::FullDiameter,
        peck: peck_mm(),
        chip_retract: chip_mm(),
        dwell: 0.0,
        order: true,
        return_to_r: false,
        output: CamDrillOutput::Cycle,
    }
}

/// Default chamfer params: a 0.5 mm chamfer, the tip at the chamfer's lower edge.
pub fn default_chamfer_params() -> CamChamferParams {
    CamChamferParams {
        width: Expr::new("0.5 mm"),
        tip_offset: zero_mm(),
        angle: angle_45(),
        side: CamSide::Outside,
        climb: true,
        tolerance: tol_mm(),
        sections: Vec::new(),
    }
}

/// Default cut expressions. `bottom` and `stepdown` come from the command.
pub fn default_cut(bottom: Expr, stepdown: Expr) -> CamCut {
    CamCut {
        clearance: clearance_mm(),
        retract: retract_mm(),
        top: zero_mm(),
        bottom,
        from: CamHeightsFrom::default(),
        stepdown,
        feed: feed_mm(),
        plunge_feed: plunge_mm(),
        stay_down: false,
        lift_height: None,
        lift_at_feed: false,
        detail: false,
        limit: None,
        auto_feed: false,
        wall_rz: None,
        orientation: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn polygon_region_roundtrips_to_region2() {
        let p = PolygonRegion { outer: vec![[0.0, 0.0], [40.0, 0.0], [40.0, 30.0], [0.0, 30.0]], holes: vec![] };
        let r = p.to_region().unwrap();
        assert!((r.outer.signed_area() - 1200.0).abs() < 1e-9);
    }

    #[test]
    fn empty_settings_skip_serialize() {
        assert!(CamSettings::default().is_empty());
    }
}

#[cfg(test)]
mod turn_ops_tests {
    use super::*;

    fn e(s: &str) -> Option<Expr> {
        Some(Expr::new(s))
    }

    #[test]
    fn turning_operations_round_trip_and_older_operations_load_unchanged() {
        let op = CamOperation::TurnRough {
            name: "rough".into(),
            tool: 3,
            params: CamTurnParams {
                direction: CamTurnDirection::Backward,
                depth: e("2"),
                allowance: e("stock / 2"),
                sections: vec![CamTurnSection {
                    angle_from: e("80"),
                    angle_to: e("100"),
                    feed: Some(CamTurnSectionFeed::Percent { value: Expr::new("50") }),
                    ..CamTurnSection::default()
                }],
                ..CamTurnParams::default()
            },
            coolant: solidcraft_machining::Coolant::default(),
        };
        assert!(op.validate().is_ok());
        let json = serde_json::to_string(&op).unwrap();
        assert!(json.contains("\"type\":\"turn_rough\"") && json.contains("\"backward\"") && json.contains("\"stock / 2\""));
        let back: CamOperation = serde_json::from_str(&json).unwrap();
        assert_eq!(back, op);
        // A number reads as the expression of that number (what the commands send), text stays as it is.
        let num: CamOperation =
            serde_json::from_str(r#"{"type":"turn_finish","name":"f","tool":1,"params":{"depth":2.5,"allowance":"0.1 mm","relief_offset":4}}"#)
                .unwrap();
        let p = num.turn().unwrap();
        assert_eq!((p.depth.clone(), p.allowance.clone(), p.relief_offset.clone()), (e("2.5"), e("0.1 mm"), Expr::new("4")));
        // Only the type and what differs from the defaults are needed.
        let min: CamOperation = serde_json::from_str(r#"{"type":"turn_finish","name":"f","tool":1,"params":{}}"#).unwrap();
        assert_eq!(min.turn(), Some(&CamTurnParams::default()));
        assert!(min.geometry().is_none() && min.cut().is_none() && min.is_turning());
    }

    #[test]
    fn the_structure_of_the_turning_parameters_is_checked_the_numbers_by_the_engine() {
        let with = |f: &dyn Fn(&mut CamTurnParams)| {
            let mut p = CamTurnParams::default();
            f(&mut p);
            CamOperation::TurnFinish { name: "f".into(), tool: 1, params: p, coolant: solidcraft_machining::Coolant::default() }.validate()
        };
        assert!(with(&|p| p.contour = Some([3, 1])).is_err());
        assert!(with(&|p| p.depth = e("  ")).is_err());
        assert!(with(&|p| p.sections = vec![CamTurnSection::default()]).is_err());
        assert!(
            with(&|p| p.sections = vec![CamTurnSection {
                from: e("0"),
                to: e("1"),
                piece_from: Some(0),
                piece_to: Some(1),
                direction: Some(CamTurnDirection::Backward),
                ..CamTurnSection::default()
            }])
            .is_err()
        );
        assert!(
            with(&|p| p.sections = vec![CamTurnSection { from: e("0"), direction: Some(CamTurnDirection::Backward), ..CamTurnSection::default() }])
                .is_err()
        );
        assert!(
            with(&|p| p.sections =
                vec![CamTurnSection { from: e("0"), to: e("5"), direction: Some(CamTurnDirection::Backward), ..CamTurnSection::default() }])
            .is_ok()
        );
        assert!(with(&|p| p.sections = vec![CamTurnSection { from: e("0"), to: e("5"), ..CamTurnSection::default() }]).is_err());
        // The milling operations take sections that set a feed, not a direction.
        assert!(
            validate_sections(
                &[CamTurnSection {
                    from: e("0"),
                    to: e("5"),
                    feed: Some(CamTurnSectionFeed::Percent { value: Expr::new("50") }),
                    ..CamTurnSection::default()
                }],
                false
            )
            .is_ok()
        );
        assert!(
            validate_sections(
                &[CamTurnSection { from: e("0"), to: e("5"), direction: Some(CamTurnDirection::Backward), ..CamTurnSection::default() }],
                false
            )
            .is_err()
        );
        let many = vec![
            CamTurnSection {
                from: e("0"),
                to: e("5"),
                feed: Some(CamTurnSectionFeed::Percent { value: Expr::new("50") }),
                ..CamTurnSection::default()
            };
            MAX_SECTIONS + 1
        ];
        assert!(validate_sections(&many, false).is_err());
    }

    #[test]
    fn the_other_turning_operations_round_trip_and_name_what_is_missing() {
        let groove = CamTurnGrooveParams { from: e("-20"), to: e("-26"), bottom: e("18"), ..CamTurnGrooveParams::default() };
        assert!(groove.validate().is_ok());
        assert!(CamTurnGrooveParams { from: e("-20"), ..CamTurnGrooveParams::default() }.validate().is_err());
        assert!(CamTurnGrooveParams { contour: Some([2, 4]), from: e("1"), ..CamTurnGrooveParams::default() }.validate().is_err());
        assert!(CamTurnGrooveParams { contour: Some([4, 2]), ..CamTurnGrooveParams::default() }.validate().is_err());
        let ops = [
            CamOperation::TurnGroove { name: "g".into(), tool: 4, params: groove, coolant: solidcraft_machining::Coolant::default() },
            CamOperation::TurnPart {
                name: "p".into(),
                tool: 5,
                params: CamTurnPartParams { chamfer: e("0.5"), ..CamTurnPartParams::default() },
                coolant: solidcraft_machining::Coolant::default(),
            },
            CamOperation::TurnDrill {
                name: "d".into(),
                tool: 6,
                params: CamTurnDrillParams {
                    kind: CamTurnDrillKind::Deep,
                    depth: Expr::new("30"),
                    z: None,
                    peck: e("5"),
                    chip_retract: None,
                    dwell: None,
                    feed: None,
                    speed: None,
                    clearance: None,
                },
                coolant: solidcraft_machining::Coolant::default(),
            },
            CamOperation::TurnThread {
                name: "t".into(),
                tool: 7,
                params: CamTurnThreadParams { diameter: e("20"), pitch: e("1.5"), length: Expr::new("15"), ..CamTurnThreadParams::default() },
                coolant: solidcraft_machining::Coolant::default(),
            },
            CamOperation::TurnDriven {
                name: "b".into(),
                tool: 8,
                params: CamTurnDrivenParams {
                    bolt_circle: Some(CamBoltCircle { count: Expr::new("6"), pcd: Expr::new("40"), start_angle: None, center: None }),
                    ..CamTurnDrivenParams::new(CamDrivenKind::FaceDrill, Expr::new("8"))
                },
                coolant: solidcraft_machining::Coolant::default(),
            },
        ];
        for op in ops {
            op.validate().unwrap();
            assert!(op.is_turning() && op.turn().is_none() && op.geometry().is_none() && op.cut().is_none());
            let back: CamOperation = serde_json::from_str(&serde_json::to_string(&op).unwrap()).unwrap();
            assert_eq!(back, op);
        }
        // A driven operation names what its kind needs, and nothing of the other kinds.
        let d = |kind| CamTurnDrivenParams::new(kind, Expr::new("5"));
        assert!(d(CamDrivenKind::FaceDrill).validate().is_err() && d(CamDrivenKind::FaceMill).validate().is_err());
        assert!(d(CamDrivenKind::LateralDrill).validate().is_err() && d(CamDrivenKind::LateralMill).validate().is_err());
        let place = |z: &str, c: &str| CamLateralPoint { z: Expr::new(z), c: Expr::new(c) };
        assert!(CamTurnDrivenParams { places: vec![place("-20", "0")], ..d(CamDrivenKind::LateralDrill) }.validate().is_ok());
        assert!(
            CamTurnDrivenParams { places: vec![place("-20", "0")], ..d(CamDrivenKind::LateralMill) }.validate().is_err(),
            "a line needs two points"
        );
        assert!(
            CamTurnDrivenParams {
                places: vec![place("-20", "0"), place("-30", "90")],
                holes: vec![CamFacePoint { x: Expr::new("1"), y: Expr::new("1") }],
                ..d(CamDrivenKind::LateralMill)
            }
            .validate()
            .is_err()
        );
        assert!(
            CamTurnDrivenParams { shape: Some(CamDrivenShape::Polygon { corners: Vec::new() }), ..d(CamDrivenKind::FaceMill) }.validate().is_err()
        );
        assert!(CamTurnDrivenParams { depth: Expr::new(" "), ..d(CamDrivenKind::FaceDrill) }.validate().is_err());
        let json = serde_json::json!({"kind": "face_mill", "depth": 3, "shape": {"shape": "rectangle", "width": 12, "height": "h"}, "pocket": true});
        let back: CamTurnDrivenParams = serde_json::from_value(json).unwrap();
        assert!(back.validate().is_ok() && back.depth.as_str() == "3" && back.climb);
        assert!(CamTurnThreadParams { starts: 9, length: Expr::new("5"), ..CamTurnThreadParams::default() }.validate().is_err());
        assert!(CamTurnThreadParams::default().validate().is_err());
    }
}
