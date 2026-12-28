//! Chamfering and deburring: a chamfer mill follows an outline at the height and distance where
//! its cone cuts the wanted chamfer. The path itself comes from the contour planner, run with a
//! stand-in tool whose radius is the computed distance of the tool axis from the edge.

use cad_values::Region2;

use crate::ContourParams;
use crate::ops::contour;
use crate::params::{ChamferParams, Cut, Feeds, Heights, Side};
use crate::path::Toolpath;
use crate::tool::{Tool, ToolKind};
use crate::{Result, invalid};
use cad_geom::det::DetMath;

/// Where a chamfer mill goes to cut a chamfer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChamferPlan {
    /// Z the tool tip goes to.
    pub tip_z: f64,
    /// Distance of the tool axis from the edge, on the tool's side (mm).
    pub offset: f64,
    /// Depth of the chamfer below the edge (mm).
    pub depth: f64,
    /// Radius of the cone where it meets the face (mm).
    pub top_radius: f64,
    /// Half the tool's tip angle (degrees): the chamfer's angle from the tool axis.
    pub half_angle: f64,
}

fn half_angle(tool: &Tool) -> f64 {
    tool.tip_angle.unwrap_or(90.0) * 0.5
}

/// The tool Z and radial offset that give a chamfer of `params.width` on an edge at `edge_z`.
pub fn plan(tool: &Tool, params: &ChamferParams, edge_z: f64) -> Result<ChamferPlan> {
    tool.validate()?;
    if !matches!(tool.kind, ToolKind::ChamferMill | ToolKind::SpotDrill) {
        return invalid(format!("a {} cannot chamfer: use a chamfer mill", tool.kind.label()));
    }
    if !(params.width > 0.0 && params.width <= 1.0e3) || !(0.0..=1.0e3).contains(&params.tip_offset) {
        return invalid("the chamfer width must be above 0 and the tip offset 0 or more");
    }
    if !edge_z.is_finite() {
        return invalid("the edge height must be a finite number");
    }
    let half = half_angle(tool);
    let tan = half.to_radians().det_tan();
    if !(tan > 1e-6) || !tan.is_finite() {
        return invalid("the tool's tip angle does not make a chamfer");
    }
    let depth = params.width / tan;
    let tip_flat = if tool.kind == ToolKind::ChamferMill { tool.tip_diameter.unwrap_or(0.0) } else { 0.0 };
    let offset = tip_flat * 0.5 + params.tip_offset * tan;
    let top_radius = offset + params.width;
    if top_radius > tool.radius() + 1e-9 {
        return invalid(format!(
            "the tool is too small for that chamfer: the cone needs a radius of {top_radius:.3} mm at the face, the tool has {:.3} mm",
            tool.radius()
        ));
    }
    if depth + params.tip_offset > tool.flute_length + 1e-9 {
        return invalid("the chamfer needs more cutting length than the tool has");
    }
    Ok(ChamferPlan { tip_z: edge_z - depth - params.tip_offset, offset, depth, top_radius, half_angle: half })
}

/// Chamfers the boundaries of `regions` at `cut.heights.top`.
pub fn chamfer(regions: &[Region2], tool: &Tool, params: &ChamferParams, cut: &Cut) -> Result<Toolpath> {
    cut.heights.validate()?;
    cut.feeds.validate()?;
    if params.side == Side::On {
        return invalid("a chamfer is on the outside or the inside of its outline");
    }
    let p = plan(tool, params, cut.heights.top)?;
    // The stand-in: a flat mill as wide as the tool axis is far from the edge (or the edge itself
    // when the tool axis runs on it).
    let on_edge = p.offset < 1e-6;
    let mut stand_in =
        Tool::new(tool.number, ToolKind::FlatEndmill, if on_edge { 1.0e-3 } else { p.offset * 2.0 }, p.depth + params.tip_offset + 1.0);
    stand_in.flutes = tool.flutes;
    let heights = Heights { clearance: cut.heights.clearance, retract: cut.heights.retract, top: p.tip_z, bottom: p.tip_z };
    if heights.clearance < heights.retract || heights.retract < heights.top {
        return invalid("the clearance and retract heights must lie above the chamfer");
    }
    let run = Cut { heights, feeds: Feeds { cut: cut.feeds.cut, plunge: cut.feeds.plunge }, stepdown: 1.0, link: Default::default() };
    let side = if on_edge { Side::On } else { params.side };
    let contour_params = ContourParams {
        side,
        climb: params.climb,
        stock_to_leave: 0.0,
        tolerance: params.tolerance,
        ramp_angle: 0.0,
        stock_to_leave_axial: 0.0,
        options: Default::default(),
    };
    contour(regions, &stand_in, &contour_params, &run)
}
