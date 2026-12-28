//! What a turning insert can reach, and the cutting data for it.
//!
//! # The machining plane
//!
//! A turning operation is planned in a plane `(x, y)` that is the half section `(r, z)` of the part
//! turned so that the material lies *below* the contour, whatever the side and the chuck:
//!
//! * `x` runs towards the chuck (forward), `x = cz * z` with `cz = -1` when the chuck holds the
//!   stock end with the least Z (the default) and `cz = +1` otherwise;
//! * `y` grows away from the material, `y = s * r` with `s = +1` outside and `s = -1` inside (a bore
//!   is the mirror image of a shaft).
//!
//! # The insert as a wedge
//!
//! The corner of the insert that cuts is two straight edges from the nose, with the nose rounded by
//! the corner radius `rho`. The nose centre is the point the planner moves; the imaginary tip (the
//! corner of the tangents to the axes, what the controller's tool offsets measure) lies `rho` from it
//! along the tool tip orientation, see [`tip_direction`].
//!
//! For a right-hand tool the main edge makes the approach angle `kappa` with the direction of feed
//! (towards the chuck, `+x`), the point angle `eps` of the insert opens from there, so the two edges
//! leave the nose at the angles `kappa` and `kappa + eps` (measured from `+x` towards `+y`) and the
//! trailing edge makes `kappa' = 180 - kappa - eps` with the axis behind the tool. A left-hand tool is
//! this mirrored at `y`, a neutral one is symmetric about `+y`.
//!
//! # What the wedge reaches (the gouge check)
//!
//! Give every point of the finished contour its slope angle `psi`: the direction of the tangent
//! turned so that the air is on its left (`psi = 0` is a cylinder, `+90` a wall that faces the
//! front, a shoulder the tool comes up to, `-90` a wall that faces the chuck, `+x` up to `x`).
//! The nose rests on the contour; the air around it is the half plane left of the tangent, and
//! the wedge must lie in it. The wedge fills the directions `[lo, hi]` from the nose, so
//!
//! ```text
//! at a point with slope psi_a ahead and psi_b behind (equal where the contour is smooth):
//!     lo <= psi_a          the leading edge does not run into what lies ahead
//!     hi <= psi_b + 180°   the trailing edge does not run into what lies behind
//! ```
//!
//! that is `psi <= psi_max = lo` and `psi >= psi_min = hi - 180°` for a smooth contour. For the
//! right-hand tool with `kappa = 93°`, `eps = 55°` (a 93° holder with a D insert): `psi_max = 93°`,
//! `psi_min = -32°`: a shoulder of 90° is reachable with 3° to spare, a wall falling 90° towards the
//! chuck is not (it needs the left-hand tool, `psi_min = -93°`). The check does not depend on the
//! direction the tool travels; the direction only decides which edge cuts (see [`Wedge::lead`]).
//!
//! `relief_offset` (the 3° default) makes the wedge wider by that angle on both sides:
//! `psi_max - offset`, `psi_min + offset`, a margin so the insert cuts freely. The limits are
//! compared with a tolerance of 1e-9 rad, so a shoulder that leaves exactly the margin passes.
//!
//! The clearance angle of the insert (the ISO letter) stands out of this plane: the flank falls
//! away below the rake face, so the plane's wedge is the extreme outline and the limits above come
//! from `kappa` and `eps` alone. The letter is used for a warning when the insert has none (an `N`
//! insert with `relief_offset = 0`).
//!
//! # Cutting data
//!
//! Turning feeds are per revolution. The cutting speed comes from the tool's preset for the material,
//! else the tool; nothing is taken from the milling ranges of the material library. The feed per
//! revolution comes from the same place (the tool's `feed_per_tooth` is the feed per revolution of a
//! turning tool); without one it is worked out from the corner radius: roughing `0.5 * rho` (the usual
//! rule of thumb), finishing `sqrt(8 * rho * Rz)` for the roughness `Rz = 6.3 µm` (the geometric
//! height of the cusps the nose leaves).

use cad_geom::det;

use crate::machine::Machine;
use crate::tool::{Tool, ToolKind};
use crate::turning::{Hand, InsertShape, TurningData};
use crate::{Result, invalid};

/// Which side of the stock the tool works on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TurnSide {
    #[default]
    Outside,
    Inside,
}

/// Slack of every angle comparison (radians).
pub const ANGLE_SLACK: f64 = 1e-9;

/// The wedge of a turning insert in the machining plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wedge {
    /// Directions of the two cutting edges from the nose, from `+x` towards `+y` (radians), `lo <= hi`.
    pub lo: f64,
    pub hi: f64,
    /// Corner radius (mm).
    pub rho: f64,
    /// Cutting edge length (mm) of the insert; the edges are checked over this length.
    pub edge: f64,
    /// A round insert: no straight cutting edges, so no angle limits.
    pub round: bool,
    pub hand: Hand,
    /// Clearance angle of the insert (degrees), where the code gives it.
    pub clearance: Option<f64>,
    /// Direction from the nose centre to the imaginary tip, signs of `(dr, dz)` in the machine's axes.
    pub tip: (f64, f64),
    /// Whether the holder gave an approach angle (otherwise 90° was taken).
    pub kappa_known: bool,
}

/// The direction from the nose centre to the imaginary tip for the tool tip orientation 1 to 9, as
/// `(dr, dz)` with `r` the radius (+ away from the axis) and `z` along the machine's Z (+ towards the
/// tailstock): the usual table of the lathe controls (Haas and Fanuc number them so). `3` is a
/// right-hand outside tool (points to the axis and the chuck), `2` a right-hand boring bar, `4` and `1`
/// their left-hand counterparts, `5` to `8` tips on an axis, `9` the nose centre itself.
pub fn tip_direction(orientation: u8) -> (f64, f64) {
    match orientation {
        1 => (1.0, 1.0),
        2 => (1.0, -1.0),
        3 => (-1.0, -1.0),
        4 => (-1.0, 1.0),
        5 => (0.0, -1.0),
        6 => (0.0, 1.0),
        7 => (1.0, 0.0),
        8 => (-1.0, 0.0),
        _ => (0.0, 0.0),
    }
}

/// The orientation a tool of this hand and side gets when the holder names none.
pub fn default_orientation(hand: Hand, side: TurnSide) -> u8 {
    match (hand, side) {
        (Hand::Right, TurnSide::Outside) => 3,
        (Hand::Left, TurnSide::Outside) => 4,
        (Hand::Right, TurnSide::Inside) => 2,
        (Hand::Left, TurnSide::Inside) => 1,
        (Hand::Neutral, _) => 5,
    }
}

/// The part of an insert's cutting edges that is checked (mm): the planner and the simulation look this far.
pub const REACH: f64 = 8.0;

impl Wedge {
    /// The points whose convex hull is the insert about the nose centre: the nose circle with the two cutting
    /// edges tangent to it, as far as [`REACH`] (the simulation's cutter body).
    pub fn outline_points(&self) -> Vec<[f64; 2]> {
        let mut pts: Vec<[f64; 2]> = Vec::new();
        if self.rho > 1e-9 {
            for k in 0..32 {
                let a = std::f64::consts::TAU * f64::from(k) / 32.0;
                pts.push([self.rho * det::cos(a), self.rho * det::sin(a)]);
            }
        } else {
            pts.push([0.0, 0.0]);
        }
        if !self.round {
            let l = self.edge.min(REACH);
            let (u, v) = ([det::cos(self.lo), det::sin(self.lo)], [det::cos(self.hi), det::sin(self.hi)]);
            // The outward normals of the two edges: the wedge lies to the left of `u` and to the right of `v`.
            let (nu, nv) = ([u[1], -u[0]], [-v[1], v[0]]);
            for (n, d) in [(nu, u), (nv, v)] {
                pts.push([self.rho * n[0], self.rho * n[1]]);
                pts.push([self.rho * n[0] + l * d[0], self.rho * n[1] + l * d[1]]);
            }
            pts.push([l * (u[0] + v[0]), l * (u[1] + v[1])]);
        }
        pts
    }

    /// How far the insert reaches from the nose centre towards the chuck (`+x`, mm, at least the corner radius).
    pub fn forward_extent(&self) -> f64 {
        self.outline_points().iter().map(|p| p[0]).fold(self.rho.max(0.0), f64::max)
    }

    /// How far the insert reaches from the nose centre away from the chuck (`-x`, mm, at least the corner radius).
    pub fn backward_extent(&self) -> f64 {
        self.outline_points().iter().map(|p| -p[0]).fold(self.rho.max(0.0), f64::max)
    }

    /// The largest slope (radians) the wedge follows with `offset` (radians) of clearance, and the
    /// smallest. A round insert has no limits.
    pub fn limits(&self, offset: f64) -> (f64, f64) {
        if self.round {
            return (std::f64::consts::PI, -std::f64::consts::PI);
        }
        (self.lo - offset, self.hi - std::f64::consts::PI + offset)
    }

    /// The angle between the edge that leads and the direction of travel, for a pass towards the
    /// chuck (`forward`) or away from it: the entering angle. A right-hand tool cuts forward with the
    /// main edge (`kappa`) and backward with the other edge (`kappa'`).
    pub fn lead(&self, forward: bool) -> f64 {
        if self.round {
            return std::f64::consts::FRAC_PI_2;
        }
        if forward { self.lo } else { std::f64::consts::PI - self.hi }
    }

    /// Whether the tool is made for travelling towards the chuck.
    pub fn natural_forward(&self) -> bool {
        match self.hand {
            Hand::Right | Hand::Neutral => true,
            Hand::Left => false,
        }
    }

    /// The point angle of the insert (radians); `None` for a round insert.
    pub fn eps(&self) -> Option<f64> {
        (!self.round).then_some(self.hi - self.lo)
    }
}

/// What an operation needs to know of its tool.
#[derive(Clone, Debug)]
pub struct TurnTool {
    pub wedge: Wedge,
    pub turning: TurningData,
    pub number: u32,
    /// The tool tip orientation in force (the holder's, else the one the hand and side give).
    pub orientation: u8,
    pub notes: Vec<String>,
}

/// Reads the tool for a turning operation on `side`. Only a turning tool (not a grooving, parting or
/// thread tool) cuts here.
///
/// # Errors
/// A tool that is no turning tool, one without the insert shape and edge length, a boring side with
/// an outside tool, or an approach angle the insert does not fit.
pub fn turn_tool(tool: &Tool, side: TurnSide) -> Result<TurnTool> {
    if tool.kind != ToolKind::TurningTool {
        return invalid(format!("tool {} is a {}: turning roughs and finishes with a turning tool", tool.number, tool.kind.label()));
    }
    let Some(data) = tool.turning.clone() else {
        return invalid(format!("tool {} has no insert and holder data (turning data)", tool.number));
    };
    let mut data = data;
    if data.insert.shape.is_none() || data.insert.edge_length.is_none() {
        // A code fills what is empty; a code that cannot be read leaves the data as it is.
        let mut filled = data.insert.clone();
        if !filled.code.is_empty() && filled.fill_from_code().is_ok() {
            data.insert = filled;
        }
    }
    let mut notes = Vec::new();
    let Some(shape) = data.insert.shape else {
        return invalid(format!("tool {}: the insert's shape is unknown: enter its ISO code or the shape", tool.number));
    };
    let Some(edge) = data.insert.edge_length else {
        return invalid(format!("tool {}: the insert's cutting edge length is unknown: enter its ISO code or the length", tool.number));
    };
    let round = shape == InsertShape::R;
    let rho = match (data.insert.corner_radius, round) {
        (Some(r), false) => r,
        (_, true) => 0.5 * edge,
        (None, false) => {
            notes.push(format!("tool {} has no corner radius: a sharp tip is assumed", tool.number));
            0.0
        }
    };
    if data.holder.internal && side == TurnSide::Outside {
        return invalid(format!("tool {} is a boring bar (inside): it does not turn the outside", tool.number));
    }
    if !data.holder.internal && side == TurnSide::Inside && data.holder.style != Some(crate::turning::HolderStyle::BoringBar) {
        return invalid(format!("tool {} is an outside tool: set side to outside, or use a boring bar (holder `internal`)", tool.number));
    }
    let hand = data.holder.hand.unwrap_or(Hand::Right);
    if data.holder.hand.is_none() {
        notes.push(format!("tool {} has no hand: right-hand is assumed", tool.number));
    }
    let kappa_deg = match data.holder.approach_angle {
        Some(a) => a,
        None => {
            notes.push(format!("tool {} has no approach angle: 90° is assumed", tool.number));
            90.0
        }
    };
    let eps_deg = shape.point_angle().unwrap_or(180.0);
    let (kappa, eps) = (kappa_deg.to_radians(), eps_deg.to_radians());
    if !round && !(kappa + eps <= std::f64::consts::PI + 1e-9) {
        return invalid(format!(
            "tool {}: the {kappa_deg}° holder and the {eps_deg}° insert do not fit (the sum is above 180°: the trailing edge would point into the cut)",
            tool.number
        ));
    }
    let (lo, hi) = if round {
        (0.0, std::f64::consts::PI)
    } else {
        match hand {
            Hand::Right => (kappa, kappa + eps),
            Hand::Left => (std::f64::consts::PI - kappa - eps, std::f64::consts::PI - kappa),
            Hand::Neutral => (std::f64::consts::FRAC_PI_2 - 0.5 * eps, std::f64::consts::FRAC_PI_2 + 0.5 * eps),
        }
    };
    let orientation = data.holder.tip_orientation.unwrap_or_else(|| default_orientation(hand, side));
    let wedge = Wedge {
        lo,
        hi,
        rho,
        edge,
        round,
        hand,
        clearance: data.insert.clearance,
        tip: tip_direction(orientation),
        kappa_known: data.holder.approach_angle.is_some(),
    };
    Ok(TurnTool { wedge, turning: data, number: tool.number, orientation, notes })
}

/// One pass the tool can take at most, as the planner needs it (mm): the insert's estimate with the
/// edge that leads in the direction of travel. D2 gives the estimate as a rough rule of thumb, so a
/// pass takes `SAFETY` of it.
pub fn max_depth(tool: &TurnTool, forward: bool) -> Option<f64> {
    let mut data = tool.turning.clone();
    let lead = tool.wedge.lead(forward).to_degrees().clamp(1.0, 179.0);
    data.holder.approach_angle = Some(lead);
    data.max_cut_depth()
}

/// How much of the estimated deepest cut an automatic depth uses.
pub const SAFETY: f64 = 0.7;
/// The roughness (mm) the finishing feed is worked out for.
pub const FINISH_RZ: f64 = 0.0063;

/// Cutting data of one operation.
#[derive(Clone, Debug, PartialEq)]
pub struct TurnCutting {
    /// Cutting speed (m/min).
    pub speed: f64,
    /// Feed per revolution (mm) of the operation.
    pub feed: f64,
    /// Highest feed per revolution the corner radius allows (mm), a rule of thumb.
    pub feed_limit: Option<f64>,
    /// Constant surface speed (G96) with this speed, or a fixed spindle speed.
    pub css: bool,
    /// The highest spindle speed (rev/min): the machine's limits, `None` where none is known.
    pub rpm_limit: Option<f64>,
    pub notes: Vec<String>,
}

/// What the user typed (a value left out is worked out).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TypedCutting {
    pub speed: Option<f64>,
    pub feed: Option<f64>,
    /// A limit of the spindle speed (rev/min) for this operation; the machine's limits hold besides it.
    pub rpm_limit: Option<f64>,
}

/// The cutting data for `tool` in the material `material` (its library key), for roughing
/// (`finishing = false`) or finishing.
///
/// # Errors
/// A speed that is not above 0, or no speed anywhere (the tool's preset, the tool): the program does
/// not guess one.
pub fn cutting(
    tool: &Tool,
    wedge: &Wedge,
    material: Option<&str>,
    finishing: bool,
    typed: &TypedCutting,
    machine: Option<&Machine>,
) -> Result<TurnCutting> {
    let mut notes = Vec::new();
    let preset = material.and_then(|m| tool.preset_for(m, false)).and_then(|i| tool.presets.get(i));
    let speed = match typed.speed {
        Some(v) => v,
        None => match preset.and_then(|p| p.cutting_speed).or(tool.cutting_speed) {
            Some(v) => v,
            None => return invalid(format!("tool {} has no cutting speed: enter one in the tool library, or give `speed`", tool.number)),
        },
    };
    if !(speed > 0.0) || !speed.is_finite() {
        return invalid("the cutting speed must be above 0");
    }
    let feed_limit = (wedge.rho > 0.0).then_some(0.8 * wedge.rho);
    let listed = preset.and_then(|p| p.feed_per_tooth).or(tool.feed_per_tooth);
    let feed = match (typed.feed, listed) {
        (Some(v), _) => v,
        (None, Some(v)) => {
            if finishing {
                // A finishing pass takes the roughness feed when the tool's own is coarser.
                match finish_feed(wedge) {
                    Some(f) if f < v => {
                        notes.push(format!(
                            "the feed for finishing is {f:.3} mm/rev from the corner radius and the roughness (the tool's {v} mm/rev is for roughing)"
                        ));
                        f
                    }
                    _ => v,
                }
            } else {
                v
            }
        }
        (None, None) => {
            let worked = if finishing { finish_feed(wedge) } else { (wedge.rho > 0.0).then_some(0.5 * wedge.rho) };
            match worked {
                Some(v) => {
                    notes.push(format!("the feed per revolution ({v:.3} mm) is worked out from the corner radius: the tool has none"));
                    v
                }
                None => {
                    return invalid(format!("tool {} has no feed per revolution and no corner radius to work one out from: enter one", tool.number));
                }
            }
        }
    };
    if !(feed > 0.0) || !feed.is_finite() {
        return invalid("the feed per revolution must be above 0");
    }
    let lathe = machine.map(|m| &m.lathe);
    let css = lathe.is_some_and(|l| l.constant_surface_speed);
    let rpm_limit = [machine.and_then(|m| m.max_spindle_rpm), lathe.and_then(|l| l.css_rpm_limit.filter(|_| css)), typed.rpm_limit]
        .into_iter()
        .flatten()
        .reduce(f64::min);
    Ok(TurnCutting { speed, feed, feed_limit, css, rpm_limit, notes })
}

/// The feed per revolution (mm) that leaves cusps of height `FINISH_RZ`: `sqrt(8 * rho * Rz)`.
pub fn finish_feed(wedge: &Wedge) -> Option<f64> {
    (wedge.rho > 0.0).then(|| det::sqrt(8.0 * wedge.rho * FINISH_RZ))
}

impl TurnCutting {
    /// The spindle speed (rev/min) for cutting at diameter `diameter` (mm): constant surface speed
    /// gives `1000 v / (pi d)` up to the limit, the limit where the diameter is small.
    pub fn rpm_at(&self, diameter: f64) -> f64 {
        let n = if diameter > 1e-6 { 1000.0 * self.speed / (std::f64::consts::PI * diameter) } else { f64::INFINITY };
        match self.rpm_limit {
            Some(most) => n.min(most),
            None => n.min(1.0e6),
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::turning::{Holder, Insert};

    pub(crate) fn tool_with(code: &str, kappa: f64, hand: Hand) -> Tool {
        let mut t = Tool::new(1, ToolKind::TurningTool, 20.0, 12.0);
        let mut insert = Insert { code: code.into(), ..Insert::default() };
        insert.fill_from_code().unwrap();
        t.turning = Some(TurningData {
            insert,
            holder: Holder { approach_angle: Some(kappa), hand: Some(hand), ..Holder::default() },
            ..TurningData::default()
        });
        t.cutting_speed = Some(200.0);
        t
    }

    fn deg(a: f64) -> f64 {
        a.to_degrees()
    }

    #[test]
    fn a_93_degree_holder_with_a_d_insert_reaches_90_up_but_not_90_down() {
        let tool = turn_tool(&tool_with("DNMG150408", 93.0, Hand::Right), TurnSide::Outside).unwrap();
        let w = tool.wedge;
        // kappa 93, eps 55: kappa' = 180 - 93 - 55 = 32.
        assert!((deg(w.lo) - 93.0).abs() < 1e-9 && (deg(w.hi) - 148.0).abs() < 1e-9);
        let (max, min) = w.limits(0.0);
        assert!((deg(max) - 93.0).abs() < 1e-9 && (deg(min) + 32.0).abs() < 1e-9);
        let (max3, min3) = w.limits(3f64.to_radians());
        assert!((deg(max3) - 90.0).abs() < 1e-9 && (deg(min3) + 29.0).abs() < 1e-9);
        // A rising 90° shoulder passes with exactly the 3° margin, a falling one does not.
        assert!(90f64.to_radians() <= max3 + ANGLE_SLACK);
        assert!(-(90f64.to_radians()) < min3 - ANGLE_SLACK);
        // The mirrored (left-hand) tool reaches the falling wall instead: psi_min = -93.
        let left = turn_tool(&tool_with("DNMG150408", 93.0, Hand::Left), TurnSide::Outside).unwrap().wedge;
        let (lmax, lmin) = left.limits(3f64.to_radians());
        assert!((deg(lmax) - 29.0).abs() < 1e-9 && (deg(lmin) + 90.0).abs() < 1e-9);
        assert!(-(90f64.to_radians()) >= lmin - ANGLE_SLACK);
    }

    #[test]
    fn the_edge_that_leads_depends_on_the_direction_and_sets_the_depth() {
        let tool = turn_tool(&tool_with("CNMG120408", 95.0, Hand::Right), TurnSide::Outside).unwrap();
        assert!((deg(tool.wedge.lead(true)) - 95.0).abs() < 1e-9);
        // Backward the other edge leads: 180 - 95 - 80 = 5°.
        assert!((deg(tool.wedge.lead(false)) - 5.0).abs() < 1e-9);
        let (fwd, back) = (max_depth(&tool, true).unwrap(), max_depth(&tool, false).unwrap());
        assert!((fwd - 8.0 * det::sin(95f64.to_radians())).abs() < 1e-9, "{fwd}");
        assert!((back - 8.0 * det::sin(5f64.to_radians())).abs() < 1e-9, "{back}");
    }

    #[test]
    fn a_round_insert_has_no_angle_limits_and_its_radius_is_half_the_edge() {
        let mut t = Tool::new(2, ToolKind::TurningTool, 20.0, 12.0);
        t.turning = Some(TurningData {
            insert: Insert { shape: Some(InsertShape::R), edge_length: Some(10.0), ..Insert::default() },
            ..TurningData::default()
        });
        let tool = turn_tool(&t, TurnSide::Outside).unwrap();
        assert_eq!(tool.wedge.rho, 5.0);
        let (max, min) = tool.wedge.limits(0.1);
        assert!(max >= std::f64::consts::PI && min <= -std::f64::consts::PI);
    }

    #[test]
    fn tools_that_do_not_turn_here_are_refused_and_the_side_is_checked() {
        let mut groove = tool_with("DNMG150408", 93.0, Hand::Right);
        groove.kind = ToolKind::GroovingTool;
        assert!(turn_tool(&groove, TurnSide::Outside).is_err());
        let mut mill = Tool::new(1, ToolKind::FlatEndmill, 6.0, 12.0);
        assert!(turn_tool(&mill, TurnSide::Outside).is_err());
        mill.kind = ToolKind::TurningTool;
        assert!(turn_tool(&mill, TurnSide::Outside).is_err());
        // An outside tool does not bore, a boring bar does not turn the outside.
        let outside = tool_with("DNMG150408", 93.0, Hand::Right);
        assert!(turn_tool(&outside, TurnSide::Inside).is_err());
        let mut bar = tool_with("CCMT060204", 95.0, Hand::Right);
        bar.turning.as_mut().unwrap().holder.internal = true;
        assert!(turn_tool(&bar, TurnSide::Inside).is_ok());
        assert!(turn_tool(&bar, TurnSide::Outside).is_err());
        // A holder and an insert that cannot be put together.
        assert!(turn_tool(&tool_with("VNMG160408", 150.0, Hand::Right), TurnSide::Outside).is_err());
    }

    #[test]
    fn cutting_data_needs_a_speed_and_works_the_feed_out_from_the_radius() {
        let mut t = tool_with("CNMG120408", 95.0, Hand::Right);
        let w = turn_tool(&t, TurnSide::Outside).unwrap().wedge;
        let rough = cutting(&t, &w, None, false, &TypedCutting::default(), None).unwrap();
        assert_eq!((rough.speed, rough.feed), (200.0, 0.4));
        let fin = cutting(&t, &w, None, true, &TypedCutting::default(), None).unwrap();
        assert!((fin.feed - det::sqrt(8.0 * 0.8 * 0.0063)).abs() < 1e-12, "{}", fin.feed);
        assert_eq!(rough.feed_limit, Some(0.8 * 0.8));
        // The tool's own feed counts, a coarser one than the roughness allows is lowered for finishing.
        t.feed_per_tooth = Some(0.3);
        assert_eq!(cutting(&t, &w, None, false, &TypedCutting::default(), None).unwrap().feed, 0.3);
        assert!(cutting(&t, &w, None, true, &TypedCutting::default(), None).unwrap().feed < 0.3);
        assert_eq!(cutting(&t, &w, None, false, &TypedCutting { feed: Some(0.15), speed: Some(120.0), rpm_limit: None }, None).unwrap().speed, 120.0);
        t.cutting_speed = None;
        assert!(cutting(&t, &w, None, false, &TypedCutting::default(), None).is_err());
        assert!(cutting(&t, &w, None, false, &TypedCutting { speed: Some(0.0), feed: None, rpm_limit: None }, None).is_err());
    }

    #[test]
    fn the_spindle_follows_the_diameter_up_to_the_limit() {
        let c = TurnCutting { speed: 200.0, feed: 0.2, feed_limit: None, css: true, rpm_limit: Some(3000.0), notes: Vec::new() };
        assert!((c.rpm_at(40.0) - 1000.0 * 200.0 / (std::f64::consts::PI * 40.0)).abs() < 1e-9);
        assert_eq!(c.rpm_at(10.0), 3000.0);
        assert_eq!(c.rpm_at(0.0), 3000.0);
    }

    #[test]
    fn the_tip_orientation_table_and_the_defaults() {
        assert_eq!(tip_direction(3), (-1.0, -1.0));
        assert_eq!(tip_direction(9), (0.0, 0.0));
        assert_eq!(default_orientation(Hand::Right, TurnSide::Outside), 3);
        assert_eq!(default_orientation(Hand::Right, TurnSide::Inside), 2);
        let tool = turn_tool(&tool_with("DNMG150408", 93.0, Hand::Right), TurnSide::Outside).unwrap();
        assert_eq!(tool.orientation, 3);
    }
}
