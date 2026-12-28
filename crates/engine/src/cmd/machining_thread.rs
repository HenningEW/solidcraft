//! Thread milling in a CAM setup: picked holes (internal threads) or cylindrical faces of bosses
//! (external ones), the thread's size from the model or ISO metric coarse, and the toolpath of
//! `solidcraft_machining::thread_mill`.

use cad_values::Vec3;
use serde_json::Value;
use solidcraft_doc::machining::{CamFaceRef, CamGeometry, CamSetup, CamThreadHand, CamThreadParams, MAX_REGIONS, default_thread_params};
use solidcraft_doc::thread_forms::ThreadHand;
use solidcraft_geom::prelude::*;
use solidcraft_kernel::cylinder_between_rims;
use solidcraft_machining::{Cut, Heights, ISO_COARSE, Planned, ThreadParams, ThreadTarget, Tool, iso_coarse_pitch, thread_mill};

use super::machining::{WorkFrame, eval_len, holes_geometry, picked_holes, work_frame};
use super::machining_holes::{FULL_TURN, turn_of};
use crate::params::{bad, bool_, expr, num, str_, vec3};
use crate::{Result, Session};
use cad_geom::det::DetMath;

/// The picks of the operation: `bosses` for external threads, else holes as drilling picks them.
pub(super) fn geometry(s: &Session, cmd: &str, p: &Value, setup: &CamSetup) -> Result<CamGeometry> {
    let Some(bosses) = p.get("bosses").filter(|v| !v.is_null()) else { return holes_geometry(s, cmd, p, setup) };
    if ["seed", "seeds", "faces"].iter().any(|k| p.get(*k).is_some_and(|v| !v.is_null())) {
        return Err(bad(cmd, "give `seeds` (internal threads) or `bosses` (external threads), not both"));
    }
    let list = bosses
        .as_array()
        .filter(|a| !a.is_empty() && a.len() <= MAX_REGIONS)
        .ok_or_else(|| bad(cmd, "`bosses` must be a list of {body, at: [x,y,z] on the cylindrical face | name}"))?;
    let state = s.model.state();
    let mut faces = Vec::new();
    for v in list {
        let body = str_(v, "body").filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "each boss needs `body`"))?;
        let at = match v.get("at").filter(|a| !a.is_null()) {
            None => None,
            Some(a) => Some(vec3(a).filter(|q| q.is_finite()).ok_or_else(|| bad(cmd, "`at` must be [x, y, z]"))?),
        };
        let name = match str_(v, "name").filter(|n| !n.is_empty()) {
            Some(name) => name.to_string(),
            None => {
                let at = at.ok_or_else(|| bad(cmd, "each boss needs `name` or `at`"))?;
                let model = state.body(body).ok_or_else(|| bad(cmd, format!("no body `{body}`")))?;
                solidcraft_doc::naming::face_name_at_body(model, at).ok_or_else(|| bad(cmd, format!("no face of `{body}` at the point given")))?
            }
        };
        let at = at.map_or([0.0; 3], |q| [q.x, q.y, q.z]);
        faces.push(CamFaceRef { body: body.to_string(), name, at });
    }
    Ok(CamGeometry::Faces { faces })
}

/// The settings of `machining.op.thread`.
pub(super) fn params(cmd: &str, p: &Value) -> Result<CamThreadParams> {
    let mut out = default_thread_params();
    out.diameter = expr(p, "diameter");
    out.pitch = expr(p, "pitch");
    out.length = expr(p, "length");
    out.hand = match str_(p, "hand") {
        None => None,
        Some("right") => Some(CamThreadHand::Right),
        Some("left") => Some(CamThreadHand::Left),
        Some(other) => return Err(bad(cmd, format!("`hand` must be right or left (not `{other}`)"))),
    };
    if let Some(v) = bool_(p, "climb") {
        out.climb = v;
    }
    for (key, slot) in [("passes", &mut out.passes), ("spring_passes", &mut out.spring_passes)] {
        if let Some(n) = num(p, key) {
            if !(0.0..=100.0).contains(&n) || n.fract() != 0.0 {
                return Err(bad(cmd, format!("`{key}` must be a whole number")));
            }
            *slot = n as u32;
        }
    }
    if let Some(v) = expr(p, "allowance") {
        out.allowance = v;
    }
    if let Some(v) = expr(p, "lead_clearance") {
        out.lead_clearance = v;
    }
    Ok(out)
}

/// A bore or boss before its thread size is known.
struct Place {
    body: String,
    /// A point of the axis in the model and its direction.
    point: Vec3,
    axis: Vec3,
    x: f64,
    y: f64,
    top: f64,
    bottom: f64,
    through: bool,
    radius: f64,
}

/// The picked bosses as they are on the model now.
fn bosses(s: &Session, frame: &WorkFrame, faces: &[CamFaceRef]) -> std::result::Result<Vec<Place>, String> {
    let state = s.model.state();
    let mut out: Vec<Place> = Vec::new();
    for face in faces {
        let model = state.body(&face.body).ok_or_else(|| format!("body `{}` is gone", face.body))?;
        let (index, ..) =
            solidcraft_doc::naming::face_on_body(model, &face.name, face.at_vec()).ok_or_else(|| format!("its face on `{}` is gone", face.body))?;
        let c = cylinder_between_rims(&model.body, index)
            .filter(|c| !c.internal)
            .ok_or("a picked face is not the outside of a cylinder (the wall of a hole is picked with `seeds`)")?;
        let (o, a) = (c.axis_point, *c.axis);
        if a.dot(frame.z).abs() < 1.0 - 1e-6 {
            return Err("a picked boss does not stand along the tool axis".into());
        }
        if turn_of(&model.body, index, o, a) < FULL_TURN {
            return Err("a picked face does not go all the way round: it is no boss".into());
        }
        let (e0, e1) = (frame.local(o + a * c.start), frame.local(o + a * c.end));
        let (top, bottom) = (e0.z.max(e1.z), e0.z.min(e1.z));
        if !out.iter().any(|p| (p.x - e0.x).abs() < 1e-6 && (p.y - e0.y).abs() < 1e-6 && (p.top - top).abs() < 1e-6) {
            out.push(Place { body: face.body.clone(), point: o, axis: a, x: e0.x, y: e0.y, top, bottom, through: false, radius: c.radius });
        }
    }
    Ok(out)
}

/// Most rays of the room check per boss. A large boss with a small cutter would need more: the
/// steps are then widened evenly.
const MAX_ROOM_SAMPLES: f64 = 8000.0;

/// Whether all the room round each boss that the tool passes through is free of material: rays up
/// the tool axis from just above the boss's foot, on rings from the boss out to `clearance` plus
/// the tool's diameter, the rings and the rays along a ring at most half the tool radius apart.
///
/// The setup's stock is not checked: it surrounds every boss until it is machined away, and what
/// the operations before this one have removed of it is only worked out for roughing.
fn check_room(s: &Session, frame: &WorkFrame, places: &[Place], tool: &Tool, clearance: f64) -> std::result::Result<(), String> {
    let state = s.model.state();
    let r = tool.radius();
    for p in places {
        let inner = p.radius + 0.05;
        let outer = p.radius + clearance + 2.0 * r;
        let mut step = (0.5 * r).max(0.01);
        let needed = ((outer - inner) / step + 1.0) * std::f64::consts::TAU * outer / step;
        if needed > MAX_ROOM_SAMPLES {
            step *= (needed / MAX_ROOM_SAMPLES).sqrt();
        }
        let rings = ((outer - inner) / step).ceil().max(1.0) as u32;
        for i in 0..=rings {
            let ring = inner + (outer - inner) * f64::from(i) / f64::from(rings);
            let count = (std::f64::consts::TAU * ring / step).ceil().max(24.0) as u32;
            for k in 0..count {
                let angle = std::f64::consts::TAU * f64::from(k) / f64::from(count);
                let from =
                    frame.o + frame.x * (p.x + ring * angle.det_cos()) + frame.y * (p.y + ring * angle.det_sin()) + frame.z * (p.bottom + 0.05);
                if state.bodies.iter().any(|b| b.body.ray_meeting(from, frame.z).is_ok_and(|hit| hit.is_some())) {
                    return Err(format!("something stands beside the boss at X{:.3} Y{:.3}: the thread mill has no room to come down", p.x, p.y));
                }
            }
        }
    }
    Ok(())
}

/// The ISO metric coarse size a bore (its tap drill) or a boss (its nominal diameter) fits.
fn fitting_size(internal: bool, diameter: f64) -> Option<f64> {
    let off = |(major, pitch): (f64, f64)| {
        if internal {
            (diameter - (major - pitch)).abs().min((diameter - solidcraft_machining::minor_internal(major, pitch)).abs())
        } else {
            (diameter - major).abs()
        }
    };
    ISO_COARSE.iter().copied().map(|size| (off(size), size.0)).filter(|(d, _)| *d <= 0.25).min_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, major)| major)
}

/// The toolpath of a thread milling operation.
pub(super) fn build(
    s: &Session,
    setup: &CamSetup,
    geometry: &CamGeometry,
    params: &CamThreadParams,
    cut: &Cut,
    tool: &Tool,
) -> std::result::Result<Planned, String> {
    let frame = work_frame(setup)?;
    let internal = matches!(geometry, CamGeometry::Holes { .. });
    let places: Vec<Place> = match geometry {
        CamGeometry::Holes { .. } => picked_holes(s, setup, geometry)?
            .into_iter()
            .map(|h| Place {
                body: h.body,
                point: h.open_at,
                axis: h.axis,
                x: h.x,
                y: h.y,
                top: h.top_z,
                bottom: h.floor_z,
                through: h.through,
                radius: h.diameter * 0.5,
            })
            .collect(),
        CamGeometry::Faces { faces } => bosses(s, &frame, faces)?,
        _ => return Err("thread milling works on picked holes or cylindrical faces".into()),
    };
    let length = |e: &Option<solidcraft_doc::Expr>, key: &str| e.as_ref().map(|e| eval_len(s, e, key)).transpose();
    let (diameter, pitch, depth) = (length(&params.diameter, "diameter")?, length(&params.pitch, "pitch")?, length(&params.length, "length")?);
    let allowance = eval_len(s, &params.allowance, "allowance")?;
    let lead_clearance = eval_len(s, &params.lead_clearance, "lead_clearance")?;
    if !internal {
        if !(0.1..=100.0).contains(&lead_clearance) {
            return Err("the lead clearance must be 0.1 to 100 mm".into());
        }
        check_room(s, &frame, &places, tool, lead_clearance)?;
    }
    let state = s.model.state();
    let mut targets = Vec::with_capacity(places.len());
    for p in &places {
        // The thread the model has on this bore or boss.
        let modelled = state.threads.iter().find(|t| {
            let off = t.axis_point - p.point;
            t.internal == internal && t.body == p.body && t.axis.cross(p.axis).len() < 1e-6 && (off - p.axis * off.dot(p.axis)).len() < 0.05
        });
        let major = diameter
            .or_else(|| modelled.map(|t| t.major_diameter))
            .or_else(|| fitting_size(internal, p.radius * 2.0))
            .ok_or_else(|| format!("no ISO metric coarse thread fits {:.3} mm: give `diameter` and `pitch`", p.radius * 2.0))?;
        let modelled_here = modelled.filter(|t| (t.major_diameter - major).abs() < 1e-3);
        if pitch.is_none() && modelled_here.is_some_and(|t| t.starts > 1) {
            return Err("threads with several starts are not milled yet".into());
        }
        let step = pitch
            .or_else(|| modelled_here.map(|t| t.pitch))
            .or_else(|| iso_coarse_pitch(major))
            .ok_or_else(|| format!("{major} mm has no ISO metric coarse pitch: give `pitch`"))?;
        let left_hand = match (params.hand, modelled_here.map(|t| t.hand)) {
            (Some(hand), _) => hand == CamThreadHand::Left,
            (None, Some(ThreadHand::Both)) => return Err("the model's thread has both hands: give `hand`".into()),
            (None, hand) => hand == Some(ThreadHand::Left),
        };
        // A modelled thread shorter than its bore keeps its length.
        let drawn = modelled_here.map(|t| (t.end - t.start).abs()).filter(|l| *l > 0.0 && *l < p.top - p.bottom - step);
        targets.push(ThreadTarget {
            x: p.x,
            y: p.y,
            top: p.top,
            bottom: p.bottom,
            through: p.through,
            radius: p.radius,
            major,
            pitch: step,
            left_hand,
            length: depth.or(drawn),
        });
    }
    // The retract height is a distance above every thread's own top.
    let rise = cut.heights.retract - cut.heights.top;
    let top = targets.iter().map(|t| t.top).fold(f64::NEG_INFINITY, f64::max);
    let heights = Heights { clearance: cut.heights.clearance.max(top + rise), retract: top + rise, top, bottom: top };
    let settings =
        ThreadParams { internal, climb: params.climb, passes: params.passes, spring_passes: params.spring_passes, allowance, lead_clearance };
    thread_mill(&targets, tool, &settings, &Cut { heights, ..*cut }).map_err(|e| e.to_string())
}
