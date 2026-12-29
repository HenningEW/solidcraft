//! Which side of a chain of picked edges the tool stands on. The edges are picked in any order and any
//! direction, so "left" or "right" of a chain says nothing about the part. Here the side is worked out from the
//! geometry (`outside`, `inside`) or from the part itself (`auto`: the side without part material), and every
//! chain is turned round where needed so that the tool is on the right of the direction of travel (climb
//! milling) or on the left (conventional milling) on all of them.
use cad_values::{Loop2, Seg2, Vec2, Vec3};
use serde_json::{Value, json};
use solidcraft_doc::machining::{CamEdgeRef, CamPathSide, CamSetup, CamSide};
use solidcraft_geom::prelude::*;
use solidcraft_kernel::PointClass;
use solidcraft_machining::{Chain, PathSide};

use super::machining::{WorkFrame, work_frame};
use crate::Session;

/// How far beside the chain the part is looked at (mm).
const PROBE: f64 = 0.1;
/// How far above and below a level the part is looked at (mm).
const LIFT: f64 = 0.05;
/// Most points looked at per chain.
const SAMPLES: usize = 24;

/// What was worked out for a set of chains.
pub(super) struct Sided {
    /// The chains, turned round where needed.
    pub chains: Vec<Chain>,
    /// The side every chain now has the tool on; `None`: the chains and the side given stay as they are.
    pub path_side: Option<PathSide>,
    /// `side_detected` of the reply of the operation.
    pub info: Value,
    pub warnings: Vec<String>,
}

/// Part material beside one chain: how many of the looks beside it, left and right of the direction, met material.
#[derive(Clone, Copy, Default)]
struct Blocked {
    left: usize,
    right: usize,
}

impl Blocked {
    /// Which side is free of material (`Some(true)`: the left one); `None` when neither is clearly freer.
    fn free_left(self) -> Option<bool> {
        match self.left.cmp(&self.right) {
            std::cmp::Ordering::Less => Some(true),
            std::cmp::Ordering::Greater => Some(false),
            std::cmp::Ordering::Equal => None,
        }
    }
}

/// The unit direction of `seg` at `t` (0..1) by two points close to it.
fn direction(seg: &Seg2, t: f64) -> Option<Vec2> {
    let (a, b) = ((t - 0.01).max(0.0), (t + 0.01).min(1.0));
    (seg.point_at(b) - seg.point_at(a)).normalized()
}

/// The points of a chain part material is looked at beside, with the direction of the chain there.
fn samples(chain: &Chain) -> Vec<(Vec2, Vec2)> {
    let mut all = Vec::new();
    for seg in &chain.segs {
        for t in [0.25, 0.5, 0.75] {
            if let Some(d) = direction(seg, t) {
                all.push((seg.point_at(t), d));
            }
        }
    }
    let step = all.len().div_ceil(SAMPLES).max(1);
    all.into_iter().step_by(step).collect()
}

/// Whether the part has material at the work point `(p, z)`.
fn solid_at(s: &Session, frame: &WorkFrame, p: Vec2, z: f64) -> bool {
    let world: Vec3 = frame.o + frame.x * p.x + frame.y * p.y + frame.z * z;
    s.model.state().bodies.iter().any(|b| b.body.classify_point(world).is_ok_and(|c| c == PointClass::Inside))
}

/// Part material beside `chain` at the levels the tool cuts (`low`..`high`) and just above and below the edges (`edge`).
fn blocked(s: &Session, frame: &WorkFrame, chain: &Chain, low: f64, high: f64, edge: f64) -> Blocked {
    let mut levels = vec![edge - LIFT, edge + LIFT];
    if high > low + 4.0 * LIFT {
        levels.extend([low + LIFT, 0.5 * (low + high), high - LIFT]);
    } else {
        levels.push(low + LIFT);
    }
    let mut out = Blocked::default();
    for (p, d) in samples(chain) {
        let n = d.perp() * PROBE;
        for z in &levels {
            if solid_at(s, frame, p + n, *z) {
                out.left += 1;
            }
            if solid_at(s, frame, p - n, *z) {
                out.right += 1;
            }
        }
    }
    out
}

/// The level of the picked edges a chain is made of: the one of the edge picked nearest its start.
fn edge_level(frame: &WorkFrame, edges: &[CamEdgeRef], chain: &Chain) -> f64 {
    let start = chain.segs.first().map_or(Vec2::new(0.0, 0.0), |g| g.start());
    edges
        .iter()
        .map(|e| frame.local(e.at_vec()))
        .min_by(|a, b| Vec2::new(a.x, a.y).dist(start).total_cmp(&Vec2::new(b.x, b.y).dist(start)))
        .map_or(0.0, |p| p.z)
}

/// Whether a closed chain runs counter-clockwise (the enclosed area is on its left).
fn ccw(chain: &Chain) -> bool {
    Loop2 { segs: chain.segs.clone() }.signed_area() > 0.0
}

fn reversed(chain: &Chain) -> Chain {
    Chain { segs: chain.segs.iter().rev().map(|g| g.reversed()).collect(), closed: chain.closed }
}

fn side_name(left: bool) -> &'static str {
    if left { "left" } else { "right" }
}

/// Works out the tool's side of each chain and turns the chains so that all of them have it on the same side of
/// the direction of travel. `mode` is the operation's `side`; `given` its `path_side` (kept for `on`, and for open
/// chains nothing can be said about); `low`/`high` the depth range the tool cuts.
#[allow(clippy::too_many_arguments)]
pub(super) fn sort_chains(
    s: &Session,
    setup: &CamSetup,
    edges: &[CamEdgeRef],
    chains: &[Chain],
    mode: CamSide,
    given: CamPathSide,
    climb: bool,
    (low, high): (f64, f64),
) -> std::result::Result<Sided, String> {
    let mode_name = match mode {
        CamSide::Auto => "auto",
        CamSide::Outside => "outside",
        CamSide::Inside => "inside",
        CamSide::On => "on",
    };
    if mode == CamSide::On || given == CamPathSide::On {
        let info = json!({"mode": mode_name, "tool_side": "on", "chains": []});
        return Ok(Sided { chains: chains.to_vec(), path_side: None, info, warnings: Vec::new() });
    }
    let frame = work_frame(setup)?;
    let wanted_left = !climb;
    let mut out = Vec::with_capacity(chains.len());
    let mut notes: Vec<Value> = Vec::new();
    let mut warnings: Vec<String> = Vec::new();
    for chain in chains {
        let level = edge_level(&frame, edges, chain);
        let around = blocked(s, &frame, chain, low.min(high), low.max(high), level);
        let free = around.free_left();
        let mut ambiguous = false;
        // The tool's side looking along the chain as picked.
        let left = match (mode, chain.closed) {
            (CamSide::Outside | CamSide::Inside, true) => {
                let outside = mode == CamSide::Outside;
                // Counter-clockwise: the enclosed area is on the left.
                let left = ccw(chain) != outside;
                // Said outside or inside on purpose: followed, but the part standing there is reported.
                if free.is_some_and(|f| f != left) {
                    warnings.push(format!(
                        "side {mode_name}: the tool stands on part material there (the side without material is the {} one): choose auto to leave it to SolidCraft",
                        if mode == CamSide::Outside { "inside" } else { "outside" }
                    ));
                }
                left
            }
            (CamSide::Outside | CamSide::Inside, false) | (CamSide::Auto, _) => match free {
                // Outside: the side without material; inside (open chains only): the side with it.
                Some(f) => f == (mode != CamSide::Inside),
                None => {
                    ambiguous = true;
                    warnings.push(if chain.closed {
                        "side auto: the part has material on both sides of a contour or on none: the tool is put outside".to_owned()
                    } else {
                        "side: an open chain of edges has no material side that can be told: the tool stays on the side `path_side` gives".to_owned()
                    });
                    if chain.closed { !ccw(chain) } else { given != CamPathSide::Right }
                }
            },
            (CamSide::On, _) => given != CamPathSide::Right,
        };
        let turned = left != wanted_left;
        out.push(if turned { reversed(chain) } else { chain.clone() });
        let enclosed_left = chain.closed.then(|| ccw(chain));
        let kind = match enclosed_left {
            Some(c) if c == left => "inside_contour",
            Some(_) => "outside_contour",
            None => "open",
        };
        // Sides as the normalised chain has them.
        let material_left = free.map(|f| if turned { f } else { !f });
        notes.push(json!({
            "kind": kind,
            "tool_side": side_name(wanted_left),
            "material_side": match material_left {
                Some(m) => side_name(m),
                None => "unknown",
            },
            "reversed": turned,
            "ambiguous": ambiguous,
        }));
    }
    let first = notes.first().cloned().unwrap_or(Value::Null);
    let info = json!({
        "mode": mode_name,
        "tool_side": side_name(wanted_left),
        "kind": first.get("kind").cloned().unwrap_or(Value::Null),
        "ambiguous": notes.iter().any(|n| n.get("ambiguous") == Some(&Value::Bool(true))),
        "chains": notes,
    });
    warnings.dedup();
    Ok(Sided { chains: out, path_side: Some(if wanted_left { PathSide::Left } else { PathSide::Right }), info, warnings })
}
