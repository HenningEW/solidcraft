//! Hole recognition for drilling: which holes a model has, where, how deep, and which of them a
//! setup's tool can reach. A hole is a full inner cylinder (material outside it), together with
//! the coaxial cylinders and cones that continue it: the counterbore, the countersink, the drill
//! point. It is read from the kernel's exact faces, never from a mesh.

use cad_values::Vec3;
use serde_json::{Value, json};
use solidcraft_doc::ModelBody;
use solidcraft_doc::machining::{CamFaceRef, CamGeometry, CamHoleSeed, CamSetup};
use solidcraft_geom::prelude::*;
use solidcraft_kernel::{PointClass, cone_face, cylinder_between_rims, edge_circle, face_edge_indices};

use super::CommandSpec;
use super::machining::{WorkFrame, work_frame};
use crate::params::bad;
use crate::schema::machining::{HoleInfo, HolesFindParams, HolesFindResult};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};
use cad_geom::det::DetMath;

const CONTRACT: TypedContract<HolesFindParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[CommandSpec::new("machining.holes.find", "Find Holes", crate::checked!("machining.holes.find", find_cmd))
    .icon("hole")
    .noundo()
    .contract(&CONTRACT)
    .output(output_schema_for::<HolesFindResult>)
    .params(
        "setup; body?: only this body; seed?: {body, at: [x,y,z] on the hole's wall}; diameter_tolerance? (mm, default 0.01) → \
             {setup, seed_diameter?, holes: [{body, position, position_work, axis, diameter, depth, depth_with_tip, through, top_z, bottom_z, \
             floor_z, kind, thread?, reachable, reason?, selected}]}. A hole is a full inner cylinder with its coaxial counterbore, \
             countersink and drill point; reachable means its axis is the setup's tool axis, its opening faces the spindle and no body \
             lies above the opening. With a seed, `selected` marks every reachable hole of the seed's diameter",
    )];

/// Most holes one call recognises.
const MAX_HOLES: usize = 5000;
/// Two measures closer than this are the same (mm).
const SAME: f64 = 1e-3;
/// A cylinder that spans less than this of a full turn is not a hole (a slot's end, a boss).
pub(super) const FULL_TURN: f64 = 5.2;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum HoleKind {
    Plain,
    Counterbore,
    Countersink,
    Threaded,
}

impl HoleKind {
    fn name(self) -> &'static str {
        match self {
            HoleKind::Plain => "plain",
            HoleKind::Counterbore => "counterbore",
            HoleKind::Countersink => "countersink",
            HoleKind::Threaded => "threaded",
        }
    }
}

/// A stretch of the hole's wall: depth below the opening and the radius at both ends.
#[derive(Clone, Copy, Debug)]
struct Span {
    d0: f64,
    d1: f64,
    r0: f64,
    r1: f64,
    cone: bool,
}

#[derive(Clone, Debug)]
pub(super) struct Hole {
    pub body: String,
    pub faces: Vec<usize>,
    /// Centre of the opening and the unit direction out of it (model).
    pub open_at: Vec3,
    pub axis: Vec3,
    pub entry_radius: f64,
    pub diameter: f64,
    pub depth: f64,
    pub depth_with_tip: f64,
    pub through: bool,
    pub kind: HoleKind,
    pub thread: Option<String>,
    pub reachable: bool,
    pub reason: Option<String>,
    /// Work coordinates of the opening, and the work Z of the end of the bore and of the bottom.
    pub x: f64,
    pub y: f64,
    pub top_z: f64,
    pub floor_z: f64,
    pub bottom_z: f64,
    spans: Vec<Span>,
}

impl Hole {
    /// Radius of the wall at `depth` below the opening.
    fn radius_at(&self, depth: f64) -> Option<f64> {
        self.spans
            .iter()
            .filter(|s| depth >= s.d0 - SAME && depth <= s.d1 + SAME)
            .map(|s| {
                let t = if s.d1 - s.d0 > 1e-9 { ((depth - s.d0) / (s.d1 - s.d0)).clamp(0.0, 1.0) } else { 0.0 };
                s.r0 + (s.r1 - s.r0) * t
            })
            .min_by(f64::total_cmp)
    }

    /// How far a model point is from this hole's wall (`None`: it is beyond the hole's ends).
    fn wall_distance(&self, q: Vec3) -> Option<f64> {
        let v = q - self.open_at;
        let depth = -v.dot(self.axis);
        if depth < -0.05 || depth > self.depth_with_tip + 0.05 {
            return None;
        }
        let radial = (v - self.axis * v.dot(self.axis)).len();
        let wall = self.radius_at(depth.clamp(0.0, self.depth_with_tip))?;
        Some((radial - wall).abs())
    }
}

/// A cylinder or cone face of a hole, in the body's own terms.
struct Item {
    face: usize,
    /// A point on the axis, the unit axis, and the stretch along it with its radii.
    o: Vec3,
    a: Vec3,
    t0: f64,
    t1: f64,
    r0: f64,
    r1: f64,
    cone: bool,
    /// Angle round the axis the face covers at its wider rim (radians).
    turn: f64,
}

pub(super) fn turn_of(body: &solidcraft_kernel::Body, face: usize, o: Vec3, a: Vec3) -> f64 {
    let mut buckets: Vec<(i64, f64)> = Vec::new();
    for edge in face_edge_indices(body, face) {
        let Some(rim) = edge_circle(body, edge) else { continue };
        if rim.axis.dot(a).abs() < 1.0 - 1e-9 {
            continue;
        }
        let along = (rim.center - o).dot(a);
        let key = (along * 1.0e4).round() as i64;
        match buckets.iter_mut().find(|(k, _)| (k - key).abs() <= 1) {
            Some((_, sum)) => *sum += rim.angle,
            None => buckets.push((key, rim.angle)),
        }
    }
    buckets.into_iter().map(|(_, s)| s).fold(0.0, f64::max)
}

fn items_of(body: &solidcraft_kernel::Body) -> Vec<Item> {
    let mut out = Vec::new();
    for face in 0..body.face_count() {
        if let Some(c) = cylinder_between_rims(body, face).filter(|c| c.internal) {
            let (o, a) = (c.axis_point, *c.axis);
            out.push(Item { face, o, a, t0: c.start, t1: c.end, r0: c.radius, r1: c.radius, cone: false, turn: turn_of(body, face, o, a) });
        } else if let Some((c, half)) = cone_face(body, face).filter(|(c, _)| c.internal) {
            let (o, a) = (c.axis_point, *c.axis);
            let k = half.det_tan();
            out.push(Item { face, o, a, t0: c.start, t1: c.end, r0: c.start * k, r1: c.end * k, cone: true, turn: turn_of(body, face, o, a) });
        }
    }
    out
}

/// A line the items of one hole lie on.
struct Line {
    p: Vec3,
    g: Vec3,
    /// Stretches along `g` from `p`: start, end, radius at the start and at the end, face, cone, turn.
    parts: Vec<(f64, f64, f64, f64, usize, bool, f64)>,
}

fn group_lines(items: &[Item]) -> Vec<Line> {
    let mut lines: Vec<Line> = Vec::new();
    for it in items {
        let idx = lines.iter().position(|l| {
            let off = it.o - l.p;
            l.g.cross(it.a).len() < 1e-6 && (off - l.g * off.dot(l.g)).len() < 5e-4
        });
        let i = idx.unwrap_or_else(|| {
            lines.push(Line { p: it.o, g: it.a, parts: Vec::new() });
            lines.len() - 1
        });
        let Some(line) = lines.get_mut(i) else { continue };
        let (u0, u1) = (((it.o + it.a * it.t0) - line.p).dot(line.g), ((it.o + it.a * it.t1) - line.p).dot(line.g));
        if u0 <= u1 {
            line.parts.push((
                u0,
                u1,
                if it.a.dot(line.g) > 0.0 { it.r0 } else { it.r1 },
                if it.a.dot(line.g) > 0.0 { it.r1 } else { it.r0 },
                it.face,
                it.cone,
                it.turn,
            ));
        } else {
            line.parts.push((
                u1,
                u0,
                if it.a.dot(line.g) > 0.0 { it.r1 } else { it.r0 },
                if it.a.dot(line.g) > 0.0 { it.r0 } else { it.r1 },
                it.face,
                it.cone,
                it.turn,
            ));
        }
    }
    lines
}

/// Whether the body's air touches the line at `p` going on in `out`: the end of a hole there
/// opens outwards (a flat bottom, a drill point's tip meet material instead).
fn open_end(body: &solidcraft_kernel::Body, p: Vec3, out: Vec3) -> bool {
    body.classify_point(p + out * SAME).is_ok_and(|c| c == PointClass::Outside)
}

fn holes_of_body(model: &ModelBody, frame: &WorkFrame, threads: &[solidcraft_doc::ThreadInfo]) -> Vec<Hole> {
    let body = &model.body;
    if body.is_mesh() {
        return Vec::new();
    }
    let items = items_of(body);
    let mut out = Vec::new();
    for mut line in group_lines(&items) {
        line.parts.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut chain: Vec<(f64, f64, f64, f64, usize, bool, f64)> = Vec::new();
        let mut chains: Vec<Vec<(f64, f64, f64, f64, usize, bool, f64)>> = Vec::new();
        let mut hi = f64::NEG_INFINITY;
        for part in line.parts {
            if !chain.is_empty() && part.0 > hi + SAME {
                chains.push(std::mem::take(&mut chain));
                hi = f64::NEG_INFINITY;
            }
            hi = hi.max(part.1);
            chain.push(part);
        }
        if !chain.is_empty() {
            chains.push(chain);
        }
        for chain in chains {
            if chain.iter().any(|p| p.6 < FULL_TURN) || !chain.iter().any(|p| !p.5) {
                continue;
            }
            let lo = chain.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let hi = chain.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
            let (at_lo, at_hi) = (line.p + line.g * lo, line.p + line.g * hi);
            let open_lo = open_end(body, at_lo, -line.g);
            let open_hi = open_end(body, at_hi, line.g);
            if !open_lo && !open_hi {
                continue;
            }
            let through = open_lo && open_hi;
            // The end the tool enters: the higher one along the setup's tool axis.
            let enter_hi = match (open_lo, open_hi) {
                (true, true) => at_hi.dot(frame.z) >= at_lo.dot(frame.z),
                (_, h) => h,
            };
            let (open_at, axis, entry_u) = if enter_hi { (at_hi, line.g, hi) } else { (at_lo, -line.g, lo) };
            let depth_of = |u: f64| if enter_hi { entry_u - u } else { u - entry_u };
            let mut spans: Vec<Span> = chain
                .iter()
                .map(|p| {
                    let (da, db) = (depth_of(p.0), depth_of(p.1));
                    let (ra, rb) = (p.2, p.3);
                    if da <= db { Span { d0: da, d1: db, r0: ra, r1: rb, cone: p.5 } } else { Span { d0: db, d1: da, r0: rb, r1: ra, cone: p.5 } }
                })
                .collect();
            spans.sort_by(|a, b| a.d0.total_cmp(&b.d0));
            let cylinders: Vec<&Span> = spans.iter().filter(|s| !s.cone).collect();
            let radius = cylinders.iter().map(|s| s.r0).fold(f64::INFINITY, f64::min);
            let floor = cylinders.iter().map(|s| s.d1).fold(0.0, f64::max);
            let tip = spans.iter().map(|s| s.d1).fold(0.0, f64::max);
            let entry_radius = spans.first().map_or(radius, |s| s.r0);
            let counterbored = cylinders.iter().any(|s| (s.r0 - radius).abs() > 1e-4);
            let countersunk = spans.first().is_some_and(|s| s.cone);
            let thread = threads.iter().find(|t| {
                t.internal && t.body == model.name && t.axis.cross(axis).len() < 1e-6 && {
                    let off = t.axis_point - open_at;
                    (off - axis * off.dot(axis)).len() < 1e-2 + radius * 0.5
                }
            });
            let kind = if thread.is_some() {
                HoleKind::Threaded
            } else if countersunk {
                HoleKind::Countersink
            } else if counterbored {
                HoleKind::Counterbore
            } else {
                HoleKind::Plain
            };
            let local = frame.local(open_at);
            let down = |d: f64| frame.local(open_at - axis * d).z;
            let (reachable, reason) = reach(model, frame, open_at, axis, entry_radius);
            out.push(Hole {
                body: model.name.clone(),
                faces: chain.iter().map(|p| p.4).collect(),
                open_at,
                axis,
                entry_radius,
                diameter: radius * 2.0,
                depth: floor,
                depth_with_tip: tip,
                through,
                kind,
                thread: thread.map(|t| t.designation.clone()),
                reachable,
                reason,
                x: local.x,
                y: local.y,
                top_z: local.z,
                floor_z: down(floor),
                bottom_z: down(tip),
                spans,
            });
        }
    }
    out
}

/// Whether the tool can get into a hole: its axis is the tool axis, its opening faces the spindle
/// (the setup's +Z). Whether a body is above it is decided by [`blocked`] once all bodies are known.
fn reach(_: &ModelBody, frame: &WorkFrame, _open_at: Vec3, axis: Vec3, _entry_radius: f64) -> (bool, Option<String>) {
    let along = axis.dot(frame.z);
    if along.abs() < 1.0 - 1e-6 {
        return (false, Some("its axis is not the tool axis".into()));
    }
    if along < 0.0 {
        return (false, Some("its opening faces away from the spindle".into()));
    }
    (true, None)
}

/// Whether any body lies above the opening: nine rays up the tool axis, one in the middle and
/// eight round the rim, start in the air just above the opening.
fn blocked(bodies: &[ModelBody], frame: &WorkFrame, hole: &Hole) -> bool {
    let up = frame.z;
    let side = frame.x;
    let side2 = up.cross(side);
    let start = hole.open_at + up * SAME;
    let mut origins = vec![start];
    let ring = hole.entry_radius * 0.9;
    for k in 0..8 {
        let a = std::f64::consts::TAU * f64::from(k) / 8.0;
        origins.push(start + side * (ring * a.det_cos()) + side2 * (ring * a.det_sin()));
    }
    origins.iter().any(|o| bodies.iter().any(|b| b.body.ray_meeting(*o, up).is_ok_and(|hit| hit.is_some())))
}

/// Every hole of the setup's model: the setup's model bodies, else all, or just `only`. Holes the
/// tool cannot reach say why.
pub(super) fn find_holes(s: &Session, setup: &CamSetup, only: Option<&str>) -> std::result::Result<Vec<Hole>, String> {
    let frame = work_frame(setup)?;
    let state = s.model.state();
    let mut holes = Vec::new();
    for model in state.bodies.iter().filter(|b| match only {
        Some(name) => b.name == name,
        None => setup.model_bodies.is_empty() || setup.model_bodies.contains(&b.name),
    }) {
        holes.extend(holes_of_body(model, &frame, &state.threads));
        if holes.len() > MAX_HOLES {
            return Err(format!("more than {MAX_HOLES} holes"));
        }
    }
    for hole in &mut holes {
        if hole.reachable && blocked(&state.bodies, &frame, hole) {
            hole.reachable = false;
            hole.reason = Some("a body lies above its opening".into());
        }
    }
    holes.sort_by(|a, b| a.body.cmp(&b.body).then(a.x.total_cmp(&b.x)).then(a.y.total_cmp(&b.y)).then(a.top_z.total_cmp(&b.top_z)));
    Ok(holes)
}

/// The hole whose wall the model point `q` is on (the nearest within a tenth of a millimetre).
pub(super) fn hole_at<'a>(holes: &'a [Hole], body: &str, q: Vec3) -> Option<&'a Hole> {
    holes
        .iter()
        .filter(|h| h.body == body)
        .filter_map(|h| h.wall_distance(q).map(|d| (d, h)))
        .filter(|(d, _)| *d <= 0.1)
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, h)| h)
}

/// The hole one of whose faces has index `face` on `body`.
pub(super) fn hole_with_face<'a>(holes: &'a [Hole], body: &str, face: usize) -> Option<&'a Hole> {
    holes.iter().find(|h| h.body == body && h.faces.contains(&face))
}

/// The holes `geometry` picks, reachable ones only, in model order: each seed's hole and, with
/// `same_diameter`, every reachable hole of that diameter; minus the excluded ones. With no seed
/// resolving any more, the holes stored as points that are still there.
pub(super) fn select<'a>(s: &Session, holes: &'a [Hole], geometry: &CamGeometry) -> std::result::Result<Vec<&'a Hole>, String> {
    let CamGeometry::Holes { seeds, tolerance, excluded, points } = geometry else {
        return Err("the operation does not pick holes".into());
    };
    let state = s.model.state();
    let mut picked: Vec<&Hole> = Vec::new();
    let mut add = |h: &'a Hole| {
        if !picked.iter().any(|p| std::ptr::eq(*p, h)) {
            picked.push(h);
        }
    };
    let mut resolved = 0;
    for seed in seeds {
        let by_face = state
            .body(&seed.face.body)
            .and_then(|b| solidcraft_doc::naming::face_on_body(b, &seed.face.name, seed.face.at_vec()))
            .and_then(|(index, ..)| hole_with_face(holes, &seed.face.body, index));
        let Some(hole) = by_face.or_else(|| hole_at(holes, &seed.face.body, seed.face.at_vec())) else { continue };
        resolved += 1;
        if hole.reachable {
            add(hole);
        }
        if seed.same_diameter {
            for h in holes.iter().filter(|h| h.reachable && (h.diameter - hole.diameter).abs() <= *tolerance) {
                add(h);
            }
        }
    }
    if resolved == 0 {
        for p in points {
            let at = Vec3::new(p.at[0], p.at[1], p.at[2]);
            if let Some(h) = holes.iter().find(|h| h.reachable && h.open_at.dist(at) < 0.05 && (h.diameter - p.diameter).abs() <= tolerance.max(0.01))
            {
                add(h);
            }
        }
    }
    picked.retain(|h| !excluded.iter().any(|e| h.open_at.dist(Vec3::new(e[0], e[1], e[2])) < 0.05));
    Ok(picked)
}

/// The centres of the openings of the holes whose walls the points are on.
pub(super) fn centres_of(holes: &[Hole], picks: &[(String, [f64; 3])]) -> Vec<[f64; 3]> {
    picks
        .iter()
        .filter_map(|(body, at)| hole_at(holes, body, Vec3::new(at[0], at[1], at[2])))
        .map(|h| [h.open_at.x, h.open_at.y, h.open_at.z])
        .collect()
}

/// The holes of a setup with the ones the picks select marked: what a drilling window shows before
/// it makes the operation. `seeds` are `(body, point on the wall, same diameter)`, `exclude` points on
/// the walls of holes to leave out, `excluded` the centres already left out.
pub fn hole_selection(
    s: &Session,
    setup: &str,
    seeds: &[(String, [f64; 3], bool)],
    exclude: &[(String, [f64; 3])],
    excluded: &[[f64; 3]],
    tolerance: f64,
) -> std::result::Result<Vec<HoleInfo>, String> {
    let setup = super::machining::live_setup(s, setup)?;
    let holes = find_holes(s, &setup, None)?;
    let mut skip = excluded.to_vec();
    skip.extend(centres_of(&holes, exclude));
    let seeds: Vec<CamHoleSeed> = seeds
        .iter()
        .map(|(body, at, same)| CamHoleSeed { face: CamFaceRef { body: body.clone(), name: String::new(), at: *at }, same_diameter: *same })
        .collect();
    let chosen: Vec<&Hole> =
        if seeds.is_empty() { Vec::new() } else { select(s, &holes, &CamGeometry::Holes { seeds, tolerance, excluded: skip, points: Vec::new() })? };
    Ok(holes.iter().map(|h| info(h, chosen.iter().any(|c| std::ptr::eq(*c, h)))).collect())
}

fn info(h: &Hole, selected: bool) -> HoleInfo {
    HoleInfo {
        body: h.body.clone(),
        position: [h.open_at.x, h.open_at.y, h.open_at.z],
        position_work: [h.x, h.y, h.top_z],
        axis: [h.axis.x, h.axis.y, h.axis.z],
        diameter: h.diameter,
        depth: h.depth,
        depth_with_tip: h.depth_with_tip,
        through: h.through,
        top_z: h.top_z,
        bottom_z: h.bottom_z,
        floor_z: h.floor_z,
        kind: h.kind.name().into(),
        thread: h.thread.clone(),
        reachable: h.reachable,
        reason: h.reason.clone(),
        selected,
    }
}

fn find_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.holes.find";
    let params: HolesFindParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let setup = super::machining::live_setup(s, &params.setup).map_err(|e| bad(cmd, e))?;
    let tolerance = params.diameter_tolerance.unwrap_or(0.01);
    if !tolerance.is_finite() || !(0.0..=10.0).contains(&tolerance) {
        return Err(bad(cmd, "`diameter_tolerance` must be 0 to 10 mm"));
    }
    let holes = find_holes(s, &setup, params.body.as_deref()).map_err(|e| bad(cmd, e))?;
    let picks: Vec<&crate::schema::machining::HoleSeed> = params.seed.iter().chain(params.seeds.iter()).collect();
    let mut seeds = Vec::new();
    let mut first_diameter = None;
    for seed in picks {
        if seed.at.iter().any(|v| !v.is_finite()) {
            return Err(bad(cmd, "a seed's `at` must be a finite point"));
        }
        let at = Vec3::new(seed.at[0], seed.at[1], seed.at[2]);
        let hole = hole_at(&holes, &seed.body, at).ok_or_else(|| bad(cmd, "no hole's wall at the seed point"))?;
        first_diameter.get_or_insert(hole.diameter);
        seeds.push(CamHoleSeed { face: CamFaceRef { body: seed.body.clone(), name: String::new(), at: seed.at }, same_diameter: seed.same_diameter });
    }
    let chosen: Vec<&Hole> = if seeds.is_empty() {
        Vec::new()
    } else {
        let geometry = CamGeometry::Holes { seeds, tolerance, excluded: params.excluded.clone(), points: Vec::new() };
        select(s, &holes, &geometry).map_err(|e| bad(cmd, e))?
    };
    let list: Vec<HoleInfo> = holes.iter().map(|h| info(h, chosen.iter().any(|c| std::ptr::eq(*c, h)))).collect();
    let result = HolesFindResult { setup: params.setup.clone(), seed_diameter: first_diameter, holes: list };
    serde_json::to_value(result).map_err(|e| bad(cmd, e.to_string())).map(|v| json!(v))
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use crate::Session;

    fn run(s: &mut Session, id: &str, p: serde_json::Value) -> serde_json::Value {
        match s.execute(id, &p) {
            Ok(v) => v,
            Err(e) => panic!("{id} {p}: {e}"),
        }
    }

    /// A block with holes of two diameters (Ø6 and Ø5 with a Ø9 counterbore): through, blind, one under
    /// a bridge, one in the side face, one more through, and the counterbored one.
    fn block() -> Session {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 60, "width": 40, "height": 10, "body_name": "Block"}));
        for (name, pos, depth) in [("A", [10, 10, 10], None), ("B", [30, 10, 10], Some(5)), ("C", [50, 10, 10], None), ("F", [30, 30, 10], None)] {
            let mut p = json!({"position": pos, "direction": [0, 0, -1], "diameter": 6, "name": name, "targets": ["Block"]});
            if let Some(d) = depth {
                // A drilled blind hole: its 118° point lies below the full-diameter depth.
                p["depth"] = json!(d);
                p["type"] = json!("drilled");
                p["tip_angle"] = json!("118 deg");
            }
            run(&mut s, "solid.hole", p);
        }
        run(
            &mut s,
            "solid.hole",
            json!({"position": [10, 30, 10], "direction": [0, 0, -1], "diameter": 5, "type": "counterbore", "cb_diameter": 9, "cb_depth": 3, "name": "D", "targets": ["Block"]}),
        );
        run(
            &mut s,
            "solid.hole",
            json!({"position": [0, 20, 5], "direction": [1, 0, 0], "diameter": 6, "depth": 10, "name": "E", "targets": ["Block"]}),
        );
        run(&mut s, "solid.box", json!({"corner": [45, 5, 15], "length": 10, "width": 10, "height": 5, "operation": "new", "body_name": "Bridge"}));
        run(&mut s, "machining.setup", json!({"name": "Top", "work_origin": [0, 0, 10], "stock": {"min": [0, 0, 0], "max": [60, 40, 10]}}));
        s
    }

    fn at(list: &serde_json::Value, x: f64, y: f64) -> serde_json::Value {
        list["holes"]
            .as_array()
            .and_then(|h| {
                h.iter().find(|h| (h["position"][0].as_f64().unwrap() - x).abs() < 0.5 && (h["position"][1].as_f64().unwrap() - y).abs() < 0.5)
            })
            .cloned()
            .unwrap_or_else(|| panic!("no hole near {x} {y} in {list}"))
    }

    #[test]
    fn machining_recognises_holes_and_what_the_tool_can_reach() {
        let mut s = block();
        let found = run(&mut s, "machining.holes.find", json!({"setup": "Top", "body": "Block", "seed": {"body": "Block", "at": [13, 10, 5]}}));
        assert_eq!(found["holes"].as_array().unwrap().len(), 6, "{found}");
        let a = at(&found, 10.0, 10.0);
        assert!((a["diameter"].as_f64().unwrap() - 6.0).abs() < 1e-6);
        assert_eq!(a["through"], true);
        assert_eq!(a["kind"], "plain");
        assert!((a["depth"].as_f64().unwrap() - 10.0).abs() < 1e-6, "{a}");
        // Work coordinates: the setup's zero is the top of the block.
        assert!(a["top_z"].as_f64().unwrap().abs() < 1e-6 && (a["floor_z"].as_f64().unwrap() + 10.0).abs() < 1e-6, "{a}");
        let b = at(&found, 30.0, 10.0);
        assert_eq!(b["through"], false);
        assert!((b["depth"].as_f64().unwrap() - 5.0).abs() < 1e-6, "{b}");
        assert!(b["depth_with_tip"].as_f64().unwrap() > 5.0, "{b}");
        let d = at(&found, 10.0, 30.0);
        assert_eq!(d["kind"], "counterbore");
        assert!((d["diameter"].as_f64().unwrap() - 5.0).abs() < 1e-6);
        assert_eq!(d["selected"], false, "another diameter");
        let c = at(&found, 50.0, 10.0);
        assert_eq!(c["reachable"], false);
        assert!(c["reason"].as_str().unwrap().contains("above"), "{c}");
        assert_eq!(c["selected"], false);
        let e = found["holes"].as_array().unwrap().iter().find(|h| h["position"][0].as_f64().unwrap() < 1.0).cloned().unwrap();
        assert_eq!(e["reachable"], false);
        assert!(e["reason"].as_str().unwrap().contains("axis"), "{e}");
        // The seed's diameter: every reachable Ø6 hole is selected, nothing else.
        let picked: Vec<(i64, i64)> = found["holes"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|h| h["selected"] == true)
            .map(|h| (h["position"][0].as_f64().unwrap().round() as i64, h["position"][1].as_f64().unwrap().round() as i64))
            .collect();
        assert_eq!(picked, vec![(10, 10), (30, 10), (30, 30)]);
        // Without `same_diameter` only the picked hole; an excluded hole drops out again.
        let one = run(&mut s, "machining.holes.find", json!({"setup": "Top", "seed": {"body": "Block", "at": [13, 10, 5], "same_diameter": false}}));
        assert_eq!(one["holes"].as_array().unwrap().iter().filter(|h| h["selected"] == true).count(), 1);
        let less =
            run(&mut s, "machining.holes.find", json!({"setup": "Top", "seed": {"body": "Block", "at": [13, 10, 5]}, "excluded": [[30, 10, 10]]}));
        assert_eq!(less["holes"].as_array().unwrap().iter().filter(|h| h["selected"] == true).count(), 2);
        // A setup that looks from below reaches none of them from above.
        run(&mut s, "machining.setup", json!({"name": "Bottom", "tool_axis": [0, 0, -1], "work_origin": [0, 0, 0]}));
        let below = run(&mut s, "machining.holes.find", json!({"setup": "Bottom", "body": "Block"}));
        let reach = |name: &str| at(&below, if name == "A" { 10.0 } else { 30.0 }, 10.0)["reachable"].clone();
        assert_eq!(reach("A"), true, "a through hole opens to both sides");
        assert_eq!(reach("B"), false, "a blind hole opens upwards only");
    }

    #[test]
    fn machining_drills_taps_and_chamfers_the_picked_holes() {
        let mut s = block();
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "kind": "drill", "diameter": 6, "flute_length": 30, "tip_angle": 118, "spindle_rpm": 2000, "feed": 200}),
        );
        run(&mut s, "machining.tool.define", json!({"number": 2, "kind": "tap", "diameter": 6, "flute_length": 20, "pitch": 1, "spindle_rpm": 300}));
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 3, "kind": "chamfer_mill", "diameter": 12, "flute_length": 6, "tip_angle": 90, "tip_diameter": 2, "spindle_rpm": 6000, "feed": 600}),
        );
        let seeds = json!([{"body": "Block", "at": [13, 10, 5]}]);
        let made = run(&mut s, "machining.op.drill", json!({"setup": "Top", "name": "Drill", "tool": 1, "seeds": seeds, "cycle": "peck", "peck": 4}));
        assert_eq!(made["warnings"].as_array().unwrap().len(), 0);
        run(&mut s, "machining.op.tap", json!({"setup": "Top", "name": "Tap", "tool": 2, "seeds": seeds}));
        run(&mut s, "machining.op.chamfer", json!({"setup": "Top", "name": "Deburr", "tool": 3, "seeds": seeds, "width": 0.3}));
        run(
            &mut s,
            "machining.op.chamfer",
            json!({"setup": "Top", "name": "Edge", "tool": 3, "faces": [{"body": "Block", "at": [20, 20, 10]}], "width": 0.5}),
        );
        let shown = run(&mut s, "machining.toolpaths", json!({"setup": "Top"}));
        let ops = shown["operations"].as_array().unwrap();
        assert_eq!(ops.len(), 4);
        for op in ops {
            assert!(op["error"].is_null(), "{op}");
        }
        assert_eq!(ops[0]["holes"].as_array().unwrap().len(), 3, "three Ø6 holes are reachable");
        let posted = run(&mut s, "machining.post", json!({"setup": "Top"}));
        let code = posted["code"].as_str().unwrap();
        assert!(code.contains("G83") && code.contains("G84") && code.contains("G80"), "{code}");
        assert!(posted["readback"]["within"].as_bool().unwrap(), "{posted}");
        let grbl = run(&mut s, "machining.post", json!({"setup": "Top", "post": "grbl"}));
        assert!(!grbl["code"].as_str().unwrap().contains("G83"));
        assert!(grbl["readback"]["within"].as_bool().unwrap());
        // Saved and opened again, the operations recognise their holes again.
        let cold = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
        assert!(cold.doc.format_pending.iter().any(|n| n == "machining-drilling"));
        // The wrong tool for a cycle is refused, with the reason.
        let err = s.execute("machining.op.tap", &json!({"setup": "Top", "name": "Wrong", "tool": 1, "seeds": seeds})).unwrap_err().to_string();
        assert!(err.contains("tap"), "{err}");
    }

    #[test]
    fn machining_mills_internal_and_external_threads() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 60, "width": 40, "height": 20, "body_name": "Block"}));
        run(&mut s, "solid.hole", json!({"position": [15, 20, 20], "direction": [0, 0, -1], "diameter": 8.5, "depth": 15, "targets": ["Block"]}));
        run(&mut s, "solid.cylinder", json!({"base": [42, 20, 20], "radius": 5, "height": 12, "operation": "join", "targets": ["Block"]}));
        run(&mut s, "machining.setup", json!({"name": "Top", "work_origin": [0, 0, 32]}));
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 7, "kind": "thread_mill", "thread_teeth": 1, "diameter": 6, "flute_length": 1.5, "neck_length": 30, "spindle_rpm": 4000, "feed": 300}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 8, "kind": "thread_mill", "thread_teeth": 1, "diameter": 9, "flute_length": 1.5, "neck_length": 30}),
        );
        let hole = json!([{"body": "Block", "at": [19.25, 20, 12]}]);
        let boss = json!([{"body": "Block", "at": [47, 20, 26]}]);
        let made = run(&mut s, "machining.op.thread", json!({"setup": "Top", "name": "M10 in", "tool": 7, "seeds": hole, "length": 10}));
        assert_eq!(made["warnings"].as_array().unwrap().len(), 0, "{made}");
        run(&mut s, "machining.op.thread", json!({"setup": "Top", "name": "M10 out", "tool": 7, "bosses": boss, "hand": "left", "spring_passes": 1}));
        let shown = run(&mut s, "machining.toolpaths", json!({"setup": "Top"}));
        for op in shown["operations"].as_array().unwrap() {
            assert!(op["error"].is_null(), "{op}");
        }
        for post in ["linuxcnc", "grbl", "rs274"] {
            let posted = run(&mut s, "machining.post", json!({"setup": "Top", "post": post}));
            let code = posted["code"].as_str().unwrap();
            assert!(code.contains("G2 ") || code.contains("G02 "), "{code}");
            assert!(code.contains("G3 ") || code.contains("G03 "), "{code}");
            assert!(posted["readback"]["within"].as_bool().unwrap(), "{posted}");
        }
        let cold = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
        assert!(cold.doc.format_pending.iter().any(|n| n == "machining-thread"));
        assert_eq!(cold.doc.machining, s.doc.machining);
        let err = s.execute("machining.op.thread", &json!({"setup": "Top", "name": "Big", "tool": 8, "seeds": hole})).unwrap_err().to_string();
        assert!(err.contains("does not fit"), "{err}");
    }
    /// The tests that save machines work on the test run's one machine list: one at a time, or a
    /// save of one (read, add, write) loses the machine another has just saved.
    static MACHINE_LIST: std::sync::Mutex<()> = std::sync::Mutex::new(());

    #[test]
    fn an_operation_asks_for_a_coolant_and_the_machine_it_runs_on_is_checked() {
        let _list = MACHINE_LIST.lock().unwrap_or_else(|e| e.into_inner());
        let mut s = block();
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "kind": "drill", "diameter": 6, "flute_length": 30, "tip_angle": 118, "spindle_rpm": 2000, "feed": 200}),
        );
        // The machine list is the test run's own (never the user's): a mill with outside water and air through the tool.
        run(
            &mut s,
            "machining.machines.save",
            json!({"id": "bench-mill", "name": "Bench mill", "post": "haas", "coolants": {"water": true, "air_through": true}}),
        );
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Top", "machine": "bench-mill", "work_origin": [0, 0, 10], "stock": {"min": [0, 0, 0], "max": [60, 40, 10]}}),
        );
        let seeds = json!([{"body": "Block", "at": [13, 10, 5]}]);
        let ok = run(&mut s, "machining.op.drill", json!({"setup": "Top", "name": "Water", "tool": 1, "seeds": seeds, "coolant": "water"}));
        assert_eq!(ok["warnings"].as_array().unwrap().len(), 0, "{ok}");
        let lacks =
            run(&mut s, "machining.op.drill", json!({"setup": "Top", "name": "Spindle", "tool": 1, "seeds": seeds, "coolant": "water_through"}));
        let warned = lacks["warnings"].as_array().unwrap();
        assert!(warned.len() == 1 && warned[0].as_str().unwrap().contains("no coolant `water_through`"), "{lacks}");
        // A bad name is refused with the list of the kinds; `true` is the plain water.
        let err = s
            .execute("machining.op.drill", &json!({"setup": "Top", "name": "Mist", "tool": 1, "seeds": seeds, "coolant": "mist"}))
            .unwrap_err()
            .to_string();
        assert!(err.contains("unknown coolant `mist`") && err.contains("high_pressure_through"), "{err}");
        run(&mut s, "machining.op.drill", json!({"setup": "Top", "name": "Flag", "tool": 1, "seeds": seeds, "coolant": true}));
        run(&mut s, "machining.op.drill", json!({"setup": "Top", "name": "Blast", "tool": 1, "seeds": seeds, "coolant": "air_through"}));
        let kinds: Vec<serde_json::Value> =
            s.doc.machining.setup("Top").unwrap().operations.iter().map(|o| serde_json::to_value(o).unwrap()["coolant"].clone()).collect();
        assert_eq!(kinds, [json!(true), json!("water_through"), json!(true), json!("air_through")]);
        // The program is still written, with the machine's codes for the kinds it has; the missing
        // kind is left out (milled without coolant) and warned about.
        let posted = run(&mut s, "machining.post", json!({"setup": "Top"}));
        let code = posted["code"].as_str().unwrap();
        assert!(code.contains("\nM8\n") && code.contains("\nM73\n") && !code.contains("M88"), "{code}");
        let notes = posted["warnings"].as_array().unwrap();
        assert!(
            notes.len() == 1
                && notes[0].as_str().unwrap().contains("Spindle")
                && notes[0].as_str().unwrap().contains("water_through")
                && notes[0].as_str().unwrap().contains("without coolant"),
            "{posted}"
        );
        // The design records the new kinds in a format change of its own.
        let cold = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
        assert!(cold.doc.format_pending.iter().any(|n| n == "machining-coolant"));
        assert_eq!(cold.doc.machining, s.doc.machining);
    }
    #[test]
    fn a_tool_with_coolant_on_a_machine_without_is_milled_dry_with_a_warning_not_an_error() {
        let _list = MACHINE_LIST.lock().unwrap_or_else(|e| e.into_inner());
        let mut s = block();
        // An old library entry: `true`, no kind. Another with a named kind.
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "kind": "drill", "diameter": 6, "flute_length": 30, "tip_angle": 118, "spindle_rpm": 2000, "feed": 200, "coolant": true}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 2, "kind": "drill", "diameter": 6, "flute_length": 30, "tip_angle": 118, "spindle_rpm": 2000, "feed": 200, "coolant": "air_through"}),
        );
        run(&mut s, "machining.machines.save", json!({"id": "dry-mill", "name": "Dry mill", "post": "haas"}));
        run(&mut s, "machining.machines.save", json!({"id": "air-mill", "name": "Air mill", "post": "haas", "coolants": {"air": true}}));
        let seeds = json!([{"body": "Block", "at": [13, 10, 5]}]);
        for (setup, machine) in [("Dry", "dry-mill"), ("Air", "air-mill")] {
            run(
                &mut s,
                "machining.setup",
                json!({"name": setup, "machine": machine, "work_origin": [0, 0, 10], "stock": {"min": [0, 0, 0], "max": [60, 40, 10]}}),
            );
            for tool in [1, 2] {
                // The operation takes the tool's coolant; no error, whatever the machine has.
                run(&mut s, "machining.op.drill", json!({"setup": setup, "name": format!("Hole {tool}"), "tool": tool, "seeds": seeds}));
            }
        }
        let dry = run(&mut s, "machining.post", json!({"setup": "Dry"}));
        let code = dry["code"].as_str().unwrap();
        assert!(!code.contains("\nM8\n") && !code.contains("M73"), "{code}");
        let notes: Vec<&str> = dry["warnings"].as_array().unwrap().iter().filter_map(|w| w.as_str()).collect();
        assert!(notes.len() == 2 && notes.iter().all(|n| n.contains("without coolant")), "{dry}");
        // A plain "on" takes the kind the machine has; a named kind it lacks is dropped.
        let air = run(&mut s, "machining.post", json!({"setup": "Air"}));
        let notes: Vec<&str> = air["warnings"].as_array().unwrap().iter().filter_map(|w| w.as_str()).collect();
        assert!(notes.iter().any(|n| n.contains("Hole 1") && n.contains("using `air` instead")), "{air}");
        assert!(notes.iter().any(|n| n.contains("Hole 2") && n.contains("without coolant")), "{air}");
        assert!(!air["code"].as_str().unwrap().contains("\nM8\n"), "{air}");
    }
}
