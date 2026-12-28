//! Face milling: the passes that take a planar region down to a flat floor. Unlike the other
//! operations this planner is this crate's own, because facing needs no clearing engine: the
//! tool centre runs parallel lines (or inward rings) over the region grown by the overrun, so
//! every pass starts and ends in the air outside the material and the tool never plunges into it.

use cad_values::{Loop2, Region2, Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::offset::offset_regions;
use crate::params::{Cut, FaceParams, FaceStrategy, Heights, check_leave, check_tolerance, mills};
use crate::path::{MAX_MOVES, Move, Toolpath};
use crate::tool::Tool;
use crate::{CamError, Result, invalid};
use cad_geom::det::DetMath;

/// Most passes over one region and depth.
const MAX_PASSES: usize = 100_000;

/// The depth levels, top first: stepdown passes down to the floor, and a last pass of
/// `finish_stepdown` when one is set and fits.
fn levels(top: f64, floor: f64, stepdown: f64, finish: Option<f64>) -> Result<Vec<f64>> {
    let finish = finish.filter(|f| *f > 1e-9 && *f < top - floor - 1e-9);
    let rough_bottom = finish.map_or(floor, |f| floor + f);
    let rough = Cut {
        heights: Heights { clearance: top, retract: top, top, bottom: rough_bottom },
        feeds: crate::params::Feeds { cut: 1.0, plunge: 1.0 },
        stepdown,
        link: Default::default(),
    };
    let mut out = rough.levels()?;
    if finish.is_some() {
        out.push(floor);
    }
    Ok(out)
}

fn polygon(lp: &Loop2, tol: f64) -> Vec<Vec2> {
    let mut pts = lp.polyline(tol.max(1e-4)).to_vec();
    if pts.len() > 1 && pts.first().zip(pts.last()).is_some_and(|(a, b)| a.dist(*b) < 1e-9) {
        pts.pop();
    }
    pts
}

fn signed_area(pts: &[Vec2]) -> f64 {
    let n = pts.len();
    (0..n).map(|i| pts[i].x * pts[(i + 1) % n].y - pts[(i + 1) % n].x * pts[i].y).sum::<f64>() * 0.5
}

/// The tool-centre chains over one region, with whether the tool may stay down (feed) between a
/// chain and the next.
struct Plan {
    chains: Vec<Vec<Vec2>>,
    /// `stay[i]`: the link from chain `i` to chain `i + 1` is a feed at depth.
    stay: Vec<bool>,
    /// `air[i]`: the straight link from chain `i` to chain `i + 1` runs beside the region only.
    air: Vec<bool>,
    /// The same for the link from the last chain back to the first (the next depth level).
    wrap_air: bool,
}

/// Whether the straight way from `a` to `b` never enters `region`.
fn runs_in_air(region: &Region2, a: Vec2, b: Vec2, tool: &Tool) -> bool {
    let step = (tool.radius() * 0.5).max(0.25);
    let n = ((a.dist(b) / step).ceil() as usize).clamp(1, 256);
    (0..=n).all(|i| !region.outer.contains(a + (b - a) * (i as f64 / n as f64)))
}

fn grown(region: &Region2, overrun: f64, tol: f64) -> Result<Vec<Loop2>> {
    let outline = Region2 { outer: region.outer.clone(), holes: Vec::new() };
    let loops = offset_regions(&[outline], -overrun.max(1e-4), tol)?;
    if loops.is_empty() {
        return invalid("the region is too small to face");
    }
    Ok(loops)
}

fn parallel_plan(region: &Region2, grown: &[Loop2], tool: &Tool, params: &FaceParams, stay_down: bool) -> Result<Plan> {
    let (dir, normal) = (Vec2::new(params.angle.det_cos(), params.angle.det_sin()), Vec2::new(-params.angle.det_sin(), params.angle.det_cos()));
    let to_uv = |p: Vec2| (p.x * dir.x + p.y * dir.y, p.x * normal.x + p.y * normal.y);
    let from_uv = |u: f64, v: f64| Vec2::new(dir.x * u + normal.x * v, dir.y * u + normal.y * v);
    let (mut vmin, mut vmax) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in polygon(&region.outer, params.tolerance) {
        let v = to_uv(p).1;
        vmin = vmin.min(v);
        vmax = vmax.max(v);
    }
    if !(vmax.is_finite() && vmin.is_finite()) {
        return invalid("the region has no extent");
    }
    let span = vmax - vmin;
    let count = if span < 1e-9 { 1.0 } else { (span / params.stepover - 1e-9).ceil() + 1.0 };
    if !(count <= MAX_PASSES as f64) {
        return Err(CamError::TooLarge(format!("more than {MAX_PASSES} passes")));
    }
    let count = count as usize;
    let edges: Vec<((f64, f64), (f64, f64))> = grown
        .iter()
        .flat_map(|lp| {
            let pts = polygon(lp, params.tolerance);
            let n = pts.len();
            (0..n).map(|i| (to_uv(pts[i]), to_uv(pts[(i + 1) % n]))).collect::<Vec<_>>()
        })
        .collect();
    // Climb milling with a clockwise spindle keeps the uncut material, which lies on the +v side
    // of every pass, on the right of the travel: the passes run towards -u.
    let mut forward = !params.climb;
    let mut chains: Vec<Vec<Vec2>> = Vec::new();
    for k in 0..count {
        let v = if count == 1 { vmin } else { vmin + span * k as f64 / (count - 1) as f64 };
        let mut hits: Vec<f64> = edges
            .iter()
            .filter(|((_, v0), (_, v1))| (v0 <= &v && &v < v1) || (v1 <= &v && &v < v0))
            .map(|((u0, v0), (u1, v1))| u0 + (v - v0) / (v1 - v0) * (u1 - u0))
            .collect();
        hits.sort_by(f64::total_cmp);
        let mut runs: Vec<Vec<Vec2>> = hits
            .as_chunks::<2>()
            .0
            .iter()
            .filter(|c| c[1] - c[0] > 1e-9)
            .map(|c| if forward { vec![from_uv(c[0], v), from_uv(c[1], v)] } else { vec![from_uv(c[1], v), from_uv(c[0], v)] })
            .collect();
        if !forward {
            runs.reverse();
        }
        chains.extend(runs);
        if params.strategy == FaceStrategy::Zigzag {
            forward = !forward;
        }
    }
    if chains.is_empty() {
        return invalid("the tool does not reach the region");
    }
    let zigzag = params.strategy == FaceStrategy::Zigzag;
    // Linking at depth is allowed only through air: never across the region itself.
    let air: Vec<bool> = chains.windows(2).map(|w| runs_in_air(region, w[0][w[0].len() - 1], w[1][0], tool)).collect();
    let stay = air.iter().map(|a| (zigzag || stay_down) && *a).collect();
    let wrap_air = match (chains.first(), chains.last()) {
        (Some(first), Some(last)) => runs_in_air(region, last[last.len() - 1], first[0], tool),
        _ => false,
    };
    Ok(Plan { chains, stay, air, wrap_air })
}

fn spiral_plan(grown: &[Loop2], tool: &Tool, params: &FaceParams) -> Result<Plan> {
    let [outline] = grown else {
        return invalid("the spiral cannot follow this outline: use zigzag or one way");
    };
    let shape = Region2 { outer: outline.clone(), holes: Vec::new() };
    let tol = params.tolerance;
    // The deepest inward offset that still leaves something: the last ring.
    let pts = polygon(outline, tol);
    let (mut lo, mut hi) = (Vec2::new(f64::INFINITY, f64::INFINITY), Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY));
    for p in &pts {
        lo = Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
        hi = Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
    }
    let (mut ok, mut bad) = (0.0, (hi.x - lo.x).min(hi.y - lo.y) * 0.5 + 1.0);
    for _ in 0..24 {
        let mid = (ok + bad) * 0.5;
        if offset_regions(std::slice::from_ref(&shape), mid, tol)?.is_empty() {
            bad = mid;
        } else {
            ok = mid;
        }
    }
    let last = (ok - 0.01).max(0.0);
    // Rings further out than a tool radius from the region cut nothing.
    let overrun = params.overrun.max(1e-4);
    let first = (overrun - tool.radius()).clamp(0.0, last);
    let n = (((last - first) / params.stepover - 1e-9).ceil().max(0.0)) as usize;
    if n > MAX_PASSES {
        return Err(CamError::TooLarge(format!("more than {MAX_PASSES} passes")));
    }
    let mut chains: Vec<Vec<Vec2>> = Vec::new();
    let mut from: Option<Vec2> = None;
    for j in 0..=n {
        let depth = if n == 0 { first } else { first + (last - first) * j as f64 / n as f64 };
        let loops = if depth <= 1e-9 { vec![outline.clone()] } else { offset_regions(std::slice::from_ref(&shape), depth, tol)? };
        let [ring] = loops.as_slice() else {
            if loops.is_empty() {
                break;
            }
            return invalid("the spiral cannot follow this outline: use zigzag or one way");
        };
        let mut ring = polygon(ring, tol);
        if ring.len() < 3 {
            break;
        }
        // Climb milling with a clockwise spindle: the material, inside, stays on the right.
        if (signed_area(&ring) < 0.0) != params.climb {
            ring.reverse();
        }
        let start = from.and_then(|f| ring.iter().enumerate().min_by(|a, b| a.1.dist(f).total_cmp(&b.1.dist(f))).map(|(i, _)| i)).unwrap_or(0);
        ring.rotate_left(start);
        let begin = ring[0];
        ring.push(begin);
        from = Some(begin);
        chains.push(ring);
    }
    if chains.is_empty() {
        return invalid("the tool does not reach the region");
    }
    let stay = vec![true; chains.len().saturating_sub(1)];
    // A ring ends where the next one starts, and the next level starts where the rings began:
    // their links are never "air".
    let air = vec![false; stay.len()];
    Ok(Plan { chains, stay, air, wrap_air: false })
}

/// The link to chain `i` that stays down or lifts, when the settings ask for one and the way is
/// safe: through air beside the region, or (to the next level) over the region's own floor, which
/// the level before has faced. `None`: the usual retract, rapid across, plunge.
#[allow(clippy::too_many_arguments)]
fn own_link(plan: &Plan, i: usize, first: bool, pos: Option<Vec3>, z: f64, above: f64, cut: &Cut, start: Vec2) -> Option<Vec<Move>> {
    let link = &cut.link;
    let h = &cut.heights;
    let p = pos.filter(|p| p.z < h.retract - 1e-9)?;
    if !link.active() || (i == 0 && first) {
        return None;
    }
    let air = if i == 0 { plan.wrap_air } else { plan.air.get(i - 1).copied().unwrap_or(false) };
    // To the next level the way over the faced floor is clear at the floor's height; between two
    // passes of a level only the air is.
    let free_floor = i == 0;
    let zl = p.z.max(z);
    let (feed, plunge) = (cut.feeds.cut, cut.feeds.plunge);
    let down = |at: Vec2, from: f64| (z < from - 1e-9).then(|| Move::Feed { to: Vec3::new(at.x, at.y, z), feed: plunge });
    if link.stay_down && (air || free_floor) {
        let mut out = vec![Move::Feed { to: Vec3::new(start.x, start.y, zl), feed }];
        out.extend(down(start, zl));
        return Some(out);
    }
    if link.lift > 0.0 {
        let height = if air || free_floor { zl + link.lift } else { (zl + link.lift).max(above) };
        if height < h.retract - 1e-9 && (air || free_floor || height >= above - 1e-9) {
            let (up, over) = (Vec3::new(p.x, p.y, height), Vec3::new(start.x, start.y, height));
            let mut out = if link.lift_feed {
                vec![Move::Feed { to: up, feed }, Move::Feed { to: over, feed }]
            } else {
                vec![Move::Rapid { to: up }, Move::Rapid { to: over }]
            };
            out.extend(down(start, height));
            return Some(out);
        }
    }
    None
}

/// One depth level. `above` is the floor of the level before (the top for the first one), and
/// `first` says that the tool arrives from elsewhere, not from the previous level of this region.
fn emit_level(plan: &Plan, z: f64, above: f64, first: bool, cut: &Cut, moves: &mut Vec<Move>, pos: &mut Option<Vec3>) -> Result<()> {
    let h = &cut.heights;
    let go = |m: Move, moves: &mut Vec<Move>, pos: &mut Option<Vec3>| {
        if let Some(to) = m.target() {
            *pos = Some(to);
        }
        moves.push(m);
    };
    for (i, chain) in plan.chains.iter().enumerate() {
        let start = chain[0];
        let linked = i > 0 && plan.stay.get(i - 1).copied().unwrap_or(false);
        if linked {
            go(Move::Feed { to: Vec3::new(start.x, start.y, z), feed: cut.feeds.cut }, moves, pos);
        } else if let Some(link) = own_link(plan, i, first, *pos, z, above, cut, start) {
            for m in link {
                go(m, moves, pos);
            }
        } else {
            match *pos {
                None => go(Move::Rapid { to: Vec3::new(start.x, start.y, h.clearance) }, moves, pos),
                Some(p) if p.z < h.retract => go(Move::Rapid { to: Vec3::new(p.x, p.y, h.retract) }, moves, pos),
                Some(_) => {}
            }
            if pos.is_none_or(|p| Vec2::new(p.x, p.y).dist(start) > 1e-9 || p.z != h.retract) {
                go(Move::Rapid { to: Vec3::new(start.x, start.y, h.retract) }, moves, pos);
            }
            go(Move::Feed { to: Vec3::new(start.x, start.y, z), feed: cut.feeds.plunge }, moves, pos);
        }
        for p in &chain[1..] {
            go(Move::Feed { to: Vec3::new(p.x, p.y, z), feed: cut.feeds.cut }, moves, pos);
        }
        if moves.len() > MAX_MOVES {
            return Err(CamError::TooLarge(format!("the toolpath has more than {MAX_MOVES} moves")));
        }
    }
    Ok(())
}

/// Faces `regions`: at every depth level from the top height down (stepdown passes, then the
/// finish pass), parallel passes (zigzag or one way) or inward rings (spiral) over each region
/// grown by the overrun. A region's holes are ignored: facing covers the outline.
pub fn face(regions: &[Region2], tool: &Tool, params: &FaceParams, cut: &Cut) -> Result<Toolpath> {
    tool.validate()?;
    mills(tool)?;
    cut.validate()?;
    check_leave(params.stock_to_leave)?;
    check_tolerance(params.tolerance)?;
    if !(params.stepover >= 1.0e-3) || !(params.stepover <= tool.diameter) {
        return invalid("the stepover must be between 1 micron and the tool diameter");
    }
    if !params.angle.is_finite() || params.angle.abs() > 100.0 {
        return invalid("the angle must be a finite number");
    }
    if !params.overrun.is_finite() || !(0.0..=crate::params::MAX_COORD).contains(&params.overrun) {
        return invalid("the overrun must be 0 or more");
    }
    if let Some(f) = params.finish_stepdown
        && !(f.is_finite() && (0.0..=crate::params::MAX_COORD).contains(&f))
    {
        return invalid("the finish stepdown must be 0 or more");
    }
    if regions.is_empty() {
        return invalid("the operation has no regions");
    }
    let (top, floor) = (cut.heights.top, cut.heights.bottom + params.stock_to_leave);
    if !(floor < top - 1e-9) {
        return invalid("there is nothing to face: the top is not above the bottom with the stock to leave");
    }
    let depths = levels(top, floor, cut.stepdown, params.finish_stepdown)?;
    let mut moves: Vec<Move> = Vec::new();
    let mut pos: Option<Vec3> = None;
    for region in regions {
        let grown = grown(region, params.overrun, params.tolerance)?;
        let plan = match params.strategy {
            FaceStrategy::Spiral => spiral_plan(&grown, tool, params)?,
            FaceStrategy::Zigzag | FaceStrategy::OneWay => parallel_plan(region, &grown, tool, params, cut.link.stay_down)?,
        };
        let mut above = top;
        for (k, z) in depths.iter().enumerate() {
            emit_level(&plan, *z, above, k == 0, cut, &mut moves, &mut pos)?;
            above = *z;
        }
    }
    if let Some(p) = pos {
        moves.push(Move::Rapid { to: Vec3::new(p.x, p.y, cut.heights.clearance) });
    }
    let path = Toolpath { moves };
    crate::check::verify_linked(&path, &cut.heights, cut.link.lift > 0.0 && !cut.link.lift_feed)?;
    Ok(path)
}
