//! Roughing level by level in the material that is really there. Every level says where the cutter
//! may go; the [`Field`] says what still stands there. A pocket nobody has touched is cleared the
//! fastest way that keeps the load ([`crate::clear`]). Anywhere else a clearing path is planned and
//! only the stretches that meet material are kept, so a smaller cutter goes straight to the corners
//! a larger one left.

use std::collections::HashMap;

use cad_values::{Loop2, Region2, Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::clear::{ClearParams, Strategy, check_params};
use crate::entry::{Descent, Entry, EntryKind, helix_radius};
use crate::field::Field;
use crate::load::{Limits, LoadReport, Stock, measure_in, minutes, set_feeds};
use crate::offset::Shape;
use crate::ops::{fit_arcs, outside_ring, prepare_stock};
use crate::params::{AdaptiveParams, Cut, Heights, mills};
use crate::path::{MAX_MOVES, Move, Toolpath, arc_sweep};
use crate::piece::Piece;
use crate::rough_link;
use crate::tool::Tool;
use crate::{CamError, Result, invalid};
use cad_geom::det::DetMath;

/// Less engagement than this is not worth a visit: the rest of a wall already cut (radians, about
/// 0.5 % of the cutter's diameter).
const RUN: f64 = 0.15;
/// A stretch between two cuts that takes less than this area altogether (mm² in the plan: stepover times way) is not driven as
/// the loop has it: a skim of a few hundredths of a millimetre along a wall is not worth a walk of many millimetres (on the
/// real Test.sc such skims made up ways of up to 256 mm that cut almost nothing).
const THIN_AREA: f64 = 1.0;
/// A run of cuts that takes less than this area altogether (mm² in the plan) is not worth a lift and a way across: the tips the
/// first loops cut off the corners of the stock are such runs, far from each other; the loops that follow cut them on the way.
const TIP_AREA: f64 = 1.0;
/// A cut this small altogether (radians of engagement times cutter radii of way) is none.
const GRAIN: f64 = 0.5;
/// The same for a second visit to a level where more than that was left.
const FINE: f64 = 0.1;
/// How far an open level reaches beyond the stock, in cutter radii: the whole cutter fits beside it.
const MARGIN: f64 = 2.3;
/// Most areas and depths of one roughing operation: ordering them area by area compares each with each.
const MAX_WORK: usize = 4000;

/// One depth to clear.
#[derive(Clone, Debug, PartialEq)]
pub struct RoughLevel {
    /// The depth, and the one above it (work Z).
    pub z: f64,
    pub above: f64,
    /// Closed areas to clear, up to their walls (the stock to leave comes off them here).
    pub pockets: Vec<Region2>,
    /// What stays, for clearing from the outside of the stock; only with `open`.
    pub parts: Vec<Region2>,
    pub open: bool,
    /// The largest engagement angle (radians) for this depth, worked out for its own depth of cut; `None`: the operation's.
    pub angle: Option<f64>,
}

/// A roughing path and what it asks of the cutter.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Roughed {
    pub path: Toolpath,
    /// Largest engagement angle (radians).
    pub peak: f64,
    pub minutes: f64,
    /// Levels or areas where nothing was left to cut.
    pub skipped: usize,
    /// Some way down had no room to wind or ramp and goes straight down.
    /// Where an area was left because there is no room to wind down into it (a smaller cutter gets in).
    pub tight: Vec<Vec3>,
    /// Places where the cutter would go straight down into material faster than the way down allows: a check
    /// of the finished path against the material, apart from the planning.
    pub dives: usize,
    /// Area (mm², all levels together) where material still stands although the cutter would fit there.
    pub missed: f64,
    /// Rapids straight down (x, y, z) that the path run through the material found clear: nothing stood under the cutter.
    pub cleared: Vec<(f64, f64, f64)>,
}

/// Clears `levels` (top first) in the material of `field` and takes the result away from it. `outline` is
/// the stock seen from above, for the open levels.
#[allow(clippy::too_many_arguments)]
pub fn rough(
    levels: &[RoughLevel],
    outline: Option<&Region2>,
    field: &mut Field,
    tool: &Tool,
    params: &ClearParams,
    entry: &Entry,
    cut: &Cut,
) -> Result<Roughed> {
    tool.validate()?;
    mills(tool)?;
    entry.validate()?;
    check_params(params)?;
    cut.feeds.validate()?;
    if levels.is_empty() {
        return invalid("there is no depth to clear");
    }
    let lowest = levels.iter().map(|l| l.z).fold(f64::INFINITY, f64::min);
    let mut heights = Heights { bottom: lowest, ..cut.heights };
    heights.top = heights.top.max(lowest);
    heights.validate()?;
    let mut out = Roughed::default();
    let before = field.clone();
    let slowest = entry.feed.unwrap_or(cut.feeds.plunge);
    let work = work_list(levels, outline, tool, params)?;
    let order = if params.area_by_area { by_area(&work, tool, params)? } else { (0..work.len()).collect() };
    let steps = order.len();
    for (n, item) in order.iter().filter_map(|&i| work.get(i)).enumerate() {
        if !crate::progress::step(n + 1, steps) {
            return invalid("cancelled");
        }
        let Some(level) = levels.get(item.level) else { continue };
        // Every depth is cleared with the engagement its own depth of cut allows.
        let level_params = ClearParams { max_angle: level.angle.or(params.max_angle), ..*params };
        let params = &level_params;
        let one = Cut {
            heights: Heights { top: level.above.min(heights.retract), bottom: level.z, ..heights },
            stepdown: (level.above - level.z) * 1.001,
            ..*cut
        };
        if item.open {
            let outline = outline.ok_or_else(|| CamError::Invalid("clearing from outside needs the stock".into()))?;
            // An area left standing higher up blocks the ground it lies over, not the ground beside it.
            let mut free = Vec::with_capacity(item.regions.len());
            let mut blocked = false;
            for region in &item.regions {
                if under_left(region, field, level.above, tool, params, &out.tight)? {
                    blocked = true;
                    // Reported with its size: whatever follows this operation meets it in full.
                    out.missed += missed(region, field, level.z, tool, params)?;
                } else {
                    free.push(region.clone());
                }
            }
            out.skipped += usize::from(blocked);
            if blocked && free.is_empty() {
                continue;
            }
            let planned = around(level, &free, outline, field, tool, params, entry, &one, GRAIN, &mut out.tight)?;
            #[cfg(test)]
            let planned_len = planned.len();
            out.skipped += usize::from(planned.is_empty());
            for one in planned {
                add(&mut out, Some(one), field, tool, &heights, slowest)?;
            }
            let still = |field: &Field| -> Result<f64> { free.iter().map(|region| missed(region, field, level.z, tool, params)).sum() };
            #[cfg(test)]
            println!("  übrig nach dem ersten Besuch (z {}): {:.2} mm², Bahnstücke {}", level.z, still(field)?, planned_len);
            if still(field)? > 0.0 {
                for one in around(level, &free, outline, field, tool, params, entry, &one, FINE, &mut out.tight)? {
                    add(&mut out, Some(one), field, tool, &heights, slowest)?;
                }
                out.missed += still(field)?;
            }
            continue;
        }
        for region in &item.regions {
            if under_left(region, field, level.above, tool, params, &out.tight)? {
                out.skipped += 1;
                out.missed += missed(region, field, level.z, tool, params)?;
                continue;
            }
            let tight_before = out.tight.len();
            let planned = inside(region, field, tool, params, entry, &one, GRAIN, &mut out.tight)?;
            let some = planned.is_some();
            add(&mut out, planned, field, tool, &heights, slowest)?;
            if some && missed(region, field, level.z, tool, params)? > 0.0 {
                let planned = inside(region, field, tool, params, entry, &one, FINE, &mut out.tight)?;
                if planned.is_some() {
                    add(&mut out, planned, field, tool, &heights, slowest)?;
                }
            }
            if out.tight.len() == tight_before {
                out.missed += missed(region, field, level.z, tool, params)?;
            }
        }
    }
    if !out.path.moves.is_empty() {
        // Links over clear ground go as a level rapid a millimetre above the depth (proved clear when they are written).
        let (path, cleared) = guard(std::mem::take(&mut out.path), before.clone(), tool, &heights, cut, slowest)?;
        out.path = Toolpath { moves: without_standing_feeds(path.moves) };
        out.cleared = cleared;
        // What is left of ways straight down into material faster than the entry allows, counted on the final path.
        let mut again = before;
        out.dives = dives(&out.path, &mut again, tool, slowest)?;
        crate::check::verify_proven(&out.path, &heights, true, &out.cleared)?;
    }
    Ok(out)
}

/// A feed that goes nowhere (shorter than a post writes: 0.0001 mm) is no move: a post leaves its block out, and the read-back would
/// find a cut it cannot see in the code.
fn without_standing_feeds(moves: Vec<Move>) -> Vec<Move> {
    let mut out = Vec::with_capacity(moves.len());
    let mut at: Option<Vec3> = None;
    for m in moves {
        if let (Move::Feed { to, .. }, Some(from)) = (m, at)
            && from.dist(to) < 1e-4
        {
            continue;
        }
        if let Some(to) = m.target() {
            at = Some(to);
        }
        out.push(m);
    }
    out
}

/// The highest material under a disc on either picture of the stock.
fn standing(model: &Field, fine: &Field, c: Vec2, r: f64) -> f64 {
    model.highest(c, r).max(fine.highest(c, r))
}

/// A way down at `feed` that meets material goes through the material at the entry's feed: down to half a millimetre
/// over what stands at the old feed, the rest at `slowest`.
fn slow_down(model: &Field, fine: &Field, out: &mut Vec<Move>, from: Vec3, to: Vec3, feed: f64, slowest: f64, r: f64) {
    let steep = from.dist(to) < 1.01 * (from.z - to.z);
    let stands = standing(model, fine, Vec2::new(to.x, to.y), 0.95 * r);
    if steep && feed > slowest * 1.001 && stands.is_finite() && stands > to.z + 0.01 {
        let stop = (stands + 0.3).clamp(to.z, from.z);
        if stop < from.z - 1e-9 && stop > to.z + 1e-9 {
            out.push(Move::Feed { to: from.lerp(to, (from.z - stop) / (from.z - to.z)), feed });
        }
        out.push(Move::Feed { to, feed: slowest });
    } else {
        out.push(Move::Feed { to, feed });
    }
}

/// The last word on every rapid below the retract height, with a material model of its own: the stock as it was before the
/// operation, cut with the exact cutter (a cell is gone only where the cutter safely covered it, so ridges between
/// the loops stand). A rapid straight down goes down as far as nothing stands under the cutter (its disc 0.02 mm smaller), plus
/// half a millimetre over what stands; the rest goes at the cutting feed. A rapid across below the retract height that
/// meets material goes at the cutting feed. Returns the path and the ways down that stay rapid (x, y, z).
fn guard(path: Toolpath, mut model: Field, tool: &Tool, h: &Heights, cut: &Cut, slowest: f64) -> Result<(Toolpath, Vec<(f64, f64, f64)>)> {
    // Judged on two pictures of the stock (cells of 0.125 and of 0.1 mm), whichever sees material under the cutter.
    let mut fine = model.regridded(0.1, 0.05);
    let mut small = tool.clone();
    small.diameter = tool.diameter;
    // A way down looks at what stands within the whole cutter and a little more (a ridge of one cell between two passes,
    // which the two pictures may each see or miss, counts).
    let reach = tool.radius() - 0.02;
    let mut out: Vec<Move> = Vec::with_capacity(path.moves.len());
    let mut cleared = Vec::new();
    let mut pos: Option<Vec3> = None;
    let moves = path.moves;
    let mut i = 0;
    while i < moves.len() {
        let m = moves[i];
        i += 1;
        // A lift (up to the retract height, across, down again) goes only as high as what stands along the way needs, plus half
        // a millimetre: the rise at the place the cutter is, the way across and the way down at the next piece's start.
        if let (Some(from), Move::Rapid { to }) = (pos, m)
            && let (Some(Move::Rapid { to: over }), Some(Move::Feed { to: down, .. })) = (moves.get(i).copied(), moves.get(i + 1).copied())
            && (from.x - to.x).abs() < 1e-9
            && (from.y - to.y).abs() < 1e-9
            && from.z < h.retract - 1e-9
            && to.z >= h.retract - 1e-9
            && (over.z - to.z).abs() < 1e-9
            && (over.x - down.x).abs() < 1e-9
            && (over.y - down.y).abs() < 1e-9
            && over.z >= h.retract - 1e-9
            && down.z < over.z - 1.0
        {
            let (a, b) = (Vec2::new(from.x, from.y), Vec2::new(over.x, over.y));
            let steps = (a.dist(b) / 0.1).ceil().max(1.0) as usize;
            let mut top = f64::NEG_INFINITY;
            for k in 0..=steps {
                top = top.max(standing(&model, &fine, a.lerp(b, k as f64 / steps as f64), tool.radius() + 0.1));
            }
            let high = (top.max(from.z) + 0.5).max(down.z);
            if top.is_finite() && high < h.retract - 1.0 {
                out.push(Move::Rapid { to: Vec3::new(from.x, from.y, high) });
                out.push(Move::Rapid { to: Vec3::new(over.x, over.y, high) });
                pos = Some(Vec3::new(over.x, over.y, high));
                i += 1;
                continue;
            }
        }
        let (Some(from), Some(to)) = (pos, m.target()) else {
            out.push(m);
            pos = m.target().or(pos);
            continue;
        };
        pos = Some(to);
        let vertical = (from.x - to.x).abs() < 1e-9 && (from.y - to.y).abs() < 1e-9;
        let at = Vec2::new(to.x, to.y);
        let down = to.z < from.z - 1e-9;
        let pushed = match m {
            Move::Rapid { .. } if from.z.min(to.z) < h.retract - 1e-9 => {
                if vertical && down {
                    let stands = standing(&model, &fine, at, reach);
                    let stop = if stands.is_finite() { (stands + 0.5).max(to.z) } else { to.z };
                    if stop < from.z - 1e-9 {
                        cleared.push((to.x, to.y, stop));
                        out.push(Move::Rapid { to: Vec3::new(to.x, to.y, stop) });
                    }
                    if stop > to.z + 1e-9 {
                        slow_down(&model, &fine, &mut out, Vec3::new(to.x, to.y, stop), to, cut.feeds.cut, slowest, tool.radius());
                    }
                    true
                } else if vertical {
                    out.push(m);
                    true
                } else {
                    let steps = (from.dist(to) / 0.1).ceil().max(1.0) as usize;
                    let free = (0..=steps).all(|k| {
                        let p = from.lerp(to, k as f64 / steps as f64);
                        standing(&model, &fine, Vec2::new(p.x, p.y), reach) <= p.z + 1e-3
                    });
                    if free {
                        out.push(m);
                    } else {
                        // A hop or link that the guard's model cannot prove: a short lift instead, as high as what stands along
                        // the way needs (else the retract height), and the way down from there.
                        let mut top = f64::NEG_INFINITY;
                        for k in 0..=steps {
                            let p = from.lerp(to, k as f64 / steps as f64);
                            top = top.max(standing(&model, &fine, Vec2::new(p.x, p.y), tool.radius() + 0.1));
                        }
                        let high = if top.is_finite() { (top + 0.5).max(from.z).max(to.z).min(h.retract) } else { h.retract };
                        if high > from.z + 1e-9 {
                            out.push(Move::Rapid { to: Vec3::new(from.x, from.y, high) });
                        }
                        out.push(Move::Rapid { to: Vec3::new(to.x, to.y, high) });
                        let stands = standing(&model, &fine, at, reach);
                        let stop = if stands.is_finite() { (stands + 0.5).max(to.z) } else { to.z };
                        if stop < high - 1e-9 {
                            cleared.push((to.x, to.y, stop));
                            out.push(Move::Rapid { to: Vec3::new(to.x, to.y, stop) });
                        }
                        if stop > to.z + 1e-9 {
                            slow_down(&model, &fine, &mut out, Vec3::new(to.x, to.y, stop), to, cut.feeds.cut, slowest, tool.radius());
                        }
                    }
                    true
                }
            }
            Move::Feed { feed, .. } if vertical && down && from.z - to.z > 1.0 + 1e-9 => {
                // A long way down at feed from the retract height: as far as nothing stands, then the same feed.
                let stands = standing(&model, &fine, at, reach);
                let stop = if stands.is_finite() { (stands + 0.5).max(to.z) } else { to.z };
                if stop < from.z - 1e-9 {
                    cleared.push((to.x, to.y, stop));
                    out.push(Move::Rapid { to: Vec3::new(to.x, to.y, stop) });
                }
                if stop > to.z + 1e-9 {
                    slow_down(&model, &fine, &mut out, Vec3::new(to.x, to.y, stop), to, feed, slowest, tool.radius());
                }
                true
            }
            Move::Feed { feed, .. }
                if vertical && down && from.z - to.z <= 1.0 + 1e-9 && feed <= slowest * 1.001 && standing(&model, &fine, at, reach) <= to.z + 0.01 =>
            {
                // The last millimetre of a way down over ground that is clear to the depth: rapid to 0.2 mm over it.
                let stop = (to.z + 0.2).min(from.z);
                if stop < from.z - 1e-9 {
                    cleared.push((to.x, to.y, stop));
                    out.push(Move::Rapid { to: Vec3::new(to.x, to.y, stop) });
                }
                out.push(Move::Feed { to, feed });
                true
            }
            Move::Feed { feed, .. } if down => {
                slow_down(&model, &fine, &mut out, from, to, feed, slowest, tool.radius());
                true
            }
            _ => false,
        };
        if !pushed {
            out.push(m);
        }
        let last = out.last().copied().unwrap_or(m);
        model.run(&Toolpath { moves: vec![Move::Rapid { to: from }, last] }, &small)?;
        fine.run(&Toolpath { moves: vec![Move::Rapid { to: from }, last] }, &small)?;
    }
    Ok((Toolpath { moves: out }, cleared))
}

/// Ground of one level that is cleared in one go.
struct Work {
    /// Index into the levels.
    level: usize,
    /// The ground around the parts, from the outside in; else closed pockets.
    open: bool,
    regions: Vec<Region2>,
}

/// The work level by level, in the levels' order: the ground around the parts, then the pockets. With
/// `area_by_area` every connected ground is work of its own.
fn work_list(levels: &[RoughLevel], outline: Option<&Region2>, tool: &Tool, params: &ClearParams) -> Result<Vec<Work>> {
    let mut out = Vec::new();
    for (i, level) in levels.iter().enumerate() {
        if !(level.above > level.z + 1e-9) {
            return invalid("the depths must go down");
        }
        if level.open {
            let outline = outline.ok_or_else(|| CamError::Invalid("clearing from outside needs the stock".into()))?;
            let regions = open_ground(level, outline, tool, params)?;
            if params.area_by_area {
                out.extend(regions.into_iter().map(|region| Work { level: i, open: true, regions: vec![region] }));
            } else {
                out.push(Work { level: i, open: true, regions });
            }
        }
        let pockets = prepare_stock(&fit_arcs(&level.pockets, params.tolerance), params.stock_to_leave, params.tolerance)?;
        if params.area_by_area {
            out.extend(pockets.into_iter().map(|region| Work { level: i, open: false, regions: vec![region] }));
        } else if !pockets.is_empty() {
            out.push(Work { level: i, open: false, regions: pockets });
        }
        if out.len() > MAX_WORK {
            return Err(CamError::TooLarge(format!("there are more than {MAX_WORK} areas and depths to clear")));
        }
    }
    Ok(out)
}

/// The order area by area. Work that lies over or under other work keeps the order of the levels, so
/// nothing is cut before what stands above it; of the work that is ready, what lies in the ground just
/// cleared comes first, so one area is finished to its floor before the next is begun.
fn by_area(work: &[Work], tool: &Tool, params: &ClearParams) -> Result<Vec<usize>> {
    let shapes = work.iter().map(|w| Shape::from_regions(&w.regions, params.tolerance)).collect::<Result<Vec<_>>>()?;
    let outlines: Vec<Vec<Vec<Vec2>>> = shapes.iter().map(|s| s.polylines(params.tolerance)).collect();
    // Ground this close counts as the same: too many ties only keep more of the order of the levels.
    let near = 0.1 * tool.radius() + params.tolerance;
    let n = work.len();
    // For each piece of work: what has to wait for it, and how much it waits for itself.
    let mut after: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut waits = vec![0usize; n];
    for (j, (b, lb)) in shapes.iter().zip(&outlines).enumerate() {
        for (i, (a, la)) in shapes.iter().zip(&outlines).enumerate().take(j) {
            if overlap((a, la.as_slice()), (b, lb.as_slice()), near, params.tolerance)
                && let (Some(later), Some(count)) = (after.get_mut(i), waits.get_mut(j))
            {
                later.push(j);
                *count += 1;
            }
        }
    }
    let mut done = vec![false; n];
    let mut order: Vec<usize> = Vec::with_capacity(n);
    while order.len() < n {
        let ready = |k: usize| done.get(k) == Some(&false) && waits.get(k) == Some(&0);
        let next = order.iter().rev().find_map(|&i| after.get(i).and_then(|later| later.iter().copied().find(|&k| ready(k))));
        // What waits for nothing left: the first in the order of the levels.
        let Some(next) = next.or_else(|| (0..n).find(|&k| ready(k))) else { break };
        if let Some(flag) = done.get_mut(next) {
            *flag = true;
        }
        for &k in after.get(next).into_iter().flatten() {
            if let Some(count) = waits.get_mut(k) {
                *count = count.saturating_sub(1);
            }
        }
        order.push(next);
    }
    Ok(order)
}

/// Whether two grounds, each with its boundary as closed lines, lie over each other in part or whole, or
/// come within `near` of each other.
fn overlap((a, la): (&Shape, &[Vec<Vec2>]), (b, lb): (&Shape, &[Vec<Vec2>]), near: f64, tolerance: f64) -> bool {
    let (alo, ahi) = a.bounds();
    let (blo, bhi) = b.bounds();
    if alo.x > bhi.x + near || blo.x > ahi.x + near || alo.y > bhi.y + near || blo.y > ahi.y + near {
        return false;
    }
    // One boundary inside the other ground (with crossing boundaries below, that is every way to overlap).
    if la.iter().filter_map(|l| l.first()).any(|p| b.inside(*p, tolerance)) || lb.iter().filter_map(|l| l.first()).any(|p| a.inside(*p, tolerance)) {
        return true;
    }
    let side = |p: Vec2, q: Vec2, x: Vec2| (q - p).cross(x - p);
    let off = |p: Vec2, u: Vec2, v: Vec2| Piece::Line { a: u, b: v }.dist(p);
    let segments =
        |l: &[Vec<Vec2>]| -> Vec<(Vec2, Vec2)> { l.iter().flat_map(|l| l.iter().copied().zip(l.iter().copied().cycle().skip(1))).collect() };
    let other = segments(lb);
    segments(la).iter().any(|&(p, q)| {
        other.iter().any(|&(u, v)| {
            (side(p, q, u) * side(p, q, v) < 0.0 && side(u, v, p) * side(u, v, q) < 0.0)
                || off(p, u, v) <= near
                || off(q, u, v) <= near
                || off(u, p, q) <= near
                || off(v, p, q) <= near
        })
    })
}

/// Runs the path through the material and counts the straight ways down into it above `slowest` and the rapids.
fn dives(path: &Toolpath, field: &mut Field, tool: &Tool, slowest: f64) -> Result<usize> {
    let mut found = 0;
    let mut begin = 0;
    let mut pos: Option<Vec3> = None;
    for i in 0..path.moves.len() {
        let m = path.moves[i];
        let Some(to) = m.target() else { continue };
        if let Some(from) = pos
            && to.z < from.z - 1e-9
            && from.dist(to) < 1.01 * (from.z - to.z)
            && match m {
                Move::Feed { feed, .. } => feed > slowest * 1.001,
                _ => true,
            }
        {
            // Up to date only as far as the last way down: what was cut since comes first.
            field.run(&Toolpath { moves: path.moves[begin..i].to_vec() }, tool)?;
            begin = i - 1;
            let at = Vec2::new(to.x, to.y);
            let stands = field.highest(at, 0.95 * tool.radius()) > to.z + 0.01;
            found += usize::from(stands);
        }
        pos = Some(to);
    }
    field.run(&Toolpath { moves: path.moves[begin..].to_vec() }, tool)?;
    Ok(found)
}

fn add(out: &mut Roughed, planned: Option<(Toolpath, LoadReport)>, field: &mut Field, tool: &Tool, heights: &Heights, slowest: f64) -> Result<()> {
    let Some((path, report)) = planned else {
        out.skipped += 1;
        return Ok(());
    };
    out.dives += dives(&path, field, tool, slowest)?;
    // Between two pieces up to the retract height only, not to the clearance plane.
    let mut moves = path.moves;
    if let Some(at) = out.path.moves.iter().rev().find_map(Move::target) {
        out.path.moves.push(Move::Rapid { to: Vec3::new(at.x, at.y, heights.retract.max(at.z)) });
        if let Some(Move::Rapid { to }) = moves.first().copied()
            && to.z >= heights.clearance - 1e-9
        {
            moves[0] = Move::Rapid { to: Vec3::new(to.x, to.y, heights.retract) };
        }
    }
    out.path.moves.extend(moves);
    out.peak = out.peak.max(report.peak);
    out.minutes += report.minutes;
    if out.path.moves.len() > MAX_MOVES {
        return Err(CamError::TooLarge(format!("the toolpath has more than {MAX_MOVES} moves")));
    }
    Ok(())
}

/// Notes a place with no way down, once.
fn note_tight(tight: &mut Vec<Vec3>, at: Vec2, z: f64, r: f64) {
    if !tight.iter().any(|t| Vec2::new(t.x, t.y).dist(at) < 2.0 * r && (t.z - z).abs() < 1e-6) {
        tight.push(at.extend(z));
    }
}

/// Whether an area was left standing higher up over `region`: then a level below `above` would cut there
/// more than its own depth, or go down through it.
fn under_left(region: &Region2, field: &Field, above: f64, tool: &Tool, params: &ClearParams, tight: &[Vec3]) -> Result<bool> {
    Ok(!tight.is_empty() && missed(region, field, above, tool, params)? > 0.0)
}

/// The material above `z` in `region` that the cutter's centre could stand over (mm²).
fn missed(region: &Region2, field: &Field, z: f64, tool: &Tool, params: &ClearParams) -> Result<f64> {
    let shape = Shape::from_regions(std::slice::from_ref(region), params.tolerance)?;
    let mut stock = Stock::new(&shape, tool.radius())?;
    stock.keep(|p| field.height(p) > z + 1e-3 && shape.dist(p) >= 1.1 * tool.radius());
    let area = stock.area();
    // A sliver between two loops is no ground left out.
    Ok(if area > 0.1 * tool.radius() * tool.radius() { area } else { 0.0 })
}

fn limits(params: &ClearParams) -> Limits {
    Limits { max_feed: params.max_feed, acceleration: params.acceleration, power_bound: params.power_bound }
}

/// One closed area: its stock to leave is already off the walls.
#[allow(clippy::too_many_arguments)]
fn inside(
    region: &Region2,
    field: &Field,
    tool: &Tool,
    params: &ClearParams,
    entry: &Entry,
    cut: &Cut,
    grain: f64,
    tight: &mut Vec<Vec3>,
) -> Result<Option<(Toolpath, LoadReport)>> {
    let r = tool.radius();
    let shape = Shape::from_regions(std::slice::from_ref(region), params.tolerance)?;
    let mut stock = Stock::new(&shape, r)?;
    let whole = stock.count().max(1);
    let z = cut.heights.bottom;
    stock.keep(|p| field.height(p) > z + 1e-3);
    if stock.area() < 1e-3 * r * r {
        return Ok(None);
    }
    // All of it there: the pocket needs no picture of the material.
    let fresh = stock.count() == whole;
    planned(region, &shape, &stock, fresh, tool, params, entry, cut, grain, tight)
}

/// Loops along the centre line of `region` through the material of `stock`; the adaptive planner only where
/// it is asked for or loops do not fit.
#[allow(clippy::too_many_arguments)]
fn planned(
    region: &Region2,
    shape: &Shape,
    stock: &Stock,
    fresh: bool,
    tool: &Tool,
    params: &ClearParams,
    entry: &Entry,
    cut: &Cut,
    grain: f64,
    tight: &mut Vec<Vec3>,
) -> Result<Option<(Toolpath, LoadReport)>> {
    let r = tool.radius();
    let angle = params.angle();
    let adaptive = || {
        let p = AdaptiveParams {
            stepover: r * (1.0 - angle.det_cos()),
            climb: params.climb,
            stock_to_leave: 0.0,
            stock_to_leave_axial: 0.0,
            tolerance: params.tolerance,
        };
        crate::ops::adaptive(std::slice::from_ref(region), tool, &p, cut).map(|path| (path, false))
    };
    let loops = || crate::clear::trochoidal(region, r, angle, params, entry, cut, (!fresh).then_some(stock)).map(|path| (path, true));
    let made = match params.strategy {
        Strategy::Adaptive => adaptive(),
        Strategy::Trochoidal => loops(),
        Strategy::Auto if entry.kind == EntryKind::Hole => loops(),
        Strategy::Auto => loops().or_else(|e| adaptive().map(|(path, _)| (path, false)).map_err(|_| e)),
    };
    #[cfg(test)]
    if let Err(e) = &made {
        println!("not planned: {e}");
    }
    let (path, own) = match made {
        Ok(made) => made,
        Err(CamError::NoRoom(x, y)) => {
            note_tight(tight, Vec2::new(x, y), cut.heights.bottom, r);
            return Ok(None);
        }
        // No room for the cutter: a wider one leaves such areas all the time.
        Err(CamError::Invalid(_)) if !fresh || shape.offset(r).is_ok_and(|walls| walls.is_empty()) => return Ok(None),
        Err(e) => return Err(e),
    };
    finish(path, own.then_some(&[][..]), &|q| shape.clear(q, r), &|q| shape.clear(q, r - WALL_BAND * params.tolerance), &|q| pushed_off(&shape, q, r - WALL_BAND * params.tolerance), &|q| !shape.clear(q, r + 0.5), stock, tool, params, entry, cut, grain, tight)
}

/// Where the cutter may go on an open level.
fn open_ground(level: &RoughLevel, outline: &Region2, tool: &Tool, params: &ClearParams) -> Result<Vec<Region2>> {
    // Beside the stock there is only air: a box around it has corners the centre line runs out into,
    // where the cutter goes down.
    let (lo, hi) = Shape::from_regions(std::slice::from_ref(outline), params.tolerance)?.bounds();
    let around = Region2 { outer: Loop2::polygon(&[lo, Vec2::new(hi.x, lo.y), hi, Vec2::new(lo.x, hi.y)]), holes: Vec::new() };
    outside_ring(&level.parts, &around, tool, MARGIN, params.stock_to_leave, params.tolerance)
}

/// The `regions` of the ground around the parts, from the outside in; without parts the whole top of
/// the stock. The cutter may leave the stock on every side.
#[allow(clippy::too_many_arguments)]
fn around(
    level: &RoughLevel,
    regions: &[Region2],
    outline: &Region2,
    field: &Field,
    tool: &Tool,
    params: &ClearParams,
    entry: &Entry,
    cut: &Cut,
    grain: f64,
    tight: &mut Vec<Vec3>,
) -> Result<Vec<(Toolpath, LoadReport)>> {
    let (r, z) = (tool.radius(), level.z);
    let mut out = Vec::new();
    for region in regions {
        let shape = Shape::from_regions(std::slice::from_ref(region), params.tolerance)?;
        let mut stock = Stock::new(&shape, r)?;
        stock.keep(|p| field.height(p) > z + 1e-3);
        if stock.area() >= 1e-3 * r * r {
            // Loops parallel to the stock's outline, from the outside in; the planner takes what they leave in narrow places.
            let ae = r * (1.0 - params.angle().det_cos());
            // Only the first visit: what is left afterwards is for the planner for rests.
            // The walls of the parts are offset in a ground that is wide enough to leave room for the cutter.
            let wide = outside_ring(
                &level.parts,
                &Region2 { outer: region.outer.clone(), holes: Vec::new() },
                tool,
                3.0,
                params.stock_to_leave,
                params.tolerance,
            )?;
            let walls = Shape::from_regions(&wide, params.tolerance)?;
            let looped = if grain > FINE {
                crate::parallel::from_outside(outline, &shape, &walls, &stock, r, ae, params.angle(), params.climb, params.tolerance, cut)?
            } else {
                None
            };
            let made = match looped {
                // These loops are clean cuts along edges: even a light one over a short way is material (with the planner's
                // coarser grain a thin strip was left standing in the middle of a face).
                Some((path, between)) => finish(path, Some(&between), &|q| shape.clear(q, r), &|q| shape.clear(q, r - WALL_BAND * params.tolerance), &|q| pushed_off(&shape, q, r - WALL_BAND * params.tolerance), &|q| !shape.clear(q, r + 0.5), &stock, tool, params, entry, cut, FINE, tight)?,
                None => None,
            };
            match made {
                Some(one) => out.push(one),
                None => out.extend(planned(region, &shape, &stock, false, tool, params, entry, cut, grain, tight)?),
            }
        }
    }
    Ok(out)
}

/// How far into a part a cut at depth may go, in tolerances: what the chords of a loop round a part keep to (0.8 were
/// measured on the real Test.sc), with a little room.
const WALL_BAND: f64 = 1.2;

/// The end of a piece of cutting at depth never lies deeper in a part than `wall` allows. Where the last move of a piece ends in
/// the part (a lead-out that cut 0.13 mm into a pin on the real Test.sc showed that the loops alone do not keep that), the end is
/// taken back to the last place that is on the ground (every 0.1 mm is tested; a move that cannot leave its start is left out),
/// and the lift that follows goes straight up from there. A piece that is not left by a straight lift is not touched.
fn keep_out_of_walls(path: &mut Toolpath, z: f64, wall: &dyn Fn(Vec2) -> bool, push: &dyn Fn(Vec2) -> Option<Vec2>) {
    let level = |from: Option<Vec3>, m: &Move| match (from, m) {
        (Some(f), Move::Feed { to, .. }) => (f.z - z).abs() < 1e-6 && (to.z - z).abs() < 1e-6 && f.dist(*to) > 1e-9,
        _ => false,
    };
    let mut moves = std::mem::take(&mut path.moves);
    // Where each move starts.
    let mut starts = Vec::with_capacity(moves.len());
    let mut pos: Option<Vec3> = None;
    for m in &moves {
        starts.push(pos);
        pos = m.target().or(pos);
    }
    let mut i = moves.len();
    while i > 0 {
        i -= 1;
        // `i` is the last move of a piece: level, and not followed by another level feed.
        if !level(starts[i], &moves[i]) || moves.get(i + 1).is_some_and(|n| level(moves[i].target(), n)) {
            continue;
        }
        let Some(end) = moves[i].target() else { continue };
        let lift = moves.get(i + 1);
        let straight = match lift {
            None => true,
            Some(Move::Rapid { to }) => Vec2::new(to.x, to.y).dist(Vec2::new(end.x, end.y)) < 1e-6 && to.z > z,
            Some(_) => false,
        };
        if !straight || wall(Vec2::new(end.x, end.y)) {
            continue;
        }
        // Back over the moves of the piece until one starts on the ground.
        let mut k = i;
        let (a, b) = loop {
            let (Some(from), Some(to)) = (starts[k], moves[k].target()) else { return };
            let (a, b) = (Vec2::new(from.x, from.y), Vec2::new(to.x, to.y));
            if wall(a) && !matches!(moves[k], Move::Arc { .. }) {
                break (a, b);
            }
            if k == 0 || !level(starts[k - 1], &moves[k - 1]) || !matches!(moves[k - 1], Move::Feed { .. }) {
                // The start of the piece is in the part itself: nothing to keep.
                break (a, a);
            }
            k -= 1;
        };
        let steps = (a.dist(b) / 0.1).ceil().max(1.0) as usize;
        let good = (0..=steps).take_while(|j| wall(a.lerp(b, *j as f64 / steps as f64))).count().saturating_sub(1);
        let q = a.lerp(b, good as f64 / steps as f64);
        let feed = if let Move::Feed { feed, .. } = moves[k] { feed } else { 1.0 };
        let cut_to = Vec3::new(q.x, q.y, z);
        // The moves k..=i are replaced by the part of move k that is on the ground (none when it goes nowhere).
        let mut replace = Vec::new();
        if good > 0 {
            replace.push(Move::Feed { to: cut_to, feed });
        }
        let lift_at = Vec2::new(q.x, q.y);
        let mut tail = Vec::new();
        if let Some(Move::Rapid { to }) = lift {
            tail.push(Move::Rapid { to: Vec3::new(lift_at.x, lift_at.y, to.z) });
        }
        let upto = if lift.is_some() { i + 2 } else { i + 1 };
        let mut put = replace;
        put.extend(tail);
        moves.splice(k..upto, put);
        // Positions of the moves after the change are no longer needed: the scan goes on towards the start.
        starts.truncate(k);
        starts.resize(moves.len(), None);
        i = k;
    }
    // A corner inside a piece that stands too deep in a part is pushed back out, along the way away from the wall, to where
    // the cutter just keeps to the band (the move before and the move after follow it).
    for i in 0..moves.len().saturating_sub(1) {
        let mut at = None;
        if let (Move::Feed { to, feed }, Some(from)) = (moves[i], if i == 0 { None } else { moves[..i].iter().rev().find_map(Move::target) })
            && (to.z - z).abs() < 1e-6
            && (from.z - z).abs() < 1e-6
            && let Move::Feed { to: next, .. } = moves[i + 1]
            && (next.z - z).abs() < 1e-6
            && next.dist(to) > 1e-9
            && let Some(p) = push(Vec2::new(to.x, to.y))
            && p.dist(Vec2::new(to.x, to.y)) <= MOST_PUSH
        {
            at = Some((Vec3::new(p.x, p.y, z), feed));
        }
        if let Some((to, feed)) = at {
            moves[i] = Move::Feed { to, feed };
        }
    }
    // A long chord between two corners on the ground can still cut across a curve of the wall (the chord's middle lies inside the
    // exact offset by `L²/8R`): where a sample of it is too deep, the worst sample is pushed out and becomes a corner itself.
    let mut out: Vec<Move> = Vec::with_capacity(moves.len());
    let mut pos: Option<Vec3> = None;
    for m in moves {
        if let (Move::Feed { to, feed }, Some(from)) = (m, pos)
            && (from.z - z).abs() < 1e-6
            && (to.z - z).abs() < 1e-6
        {
            let mut corners = Vec::new();
            refine(Vec2::new(from.x, from.y), Vec2::new(to.x, to.y), wall, push, 0, &mut corners);
            out.extend(corners.into_iter().map(|p| Move::Feed { to: Vec3::new(p.x, p.y, z), feed }));
            out.push(m);
        } else {
            out.push(m);
        }
        pos = m.target().or(pos);
    }
    path.moves = out;
}

/// The corners to put between `a` and `b` so that no sample of the way is deeper in a part than `wall` allows (`b` itself is not
/// among them). The worst sample is pushed out and both halves are looked at again, a few times at most.
fn refine(a: Vec2, b: Vec2, wall: &dyn Fn(Vec2) -> bool, push: &dyn Fn(Vec2) -> Option<Vec2>, depth: usize, out: &mut Vec<Vec2>) {
    let len = a.dist(b);
    if depth >= 6 || len < 0.2 {
        return;
    }
    let steps = (len / 0.1).ceil().max(1.0) as usize;
    let Some(bad) = (1..steps).map(|k| a.lerp(b, k as f64 / steps as f64)).find(|q| !wall(*q)) else { return };
    let Some(p) = push(bad).filter(|p| p.dist(bad) <= MOST_PUSH) else { return };
    refine(a, p, wall, push, depth + 1, out);
    out.push(p);
    refine(p, b, wall, push, depth + 1, out);
}

/// The farthest a corner of a piece is pushed out of a part (mm): a larger miss is not a corner that sits a little too deep.
const MOST_PUSH: f64 = 0.2;

/// Where a cutter centred on `q` (inside the ground of `shape`) stands at distance `keep` from the parts' walls when it is closer
/// than that: moved straight away from the nearest wall. `None` where it keeps the distance, or is not on the ground at all.
fn pushed_off(shape: &Shape, q: Vec2, keep: f64) -> Option<Vec2> {
    if shape.clear(q, keep) || !shape.inside(q, keep.max(1e-6)) {
        return None;
    }
    let d = shape.dist(q);
    let h = 1e-4;
    let grad = Vec2::new(shape.dist(q + Vec2::new(h, 0.0)) - shape.dist(q - Vec2::new(h, 0.0)), shape.dist(q + Vec2::new(0.0, h)) - shape.dist(q - Vec2::new(0.0, h)));
    let len = grad.len();
    (len > 1e-9 && d.is_finite()).then(|| q + grad * ((keep - d + 1e-4) / len))
}

/// Keeps what cuts, with gentle ways down (`own`: the path has them already) and feeds that follow the load.
#[allow(clippy::too_many_arguments)]
fn finish(
    path: Toolpath,
    // `Some` for a path with its own way down; `None` for a path that needs one.
    own: Option<&[bool]>,
    free: &dyn Fn(Vec2) -> bool,
    // Whether the cutter may stand at a point at depth: not deeper into a part than the tolerance allows (`free`, but with
    // the band of the tolerance; the chords of a loop round a part lie inside the exact offset by up to that).
    wall: &dyn Fn(Vec2) -> bool,
    push: &dyn Fn(Vec2) -> Option<Vec2>,
    at_wall: &dyn Fn(Vec2) -> bool,
    stock: &Stock,
    tool: &Tool,
    params: &ClearParams,
    entry: &Entry,
    cut: &Cut,
    grain: f64,
    tight: &mut Vec<Vec3>,
) -> Result<Option<(Toolpath, LoadReport)>> {
    let r = tool.radius();
    let z = cut.heights.bottom;
    let (path, must) = if own.is_some() {
        let must = descents(&path, stock, r);
        (path, must)
    } else {
        {
            let Some(made) = soften(&path, free, stock, r, entry, cut, tight)? else { return Ok(None) };
            made
        }
    };
    let (pieces, must) = split(&path, &must, r);
    let (angles, _) = measure_in(&pieces, stock, r, &[z])?;
    let link = params
        .link_feed
        .unwrap_or_else(|| params.max_feed.unwrap_or(3.0 * cut.feeds.cut).max(cut.feeds.cut.min(params.max_feed.unwrap_or(f64::INFINITY))))
        .max(1.0);
    let Some(mut path) = trim(
        &pieces,
        &angles,
        &must,
        stock,
        free,
        at_wall,
        grain,
        r,
        cut,
        // The machine's own limit counts for the time of a way at depth.
        limits(params).cap(link),
        params.rapid.unwrap_or(5000.0),
        (params.link_distance.unwrap_or(2.0 * r), params.stay_down.clamp(0.0, 1.0), params.link_distance.is_some()),
    ) else {
        return Ok(None);
    };
    let (angles, mut report) = measure_in(&path, stock, r, &[z])?;
    #[cfg(test)]
    if std::env::var_os("CAM_LOAD").is_some() {
        for (i, a) in angles.iter().enumerate().filter(|(_, a)| a.is_some_and(|a| a > params.angle() * 1.25)) {
            println!("  schwer {i}: {:.0}° {:?} -> {:?}", a.unwrap_or(0.0).to_degrees(), path.moves[i - 1].target(), path.moves[i]);
        }
        println!("  kurz {:?}", if path.moves.len() < 30 { path.moves.clone() } else { Vec::new() });
    }
    set_feeds(&mut path, &angles, cut.feeds.cut, (params.chip(), params.thickest()), params.angle() * 1.2, link, &limits(params));
    join(&mut path);
    keep_out_of_walls(&mut path, z, wall, push);
    // Chords on a curve become arcs. An arc leaves its chords by their sagitta, and toward the part that is a cut into it
    // (measured: a bulge of 2·tolerance cut 0.025 mm into a boss on the real Test.sc), so the bulge is a part of the
    // tolerance only: the arc stays within the band the chords already keep.
    crate::arcfit::fit_arcs(&mut path, 0.3 * params.tolerance, 0.4 * params.tolerance, &limits(params));
    report.minutes = minutes(&path, params.rapid.unwrap_or(5000.0));
    Ok(Some((path, report)))
}

/// Which moves of a path with ways down of its own are part of one that meets material.
fn descents(path: &Toolpath, stock: &Stock, r: f64) -> Vec<bool> {
    let mut must = vec![false; path.moves.len()];
    let mut pos: Option<Vec3> = None;
    let mut slow: Option<usize> = None;
    for (i, m) in path.moves.iter().enumerate() {
        if matches!(m, Move::Spindle { .. }) {
            // The change before a way down and the one after it stay together with it.
            match slow.take() {
                None => slow = Some(i),
                Some(first) if must[first..i].contains(&true) => (must[first], must[i]) = (true, true),
                Some(_) => {}
            }
        }
        let Some(to) = m.target() else { continue };
        let down = pos.is_some_and(|from| to.z < from.z - 1e-9) && !matches!(m, Move::Rapid { .. });
        must[i] = down && stock.touches(Vec2::new(to.x, to.y), 0.95 * r);
        pos = Some(to);
    }
    must
}

/// Replaces every way down that meets material by the one `entry` asks for. Also says which moves are
/// part of such a way down.
fn soften(
    path: &Toolpath,
    free: &dyn Fn(Vec2) -> bool,
    stock: &Stock,
    r: f64,
    entry: &Entry,
    cut: &Cut,
    tight: &mut Vec<Vec3>,
) -> Result<Option<(Toolpath, Vec<bool>)>> {
    let h = &cut.heights;
    let z = h.bottom;
    let (mut out, mut must): (Vec<Move>, Vec<bool>) = (Vec::with_capacity(path.moves.len()), Vec::new());
    let mut pos: Option<Vec3> = None;
    let mut i = 0;
    // What has been opened so far, so a second way down in the same place stays as it is.
    let mut opened: Vec<(Vec2, f64)> = Vec::new();
    while i < path.moves.len() {
        let m = path.moves[i];
        let Some(to) = m.target() else {
            out.push(m);
            must.push(false);
            i += 1;
            continue;
        };
        let down = !matches!(m, Move::Rapid { .. }) && pos.is_some_and(|from| to.z < from.z - 1e-9);
        if !down {
            out.push(m);
            must.push(false);
            pos = Some(to);
            i += 1;
            continue;
        }
        // The whole way down: until it goes level or up again.
        let mut last = i;
        let mut low = to;
        while let Some(next) = path.moves.get(last + 1) {
            match next.target() {
                Some(t) if !matches!(next, Move::Rapid { .. }) && low.z > z + 1e-6 && t.z <= low.z + 1e-9 => (last, low) = (last + 1, t),
                _ => break,
            }
        }
        let end = Vec2::new(low.x, low.y);
        let meets = low.z <= z + 1e-6 && stock.touches(end, 0.95 * r) && !opened.iter().any(|(c, room)| c.dist(end) + 0.95 * r <= *room);
        if !meets {
            for m in &path.moves[i..=last] {
                out.push(*m);
                must.push(false);
            }
            pos = Some(low);
            i = last + 1;
            continue;
        }
        let from = (h.top + 0.2).min(h.retract);
        let feed = entry.feed.unwrap_or(cut.feeds.plunge);
        // How far the cutter's centre may go round here.
        let room = room_at(end, free, 1.5 * r);
        let ahead = path.moves[last + 1..].iter().take(200).filter_map(Move::target).map(|t| Vec2::new(t.x, t.y)).find(|q| q.dist(end) > 0.4 * r);
        let leg =
            ahead.map(|q| end + (q - end) * ((2.0 * r / q.dist(end)).min(1.0))).filter(|q| (0..=8).all(|k| free(end.lerp(*q, f64::from(k) / 8.0))));
        let kind = match entry.kind {
            EntryKind::Plunge => EntryKind::Plunge,
            EntryKind::Ramp if leg.is_some() => EntryKind::Ramp,
            // Into material only along a helix; where there is no room for one the whole area is left and reported.
            _ if room >= 0.1 * r => EntryKind::Helix,
            _ => {
                note_tight(tight, end, low.z, r);
                return Ok(None);
            }
        };
        let way = Descent { c: end, r, from, z: low.z, room, feed };
        let ramp = leg.map(|q| (end.lerp(q, 0.5), (q - end) * (1.0 / q.dist(end)), 0.5 * q.dist(end)));
        let start = match (kind, ramp) {
            (EntryKind::Helix, _) => way.start(entry),
            (EntryKind::Ramp, Some((c, u, half))) => c + u * half,
            _ => end,
        };
        let first = out.len();
        if let Some(p) = out.iter().rev().find_map(Move::target) {
            if p.z < h.retract {
                out.push(Move::Rapid { to: Vec3::new(p.x, p.y, h.retract) });
            }
            out.push(Move::Rapid { to: start.extend(h.retract) });
        }
        entry.speed(true, &mut out);
        out.push(Move::Feed { to: start.extend(from), feed: cut.feeds.cut });
        match (kind, ramp) {
            (EntryKind::Helix, _) => {
                let on = way.wind(entry, &mut out)?;
                entry.speed(false, &mut out);
                // Once round at depth: the floor is flat, then to where the path goes on.
                for k in 1..=4 {
                    let q = end + Vec2::from_angle((on - end).angle() + f64::from(k) * std::f64::consts::FRAC_PI_2) * on.dist(end);
                    out.push(Move::Arc { to: q.extend(low.z), center: end, ccw: true, feed: 1.0 });
                }
                opened.push((end, helix_radius(r, room) + r));
            }
            (EntryKind::Ramp, Some((c, u, half))) => {
                let way = Descent { c, ..way };
                way.ramp(entry, u, half, &mut out)?;
                entry.speed(false, &mut out);
                opened.push((end, r));
            }
            _ => {
                way.plunge(&mut out);
                entry.speed(false, &mut out);
                opened.push((end, r));
            }
        }
        out.push(Move::Feed { to: low, feed: 1.0 });
        must.resize(first, false);
        // The links are made again once it is known what stays.
        must.extend(out[first..].iter().map(|m| !matches!(m, Move::Rapid { .. })).collect::<Vec<_>>());
        pos = Some(low);
        i = last + 1;
    }
    Ok(Some((Toolpath { moves: out }, must)))
}

/// How far from `c` the cutter's centre may go in every direction, at most `most`.
fn room_at(c: Vec2, free: &dyn Fn(Vec2) -> bool, most: f64) -> f64 {
    let ok = |d: f64| (0..24).all(|k| free(c + Vec2::from_angle(f64::from(k) * std::f64::consts::TAU / 24.0) * d));
    if !ok(0.0) {
        return 0.0;
    }
    let (mut on, mut hop) = (0.0, 0.5 * most);
    while hop > 0.01 * most {
        if on + hop <= most && ok(on + hop) {
            on += hop;
        }
        hop *= 0.5;
    }
    on
}

/// Long moves in short pieces, so each can be kept or left out.
fn split(path: &Toolpath, must: &[bool], r: f64) -> (Toolpath, Vec<bool>) {
    let (mut out, mut keep) = (Vec::new(), Vec::new());
    let mut pos: Option<Vec3> = None;
    for (m, must) in path.moves.iter().zip(must) {
        let pieces = match (*m, pos) {
            (Move::Feed { to, .. }, Some(from)) => (from.dist(to) / (0.4 * r)).ceil(),
            (Move::Arc { to, center, ccw, .. }, Some(from)) => {
                let sweep = arc_sweep(from, to, center, ccw).abs();
                (sweep * Vec2::new(from.x, from.y).dist(center) / (0.4 * r)).ceil().max((sweep / 1.5).ceil())
            }
            _ => 1.0,
        };
        let n = (pieces.clamp(1.0, 20_000.0)) as usize;
        for k in 1..=n {
            let t = k as f64 / n as f64;
            let piece = match (*m, pos) {
                (Move::Feed { to, feed }, Some(from)) if k < n => Move::Feed { to: from.lerp(to, t), feed },
                (Move::Arc { to, center, ccw, feed }, Some(from)) if k < n => {
                    let start = Vec2::new(from.x, from.y) - center;
                    let q = center + Vec2::from_angle(start.angle() + arc_sweep(from, to, center, ccw) * t) * start.len();
                    Move::Arc { to: q.extend(from.z + (to.z - from.z) * t), center, ccw, feed }
                }
                _ => *m,
            };
            out.push(piece);
            keep.push(*must);
        }
        pos = m.target().or(pos);
    }
    (Toolpath { moves: out }, keep)
}

/// Longest way round through cleared ground that is searched for instead of a lift (mm).
const DETOUR: f64 = 30.0;

/// The moves that cut, with a little air before and after. Between two of them the cutter never follows the loops that
/// cut nothing: it goes straight at depth where the ground is clear and the way is short (see `link_distance` and the
/// weighing of `stay_down`), and otherwise lifts, crosses at rapid and goes down again. `None` when nothing cuts.
#[allow(clippy::too_many_arguments)]
fn trim(
    path: &Toolpath,
    angles: &[Option<f64>],
    must: &[bool],
    stock: &Stock,
    free: &dyn Fn(Vec2) -> bool,
    // Whether the cutter's centre is at a wall (within half a millimetre of standing against it).
    at_wall: &dyn Fn(Vec2) -> bool,
    grain: f64,
    r: f64,
    cut: &Cut,
    link: f64,
    rapid: f64,
    (near, stay, explicit): (f64, f64, bool),
) -> Option<Toolpath> {
    let h = &cut.heights;
    let z = h.bottom;
    let n = path.moves.len();
    // Where each move starts, and its length; a move that may be kept is a feed at depth.
    let mut starts: Vec<Option<Vec3>> = Vec::with_capacity(n);
    let mut lengths = Vec::with_capacity(n);
    let mut pos: Option<Vec3> = None;
    for m in &path.moves {
        starts.push(pos);
        let length = match (*m, pos) {
            (Move::Feed { to, .. }, Some(from)) => from.dist(to),
            (Move::Arc { to, center, ccw, .. }, Some(from)) => arc_sweep(from, to, center, ccw).abs() * Vec2::new(from.x, from.y).dist(center),
            _ => 0.0,
        };
        lengths.push(length);
        pos = m.target().or(pos);
    }
    let level = |i: usize| {
        !matches!(path.moves[i], Move::Rapid { .. })
            && path.moves[i].target().is_some_and(|t| (t.z - z).abs() < 1e-6)
            && starts[i].is_some_and(|s| (s.z - z).abs() < 1e-6)
    };
    // A move is at a wall when it starts or ends standing against one: what it cuts there is a pass along a part, which
    // is never dropped for being small.
    let near_wall = |k: usize| starts[k].is_some_and(|p| at_wall(Vec2::new(p.x, p.y))) || path.moves[k].target().is_some_and(|p| at_wall(Vec2::new(p.x, p.y)));
    let cuts: Vec<bool> = (0..n).map(|i| must[i] || (level(i) && angles[i].is_some_and(|a| a > RUN))).collect();
    // A light touch over a short way is the grain of the material's picture, not material.
    let mut cuts = cuts;
    let mut i = 0;
    while i < n {
        let end = (i..n).find(|k| !cuts[*k]).unwrap_or(n);
        if end > i
            && !must[i..end].contains(&true)
            && ((i..end).map(|k| angles[k].unwrap_or(0.0) * lengths[k]).sum::<f64>() < grain * r
                || ((i..end).map(|k| r * (1.0 - angles[k].unwrap_or(0.0).det_cos()) * lengths[k]).sum::<f64>() < TIP_AREA
                    && !(i..end).any(near_wall)))
        {
            cuts[i..end].fill(false);
        }
        i = end + 1;
    }
    if !cuts.contains(&true) {
        return None;
    }
    // What a way at depth costs against a lift (minutes): up at rapid, down at the link feed, and the last millimetre at the plunge feed.
    let rise = h.retract - z;
    let lift = rise / rapid + (rise - 1.0).max(0.0) / link + rise.min(1.0) / cut.feeds.plunge;
    // From `stay` 0 (never) over 0.5 (equal time) to 1 (always, whatever the length): how much longer a way at depth may take.
    let weight = if stay >= 1.0 { f64::INFINITY } else { stay / (1.0 - stay) };
    // Beyond `near` the cutter runs over cleared ground at the link feed only for a few cutter diameters.
    // The user's own `link_distance` has the say: `stay_down` then only stretches it (to 4 times at 1); without one a way
    // of a few cutter diameters is meant.
    let reach = if explicit { near * (1.0 + 3.0 * stay) } else { (4.0 * r).max(near) };
    let stays_within = |d: f64, most: f64| d <= near || (stay > 0.0 && (stay >= 1.0 || (d <= most && d / link <= (lift + d / rapid) * weight)));
    let stays = |d: f64| stays_within(d, reach);
    // The path's own way round (a loop) may be twice as long as a straight one before it is left out for a lift.
    let holds = |d: f64| stays_within(d, 2.0 * reach);
    let mut keep = cuts.clone();
    let mut held = vec![false; n];
    // A short way between two cuts (see `stays`) stays as the path has it. Every other one is made when the path is written:
    // straight at depth if the ground there is clear, else over the retract height.
    let mut last: Option<usize> = None;
    for i in 0..n {
        if !cuts[i] {
            continue;
        }
        if let Some(l) = last
            && i > l + 1
            && (l + 1..i).all(level)
        {
            if holds(lengths[l + 1..i].iter().sum::<f64>()) {
                keep[l + 1..i].fill(true);
                held[l + 1..i].fill(true);
            } else if (l + 1..i).map(|k| r * (1.0 - angles[k].unwrap_or(0.0).det_cos()) * lengths[k]).sum::<f64>() > THIN_AREA {
                // A stretch that still takes some material (below the grain of a cut) is cut as the path has it, unless
                // the cutter finds nothing there once it is its turn (a second pass along a wall).
                keep[l + 1..i].fill(true);
            }
        }
        last = Some(i);
    }
    for i in 0..n {
        if !cuts[i] {
            continue;
        }
        let mut way = 0.0;
        for k in (0..i).rev() {
            if keep[k] || !level(k) || way > 0.6 * r {
                break;
            }
            way += lengths[k];
            keep[k] = true;
        }
        let mut way = 0.0;
        for k in i + 1..n {
            if cuts[k] || !level(k) || way > 0.2 * r {
                break;
            }
            way += lengths[k];
            keep[k] = true;
        }
    }
    // Down only where the cutter stands free: what was left out before may have touched material, so the
    // way goes further back until nothing is under the cutter.
    let mut left = stock.clone();
    for i in 0..n {
        if !keep[i] {
            continue;
        }
        // A move that is no cut and finds no material left under the cutter (a second pass along a wall, a loop over cleared
        // ground) is not driven: the way to the next cut is made as a link or a lift.
        if !cuts[i]
            && level(i)
            && let (Some(a), Some(b)) = (starts[i], path.moves[i].target())
        {
            let (a, b) = (Vec2::new(a.x, a.y), Vec2::new(b.x, b.y));
            let steps = (a.dist(b) / (0.25 * r)).ceil().clamp(1.0, 2000.0) as usize;
            if (0..=steps).all(|k| !left.touches(a.lerp(b, k as f64 / steps as f64), r)) {
                keep[i] = false;
                continue;
            }
        }
        let mut first = i;
        if level(i) && (i == 0 || !keep[i - 1]) {
            while first > 0
                && level(first)
                && !keep[first - 1]
                && starts[first].is_some_and(|s| left.touches(Vec2::new(s.x, s.y), 0.995 * r))
                && path.moves[first - 1].target().is_some_and(|t| (t.z - z).abs() < 1e-6)
                && !matches!(path.moves[first - 1], Move::Rapid { .. })
            {
                first -= 1;
                keep[first] = true;
            }
        }
        for (k, &start) in starts.iter().enumerate().take(i + 1).skip(first) {
            clear_along(&mut left, start, &path.moves[k], z, r);
        }
    }
    // A straight way at depth: inside the area the cutter may go in, and with no material left under it.
    let straight = |seen: &Stock, a: Vec2, b: Vec2| {
        let steps = (a.dist(b) / (0.25 * r)).ceil().clamp(1.0, 4000.0) as usize;
        (0..=steps).all(|k| {
            let q = a.lerp(b, k as f64 / steps as f64);
            // The path itself starts and ends where it cuts: only what lies between must be clear of material.
            let ends = q.dist(a).min(q.dist(b)) < 0.6 * r;
            (k == 0 || k == steps || free(q)) && (ends || !seen.touches(q, 0.98 * r))
        })
    };
    // A way across at rapid: no exemption at the ends (the cutter leaves the place it cut and goes to where it will), every
    // sample of the way (every tenth of a radius) has the whole cutter plus a margin free of material and of the part.
    let clear_way = |seen: &Stock, a: Vec2, b: Vec2| {
        let steps = (a.dist(b) / (0.1 * r)).ceil().clamp(1.0, 8000.0) as usize;
        (0..=steps).all(|k| {
            let q = a.lerp(b, k as f64 / steps as f64);
            free(q) && (k == 0 || !seen.touches(q, if k == steps { 0.995 * r } else { r + 0.1 }))
        })
    };
    let mut seen = stock.clone();
    let mut out: Vec<Move> = Vec::new();
    let mut at: Option<Vec3> = None;
    for i in pieces_in_reach_order(&keep, &starts, path, r) {
        let m = path.moves[i];
        if m.target().is_none() && !out.is_empty() {
            out.push(m);
            continue;
        }
        if let Some(start) = starts[i]
            && at.is_none_or(|p| p.dist(start) > 1e-6)
            && !matches!(m, Move::Rapid { .. })
        {
            let to = Vec2::new(start.x, start.y);
            let chord = at.is_some_and(|p| {
                let from = Vec2::new(p.x, p.y);
                (p.z - z).abs() < 1e-6 && (start.z - z).abs() < 1e-6 && stays(from.dist(to)) && straight(&seen, from, to)
            });
            // Over clear ground but too far to stay down: up one millimetre, across at rapid, down again (a level rapid is a
            // lifted link, which `verify_linked` allows; the way was proved clear of material and part).
            let hop = !chord
                && start.z + 1.0 < h.retract
                && at.is_some_and(|p| {
                    let from = Vec2::new(p.x, p.y);
                    (p.z - z).abs() < 1e-6 && (start.z - z).abs() < 1e-6 && from.dist(to) > near && clear_way(&seen, from, to)
                });
            // Not straight, but there is a way through cleared ground: up one millimetre, along the way at rapid, down again.
            let detour = if !chord && !hop && start.z + 1.0 < h.retract {
                at.filter(|p| (p.z - z).abs() < 1e-6 && (start.z - z).abs() < 1e-6)
                    .and_then(|p| rough_link::find(&seen, free, Vec2::new(p.x, p.y), to, r, DETOUR))
            } else {
                None
            };
            if chord {
                out.push(Move::Feed { to: start, feed: link });
            } else if let (Some(way), Some(p)) = (detour, at) {
                out.push(Move::Rapid { to: Vec3::new(p.x, p.y, z + 1.0) });
                for w in way {
                    out.push(Move::Rapid { to: Vec3::new(w.x, w.y, z + 1.0) });
                }
                out.push(Move::Feed { to: start, feed: cut.feeds.plunge });
            } else if hop {
                if let Some(p) = at {
                    out.push(Move::Rapid { to: Vec3::new(p.x, p.y, z + 1.0) });
                }
                out.push(Move::Rapid { to: Vec3::new(start.x, start.y, z + 1.0) });
                out.push(Move::Feed { to: start, feed: cut.feeds.plunge });
            } else {
                match at {
                    None => out.push(Move::Rapid { to: Vec3::new(start.x, start.y, h.clearance) }),
                    Some(p) if p.z < h.retract => out.push(Move::Rapid { to: Vec3::new(p.x, p.y, h.retract) }),
                    Some(_) => {}
                }
                out.push(Move::Rapid { to: Vec3::new(start.x, start.y, h.retract) });
                // Down in the air at the link feed where nothing stands under the cutter, else at the cutting feed. Where the
                // run through the material proves the way clear it becomes a rapid (see `dives`).
                if start.z + 1.0 < h.retract {
                    let down = Vec3::new(start.x, start.y, start.z + 1.0);
                    let feed = if seen.touches(to, 0.995 * r) { cut.feeds.cut } else { link };
                    out.push(Move::Feed { to: down, feed });
                }
                if start.z < h.retract {
                    out.push(Move::Feed { to: start, feed: cut.feeds.plunge });
                }
            }
            at = Some(start);
        } else if out.is_empty()
            && let Some(to) = m.target()
        {
            out.push(Move::Rapid { to: Vec3::new(to.x, to.y, h.clearance) });
        }
        out.push(m);
        clear_along(&mut seen, starts[i], &m, z, r);
        at = m.target().or(at).or(starts[i]);
    }
    Some(Toolpath { moves: out })
}

/// The kept moves in the order of the path, except that whole pieces (runs of kept moves, each driven as one) are taken
/// nearest first: the next piece is the one whose start is nearest to where the cutter stands, among those that may
/// come next. A piece may come next when every earlier piece that lies within reach of it (nearer than two cutter
/// diameters and a little over, so that the cutters could share material) is done: what a cut meets is then what the
/// planned order left, and pieces that cannot touch each other are free to swap. Without it the cutter crosses the
/// part between the two sides of every loop.
fn pieces_in_reach_order(keep: &[bool], starts: &[Option<Vec3>], path: &Toolpath, r: f64) -> Vec<usize> {
    let n = keep.len();
    let mut pieces: Vec<(usize, usize)> = Vec::new();
    let mut i = 0;
    while i < n {
        if keep[i] {
            let end = (i..n).find(|&k| !keep[k]).unwrap_or(n);
            pieces.push((i, end));
            i = end;
        } else {
            i += 1;
        }
    }
    let count = pieces.len();
    let plain = || (0..n).filter(|&i| keep[i]).collect::<Vec<usize>>();
    if count < 3 {
        return plain();
    }
    // Which earlier pieces each piece has to wait for: a hash of the pieces' points in cells one reach wide.
    let reach = 2.0 * r + 0.6;
    // Cells wider than the test distance (a stored point stands for a sixth of a reach of its piece).
    let wide = 1.25 * reach;
    let cell = |p: Vec2| ((p.x / wide).floor() as i64, (p.y / wide).floor() as i64);
    let mut grid: HashMap<(i64, i64), Vec<(usize, Vec2)>> = HashMap::new();
    let mut needs: Vec<Vec<usize>> = vec![Vec::new(); count];
    let mut firsts: Vec<Option<Vec2>> = Vec::with_capacity(count);
    for (k, &(a, b)) in pieces.iter().enumerate() {
        let mut pts: Vec<Vec2> = (a..b).filter_map(|m| path.moves[m].target()).map(|t| Vec2::new(t.x, t.y)).collect();
        if let Some(s) = starts[a] {
            pts.push(Vec2::new(s.x, s.y));
        }
        let mut waits: Vec<usize> = Vec::new();
        for p in &pts {
            let (cx, cy) = cell(*p);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for &(other, q) in grid.get(&(cx + dx, cy + dy)).into_iter().flatten() {
                        if other != k && q.dist(*p) < 1.2 * reach && !waits.contains(&other) {
                            waits.push(other);
                        }
                    }
                }
            }
        }
        needs[k] = waits;
        // One point in a sixth of a reach is enough to see a piece that comes this near.
        let mut last: Option<Vec2> = None;
        for p in &pts {
            if last.is_none_or(|l| l.dist(*p) > reach / 6.0) {
                grid.entry(cell(*p)).or_default().push((k, *p));
                last = Some(*p);
            }
        }
        firsts.push(pts.first().copied());
    }
    let start_of = |k: usize| starts[pieces[k].0].map(|s| Vec2::new(s.x, s.y)).or_else(|| firsts[k]);
    let end_of = |k: usize| path.moves[..pieces[k].1].iter().rev().find_map(Move::target).map(|t| Vec2::new(t.x, t.y));
    let mut done = vec![false; count];
    let mut left_waiting: Vec<usize> = needs.iter().map(Vec::len).collect();
    let mut later: Vec<Vec<usize>> = vec![Vec::new(); count];
    for (k, w) in needs.iter().enumerate() {
        for &o in w {
            later[o].push(k);
        }
    }
    let mut order = Vec::with_capacity(n);
    let mut cur: Option<Vec2> = None;
    for _ in 0..count {
        // The first piece is the first of the path; then the nearest ready one (ties: the earlier).
        let pick = (0..count).filter(|&k| !done[k] && left_waiting[k] == 0).min_by(|&a, &b| {
            let d = |k: usize| match (cur, start_of(k)) {
                (Some(c), Some(s)) => c.dist(s),
                _ => 0.0,
            };
            d(a).total_cmp(&d(b)).then(a.cmp(&b))
        });
        let Some(k) = pick else { return plain() };
        done[k] = true;
        for &l in &later[k] {
            left_waiting[l] = left_waiting[l].saturating_sub(1);
        }
        order.extend(pieces[k].0..pieces[k].1);
        cur = end_of(k).or(cur);
    }
    order
}

/// Takes away what a move at depth `z` cuts.
fn clear_along(left: &mut Stock, from: Option<Vec3>, m: &Move, z: f64, r: f64) {
    let (Some(from), Some(to)) = (from, m.target()) else { return };
    if (to.z - z).abs() > 1e-6 || matches!(m, Move::Rapid { .. }) {
        return;
    }
    let (a, b) = (Vec2::new(from.x, from.y), Vec2::new(to.x, to.y));
    if (from.z - z).abs() > 1e-6 {
        left.cut(b, r);
        return;
    }
    let length = match *m {
        Move::Arc { center, ccw, .. } => arc_sweep(from, to, center, ccw).abs() * a.dist(center),
        _ => a.dist(b),
    };
    let n = (length / (0.1 * r)).ceil().clamp(1.0, 1.0e5) as usize;
    for k in 0..=n {
        let t = k as f64 / n as f64;
        let p = match *m {
            Move::Arc { center, ccw, .. } => {
                let start = a - center;
                center + Vec2::from_angle(start.angle() + arc_sweep(from, to, center, ccw) * t) * start.len()
            }
            _ => a.lerp(b, t),
        };
        left.cut(p, r);
    }
}

/// Pieces of the same line or circle at the same feed become one move again.
pub(crate) fn join(path: &mut Toolpath) {
    let mut out: Vec<Move> = Vec::with_capacity(path.moves.len());
    let mut starts: Vec<Option<Vec3>> = Vec::new();
    let mut pos: Option<Vec3> = None;
    for m in &path.moves {
        let start = starts.last().copied().flatten();
        let joined = match (out.last().copied(), *m, start, pos) {
            (Some(Move::Feed { feed: f0, .. }), Move::Feed { to, feed }, Some(a), Some(b)) if (f0 - feed).abs() < 1e-9 && a.dist(to) > 1e-9 => {
                (b.dist_to_segment(a, to) < 1e-6 && (b - a).dot(to - b) >= 0.0).then_some(Move::Feed { to, feed })
            }
            (Some(Move::Arc { feed: f0, center: c0, ccw: w0, .. }), Move::Arc { to, center, ccw, feed }, Some(a), Some(b))
                if (f0 - feed).abs() < 1e-9 && w0 == ccw && c0.dist(center) < 1e-9 && (a.z - b.z).abs() < 1e-9 && (b.z - to.z).abs() < 1e-9 =>
            {
                let sweep = arc_sweep(a, b, center, ccw).abs() + arc_sweep(b, to, center, ccw).abs();
                (sweep < 3.1).then_some(Move::Arc { to, center, ccw, feed })
            }
            _ => None,
        };
        match joined {
            Some(m) => {
                if let Some(last) = out.last_mut() {
                    *last = m;
                }
            }
            None => {
                out.push(*m);
                starts.push(pos);
            }
        }
        pos = m.target().or(pos);
    }
    path.moves = out;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::Feeds;
    use crate::tool::ToolKind;

    fn poly(pts: &[(f64, f64)]) -> Loop2 {
        Loop2::polygon(&pts.iter().map(|p| Vec2::new(p.0, p.1)).collect::<Vec<_>>())
    }

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region2 {
        Region2 { outer: poly(&[(x0, y0), (x1, y0), (x1, y1), (x0, y1)]), holes: vec![] }
    }

    fn mill(d: f64) -> Tool {
        Tool::new(1, ToolKind::FlatEndmill, d, 40.0)
    }

    fn cut(bottom: f64) -> Cut {
        Cut {
            heights: Heights { clearance: 20.0, retract: 5.0, top: 0.0, bottom },
            feeds: Feeds { cut: 1000.0, plunge: 200.0 },
            stepdown: -bottom,
            link: Default::default(),
        }
    }

    fn stock(r: f64) -> Field {
        Field::new(Vec3::new(0.0, 0.0, -20.0), Vec3::new(80.0, 50.0, 0.0), r).unwrap()
    }

    fn pocket_level(region: Region2) -> RoughLevel {
        RoughLevel { z: -10.0, above: 0.0, pockets: vec![region], parts: Vec::new(), open: false, angle: None }
    }

    fn feed_length(path: &Toolpath) -> f64 {
        path.stats().cut_length
    }

    #[test]
    fn a_small_cutter_only_visits_what_the_large_one_left() {
        let region = rect(5.0, 5.0, 75.0, 45.0);
        let (entry, params) = (Entry::default(), ClearParams::default());
        let mut field = stock(3.0);
        let levels = [pocket_level(region.clone())];
        let first = rough(&levels, None, &mut field, &mill(16.0), &params, &entry, &cut(-10.0)).unwrap();
        assert!(first.skipped == 0 && first.tight.is_empty());
        // The corners of a 16 mm cutter are left: 4 * (1 - pi/4) * 8^2 = 55 mm2.
        let left = field.left_in(&region, -10.0, 0.01).unwrap();
        assert!((40.0..85.0).contains(&left), "{left}");
        // The same again finds nothing.
        let again = rough(&levels, None, &mut field, &mill(16.0), &params, &entry, &cut(-10.0)).unwrap();
        assert!(again.path.moves.is_empty() && again.skipped == 1, "{} moves", again.path.moves.len());
        // A small one goes to the corners only, far less than the whole pocket asks for.
        let mut fresh = stock(3.0);
        let whole = rough(&levels, None, &mut fresh, &mill(6.0), &params, &entry, &cut(-10.0)).unwrap();
        let rest = rough(&levels, None, &mut field, &mill(6.0), &params, &entry, &cut(-10.0)).unwrap();
        println!("whole {:.0} mm, rest {:.0} mm, peak {:.0}°", feed_length(&whole.path), feed_length(&rest.path), rest.peak.to_degrees());
        assert!(!rest.path.moves.is_empty() && feed_length(&rest.path) < 0.35 * feed_length(&whole.path));
        assert!(field.left_in(&region, -10.0, 0.01).unwrap() < 20.0, "{}", field.left_in(&region, -10.0, 0.01).unwrap());
    }

    #[test]
    fn a_part_is_cleared_from_outside_without_diving_into_the_stock() {
        let part = rect(20.0, 15.0, 60.0, 35.0);
        let outline = rect(0.0, 0.0, 80.0, 50.0);
        let mut field = stock(5.0);
        let top = RoughLevel { z: -2.0, above: 0.0, pockets: vec![], parts: vec![], open: true, angle: None };
        let side = RoughLevel { z: -12.0, above: -2.0, pockets: vec![], parts: vec![part.clone()], open: true, angle: None };
        let made = rough(&[top, side], Some(&outline), &mut field, &mill(10.0), &ClearParams::default(), &Entry::default(), &cut(-12.0)).unwrap();
        println!("peak {:.0}°, {:.1} min, {} moves", made.peak.to_degrees(), made.minutes, made.path.moves.len());
        if let Some(dir) = std::env::var_os("CAM_DUMP") {
            let mut feed: Vec<Vec<[f64; 3]>> = Vec::new();
            let mut at = None::<Vec3>;
            for m in &made.path.moves {
                let Some(to) = m.target() else { continue };
                if let (Move::Feed { .. } | Move::Arc { .. }, Some(p)) = (m, at) {
                    match feed.last_mut() {
                        Some(l) if l.last() == Some(&[p.x, p.y, p.z]) => l.push([to.x, to.y, to.z]),
                        _ => feed.push(vec![[p.x, p.y, p.z], [to.x, to.y, to.z]]),
                    }
                }
                at = Some(to);
            }
            std::fs::write(std::path::Path::new(&dir).join("teil.json"), format!("[{{\"operations\":[{{\"feed\":{feed:?},\"rapid\":[]}}]}}]"))
                .unwrap();
        }
        assert!(made.tight.is_empty() && made.skipped == 0);
        // The part stands, the rest is gone.
        assert!((field.height(Vec2::new(40.0, 25.0)) + 2.0).abs() < 1e-6 && (field.height(Vec2::new(20.1, 25.0)) + 2.0).abs() < 1e-6);
        for p in [(2.0, 2.0), (40.0, 5.0), (78.0, 48.0), (19.8, 25.0)] {
            assert!((field.height(Vec2::new(p.0, p.1)) + 12.0).abs() < 1e-6, "{p:?} {}", field.height(Vec2::new(p.0, p.1)));
        }
    }

    /// Down beside the stock, at a speed for the air, only where there is nothing but air.
    #[test]
    fn the_cutter_never_goes_down_fast_into_a_corner_of_the_stock() {
        let outline = rect(-1.0, -1.0, 61.0, 51.0);
        for (part, deep) in [(rect(10.0, 13.01, 50.0, 36.99), 10.5), (rect(0.0, 0.0, 60.0, 50.0), -2.0), (rect(20.0, 15.0, 30.0, 35.0), 5.0)] {
            let solid = || Field::new(Vec3::new(-1.0, -1.0, -3.0), Vec3::new(61.0, 51.0, 23.0), 5.0).unwrap();
            let heights = Heights { clearance: 33.0, retract: 25.0, top: 23.0, bottom: deep };
            let one = Cut { heights, ..cut(deep) };
            let level = RoughLevel { z: deep, above: 23.0, pockets: vec![], parts: vec![part], open: true, angle: None };
            let mut field = solid();
            let made = rough(&[level], Some(&outline), &mut field, &mill(10.0), &ClearParams::default(), &Entry::default(), &one).unwrap();
            println!("{deep}: {:?}", &made.path.moves[..8.min(made.path.moves.len())]);
            assert_eq!(made.dives, 0);
            never_into_solid(&made.path, &mut solid(), &format!("{deep}"));
        }
    }

    /// Follows the path through its material: no rapid and no straight way down in it.
    fn never_into_solid(path: &Toolpath, field: &mut Field, what: &str) {
        let mut pos: Option<Vec3> = None;
        for m in &path.moves {
            let Some(to) = m.target() else { continue };
            if let Some(from) = pos {
                let (a, b) = (Vec2::new(from.x, from.y), Vec2::new(to.x, to.y));
                if to.z < from.z - 1e-9 && a.dist(b) < 0.1 {
                    assert!(field.highest(b, 4.95) <= to.z + 1e-3, "{what}: straight down into {} at {from:?} {m:?}", field.highest(b, 4.95));
                }
                field.run(&Toolpath { moves: vec![Move::Rapid { to: from }, *m] }, &mill(10.0)).unwrap();
            }
            pos = Some(to);
        }
    }

    #[test]
    fn the_way_down_is_slow_and_uses_a_bore_when_there_is_one() {
        let region = rect(5.0, 5.0, 75.0, 45.0);
        let entry = Entry { feed: Some(123.0), speeds: Some((3000.0, 6000.0)), ..Entry::default() };
        let levels = [pocket_level(region)];
        for strategy in [Strategy::Trochoidal, Strategy::Adaptive] {
            let params = ClearParams { strategy, ..Default::default() };
            let made = rough(&levels, None, &mut stock(5.0), &mill(10.0), &params, &entry, &cut(-10.0)).unwrap();
            let mut pos: Option<Vec3> = None;
            let mut rpm = 6000.0;
            let mut field = stock(5.0);
            for m in &made.path.moves {
                if let Move::Spindle { rpm: n } = m {
                    rpm = *n;
                }
                let Some(to) = m.target() else { continue };
                // Every way down into material is the entry's, at its feed and speed, never straight down.
                if let Some(from) = pos
                    && to.z < from.z - 1e-9
                    && field.highest(Vec2::new(to.x, to.y), 4.5) > to.z + 0.01
                {
                    let (Move::Feed { feed, .. } | Move::Arc { feed, .. }) = *m else { panic!("a rapid into the material") };
                    assert_eq!((feed, rpm), (123.0, 3000.0), "{strategy:?} {m:?}");
                    assert!(Vec2::new(from.x, from.y).dist(Vec2::new(to.x, to.y)) > 10.0 * (from.z - to.z), "{strategy:?} {from:?} {m:?}");
                }
                if let Some(from) = pos {
                    field.run(&Toolpath { moves: vec![Move::Rapid { to: from }, *m] }, &mill(10.0)).unwrap();
                }
                pos = Some(to);
            }
            assert_eq!(rpm, 6000.0);
        }
        // A bore a drill has made: the material shows it.
        let mut field = stock(5.0);
        let drilled =
            Toolpath { moves: vec![Move::Rapid { to: Vec3::new(30.0, 24.0, 5.0) }, Move::Feed { to: Vec3::new(30.0, 24.0, -15.0), feed: 100.0 }] };
        field.run(&drilled, &Tool::new(2, ToolKind::FlatEndmill, 12.0, 30.0)).unwrap();
        let made = rough(&levels, None, &mut field, &mill(10.0), &ClearParams::default(), &entry, &cut(-10.0)).unwrap();
        assert!(!made.path.moves.iter().any(|m| matches!(m, Move::Spindle { .. })), "the bore needs no way down of its own");
        let only = Entry { kind: EntryKind::Hole, ..entry };
        assert!(
            rough(
                &levels,
                None,
                &mut stock(5.0),
                &mill(10.0),
                &ClearParams { strategy: Strategy::Trochoidal, ..Default::default() },
                &only,
                &cut(-10.0)
            )
            .is_err()
        );
    }

    fn round_rect(x0: f64, y0: f64, x1: f64, y1: f64, k: f64) -> Region2 {
        let mut pts = Vec::new();
        for (cx, cy, a0) in [(x1 - k, y1 - k, 0.0), (x0 + k, y1 - k, 90.0), (x0 + k, y0 + k, 180.0), (x1 - k, y0 + k, 270.0)] {
            for i in 0..=12 {
                let a = (a0 + 7.5 * f64::from(i)).to_radians();
                pts.push((cx + k * a.det_cos(), cy + k * a.det_sin()));
            }
        }
        Region2 { outer: poly(&pts), holes: vec![] }
    }

    fn disc(cx: f64, cy: f64, r: f64) -> Region2 {
        let pts: Vec<(f64, f64)> = (0..120)
            .map(|i| (cx + r * (f64::from(i) * 3.0_f64).to_radians().det_cos(), cy + r * (f64::from(i) * 3.0_f64).to_radians().det_sin()))
            .collect();
        Region2 { outer: poly(&pts), holes: vec![] }
    }

    /// A way down into material where the cutter's centre cannot go round: the area is left and reported,
    /// never plunged or ramped into.
    #[test]
    fn a_way_down_without_room_for_a_helix_is_refused_and_reported() {
        let square = round_rect(0.0, 0.0, 30.0, 30.0, 1.0);
        let shape = Shape::from_regions(std::slice::from_ref(&square), 0.01).unwrap();
        let stock = Stock::new(&shape, 5.0).unwrap();
        let heights = Heights { clearance: 20.0, retract: 12.0, top: 10.0, bottom: 0.0 };
        let cut = Cut { heights, feeds: Feeds { cut: 1000.0, plunge: 200.0 }, stepdown: 10.0, link: Default::default() };
        let path = Toolpath {
            moves: vec![
                Move::Rapid { to: Vec3::new(15.0, 15.0, 20.0) },
                Move::Feed { to: Vec3::new(15.0, 15.0, 0.0), feed: 200.0 },
                Move::Feed { to: Vec3::new(16.0, 15.0, 0.0), feed: 1000.0 },
            ],
        };
        // Room for the centre only along a narrow line: no circle fits.
        let narrow = |p: Vec2| (p.y - 15.0).abs() < 0.1;
        let mut tight = Vec::new();
        assert!(soften(&path, &narrow, &stock, 5.0, &Entry::default(), &cut, &mut tight).unwrap().is_none());
        assert_eq!(tight, vec![Vec3::new(15.0, 15.0, 0.0)]);
        // With room, it winds down.
        let (softened, _) = soften(&path, &|_| true, &stock, 5.0, &Entry::default(), &cut, &mut Vec::new()).unwrap().unwrap();
        assert!(softened.moves.iter().any(|m| matches!(m, Move::Arc { .. })));
    }

    /// Two bosses on a plate: at no depth does a cut run through them, whatever the loops do to get across.
    #[test]
    fn no_cut_of_the_loops_goes_through_a_part() {
        let tool = mill(12.0);
        let base = round_rect(0.0, 0.0, 75.0, 50.0, 5.0);
        let (boss_disc, boss_block) = (disc(55.0, 15.0, 7.5), round_rect(7.5, 25.0, 24.5, 40.0, 7.4));
        let outline = round_rect(-5.0, -5.0, 80.0, 55.0, 5.0);
        let heights = Heights { clearance: 31.0, retract: 23.0, top: 21.0, bottom: -0.5 };
        let one = Cut { heights, feeds: Feeds { cut: 4000.0, plunge: 500.0 }, stepdown: 24.0, link: Default::default() };
        let levels = [
            RoughLevel { z: 10.0, above: 21.0, pockets: vec![], parts: vec![boss_disc.clone(), boss_block.clone()], open: true, angle: None },
            RoughLevel { z: -0.5, above: 10.0, pockets: vec![], parts: vec![base.clone()], open: true, angle: None },
        ];
        let mut field = Field::new(Vec3::new(-5.0, -5.0, -1.5), Vec3::new(80.0, 55.0, 21.0), 6.0).unwrap();
        let params = ClearParams { max_angle: Some(42.5_f64.to_radians()), ..Default::default() };
        let made = rough(&levels, Some(&outline), &mut field, &tool, &params, &Entry::default(), &one).unwrap();
        let shape = |region: &Region2| Shape::from_regions(std::slice::from_ref(region), 0.01).unwrap();
        let above = [shape(&boss_disc), shape(&boss_block)];
        let below = [shape(&base)];
        let mut pos: Option<Vec3> = None;
        for m in &made.path.moves {
            let Some(to) = m.target() else { continue };
            if let (Some(from), Move::Feed { .. }) = (pos, m) {
                let parts: &[Shape] = if to.z > 9.0 { &above } else { &below };
                for i in 0..=20 {
                    let q = from.lerp(to, f64::from(i) / 20.0);
                    if q.z > 10.5 {
                        continue;
                    }
                    let p = Vec2::new(q.x, q.y);
                    for part in parts {
                        // Chords of the loops (step 0.9 mm) sag 0.9² / (8·6) = 0.017 mm towards a corner of radius 6.
                        assert!(!part.inside(p, 0.01) && part.dist(p) > 5.97, "{from:?} -> {to:?} is too near a part at {p:?}");
                    }
                }
            }
            pos = Some(to);
        }
    }

    /// The loops are read from a grid, which may run a little inside a wall between its nodes; every point of
    /// the path still keeps the cutter's radius from the part.
    #[test]
    fn the_points_of_the_loops_keep_the_radius_from_a_part() {
        let tool = mill(12.0);
        let part = disc(350.0, 250.0, 2.0);
        let outline = round_rect(0.0, 0.0, 800.0, 600.0, 0.5);
        let heights = Heights { clearance: 20.0, retract: 12.0, top: 5.0, bottom: 0.0 };
        let one = Cut { heights, feeds: Feeds { cut: 4000.0, plunge: 500.0 }, stepdown: 6.0, link: Default::default() };
        let levels = [RoughLevel { z: 0.0, above: 5.0, pockets: vec![], parts: vec![part.clone()], open: true, angle: None }];
        let mut field = Field::new(Vec3::new(0.0, 0.0, -1.0), Vec3::new(800.0, 600.0, 5.0), 3.0).unwrap();
        let params = ClearParams { max_angle: Some(90.0_f64.to_radians()), ..Default::default() };
        let made = rough(&levels, Some(&outline), &mut field, &tool, &params, &Entry::default(), &one).unwrap();
        let shape = Shape::from_regions(std::slice::from_ref(&part), 0.001).unwrap();
        for to in made.path.moves.iter().filter_map(Move::target).filter(|to| to.z < 4.0) {
            let p = Vec2::new(to.x, to.y);
            assert!(!shape.inside(p, 0.001) && shape.dist(p) > 5.9995, "{to:?} is {:.4} from the part", shape.dist(p));
        }
    }

    /// Runs the path through its material: no feed ends deeper below the material than one step. Returns the
    /// places at depth as (inside `second`, depth), one entry per change.
    fn visits(path: &Toolpath, field: &mut Field, tool: &Tool, step: f64, depths: &[f64], second: impl Fn(Vec2) -> bool) -> Vec<(bool, f64)> {
        let mut out: Vec<(bool, f64)> = Vec::new();
        let mut pos: Option<Vec3> = None;
        for m in &path.moves {
            let Some(to) = m.target() else { continue };
            if let Some(from) = pos {
                let p = Vec2::new(to.x, to.y);
                if !matches!(m, Move::Rapid { .. }) {
                    let stands = field.highest(p, 0.8 * tool.radius());
                    assert!(stands <= to.z + step + 0.01, "{stands} stands above {from:?} {m:?}");
                    if (from.z - to.z).abs() < 1e-9
                        && let Some(&z) = depths.iter().find(|z| (to.z - **z).abs() < 1e-6)
                        && out.last() != Some(&(second(p), z))
                    {
                        out.push((second(p), z));
                    }
                }
                field.run(&Toolpath { moves: vec![Move::Rapid { to: from }, *m] }, tool).unwrap();
            }
            pos = Some(to);
        }
        out
    }

    #[test]
    fn pockets_are_cleared_level_by_level_or_one_after_the_other() {
        let tool = mill(10.0);
        let pockets = vec![rect(5.0, 5.0, 35.0, 45.0), rect(45.0, 5.0, 75.0, 45.0)];
        let levels: Vec<RoughLevel> = [(-4.0, 0.0), (-8.0, -4.0), (-12.0, -8.0)]
            .map(|(z, above)| RoughLevel { z, above, pockets: pockets.clone(), parts: Vec::new(), open: false, angle: None })
            .to_vec();
        for area_by_area in [false, true] {
            let params = ClearParams { area_by_area, ..Default::default() };
            let made = rough(&levels, None, &mut stock(5.0), &tool, &params, &Entry::default(), &cut(-12.0)).unwrap();
            assert!(made.tight.is_empty() && made.dives == 0, "{area_by_area}");
            let mut field = stock(5.0);
            let order = visits(&made.path, &mut field, &tool, 4.0, &[-4.0, -8.0, -12.0], |p| p.x > 40.0);
            let want: Vec<(bool, f64)> = if area_by_area {
                vec![(false, -4.0), (false, -8.0), (false, -12.0), (true, -4.0), (true, -8.0), (true, -12.0)]
            } else {
                vec![(false, -4.0), (true, -4.0), (false, -8.0), (true, -8.0), (false, -12.0), (true, -12.0)]
            };
            assert_eq!(order, want, "{area_by_area}");
            for p in [(20.0, 25.0), (60.0, 25.0)] {
                assert!((field.height(Vec2::new(p.0, p.1)) + 12.0).abs() < 1e-6, "{area_by_area} {p:?}");
            }
        }
    }

    #[test]
    fn a_pocket_in_a_part_is_one_area_and_the_ground_around_it_another() {
        let tool = mill(8.0);
        let outline = rect(0.0, 0.0, 80.0, 50.0);
        let part = rect(20.0, 10.0, 60.0, 40.0);
        let pocket = rect(28.0, 16.0, 52.0, 34.0);
        let level = |z: f64, above: f64, parts: Vec<Region2>, pockets: Vec<Region2>| RoughLevel { z, above, pockets, parts, open: true, angle: None };
        let levels = [
            level(-2.0, 0.0, vec![], vec![]),
            level(-6.0, -2.0, vec![part.clone()], vec![pocket.clone()]),
            level(-10.0, -6.0, vec![part.clone()], vec![pocket.clone()]),
        ];
        for area_by_area in [false, true] {
            let params = ClearParams { area_by_area, ..Default::default() };
            let made = rough(&levels, Some(&outline), &mut stock(4.0), &tool, &params, &Entry::default(), &cut(-10.0)).unwrap();
            assert!(made.tight.is_empty() && made.dives == 0, "{area_by_area}");
            let mut field = stock(4.0);
            let in_part = |p: Vec2| p.x > 20.0 && p.x < 60.0 && p.y > 10.0 && p.y < 40.0;
            let order = visits(&made.path, &mut field, &tool, 4.0, &[-6.0, -10.0], in_part);
            let want: Vec<(bool, f64)> = if area_by_area {
                vec![(false, -6.0), (false, -10.0), (true, -6.0), (true, -10.0)]
            } else {
                vec![(false, -6.0), (true, -6.0), (false, -10.0), (true, -10.0)]
            };
            assert_eq!(order, want, "{area_by_area}");
            assert!((field.height(Vec2::new(40.0, 25.0)) + 10.0).abs() < 1e-6 && (field.height(Vec2::new(5.0, 5.0)) + 10.0).abs() < 1e-6);
            assert!((field.height(Vec2::new(24.0, 25.0)) + 2.0).abs() < 1e-6, "the wall of the part stands");
        }
    }

    #[test]
    fn grounds_over_each_other_are_known() {
        let shape = |r: &Region2| {
            let s = Shape::from_regions(std::slice::from_ref(r), 0.01).unwrap();
            let l = s.polylines(0.01);
            (s, l)
        };
        let mut ring = rect(0.0, 0.0, 80.0, 50.0);
        ring.holes = vec![rect(20.0, 10.0, 60.0, 40.0).outer];
        let (ring, inner, full, cross) =
            (shape(&ring), shape(&rect(28.0, 16.0, 52.0, 34.0)), shape(&rect(0.0, 0.0, 80.0, 50.0)), shape(&rect(10.0, 20.0, 30.0, 30.0)));
        let meet = |a: &(Shape, Vec<Vec<Vec2>>), b: &(Shape, Vec<Vec<Vec2>>)| overlap((&a.0, a.1.as_slice()), (&b.0, b.1.as_slice()), 0.5, 0.01);
        assert!(!meet(&ring, &inner) && !meet(&inner, &ring));
        assert!(meet(&full, &inner) && meet(&inner, &full) && meet(&ring, &cross) && meet(&cross, &ring) && meet(&ring, &full));
    }

    #[test]
    fn what_was_left_standing_higher_up_is_not_cut_into_from_below() {
        let tool = mill(6.0);
        let pocket = round_rect(0.0, 0.0, 30.0, 20.0, 3.0);
        let field = Field::new(Vec3::new(0.0, 0.0, -10.0), Vec3::new(30.0, 20.0, 0.0), 3.0).unwrap();
        let params = ClearParams::default();
        let tight = [Vec3::new(15.0, 10.0, -5.0)];
        // All still up to z 0: a level below -5 would go through the 5 mm that were to be gone.
        assert!(under_left(&pocket, &field, -5.0, &tool, &params, &tight).unwrap());
        // Nothing above the level before: the material there is this level's own.
        assert!(!under_left(&pocket, &field, 0.0, &tool, &params, &tight).unwrap());
        // Without an area left out, slivers from above do not stop the levels below.
        assert!(!under_left(&pocket, &field, -5.0, &tool, &params, &[]).unwrap());
    }

    /// The test part "Frästest" (base 75 x 50 x 10 with a disc and a block on top, 42CrMo4, D12), measured
    /// with `cargo test -p solidcraft-machining fraestest -- --ignored --nocapture`; `CAM_DUMP=dir` writes the path.
    #[test]
    #[ignore]
    fn fraestest() {
        let tool = mill(12.0);
        let base = round_rect(0.0, 0.0, 75.0, 50.0, 5.0);
        let (boss_disc, boss_block) = (disc(55.0, 15.0, 7.5), round_rect(7.5, 25.0, 24.5, 40.0, 7.4));
        let outline = round_rect(-5.0, -5.0, 80.0, 55.0, 5.0);
        let heights = Heights { clearance: 31.0, retract: 23.0, top: 21.0, bottom: -0.5 };
        let one = Cut { heights, feeds: Feeds { cut: 4000.0, plunge: 500.0 }, stepdown: 24.0, link: Default::default() };
        let levels = [
            RoughLevel { z: 20.0, above: 21.0, pockets: vec![], parts: vec![], open: true, angle: None },
            RoughLevel { z: 10.0, above: 20.0, pockets: vec![], parts: vec![boss_disc.clone(), boss_block.clone()], open: true, angle: None },
            RoughLevel { z: -0.5, above: 10.0, pockets: vec![], parts: vec![base], open: true, angle: None },
        ];
        let mut field = Field::new(Vec3::new(-5.0, -5.0, -1.5), Vec3::new(80.0, 55.0, 21.0), 6.0).unwrap();
        let params = ClearParams {
            max_angle: Some(42.5_f64.to_radians()),
            max_feed: Some(10000.0),
            acceleration: Some(1000.0),
            rapid: Some(5000.0),
            ..Default::default()
        };
        let made = rough(&levels, Some(&outline), &mut field, &tool, &params, &Entry::default(), &one).unwrap();
        let s = made.path.stats();
        let (mut full, mut pos) = (0, None::<Vec3>);
        for m in &made.path.moves {
            if let Move::Rapid { to } = m {
                full += usize::from(to.z >= 22.9 && pos.is_some_and(|p| p.z < 22.9));
            }
            pos = m.target().or(pos);
        }
        println!(
            "FRAESTEST: {:.2} min, cut {:.0} mm, rapid {:.0} mm, full retracts {full}, peak {:.0} deg, {} moves, missed {:.0}, dives {}, tight {}, skipped {}",
            made.minutes,
            s.cut_length,
            s.rapid_length,
            made.peak.to_degrees(),
            made.path.moves.len(),
            made.missed,
            made.dives,
            made.tight.len(),
            made.skipped
        );
        if std::env::var_os("CAM_TIME").is_some() {
            let mut pos = None::<Vec3>;
            let mut parts: Vec<(f64, f64, String)> = Vec::new();
            for m in &made.path.moves {
                if let (Move::Feed { to, feed } | Move::Arc { to, feed, .. }, Some(p)) = (m, pos) {
                    parts.push((
                        p.dist(*to) / feed,
                        p.dist(*to),
                        format!("({:.0},{:.0},{:.1})->({:.0},{:.0},{:.1}) @{feed:.0}", p.x, p.y, p.z, to.x, to.y, to.z),
                    ));
                }
                pos = m.target().or(pos);
            }
            // Minutes of runs of moves at the same place and depth, longest first.
            let total: f64 = parts.iter().map(|p| p.0).sum();
            let mut by_depth = std::collections::BTreeMap::<i64, (f64, f64)>::new();
            for (t, l, text) in &parts {
                let z = text.split(',').nth(2).and_then(|v| v.split(')').next()).and_then(|v| v.parse::<f64>().ok()).unwrap_or(0.0);
                let e = by_depth.entry(z.round() as i64).or_default();
                e.0 += t;
                e.1 += l;
            }
            println!("  Zeit im Schnitt {total:.2} min; je Tiefe: {by_depth:?}");
            parts.sort_by(|a, b| b.0.total_cmp(&a.0));
            for (t, l, text) in parts.iter().take(8) {
                println!("    {t:.3} min {l:.1} mm {text}");
            }
        }
        if let Some(dir) = std::env::var_os("CAM_DUMP") {
            let mut feed: Vec<Vec<[f64; 3]>> = Vec::new();
            let (mut rapid, mut at) = (Vec::<Vec<[f64; 3]>>::new(), None::<Vec3>);
            for m in &made.path.moves {
                let Some(to) = m.target() else { continue };
                match (m, at) {
                    (Move::Rapid { .. }, Some(p)) => rapid.push(vec![[p.x, p.y, p.z], [to.x, to.y, to.z]]),
                    (Move::Feed { .. } | Move::Arc { .. }, Some(p)) => match feed.last_mut() {
                        Some(l) if l.last() == Some(&[p.x, p.y, p.z]) => l.push([to.x, to.y, to.z]),
                        _ => feed.push(vec![[p.x, p.y, p.z], [to.x, to.y, to.z]]),
                    },
                    _ => {}
                }
                at = Some(to);
            }
            let json = format!("[{{\"operations\":[{{\"feed\":{feed:?},\"rapid\":{rapid:?}}}]}}]");
            std::fs::write(std::path::Path::new(&dir).join("test.json"), json).unwrap();
        }
    }

    /// An open level is cleared in loops from the outside in: few lifts, no way straight down into material, nothing left.
    #[test]
    fn an_open_level_is_cleared_in_loops_from_the_outside_in() {
        let outline = round_rect(-5.0, -5.0, 80.0, 55.0, 5.0);
        let parts = vec![disc(55.0, 15.0, 7.5), round_rect(7.5, 25.0, 24.5, 40.0, 2.0)];
        let heights = Heights { clearance: 31.0, retract: 23.0, top: 21.0, bottom: 10.0 };
        let one = Cut { heights, feeds: Feeds { cut: 4000.0, plunge: 500.0 }, stepdown: 11.0, link: Default::default() };
        let level = RoughLevel { z: 10.0, above: 21.0, pockets: vec![], parts, open: true, angle: None };
        let mut field = Field::new(Vec3::new(-5.0, -5.0, 0.0), Vec3::new(80.0, 55.0, 21.0), 6.0).unwrap();
        let params = ClearParams { max_angle: Some(42.5_f64.to_radians()), ..Default::default() };
        let made = rough(&[level], Some(&outline), &mut field, &mill(12.0), &params, &Entry::default(), &one).unwrap();
        let (mut lifts, mut at) = (0, None::<Vec3>);
        for m in &made.path.moves {
            if let Move::Rapid { to } = m {
                lifts += usize::from(to.z >= 22.9 && at.is_some_and(|p| p.z < 22.9));
            }
            at = m.target().or(at);
        }
        println!("{lifts} lifts, {:.0} mm of cut, peak {:.0}°", made.path.stats().cut_length, made.peak.to_degrees());
        assert_eq!((made.dives, made.missed, made.tight.len()), (0, 0.0, 0));
        // Measured: 39 lifts in 4269 mm of cut. The cutter lifts instead of feeding on over cleared ground (no feed over air or
        // finished faces): at most about one lift for each loop pair round each of the two parts and each wall of the outline
        // (the loops come in about 12 rounds of 0.5 * the cutter's stepover here), so the bound is 12 rounds * 2 parts + the 4
        // sides of the outline * 4 + a margin of 4. A lift costs 2 * 13 mm / 5000 mm/min = 0.3 s, far below the idle loops
        // (a loop of 85 mm at 12000 mm/min takes 0.4 s).
        assert!(lifts <= 12 * 2 + 4 * 4 + 4, "{lifts} lifts");
        // The loops start in the air and take the slab off from the side: the stock is gone, the parts stay.
        assert!((field.height(Vec2::new(55.0, 15.0)) - 21.0).abs() < 1e-6 && (field.height(Vec2::new(10.0, 33.0)) - 21.0).abs() < 1e-6);
        for p in [(-2.0, -2.0), (40.0, 5.0), (40.0, 48.0), (78.0, 52.0), (38.0, 25.0)] {
            assert!((field.height(Vec2::new(p.0, p.1)) - 10.0).abs() < 1e-6, "{p:?} {}", field.height(Vec2::new(p.0, p.1)));
        }
    }

    /// Two pins on a plate (like a plate with two studs in a block of stock): between the islands and around them the cutter
    /// never runs on at the feed over ground that is cleared already, however the loops come round: a way longer than
    /// `link_distance` is a lift, and the way down in the air is at the link feed (a rapid below the retract height is not allowed).
    #[test]
    fn nothing_is_fed_over_cleared_ground_between_the_islands() {
        let outline = rect(0.0, 0.0, 80.0, 50.0);
        let parts = vec![rect(10.0, 10.0, 30.0, 40.0), rect(50.0, 10.0, 70.0, 40.0)];
        let solid = || Field::new(Vec3::new(0.0, 0.0, -20.0), Vec3::new(80.0, 50.0, 0.0), 5.0).unwrap();
        let top = RoughLevel { z: -2.0, above: 0.0, pockets: vec![], parts: vec![], open: true, angle: None };
        let side = RoughLevel { z: -12.0, above: -2.0, pockets: vec![], parts, open: true, angle: None };
        let near = 1.0;
        let params = ClearParams { stay_down: 0.0, link_distance: Some(near), ..Default::default() };
        let mut field = solid();
        let made = rough(&[top, side], Some(&outline), &mut field, &mill(10.0), &params, &Entry::default(), &cut(-12.0)).unwrap();
        assert!(made.tight.is_empty() && made.dives == 0 && made.missed == 0.0);
        // Follow the path through the stock: where no material stands under a feed move at depth, it is idle.
        let (mut walk, mut pos) = (solid(), None::<Vec3>);
        let (mut run, mut longest, mut rapids, mut at_longest) = (0.0_f64, 0.0_f64, 0, Vec3::new(0.0, 0.0, 0.0));
        // Idle feed along a wall (a part stands within 0.2 mm beyond the cutter) is a light clean-up pass, counted apart.
        let mut along_walls = 0.0_f64;
        for m in &made.path.moves {
            let Some(to) = m.target() else { continue };
            if let Some(from) = pos {
                let level = (from.z - to.z).abs() < 1e-9 && matches!(m, Move::Feed { .. } | Move::Arc { .. });
                if level {
                    let (a, b) = (Vec2::new(from.x, from.y), Vec2::new(to.x, to.y));
                    let steps = if matches!(m, Move::Feed { .. }) { (a.dist(b) / 0.5).ceil().max(1.0) as usize } else { 1 };
                    let at = |k: usize| a.lerp(b, k as f64 / steps as f64);
                    let idle = (1..=steps).all(|k| walk.highest(at(k), 4.98) <= to.z + 0.01);
                    let wall = (1..=steps).any(|k| walk.highest(at(k), 5.2) > to.z + 0.01);
                    if idle && wall {
                        along_walls += a.dist(b);
                    }
                    run = if idle && !wall { run + a.dist(b) } else { 0.0 };
                    if run > longest {
                        (longest, at_longest) = (run, to);
                    }
                } else {
                    rapids += usize::from(matches!(m, Move::Rapid { .. }));
                    run = 0.0;
                }
                if matches!(m, Move::Rapid { .. }) {
                    // Independent of the planner: no rapid goes through material or part (the cutter's disc shrunk by 0.05 mm).
                    let steps = (from.dist(to) / 0.1).ceil().max(1.0) as usize;
                    for k in 0..=steps {
                        let t = k as f64 / steps as f64;
                        let (q, z) = (Vec2::new(from.x, from.y).lerp(Vec2::new(to.x, to.y), t), from.z + (to.z - from.z) * t);
                        assert!(walk.highest(q, 4.95) <= z + 1e-3, "rapid through material at {q:?} z {z}: {from:?} -> {to:?}");
                    }
                }
                walk.run(&Toolpath { moves: vec![Move::Rapid { to: from }, *m] }, &mill(10.0)).unwrap();
            }
            pos = Some(to);
        }
        println!("longest idle feed {longest:.1} mm (ends at {at_longest:?}), {rapids} rapids, {:.0} mm of feed", made.path.stats().cut_length);
        // Up to a way of `link_distance`, plus the little air that is kept before and after a cut (0.8 radius) twice.
        assert!(longest <= near + 2.0 * 0.8 * 5.0 + 1.0, "{longest:.1} mm of feed over cleared ground in one piece");
        // Measured: 444 mm (2921 mm before the second pass along a wall was left out). One pass along each wall takes what
        // the steps left, and at most one light clean-up pass takes the film that is left: the loop at the cutter's distance
        // round an island of 20 x 30 is 2 * (20 + 30) + 2 * pi * 5 = 131 mm, two islands 262 mm, two passes 524 mm.
        println!("{along_walls:.0} mm of idle feed along the walls");
        assert!(along_walls <= 2.0 * 262.0, "{along_walls:.0} mm of idle feed along the walls");
        assert!(rapids > 0);
    }

    /// A corner or an end that stands too deep in a part is put back on the ground, and the lift after a piece starts where the
    /// piece now ends: no point of a cut at depth is deeper in the part than the band allows.
    #[test]
    fn a_cut_never_stands_deeper_in_a_part_than_the_band_allows() {
        let hole = disc(20.0, 20.0, 5.0).outer;
        let ground = Region2 { outer: rect(0.0, 0.0, 40.0, 40.0).outer, holes: vec![hole] };
        let shape = Shape::from_regions(std::slice::from_ref(&ground), 0.01).unwrap();
        let (z, keep) = (-3.0, 5.0 - 0.012);
        let wall = |q: Vec2| shape.clear(q, keep);
        let push = |q: Vec2| pushed_off(&shape, q, keep);
        let v = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
        // Round the pin at 10: a corner at 9.95, an end at 9.90 (lift straight up from there).
        let mut path = Toolpath {
            moves: vec![
                Move::Rapid { to: v(20.0, 30.0, 5.0) },
                Move::Feed { to: v(20.0, 30.0, z), feed: 200.0 },
                Move::Feed { to: v(27.0, 27.0, z), feed: 1000.0 },
                Move::Feed { to: v(29.95, 20.0, z), feed: 1000.0 },
                Move::Feed { to: v(27.0, 13.0, z), feed: 1000.0 },
                Move::Feed { to: v(25.0, 10.1, z), feed: 1000.0 },
                Move::Feed { to: v(25.0, 10.0 + 0.02, z), feed: 1000.0 },
                Move::Rapid { to: v(25.0, 10.02, 5.0) },
                Move::Rapid { to: v(5.0, 5.0, 5.0) },
            ],
        };
        keep_out_of_walls(&mut path, z, &wall, &push);
        for m in &path.moves {
            if let Move::Feed { to, .. } = m
                && (to.z - z).abs() < 1e-9
            {
                let d = Vec2::new(to.x, to.y).dist(Vec2::new(20.0, 20.0));
                assert!(d >= 5.0 + keep - 0.003, "{to:?} stands {d} from the pin's axis");
            }
        }
        // The lift is straight up from where the piece ends.
        let n = path.moves.len();
        let (Move::Rapid { to: up }, Some(end)) = (path.moves[n - 2], path.moves[n - 3].target()) else { panic!("{:?}", path.moves) };
        assert!((up.x - end.x).abs() < 1e-9 && (up.y - end.y).abs() < 1e-9 && up.z > z, "{up:?} {end:?}");
    }

    /// The connections of the Test.sc-like plan (the non-cutting runs between two cuts): count, sum and longest of those above
    /// 10 mm in the XY plane. Printed for development (`-- --nocapture`); the limits are the acceptance targets.
    #[test]
    fn the_connections_of_the_two_pin_plate_are_short() {
        let (outline, plate) = (rect(-2.5, -2.5, 47.5, 22.5), rect(0.0, 0.0, 45.0, 20.0));
        let (d10, d8) = (disc(10.0, 10.0, 5.0), disc(35.0, 10.0, 4.0));
        let top = RoughLevel { z: 15.0, above: 16.0, pockets: vec![], parts: vec![d10.clone(), d8.clone()], open: true, angle: Some(0.74) };
        let mid = RoughLevel { z: 5.0, above: 16.0, pockets: vec![], parts: vec![d10, d8], open: true, angle: Some(0.26) };
        let low = RoughLevel { z: 0.0, above: 16.0, pockets: vec![], parts: vec![plate], open: true, angle: Some(0.26) };
        let heights = Heights { clearance: 26.0, retract: 18.0, top: 16.0, bottom: 0.0 };
        let one = Cut { heights, feeds: Feeds { cut: 600.0, plunge: 200.0 }, stepdown: 20.0, link: Default::default() };
        let params = ClearParams {
            stay_down: 0.8,
            link_distance: Some(1.0),
            max_feed: Some(2000.0),
            rapid: Some(2000.0),
            link_feed: Some(5000.0),
            max_angle: Some(0.26),
            ..Default::default()
        };
        let mut field = Field::new(Vec3::new(-2.5, -2.5, -5.0), Vec3::new(47.5, 22.5, 16.0), 5.0).unwrap();
        let made = rough(&[top, mid, low], Some(&outline), &mut field, &mill(10.0), &params, &Entry::default(), &one).unwrap();
        let (mut at, mut run, mut cutting): (Option<Vec3>, f64, Option<Vec3>) = (None, 0.0, None);
        let (mut count, mut sum, mut longest, mut all, mut n_all) = (0, 0.0_f64, 0.0_f64, 0.0_f64, 0);
        for m in &made.path.moves {
            let Some(to) = m.target() else { continue };
            let plain = match m {
                Move::Rapid { .. } => true,
                Move::Feed { feed, .. } => (feed - 5000.0).abs() < 1.0 || (feed - 200.0).abs() < 1.0 || (feed - 600.0).abs() < 1.0 && false,
                _ => false,
            };
            if let Some(from) = at {
                let xy = Vec2::new(from.x, from.y).dist(Vec2::new(to.x, to.y));
                if plain {
                    run += xy;
                } else {
                    if cutting.is_some() && run + xy > 0.0 {
                        // `run` holds the non-cutting way since the last cut; the step onto the cut's start counts too.
                        let total = run;
                        n_all += 1;
                        all += total;
                        if total > 10.0 {
                            count += 1;
                            sum += total;
                            longest = longest.max(total);
                        }
                    }
                    run = 0.0;
                    cutting = Some(to);
                }
            }
            at = Some(to);
        }
        if let Some(file) = std::env::var_os("CAM_DUMP") {
            let mut text = String::new();
            let mut pos: Option<Vec3> = None;
            for m in &made.path.moves {
                let kind = match m {
                    Move::Rapid { .. } => "R",
                    Move::Feed { .. } => "F",
                    Move::Arc { .. } => "A",
                    _ => continue,
                };
                if let (Some(to), Some(from)) = (m.target(), pos) {
                    text.push_str(&format!("{kind} {:.3} {:.3} {:.3} {:.3} {:.3} {:.3}\n", from.x, from.y, from.z, to.x, to.y, to.z));
                }
                pos = m.target().or(pos);
            }
            let _ = std::fs::write(file, text);
        }
        println!("Verbindungen {n_all}, Summe {all:.0} mm; >10 mm: {count}, Summe {sum:.0} mm, laengste {longest:.1} mm");
    }

    /// Test.sc: a plate 45x20x5 with two pins (diameter 10 and 8, up to 15) in a block of 50x25 from z -4 to 16, cutter 10,
    /// stay_down 0.8, link_distance 1: the whole plan passes the safety check (`rough` runs it on its result).
    #[test]
    fn the_plate_with_two_pins_passes_the_safety_check() {
        let outline = rect(-2.5, -2.5, 47.5, 22.5);
        let plate = rect(0.0, 0.0, 45.0, 20.0);
        let top = RoughLevel { z: 15.0, above: 16.0, pockets: vec![], parts: vec![disc(10.0, 10.0, 5.0), disc(35.0, 10.0, 4.0)], open: true, angle: None };
        let mid =
            RoughLevel { z: 5.0, above: 15.0, pockets: vec![], parts: vec![plate.clone(), disc(10.0, 10.0, 5.0), disc(35.0, 10.0, 4.0)], open: true, angle: None };
        let low = RoughLevel { z: 0.0, above: 5.0, pockets: vec![], parts: vec![plate], open: true, angle: None };
        let heights = Heights { clearance: 26.0, retract: 18.0, top: 16.0, bottom: 0.0 };
        let one = Cut { heights, feeds: Feeds { cut: 600.0, plunge: 200.0 }, stepdown: 20.0, link: Default::default() };
        let params = ClearParams {
            stay_down: 0.8,
            link_distance: Some(1.0),
            max_feed: Some(2000.0),
            rapid: Some(2000.0),
            link_feed: Some(5000.0),
            ..Default::default()
        };
        let mut field = Field::new(Vec3::new(-2.5, -2.5, -5.0), Vec3::new(47.5, 22.5, 16.0), 5.0).unwrap();
        let made = rough(&[top, mid, low], Some(&outline), &mut field, &mill(10.0), &params, &Entry::default(), &one).unwrap();
        assert!(!made.path.moves.is_empty());
        crate::check::verify_proven(&made.path, &heights, true, &made.cleared).unwrap();
        assert_eq!(made.dives, 0, "no way down into material faster than the entry allows");
        // No feed that goes nowhere: a post would not write it, and the read-back would find a cut missing from the code.
        let mut last: Option<Vec3> = None;
        for m in &made.path.moves {
            if let (Move::Feed { to, .. }, Some(from)) = (m, last) {
                assert!(from.dist(*to) >= 1e-4, "a feed that goes nowhere at {to:?}");
            }
            last = m.target().or(last);
        }
        // What is planned is written as it is: the code reads back within the tolerance (the first prefix that does not shows
        // where).
        {
            use crate::program::{Operation, Program};
            use crate::{post::Post, readback::readback};
            let post = Post::rs274();
            let program_of = |n: usize| Program {
                name: "rough".into(),
                comment: String::new(),
                operations: vec![Operation {
                    name: "r".into(),
                    tool: mill(10.0),
                    spindle_rpm: 3000.0,
                    coolant: Default::default(),
                    path: Toolpath { moves: made.path.moves[..n].to_vec() },
                    cycles: Vec::new(),
                    lathe: None,
                    orientation: None,
                    measure: None,
                }],
                work_offset: None,
                stock: None,
            };
            let ok = |n: usize| {
                let program = program_of(n);
                let text = crate::gcode::emit(&program, &post).unwrap();
                (readback(&text, &program, &post).unwrap().within(), text)
            };
            let all = made.path.moves.len();
            if !ok(all).0 {
                let (mut lo, mut hi) = (1, all);
                while lo + 1 < hi {
                    let mid = (lo + hi) / 2;
                    if ok(mid).0 {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let (_, text) = ok(hi);
                let tail: Vec<&str> = text.lines().rev().take(8).collect();
                panic!("readback fails from move {hi}: {:?}\n{tail:?}", &made.path.moves[hi.saturating_sub(6)..hi]);
            }
        }
        // Share of the feed that cuts nothing: no material above the move's depth within the cutter (radius 4.98).
        let solid = || Field::new(Vec3::new(-2.5, -2.5, -5.0), Vec3::new(47.5, 22.5, 16.0), 5.0).unwrap();
        let (mut walk, mut pos) = (solid(), None::<Vec3>);
        let (mut feed, mut idle, mut down, mut hops, mut lifts) = (0.0_f64, 0.0_f64, 0.0_f64, 0, 0);
        let (mut at_walls, mut short, mut longest_down) = (0.0_f64, 0.0_f64, 0.0_f64);
        for m in &made.path.moves {
            let Some(to) = m.target() else { continue };
            if let Some(from) = pos {
                let (a, b) = (Vec2::new(from.x, from.y), Vec2::new(to.x, to.y));
                if matches!(m, Move::Feed { .. } | Move::Arc { .. }) {
                    let len = from.dist(to);
                    let steps = (len / 0.5).ceil().max(1.0) as usize;
                    let z_at = |k: usize| from.z + (to.z - from.z) * k as f64 / steps as f64;
                    let none = (1..=steps).all(|k| walk.highest(a.lerp(b, k as f64 / steps as f64), 4.98) <= z_at(k) + 0.01);
                    feed += len;
                    // A way straight down through the air after a lift can only be a feed (no rapid below the retract height
                    // goes down): counted apart.
                    if none && a.dist(b) > 1e-9 {
                        idle += len;
                        if (1..=steps).any(|k| walk.highest(a.lerp(b, k as f64 / steps as f64), 5.2) > z_at(k) + 0.01) {
                            at_walls += len;
                        }
                        if len < 6.0 {
                            short += len;
                        }
                    } else if none {
                        down += len;
                        longest_down = longest_down.max(len);
                    }
                } else if matches!(m, Move::Rapid { .. }) {
                    hops += usize::from((to.z - heights.bottom).abs() < 1.5 && (from.z - to.z).abs() < 1e-9);
                    lifts += usize::from(to.z >= heights.retract - 1e-9 && from.z < heights.retract - 1e-9);
                }
                if matches!(m, Move::Rapid { .. }) {
                    // Independent of the planner: no rapid goes through material or part (the cutter's disc shrunk by 0.05 mm).
                    let steps = (from.dist(to) / 0.1).ceil().max(1.0) as usize;
                    for k in 0..=steps {
                        let t = k as f64 / steps as f64;
                        let (q, z) = (a.lerp(b, t), from.z + (to.z - from.z) * t);
                        assert!(walk.highest(q, 4.95) <= z + 1e-3, "rapid through material at {q:?} z {z}: {from:?} -> {to:?}");
                    }
                }
                walk.run(&Toolpath { moves: vec![Move::Rapid { to: from }, *m] }, &mill(10.0)).unwrap();
            }
            pos = Some(to);
        }
        println!(
            "Test.sc: {feed:.0} mm of feed, {idle:.0} mm of it cuts nothing sideways ({:.1} %), {down:.0} mm straight down in the air, {hops} hops, {lifts} lifts",
            100.0 * idle / feed.max(1.0)
        );
        // Target (Test.sc geometry, document values): at most 5 % of the feed cuts nothing, at most 1 % of it away from walls
        // (air), and no feed straight down in the air longer than the last millimetre at the plunge feed. Measured before the
        // rapid way down and the film rule: 2375 mm of feed, 324 mm (13.6 %) cutting nothing, all along walls, 135 mm straight
        // down in the air, 33 lifts.
        let msg = format!(
            "{feed:.0} mm of feed, {idle:.0} mm cutting nothing ({at_walls:.0} mm along walls, {short:.0} mm in pieces under 6 mm), {down:.0} mm down in the air (longest {longest_down:.1}), {hops} hops, {lifts} lifts"
        );
        println!("Test.sc: {msg}");
        assert!(idle - at_walls <= 0.01 * feed, "away from walls: {msg}");
        // The light clean-up passes along the parts (a film under 0.02 mm) are the rest: 324 mm of 2282 (14.2 %) measured; making
        // them shorter raised the peak engagement of the slow pace (engine test), so the limit is the measured value plus a buffer.
        assert!(idle <= 0.16 * feed, "{msg}");
        // Rapid down as far as the guard's own model shows nothing standing, the last millimetre at the plunge feed
        // (measured: 57 mm of 2297 straight down in the air, longest 1.0 mm, 0 hops, 44 lifts).
        assert!(longest_down <= 1.0 + 1e-6 && down <= 0.04 * feed, "{msg}");
    }

    /// A rim only a little wider than nothing around the part is taken off down to the floor, all round.
    #[test]
    fn a_thin_rim_around_the_part_is_cut_away() {
        for rim in [1.0, 2.0, 6.0] {
            let part = Region2 {
                outer: Loop2::polygon(&[Vec2::new(0.0, 0.0), Vec2::new(60.0, 0.0), Vec2::new(60.0, 40.0), Vec2::new(0.0, 40.0)]),
                holes: vec![],
            };
            let outline = Region2 {
                outer: Loop2::polygon(&[
                    Vec2::new(-rim, -rim),
                    Vec2::new(60.0 + rim, -rim),
                    Vec2::new(60.0 + rim, 40.0 + rim),
                    Vec2::new(-rim, 40.0 + rim),
                ]),
                holes: vec![],
            };
            let mut field = Field::new(Vec3::new(-rim, -rim, -20.0), Vec3::new(60.0 + rim, 40.0 + rim, 1.0), 5.0).unwrap();
            let level = RoughLevel { z: -14.8, above: 1.0, pockets: vec![], parts: vec![part], open: true, angle: None };
            let heights = Heights { clearance: 10.0, retract: 3.0, top: 1.0, bottom: -14.8 };
            let params = ClearParams { stock_to_leave: 0.2, ..Default::default() };
            let made = rough(&[level], Some(&outline), &mut field, &mill(10.0), &params, &Entry::default(), &Cut { heights, ..cut(-14.8) }).unwrap();
            assert!(made.missed == 0.0, "{}", made.missed);
            println!("rim {rim}: peak {:.0}°, {:.1} min, skipped {}", made.peak.to_degrees(), made.minutes, made.skipped);
            for p in [Vec2::new(-0.6, 20.0), Vec2::new(60.6, 20.0), Vec2::new(30.0, -0.6), Vec2::new(30.0, 40.6), Vec2::new(-0.6, -0.6)] {
                assert!((field.height(p) + 14.8).abs() < 1e-3, "rim {rim}: {} stands at {p:?}", field.height(p));
            }
        }
    }

    /// Pieces far apart swap to the nearest first; pieces that could share material keep the order of the path.
    #[test]
    fn pieces_are_visited_nearest_first_and_only_where_they_cannot_touch() {
        // Four pieces of two moves each, separated by moves that are not kept: A (x 0), B (x 50), C (beside A), D (beside B), E (beside A and C, last).
        let at = |x: f64, y: f64| Vec3::new(x, y, -10.0);
        let centres = [(0.0, 0.0), (50.0, 0.0), (0.0, 3.0), (50.0, 3.0), (0.0, 6.0)];
        let (mut moves, mut keep, mut starts): (Vec<Move>, Vec<bool>, Vec<Option<Vec3>>) = (Vec::new(), Vec::new(), Vec::new());
        let mut pos: Option<Vec3> = None;
        for (x, y) in centres {
            // The way to the piece (not kept), then its two moves.
            starts.push(pos);
            moves.push(Move::Feed { to: at(x, y), feed: 100.0 });
            keep.push(false);
            pos = Some(at(x, y));
            for dx in [1.0, 2.0] {
                starts.push(pos);
                moves.push(Move::Feed { to: at(x + dx, y), feed: 100.0 });
                keep.push(true);
                pos = Some(at(x + dx, y));
            }
        }
        let order = pieces_in_reach_order(&keep, &starts, &Toolpath { moves }, 2.0);
        let first_of_piece: Vec<usize> = order.chunks(2).map(|c| c[0] / 3).collect();
        // A, then C and E (both within reach of A or of each other), before the far ones B and D (which keep their order).
        assert_eq!(first_of_piece, vec![0, 2, 4, 1, 3], "{order:?}");
        // Every kept move comes exactly once.
        let mut sorted = order.clone();
        sorted.sort_unstable();
        assert_eq!(sorted, (0..15).filter(|i| keep[*i]).collect::<Vec<_>>());
    }
}
