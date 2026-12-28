//! The side passes of a contour: parallel passes beside the contour from the outside to the last one on
//! it, one after the other or joined, and the spring passes that run the last one again without any
//! further step. Every pass is a run of cutting moves at one depth; the way down, the leads and the way
//! up stay those of [`crate::lead`].

use cad_values::{Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::lead::{LeadSetup, plan_run, prefix, rotate_to_middle, run_length, tool_side};
use crate::params::{LeadKind, SidePasses};
use crate::path::{MAX_MOVES, Move, arc_sweep};
use crate::piece::Piece;
use crate::tool::Tool;
use crate::{CamError, Result, invalid};

/// Most side passes of one contour.
const MAX_PASSES: u32 = 100;
/// Most spring passes.
const MAX_SPRINGS: u32 = 20;

/// One pass at one depth: where it starts, and its cutting moves.
pub(crate) type Run = (Vec3, Vec<Move>);

impl SidePasses {
    /// Whether anything but the single pass on the contour is asked for.
    pub(crate) fn active(&self) -> bool {
        self.count > 1 || self.spring > 0
    }

    /// The refusals that do not depend on the geometry. `on`: the tool's centre runs on the contour.
    pub(crate) fn validate(&self, tool: &Tool, on: bool) -> Result<()> {
        if self.count > MAX_PASSES {
            return invalid(format!("at most {MAX_PASSES} side passes"));
        }
        if self.spring > MAX_SPRINGS {
            return invalid(format!("at most {MAX_SPRINGS} spring passes"));
        }
        if self.count > 1 {
            if on {
                return invalid("side passes need a side of the contour: the tool's centre on it has none");
            }
            if !(self.step > 0.0) || !(self.step <= tool.diameter) {
                return invalid("the side step must be above 0 and at most the tool diameter");
            }
            if !(self.finish >= 0.0) || !(self.finish <= tool.diameter) {
                return invalid("the finishing allowance must be between 0 and the tool diameter");
            }
        }
        if self.spring_feed.is_some_and(|f| !(f > 0.0) || !(f <= 1.0e6)) {
            return invalid("the feed of the spring passes must be above 0");
        }
        Ok(())
    }

    /// How far each pass stays beside the last one, the outermost first; the last is 0, on the contour.
    pub(crate) fn offsets(&self) -> Vec<f64> {
        let count = self.count.clamp(1, MAX_PASSES);
        // With a finishing allowance the last pass takes just that, and the others step out from there.
        let finish = if self.finish > 0.0 { self.finish } else { self.step };
        let mut out: Vec<f64> = (0..count.saturating_sub(1)).rev().map(|k| finish + self.step * f64::from(k)).collect();
        out.push(0.0);
        out
    }
}

fn xy(p: Vec3) -> Vec2 {
    Vec2::new(p.x, p.y)
}

fn closed(start: Vec3, run: &[Move]) -> bool {
    run.last().and_then(Move::target).is_some_and(|end| xy(end).dist(xy(start)) < 1e-3)
}

/// The moves as lines and arcs, seen from above.
fn pieces(start: Vec3, run: &[Move]) -> Vec<Piece> {
    let mut at = start;
    let mut out = Vec::with_capacity(run.len());
    for m in run {
        match *m {
            Move::Feed { to, .. } => {
                out.push(Piece::Line { a: xy(at), b: xy(to) });
                at = to;
            }
            Move::Arc { to, center, ccw, .. } => {
                let radial = xy(at) - center;
                out.push(Piece::Arc { c: center, r: radial.len(), a0: radial.angle(), sweep: arc_sweep(at, to, center, ccw) });
                at = to;
            }
            _ => {}
        }
    }
    out
}

/// Whether every point of a run passes `ok`, checked at most `spacing` apart.
pub(crate) fn run_keeps(start: Vec3, run: &[Move], spacing: f64, ok: &dyn Fn(Vec2) -> bool) -> bool {
    pieces(start, run).iter().all(|piece| {
        let n = ((piece.length() / spacing.max(0.01)).ceil() as usize).clamp(1, 10_000);
        (0..=n).all(|k| ok(piece.point_at(k as f64 / n as f64)))
    })
}

/// The closed flat run started the length `s` further on.
fn rotate_at(start: Vec3, run: &[Move], s: f64) -> Option<Run> {
    let mut from = start;
    let mut done = 0.0;
    for (k, m) in run.iter().enumerate() {
        let to = m.target()?;
        let length = run_length(from, std::slice::from_ref(m));
        if done + length < s - 1e-9 && k + 1 < run.len() {
            done += length;
            from = to;
            continue;
        }
        let f = if length > 0.0 { ((s - done) / length).clamp(0.0, 1.0) } else { 0.0 };
        if f * length < 1e-6 {
            let mut out: Vec<Move> = run.iter().skip(k).copied().collect();
            out.extend(run.iter().take(k).copied());
            return Some((from, out));
        }
        if (1.0 - f) * length < 1e-6 {
            let mut out: Vec<Move> = run.iter().skip(k + 1).copied().collect();
            out.extend(run.iter().take(k + 1).copied());
            return Some((to, out));
        }
        let (mid, first, second) = match *m {
            Move::Feed { to, feed } => {
                let mid = from.lerp(to, f);
                (mid, Move::Feed { to: mid, feed }, Move::Feed { to, feed })
            }
            Move::Arc { to, center, ccw, feed } => {
                let radial = xy(from) - center;
                let q = center + Vec2::from_angle(radial.angle() + arc_sweep(from, to, center, ccw) * f) * radial.len();
                let mid = q.extend(from.z);
                (mid, Move::Arc { to: mid, center, ccw, feed }, Move::Arc { to, center, ccw, feed })
            }
            _ => return None,
        };
        let mut out = vec![second];
        out.extend(run.iter().skip(k + 1).copied());
        out.extend(run.iter().take(k).copied());
        out.push(first);
        return Some((mid, out));
    }
    None
}

/// The way from `end`, on one pass, into the next closed pass at the same depth: a slant of about one
/// in two that stays between the two passes. `None` where there is no such way; the pass is then
/// approached anew.
fn join(end: Vec3, start: Vec3, run: &[Move], limit: f64, allowed: &dyn Fn(Vec2) -> bool) -> Option<Run> {
    let flat = run.iter().all(|m| m.target().is_some_and(|t| (t.z - end.z).abs() < 1e-9));
    if !flat || (start.z - end.z).abs() > 1e-9 || !closed(start, run) {
        return None;
    }
    let parts = pieces(start, run);
    let total: f64 = parts.iter().map(Piece::length).sum();
    if !(total > 4.0 * limit) {
        return None;
    }
    let here = xy(end);
    let mut done = 0.0;
    let mut nearest: Option<(f64, f64)> = None;
    for piece in &parts {
        let length = piece.length();
        let n = ((length / (0.1 * limit)).ceil() as usize).clamp(1, 10_000);
        for k in 0..=n {
            let t = k as f64 / n as f64;
            let gap = piece.point_at(t).dist(here);
            if nearest.is_none_or(|(g, _)| gap < g) {
                nearest = Some((gap, done + t * length));
            }
        }
        done += length;
    }
    let (gap, s) = nearest?;
    if !(gap <= limit) {
        return None;
    }
    let (to, rotated) = rotate_at(start, run, (s + 2.0 * gap) % total)?;
    let straight = (0..=32).all(|k| {
        let p = here.lerp(xy(to), f64::from(k) / 32.0);
        allowed(p) && parts.iter().map(|q| q.dist(p)).fold(f64::INFINITY, f64::min) <= gap + 0.01
    });
    straight.then_some((to, rotated))
}

/// A run again at its last depth, with another feed: a spring pass.
fn again(run: &[Move], z: f64, feed: Option<f64>) -> Vec<Move> {
    run.iter()
        .map(|m| match *m {
            Move::Feed { to, feed: own } => Move::Feed { to: Vec3::new(to.x, to.y, z), feed: feed.unwrap_or(own) },
            Move::Arc { to, center, ccw, feed: own } => Move::Arc { to: Vec3::new(to.x, to.y, z), center, ccw, feed: feed.unwrap_or(own) },
            other => other,
        })
        .collect()
}

/// Whether two runs go along the same loop: their extents differ by no more than `limit` on any side.
fn beside(a: &Run, b: &Run, limit: f64) -> bool {
    let extent = |run: &Run| {
        run.1
            .iter()
            .filter_map(Move::target)
            .fold([run.0.x, run.0.y, -run.0.x, -run.0.y], |e, t| [e[0].min(t.x), e[1].min(t.y), e[2].min(-t.x), e[3].min(-t.y)])
    };
    extent(a).iter().zip(extent(b)).all(|(x, y)| (x - y).abs() <= limit)
}

/// Passes cut without lifting in between.
struct Block {
    start: Vec3,
    run: Vec<Move>,
    /// The last pass of the block alone.
    last: Run,
    joined: bool,
}

/// What every block of a level is written with.
struct Writer<'a, 'b> {
    set: &'a LeadSetup<'b>,
    side: &'a SidePasses,
    score: &'a dyn Fn(Vec2) -> f64,
    climb: bool,
}

impl Writer<'_, '_> {
    /// Writes one block with its way down, leads and way up; `springs` runs of its last pass follow.
    fn write(&self, block: Block, springs: u32, pos: &mut Option<Vec3>, out: &mut Vec<Move>, notes: &mut Vec<String>) -> Result<()> {
        let Block { mut start, mut run, mut last, joined } = block;
        let is_closed = closed(last.0, &last.1);
        let left = tool_side(start, &run, self.score, self.climb)?;
        if !joined && springs == 0 {
            return plan_run(self.set, pos, out, start, &run, is_closed, left, notes);
        }
        let z = run.last().and_then(Move::target).map_or(start.z, |t| t.z);
        if is_closed {
            // Started where a lead has room, before anything is put behind it.
            if !joined
                && self.set.lead_in.kind != LeadKind::None
                && let Some(turned) = rotate_to_middle(start, &run)
            {
                (start, run) = turned;
                last = (start, run.clone());
            }
            for _ in 0..springs {
                let more = again(&last.1, z, self.side.spring_feed);
                check_room(run.len() + more.len())?;
                run.extend(more);
            }
            if self.set.overlap > 1e-9 {
                let total = run_length(last.0, &last.1);
                run.extend(prefix(last.0, &last.1, self.set.overlap.min(total * 0.98), z));
            }
            return plan_run(self.set, pos, out, start, &run, false, left, notes);
        }
        plan_run(self.set, pos, out, start, &run, false, left, notes)?;
        for _ in 0..springs {
            let more = again(&last.1, z, self.side.spring_feed);
            plan_run(self.set, pos, out, last.0, &more, false, left, notes)?;
            check_room(out.len())?;
        }
        Ok(())
    }
}

fn check_room(moves: usize) -> Result<()> {
    if moves > MAX_MOVES {
        return Err(CamError::TooLarge(format!("the toolpath has more than {MAX_MOVES} moves")));
    }
    Ok(())
}

/// Writes all passes of one depth. `passes` holds, from the outermost pass to the one on the contour,
/// the loops or chains of that pass. Where every pass has as many, each loop goes through all its
/// passes before the next. `score` says which side of a run the tool is on (see [`tool_side`]).
#[allow(clippy::too_many_arguments)]
pub(crate) fn write_level(
    set: &LeadSetup,
    side: &SidePasses,
    passes: &[Vec<Run>],
    score: &dyn Fn(Vec2) -> f64,
    climb: bool,
    pos: &mut Option<Vec3>,
    out: &mut Vec<Move>,
    notes: &mut Vec<String>,
) -> Result<()> {
    let Some(last) = passes.last() else { return Ok(()) };
    let loops = last.len();
    let writer = Writer { set, side, score, climb };
    // Each chain of passes to be cut in turn; the last entry says whether it ends on the contour.
    let limit = 1.5 * side.step.max(side.finish);
    // The same count is not enough: each pass must list the loops in the same order, or one loop's
    // finishing cut would come before its own outer passes.
    let paired = passes.iter().all(|p| p.len() == loops)
        && passes.windows(2).all(|w| w.iter().all(|p| p.len() == loops) && w[0].iter().zip(&w[1]).all(|(a, b)| beside(a, b, limit)));
    let chains: Vec<(Vec<&Run>, bool)> = if paired {
        (0..loops).map(|i| (passes.iter().filter_map(|p| p.get(i)).collect(), true)).collect()
    } else {
        passes.iter().enumerate().flat_map(|(k, p)| p.iter().map(move |run| (vec![run], k + 1 == passes.len()))).collect()
    };
    for (chain, ends_on_contour) in chains {
        let mut open: Option<Block> = None;
        for (start, run) in chain {
            if side.connect
                && let Some(block) = open.as_mut()
                && closed(block.last.0, &block.last.1)
                && let Some(end) = block.run.last().and_then(Move::target)
                && let Some((to, turned)) = join(end, *start, run, limit, set.allowed)
                && let Some(feed) = turned.first().and_then(|m| match *m {
                    Move::Feed { feed, .. } | Move::Arc { feed, .. } => Some(feed),
                    _ => None,
                })
            {
                check_room(block.run.len() + turned.len())?;
                block.run.push(Move::Feed { to, feed });
                block.run.extend(turned.iter().copied());
                block.last = (to, turned);
                block.joined = true;
                continue;
            }
            if let Some(block) = open.take() {
                writer.write(block, 0, pos, out, notes)?;
            }
            // A block that may be joined starts where its lead has room.
            let (start, run) =
                match (side.connect && set.lead_in.kind != LeadKind::None && closed(*start, run)).then(|| rotate_to_middle(*start, run)).flatten() {
                    Some(turned) => turned,
                    None => (*start, run.clone()),
                };
            open = Some(Block { start, run: run.clone(), last: (start, run), joined: false });
        }
        if let Some(block) = open.take() {
            writer.write(block, if ends_on_contour { side.spring } else { 0 }, pos, out, notes)?;
        }
        check_room(out.len())?;
    }
    Ok(())
}
