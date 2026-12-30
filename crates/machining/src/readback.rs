//! The program as written, read back and held against the toolpaths it was written from, so
//! what leaves for the machine is checked rather than what was planned. Rounding to the post's
//! decimals, arcs written as chords, and anything lost between the two show up as distance
//! between the cutting moves of the two.

use std::collections::HashMap;

use cad_values::Vec3;
use serde::{Deserialize, Serialize};
use solidcraft_geom::prelude::*;

use crate::gcode::{AngleMark, parse_marked};
use crate::gcode_turn::{Spin, parse_turn};
use crate::path::{CompMode, Move, Toolpath};
use crate::post::Post;
use crate::program::Program;
use crate::{CamError, Result};
use cad_geom::det::DetMath;

/// Most grid entries the comparison builds.
const MAX_ENTRIES: usize = 20_000_000;

/// The written program against its toolpaths.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Readback {
    /// Largest distance between a cutting move as written and as planned, either way round
    /// (mm). Distances beyond [`Readback::reach`] are reported as `reach`.
    pub max_deviation: f64,
    /// How far the post's own precision lets the two differ (mm): see [`allowed_deviation`].
    pub allowed: f64,
    /// Farthest the comparison looks (mm).
    pub reach: f64,
    /// Distance at feed as written and as planned (mm).
    pub cut_length: f64,
    pub planned_cut_length: f64,
    /// Time at feed as written and as planned, dwells included (minutes).
    pub cut_minutes: f64,
    pub planned_cut_minutes: f64,
}

impl Readback {
    /// Whether the written program stays within the post's precision of its toolpaths.
    pub fn within(&self) -> bool {
        self.max_deviation <= self.allowed
    }
}

/// Whether the rotary angles in the code are the program's: in force when each operation's first move is
/// made, and not changed inside it. A post that does not write angle words (`angle_words` off) is not checked.
fn tilts_match(program: &Program, post: &Post, marks: &[AngleMark]) -> bool {
    let words = post.rotary.as_ref().is_none_or(|r| r.angle_words);
    if !words {
        return true;
    }
    // The axes any operation turns, by their letters.
    let mut letters: Vec<char> = program
        .operations
        .iter()
        .filter_map(|op| op.orientation.as_ref())
        .flat_map(|o| o.axes.iter().filter_map(|a| a.name.chars().next()))
        .collect();
    letters.sort_unstable();
    letters.dedup();
    let mut at: Vec<f64> = vec![0.0; letters.len()];
    let mut next = 0usize;
    let mut start = 0usize;
    // The angles written up to and including the marks at cut index `upto`.
    let mut advance = |upto: usize, at: &mut [f64]| {
        while let Some(m) = marks.get(next).filter(|m| m.moves <= upto) {
            for (letter, v) in &m.angles {
                if let Some(i) = letters.iter().position(|l| l == letter) {
                    at[i] = *v;
                }
            }
            next += 1;
        }
    };
    const TOLERANCE: f64 = 0.0051;
    for op in &program.operations {
        // Counted in cutting moves: a post may leave out or add rapids, never a cut.
        let count = op.path.moves.iter().filter(|m| matches!(m, Move::Feed { .. } | Move::Arc { .. })).count();
        if count == 0 {
            continue;
        }
        advance(start, &mut at);
        let wanted: Vec<f64> = letters.iter().map(|l| op.orientation.as_ref().map_or(0.0, |o| o.angle(&l.to_string()))).collect();
        if at.iter().zip(&wanted).any(|(a, b)| (a - b).abs() > TOLERANCE) {
            return false;
        }
        // Nothing changes an angle between the first and the last move of the operation.
        advance(start + count - 1, &mut at);
        if at.iter().zip(&wanted).any(|(a, b)| (a - b).abs() > TOLERANCE) {
            return false;
        }
        start += count;
    }
    true
}

/// `text` with the lines that start with one of `skip` (after an optional `N` number, not case sensitive) emptied.
fn blank_skipped(text: &str, skip: &[String]) -> String {
    let mut out = String::with_capacity(text.len());
    for line in text.lines() {
        let head = line.trim_start();
        let head = match head.strip_prefix(['N', 'n']) {
            Some(rest) if rest.starts_with(|c: char| c.is_ascii_digit()) => rest.trim_start_matches(|c: char| c.is_ascii_digit()).trim_start(),
            _ => head,
        };
        let skipped = skip.iter().any(|s| head.get(..s.len()).is_some_and(|start| start.eq_ignore_ascii_case(s)));
        if !skipped {
            out.push_str(line);
        }
        out.push('\n');
    }
    out
}

/// The largest distance between a written and a planned cutting move that `post`'s precision
/// accounts for (mm): half the last written digit on each of the three axes, for an arc's end
/// and its centre (whose rounding can change the radius by both); the chord error of arcs
/// written as lines; and the same chord error again where the comparison follows arcs.
pub fn allowed_deviation(post: &Post) -> f64 {
    let digit = 0.5 * 10f64.det_powi(-i32::from(post.decimals)) * post.units.mm();
    3.0 * digit * 3f64.sqrt() + 2.0 * post.arc_tolerance + 1e-6
}

/// Reads `text` (written by [`crate::emit`] from `program` through `post`) back and measures how
/// far its cutting moves are from the program's toolpaths.
pub fn readback(text: &str, program: &Program, post: &Post) -> Result<Readback> {
    // What the post declares as not motion (`Post::skip_lines`) is left unread; the line numbers of the rest stay as they are.
    let blanked;
    let text = if post.skip_lines.is_empty() {
        text
    } else {
        blanked = blank_skipped(text, &post.skip_lines);
        blanked.as_str()
    };
    // The readers here take the program as one technology: milling's or the lathe's. A program that changes between them is read by
    // none of them (it is not checked, and says so), never by the wrong one.
    if program.mixed() {
        return Err(CamError::Unsupported(
            "a program that mixes milling and turning cannot be read back with the readers of one technology: it is not checked against its toolpaths".into(),
        ));
    }
    if program.turns() {
        return readback_turn(text, program, post);
    }
    let mut marks: Vec<AngleMark> = Vec::new();
    let written = Toolpath { moves: parse_marked(text, Some(&mut marks))? };
    let planned = Toolpath { moves: program.operations.iter().flat_map(|op| op.path.moves.iter().copied()).collect() };
    let allowed = allowed_deviation(post);
    let reach = (allowed * 10.0).max(1.0);
    let tol = post.arc_tolerance;
    let (a, b) = (cutting_segments(&written, tol), cutting_segments(&planned, tol));
    let mut max_deviation = directed(&a, &b, reach)?.max(directed(&b, &a, reach)?);
    // With the controller compensating, both paths are the programmed part contour, so the
    // geometry check stays meaningful; the switching itself is checked here: the written
    // G41/G42/G40 must be the planned ones, in the same places in the sequence of moves.
    let mut planned_marks = compensation_marks(&planned);
    // A post that always writes the same offset number (D1) is held against that number, not the tool's.
    if let Some(d) = post.comp_offset {
        for mark in planned_marks.iter_mut().filter(|m| m.0 != CompMode::Off) {
            mark.1 = d;
        }
    }
    if !same_marks(&compensation_marks(&written), &planned_marks, allowed) {
        max_deviation = reach;
    }
    if !tilts_match(program, post, &marks) {
        max_deviation = reach;
    }
    let (ws, ps) = (written.stats(), planned.stats());
    Ok(Readback {
        max_deviation,
        allowed,
        reach,
        cut_length: ws.cut_length,
        planned_cut_length: ps.cut_length,
        cut_minutes: ws.cut_minutes,
        planned_cut_minutes: ps.cut_minutes,
    })
}

/// Where the compensation changes: for each change (a redundant one dropped) the mode, the
/// offset number and where the tool stood.
fn compensation_marks(path: &Toolpath) -> Vec<(CompMode, u32, Option<Vec3>)> {
    let mut out = Vec::new();
    let mut state = CompMode::Off;
    let mut pos: Option<Vec3> = None;
    for m in &path.moves {
        if let Move::Compensate { mode, d } = *m
            && mode != state
        {
            out.push((mode, d, pos));
            state = mode;
        }
        if let Some(to) = m.target() {
            pos = Some(to);
        }
    }
    out
}

fn same_marks(a: &[(CompMode, u32, Option<Vec3>)], b: &[(CompMode, u32, Option<Vec3>)], within: f64) -> bool {
    a.len() == b.len()
        && a.iter().zip(b).all(|(x, y)| {
            x.0 == y.0
                && x.1 == y.1
                && match (x.2, y.2) {
                    (Some(p), Some(q)) => p.dist(q) <= within,
                    (None, None) => true,
                    _ => false,
                }
        })
}

/// The pieces the tool travels at feed, arcs followed within `tol`.
fn cutting_segments(path: &Toolpath, tol: f64) -> Vec<(Vec3, Vec3)> {
    let mut out = Vec::new();
    let mut prev: Option<Vec3> = None;
    for (p, cutting) in path.points(tol) {
        if let (Some(a), true) = (prev, cutting) {
            out.push((a, p));
        }
        prev = Some(p);
    }
    out
}

/// The largest distance from a point of `from` (both ends of each piece, and its middle) to the
/// nearest piece of `to`, capped at `reach`.
fn directed(from: &[(Vec3, Vec3)], to: &[(Vec3, Vec3)], reach: f64) -> Result<f64> {
    if from.is_empty() {
        return Ok(0.0);
    }
    if to.is_empty() {
        return Ok(reach);
    }
    // Pieces of `to` filed by the XY cells their box covers; a point looks in its cell and the
    // eight around it, so any piece within `cell` of it in XY is seen.
    let (mut lo, mut hi) =
        (Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY), Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY));
    for &(a, b) in to.iter().chain(from) {
        lo = lo.min(a).min(b);
        hi = hi.max(a).max(b);
    }
    if !(lo.is_finite() && hi.is_finite()) {
        return Err(CamError::Unsafe("a toolpath has a coordinate that is not a finite number".into()));
    }
    let cell = reach.max((hi.x - lo.x).max(hi.y - lo.y) / 4096.0);
    let index = |v: f64, o: f64| ((v - o) / cell).floor() as i64;
    let mut grid: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    let mut entries = 0usize;
    for (k, &(a, b)) in to.iter().enumerate() {
        let (i0, i1) = (index(a.x.min(b.x), lo.x), index(a.x.max(b.x), lo.x));
        let (j0, j1) = (index(a.y.min(b.y), lo.y), index(a.y.max(b.y), lo.y));
        entries = entries.saturating_add(usize::try_from((i1 - i0 + 1) * (j1 - j0 + 1)).unwrap_or(usize::MAX));
        if entries > MAX_ENTRIES {
            return Err(CamError::TooLarge("the program is too large to read back and check".into()));
        }
        for i in i0..=i1 {
            for j in j0..=j1 {
                grid.entry((i, j)).or_default().push(k);
            }
        }
    }
    let nearest = |p: Vec3| -> f64 {
        let (pi, pj) = (index(p.x, lo.x), index(p.y, lo.y));
        let mut best = reach;
        for i in pi - 1..=pi + 1 {
            for j in pj - 1..=pj + 1 {
                for &k in grid.get(&(i, j)).map(Vec::as_slice).unwrap_or_default() {
                    if let Some(&seg) = to.get(k) {
                        best = best.min(p.dist_to_segment(seg.0, seg.1));
                    }
                }
            }
        }
        best
    };
    let mut worst: f64 = 0.0;
    for &(a, b) in from {
        for p in [a, (a + b) * 0.5, b] {
            worst = worst.max(nearest(p));
            if worst >= reach {
                return Ok(reach);
            }
        }
    }
    Ok(worst)
}

/// One run of cutting moves with the same kind, feed and spindle state: what a lathe program must
/// keep between its plan and its text.
#[derive(Clone, Copy, Debug)]
struct Run {
    /// 0 line, 1 arc, 2 thread.
    kind: u8,
    feed: f64,
    spin: Option<Spin>,
}

fn spin_close(a: Option<Spin>, b: Option<Spin>, digit: f64, inch: bool) -> bool {
    let css = if inch { 0.5 * 0.3048 } else { 0.5 };
    let _ = digit;
    match (a, b) {
        (Some(Spin::Rpm(x)), Some(Spin::Rpm(y))) => (x - y).abs() <= 0.5 + 1e-6,
        (Some(Spin::Css { speed: x, limit: l }), Some(Spin::Css { speed: y, limit: m })) => {
            (x - y).abs() <= css + 1e-6
                && match (l, m) {
                    (Some(l), Some(m)) => (l - m).abs() <= 0.5 + 1e-6,
                    (None, None) => true,
                    _ => false,
                }
        }
        _ => false,
    }
}

/// The cutting runs of moves with their spindle states (`spins` parallel to `moves`), short
/// moves below `min_len` left out.
fn runs(moves: &[Move], spins: &[Option<Spin>], arcs: bool, min_len: f64) -> Vec<Run> {
    let mut out: Vec<Run> = Vec::new();
    let mut pos: Option<Vec3> = None;
    for (m, spin) in moves.iter().zip(spins) {
        let kind_feed = match *m {
            Move::Feed { feed, .. } => Some((0u8, feed)),
            Move::ArcXz { feed, .. } => Some((if arcs { 1 } else { 0 }, feed)),
            Move::Thread { lead, .. } => Some((2, lead)),
            _ => None,
        };
        if let (Some((kind, feed)), Some(p), Some(to)) = (kind_feed, pos, m.target())
            && p.dist(to) >= min_len
        {
            let same = out.last().is_some_and(|r| r.kind == kind && (r.feed - feed).abs() < 1e-9 && r.spin == *spin);
            if !same {
                out.push(Run { kind, feed, spin: *spin });
            }
        }
        if let Some(to) = m.target() {
            pos = Some(to);
        }
    }
    out
}

/// Why the driven-tool sections written differ from the planned ones: how many, the mode, the live tool's speed, the Y offset, and
/// every move (kind and place; C in degrees to a thousandth, never scaled; feeds in mm/min to the written 0.01).
fn driven_mismatches(
    read: &[crate::gcode_turn::DrivenRead],
    planned: &[(crate::DrivenWork, &crate::program::Operation)],
    digit: f64,
    mm: f64,
) -> Vec<String> {
    let mut why = Vec::new();
    if read.len() != planned.len() {
        why.push(format!("{} driven-tool sections written, {} planned", read.len(), planned.len()));
        return why;
    }
    for (i, (r, (work, op))) in read.iter().zip(planned).enumerate() {
        // A path turned into a radial and a rotary axis is written, and so read back, as one on the cylinder (X, C, Z).
        let written_as = if work.mode == crate::DrivenMode::Polar { crate::DrivenMode::Lateral } else { work.mode };
        if r.mode != written_as {
            why.push(format!("driven section {i}: mode {:?} written, {:?} planned", r.mode, work.mode));
        }
        if r.rpm.is_none_or(|v| (v - op.spindle_rpm).abs() > 0.5) {
            why.push(format!("driven section {i}: the live tool's speed is {:?} written and {} planned", r.rpm, op.spindle_rpm));
        }
        if (r.y_offset - work.y_offset).abs() > digit {
            why.push(format!("driven section {i}: Y offset {:.4} written, {:.4} planned", r.y_offset, work.y_offset));
        }
        // Rapids that only reposition are compared like cutting ones: all moves, in order.
        let keep = |m: &&Move| !matches!(m, Move::Dwell { .. });
        let (a, b): (Vec<&Move>, Vec<&Move>) = (r.moves.iter().filter(keep).collect(), op.path.moves.iter().filter(keep).collect());
        if a.len() != b.len() {
            why.push(format!("driven section {i}: {} moves written, {} planned", a.len(), b.len()));
            continue;
        }
        for (k, (w, p)) in a.iter().zip(&b).enumerate() {
            let (wt, pt) = (w.target(), p.target());
            let same_kind = std::mem::discriminant(*w) == std::mem::discriminant(*p);
            let near = |u: f64, v: f64, tol: f64| (u - v).abs() <= tol;
            let ok = match (wt, pt) {
                (Some(u), Some(v)) => {
                    // Lateral: y is the C angle in degrees, to the written 0.001; else the post's digit.
                    let ytol = if work.mode.unrolled() { 0.0006 } else { digit * 1.01 + 1e-9 };
                    near(u.x, v.x, digit * 1.01 + 1e-9) && near(u.y, v.y, ytol) && near(u.z, v.z, digit * 1.01 + 1e-9)
                }
                _ => true,
            };
            let feed_ok = match (w, p) {
                (Move::Feed { feed: a, .. } | Move::Arc { feed: a, .. }, Move::Feed { feed: b, .. } | Move::Arc { feed: b, .. }) => {
                    near(*a, *b, 0.005 * mm + 1e-9)
                }
                _ => true,
            };
            if !(same_kind && ok && feed_ok) {
                why.push(format!("driven section {i}, move {k}: {w:?} written, {p:?} planned"));
                break;
            }
        }
    }
    why
}

/// Why the written lathe program differs from the plan beyond the position of its moves: the
/// feed kind (per revolution), feeds, thread leads, constant surface speed and its limit. Empty when it keeps them.
pub fn turn_mismatches(text: &str, program: &Program, post: &Post) -> Result<Vec<String>> {
    let Some(lathe) = &post.lathe else {
        return Err(CamError::Unsupported(format!("post `{}` is not a lathe post", post.name)));
    };
    let read = parse_turn(text, lathe.diameter)?;
    let mut why = Vec::new();
    // Planned: the same moves with the spindle state at each.
    let mut pmoves = Vec::new();
    let mut pspin = Vec::new();
    let mut pdriven = Vec::new();
    for op in &program.operations {
        if let Some(work) = op.lathe.and_then(|l| l.driven) {
            pdriven.push((work, op));
            continue;
        }
        let mut state = op.lathe.map(|l| match l.css {
            Some(speed) => Spin::Css { speed, limit: l.rpm_limit },
            None => Spin::Rpm(op.spindle_rpm),
        });
        for m in &op.path.moves {
            if let Move::Spindle { rpm } = *m {
                state = Some(Spin::Rpm(rpm));
            }
            pmoves.push(*m);
            pspin.push(state);
        }
    }
    if read.moves.iter().zip(&read.per_rev).any(|(m, rev)| matches!(m, Move::Feed { .. } | Move::ArcXz { .. } | Move::Thread { .. }) && !rev) {
        why.push("a cutting move is written in feed per minute: the plan's feeds are per revolution".into());
    }
    let mm = post.units.mm();
    let digit = 0.5 * cad_geom::det::powi(10.0, -i32::from(post.decimals)) * mm;
    why.extend(driven_mismatches(&read.driven, &pdriven, digit, mm));
    let min_len = 4.0 * digit;
    let (a, b) = (runs(&read.moves, &read.spin, post.arcs, min_len), runs(&pmoves, &pspin, post.arcs, min_len));
    if a.len() != b.len() {
        why.push(format!("{} runs of cutting moves written, {} planned (kind, feed or spindle state)", a.len(), b.len()));
        return Ok(why);
    }
    let fdigit = 0.5 * cad_geom::det::powi(10.0, -i32::from(lathe.feed_decimals)) * mm;
    let inch = mm > 1.0;
    for (i, (w, p)) in a.iter().zip(&b).enumerate() {
        if w.kind != p.kind {
            why.push(format!(
                "run {i}: a {} was planned and a {} written",
                ["line", "arc", "thread"][usize::from(p.kind.min(2))],
                ["line", "arc", "thread"][usize::from(w.kind.min(2))]
            ));
        }
        let tol = if p.kind == 2 && inch { fdigit * 1e-2 } else { fdigit } * 1.01 + 1e-9;
        if (w.feed - p.feed).abs() > tol {
            why.push(format!(
                "run {i}: the {} is {:.5} mm written and {:.5} mm planned",
                if p.kind == 2 { "thread lead" } else { "feed per revolution" },
                w.feed,
                p.feed
            ));
        }
        if !spin_close(w.spin, p.spin, digit, inch) {
            why.push(format!("run {i}: spindle state {:?} written, {:?} planned", w.spin, p.spin));
        }
    }
    Ok(why)
}

fn readback_turn(text: &str, program: &Program, post: &Post) -> Result<Readback> {
    let Some(lathe) = &post.lathe else {
        return Err(CamError::Unsupported(format!("post `{}` is not a lathe post: a turning program needs one", post.name)));
    };
    let read = parse_turn(text, lathe.diameter)?;
    let written = Toolpath { moves: read.moves };
    let planned = Toolpath {
        moves: program
            .operations
            .iter()
            .filter(|op| op.lathe.and_then(|l| l.driven).is_none())
            .flat_map(|op| op.path.moves.iter().copied())
            .collect(),
    };
    let allowed = allowed_deviation(post);
    let reach = (allowed * 10.0).max(1.0);
    let tol = post.arc_tolerance;
    // The grid works in the plane of its first two coordinates: the lathe's are X and Z.
    let flip = |segs: Vec<(Vec3, Vec3)>| -> Vec<(Vec3, Vec3)> {
        segs.into_iter().map(|(p, q)| (Vec3::new(p.x, p.z, 0.0), Vec3::new(q.x, q.z, 0.0))).collect()
    };
    let (a, b) = (flip(cutting_segments(&written, tol)), flip(cutting_segments(&planned, tol)));
    let mut max_deviation = directed(&a, &b, reach)?.max(directed(&b, &a, reach)?);
    if !turn_mismatches(text, program, post)?.is_empty() {
        max_deviation = reach;
    }
    let (ws, ps) = (written.stats(), planned.stats());
    Ok(Readback {
        max_deviation,
        allowed,
        reach,
        cut_length: ws.cut_length,
        planned_cut_length: ps.cut_length,
        cut_minutes: ws.cut_minutes,
        planned_cut_minutes: ps.cut_minutes,
    })
}
