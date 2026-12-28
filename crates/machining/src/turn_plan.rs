//! The planner of the turning operations: facing (`Face`), roughing (`Rough`) and finishing (`Finish`).
//!
//! The planning is done in the machining plane of [`crate::turn_tool`] with the nose centre as the
//! point that moves; the path is written as the *imaginary tip* (`rho` along the tool tip
//! orientation from the centre), the point the tool's X and Z offsets measure, so a post needs no
//! G41/G42: the compensation for the corner radius is the offset of the path. Written in work
//! coordinates `(X = r, Y = 0, Z = z)`; the radius to diameter conversion is the post's. Feeds are
//! mm per revolution (`Move::Feed::feed`).
//!
//! # What a pass does
//!
//! * **Finish**: the offset of the contour chain by the corner radius (plus the allowance), cut in the
//!   direction of the operation or of the section, made free of the insert's limits (see
//!   [`crate::turn_relief`]), with a lead-in and lead-out of the lead module.
//! * **Rough, longitudinal**: equal passes parallel to the axis from the stock down to the lowest
//!   point of the finishing path, each as far as the path (with the allowance) lets it go; where a
//!   shoulder stops a pass the next valley is entered from above. A last pass along the path itself
//!   removes the steps.
//! * **Rough, contour parallel**: the finishing path moved away from the part in equal steps, each
//!   cut where it lies inside the stock.
//! * **Face**: equal passes square to the axis, outside in (forward) or inside out, down to the face
//!   of the part, the last along the face itself.
//!
//! The direction of travel is *forward* (towards the chuck) or *backward*; along a contour it may be
//! chosen per section, and a feed per section too. A change of direction ends a run (lead-out, retract
//! to the safe radius) and starts the next one (rapid, lead-in).

use cad_geom::det;
use cad_values::Vec2;
use solidcraft_geom::prelude::*;

use crate::lead::{Step, fit_lead, lead_in_shape, lead_out_shape};
use crate::machine::Machine;
use crate::offset::Shape;
use crate::params::{Lead, LeadKind};
use crate::path::{Move, Toolpath};
use crate::piece::Piece;
use crate::tool::Tool;
use crate::turn_geom::{EPS, El, Frame, PartPlane, offset_runs, signed_dist};
use crate::turn_profile::{ProfileSeg, Rect};
use crate::turn_relief::{Relief, ReliefNote, relieve};
use crate::turn_tool::{SAFETY, TurnCutting, TurnSide, TurnTool, TypedCutting, cutting, max_depth, turn_tool};
use crate::{CamError, Result, invalid};

/// What an operation does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TurnKind {
    Face,
    Rough,
    Finish,
}

/// Which way the tool travels along the part: towards the chuck or away from it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Dir {
    #[default]
    Forward,
    Backward,
}

/// How a roughing operation takes its material off.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RoughStrategy {
    #[default]
    Longitudinal,
    ContourParallel,
}

/// A feed of a section: a value, or a percentage of the feed of the operation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SectionFeed {
    /// mm per revolution.
    Absolute(f64),
    Percent(f64),
}

/// Which part of the contour a section is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SectionRange {
    /// Lengths along the finished contour (mm), from its first point: front face to chuck, whatever
    /// the direction of the operation.
    Length { from: f64, to: f64 },
    /// Pieces of the contour chain (indices, inclusive).
    Pieces { from: usize, to: usize },
    /// Slopes of the contour (radians): `0` along the axis, `+90°` a shoulder the tool comes up to,
    /// `-90°` a wall that faces the chuck. Every part of the contour whose slope lies from `from`
    /// to `to` (counter-clockwise from `from`; `from > to` wraps round ±180°).
    Angle { from: f64, to: f64 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Section {
    pub range: SectionRange,
    pub direction: Option<Dir>,
    pub feed: Option<SectionFeed>,
}

/// What a turning operation is asked.
#[derive(Clone, Debug)]
pub struct TurnParams {
    pub kind: TurnKind,
    pub side: TurnSide,
    pub direction: Dir,
    pub sections: Vec<Section>,
    pub relief: Relief,
    /// The margin angle of `Relief::FollowOffset` (radians); the default 3°.
    pub relief_offset: f64,
    pub strategy: RoughStrategy,
    /// Depth of a pass (mm); `None`: from the insert.
    pub depth: Option<f64>,
    /// What is left on the contour, radially and axially (mm). Both are applied as the larger one.
    pub allowance: f64,
    pub allowance_axial: f64,
    /// Typed cutting data; `None`: worked out.
    pub feed: Option<f64>,
    pub speed: Option<f64>,
    /// A limit of the spindle speed (rev/min) of this operation (G50 S with constant surface speed); the machine's limits hold besides it.
    pub rpm_limit: Option<f64>,
    /// How far from the stock the tool starts and rapids (mm).
    pub clearance: f64,
    /// How far it backs off after a pass (mm).
    pub retract: f64,
    /// `None`: automatic (an arc as large as fits, 1 mm).
    pub lead_in: Option<Lead>,
    pub lead_out: Option<Lead>,
    /// Pieces of the contour chain to work on (inclusive); `None`: all.
    pub contour: Option<(usize, usize)>,
    /// The face to turn to (Z, mm) for `Face`; `None`: the part's end face.
    pub face_z: Option<f64>,
}

impl TurnParams {
    pub fn new(kind: TurnKind, side: TurnSide) -> TurnParams {
        TurnParams {
            kind,
            side,
            direction: Dir::Forward,
            sections: Vec::new(),
            relief: Relief::FollowOffset,
            relief_offset: 3f64.to_radians(),
            strategy: RoughStrategy::Longitudinal,
            depth: None,
            allowance: if kind == TurnKind::Rough { 0.3 } else { 0.0 },
            allowance_axial: if kind == TurnKind::Rough { 0.3 } else { 0.0 },
            feed: None,
            speed: None,
            rpm_limit: None,
            clearance: 2.0,
            retract: 1.0,
            lead_in: None,
            lead_out: None,
            contour: None,
            face_z: None,
        }
    }
}

/// The stock, the part and the machine an operation works with.
#[derive(Clone, Debug)]
pub struct TurnRequest<'a> {
    /// The profile loops of `turn_profile`.
    pub part: &'a [Vec<ProfileSeg>],
    pub stock: Rect,
    /// The part of the stock's length (Z) that is free to cut (not held); `None`: all.
    pub free_z: Option<(f64, f64)>,
    /// The chuck holds the end of the stock with the greater Z.
    pub chuck_at_max_z: bool,
    pub tool: &'a Tool,
    /// The key of the workpiece material in the library.
    pub material: Option<&'a str>,
    pub machine: Option<&'a Machine>,
    pub params: TurnParams,
}

/// The planned operation.
#[derive(Clone, Debug)]
pub struct TurnPlan {
    /// The moves of the imaginary tip in `(X = r, Y = 0, Z = z)`; feeds in mm/rev.
    pub path: Toolpath,
    pub warnings: Vec<String>,
    pub cutting: TurnCutting,
    /// The depth of a pass used (mm).
    pub depth: f64,
    /// The levels of the roughing passes as radii or Z positions of the tip, as `[value; ..]`.
    pub levels: Vec<f64>,
    /// Number of cutting runs (a run is one way along the contour).
    pub runs: usize,
    /// Spans the insert could not follow.
    pub relief: Vec<ReliefNote>,
    /// The chain of the contour: its length and the pieces' lengths.
    pub chain_length: f64,
    /// The smallest diameter cut at feed (mm); the spindle speed at it is the highest.
    pub min_diameter: f64,
    /// Time at feed (minutes), from the spindle speed at the diameter of each move.
    pub minutes: f64,
}

#[derive(Clone, Copy, Debug)]
enum PMove {
    Rapid(Vec2),
    Feed(Vec2, f64),
    Arc { to: Vec2, center: Vec2, ccw: bool, feed: f64 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Entry {
    /// From the safe radius straight down.
    Vertical,
    /// Along the axis from the air in front of the stock.
    Front,
    /// Straight down to `y` (cleared by earlier passes), then at `feed` into the cut.
    Plunge { y: f64, feed: f64 },
    /// From the air in front of the stock to where the nose touches its front, then at `feed` to the start.
    FrontCut { feed: f64 },
}

struct Ctx<'a> {
    frame: Frame,
    shape: Shape,
    tool: &'a TurnTool,
    cut: TurnCutting,
    params: &'a TurnParams,
    rho: f64,
    /// The stock in the plane.
    sx: (f64, f64),
    y_top: f64,
    y_low: f64,
    /// Where the tool may cut along x: the stock less what is held.
    win: (f64, f64),
    /// The largest x of the nose centre: the held end of the stock, or (no hold set) 20 mm beyond its end.
    x_end: f64,
    y_safe: f64,
    moves: Vec<PMove>,
    pos: Option<Vec2>,
    warnings: Vec<String>,
    relief_notes: Vec<ReliefNote>,
    runs: usize,
    /// The distance the centre keeps from the part where it cuts (mm), for the gouge check.
    keep: f64,
    /// Lengths along the finished chain at the start of its pieces, where the part is grown by
    /// different radial and axial allowances (`shape` and the chain used are then the grown ones).
    orig_cum: Option<Vec<f64>>,
}

/// The parts of the stretches (checked every 0.1 mm) where `ok(x)` holds.
fn split_where(stretches: Vec<(f64, f64)>, ok: impl Fn(f64) -> bool) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for (a, b) in stretches {
        let n = (((b - a) / 0.1).ceil() as usize).clamp(1, 20000);
        let mut start: Option<f64> = None;
        for i in 0..=n {
            let x = a + (b - a) * i as f64 / n as f64;
            match (ok(x), start) {
                (true, None) => start = Some(x),
                (false, Some(s0)) => {
                    let prev = a + (b - a) * (i - 1) as f64 / n as f64;
                    out.push((s0, prev));
                    start = None;
                }
                _ => {}
            }
        }
        if let Some(s0) = start {
            out.push((s0, b));
        }
    }
    out
}

fn sorted(a: f64, b: f64) -> (f64, f64) {
    (a.min(b), a.max(b))
}

fn push_note(v: &mut Vec<String>, s: String) {
    if !v.contains(&s) {
        v.push(s);
    }
}

fn auto_lead() -> Lead {
    Lead { kind: LeadKind::Arc, size: 1.0, extension: 0.0 }
}

impl Ctx<'_> {
    /// The offset of `chain` by `d` as runs, with the lengths along the chain of the contour (where the
    /// allowance differs along and across the axis the chain is the grown one and its lengths are mapped back).
    fn offset(&self, chain: &crate::turn_geom::Chain, d: f64) -> Result<Vec<Vec<El>>> {
        let mut runs = offset_runs(&self.shape, chain, d)?;
        if let Some(orig) = &self.orig_cum {
            let to = chain.length();
            let from = orig.last().copied().unwrap_or(0.0);
            let same = orig.len() == chain.cum.len();
            let map = |s: f64| -> f64 {
                if same {
                    let j = chain.cum.iter().skip(1).position(|c| s <= *c + 1e-12).unwrap_or(chain.cum.len().saturating_sub(2));
                    let (c0, c1) = (chain.cum[j], chain.cum[j + 1]);
                    let f = if c1 > c0 { ((s - c0) / (c1 - c0)).clamp(0.0, 1.0) } else { 0.0 };
                    orig[j] + f * (orig[j + 1] - orig[j])
                } else if to > 0.0 {
                    s * from / to
                } else {
                    s
                }
            };
            for run in &mut runs {
                for el in run {
                    el.s0 = map(el.s0);
                    el.s1 = map(el.s1);
                }
            }
        }
        Ok(runs)
    }

    fn rapid(&mut self, to: Vec2) {
        if self.pos.is_some_and(|p| p.dist(to) < 1e-9) {
            return;
        }
        self.moves.push(PMove::Rapid(to));
        self.pos = Some(to);
    }

    fn feed(&mut self, to: Vec2, f: f64) {
        self.moves.push(PMove::Feed(to, f));
        self.pos = Some(to);
    }

    fn arc(&mut self, to: Vec2, center: Vec2, ccw: bool, f: f64) {
        self.moves.push(PMove::Arc { to, center, ccw, feed: f });
        self.pos = Some(to);
    }

    fn el_move(&mut self, el: &El, f: f64) {
        match el.piece {
            Piece::Line { b, .. } => self.feed(b, f),
            Piece::Arc { c, sweep, .. } => self.arc(el.piece.end(), c, sweep > 0.0, f),
        }
    }

    /// Single-axis rapids to `to`: up to the safe radius, across, then down.
    fn approach(&mut self, to: Vec2, entry: Entry) {
        let safe = self.y_safe;
        if let Some(p) = self.pos
            && p.y < safe - 1e-9
        {
            self.rapid(Vec2::new(p.x, safe));
        }
        let xe = match entry {
            Entry::Vertical | Entry::Plunge { .. } => to.x,
            // The insert's whole reach towards the chuck waits in front of the stock (a left-hand insert reaches much further than the nose).
            Entry::Front | Entry::FrontCut { .. } => (self.sx.0 - self.tool.wedge.forward_extent().max(self.rho) - self.params.clearance).min(to.x),
        };
        self.rapid(Vec2::new(xe, safe));
        if let Entry::Plunge { y, feed } = entry
            && y > to.y + 1e-9
        {
            self.rapid(Vec2::new(xe, y));
            self.feed(to, feed);
            return;
        }
        self.rapid(Vec2::new(xe, to.y));
        if let Entry::FrontCut { feed } = entry {
            let touch = (self.sx.0 - self.tool.wedge.forward_extent().max(self.rho) - 0.1).min(to.x);
            self.rapid(Vec2::new(touch, to.y));
            if to.x > touch + 1e-9 {
                self.feed(to, feed);
            }
            return;
        }
        self.rapid(to);
    }

    /// A run that starts inside the stock is not entered from above by a rapid: from the front when it
    /// starts near it, else down from the top of the stock at feed.
    fn auto_entry(&self, start: Vec2, entry: Entry, f: f64) -> Entry {
        let top = self.y_top + self.rho;
        if entry != Entry::Vertical || start.y >= top - 1e-6 || start.x > self.sx.1 + self.rho {
            return entry;
        }
        if start.x <= self.sx.0 + 3.0 * self.rho { Entry::FrontCut { feed: 0.5 * f } } else { Entry::Plunge { y: top, feed: 0.5 * f } }
    }

    /// Up to the safe radius.
    fn retract(&mut self) {
        if let Some(p) = self.pos
            && p.y < self.y_safe - 1e-9
        {
            self.rapid(Vec2::new(p.x, self.y_safe));
        }
    }

    /// The parts of the stretches at height `y` where the nose centre keeps its distance from the part
    /// (the path's ceiling does not see a wall the chain does not hold, such as the end of a tube).
    fn valid_stretches(&self, stretches: Vec<(f64, f64)>, y: f64) -> Vec<(f64, f64)> {
        split_where(stretches, |x| signed_dist(&self.shape, Vec2::new(x, y)) >= self.keep - 1e-6)
    }

    /// The parts of the stretches at height `y` where the insert's wedge, not only its nose, stays clear of the part
    /// (its trailing flank must not reach into a wall that faces the chuck, nor the leading one into a shoulder).
    fn wedge_stretches(&self, stretches: Vec<(f64, f64)>, y: f64) -> Vec<(f64, f64)> {
        split_where(stretches, |x| self.wedge_clear(Vec2::new(x, y)))
    }

    /// The height of the nose centre at `p.x` down to which the passes before have cleared the stock:
    /// where the centre was `prev_d` from the part, the top of the stock for the first pass.
    fn clear_y(&self, p: Vec2, prev_d: Option<f64>) -> f64 {
        let top = self.y_top + self.rho;
        let Some(d) = prev_d else { return top };
        let mut y = p.y;
        while y < top {
            if signed_dist(&self.shape, Vec2::new(p.x, y)) >= d - 1e-6 {
                // A little above, so the nose never grazes the surface the pass before left.
                return (y + 0.1).min(top);
            }
            y += 0.05;
        }
        top
    }

    /// Whether the nose centre may be at `q` on a lead or a link: clear of the part and, with the
    /// insert's limits followed, with the wedge free of it.
    fn allowed(&self, q: Vec2) -> bool {
        if q.x > self.x_end + 1e-6 || q.x < self.win.0 - self.params.clearance - 1e-6 {
            return false;
        }
        // The nose centre does not cross the turning axis (its tip may, by the corner radius).
        if (self.params.side == TurnSide::Outside && q.y < -1e-9) || (self.params.side == TurnSide::Inside && q.y > 1e-9) {
            return false;
        }
        if signed_dist(&self.shape, q) < self.keep - 1e-6 {
            return false;
        }
        self.wedge_clear(q)
    }

    /// Whether the insert's two cutting edges, as far as the check reaches ([`crate::turn_tool::REACH`]), stay clear of the part with
    /// the nose centre at `q` (always true where the insert's limits are ignored, and for a round insert).
    fn wedge_clear(&self, q: Vec2) -> bool {
        if self.params.relief == Relief::Ignore || self.tool.wedge.round {
            return true;
        }
        let w = &self.tool.wedge;
        let m = if self.params.relief == Relief::FollowOffset { self.params.relief_offset } else { 0.0 };
        let reach = w.edge.min(crate::turn_tool::REACH);
        for angle in [w.lo - m, w.hi + m] {
            let dir = Vec2::new(det::cos(angle), det::sin(angle));
            for k in 1..=8 {
                let p = q + dir * (reach * f64::from(k) / 8.0);
                if signed_dist(&self.shape, p) < self.rho - 1e-6 {
                    return false;
                }
            }
        }
        true
    }

    /// The nose centre's way along `elems` (already in the order of travel, each with its feed),
    /// with the leads.
    fn cut_run(&mut self, elems: &[(El, f64)], forward: bool, leads: bool, entry: Entry) -> Result<()> {
        let (Some((first_el, f0)), Some((last_el, f1))) = (elems.first(), elems.last()) else { return Ok(()) };
        let p0 = first_el.piece.start();
        let t0 = first_el.piece.tangent_at(0.0);
        let p1 = last_el.piece.end();
        let t1 = last_el.piece.tangent_at(1.0);
        // The air is on the left of the contour in order T, whichever way the tool travels.
        let side = |t: Vec2| if forward { t.perp() } else { -t.perp() };
        let (n0, n1) = (side(t0), side(t1));
        let allowed = |q: Vec2| self.allowed(q);
        let mut notes = Vec::new();
        let lead_in = self.params.lead_in.unwrap_or_else(auto_lead);
        let lead_out = self.params.lead_out.unwrap_or_else(auto_lead);
        let rho = self.rho;
        let entry_shape = if leads {
            fit_lead("lead-in", lead_in, false, rho, &allowed, |sc| lead_in_shape(lead_in, sc, p0, t0, n0, forward, false, rho), &mut notes)?
        } else {
            None
        };
        let exit_shape = if leads {
            fit_lead("lead-out", lead_out, false, rho, &allowed, |sc| lead_out_shape(lead_out, sc, p1, t1, n1, forward, false, rho), &mut notes)?
        } else {
            None
        };
        // Where no lead fits (at the axis, say) a short step square to the contour from the air side
        // stands in, so the tool never rapids onto the wall (or onto the rest the roughing left).
        let step_in = leads && entry_shape.is_none() && lead_in.kind != LeadKind::None && allowed(p0 + n0 * FALLBACK_STEP);
        let step_out = leads && exit_shape.is_none() && lead_out.kind != LeadKind::None && allowed(p1 + n1 * FALLBACK_STEP);
        for n in notes {
            push_note(&mut self.warnings, n);
        }
        let start = if step_in { p0 + n0 * FALLBACK_STEP } else { entry_shape.as_ref().map_or(p0, |s| s.start) };
        let entry = self.auto_entry(start, entry, *f0);
        self.approach(start, entry);
        if step_in {
            self.feed(p0, 0.5 * *f0);
        }
        if let Some(shape) = &entry_shape {
            for step in &shape.steps {
                match *step {
                    Step::Line(to) => self.feed(to, *f0),
                    Step::Arc { to, center, ccw } => self.arc(to, center, ccw, *f0),
                }
            }
        }
        for (el, f) in elems {
            self.el_move(el, *f);
        }
        if let Some(shape) = &exit_shape {
            for step in &shape.steps {
                match *step {
                    Step::Line(to) => self.feed(to, *f1),
                    Step::Arc { to, center, ccw } => self.arc(to, center, ccw, *f1),
                }
            }
        }
        if step_out {
            self.feed(p1 + n1 * FALLBACK_STEP, 0.5 * *f1);
        }
        self.retract();
        self.runs += 1;
        Ok(())
    }
}

/// How far the short step square to the contour reaches where no lead fits (mm).
const FALLBACK_STEP: f64 = 1.0;

/// A section's settings over a stretch of the chain.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Piece1 {
    s0: f64,
    s1: f64,
    dir: Option<Dir>,
    feed: Option<SectionFeed>,
}

fn norm(a: f64) -> f64 {
    let t = std::f64::consts::TAU;
    let r = (a + std::f64::consts::PI).rem_euclid(t) - std::f64::consts::PI;
    if r <= -std::f64::consts::PI + 1e-12 { std::f64::consts::PI } else { r }
}

fn in_angles(a: f64, from: f64, to: f64) -> bool {
    let (a, from, to) = (norm(a), norm(from), norm(to));
    if from <= to { a >= from - 1e-9 && a <= to + 1e-9 } else { a >= from - 1e-9 || a <= to + 1e-9 }
}

/// The lengths along the chain where the slope is in `from..=to`.
fn angle_stretches(chain: &crate::turn_geom::Chain, from: f64, to: f64) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::new();
    for (j, piece) in chain.pieces.iter().enumerate() {
        let psi0 = piece.tangent_at(0.0).angle();
        let dpsi = match *piece {
            Piece::Arc { sweep, .. } => sweep,
            Piece::Line { .. } => 0.0,
        };
        let mut cuts = vec![0.0, 1.0];
        if dpsi.abs() > 1e-12 {
            for b in [from, to] {
                for m in -3..=3 {
                    let t = (b + f64::from(m) * std::f64::consts::TAU - psi0) / dpsi;
                    if t > 1e-9 && t < 1.0 - 1e-9 {
                        cuts.push(t);
                    }
                }
            }
        }
        cuts.sort_by(f64::total_cmp);
        for w in cuts.windows(2) {
            if w[1] - w[0] < 1e-12 {
                continue;
            }
            if in_angles(psi0 + dpsi * 0.5 * (w[0] + w[1]), from, to) {
                let (s0, s1) = (chain.cum[j] + w[0] * piece.length(), chain.cum[j] + w[1] * piece.length());
                match out.last_mut() {
                    Some(l) if (l.1 - s0).abs() < 1e-9 => l.1 = s1,
                    _ => out.push((s0, s1)),
                }
            }
        }
    }
    out
}

/// The sections as stretches of the chain that cover it, each with what they set; two sections that
/// set the same thing differently over the same length are a contradiction.
fn resolve_sections(chain: &crate::turn_geom::Chain, sections: &[Section]) -> Result<Vec<Piece1>> {
    let total = chain.length();
    let mut spans: Vec<(f64, f64, usize)> = Vec::new();
    for (i, sec) in sections.iter().enumerate() {
        match sec.range {
            SectionRange::Length { from, to } => {
                if !(from.is_finite() && to.is_finite()) || to < from {
                    return invalid(format!("section {}: `to` must not be below `from`", i + 1));
                }
                if from > total + 1e-9 {
                    return invalid(format!("section {}: it starts at {from} mm, the contour is {total:.3} mm long", i + 1));
                }
                spans.push((from.max(0.0), to.min(total), i));
            }
            SectionRange::Pieces { from, to } => {
                if from > to || to >= chain.pieces.len() {
                    return invalid(format!(
                        "section {}: the contour has {} pieces (0 to {})",
                        i + 1,
                        chain.pieces.len(),
                        chain.pieces.len().saturating_sub(1)
                    ));
                }
                spans.push((chain.cum[from], chain.cum[to + 1], i));
            }
            SectionRange::Angle { from, to } => {
                if !(from.is_finite() && to.is_finite()) {
                    return invalid(format!("section {}: the angles must be numbers", i + 1));
                }
                for (a, b) in angle_stretches(chain, from, to) {
                    spans.push((a, b, i));
                }
            }
        }
    }
    let mut cuts = vec![0.0, total];
    for (a, b, _) in &spans {
        cuts.push(*a);
        cuts.push(*b);
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let mut out: Vec<Piece1> = Vec::new();
    for w in cuts.windows(2) {
        let mid = 0.5 * (w[0] + w[1]);
        let mut dir: Option<(Dir, usize)> = None;
        let mut feed: Option<(SectionFeed, usize)> = None;
        for (a, b, i) in &spans {
            if mid > *a && mid < *b {
                let sec = &sections[*i];
                if let Some(d) = sec.direction {
                    if let Some((prev, j)) = dir
                        && prev != d
                    {
                        return invalid(format!(
                            "sections {} and {} overlap at {:.3} to {:.3} mm and give the direction both ways",
                            j + 1,
                            i + 1,
                            w[0],
                            w[1]
                        ));
                    }
                    dir = Some((d, *i));
                }
                if let Some(f) = sec.feed {
                    if let Some((prev, j)) = feed
                        && prev != f
                    {
                        return invalid(format!(
                            "sections {} and {} overlap at {:.3} to {:.3} mm and give the feed differently",
                            j + 1,
                            i + 1,
                            w[0],
                            w[1]
                        ));
                    }
                    feed = Some((f, *i));
                }
            }
        }
        let piece = Piece1 { s0: w[0], s1: w[1], dir: dir.map(|d| d.0), feed: feed.map(|f| f.0) };
        match out.last_mut() {
            Some(l) if l.dir == piece.dir && l.feed == piece.feed => l.s1 = piece.s1,
            _ => out.push(piece),
        }
    }
    Ok(out)
}

fn setting_at(set: &[Piece1], s: f64) -> Piece1 {
    set.iter()
        .find(|p| s >= p.s0 - 1e-9 && s <= p.s1 + 1e-9 && (s < p.s1 - 1e-9 || p.s1 >= set.last().map_or(0.0, |l| l.s1) - 1e-9))
        .copied()
        .unwrap_or(Piece1 { s0: s, s1: s, dir: None, feed: None })
}

/// Splits the elements of a run where the settings change, with the setting of each.
fn split_by_sections(run: &[El], set: &[Piece1]) -> Vec<(El, Piece1)> {
    let mut out = Vec::new();
    for el in run {
        let (s0, s1) = (el.s0, el.s1);
        let mut cuts = vec![0.0, 1.0];
        if (s1 - s0).abs() > 1e-9 {
            for p in set {
                for b in [p.s0, p.s1] {
                    let t = (b - s0) / (s1 - s0);
                    if t > 1e-9 && t < 1.0 - 1e-9 {
                        cuts.push(t);
                    }
                }
            }
        }
        cuts.sort_by(f64::total_cmp);
        for w in cuts.windows(2) {
            if el.piece.length() * (w[1] - w[0]) < EPS {
                continue;
            }
            let sub = el.sub(w[0], w[1]);
            let mid = 0.5 * (sub.s0 + sub.s1);
            out.push((sub, setting_at(set, mid)));
        }
    }
    out
}

fn chain_feed(set: Option<SectionFeed>, base: f64) -> f64 {
    match set {
        None => base,
        Some(SectionFeed::Absolute(v)) => v,
        Some(SectionFeed::Percent(p)) => base * p / 100.0,
    }
}

/// Runs of the finishing path as the cutting runs of the directions: each is `(elements in the order
/// of travel with their feeds, forward)`.
fn directed_runs(runs: &[Vec<El>], set: &[Piece1], default: Dir, base_feed: f64) -> Vec<(Vec<(El, f64)>, bool)> {
    let mut out: Vec<(Vec<(El, f64)>, bool)> = Vec::new();
    for run in runs {
        let mut group: Vec<(El, f64)> = Vec::new();
        let mut dir = default;
        let flush = |group: &mut Vec<(El, f64)>, dir: Dir, out: &mut Vec<(Vec<(El, f64)>, bool)>| {
            if group.is_empty() {
                return;
            }
            let mut g = std::mem::take(group);
            let forward = dir == Dir::Forward;
            if !forward {
                g = g.into_iter().rev().map(|(e, f)| (e.reversed(), f)).collect();
            }
            out.push((g, forward));
        };
        for (el, setting) in split_by_sections(run, set) {
            let d = setting.dir.unwrap_or(default);
            if !group.is_empty() && d != dir {
                flush(&mut group, dir, &mut out);
            }
            dir = d;
            group.push((el, chain_feed(setting.feed, base_feed)));
        }
        flush(&mut group, dir, &mut out);
    }
    out
}

fn y_extremes(run: &[El]) -> f64 {
    let mut y = f64::INFINITY;
    for el in run {
        y = y.min(el.piece.start().y).min(el.piece.end().y);
        if let Piece::Arc { c, r, a0, sweep } = el.piece {
            let has = |ang: f64| {
                let d = if sweep >= 0.0 { crate::piece::wrap(ang - a0) } else { crate::piece::wrap(a0 - ang) };
                d <= sweep.abs()
            };
            if has(-std::f64::consts::FRAC_PI_2) {
                y = y.min(c.y - r);
            }
        }
    }
    y
}

/// The highest `y` of the path at `x` (`-inf` where it does not reach).
fn ceiling(run: &[El], x: f64) -> f64 {
    let mut best = f64::NEG_INFINITY;
    for el in run {
        match el.piece {
            Piece::Line { a, b } => {
                let (lo, hi) = sorted(a.x, b.x);
                if x < lo - 1e-9 || x > hi + 1e-9 {
                    continue;
                }
                if hi - lo < 1e-9 {
                    best = best.max(a.y.max(b.y));
                } else {
                    best = best.max(a.y + (b.y - a.y) * (x - a.x) / (b.x - a.x));
                }
            }
            Piece::Arc { c, r, a0, sweep } => {
                let dx = x - c.x;
                if dx.abs() > r + 1e-9 {
                    continue;
                }
                let h = det::sqrt((r * r - dx * dx).max(0.0));
                for y in [c.y + h, c.y - h] {
                    let ang = (Vec2::new(x, y) - c).angle();
                    let d = if sweep >= 0.0 { crate::piece::wrap(ang - a0) } else { crate::piece::wrap(a0 - ang) };
                    if d <= sweep.abs() + 1e-9 {
                        best = best.max(y);
                    }
                }
            }
        }
    }
    best
}

/// The `x` where the horizontal line at `y` meets the path.
fn crossings(run: &[El], y: f64, out: &mut Vec<f64>) {
    let line = Piece::Line { a: Vec2::new(-1.0e5, y), b: Vec2::new(1.0e5, y) };
    for el in run {
        let mut hits = Vec::new();
        line.intersections(&el.piece, &mut hits);
        for (t, _) in hits {
            out.push(-1.0e5 + 2.0e5 * t);
        }
    }
}

/// The stretches of `lo..hi` where the path stays below `y`.
fn free_stretches(run: &[El], y: f64, lo: f64, hi: f64) -> Vec<(f64, f64)> {
    let mut cuts = vec![lo, hi];
    for el in run {
        for x in [el.piece.start().x, el.piece.end().x] {
            cuts.push(x);
        }
    }
    crossings(run, y, &mut cuts);
    cuts.retain(|x| *x >= lo - 1e-12 && *x <= hi + 1e-12);
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let mut out: Vec<(f64, f64)> = Vec::new();
    for w in cuts.windows(2) {
        let mid = 0.5 * (w[0] + w[1]);
        if ceiling(run, mid) <= y + 1e-7 {
            match out.last_mut() {
                Some(l) if (l.1 - w[0]).abs() < 1e-9 => l.1 = w[1],
                _ => out.push((w[0], w[1])),
            }
        }
    }
    out
}

/// The path clipped to one side of a line: the parts with `inside(p) >= 0`.
fn clip(runs: Vec<Vec<El>>, a: Vec2, b: Vec2, inside: &dyn Fn(Vec2) -> f64) -> Vec<Vec<El>> {
    let line = Piece::Line { a: a + (a - b).normalized().unwrap_or_default() * 1.0e5, b: b + (b - a).normalized().unwrap_or_default() * 1.0e5 };
    let mut out = Vec::new();
    for run in runs {
        let mut cur: Vec<El> = Vec::new();
        for el in run {
            let mut hits = Vec::new();
            line.intersections(&el.piece, &mut hits);
            let mut cuts = vec![0.0, 1.0];
            cuts.extend(hits.into_iter().map(|(_, u)| u).filter(|u| *u > 1e-9 && *u < 1.0 - 1e-9));
            cuts.sort_by(f64::total_cmp);
            cuts.dedup_by(|x, y| (*x - *y).abs() < 1e-9);
            for w in cuts.windows(2) {
                let sub = el.sub(w[0], w[1]);
                if sub.piece.length() < EPS {
                    continue;
                }
                if inside(sub.piece.point_at(0.5)) >= -1e-9 {
                    cur.push(sub);
                } else if !cur.is_empty() {
                    out.push(std::mem::take(&mut cur));
                }
            }
        }
        if !cur.is_empty() {
            out.push(cur);
        }
    }
    out
}

/// The part of the profile of a face: a block from `x_f` on.
fn face_part(x_f: f64, y_lo: f64, y_hi: f64) -> Shape {
    let (x1, big) = (x_f + 1.0e4, 1.0e4);
    let (y0, y1) = (y_lo.min(0.0) - big, y_hi + big);
    let pts = [Vec2::new(x_f, y0), Vec2::new(x1, y0), Vec2::new(x1, y1), Vec2::new(x_f, y1)];
    let lp: Vec<Piece> = (0..4).map(|i| Piece::Line { a: pts[i], b: pts[(i + 1) % 4] }).collect();
    Shape::from_loops(vec![lp])
}

/// Plans a turning operation.
///
/// # Errors
/// A tool that cannot do it, missing cutting data, a part without a contour on that side, sections
/// that contradict each other, or a path that fails its own safety check.
pub fn plan(req: &TurnRequest) -> Result<TurnPlan> {
    let params = &req.params;
    if !(params.clearance >= 0.0 && params.clearance <= 1.0e4 && params.retract >= 0.0 && params.retract <= 1.0e4)
        || !params.allowance.is_finite()
        || !params.allowance_axial.is_finite()
        || params.allowance < 0.0
        || params.allowance_axial < 0.0
    {
        return invalid("the clearance, the retract distance and the allowances must be 0 or more");
    }
    if params.depth.is_some_and(|d| !(d > 0.0 && d.is_finite())) {
        return invalid("the depth of a pass must be above 0");
    }
    if !(0.0..=0.5).contains(&params.relief_offset) {
        return invalid("the relief offset is 0 to 28 degrees");
    }
    if !req.stock.is_valid() {
        return invalid("the stock is not valid");
    }
    let tt = turn_tool(req.tool, params.side)?;
    let finishing = params.kind != TurnKind::Rough;
    let cut = cutting(
        req.tool,
        &tt.wedge,
        req.material,
        finishing,
        &TypedCutting { speed: params.speed, feed: params.feed, rpm_limit: params.rpm_limit },
        req.machine,
    )?;
    let frame = Frame::new(params.side, req.chuck_at_max_z);
    let part = PartPlane::new(&frame, req.part);
    let shape = part.shape()?;
    let z = |v: f64| frame.cz * v;
    let sx = sorted(z(req.stock.z0), z(req.stock.z1));
    let win = match req.free_z {
        Some((a, b)) => {
            let f = sorted(z(a), z(b));
            (f.0.max(sx.0), f.1.min(sx.1))
        }
        None => sx,
    };
    if !(win.1 - win.0 > 1e-6) {
        return invalid("the holder takes hold of the whole stock: nothing is left to cut");
    }
    let (y_top, y_low) = match params.side {
        TurnSide::Outside => (req.stock.r1, req.stock.r0),
        TurnSide::Inside => (-req.stock.r0, -req.stock.r1),
    };
    if params.side == TurnSide::Inside && req.stock.r0 <= 0.0 {
        return invalid("boring needs a hole in the stock: give the stock an inner diameter (or drill first)");
    }
    let rho = tt.wedge.rho;
    // The nose is `clearance` away from the stock at the safe radius: its centre a corner radius further.
    let y_safe = if params.side == TurnSide::Outside { y_top + rho + params.clearance } else { (y_top + rho + params.clearance).min(-0.2) };
    let mut ctx = Ctx {
        frame,
        shape,
        tool: &tt,
        cut,
        params,
        rho,
        sx,
        y_top,
        y_low,
        win,
        x_end: if req.free_z.is_some() && win.1 < sx.1 - 1e-9 {
            win.1 - tt.wedge.forward_extent() - HELD_GAP
        } else if req.free_z.is_some() {
            win.1
        } else {
            win.1 + 20.0
        },
        y_safe,
        moves: Vec::new(),
        pos: None,
        warnings: tt.notes.clone(),
        relief_notes: Vec::new(),
        runs: 0,
        keep: rho,
        orig_cum: None,
    };
    for n in ctx.cut.notes.clone() {
        push_note(&mut ctx.warnings, n);
    }
    if tt.wedge.hand == crate::turning::Hand::Left && req.free_z.is_some() {
        push_note(&mut ctx.warnings, "a left-hand tool's holder lies on the chuck side of the nose: it is not checked here against the jaws and the stock (machining.turn.simulate shows collisions)".to_owned());
    }
    let forward_first = params.direction == Dir::Forward;
    // The tool's natural direction and the depth of a pass.
    let natural = ctx.tool.wedge.natural_forward();
    if forward_first != natural && !ctx.tool.wedge.round {
        push_note(
            &mut ctx.warnings,
            format!(
                "tool {} is {}-hand: {} is against its natural direction, the {}° edge leads (the {}° edge in its own direction)",
                req.tool.number,
                match ctx.tool.wedge.hand {
                    crate::turning::Hand::Right => "right",
                    crate::turning::Hand::Left => "left",
                    crate::turning::Hand::Neutral => "neutral",
                },
                if forward_first { "forward" } else { "backward" },
                (ctx.tool.wedge.lead(forward_first).to_degrees() * 10.0).round() / 10.0,
                (ctx.tool.wedge.lead(natural).to_degrees() * 10.0).round() / 10.0
            ),
        );
    }
    if let Some(c) = ctx.tool.wedge.clearance
        && c <= 0.0
        && params.relief_offset <= 0.0
        && params.relief != Relief::Ignore
    {
        push_note(&mut ctx.warnings, format!("tool {}: the insert has no clearance angle (an N insert): use a relief offset", req.tool.number));
    }
    let auto_depth = max_depth(&tt, forward_first).map(|d| d * SAFETY);
    let depth = match (params.depth, auto_depth) {
        (Some(d), Some(a)) => {
            if d > a / SAFETY + 1e-9 {
                push_note(
                    &mut ctx.warnings,
                    format!(
                        "the depth {d:.3} mm is more than the insert's estimated deepest cut {:.3} mm (a rule of thumb: check the maker's value)",
                        a / SAFETY
                    ),
                );
            }
            d
        }
        (Some(d), None) => d,
        (None, Some(a)) => a,
        (None, None) => return invalid("the depth of a pass is unknown: give `depth` (the insert has no size to work it out from)"),
    };
    let mut levels = Vec::new();
    let mut chain_length = 0.0;
    match params.kind {
        TurnKind::Finish | TurnKind::Rough => {
            let mut chain = part.chain(params.side, params.contour)?;
            if req.free_z.is_some() {
                chain.trim_held(ctx.win.1);
            }
            chain_length = chain.length();
            let set = resolve_sections(&chain, &params.sections)?;
            let base = ctx.cut.feed;
            let (a_rad, a_ax) = (params.allowance, params.allowance_axial);
            // Radial allowance on the cylinders, axial on the plane faces: the part grown by them and the
            // path at the corner radius from that; where both are equal, the plain offset by their sum.
            let d_path = if (a_rad - a_ax).abs() > 1e-9 {
                let grown = part.with_allowance(a_rad, a_ax);
                ctx.shape = grown.shape()?;
                let mut chain2 = grown.chain(params.side, params.contour)?;
                if req.free_z.is_some() {
                    chain2.trim_held(ctx.win.1);
                }
                ctx.orig_cum = Some(chain.cum.clone());
                chain = chain2;
                rho
            } else {
                rho + a_rad
            };
            ctx.keep = d_path.max(rho);
            let raw = ctx.offset(&chain, d_path)?;
            let mut runs: Vec<Vec<El>> = Vec::new();
            for run in &raw {
                let (path, notes) = relieve(run, &ctx.tool.wedge, params.relief, params.relief_offset);
                ctx.relief_notes.extend(notes);
                if !path.is_empty() {
                    runs.push(path);
                }
            }
            if req.free_z.is_some() && ctx.x_end < win.1 - 1e-9 {
                // The insert keeps its distance from the held end: the path stops there, what is left is rest.
                let x_end = ctx.x_end;
                let reach = runs.iter().flatten().flat_map(|e| [e.piece.start().x, e.piece.end().x]).fold(f64::NEG_INFINITY, f64::max);
                if reach > x_end + 1e-6 {
                    runs = clip(runs, Vec2::new(x_end, 0.0), Vec2::new(x_end, 1.0), &|p| x_end - p.x);
                    push_note(
                        &mut ctx.warnings,
                        format!(
                            "the last {:.2} mm of the contour before the held end are not cut: the insert reaches {:.2} mm towards the chuck and keeps {HELD_GAP} mm from it",
                            reach - x_end,
                            tt.wedge.forward_extent()
                        ),
                    );
                }
            }
            if runs.is_empty() {
                return invalid("the contour has no path: it may be narrower than the tool's corner radius");
            }
            if runs.len() > 1 {
                push_note(
                    &mut ctx.warnings,
                    format!("the path of the contour breaks into {} parts: a feature of it is narrower than the corner radius allows", runs.len()),
                );
            }
            for n in &ctx.relief_notes {
                let what = match n.kind {
                    crate::turn_relief::Kind::Ahead => "rises more steeply than the leading edge allows",
                    crate::turn_relief::Kind::Behind => "falls away more steeply than the trailing edge allows",
                };
                push_note(
                    &mut ctx.warnings,
                    if params.relief == Relief::Ignore {
                        format!(
                            "the insert violates the contour {:.1}° beyond its limit at {:.2} to {:.2} mm along the contour: it {what}",
                            n.amount, n.s0, n.s1
                        )
                    } else {
                        format!(
                            "rest material at {:.2} to {:.2} mm along the contour: the contour {what} ({:.1}° beyond); the path follows the insert's limit for {:.2} mm",
                            n.s0, n.s1, n.amount, n.line
                        )
                    },
                );
            }
            if params.kind == TurnKind::Rough && params.strategy == RoughStrategy::Longitudinal && !params.sections.is_empty() {
                push_note(&mut ctx.warnings, "the sections set the feed and direction of the contour-parallel passes and of the finishing pass only: the longitudinal cuts run at one feed, one way".to_owned());
            }
            if params.kind == TurnKind::Finish {
                finishing_pass(&mut ctx, &runs, &set, base, true)?;
            } else {
                rough(&mut ctx, &chain, &runs, &set, base, depth, &mut levels)?;
            }
        }
        TurnKind::Face => {
            if !params.sections.is_empty() {
                push_note(&mut ctx.warnings, "facing has no contour to cut in sections: the sections are not used".to_owned());
            }
            face(&mut ctx, &part, depth, &mut levels)?
        }
    }
    // The tool leaves at the safe radius.
    ctx.retract();
    finish_plan(ctx, depth, levels, chain_length)
}

fn finishing_pass(ctx: &mut Ctx, runs: &[Vec<El>], set: &[Piece1], base: f64, leads: bool) -> Result<()> {
    let directed = directed_runs(runs, set, ctx.params.direction, base);
    let first = directed.first().map(|d| d.0.first().map(|e| e.0.piece.start())).unwrap_or(None);
    if let Some(p) = first {
        // The path starts inside the stock where the area above it is assumed cleared by the roughing before.
        if p.y < ctx.y_top - 1e-6 && p.x > ctx.sx.0 + 1e-6 && p.x < ctx.sx.1 - 1e-6 {
            push_note(&mut ctx.warnings, "the path starts inside the stock: the area above it must be cleared by a roughing operation before".into());
        }
    }
    for (elems, forward) in &directed {
        ctx.cut_run(elems, *forward, leads, Entry::Vertical)?;
    }
    Ok(())
}

fn rough(
    ctx: &mut Ctx,
    chain: &crate::turn_geom::Chain,
    runs: &[Vec<El>],
    set: &[Piece1],
    base: f64,
    depth: f64,
    levels: &mut Vec<f64>,
) -> Result<()> {
    let forward = ctx.params.direction == Dir::Forward;
    let all: Vec<El> = runs.iter().flatten().copied().collect();
    let rho = ctx.rho;
    // The surface the nose leaves is `rho` below its centre: the passes are equal in it.
    let y_bot = (runs.iter().map(|r| y_extremes(r)).fold(f64::INFINITY, f64::min) - rho).max(ctx.y_low);
    if !(y_bot < ctx.y_top - 1e-6) {
        push_note(&mut ctx.warnings, "there is nothing to rough: the stock does not reach above the path".into());
        return finishing_pass(ctx, runs, set, base, true);
    }
    let n = ((ctx.y_top - y_bot) / depth - 1e-9).ceil().max(1.0) as usize;
    let step = (ctx.y_top - y_bot) / n as f64;
    // The furthest x the path of the contour reaches: the part's end towards the chuck.
    let chain_end = all.iter().flat_map(|e| [e.piece.start().x, e.piece.end().x]).fold(f64::NEG_INFINITY, f64::max);
    let plunge = 0.5 * base;
    // The nose centre where the insert (its reach towards the chuck: the nose, for a right-hand tool) just touches the front of the stock.
    let lo = ctx.win.0 - ctx.tool.wedge.forward_extent().max(rho);
    // And as far as the nose still touches the stock at its end.
    let hi = (ctx.sx.1 + rho).min(ctx.x_end);
    match ctx.params.strategy {
        RoughStrategy::Longitudinal => {
            let back = ctx.params.retract.max(0.1);
            for k in 1..=n {
                let surface = ctx.y_top - step * k as f64;
                levels.push(if ctx.params.side == TurnSide::Outside { surface } else { -surface });
                let y = surface + rho;
                // Where the pass before cut (its centre line): the nose touches the top of the stock for the first.
                let prev = ctx.y_top - step * (k - 1) as f64 + rho;
                let mut stretches = ctx.valid_stretches(free_stretches(&all, y, lo, hi), y);
                // Beyond the end of the part the way is free down to the axis: there the insert's trailing flank would
                // cut into the end face the nose has just passed (and the leading one into a shoulder), so the pass stops short.
                let full: f64 = stretches.iter().map(|(a, b)| b - a).sum();
                stretches = ctx.wedge_stretches(stretches, y);
                let kept: f64 = stretches.iter().map(|(a, b)| b - a).sum();
                if full - kept > 0.15 {
                    push_note(&mut ctx.warnings, "roughing stops short where the insert's cutting edges would reach into the part: that rest is left (a wall that faces the chuck needs a tool of the other hand)".to_owned());
                }
                // A stretch that begins beyond the end of the stock takes nothing off.
                stretches.retain(|(a, b)| b - a > 1e-6 && *a < ctx.sx.1 - 1e-6);
                // Stock beyond the end of the part (towards the chuck) is not turned down to the axis: that is for parting off,
                // and the holder would stand over the uncut stock next to the part while the nose is there.
                if chain_end.is_finite() && stretches.iter().any(|(a, _)| *a >= chain_end - 1e-6) {
                    stretches.retain(|(a, _)| *a < chain_end - 1e-6);
                    push_note(
                        &mut ctx.warnings,
                        "stock beyond the end of the part (towards the chuck) is left for parting off: roughing stops at the part's end".to_owned(),
                    );
                }
                if !forward {
                    stretches.reverse();
                }
                for (a, b) in stretches {
                    let (from, to) = if forward { (a, b) } else { (b, a) };
                    // In from the air at the front of the stock, else down into the channel of the pass before.
                    let air = forward && (from - lo).abs() < 1e-6;
                    ctx.approach(Vec2::new(from, y), if air { Entry::Front } else { Entry::Plunge { y: prev, feed: plunge } });
                    ctx.feed(Vec2::new(to, y), base);
                    // Back off along the channel just cut, then up.
                    let sign = if forward { -1.0 } else { 1.0 };
                    ctx.rapid(Vec2::new(to + sign * back, y));
                }
                ctx.retract();
            }
            // The steps are taken off along the path itself.
            finishing_pass(ctx, runs, set, base, true)?;
        }
        RoughStrategy::ContourParallel => {
            let base_d = ctx.keep;
            let top = ctx.y_top + rho;
            let (x0, x1, y_low) = (lo, hi, ctx.y_low);
            let mut prev_d: Option<f64> = None;
            for k in (1..=n).rev() {
                let d = base_d + step * k as f64;
                levels.push(step * k as f64);
                let shifted = ctx.offset(chain, d)?;
                let mut parts: Vec<Vec<El>> = Vec::new();
                for r in &shifted {
                    let (relieved, _) = relieve(r, &ctx.tool.wedge, ctx.params.relief, ctx.params.relief_offset);
                    parts.push(relieved);
                }
                let parts = clip(parts, Vec2::new(0.0, top), Vec2::new(1.0, top), &|p| top - p.y);
                let parts = clip(parts, Vec2::new(x0, 0.0), Vec2::new(x0, 1.0), &|p| p.x - x0);
                let parts = clip(parts, Vec2::new(x1, 0.0), Vec2::new(x1, 1.0), &|p| x1 - p.x);
                let parts = clip(parts, Vec2::new(0.0, y_low), Vec2::new(1.0, y_low), &|p| p.y - y_low);
                let directed = directed_runs(&parts, set, ctx.params.direction, base);
                for (elems, fwd) in directed {
                    let Some(p) = elems.first().map(|e| e.0.piece.start()) else { continue };
                    let entry = if p.y >= top - 1e-6 {
                        Entry::Vertical
                    } else if (p.x - x0).abs() < 1e-6 {
                        Entry::Front
                    } else {
                        Entry::Plunge { y: ctx.clear_y(p, prev_d), feed: plunge }
                    };
                    ctx.cut_run(&elems, fwd, false, entry)?;
                }
                prev_d = Some(d);
            }
            finishing_pass(ctx, runs, set, base, true)?;
        }
    }
    Ok(())
}

/// How far in front of a face the nose waits before it goes in (mm).
const FACE_GAP: f64 = 0.1;
/// The distance the insert keeps from the held end of the stock (mm), on top of its own reach towards the chuck.
const HELD_GAP: f64 = 0.1;

fn face(ctx: &mut Ctx, part: &PartPlane, depth: f64, levels: &mut Vec<f64>) -> Result<()> {
    let params = ctx.params;
    let frame = ctx.frame;
    // The face of the part: its end on the side away from the chuck (the least x).
    let x_f = match params.face_z {
        Some(z) => frame.cz * z,
        None => {
            let mut x = f64::INFINITY;
            for lp in &part.loops {
                for (p, _) in lp {
                    x = x.min(p.start().x).min(p.end().x);
                }
            }
            if !x.is_finite() {
                return invalid("the part has no end face to turn to");
            }
            x
        }
    };
    let x0 = ctx.sx.0;
    let allow = params.allowance_axial;
    if x_f <= x0 + 1e-6 {
        push_note(&mut ctx.warnings, "there is nothing to face: the stock does not reach beyond the face".into());
        return Ok(());
    }
    let rho = ctx.rho;
    // How far the insert reaches towards the chuck from the nose centre: more than the nose for a left-hand tool.
    let fwd = ctx.tool.wedge.forward_extent().max(rho);
    let inside = params.side == TurnSide::Inside;
    let mut from_air = params.direction == Dir::Forward;
    if inside && !from_air {
        push_note(&mut ctx.warnings, "a boring bar faces from the bore outwards only: the direction backward is not used".into());
        from_air = true;
    }
    // The nose centre runs between the rim or the axis side (`y_low`) and just above the stock (`y_air`).
    // The nose goes past the end of its way (the axis, the rim), or the edge that leans from the face
    // leaves a cone of `slab * tan(lean)` there (the last slab is at most one depth).
    let wedge = ctx.tool.wedge;
    let lean = if wedge.round || wedge.hi <= std::f64::consts::FRAC_PI_2 { 0.0 } else { (std::f64::consts::PI - wedge.hi).max(0.0) };
    let over = (depth * det::sin(lean) / det::cos(lean)).min(rho) + 0.05;
    let (y_low, y_air) = (ctx.y_low - over, ctx.y_top + rho + 0.05);
    let f = ctx.cut.feed;
    ctx.keep = rho;
    // The levels of the roughing passes in the face's x: the last leaves `allow` on the face, the face itself is the last pass.
    let travel = x_f - x0;
    let rough_travel = if allow > 1e-9 { travel - allow } else { travel };
    let n_rough =
        if allow > 1e-9 { (rough_travel / depth - 1e-9).ceil().max(0.0) as usize } else { ((travel / depth - 1e-9).ceil().max(1.0) as usize) - 1 };
    let m = if allow > 1e-9 { n_rough.max(1) } else { n_rough + 1 };
    let mut x_prev = x0;
    for k in 1..=n_rough {
        let x_k = if allow > 1e-9 { x0 + rough_travel * k as f64 / m as f64 } else { x0 + travel * k as f64 / m as f64 };
        levels.push(frame.cz * x_k);
        face_pass(ctx, x_prev, x_k - fwd, y_low, y_air, from_air, f);
        x_prev = x_k;
    }
    levels.push(frame.cz * x_f);
    // The last pass along the face, with the insert's limits: the wall rises 90° in order T.
    let xc = x_f - rho;
    ctx.shape = face_part(x_f, y_low, ctx.y_top);
    let wall = vec![El { piece: Piece::Line { a: Vec2::new(xc, y_low), b: Vec2::new(xc, y_air) }, s0: 0.0, s1: y_air - y_low }];
    let (path, notes) = relieve(&wall, &ctx.tool.wedge, params.relief, params.relief_offset);
    for n in &notes {
        push_note(
            &mut ctx.warnings,
            if params.relief == Relief::Ignore {
                format!("the insert violates the face {:.1}° beyond its limit: the leading edge leans less than the wall", n.amount)
            } else {
                format!(
                    "rest material on the face: the leading edge leans {:.1}° less than the face; the path tilts by that, {:.2} mm of rest at the centre",
                    n.amount, n.line
                )
            },
        );
    }
    ctx.relief_notes.extend(notes);
    let elems: Vec<El> = if from_air { path.iter().rev().map(El::reversed).collect() } else { path.clone() };
    let Some(first) = elems.first() else { return Ok(()) };
    let p = first.piece.start();
    ctx.retract();
    if from_air {
        ctx.rapid(Vec2::new(p.x, ctx.y_safe));
        ctx.rapid(p);
    } else {
        // In at the axis in front of the face the passes before left, then into the face.
        let gate = Vec2::new(x_prev - fwd - FACE_GAP, p.y);
        ctx.rapid(Vec2::new(gate.x, ctx.y_safe));
        ctx.rapid(gate);
        ctx.feed(p, 0.5 * f);
    }
    for el in &elems {
        ctx.el_move(el, f);
    }
    // Off the face and up.
    if let Some(end) = ctx.pos {
        ctx.rapid(Vec2::new(end.x - ctx.params.retract.max(0.1), end.y));
    }
    ctx.retract();
    ctx.runs += 1;
    Ok(())
}

/// One roughing pass of a face at the nose centre `xc`: from the air side inwards or from the
/// inner side outwards; `x_prev` is the face the pass before left.
fn face_pass(ctx: &mut Ctx, x_prev: f64, xc: f64, y_low: f64, y_air: f64, from_air: bool, f: f64) {
    let back = ctx.params.retract.max(0.1);
    ctx.retract();
    let safe = ctx.y_safe;
    if from_air {
        ctx.rapid(Vec2::new(xc, safe));
        ctx.rapid(Vec2::new(xc, y_air));
        ctx.feed(Vec2::new(xc, y_low), f);
        ctx.rapid(Vec2::new(xc - back, y_low));
    } else {
        let gate = x_prev - ctx.tool.wedge.forward_extent().max(ctx.rho) - FACE_GAP;
        ctx.rapid(Vec2::new(gate, safe));
        ctx.rapid(Vec2::new(gate, y_low));
        ctx.feed(Vec2::new(xc, y_low), 0.5 * f);
        ctx.feed(Vec2::new(xc, y_air), f);
        ctx.rapid(Vec2::new(xc - back, y_air));
    }
    ctx.retract();
    ctx.runs += 1;
}

/// Writes the plan: checks it, moves the centre to the imaginary tip and into work coordinates.
fn finish_plan(ctx: Ctx, depth: f64, levels: Vec<f64>, chain_length: f64) -> Result<TurnPlan> {
    let Ctx { frame, shape, tool, cut, params, rho, x_end, moves, mut warnings, relief_notes, runs, keep, .. } = ctx;
    // The safety check: no cut into the part (unless the insert's limits are ignored on purpose) and none
    // into the held end.
    let check = params.relief != Relief::Ignore;
    let sample = |a: Vec2, b: Vec2| -> Vec<Vec2> {
        let n = (a.dist(b) / 0.25).ceil().clamp(1.0, 4000.0) as usize;
        (1..=n).map(|i| a.lerp(b, i as f64 / n as f64)).collect()
    };
    let mut at: Option<Vec2> = None;
    for m in &moves {
        match *m {
            PMove::Rapid(p) => at = Some(p),
            PMove::Feed(p, _) => {
                if let Some(a) = at {
                    for q in sample(a, p) {
                        if q.x > x_end + 1e-6 {
                            return Err(CamError::Unsafe("a cut reaches into the held end of the stock".into()));
                        }
                        if check && signed_dist(&shape, q) < keep.min(rho) - 1e-4 && params.kind != TurnKind::Face {
                            return Err(CamError::Unsafe(format!("a cut at x {:.3}, y {:.3} goes into the part", q.x, q.y)));
                        }
                    }
                }
                at = Some(p);
            }
            PMove::Arc { to, center, ccw, .. } => {
                if let Some(a) = at {
                    let (u, v) = (a - center, to - center);
                    let d = crate::piece::wrap(v.angle() - u.angle());
                    let sweep = if ccw { d } else { d - std::f64::consts::TAU };
                    let n = ((u.len() * sweep.abs()) / 0.25).ceil().clamp(1.0, 4000.0) as usize;
                    for i in 1..=n {
                        let q = center + Vec2::from_angle(u.angle() + sweep * i as f64 / n as f64) * u.len();
                        if q.x > x_end + 1e-6 {
                            return Err(CamError::Unsafe("a cut reaches into the held end of the stock".into()));
                        }
                        if check && params.kind != TurnKind::Face && signed_dist(&shape, q) < keep.min(rho) - 1e-4 {
                            return Err(CamError::Unsafe(format!("a cut at x {:.3}, y {:.3} goes into the part", q.x, q.y)));
                        }
                    }
                }
                at = Some(to);
            }
        }
    }
    // The imaginary tip: the centre moved by `rho` along the orientation (machine axes: dr, dz).
    let (dr, dz) = tool.wedge.tip;
    let shift = Vec2::new(frame.cz * dz, frame.s * dr) * rho;
    let to_machine = |p: Vec2| {
        let q = p + shift;
        let (r, z) = frame.to_machine(q);
        cad_values::Vec3::new(r, 0.0, z)
    };
    let mut out: Vec<Move> = Vec::new();
    let mut at_plane: Option<Vec2> = None;
    let (mut minutes, mut min_d) = (0.0, f64::INFINITY);
    for m in &moves {
        match *m {
            PMove::Rapid(p) => {
                out.push(Move::Rapid { to: to_machine(p) });
                at_plane = Some(p);
            }
            PMove::Feed(p, f) => {
                if let Some(a) = at_plane {
                    let len = a.dist(p);
                    let d = 2.0 * (frame.to_machine(a + shift).0.abs()).max(frame.to_machine(p + shift).0.abs()).max(0.01);
                    let d_small = 2.0 * (frame.to_machine(a + shift).0.abs()).min(frame.to_machine(p + shift).0.abs());
                    min_d = min_d.min(d_small.max(0.01));
                    minutes += len / (f * cut.rpm_at(d).max(1.0));
                }
                out.push(Move::Feed { to: to_machine(p), feed: f });
                at_plane = Some(p);
            }
            PMove::Arc { to, center, ccw, feed } => {
                if let Some(a) = at_plane {
                    let r = a.dist(center);
                    let sweep = {
                        let (u, v) = (a - center, to - center);
                        let d = crate::piece::wrap(v.angle() - u.angle());
                        if ccw { d } else { d - std::f64::consts::TAU }
                    };
                    let d = 2.0 * frame.to_machine(a + shift).0.abs().max(0.01);
                    min_d = min_d.min(d);
                    minutes += (r * sweep.abs()) / (feed * cut.rpm_at(d).max(1.0));
                }
                let (cr, cz) = frame.to_machine(center + shift);
                // The map from (x, y) to (r, z) turns counter-clockwise into clockwise when `s * cz > 0`.
                let ccw_out = ccw != frame.flips();
                out.push(Move::ArcXz { to: to_machine(to), center: Vec2::new(cr, cz), ccw: ccw_out, feed });
                at_plane = Some(to);
            }
        }
    }
    // The feed against what the machine and the tool allow.
    let mut feeds: Vec<f64> = out
        .iter()
        .filter_map(|m| match *m {
            Move::Feed { feed, .. } | Move::ArcXz { feed, .. } => Some(feed),
            _ => None,
        })
        .collect();
    feeds.sort_by(f64::total_cmp);
    feeds.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
    if let (Some(&high), Some(limit)) = (feeds.last(), cut.feed_limit)
        && high > limit + 1e-9
    {
        push_note(
            &mut warnings,
            format!("a feed of {high:.3} mm/rev is above {limit:.3} mm/rev, what the corner radius allows (0.8 x the radius, a rule of thumb)"),
        );
    }
    Ok(TurnPlan {
        path: Toolpath { moves: out },
        warnings,
        cutting: cut,
        depth,
        levels,
        runs,
        relief: relief_notes,
        chain_length,
        min_diameter: if min_d.is_finite() { min_d } else { 0.0 },
        minutes,
    })
}

impl TurnPlan {
    /// Warns when the highest feed times the spindle speed at the smallest diameter is above `max_feed`
    /// (mm/min).
    pub fn check_machine_feed(&mut self, max_feed: f64) {
        let high = self
            .path
            .moves
            .iter()
            .filter_map(|m| match *m {
                Move::Feed { feed, .. } | Move::ArcXz { feed, .. } => Some(feed),
                _ => None,
            })
            .fold(0.0, f64::max);
        let d = if self.min_diameter > 0.0 { self.min_diameter } else { 1.0 };
        let per_min = high * self.cutting.rpm_at(d);
        if per_min > max_feed + 1e-9 {
            self.warnings.push(format!(
                "a feed of {high:.3} mm/rev at up to {:.0} rev/min is {per_min:.0} mm/min, above the machine's {max_feed:.0} mm/min",
                self.cutting.rpm_at(d)
            ));
        }
    }
}
