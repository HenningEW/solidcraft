//! Grooving and parting off.
//!
//! **Grooving** cuts a groove into the outside (`radial`), a bore (`radial`, inside) or the end face
//! (`axial`). The groove is two walls and a floor, given by numbers or by pieces of the part's contour
//! (which may have chamfers and radii at its edges). The work is done in the groove's own plane
//! `(w, d)`: `w` across the groove (increasing towards the chuck for a radial groove, with the radius
//! for an axial one), `d` the depth below the surface it is cut into.
//!
//! * The **programmed point** of the insert is its *front corner* (the corner away from the chuck, for
//!   an axial groove the corner at the smaller radius); the insert reaches from it by its width in `w`.
//!   The corner radius of the insert is not offset (the tool table's offsets measure that corner).
//! * **Roughing** plunges in columns, each as wide as the insert, from the front wall to the back
//!   wall, overlapping by `overlap`: with the width `W` of the groove less the finishing allowance `a`
//!   on each wall, the tool width `b` and the overlap `ov` there are `n = ceil((W - 2a - b) / (b - ov)) + 1`
//!   columns. A deep plunge breaks its chip by pecking: every `peck` mm of depth the tool backs off
//!   by `chip_retract` (a peck of one and a half times the width when none is given).
//! * **Finishing** follows the contour: the front corner down the front wall (with its chamfer or
//!   radius), across the floor, and the back wall (shifted by the width) up again.
//!
//! **Parting off** cuts the part from the bar with the front corner at the part's end face, with an
//! optional 45° chamfer on its edge, a feed cut down near the centre, and an optional pin left to break.

use cad_values::Vec2;
use solidcraft_geom::prelude::*;

use crate::piece::Piece;
use crate::tool::ToolKind;
use crate::turn_geom::{Frame, PartPlane};
use crate::turn_pen::{Base, Pen, Spin, edge_tool, note, plain_cutting, plan_of};
use crate::turn_plan::TurnPlan;
use crate::turn_profile::ProfileSeg;
use crate::turn_tool::TurnSide;
use crate::{Result, invalid};

/// A groove's own segments in `(w, d)`.
#[derive(Clone, Copy, Debug)]
enum G {
    Line { a: Vec2, b: Vec2 },
    Arc { c: Vec2, r: f64, a0: f64, sweep: f64 },
}

impl G {
    fn start(&self) -> Vec2 {
        match *self {
            G::Line { a, .. } => a,
            G::Arc { c, r, a0, .. } => c + Vec2::from_angle(a0) * r,
        }
    }

    fn end(&self) -> Vec2 {
        match *self {
            G::Line { b, .. } => b,
            G::Arc { c, r, a0, sweep } => c + Vec2::from_angle(a0 + sweep) * r,
        }
    }

    fn reversed(&self) -> G {
        match *self {
            G::Line { a, b } => G::Line { a: b, b: a },
            G::Arc { c, r, a0, sweep } => G::Arc { c, r, a0: a0 + sweep, sweep: -sweep },
        }
    }

    fn samples(&self) -> Vec<Vec2> {
        match *self {
            G::Line { a, b } => vec![a, b],
            G::Arc { c, r, a0, sweep } => (0..=32).map(|i| c + Vec2::from_angle(a0 + sweep * f64::from(i) / 32.0) * r).collect(),
        }
    }

    fn shifted(&self, dw: f64) -> G {
        let s = Vec2::new(dw, 0.0);
        match *self {
            G::Line { a, b } => G::Line { a: a + s, b: b + s },
            G::Arc { c, r, a0, sweep } => G::Arc { c: c + s, r, a0, sweep },
        }
    }
}

/// What a groove is asked.
#[derive(Clone, Debug)]
pub struct GrooveParams {
    pub side: TurnSide,
    pub axial: bool,
    /// Pieces of the part's contour that form the groove (inclusive); `None`: `from`, `to` and `bottom`.
    pub contour: Option<(usize, usize)>,
    /// The walls (Z of a radial groove, radii of an axial one) and the floor (a diameter, or the Z of an axial floor).
    pub from: Option<f64>,
    pub to: Option<f64>,
    pub bottom: Option<f64>,
    /// What the roughing leaves on the walls and the floor for the finishing cut (mm).
    pub finish_allowance: f64,
    pub overlap: f64,
    /// Depth of a peck (mm): `None`: worked out, `Some(0)`: none.
    pub peck: Option<f64>,
    pub chip_retract: f64,
    pub feed: Option<f64>,
    pub speed: Option<f64>,
    /// A limit of the spindle speed (rev/min) of this operation; the machine's limits hold besides it.
    pub rpm_limit: Option<f64>,
    /// How far above the surface the tool starts and rapids (mm).
    pub clearance: f64,
}

impl GrooveParams {
    pub fn new(side: TurnSide, axial: bool) -> GrooveParams {
        GrooveParams {
            side,
            axial,
            contour: None,
            from: None,
            to: None,
            bottom: None,
            finish_allowance: 0.1,
            overlap: 0.2,
            peck: None,
            chip_retract: 0.5,
            feed: None,
            speed: None,
            rpm_limit: None,
            clearance: 2.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct GrooveRequest<'a> {
    pub part: &'a [Vec<ProfileSeg>],
    pub base: Base<'a>,
    pub params: GrooveParams,
}

/// The columns of a roughing groove: the position of the front corner of each. `n = ceil((W - 2a - b) / (b - ov)) + 1`
/// plunges of width `b` fill the width `W` less `a` on each side, overlapping by at least `ov`.
///
/// # Errors
/// A groove narrower than the tool, an overlap that is not below the width.
pub fn columns(width: f64, allowance: f64, tool_width: f64, overlap: f64) -> Result<Vec<f64>> {
    if !(tool_width > 0.0) || !(width.is_finite()) || !(allowance >= 0.0) || !(overlap >= 0.0) {
        return invalid("the groove, the tool, the allowance and the overlap must be numbers above 0");
    }
    if width < tool_width - 1e-6 {
        return invalid(format!("the groove is {width:.3} mm wide, narrower than the tool's {tool_width:.3} mm"));
    }
    if overlap >= tool_width {
        return invalid("the overlap of the plunges must be less than the tool's width");
    }
    let usable = (width - 2.0 * allowance).max(tool_width);
    if usable - tool_width <= 1e-9 {
        return Ok(vec![0.5 * (width - tool_width)]);
    }
    let n = ((usable - tool_width) / (tool_width - overlap) - 1e-9).ceil().max(0.0) as usize + 1;
    let start = 0.5 * (width - usable);
    let step = (usable - tool_width) / (n - 1) as f64;
    Ok((0..n).map(|j| start + step * j as f64).collect())
}

/// The depth at `w` of the polyline `pts` (the contour as a function of `w`): the smaller of the depths there.
fn depth_at(pts: &[Vec2], w: f64) -> Option<f64> {
    let mut best: Option<f64> = None;
    for pair in pts.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let (lo, hi) = (a.x.min(b.x), a.x.max(b.x));
        if w < lo - 1e-9 || w > hi + 1e-9 {
            continue;
        }
        let d = if (b.x - a.x).abs() < 1e-12 { a.y.min(b.y) } else { a.y + (b.y - a.y) * (w - a.x) / (b.x - a.x) };
        best = Some(best.map_or(d, |x: f64| x.min(d)));
    }
    best
}

/// Plans a groove.
///
/// # Errors
/// A tool of the wrong kind, a groove that is missing or narrower than the tool, a contour that is not a groove.
pub fn plan_groove(req: &GrooveRequest) -> Result<TurnPlan> {
    let p = &req.params;
    let base = &req.base;
    let et = edge_tool(base.tool, &[ToolKind::GroovingTool], "grooving", true)?;
    let b = et.width;
    if p.side == TurnSide::Inside && !et.internal {
        return invalid(format!(
            "tool {} is an outside tool: grooving a bore needs a boring-bar grooving tool (holder `internal`)",
            base.tool.number
        ));
    }
    if p.side == TurnSide::Outside && et.internal {
        return invalid(format!("tool {} is a boring bar: it does not groove the outside", base.tool.number));
    }
    if [p.finish_allowance, p.overlap, p.chip_retract, p.clearance].iter().any(|v| !v.is_finite() || *v < 0.0 || *v > 1.0e4)
        || p.peck.is_some_and(|v| !v.is_finite() || v < 0.0)
    {
        return invalid("the finishing allowance, overlap, chip retract and clearance must be 0 or more");
    }
    if !base.stock.is_valid() {
        return invalid("the stock is not valid");
    }
    if p.side == TurnSide::Inside && base.stock.r0 <= 0.0 {
        return invalid("grooving a bore needs a hole in the stock");
    }
    let mut warnings: Vec<String> = Vec::new();
    let frame = Frame::new(p.side, base.chuck_at_max_z);
    let cz = frame.cz;
    let (sx, win) = base.x_ranges(cz);
    let y_top = if p.side == TurnSide::Outside { base.stock.r1 } else { -base.stock.r0 };
    // The groove's plane (w, d) in the machining plane.
    let to_plane = |w: f64, d: f64| if p.axial { Vec2::new(sx.0 + d, w) } else { Vec2::new(w, y_top - d) };
    let from_plane = |q: Vec2| if p.axial { Vec2::new(q.y, q.x - sx.0) } else { Vec2::new(q.x, y_top - q.y) };
    let mut segs: Vec<G> = Vec::new();
    let mut length = 0.0;
    if let Some(range) = p.contour {
        let part = PartPlane::new(&frame, req.part);
        let chain = part.chain(p.side, Some(range))?;
        for piece in &chain.pieces {
            length += piece.length();
            segs.push(match *piece {
                Piece::Line { a, b } => G::Line { a: from_plane(a), b: from_plane(b) },
                Piece::Arc { c, r, sweep, .. } => {
                    let (s, e) = (from_plane(piece.start()), from_plane(piece.end()));
                    let cc = from_plane(c);
                    // The map (plane -> groove) turns the sense of rotation round.
                    let _ = e;
                    G::Arc { c: cc, r, a0: (s - cc).angle(), sweep: -sweep }
                }
            });
        }
        if segs.first().zip(segs.last()).is_some_and(|(f, l)| f.start().x > l.end().x) {
            segs = segs.iter().rev().map(G::reversed).collect();
        }
    } else {
        let (Some(from), Some(to), Some(bottom)) = (p.from, p.to, p.bottom) else {
            return invalid("a groove needs `from`, `to` and `bottom`, or the pieces of its contour");
        };
        let (w0, w1, d_f) = if p.axial {
            // Walls are radii, the floor a Z.
            let (a, c) = (frame.s * from, frame.s * to);
            (a.min(c), a.max(c), cz * bottom - sx.0)
        } else {
            let (a, c) = (cz * from, cz * to);
            (a.min(c), a.max(c), y_top - frame.s * 0.5 * bottom)
        };
        if !(d_f > 1e-6) || (!p.axial && !(bottom > 0.0)) || !(from.is_finite() && to.is_finite()) {
            return invalid("the floor of the groove is not below the surface it is cut into");
        }
        if !(w1 - w0 > 1e-6) {
            return invalid("the two walls of the groove are at the same place");
        }
        length = 2.0 * d_f + (w1 - w0);
        segs.push(G::Line { a: Vec2::new(w0, 0.0), b: Vec2::new(w0, d_f) });
        segs.push(G::Line { a: Vec2::new(w0, d_f), b: Vec2::new(w1, d_f) });
        segs.push(G::Line { a: Vec2::new(w1, d_f), b: Vec2::new(w1, 0.0) });
    }
    if segs.is_empty() {
        return invalid("the groove has no contour");
    }
    let pts: Vec<Vec2> = segs.iter().flat_map(G::samples).collect();
    if pts.iter().any(|q| !q.x.is_finite() || !q.y.is_finite()) {
        return invalid("the groove is not finite");
    }
    let d_max = pts.iter().map(|q| q.y).fold(f64::NEG_INFINITY, f64::max);
    if !(d_max > 1e-6) {
        return invalid("the groove has no depth");
    }
    // Where the walls are (the extent of the contour in the lower half of the groove) and its flat floor.
    let deep: Vec<&Vec2> = pts.iter().filter(|q| q.y >= 0.5 * d_max - 1e-9).collect();
    let (w0, w1) = (deep.iter().map(|q| q.x).fold(f64::INFINITY, f64::min), deep.iter().map(|q| q.x).fold(f64::NEG_INFINITY, f64::max));
    let floor_idx: Vec<usize> = segs
        .iter()
        .enumerate()
        .filter(|(_, s)| matches!(s, G::Line { .. }) && s.start().y >= d_max - 1e-6 && s.end().y >= d_max - 1e-6)
        .map(|(i, _)| i)
        .collect();
    let (Some(&f0), Some(&f1)) = (floor_idx.first(), floor_idx.last()) else {
        return invalid("the groove has no flat floor: a V or round bottom is not cut by an insert of this width");
    };
    let front: Vec<G> = segs[..f0].to_vec();
    let back: Vec<G> = segs[f1 + 1..].to_vec();
    let width = w1 - w0;
    // Where the tool meets material: the part's surface beside the groove (the stock's surface where the part has none).
    let d_open = {
        let shape = PartPlane::new(&frame, req.part).shape().ok();
        let probe = |w: f64| -> Option<f64> {
            let shape = shape.as_ref()?;
            let n = (d_max / 0.05).ceil() as usize;
            (0..=n)
                .map(|k| 0.05 * k as f64)
                .find(|d| crate::turn_geom::signed_dist(shape, to_plane(w, *d)) < 0.0)
                .map(|d| if d < 0.1 { 0.0 } else { d })
        };
        match p.contour {
            Some(_) => segs.iter().flat_map(G::samples).map(|q| q.y).fold(f64::INFINITY, f64::min).max(0.0),
            None => [probe(w0 - 0.05), probe(w1 + 0.05)].into_iter().flatten().fold(f64::INFINITY, f64::min),
        }
    };
    let d_open = if d_open.is_finite() { d_open.min(0.5 * d_max) } else { 0.0 };
    let plain = front.len() == 1 && back.len() == 1 && floor_idx.len() == 1 && p.contour.is_none();
    let mut allowance = p.finish_allowance;
    if width - 2.0 * allowance < b {
        let fit = ((width - b) * 0.5).max(0.0);
        if allowance > fit + 1e-9 {
            note(
                &mut warnings,
                format!("the finishing allowance is reduced to {fit:.3} mm: the groove is only {width:.3} mm wide for a {b:.3} mm tool"),
            );
        }
        allowance = fit;
    }
    let cols = columns(width, allowance, b, p.overlap)?;
    let cut = plain_cutting(base, et.rho, false, p.speed, p.feed, p.rpm_limit)?;
    for n in &cut.notes {
        note(&mut warnings, n.clone());
    }
    if p.axial {
        note(&mut warnings, "an axial groove needs a face grooving tool (its insert's width runs along the radius): check the tool");
    }
    if base.tool.neck_length.is_some_and(|n| d_max > n + 1e-9) {
        note(
            &mut warnings,
            format!("the groove is {d_max:.2} mm deep, more than the tool's reach of {:.2} mm", base.tool.neck_length.unwrap_or(0.0)),
        );
    }
    // Machine coordinates of a point of the groove's plane; the arcs' sense turns twice (plane map, frame).
    let mach = |w: f64, d: f64| frame.to_machine(to_plane(w, d));
    let flips = frame.flips();
    let (r_surface, _) = mach(w0, 0.0);
    let clear = p.clearance;
    // The safe radius: above the surface of an outside groove, in the bore of an inside one.
    let r_safe = if p.side == TurnSide::Outside { base.stock.r1 + clear } else { (base.stock.r0 - clear).max(0.2) };
    let _ = r_surface;
    let entry = clear.min(0.5);
    let z_front = cz * (sx.0 - clear);
    let mut pen = Pen::new(&cut, Spin::Css);
    // Moves in the groove's plane, as single-axis rapids.
    let go_to = |pen: &mut Pen, w: f64, d: f64| {
        let (r, z) = mach(w, d);
        pen.rapid(r, z);
    };
    let approach = |pen: &mut Pen, w: f64, d: f64| {
        // Out to the safe place, across, then in.
        if p.axial {
            let (r_now, _) = pen.at.unwrap_or((r_safe, z_front));
            if (r_now - r_safe).abs() > 1e-9 && pen.at.is_some() {
                pen.rapid(r_safe, pen.at.map_or(z_front, |a| a.1));
            }
            pen.rapid(r_safe, z_front);
            let (r, _) = mach(w, d);
            pen.rapid(r, z_front);
            let (r, z) = mach(w, d);
            pen.rapid(r, z);
        } else {
            let (_, z) = mach(w, d);
            pen.rapid(r_safe, pen.at.map_or(z, |a| a.1));
            pen.rapid(r_safe, z);
            go_to(pen, w, d);
        }
    };
    let leave = |pen: &mut Pen, w: f64| {
        if p.axial {
            let (r, _) = mach(w, 0.0);
            pen.rapid(r, z_front);
        } else {
            let (_, z) = mach(w, 0.0);
            pen.rapid(r_safe, z);
        }
    };
    // Roughing: one plunge in each column.
    let mut levels = Vec::new();
    let peck_auto = (1.5 * b).clamp(0.5, 5.0);
    let peck = p.peck.unwrap_or(peck_auto);
    let floor_left = if plain && allowance <= 1e-9 { 0.0 } else { allowance };
    let (mach_w0, _) = (w0, 0.0);
    let _ = mach_w0;
    for (j, off) in cols.iter().enumerate() {
        let wc = w0 + off;
        // The contour's depth under the insert.
        let mut depth = f64::INFINITY;
        let n = ((b / 0.05).ceil() as usize).max(2);
        for k in 0..=n {
            let w = (wc + b * k as f64 / n as f64).clamp(w0 + 1e-6, w1 - 1e-6);
            if let Some(d) = depth_at(&pts, w) {
                depth = depth.min(d);
            }
        }
        let target = depth - floor_left;
        if !(target > 1e-6) {
            continue;
        }
        levels.push(target);
        approach(&mut pen, wc, d_open - entry);
        let mut d = d_open;
        let step = if peck > 1e-9 && target > peck + 1e-9 { peck } else { target };
        loop {
            let next = (d + step).min(target);
            let (r, z) = mach(wc, next);
            pen.feed(r, z, cut.feed);
            if next >= target - 1e-9 {
                break;
            }
            if p.chip_retract > 0.0 {
                let back = (next - p.chip_retract).max(d_open - entry);
                go_to(&mut pen, wc, back);
                go_to(&mut pen, wc, (next - 0.1).max(back));
            }
            d = next;
        }
        leave(&mut pen, wc);
        let _ = j;
    }
    // Finishing: the front corner down the front wall, across the floor, the back wall (shifted) up.
    let mut runs = 1;
    if !(plain && allowance <= 1e-9) {
        runs += 1;
        let first = front.first().map_or(Vec2::new(w0, 0.0), G::start);
        approach(&mut pen, first.x, first.y.min(d_open) - entry);
        let follow = |pen: &mut Pen, g: &G| match *g {
            G::Line { b: e, .. } => {
                let (r, z) = mach(e.x, e.y);
                pen.feed(r, z, cut.feed);
            }
            G::Arc { c, r, a0, sweep } => {
                let e = c + Vec2::from_angle(a0 + sweep) * r;
                let (er, ez) = mach(e.x, e.y);
                let (cr, cz2) = mach(c.x, c.y);
                // Groove plane (w, d) -> plane turns the sense (det -1); the frame may turn it again.
                let ccw_plane = sweep < 0.0;
                pen.arc((er, ez), (cr, cz2), ccw_plane != flips, cut.feed);
            }
        };
        let (r, z) = mach(first.x, first.y);
        pen.feed(r, z, cut.feed);
        for g in &front {
            follow(&mut pen, g);
        }
        // Across the floor to where the back wall's corner stands.
        let back_start = back.first().map_or(Vec2::new(w1, d_max), G::start);
        let (r, z) = mach(back_start.x - b, back_start.y);
        pen.feed(r, z, cut.feed);
        for g in &back {
            follow(&mut pen, &g.shifted(-b));
        }
        let end = back.last().map_or(Vec2::new(w1, 0.0), G::end);
        leave(&mut pen, end.x - b);
    } else {
        // Nothing is left on the walls: the last column stands at the back wall already.
    }
    // End at the safe radius.
    pen.rapid(r_safe, pen.at.map_or(z_front, |a| a.1));
    // The held end: the insert must not reach into it (a radial groove).
    if !p.axial && base.free_z.is_some() && w1 + 1e-9 > win.1 {
        return Err(crate::CamError::Unsafe("the groove reaches into the held end of the stock".into()));
    }
    if !p.axial && (w0 < sx.0 - 1e-9 || w1 > sx.1 + 1e-9) {
        note(&mut warnings, "the groove lies partly outside the stock");
    }
    let mut plan = plan_of(pen, cut, warnings, d_max, levels, runs, length);
    plan.warnings.push(format!(
        "{} column(s) of {b:.2} mm, overlapping by {:.2} mm or more; programmed point: the front corner",
        cols.len(),
        p.overlap
    ));
    Ok(plan)
}

/// What parting off is asked.
#[derive(Clone, Debug)]
pub struct PartParams {
    /// Z of the face the part gets: the part's end towards the chuck when `None`.
    pub z: Option<f64>,
    /// A 45° chamfer on the part's edge (mm).
    pub chamfer: Option<f64>,
    /// From this radius on the feed is cut down; `None`: the larger of 2 mm and the insert's width.
    pub slow_from: Option<f64>,
    /// The cut-down feed as a percentage of the cutting feed.
    pub slow_percent: f64,
    /// Stop at this radius and leave a pin that breaks off.
    pub pin: Option<f64>,
    pub feed: Option<f64>,
    pub speed: Option<f64>,
    /// A limit of the spindle speed (rev/min) of this operation; the machine's limits hold besides it.
    pub rpm_limit: Option<f64>,
    pub clearance: f64,
    /// How far the tool backs off radially at the end (mm).
    pub retract: f64,
}

impl PartParams {
    pub fn new() -> PartParams {
        PartParams {
            z: None,
            chamfer: None,
            slow_from: None,
            slow_percent: 50.0,
            pin: None,
            feed: None,
            speed: None,
            rpm_limit: None,
            clearance: 2.0,
            retract: 1.0,
        }
    }
}

impl Default for PartParams {
    fn default() -> Self {
        PartParams::new()
    }
}

#[derive(Clone, Debug)]
pub struct PartRequest<'a> {
    pub part: &'a [Vec<ProfileSeg>],
    pub base: Base<'a>,
    pub params: PartParams,
}

/// Plans parting off.
///
/// # Errors
/// A tool that is no parting tool, an insert that would stand in the held end or beyond the stock, numbers that are not allowed.
pub fn plan_part(req: &PartRequest) -> Result<TurnPlan> {
    let p = &req.params;
    let base = &req.base;
    let et = edge_tool(base.tool, &[ToolKind::PartingTool], "parting off", true)?;
    let b = et.width;
    if et.internal {
        return invalid("parting off is done from the outside: the tool is a boring bar");
    }
    if [p.clearance, p.retract].iter().any(|v| !v.is_finite() || *v < 0.0 || *v > 1.0e4)
        || !(p.slow_percent > 0.0 && p.slow_percent <= 100.0)
        || [p.chamfer, p.slow_from, p.pin].iter().flatten().any(|v| !v.is_finite() || *v < 0.0)
    {
        return invalid(
            "the clearance and retract are 0 or more, the cut-down feed is above 0 and at most 100 percent, the chamfer, slow radius and pin are 0 or more",
        );
    }
    if !base.stock.is_valid() {
        return invalid("the stock is not valid");
    }
    let frame = Frame::new(TurnSide::Outside, base.chuck_at_max_z);
    let cz = frame.cz;
    let (sx, win) = base.x_ranges(cz);
    let part = PartPlane::new(&frame, req.part);
    // The part's end towards the chuck, and its radius there.
    let mut x_end = f64::NEG_INFINITY;
    for lp in &part.loops {
        for (pc, _) in lp {
            x_end = x_end.max(pc.bounds().1.x);
        }
    }
    let xc = match p.z {
        Some(z) => cz * z,
        None if x_end.is_finite() => x_end,
        None => return invalid("parting off needs the part's profile or `z`"),
    };
    if !(xc >= sx.0 - 1e-9 && xc <= sx.1 + 1e-9) {
        return invalid(format!("the part's end at Z {:.3} is outside the stock", cz * xc));
    }
    let mut r_out = f64::NEG_INFINITY;
    for lp in &part.loops {
        for (pc, _) in lp {
            for t in [0.0, 1.0] {
                let q = pc.point_at(t);
                if (q.x - xc).abs() < 1e-4 {
                    r_out = r_out.max(q.y);
                }
            }
        }
    }
    let mut warnings: Vec<String> = Vec::new();
    if !r_out.is_finite() {
        r_out = base.stock.r1;
        note(&mut warnings, "the part has no edge at the cut: the chamfer, if any, starts at the stock's radius");
    }
    r_out = r_out.min(base.stock.r1);
    // The insert reaches from the face towards the chuck by its width: it must stand in the free stock.
    if xc + b > win.1 + 1e-9 {
        return Err(crate::CamError::Unsafe(format!(
            "the {b:.2} mm insert, from the part's end at Z {:.3} towards the chuck, would reach into the held end (or beyond the end) of the stock",
            cz * xc
        )));
    }
    let chamfer = p.chamfer.unwrap_or(0.0);
    if chamfer > 0.0 && chamfer >= r_out - base.stock.r0 {
        return invalid("the chamfer is larger than the part's radius");
    }
    let cut = plain_cutting(base, et.rho, false, p.speed, p.feed, p.rpm_limit)?;
    for n in &cut.notes {
        note(&mut warnings, n.clone());
    }
    let r_end = match p.pin {
        Some(pin) => {
            note(&mut warnings, format!("the cut stops at a radius of {pin:.2} mm and leaves a pin to break off: support the part"));
            pin.max(base.stock.r0)
        }
        None => base.stock.r0,
    };
    let slow_from = p.slow_from.unwrap_or_else(|| 2.0_f64.max(b)).min(r_out - chamfer).max(r_end);
    if cut.css && cut.rpm_limit.is_none() {
        note(
            &mut warnings,
            "constant surface speed with no spindle speed limit: near the centre the speed climbs without end: set the machine's maximum spindle speed",
        );
    }
    if base.free_z.is_none() {
        note(&mut warnings, "the setup has no workholding: the part's end is not checked against the chuck");
    }
    note(&mut warnings, "the part falls off at the end of the cut: catch it (part catcher, tailstock or the bar puller)");
    let z = |x: f64| cz * x;
    let r_safe = base.stock.r1 + p.clearance;
    let mut pen = Pen::new(&cut, Spin::Css);
    let x_start = xc - chamfer;
    pen.rapid(r_safe, z(x_start));
    let entry = (r_out + p.clearance.min(1.0)).min(r_safe);
    pen.rapid(entry, z(x_start));
    if chamfer > 0.0 {
        pen.feed(r_out, z(x_start), cut.feed);
        pen.feed(r_out - chamfer, z(xc), cut.feed);
    }
    let r_from = if chamfer > 0.0 { r_out - chamfer } else { r_out };
    if r_from > slow_from + 1e-9 {
        pen.feed(slow_from, z(xc), cut.feed);
    }
    let slow = cut.feed * p.slow_percent / 100.0;
    pen.feed(r_end, z(xc), slow);
    let retract_to = (r_end + p.retract).min(r_safe);
    pen.rapid(retract_to, z(xc));
    pen.rapid(r_safe, z(xc));
    Ok(plan_of(pen, cut, warnings, b, vec![xc], 1, r_out - r_end))
}
