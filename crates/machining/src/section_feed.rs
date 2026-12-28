//! Another feed on stretches of a milling contour: the `sections` of a contour or chamfer operation.
//!
//! A stretch is named on the part's own contour (the picked chain of edges or the outline of the
//! picked region), not on the tool's path: by lengths along it, by pieces, or by the slope of the
//! contour in the direction of travel. The finished path is cut at the ends of a stretch, so that the
//! feed changes at the start of a block, and the cutting moves inside it get the stretch's feed:
//! either a value or a percentage of the feed they had (so the automatic feed and the spring feed
//! stay what they are, scaled). A move is placed on the contour by the nearest point of the part
//! contour, which also puts a lead onto the stretch it comes from. Plunges and links keep their feed.
//! Where stretches overlap, the later one decides.

use cad_values::{Region2, Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::chain::{Chain, pieces_of};
use crate::path::{Move, Toolpath, arc_sweep};
use crate::piece::Piece;
use crate::turn_plan::{Section, SectionFeed, SectionRange};
use crate::{Result, invalid};

/// Most sections of an operation.
pub const MAX_SECTIONS: usize = 64;
/// The step the path is sampled in to find where it crosses the end of a stretch (mm).
const STEP: f64 = 0.2;
/// Most samples of one move.
const MAX_SAMPLES: usize = 2000;

#[derive(Clone, Copy, Debug)]
struct RSeg {
    a: Vec2,
    b: Vec2,
    piece: usize,
    s0: f64,
    len: f64,
    /// Direction of travel (radians).
    angle: f64,
}

/// The part's contour as the sections see it.
#[derive(Clone, Debug)]
pub struct ContourRef {
    segs: Vec<RSeg>,
    pieces: usize,
    total: f64,
}

impl ContourRef {
    fn from_pieces(chains: &[Vec<Piece>]) -> Result<ContourRef> {
        let mut segs = Vec::new();
        let (mut s, mut piece) = (0.0, 0);
        for chain in chains {
            for p in chain {
                let n = match *p {
                    Piece::Line { .. } => 1,
                    Piece::Arc { sweep, .. } => ((sweep.abs() / 0.1).ceil() as usize).clamp(1, 256),
                };
                for k in 0..n {
                    let (t0, t1) = (k as f64 / n as f64, (k + 1) as f64 / n as f64);
                    let (a, b) = (p.point_at(t0), p.point_at(t1));
                    let len = a.dist(b);
                    if len < 1e-12 {
                        continue;
                    }
                    let tangent = p.tangent_at(0.5 * (t0 + t1));
                    segs.push(RSeg { a, b, piece, s0: s, len, angle: tangent.angle() });
                    s += len;
                }
                piece += 1;
            }
        }
        if segs.is_empty() {
            return invalid("the contour of the sections is empty");
        }
        Ok(ContourRef { segs, pieces: piece, total: s })
    }

    /// The contour of picked edges.
    pub fn from_chains(chains: &[Chain], tol: f64) -> Result<ContourRef> {
        ContourRef::from_pieces(&chains.iter().map(|c| pieces_of(c, tol)).collect::<Result<Vec<_>>>()?)
    }

    /// The outlines of regions: the outer boundary, then the holes.
    pub fn from_regions(regions: &[Region2], tol: f64) -> Result<ContourRef> {
        let mut chains = Vec::new();
        for r in regions {
            for l in r.loops() {
                chains.push(pieces_of(&Chain { segs: l.segs.clone(), closed: true }, tol)?);
            }
        }
        ContourRef::from_pieces(&chains)
    }

    /// Length of the contour (mm) and the number of its pieces.
    pub fn size(&self) -> (f64, usize) {
        (self.total, self.pieces)
    }

    /// The nearest segment to `p` and the length along the contour there.
    fn locate(&self, p: Vec2) -> (&RSeg, f64) {
        let mut best: Option<(&RSeg, f64, f64)> = None;
        for seg in &self.segs {
            let d = seg.b - seg.a;
            let t = ((p - seg.a).dot(d) / (d.dot(d)).max(1e-30)).clamp(0.0, 1.0);
            let q = seg.a + d * t;
            let dist = q.dist(p);
            if best.is_none_or(|(_, _, bd)| dist < bd - 1e-12) {
                best = Some((seg, seg.s0 + t * seg.len, dist));
            }
        }
        // `segs` is never empty (checked on construction).
        match best {
            Some((s, at, _)) => (s, at),
            None => (&self.segs[0], 0.0),
        }
    }

    /// The index of the last section that holds the feed at `p`.
    fn section_at(&self, p: Vec2, sections: &[Section]) -> Option<usize> {
        let (seg, s) = self.locate(p);
        sections.iter().enumerate().rev().find(|(_, sec)| sec.feed.is_some() && self.holds(sec, seg, s)).map(|(i, _)| i)
    }

    fn holds(&self, sec: &Section, seg: &RSeg, s: f64) -> bool {
        match sec.range {
            SectionRange::Length { from, to } => s >= from - 1e-9 && s <= to + 1e-9,
            SectionRange::Pieces { from, to } => seg.piece >= from && seg.piece <= to,
            SectionRange::Angle { from, to } => {
                let tau = std::f64::consts::TAU;
                let rel = (seg.angle - from).rem_euclid(tau);
                let span = (to - from).rem_euclid(tau);
                rel <= span + 1e-9
            }
        }
    }

    /// Checks the sections against this contour: ends inside it, pieces that exist.
    pub fn check(&self, sections: &[Section]) -> Result<()> {
        if sections.len() > MAX_SECTIONS {
            return invalid(format!("at most {MAX_SECTIONS} sections"));
        }
        for (i, sec) in sections.iter().enumerate() {
            if sec.direction.is_some() {
                return invalid(format!("section {}: a milling contour has no direction to set here: a section sets the feed", i + 1));
            }
            if sec.feed.is_none() {
                return invalid(format!("section {}: it sets no feed", i + 1));
            }
            match sec.range {
                SectionRange::Length { from, to } => {
                    if !(from.is_finite() && to.is_finite()) || to <= from || from < 0.0 {
                        return invalid(format!("section {}: it runs from a length of 0 or more to a larger one", i + 1));
                    }
                    if from > self.total + 1e-9 {
                        return invalid(format!("section {}: it starts at {from} mm, the contour is {:.3} mm long", i + 1, self.total));
                    }
                }
                SectionRange::Pieces { from, to } => {
                    if from > to || to >= self.pieces {
                        return invalid(format!(
                            "section {}: the contour has {} pieces (0 to {})",
                            i + 1,
                            self.pieces,
                            self.pieces.saturating_sub(1)
                        ));
                    }
                }
                SectionRange::Angle { from, to } => {
                    if !(from.is_finite() && to.is_finite()) {
                        return invalid(format!("section {}: the angles must be numbers", i + 1));
                    }
                }
            }
            if let Some(SectionFeed::Absolute(v) | SectionFeed::Percent(v)) = sec.feed
                && !(v.is_finite() && v > 0.0)
            {
                return invalid(format!("section {}: the feed must be above 0", i + 1));
            }
        }
        Ok(())
    }
}

/// What the sections did.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Applied {
    /// The highest feed a section gave (mm/min), with the section's number (1-based).
    pub highest: Option<(usize, f64)>,
    /// Sections no cutting move was on.
    pub unused: Vec<usize>,
    /// How many moves were cut in two at a section's end.
    pub splits: usize,
}

fn feed_of(base: f64, f: SectionFeed) -> f64 {
    match f {
        SectionFeed::Absolute(v) => v,
        SectionFeed::Percent(p) => base * p / 100.0,
    }
}

/// `path` with the sections' feeds on the cutting moves that run at one of `cut_feeds`.
pub fn apply(path: &Toolpath, contour: &ContourRef, sections: &[Section], cut_feeds: &[f64]) -> Result<(Toolpath, Applied)> {
    contour.check(sections)?;
    let mut out: Vec<Move> = Vec::with_capacity(path.moves.len());
    let mut used = vec![false; sections.len()];
    let mut applied = Applied::default();
    let mut pos: Option<Vec3> = None;
    let is_cut = |f: f64| cut_feeds.iter().any(|c| (c - f).abs() < 1e-6);
    let note = |i: usize, feed: f64, applied: &mut Applied| {
        if applied.highest.is_none_or(|(_, h)| feed > h) {
            applied.highest = Some((i + 1, feed));
        }
    };
    for m in &path.moves {
        let from = pos;
        match *m {
            Move::Rapid { to } | Move::Feed { to, .. } | Move::Arc { to, .. } => pos = Some(to),
            Move::ArcXz { to, .. } => pos = Some(to),
            _ => {}
        }
        let Some(from) = from else {
            out.push(*m);
            continue;
        };
        match *m {
            Move::Feed { to, feed } if is_cut(feed) && Vec2::new(from.x, from.y).dist(Vec2::new(to.x, to.y)) > 1e-6 => {
                let at = |t: f64| {
                    let q = from + (to - from) * t;
                    Vec2::new(q.x, q.y)
                };
                let len = Vec2::new(from.x, from.y).dist(Vec2::new(to.x, to.y));
                let runs = cut_into(len, &at, contour, sections);
                for (k, (t1, sec)) in runs.iter().enumerate() {
                    let end = if k + 1 == runs.len() { to } else { from + (to - from) * *t1 };
                    let f = sec.map_or(feed, |i| {
                        used[i] = true;
                        let f = sections.get(i).and_then(|s| s.feed).map_or(feed, |sf| feed_of(feed, sf));
                        note(i, f, &mut applied);
                        f
                    });
                    out.push(Move::Feed { to: end, feed: f });
                }
                applied.splits += runs.len().saturating_sub(1);
            }
            Move::Arc { to, center, ccw, feed } if is_cut(feed) => {
                let sweep = arc_sweep(from, to, center, ccw);
                let radius = Vec2::new(from.x, from.y).dist(center);
                let len = (sweep.abs() * radius).max(0.0);
                if len <= 1e-6 {
                    out.push(*m);
                    continue;
                }
                let a0 = (Vec2::new(from.x, from.y) - center).angle();
                let point = |t: f64| {
                    let q = center + Vec2::from_angle(a0 + sweep * t) * radius;
                    Vec3::new(q.x, q.y, from.z + (to.z - from.z) * t)
                };
                let at = |t: f64| {
                    let q = point(t);
                    Vec2::new(q.x, q.y)
                };
                let runs = cut_into(len, &at, contour, sections);
                for (k, (t1, sec)) in runs.iter().enumerate() {
                    let end = if k + 1 == runs.len() { to } else { point(*t1) };
                    let f = sec.map_or(feed, |i| {
                        used[i] = true;
                        let f = sections.get(i).and_then(|s| s.feed).map_or(feed, |sf| feed_of(feed, sf));
                        note(i, f, &mut applied);
                        f
                    });
                    out.push(Move::Arc { to: end, center, ccw, feed: f });
                }
                applied.splits += runs.len().saturating_sub(1);
            }
            _ => out.push(*m),
        }
        if out.len() > crate::path::MAX_MOVES {
            return Err(crate::CamError::TooLarge(format!("the toolpath has more than {} moves", crate::path::MAX_MOVES)));
        }
    }
    applied.unused = used.iter().enumerate().filter(|(_, u)| !**u).map(|(i, _)| i + 1).collect();
    Ok((Toolpath { moves: out }, applied))
}

/// The move from t = 0 to 1 (`len` mm long, `at(t)` the point on it) cut where the section holding
/// the feed changes: the end of every run (as t) with its section (`None`: none holds it).
fn cut_into(len: f64, at: &dyn Fn(f64) -> Vec2, contour: &ContourRef, sections: &[Section]) -> Vec<(f64, Option<usize>)> {
    let n = ((len / STEP).ceil() as usize).clamp(1, MAX_SAMPLES);
    let sec_at = |t: f64| contour.section_at(at(t), sections);
    let mut runs: Vec<(f64, Option<usize>)> = Vec::new();
    let mut cur = sec_at(0.5 / n as f64);
    let mut prev_t = 0.0;
    for k in 1..n {
        let t = (k as f64 + 0.5) / n as f64;
        let s = sec_at(t);
        if s != cur {
            // The change lies between the two samples: find it by halving.
            let (mut lo, mut hi) = ((k as f64 - 0.5) / n as f64, t);
            for _ in 0..12 {
                let mid = 0.5 * (lo + hi);
                if sec_at(mid) == cur { lo = mid } else { hi = mid }
            }
            let cut = 0.5 * (lo + hi);
            if cut > prev_t + 1e-9 && cut < 1.0 - 1e-9 {
                runs.push((cut, cur));
                prev_t = cut;
            }
            cur = s;
        }
    }
    runs.push((1.0, cur));
    runs
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_values::Seg2;

    fn square(side: f64) -> Chain {
        let p = [Vec2::new(0.0, 0.0), Vec2::new(side, 0.0), Vec2::new(side, side), Vec2::new(0.0, side)];
        Chain { segs: (0..4).map(|i| Seg2::Line { a: p[i], b: p[(i + 1) % 4] }).collect(), closed: true }
    }

    fn sec(range: SectionRange, feed: SectionFeed) -> Section {
        Section { range, direction: None, feed: Some(feed) }
    }

    fn feeds(path: &Toolpath) -> Vec<(f64, f64, f64)> {
        path.moves.iter().filter_map(|m| if let Move::Feed { to, feed } = *m { Some((to.x, to.y, feed)) } else { None }).collect()
    }

    /// A path along the left side of a 40 mm square and round its corner, 1 mm from the contour.
    fn lap() -> Toolpath {
        let z = -1.0;
        Toolpath {
            moves: vec![
                Move::Rapid { to: Vec3::new(-1.0, 0.0, 5.0) },
                Move::Feed { to: Vec3::new(-1.0, 0.0, z), feed: 100.0 },
                Move::Feed { to: Vec3::new(41.0, 0.0, z), feed: 600.0 },
                Move::Feed { to: Vec3::new(41.0, 40.0, z), feed: 600.0 },
            ],
        }
    }

    #[test]
    fn a_stretch_by_length_is_cut_out_of_a_move_with_its_own_feed() {
        let c = ContourRef::from_chains(&[square(40.0)], 0.01).unwrap();
        // Lengths 10 to 25 of the contour: along the bottom edge from x = 10 to 25.
        let s = [sec(SectionRange::Length { from: 10.0, to: 25.0 }, SectionFeed::Percent(50.0))];
        let (p, a) = apply(&lap(), &c, &s, &[600.0]).unwrap();
        let f = feeds(&p);
        // The plunge keeps its feed; the bottom edge is cut in three runs, the middle at 300.
        assert_eq!(f[0], (-1.0, 0.0, 100.0));
        assert_eq!(f.len(), 5, "{f:?}");
        assert!((f[1].0 - 10.0).abs() < 0.01 && (f[1].2 - 600.0).abs() < 1e-9, "{f:?}");
        assert!((f[2].0 - 25.0).abs() < 0.01 && (f[2].2 - 300.0).abs() < 1e-9, "{f:?}");
        assert!((f[3].0 - 41.0).abs() < 1e-9 && (f[3].2 - 600.0).abs() < 1e-9, "{f:?}");
        assert_eq!(a.splits, 2);
        assert_eq!(a.highest, Some((1, 300.0)));
        assert!(a.unused.is_empty());
    }

    #[test]
    fn a_stretch_by_piece_and_by_angle_hold_the_same_edge() {
        let c = ContourRef::from_chains(&[square(40.0)], 0.01).unwrap();
        // Piece 1 is the right edge (x = 40, going up, slope 90°): the second move of the lap.
        let by_piece = [sec(SectionRange::Pieces { from: 1, to: 1 }, SectionFeed::Absolute(240.0))];
        let by_angle = [sec(SectionRange::Angle { from: 80.0_f64.to_radians(), to: 100.0_f64.to_radians() }, SectionFeed::Absolute(240.0))];
        let (a, _) = apply(&lap(), &c, &by_piece, &[600.0]).unwrap();
        let (b, _) = apply(&lap(), &c, &by_angle, &[600.0]).unwrap();
        assert_eq!(a, b);
        let f = feeds(&a);
        // The bottom edge keeps 600 up to the corner, the right edge runs at 240.
        assert!(f.iter().any(|&(x, y, fd)| (x - 41.0).abs() < 1e-9 && (y - 40.0).abs() < 1e-9 && (fd - 240.0).abs() < 1e-9), "{f:?}");
        assert!(f.iter().filter(|e| (e.2 - 600.0).abs() < 1e-9).count() >= 1, "{f:?}");
    }

    #[test]
    fn a_section_that_reaches_nothing_is_refused_or_reported() {
        let c = ContourRef::from_chains(&[square(40.0)], 0.01).unwrap();
        assert_eq!(c.size().1, 4);
        assert!((c.size().0 - 160.0).abs() < 1e-9);
        let far = [sec(SectionRange::Length { from: 200.0, to: 210.0 }, SectionFeed::Percent(50.0))];
        assert!(apply(&lap(), &c, &far, &[600.0]).is_err());
        let piece = [sec(SectionRange::Pieces { from: 0, to: 4 }, SectionFeed::Percent(50.0))];
        assert!(apply(&lap(), &c, &piece, &[600.0]).is_err());
        let dir = [Section {
            range: SectionRange::Length { from: 0.0, to: 5.0 },
            direction: Some(crate::Dir::Backward),
            feed: Some(SectionFeed::Percent(50.0)),
        }];
        assert!(apply(&lap(), &c, &dir, &[600.0]).is_err());
        let zero = [sec(SectionRange::Length { from: 0.0, to: 5.0 }, SectionFeed::Percent(0.0))];
        assert!(apply(&lap(), &c, &zero, &[600.0]).is_err());
        // A stretch on the left edge, which the lap does not touch, is reported as unused.
        let left = [sec(SectionRange::Pieces { from: 3, to: 3 }, SectionFeed::Percent(50.0))];
        let (p, a) = apply(&lap(), &c, &left, &[600.0]).unwrap();
        assert_eq!(a.unused, vec![1]);
        assert_eq!(p, lap());
    }

    #[test]
    fn an_arc_is_cut_at_the_end_of_a_stretch() {
        // A quarter circle of radius 10 about the origin as the contour, cut by a path along it.
        let seg = Seg2::Arc { center: Vec2::new(0.0, 0.0), radius: 10.0, start: 0.0, sweep: std::f64::consts::FRAC_PI_2 };
        let c = ContourRef::from_chains(&[Chain { segs: vec![seg], closed: false }], 0.01).unwrap();
        let path = Toolpath {
            moves: vec![
                Move::Rapid { to: Vec3::new(10.0, 0.0, 1.0) },
                Move::Arc { to: Vec3::new(0.0, 10.0, 1.0), center: Vec2::new(0.0, 0.0), ccw: true, feed: 500.0 },
            ],
        };
        // From 5 mm to the end of the arc (15.708 mm): the arc is cut at 5 mm = 28.6°.
        let s = [sec(SectionRange::Length { from: 5.0, to: 20.0 }, SectionFeed::Percent(40.0))];
        let (p, a) = apply(&path, &c, &s, &[500.0]).unwrap();
        let arcs: Vec<_> = p.moves.iter().filter_map(|m| if let Move::Arc { to, feed, .. } = *m { Some((to, feed)) } else { None }).collect();
        assert_eq!(arcs.len(), 2, "{arcs:?}");
        let ang = 5.0 / 10.0;
        assert!(
            (arcs[0].0.x - 10.0 * cad_geom::det::cos(ang)).abs() < 0.01 && (arcs[0].0.y - 10.0 * cad_geom::det::sin(ang)).abs() < 0.01,
            "{arcs:?}"
        );
        assert!((arcs[0].1 - 500.0).abs() < 1e-9 && (arcs[1].1 - 200.0).abs() < 1e-9);
        assert_eq!(a.highest, Some((1, 200.0)));
    }
}
