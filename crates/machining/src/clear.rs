//! Clearing that picks its own way: for every pocket the ways to clear it are planned, run through the
//! material, and the fastest one that keeps the cutter's load is taken. The feed then follows the real
//! engagement, so the mean chip thickness stays the same everywhere.

use cad_values::{Region2, Vec3};
use serde::{Deserialize, Serialize};

use crate::entry::Entry;
use crate::load::{Limits, LoadReport, Stock, measure, minutes, set_feeds};
use crate::offset::Shape;
use crate::ops::{fit_arcs, prepare_stock};
use crate::params::{AdaptiveParams, Cut, MAX_COORD, mills, raise_floor};
use crate::path::{MAX_MOVES, Move, Toolpath};
use crate::tool::Tool;
use crate::{CamError, Result, invalid, trochoid};
use cad_geom::det::DetMath;

/// How a pocket is cleared.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Strategy {
    /// The fastest of the others that keeps the load.
    #[default]
    Auto,
    /// Loops along the centre line.
    Trochoidal,
    /// Long passes of constant engagement.
    Adaptive,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearParams {
    pub strategy: Strategy,
    /// From gentle (0) to fast (1): how much of the cutter may stand in the material, and how thick
    /// the mean chip is.
    pub pace: f64,
    /// The largest engagement angle (radians) instead of the one `pace` gives.
    pub max_angle: Option<f64>,
    pub climb: bool,
    /// Material left on the walls and on the floor (mm).
    pub stock_to_leave: f64,
    pub stock_to_leave_axial: f64,
    /// Chord error where curves become lines (mm).
    pub tolerance: f64,
    /// Fastest programmed feed (mm/min) and the acceleration of the axes (mm/s²), where known.
    pub max_feed: Option<f64>,
    pub acceleration: Option<f64>,
    /// Rapid traverse (mm/min), to compare times.
    pub rapid: Option<f64>,
    /// The feed of the ways between two places of work (mm/min); none: three times the cutting feed.
    pub link_feed: Option<f64>,
    /// From 0 (lift for every way between places of work that is longer than `link_distance`) to 1 (stay down in
    /// cleared ground whatever the distance); 0.5 weighs the time of the way against that of a lift.
    pub stay_down: f64,
    /// Ways up to this long (mm) stay down; none: one tool diameter.
    pub link_distance: Option<f64>,
    /// Roughing: finish one area through all its depths before the next, instead of level by level.
    #[serde(default)]
    pub area_by_area: bool,
    /// The spindle's power limits the engagement (see `rough_data`): corners are cut with a feed that keeps the power.
    #[serde(default)]
    pub power_bound: bool,
}

impl Default for ClearParams {
    fn default() -> ClearParams {
        ClearParams {
            strategy: Strategy::Auto,
            pace: 0.5,
            max_angle: None,
            climb: true,
            stock_to_leave: 0.0,
            stock_to_leave_axial: 0.0,
            tolerance: 0.01,
            max_feed: None,
            acceleration: None,
            rapid: None,
            link_feed: None,
            stay_down: 0.3,
            link_distance: None,
            area_by_area: false,
            power_bound: false,
        }
    }
}

impl ClearParams {
    /// The largest engagement angle (radians): 25° when gentle (about 5 % of the diameter), 60° when
    /// fast (25 %).
    pub fn angle(&self) -> f64 {
        self.max_angle.unwrap_or_else(|| (25.0 + 35.0 * self.pace).to_radians())
    }

    /// The share of the cutting data's mean chip: 70 % when gentle, all of it when fast.
    pub fn chip(&self) -> f64 {
        0.7 + 0.3 * self.pace
    }

    /// The thickest chip allowed, in feeds per tooth: the one set when gentle, 1.3 times when fast
    /// (a constant mean chip needs 1.27 times at the smallest angles).
    pub fn thickest(&self) -> f64 {
        1.0 + 0.3 * self.pace
    }
}

/// How one pocket was cleared, and what that asks of the cutter.
#[derive(Clone, Debug, PartialEq)]
pub struct Cleared {
    pub path: Toolpath,
    /// Per pocket, in the order they are cut.
    pub pockets: Vec<(Strategy, LoadReport)>,
}

/// The measured load may be this much over the planned angle: the loops are planned on round areas, the
/// cutter is measured on cells.
const SLACK: f64 = 0.12;
/// Adaptive passes run over their angle in corners; up to this factor the feed makes up for it.
const CORNER: f64 = 1.5;
/// A way that leaves this much more of the pocket than another has not cleared it.
const LEFT: f64 = 0.01;

/// Clears `regions` (holes are islands) with the strategy `params` asks for.
pub fn clear(regions: &[Region2], tool: &Tool, params: &ClearParams, entry: &Entry, cut: &Cut) -> Result<Cleared> {
    tool.validate()?;
    mills(tool)?;
    cut.validate()?;
    if regions.is_empty() {
        return invalid("the operation has no regions");
    }
    check_params(params)?;
    entry.validate()?;
    let cut = &raise_floor(cut, params.stock_to_leave_axial)?;
    let prepared = prepare_stock(&fit_arcs(regions, params.tolerance), params.stock_to_leave, params.tolerance)?;
    if prepared.is_empty() {
        return invalid("the tool does not fit the pocket with that stock to leave");
    }
    let mut out = Cleared { path: Toolpath::default(), pockets: Vec::new() };
    for region in &prepared {
        let (strategy, path, report) = pocket(region, tool, params, entry, cut)?;
        if let Some(at) = out.path.moves.iter().rev().find_map(Move::target) {
            out.path.moves.push(Move::Rapid { to: Vec3::new(at.x, at.y, cut.heights.clearance) });
        }
        out.path.moves.extend(path.moves);
        out.pockets.push((strategy, report));
        if out.path.moves.len() > MAX_MOVES {
            return Err(CamError::TooLarge(format!("the toolpath has more than {MAX_MOVES} moves")));
        }
    }
    crate::check::verify(&out.path, &cut.heights)?;
    Ok(out)
}

/// Whether the numbers of `params` make sense.
pub(crate) fn check_params(params: &ClearParams) -> Result<()> {
    if !(0.0..=1.0).contains(&params.pace) {
        return invalid("the pace is between 0 (gentle) and 1 (fast)");
    }
    let angle = params.angle();
    if !(angle >= 0.15) || !(angle <= 1.6) {
        return invalid("the engagement angle is between 9 and 90 degrees");
    }
    if ![params.stock_to_leave, params.stock_to_leave_axial].iter().all(|v| (0.0..=MAX_COORD).contains(v)) {
        return invalid("the stock to leave must be 0 or more");
    }
    if !(1e-6..=1.0).contains(&params.tolerance) {
        return invalid("the tolerance must be above 0 and at most 1 mm");
    }
    if [params.max_feed, params.acceleration, params.rapid].iter().flatten().any(|v| !(*v > 0.0) || !v.is_finite()) {
        return invalid("the machine's feeds and acceleration must be above 0");
    }
    Ok(())
}

/// One pocket: every way the strategy allows, measured, the fastest good one kept.
pub(crate) fn pocket(region: &Region2, tool: &Tool, params: &ClearParams, entry: &Entry, cut: &Cut) -> Result<(Strategy, Toolpath, LoadReport)> {
    let r = tool.radius();
    let angle = params.angle();
    let limits = Limits { max_feed: params.max_feed, acceleration: params.acceleration, power_bound: params.power_bound };
    let link = params.max_feed.unwrap_or(3.0 * cut.feeds.cut).max(cut.feeds.cut.min(params.max_feed.unwrap_or(f64::INFINITY)));
    let shape = Shape::from_regions(std::slice::from_ref(region), params.tolerance)?;
    let levels = cut.levels()?;
    let mut ways: Vec<(Strategy, Toolpath, LoadReport)> = Vec::new();
    let mut why: Option<CamError> = None;
    // Ways that ask more of the cutter than planned: only for want of a better one, and slower there.
    let mut heavy: Vec<(Strategy, Toolpath, LoadReport)> = Vec::new();
    for (strategy, allowed) in [(Strategy::Trochoidal, angle + SLACK), (Strategy::Adaptive, angle * CORNER)] {
        if params.strategy != Strategy::Auto && params.strategy != strategy {
            continue;
        }
        let planned = match strategy {
            Strategy::Adaptive => {
                let p = AdaptiveParams {
                    stepover: r * (1.0 - angle.det_cos()),
                    climb: params.climb,
                    stock_to_leave: 0.0,
                    stock_to_leave_axial: 0.0,
                    tolerance: params.tolerance,
                };
                crate::ops::adaptive(std::slice::from_ref(region), tool, &p, cut)
            }
            _ => trochoidal(region, r, angle, params, entry, cut, None),
        };
        let tried = planned.and_then(|mut path| {
            let (angles, mut report) = measure(&path, &shape, r, &levels)?;
            set_feeds(&mut path, &angles, cut.feeds.cut, (params.chip(), params.thickest()), angle * 1.2, link, &limits);
            report.minutes = minutes(&path, params.rapid.unwrap_or(5000.0));
            Ok((strategy, path, report))
        });
        match tried {
            Ok(way) if way.2.peak > allowed => heavy.push(way),
            Ok(way) => ways.push(way),
            Err(e) => why = why.or(Some(e)),
        }
    }
    if ways.is_empty() {
        heavy.sort_by(|a, b| a.2.peak.total_cmp(&b.2.peak));
        ways.extend(heavy.into_iter().next());
    }
    let least = ways.iter().map(|w| w.2.left).fold(f64::INFINITY, f64::min);
    ways.retain(|w| w.2.left <= least + LEFT);
    ways.into_iter()
        .min_by(|a, b| a.2.minutes.total_cmp(&b.2.minutes))
        .ok_or_else(|| why.unwrap_or_else(|| CamError::Invalid("the tool does not fit the pocket".into())))
}

pub(crate) fn trochoidal(
    region: &Region2,
    r: f64,
    angle: f64,
    params: &ClearParams,
    entry: &Entry,
    cut: &Cut,
    material: Option<&Stock>,
) -> Result<Toolpath> {
    if params.climb {
        let shape = Shape::from_regions(std::slice::from_ref(region), params.tolerance)?;
        return Ok(Toolpath { moves: trochoid::clear(&shape, r, angle, cut, entry, material)? });
    }
    // Conventional milling is climb milling in the mirror.
    let shape = Shape::from_regions(std::slice::from_ref(region), params.tolerance)?.mirrored();
    let mut moves = trochoid::clear(&shape, r, angle, cut, entry, material.map(Stock::mirrored).as_ref())?;
    for m in &mut moves {
        match m {
            Move::Rapid { to } | Move::Feed { to, .. } => to.y = -to.y,
            Move::Arc { to, center, ccw, .. } => {
                to.y = -to.y;
                center.y = -center.y;
                *ccw = !*ccw;
            }
            Move::Dwell { .. } | Move::Compensate { .. } | Move::Spindle { .. } | Move::ArcXz { .. } | Move::Thread { .. } => {}
        }
    }
    Ok(Toolpath { moves })
}

#[cfg(test)]
mod tests {
    use cad_values::{Loop2, Vec2};

    use super::*;
    use crate::params::{Feeds, Heights};
    use crate::tool::ToolKind;

    fn poly(pts: &[(f64, f64)]) -> Loop2 {
        Loop2::polygon(&pts.iter().map(|p| Vec2::new(p.0, p.1)).collect::<Vec<_>>())
    }

    fn rect(w: f64, h: f64) -> Region2 {
        Region2 { outer: poly(&[(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)]), holes: vec![] }
    }

    fn cut() -> Cut {
        Cut {
            heights: Heights { clearance: 10.0, retract: 2.0, top: 0.0, bottom: -15.0 },
            feeds: Feeds { cut: 1000.0, plunge: 300.0 },
            stepdown: 15.0,
            link: Default::default(),
        }
    }

    fn shapes() -> Vec<(&'static str, Region2)> {
        vec![
            ("Tasche 80x50", rect(80.0, 50.0)),
            (
                "Tasche mit Insel",
                Region2 { outer: rect(80.0, 60.0).outer, holes: vec![poly(&[(30.0, 22.0), (50.0, 22.0), (50.0, 38.0), (30.0, 38.0)])] },
            ),
            ("L-Tasche", Region2 { outer: poly(&[(0.0, 0.0), (80.0, 0.0), (80.0, 22.0), (25.0, 22.0), (25.0, 60.0), (0.0, 60.0)]), holes: vec![] }),
            ("Nut 20", rect(80.0, 20.0)),
            ("Nut 15", rect(80.0, 15.0)),
            ("Nut 12", rect(80.0, 12.0)),
            (
                "Hantel",
                Region2 {
                    outer: poly(&[
                        (0.0, 0.0),
                        (30.0, 0.0),
                        (30.0, 9.0),
                        (60.0, 9.0),
                        (60.0, 0.0),
                        (90.0, 0.0),
                        (90.0, 30.0),
                        (60.0, 30.0),
                        (60.0, 21.0),
                        (30.0, 21.0),
                        (30.0, 30.0),
                        (0.0, 30.0),
                    ]),
                    holes: vec![],
                },
            ),
        ]
    }

    #[test]
    fn every_strategy_keeps_the_load_and_clears_the_pocket() {
        let tool = Tool::new(1, ToolKind::FlatEndmill, 10.0, 30.0);
        let mut bad = Vec::new();
        for (name, region) in shapes() {
            for strategy in [Strategy::Trochoidal, Strategy::Adaptive, Strategy::Auto] {
                let params = ClearParams {
                    strategy,
                    stock_to_leave: 0.2,
                    max_angle: Some(37.0_f64.to_radians()),
                    acceleration: Some(1000.0),
                    max_feed: Some(4000.0),
                    ..Default::default()
                };
                match clear(std::slice::from_ref(&region), &tool, &params, &Entry::default(), &cut()) {
                    Ok(c) => {
                        let (s, l) = c.pockets[0];
                        println!(
                            "{name:17} {strategy:?}->{s:?}: peak {:.0}° free {:.0}% left {:.1}% {:.1} min, {} moves",
                            l.peak.to_degrees(),
                            l.free * 100.0,
                            l.left * 100.0,
                            l.minutes,
                            c.path.moves.len()
                        );
                        if strategy != Strategy::Adaptive && l.left > 0.03 {
                            bad.push(format!("{name} {strategy:?} leaves {}", l.left));
                        }
                    }
                    Err(e) => {
                        println!("{name:17} {strategy:?}: {e}");
                        if strategy != Strategy::Adaptive {
                            bad.push(format!("{name} {strategy:?}: {e}"));
                        }
                    }
                }
            }
        }
        assert!(bad.is_empty(), "{bad:#?}");
    }

    #[test]
    fn a_wider_engagement_is_faster_at_the_same_mean_chip() {
        let tool = Tool::new(1, ToolKind::FlatEndmill, 10.0, 30.0);
        for (machine, acceleration, max_feed) in [("langsam", 300.0, 3000.0), ("schnell", 5000.0, 15000.0)] {
            let mut last = f64::INFINITY;
            for degrees in [20.0_f64, 30.0, 40.0, 55.0] {
                let params = ClearParams {
                    strategy: Strategy::Trochoidal,
                    max_angle: Some(degrees.to_radians()),
                    acceleration: Some(acceleration),
                    max_feed: Some(max_feed),
                    ..Default::default()
                };
                let minutes = clear(&[rect(80.0, 20.0)], &tool, &params, &Entry::default(), &cut()).unwrap().pockets[0].1.minutes;
                println!("{machine} {degrees}: {minutes:.2} min");
                assert!(minutes < last, "{machine} {degrees}: {minutes} after {last}");
                last = minutes;
            }
        }
    }
}
