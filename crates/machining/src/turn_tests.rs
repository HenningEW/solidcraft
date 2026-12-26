//! Tests of the turning planner with numbers worked out by hand (see each test).

use cad_values::Vec3;

use crate::turn_profile::{Kind, ProfileSeg, Rect, Role};
use crate::turn_tool::{TurnSide, tests::tool_with};
use crate::turning::Hand;
use crate::*;

fn line(role: Role, from: [f64; 2], to: [f64; 2]) -> ProfileSeg {
    ProfileSeg { kind: Kind::Line, role, from, to, centre: None, radius: None, sweep: None }
}

/// Ø40 x 30 behind a Ø25 x 20 end, zero at the Ø25 end face, the part towards -Z; counter-clockwise.
fn shaft() -> Vec<Vec<ProfileSeg>> {
    vec![vec![
        line(Role::Face, [0.0, -50.0], [20.0, -50.0]),
        line(Role::Outer, [20.0, -50.0], [20.0, -20.0]),
        line(Role::Face, [20.0, -20.0], [12.5, -20.0]),
        line(Role::Outer, [12.5, -20.0], [12.5, 0.0]),
        line(Role::Face, [12.5, 0.0], [0.0, 0.0]),
        line(Role::Axis, [0.0, 0.0], [0.0, -50.0]),
    ]]
}

fn stock(r1: f64) -> Rect {
    Rect { r0: 0.0, r1, z0: -50.0, z1: 0.0 }
}

fn plan_with(part: &[Vec<ProfileSeg>], stock: Rect, tool: &Tool, params: TurnParams) -> TurnPlan {
    let req = TurnRequest { part, stock, free_z: None, chuck_at_max_z: false, tool, material: None, machine: None, params };
    plan_turning(&req).unwrap()
}

fn tool() -> Tool {
    tool_with("CNMG120408", 95.0, Hand::Right)
}

fn feeds(p: &TurnPlan) -> Vec<Vec3> {
    p.path.moves.iter().filter_map(|m| if let Move::Feed { to, .. } = m { Some(*to) } else { None }).collect()
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-6, "{a} != {b}");
}

#[test]
fn finishing_puts_the_imaginary_tip_on_the_contour() {
    // Corner radius 0.8, orientation 3: the nose centre runs 0.8 off the contour, the tip is the centre
    // moved by 0.8 towards the axis and the chuck: Ø25 gives X = 12.5 exactly, the shoulder Z = -20.
    let p = plan_with(&shaft(), stock(20.0), &tool(), TurnParams::new(TurnKind::Finish, TurnSide::Outside));
    let f = feeds(&p);
    assert!(f.iter().all(|v| v.y == 0.0));
    // The cylinder: a cut from Z about 0 to -20 at X = 12.5.
    assert!(f.iter().any(|v| (v.x - 12.5).abs() < 1e-9 && (v.z + 20.0).abs() < 1e-9), "{f:?}");
    // The front face is at Z = 0 and the cut ends on the axis by the radius: X = -0.8.
    let lowest = p.path.moves.iter().filter_map(|m| m.target().map(|t| t.x)).fold(f64::INFINITY, f64::min);
    close(lowest, -0.8);
    assert!(f.iter().any(|v| v.z.abs() < 1e-9 && v.x > 0.0), "the front face at Z 0");
    // Nothing is cut below the contour: the tip of every point stays at or above X 12.5 on the Ø25 length.
    assert!(f.iter().all(|v| !(v.z < -0.8 && v.z > -19.99) || v.x >= 12.5 - 1e-9), "{f:?}");
    // Feed per revolution of the radius rule, 0.8 for the roughness: sqrt(8 * 0.8 * 0.0063).
    assert!((p.cutting.feed - (8.0f64 * 0.8 * 0.0063).sqrt()).abs() < 1e-9);
    // The path starts with a rapid at the safe radius and ends at it (radius 20 + 2 = 22).
    assert!(matches!(p.path.moves.first(), Some(Move::Rapid { to }) if (to.x - 22.0 + 0.0).abs() < 1.0));
    assert!(matches!(p.path.moves.last(), Some(Move::Rapid { .. })));
}

fn params(kind: TurnKind) -> TurnParams {
    TurnParams::new(kind, TurnSide::Outside)
}

fn all_targets(p: &TurnPlan) -> Vec<Vec3> {
    p.path.moves.iter().filter_map(|m| m.target()).collect()
}

#[test]
fn roughing_a_stepped_shaft_takes_equal_levels_and_leaves_the_allowance() {
    // Stock Ø40, part Ø25 over 20 mm with a front face down to the axis, so the roughing reaches the axis
    // too: (20 - 0) / 2.5 = 8 levels of exactly 2.5 mm: 17.5, 15.0, ... 0.
    let mut pr = params(TurnKind::Rough);
    pr.depth = Some(2.5);
    let p = plan_with(&shaft(), stock(20.0), &tool(), pr);
    assert_eq!(p.levels.len(), 8);
    for (k, l) in p.levels.iter().enumerate() {
        close(*l, 17.5 - 2.5 * k as f64);
    }
    // The passes stay at or above the allowance: no point of the cylinder is cut below 12.8.
    let t = all_targets(&p);
    assert!(t.iter().filter(|v| v.z < -1.0 && v.z > -19.0).all(|v| v.x >= 12.8 - 1e-6 || v.z.abs() < 1e-9), "{t:?}");
}

fn tube() -> Vec<Vec<ProfileSeg>> {
    // Ø40 tube, bore Ø24 for the first 30 mm from the front face (z 0 to -30), then Ø20 to the end (z -50).
    vec![vec![
        line(Role::Face, [10.0, -50.0], [20.0, -50.0]),
        line(Role::Outer, [20.0, -50.0], [20.0, 0.0]),
        line(Role::Face, [20.0, 0.0], [12.0, 0.0]),
        line(Role::Inner, [12.0, 0.0], [12.0, -30.0]),
        line(Role::Face, [12.0, -30.0], [10.0, -30.0]),
        line(Role::Inner, [10.0, -30.0], [10.0, -50.0]),
    ]]
}

#[test]
fn finishing_inside_a_bore_keeps_the_tip_on_the_bore_radii() {
    // Right-hand bar for boring, orientation 2: the tip is the centre moved by rho outwards... the cut at the
    // Ø24 bore is at X = 12 and at the Ø20 bore at X = 10, whatever the side; the path stays on the stock's side.
    let mut pr = params(TurnKind::Finish);
    pr.side = TurnSide::Inside;
    let mut t = tool();
    t.turning.as_mut().unwrap().holder.internal = true;
    let req = TurnRequest { part: &tube(), stock: Rect { r0: 8.0, r1: 20.0, z0: -50.0, z1: 0.0 }, free_z: None, chuck_at_max_z: false, tool: &t, material: None, machine: None, params: pr };
    let p = plan_turning(&req).unwrap();
    let f = feeds(&p);
    assert!(f.iter().any(|v| (v.x - 12.0).abs() < 1e-9 && (v.z + 30.0).abs() < 1e-6), "{f:?}");
    assert!(f.iter().any(|v| (v.x - 10.0).abs() < 1e-9 && v.z < -45.0), "{f:?}");
    // Never inside the material: nothing is cut at a radius below 10 (the smallest bore).
    assert!(f.iter().all(|v| v.x >= 10.0 - 1e-9 && v.x < 20.0), "{f:?}");
}

#[test]
fn contradicting_sections_are_refused() {
    let mut pr = params(TurnKind::Finish);
    pr.sections = vec![
        Section { range: SectionRange::Length { from: 0.0, to: 20.0 }, direction: Some(Dir::Forward), feed: None },
        Section { range: SectionRange::Length { from: 10.0, to: 30.0 }, direction: Some(Dir::Backward), feed: None },
    ];
    let t = tool();
    let req = TurnRequest { part: &shaft(), stock: stock(20.0), free_z: None, chuck_at_max_z: false, tool: &t, material: None, machine: None, params: pr };
    assert!(plan_turning(&req).is_err());
}

#[test]
fn a_section_feed_switches_at_the_start_of_its_stretch() {
    let mut pr = params(TurnKind::Finish);
    pr.sections = vec![Section { range: SectionRange::Length { from: 12.5, to: 32.5 }, direction: None, feed: Some(SectionFeed::Percent(50.0)) }];
    let p = plan_with(&shaft(), stock(20.0), &tool(), pr);
    let base = p.cutting.feed;
    let at: Vec<(f64, f64)> = p.path.moves.iter().filter_map(|m| if let Move::Feed { to, feed } = m { Some((to.z, *feed)) } else { None }).collect();
    // The Ø25 cylinder lies on the chain at 12.5 to 32.5 mm: half the feed there.
    assert!(at.iter().any(|(z, f)| (z + 20.0).abs() < 1e-9 && (f - base * 0.5).abs() < 1e-9), "{at:?}");
}

#[test]
fn backward_runs_the_contour_the_other_way() {
    let mut pr = params(TurnKind::Finish);
    pr.direction = Dir::Backward;
    let p = plan_with(&shaft(), stock(20.0), &tool(), pr);
    let f = feeds(&p);
    // The first cut starts at the chuck end (Z -50 side) and the last ends on the axis at the front.
    assert!(f.first().is_some_and(|v| v.z < -20.0));
    assert!(f.last().is_some_and(|v| v.z > -1.0));
}

#[test]
fn facing_a_bar_goes_in_equal_levels_and_ends_on_the_face() {
    // Ø40 bar, the part's face at Z 0 and the stock reaching to Z +2: 2 mm to take, depth 1 -> 2 levels,
    // the last along the face itself at Z = 0 (tip). Forward cuts from the outside in, to X = -rho at the axis.
    let part = shaft();
    let st = Rect { r0: 0.0, r1: 20.0, z0: -50.0, z1: 2.0 };
    let mut pr = params(TurnKind::Face);
    pr.depth = Some(1.0);
    pr.allowance_axial = 0.0;
    let p = plan_with(&part, st, &tool(), pr);
    assert_eq!(p.levels.len(), 2);
    close(p.levels[0], 1.0);
    close(p.levels[1], 0.0);
    let f = feeds(&p);
    let last_face = f.iter().rev().find(|v| v.z.abs() < 1e-9);
    assert!(last_face.is_some(), "{f:?}");
    let lowest = all_targets(&p).iter().map(|v| v.x).fold(f64::INFINITY, f64::min);
    // The nose goes past the axis by the cone the leaning edge would leave: the 95° holder with the 80° insert
    // has its facing edge at 175°, 5° off square, so the last slab of 1 mm leaves 1 * tan(5°) = 0.0875 mm
    // at the centre; with 0.05 mm more: the tip is at -(0.8 + 0.0875 + 0.05).
    let tan5 = cad_geom::det::sin(5f64.to_radians()) / cad_geom::det::cos(5f64.to_radians());
    close(lowest, -(0.8 + tan5 + 0.05));
}

fn falling() -> Vec<Vec<ProfileSeg>> {
    // Ø40 for the first 20 mm from the front face (z 0 to -20), then Ø25 to z -50: the wall at z -20 falls away
    // at 90 degrees for a tool that comes from the front.
    vec![vec![
        line(Role::Face, [0.0, -50.0], [12.5, -50.0]),
        line(Role::Outer, [12.5, -50.0], [12.5, -20.0]),
        line(Role::Face, [12.5, -20.0], [20.0, -20.0]),
        line(Role::Outer, [20.0, -20.0], [20.0, 0.0]),
        line(Role::Face, [20.0, 0.0], [0.0, 0.0]),
        line(Role::Axis, [0.0, 0.0], [0.0, -50.0]),
    ]]
}

#[test]
fn the_relief_modes_differ_on_a_wall_the_tool_cannot_reach() {
    // Right hand 93 degrees, D insert (55 degrees): the trailing edge leans 93 + 55 - 180 = -32 degrees at most
    // (with the offset of 3 degrees: -29). A wall falling 90 degrees is 58 degrees too steep (61 with the offset).
    let run = |relief| {
        let mut pr = params(TurnKind::Finish);
        pr.relief = relief;
        plan_with(&falling(), stock(20.0), &tool_with("DNMG150408", 93.0, Hand::Right), pr)
    };
    let (ign, fol, off) = (run(Relief::Ignore), run(Relief::Follow), run(Relief::FollowOffset));
    assert!(ign.warnings.iter().any(|w| w.contains("violates")), "{:?}", ign.warnings);
    assert!(fol.warnings.iter().any(|w| w.contains("rest material")), "{:?}", fol.warnings);
    assert!(off.warnings.iter().any(|w| w.contains("rest material")), "{:?}", off.warnings);
    assert!((ign.relief[0].amount - 58.0).abs() < 1e-6, "{}", ign.relief[0].amount);
    assert!((fol.relief[0].amount - 58.0).abs() < 1e-6);
    assert!((off.relief[0].amount - 61.0).abs() < 1e-6);
    // The line of the centre path leaves the corner arc (radius 0.8 round (x, 20)) where its slope reaches the
    // limit: at height 20 + 0.8 cos(limit) and runs down to the Ø25 level 13.3 at the limit angle, so its length
    // is (20 + 0.8 cos(32 deg) - 13.3) / sin(32 deg) = 13.924 mm; with the offset (29 degrees) 15.263 mm.
    let len = |lim: f64| (20.0 + 0.8 * cad_geom::det::cos(lim.to_radians()) - 13.3) / cad_geom::det::sin(lim.to_radians());
    assert!((fol.relief[0].line - len(32.0)).abs() < 1e-6, "{}", fol.relief[0].line);
    assert!((off.relief[0].line - len(29.0)).abs() < 1e-6, "{}", off.relief[0].line);
    // Ignore keeps the straight wall: fewer moves than a path with a line.
    assert!(ign.path.moves.len() <= fol.path.moves.len());
}

#[test]
fn a_lead_in_and_out_come_in_as_arcs_and_stay_off_the_contour() {
    // Only the Ø25 cylinder (piece 1 of the chain: front face, cylinder, shoulder, ...).
    let mut pr = params(TurnKind::Finish);
    pr.contour = Some((1, 1));
    let p = plan_with(&shaft(), stock(20.0), &tool(), pr);
    let arcs = p.path.moves.iter().filter(|m| matches!(m, Move::ArcXz { .. })).count();
    // The lead-in fits (the front is free); at the far end the shoulder stands right behind the end, so the
    // lead-out has no room and is left out, said in a warning.
    assert_eq!(arcs, 1, "{:?}", p.path.moves);
    assert!(p.warnings.iter().any(|w| w.contains("lead-out")), "{:?}", p.warnings);
    assert!(all_targets(&p).iter().filter(|v| v.z < 0.0 && v.z > -20.0).all(|v| v.x >= 12.5 - 1e-9));
    // No lead: the arc is gone.
    let mut pr = params(TurnKind::Finish);
    pr.contour = Some((1, 1));
    pr.lead_in = Some(crate::params::Lead { kind: crate::params::LeadKind::None, size: 0.0, extension: 0.0 });
    pr.lead_out = pr.lead_in;
    let p = plan_with(&shaft(), stock(20.0), &tool(), pr);
    assert_eq!(p.path.moves.iter().filter(|m| matches!(m, Move::ArcXz { .. })).count(), 0);
}

#[test]
fn a_direction_chosen_by_angle_splits_the_run() {
    // The shoulder wall at Z -20 stands at +90 degrees in the contour (slope); give it backward.
    let mut pr = params(TurnKind::Finish);
    pr.sections = vec![Section {
        range: SectionRange::Angle { from: 80f64.to_radians(), to: 100f64.to_radians() },
        direction: Some(Dir::Backward),
        feed: None,
    }];
    let p = plan_with(&shaft(), stock(20.0), &tool(), pr);
    assert!(p.runs >= 3, "runs {}", p.runs);
}

#[test]
fn hostile_parameters_are_errors_not_panics() {
    let t = tool();
    for f in [f64::NAN, f64::INFINITY, -1.0, 0.0] {
        let mut pr = params(TurnKind::Rough);
        pr.depth = Some(f);
        let req = TurnRequest { part: &shaft(), stock: stock(20.0), free_z: None, chuck_at_max_z: false, tool: &t, material: None, machine: None, params: pr };
        assert!(plan_turning(&req).is_err());
        let mut pr = params(TurnKind::Finish);
        pr.clearance = f;
        pr.sections = vec![Section { range: SectionRange::Length { from: f, to: f }, direction: None, feed: Some(SectionFeed::Absolute(f)) }];
        let req = TurnRequest { part: &shaft(), stock: stock(20.0), free_z: None, chuck_at_max_z: false, tool: &t, material: None, machine: None, params: pr };
        let _ = plan_turning(&req);
    }
    let req = TurnRequest { part: &[], stock: stock(20.0), free_z: None, chuck_at_max_z: false, tool: &t, material: None, machine: None, params: params(TurnKind::Finish) };
    assert!(plan_turning(&req).is_err());
}

// ---------------------------------------------------------------------------------------------
// The grid simulation (turn_sim): no rapid touches stock, no feed goes below part plus allowance.

fn sim_run(part: &[Vec<ProfileSeg>], st: Rect, side: TurnSide, kinds: &[(TurnKind, Dir, Option<RoughStrategy>)], allowance: f64) -> Vec<String> {
    use crate::turn_sim::Sim;
    let mut t = tool();
    t.turning.as_mut().unwrap().holder.internal = side == TurnSide::Inside;
    let wedge = crate::turn_tool::turn_tool(&t, side).unwrap().wedge;
    let orientation = crate::turn_tool::turn_tool(&t, side).unwrap().orientation;
    let mut sim = Sim::new(st, part, side, false, wedge, orientation);
    let mut log = Vec::new();
    for (kind, dir, strategy) in kinds {
        let mut pr = TurnParams::new(*kind, side);
        pr.direction = *dir;
        if let Some(s) = strategy {
            pr.strategy = *s;
        }
        pr.depth = Some(2.5);
        let al = if *kind == TurnKind::Rough { 0.3 } else { 0.0 };
        pr.allowance = al;
        pr.allowance_axial = al;
        let req = TurnRequest { part, stock: st, free_z: None, chuck_at_max_z: false, tool: &t, material: None, machine: None, params: pr };
        match plan_turning(&req) {
            Ok(plan) => {
                let n = log.len();
                sim.run(&plan.path, al.max(allowance * 0.0), true);
                for l in sim.log.drain(..) {
                    log.push(format!("{kind:?} {dir:?} {strategy:?}: {l}"));
                }
                let _ = n;
            }
            Err(e) => log.push(format!("{kind:?} {dir:?}: refused: {e}")),
        }
    }
    log
}

fn face_stock() -> Rect {
    Rect { r0: 0.0, r1: 20.0, z0: -50.0, z1: 2.0 }
}

#[test]
fn no_operation_touches_stock_at_rapid_or_cuts_into_the_part() {
    let bore_stock = Rect { r0: 8.0, r1: 20.0, z0: -50.0, z1: 2.0 };
    let mut bad: Vec<String> = Vec::new();
    for dir in [Dir::Forward, Dir::Backward] {
        // Outside.
        for (kinds, label) in [
            (vec![(TurnKind::Face, dir, None)], "face"),
            (vec![(TurnKind::Rough, dir, Some(RoughStrategy::Longitudinal)), (TurnKind::Finish, dir, None)], "rough long + finish"),
            (vec![(TurnKind::Rough, dir, Some(RoughStrategy::ContourParallel)), (TurnKind::Finish, dir, None)], "rough contour + finish"),
        ] {
            for l in sim_run(&shaft(), face_stock(), TurnSide::Outside, &kinds, 0.0) {
                bad.push(format!("outside {label}: {l}"));
            }
        }
        for (kinds, label) in [
            (vec![(TurnKind::Face, dir, None)], "face"),
            (vec![(TurnKind::Rough, dir, Some(RoughStrategy::Longitudinal)), (TurnKind::Finish, dir, None)], "rough long + finish"),
            (vec![(TurnKind::Rough, dir, Some(RoughStrategy::ContourParallel)), (TurnKind::Finish, dir, None)], "rough contour + finish"),
        ] {
            for l in sim_run(&tube(), bore_stock, TurnSide::Inside, &kinds, 0.0) {
                bad.push(format!("inside {label}: {l}"));
            }
        }
    }
    assert!(bad.is_empty(), "{} problems:\n{}", bad.len(), bad.join("\n"));
}
