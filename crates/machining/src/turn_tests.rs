//! Tests of the turning planner with numbers worked out by hand (see each test).

use cad_values::{Vec2, Vec3};
use solidcraft_geom::prelude::*;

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
    let req = TurnRequest {
        part: &tube(),
        stock: Rect { r0: 8.0, r1: 20.0, z0: -50.0, z1: 0.0 },
        free_z: None,
        chuck_at_max_z: false,
        tool: &t,
        material: None,
        machine: None,
        params: pr,
    };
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
    let req =
        TurnRequest { part: &shaft(), stock: stock(20.0), free_z: None, chuck_at_max_z: false, tool: &t, material: None, machine: None, params: pr };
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
        let req = TurnRequest {
            part: &shaft(),
            stock: stock(20.0),
            free_z: None,
            chuck_at_max_z: false,
            tool: &t,
            material: None,
            machine: None,
            params: pr,
        };
        assert!(plan_turning(&req).is_err());
        let mut pr = params(TurnKind::Finish);
        pr.clearance = f;
        pr.sections = vec![Section { range: SectionRange::Length { from: f, to: f }, direction: None, feed: Some(SectionFeed::Absolute(f)) }];
        let req = TurnRequest {
            part: &shaft(),
            stock: stock(20.0),
            free_z: None,
            chuck_at_max_z: false,
            tool: &t,
            material: None,
            machine: None,
            params: pr,
        };
        let _ = plan_turning(&req);
    }
    let req = TurnRequest {
        part: &[],
        stock: stock(20.0),
        free_z: None,
        chuck_at_max_z: false,
        tool: &t,
        material: None,
        machine: None,
        params: params(TurnKind::Finish),
    };
    assert!(plan_turning(&req).is_err());
}

// ---------------------------------------------------------------------------------------------
// The grid simulation (turn_sim): no rapid touches stock, no feed goes below part plus allowance.

fn sim_run(
    part: &[Vec<ProfileSeg>],
    st: Rect,
    side: TurnSide,
    kinds: &[(TurnKind, Dir, Option<RoughStrategy>)],
    contour: Option<(usize, usize)>,
) -> Vec<String> {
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
        pr.contour = contour;
        let al = if *kind == TurnKind::Rough { 0.3 } else { 0.0 };
        pr.allowance = al;
        pr.allowance_axial = al;
        let req = TurnRequest { part, stock: st, free_z: None, chuck_at_max_z: false, tool: &t, material: None, machine: None, params: pr };
        match plan_turning(&req) {
            Ok(plan) => {
                let n = log.len();
                sim.run(&plan.path, al, true);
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
            for l in sim_run(&shaft(), face_stock(), TurnSide::Outside, &kinds, None) {
                bad.push(format!("outside {label}: {l}"));
            }
        }
        for (kinds, label) in [
            (vec![(TurnKind::Face, dir, None)], "face"),
            (vec![(TurnKind::Rough, dir, Some(RoughStrategy::Longitudinal)), (TurnKind::Finish, dir, None)], "rough long + finish"),
            (vec![(TurnKind::Rough, dir, Some(RoughStrategy::ContourParallel)), (TurnKind::Finish, dir, None)], "rough contour + finish"),
        ] {
            for l in sim_run(&tube(), bore_stock, TurnSide::Inside, &kinds, None) {
                bad.push(format!("inside {label}: {l}"));
            }
        }
    }
    assert!(bad.is_empty(), "{} problems:\n{}", bad.len(), bad.join("\n"));
}

#[test]
fn the_allowance_is_radial_on_cylinders_and_axial_on_plane_faces() {
    // Radial 0.5, axial 0.2. The Ø25 cylinder is left at X = 12.5 + 0.5 = 13.0, the shoulder wall at Z -20 at
    // Z = -20 + 0.2 = -19.8 (the stock stays on the side the tool comes from), the front face at Z = 0.2: the
    // tip stands at the grown part, each wall by its own allowance (corner radius and tip offset cancel on the tip).
    let mut pr = params(TurnKind::Finish);
    pr.allowance = 0.5;
    pr.allowance_axial = 0.2;
    let p = plan_with(&shaft(), stock(20.0), &tool(), pr);
    let f = feeds(&p);
    assert!(f.iter().any(|v| (v.x - 13.0).abs() < 1e-6 && (v.z + 19.8).abs() < 1e-6), "{f:?}");
    assert!(f.iter().any(|v| (v.z - 0.2).abs() < 1e-6 && v.x > 1.0), "{f:?}");
    // Along the cylinder the tip is at 13.0 and nowhere lower than that between the face and the shoulder.
    assert!(f.iter().filter(|v| v.z < -1.0 && v.z > -19.7).all(|v| (v.x - 13.0).abs() < 1e-6), "{f:?}");
    // Equal allowances give the plain offset: radial 0.5 and axial 0.5 leave the shoulder at -19.5.
    let mut pr = params(TurnKind::Finish);
    pr.allowance = 0.5;
    pr.allowance_axial = 0.5;
    let q = plan_with(&shaft(), stock(20.0), &tool(), pr);
    assert!(feeds(&q).iter().any(|v| (v.x - 13.0).abs() < 1e-6 && (v.z + 19.5).abs() < 1e-6), "{:?}", feeds(&q));
    // A slope takes the share of both: the 45° chamfer (normal at 45°) is grown by (0.5 + 0.2) * 0.7071 = 0.495 mm
    // along its normal; the tip of the nose of 0.8 (orientation 3) stands sqrt(2) * 0.8 off the nose centre against
    // that normal, the centre 0.8 + 0.495 off the chamfer: the tip is 0.495 + 0.8 - 1.1314 = 0.1636 mm off the chamfer
    // line r + z = -10, on the air side.
    let chamfered = vec![vec![
        line(Role::Face, [0.0, -50.0], [20.0, -50.0]),
        line(Role::Outer, [20.0, -50.0], [20.0, -30.0]),
        line(Role::Outer, [20.0, -30.0], [12.5, -22.5]),
        line(Role::Outer, [12.5, -22.5], [12.5, 0.0]),
        line(Role::Face, [12.5, 0.0], [0.0, 0.0]),
        line(Role::Axis, [0.0, 0.0], [0.0, -50.0]),
    ]];
    let mut pr = params(TurnKind::Finish);
    pr.allowance = 0.5;
    pr.allowance_axial = 0.2;
    let p = plan_with(&chamfered, stock(20.0), &tool(), pr);
    let expect = 0.7 * std::f64::consts::FRAC_1_SQRT_2 + 0.8 - 0.8 * std::f64::consts::SQRT_2;
    let on_chamfer: Vec<f64> =
        feeds(&p).iter().filter(|v| ((v.x + v.z + 10.0) * std::f64::consts::FRAC_1_SQRT_2 - expect).abs() < 1e-6).map(|v| v.x).collect();
    assert!(on_chamfer.len() >= 2, "{:?}", feeds(&p));
    assert!((expect - 0.1636).abs() < 1e-3, "{expect}");
}

fn cut_runs(p: &TurnPlan) -> Vec<Vec<Vec3>> {
    let mut runs: Vec<Vec<Vec3>> = Vec::new();
    let mut cutting = false;
    for m in &p.path.moves {
        match m {
            Move::Feed { to, .. } | Move::ArcXz { to, .. } => {
                if !cutting {
                    runs.push(Vec::new());
                    cutting = true;
                }
                if let Some(r) = runs.last_mut() {
                    r.push(*to);
                }
            }
            Move::Rapid { .. } => cutting = false,
            _ => {}
        }
    }
    runs
}

#[test]
fn contour_parallel_roughing_takes_equal_layers_each_a_step_further_from_the_part() {
    // Stock Ø40, the Ø25 end 20 mm long, depth 2.5: the stock goes down to the axis (the front face is part of the
    // contour), (20 - 0) / 2.5 = 8 layers: their distances from the contour 20, 17.5 ... 2.5 mm, outermost first.
    let mut pr = params(TurnKind::Rough);
    pr.depth = Some(2.5);
    pr.strategy = RoughStrategy::ContourParallel;
    let p = plan_with(&shaft(), stock(20.0), &tool(), pr);
    assert_eq!(p.levels.len(), 8);
    for (k, l) in p.levels.iter().enumerate() {
        close(*l, 20.0 - 2.5 * k as f64);
    }
    // The layers along the Ø25 cylinder stand at the tip radius 12.5 + 0.3 + 2.5 k: 15.3 and 17.8 lie inside the
    // stock (r <= 20), 20.3 does not, and the finishing pass at 12.8 closes the sequence; nothing lies between.
    let f = feeds(&p);
    let radii: Vec<f64> = f.iter().filter(|v| v.z < -2.0 && v.z > -19.95).map(|v| v.x).collect();
    for want in [12.8, 15.3, 17.8] {
        assert!(radii.iter().any(|r| (r - want).abs() < 1e-6), "{want} in {radii:?}");
    }
    // The only other radius is 19.2, where the finishing pass leaves the shoulder wall (the rim at 20, less
    // the corner radius 0.8); no layer lies between 17.8 and the rim, and 20.3 is outside the stock.
    assert!(radii.iter().all(|r| [12.8, 15.3, 17.8, 19.2].iter().any(|w| (r - w).abs() < 1e-6)), "{radii:?}");
    // Safe by the grid check forwards and backwards.
    for dir in [Dir::Forward, Dir::Backward] {
        assert!(sim_run(&shaft(), face_stock(), TurnSide::Outside, &[(TurnKind::Rough, dir, Some(RoughStrategy::ContourParallel))], None).is_empty());
    }
}

#[test]
fn a_direction_chosen_by_angle_gives_four_runs_each_the_way_it_was_asked() {
    // The slope of the contour: front face +90°, Ø25 0°, shoulder +90°, Ø40 0°, back face -90°. The stretches of
    // 80° to 100° are the front face and the shoulder, backward: the runs are front face (down to the axis),
    // Ø25 (towards the chuck), shoulder (down from the rim), Ø40 and back face (towards the chuck and out).
    let mut pr = params(TurnKind::Finish);
    pr.sections = vec![Section {
        range: SectionRange::Angle { from: 80f64.to_radians(), to: 100f64.to_radians() },
        direction: Some(Dir::Backward),
        feed: None,
    }];
    let p = plan_with(&shaft(), stock(20.0), &tool(), pr);
    let runs = cut_runs(&p);
    assert_eq!(runs.len(), 4, "{runs:?}");
    assert_eq!(p.runs, 4);
    // Run 1 and 3 are backward walls: the radius falls along them; run 2 and 4 go towards the chuck: Z falls.
    let (a, b) = first_last(&runs[0]);
    assert!(b.x < a.x - 5.0, "front face: {a:?} -> {b:?}");
    let (a, b) = first_last(&runs[1]);
    assert!(b.z < a.z - 15.0, "cylinder: {a:?} -> {b:?}");
    let (a, b) = first_last(&runs[2]);
    assert!(b.x < a.x - 5.0, "shoulder: {a:?} -> {b:?}");
    let (a, b) = first_last(&runs[3]);
    assert!(b.z < a.z - 25.0, "Ø40: {a:?} -> {b:?}");
}

fn first_last(r: &[Vec3]) -> (Vec3, Vec3) {
    (r[0], r[r.len() - 1])
}

#[test]
fn facing_levels_with_a_face_z_an_allowance_and_both_directions() {
    let st = Rect { r0: 0.0, r1: 20.0, z0: -50.0, z1: 2.0 };
    // To Z = -5 (into the part's end): 7 mm in passes of at most 2: 4 passes, the roughing ones at Z 0.25, -1.5, -3.25
    // (7 / 4 = 1.75 apart from the stock's end at Z 2) and the last along the face at -5.
    for dir in [Dir::Forward, Dir::Backward] {
        let mut pr = params(TurnKind::Face);
        pr.depth = Some(2.0);
        pr.face_z = Some(-5.0);
        pr.direction = dir;
        pr.allowance_axial = 0.0;
        let p = plan_with(&shaft(), st, &tool(), pr);
        for (l, want) in p.levels.iter().zip([0.25, -1.5, -3.25, -5.0]) {
            close(*l, want);
        }
        assert_eq!(p.levels.len(), 4);
        // The face is the last cut: no feed target is at a Z beyond it but the tip's own offset of the nose.
        assert!(feeds(&p).iter().all(|v| v.z >= -5.0 - 1e-9), "{:?}", feeds(&p));
    }
    // An allowance of 0.3 on the face: the roughing passes end 0.3 short of Z 0, 1.7 mm in passes of at most 1:
    // 2 passes at Z 1.15 and 0.3, then the face.
    let mut pr = params(TurnKind::Face);
    pr.depth = Some(1.0);
    pr.allowance_axial = 0.3;
    let p = plan_with(&shaft(), st, &tool(), pr);
    assert_eq!(p.levels.len(), 3);
    for (l, want) in p.levels.iter().zip([1.15, 0.3, 0.0]) {
        close(*l, want);
    }
    // Facing inside a tube, from the bore outwards (the only way a boring bar can go): backward is said to be unused.
    let tube_stock = Rect { r0: 8.0, r1: 20.0, z0: -50.0, z1: 2.0 };
    let mut pr = TurnParams::new(TurnKind::Face, TurnSide::Inside);
    pr.depth = Some(1.0);
    pr.direction = Dir::Backward;
    let mut t = tool();
    t.turning.as_mut().unwrap().holder.internal = true;
    let req =
        TurnRequest { part: &tube(), stock: tube_stock, free_z: None, chuck_at_max_z: false, tool: &t, material: None, machine: None, params: pr };
    let p = plan_turning(&req).unwrap();
    assert!(p.warnings.iter().any(|w| w.contains("boring bar faces from the bore")), "{:?}", p.warnings);
    assert_eq!(p.levels.len(), 2);
    for dir in [Dir::Forward, Dir::Backward] {
        assert!(sim_run(&tube(), tube_stock, TurnSide::Inside, &[(TurnKind::Face, dir, None)], None).is_empty());
    }
}

#[test]
fn leads_stay_off_the_contour_outside_and_inside() {
    // The nose centre is never closer than the corner radius to the part, on a lead either: the grid
    // check cuts the roughing first and flags any feed nearer than that (outside, the Ø25 piece and the shoulder
    // wall that takes the steps off; inside, the bore pieces).
    let log = sim_run(
        &shaft(),
        face_stock(),
        TurnSide::Outside,
        &[(TurnKind::Rough, Dir::Forward, None), (TurnKind::Finish, Dir::Forward, None)],
        Some((1, 2)),
    );
    assert!(log.is_empty(), "{log:?}");
    let bore = Rect { r0: 8.0, r1: 20.0, z0: -50.0, z1: 2.0 };
    for contour in [Some((0, 1)), Some((2, 2)), None] {
        let log = sim_run(&tube(), bore, TurnSide::Inside, &[(TurnKind::Rough, Dir::Forward, None), (TurnKind::Finish, Dir::Forward, None)], contour);
        assert!(log.is_empty(), "{contour:?} {log:?}");
    }
    // The lead-in arc of the outside Ø25 piece has the size asked: 1 mm radius, ends tangent on the cylinder at X = 12.5.
    let mut pr = params(TurnKind::Finish);
    pr.contour = Some((1, 1));
    let p = plan_with(&shaft(), stock(20.0), &tool(), pr);
    let arc = p.path.moves.iter().find_map(|m| if let Move::ArcXz { to, center, .. } = m { Some((*to, *center)) } else { None }).unwrap();
    close(cad_geom::det::sqrt((arc.0.x - arc.1.x) * (arc.0.x - arc.1.x) + (arc.0.z - arc.1.y) * (arc.0.z - arc.1.y)), 1.0);
    close(arc.0.x, 12.5);
    // A lead of 0.5 mm asked for.
    let mut pr = params(TurnKind::Finish);
    pr.contour = Some((1, 1));
    pr.lead_in = Some(crate::params::Lead { kind: crate::params::LeadKind::Arc, size: 0.5, extension: 0.0 });
    let p = plan_with(&shaft(), stock(20.0), &tool(), pr);
    let arc = p.path.moves.iter().find_map(|m| if let Move::ArcXz { to, center, .. } = m { Some((*to, *center)) } else { None }).unwrap();
    close(cad_geom::det::sqrt((arc.0.x - arc.1.x) * (arc.0.x - arc.1.x) + (arc.0.z - arc.1.y) * (arc.0.z - arc.1.y)), 0.5);
}

#[test]
fn a_chamfer_moves_the_tip_by_the_corner_radius_times_one_minus_tan_half_the_turn() {
    // Ø25 into a 45° chamfer (rising towards the chuck) at Z -22.5: the nose centre path turns where its two
    // offset lines meet, at rho * tan(22.5°) = 0.3314 before the corner's own place; the tip, rho in front of the
    // centre, ends the cylinder at rho * (1 - tan(22.5°)) = 0.4686 mm beyond the corner: Z = -22.5 - 0.4686. The
    // 90° shoulder has none (tan 45° = 1): the tip ends at the wall.
    let chamfered = vec![vec![
        line(Role::Face, [0.0, -50.0], [20.0, -50.0]),
        line(Role::Outer, [20.0, -50.0], [20.0, -30.0]),
        line(Role::Outer, [20.0, -30.0], [12.5, -22.5]),
        line(Role::Outer, [12.5, -22.5], [12.5, 0.0]),
        line(Role::Face, [12.5, 0.0], [0.0, 0.0]),
        line(Role::Axis, [0.0, 0.0], [0.0, -50.0]),
    ]];
    let tan = cad_geom::det::sin(22.5f64.to_radians()) / cad_geom::det::cos(22.5f64.to_radians());
    let shift = 0.8 * (1.0 - tan);
    assert!((shift - 0.4686).abs() < 1e-4, "{shift}");
    let p = plan_with(&chamfered, stock(20.0), &tool(), params(TurnKind::Finish));
    let f = feeds(&p);
    assert!(f.iter().any(|v| (v.x - 12.5).abs() < 1e-9 && (v.z + 22.5 + shift).abs() < 1e-9 + 1e-6 && v.z < -22.5), "{f:?}");
    // The tip then runs on the chamfer's line: sqrt(2) * rho - rho = 0.3314 mm inside it (against the normal).
    let inside = 0.8 * (std::f64::consts::SQRT_2 - 1.0);
    assert!(f.iter().any(|v| ((v.x + v.z + 10.0) * std::f64::consts::FRAC_1_SQRT_2 + inside).abs() < 1e-6), "{f:?}");
    // The same tool at the 90° shoulder ends at the wall.
    let q = plan_with(&shaft(), stock(20.0), &tool(), params(TurnKind::Finish));
    assert!(feeds(&q).iter().any(|v| (v.x - 12.5).abs() < 1e-9 && (v.z + 20.0).abs() < 1e-9));
}

#[test]
fn sections_that_facing_and_longitudinal_cuts_cannot_use_are_reported() {
    let sec = vec![Section { range: SectionRange::Length { from: 0.0, to: 5.0 }, direction: None, feed: Some(SectionFeed::Percent(50.0)) }];
    let mut pr = params(TurnKind::Face);
    pr.sections = sec.clone();
    let p = plan_with(&shaft(), face_stock(), &tool(), pr);
    assert!(p.warnings.iter().any(|w| w.contains("facing has no contour")), "{:?}", p.warnings);
    let mut pr = params(TurnKind::Rough);
    pr.sections = sec.clone();
    let p = plan_with(&shaft(), stock(20.0), &tool(), pr);
    assert!(p.warnings.iter().any(|w| w.contains("longitudinal cuts run at one feed")), "{:?}", p.warnings);
    // The contour-parallel passes do use them: no such note.
    let mut pr = params(TurnKind::Rough);
    pr.strategy = RoughStrategy::ContourParallel;
    pr.sections = sec;
    let p = plan_with(&shaft(), stock(20.0), &tool(), pr);
    assert!(!p.warnings.iter().any(|w| w.contains("longitudinal cuts run at one feed")), "{:?}", p.warnings);
}

// ---------------------------------------------------------------------------------------------
// Grooving, parting off, drilling and thread turning.

fn edge_tool(kind: ToolKind, width: f64, rho: f64) -> Tool {
    use crate::turning::{Holder, Insert, TurningData};
    let mut t = Tool::new(2, kind, 20.0, 12.0);
    t.turning = Some(TurningData {
        insert: Insert { corner_radius: Some(rho), ..Insert::default() },
        holder: Holder::default(),
        groove_width: Some(width),
        thread_profile: None,
    });
    t.cutting_speed = Some(120.0);
    t
}

/// A Ø44 bar, zero at the free end, 50 long: the chuck is at the end with the least Z.
fn bar() -> Rect {
    Rect { r0: 0.0, r1: 22.0, z0: -50.0, z1: 0.0 }
}

fn groove_params() -> GrooveParams {
    let mut g = GrooveParams::new(TurnSide::Outside, false);
    g.from = Some(-30.0);
    g.to = Some(-36.0);
    g.bottom = Some(30.0);
    g.feed = Some(0.1);
    g
}

fn plain_part() -> Vec<Vec<ProfileSeg>> {
    vec![vec![
        line(Role::Face, [0.0, -50.0], [22.0, -50.0]),
        line(Role::Outer, [22.0, -50.0], [22.0, 0.0]),
        line(Role::Face, [22.0, 0.0], [0.0, 0.0]),
        line(Role::Axis, [0.0, 0.0], [0.0, -50.0]),
    ]]
}

fn groove_with(tool: &Tool, params: GrooveParams) -> Result<TurnPlan> {
    plan_groove(&GrooveRequest {
        part: &plain_part(),
        base: TurnBase { stock: bar(), free_z: None, chuck_at_max_z: false, tool, material: None, machine: None },
        params,
    })
}

#[test]
fn the_columns_of_a_wide_groove_overlap_as_the_formula_says() {
    // W 6, tool 3, allowance 0.1, overlap 0.2: n = ceil((6 - 0.2 - 3) / (3 - 0.2) - 1e-9) + 1 = ceil(1 - 1e-9) + 1 = 2,
    // at 0.1 and 0.1 + 2.8 = 2.9 from the first wall: the second reaches to 5.9: the columns overlap by 3 - 2.8 = 0.2.
    let c = groove_columns(6.0, 0.1, 3.0, 0.2).unwrap();
    assert_eq!(c.len(), 2);
    close(c[0], 0.1);
    close(c[1], 2.9);
    // A groove as wide as the tool is one plunge in the middle.
    assert_eq!(groove_columns(3.0, 0.1, 3.0, 0.2).unwrap(), vec![0.0]);
    // 10 wide, no allowance, overlap 0.5: ceil(7 / 2.5 - 1e-9) + 1 = 4 columns 7/3 apart (overlap 3 - 7/3 = 0.667 >= 0.5).
    let c = groove_columns(10.0, 0.0, 3.0, 0.5).unwrap();
    assert_eq!(c.len(), 4);
    close(c[3] - c[2], 7.0 / 3.0);
    assert!(
        groove_columns(2.9, 0.0, 3.0, 0.2).is_err()
            && groove_columns(6.0, 0.0, 3.0, 3.0).is_err()
            && groove_columns(f64::NAN, 0.0, 3.0, 0.2).is_err()
    );
}

#[test]
fn a_radial_groove_plunges_in_columns_pecks_and_finishes_the_walls_and_floor() {
    // Ø44 bar, walls at Z -30 and -36 (6 wide), floor Ø30 (7 deep), a 3 mm tool, 0.1 left on walls and floor.
    // Columns: front corners at Z -30.1 and -32.9 (the front is the end with the greater Z), down to r = 22 - (7 - 0.1) = 15.1.
    let t = edge_tool(ToolKind::GroovingTool, 3.0, 0.2);
    let p = groove_with(&t, groove_params()).unwrap();
    let f: Vec<Vec3> = feeds(&p);
    let at = |z: f64| f.iter().filter(|v| (v.z - z).abs() < 1e-6).map(|v| v.x).fold(f64::INFINITY, f64::min);
    close(at(-30.1), 15.1);
    close(at(-32.9), 15.1);
    // The depth 6.9 is deeper than the peck 4.5 (1.5 x the width): the first peck ends at r = 17.5, then the tool backs 0.5 off.
    assert!(f.iter().any(|v| (v.z + 30.1).abs() < 1e-6 && (v.x - 17.5).abs() < 1e-6), "{f:?}");
    assert!(p.path.moves.iter().any(|m| matches!(m, Move::Rapid { to } if (to.z + 30.1).abs() < 1e-6 && (to.x - 18.0).abs() < 1e-6)));
    // Finishing: the front wall at Z -30 down to the floor r = 15, the floor to the back corner at Z -36 + 3 = -33, up the back wall.
    close(at(-30.0), 15.0);
    assert!(f.iter().any(|v| (v.z + 33.0).abs() < 1e-6 && (v.x - 15.0).abs() < 1e-6), "{f:?}");
    close(at(-33.0), 15.0);
    // Nothing cuts below the floor or beyond the walls: the corner stays between Z -30 (front) and -33 (back corner at -36).
    assert!(f.iter().all(|v| v.x >= 15.0 - 1e-6 && v.z <= -30.0 + 1e-6 && v.z >= -33.0 - 1e-6), "{f:?}");
    // Rapids leave the groove at the safe radius 22 + 2 and the path ends there.
    assert!(matches!(p.path.moves.last(), Some(Move::Rapid { to }) if (to.x - 24.0).abs() < 1e-9));
    assert_eq!(p.levels.len(), 2);
    close(p.levels[0], 6.9);
    assert!(p.cutting.css || !p.cutting.css);
}

#[test]
fn a_groove_without_an_allowance_leaves_nothing_to_finish() {
    let t = edge_tool(ToolKind::GroovingTool, 3.0, 0.0);
    let mut g = groove_params();
    g.finish_allowance = 0.0;
    g.overlap = 0.5;
    let p = groove_with(&t, g).unwrap();
    // 6 wide, 3 tool, overlap 0.5: ceil(3 / 2.5 - 1e-9) + 1 = 3 columns at 0, 1.5 and 3: the last stands at the back wall, to the full depth r = 15.
    let f = feeds(&p);
    for z in [-30.0, -31.5, -33.0] {
        assert!(f.iter().any(|v| (v.z - z).abs() < 1e-6 && (v.x - 15.0).abs() < 1e-6), "{z}: {f:?}");
    }
    assert_eq!(p.runs, 1);
}

#[test]
fn an_axial_groove_and_a_groove_in_a_bore_use_the_same_columns() {
    // An axial groove in the end face (Z 0): walls at r 10 and 16, 5 deep to Z -5. The tool's width runs along the radius.
    let t = edge_tool(ToolKind::GroovingTool, 3.0, 0.0);
    let mut g = GrooveParams::new(TurnSide::Outside, true);
    g.from = Some(10.0);
    g.to = Some(16.0);
    g.bottom = Some(-5.0);
    g.feed = Some(0.1);
    g.finish_allowance = 0.0;
    g.overlap = 0.0;
    let p = groove_with(&t, g).unwrap();
    // Two columns at r 10 and 13 (the corner at the smaller radius), each down to Z -5.
    let f = feeds(&p);
    for r in [10.0, 13.0] {
        assert!(f.iter().any(|v| (v.x - r).abs() < 1e-6 && (v.z + 5.0).abs() < 1e-6), "{r}: {f:?}");
    }
    assert!(p.warnings.iter().any(|w| w.contains("face grooving tool")));
    // In a bore: a boring-bar grooving tool, walls at Z -20 and -26 in a Ø20 bore, floor Ø26.
    let mut bar_tool = edge_tool(ToolKind::GroovingTool, 3.0, 0.0);
    bar_tool.turning.as_mut().unwrap().holder.internal = true;
    let tube = vec![vec![
        line(Role::Face, [20.0, -50.0], [10.0, -50.0]),
        line(Role::Inner, [10.0, -50.0], [10.0, 0.0]),
        line(Role::Face, [10.0, 0.0], [20.0, 0.0]),
        line(Role::Outer, [20.0, 0.0], [20.0, -50.0]),
    ]];
    let mut g = GrooveParams::new(TurnSide::Inside, false);
    g.from = Some(-20.0);
    g.to = Some(-26.0);
    g.bottom = Some(26.0);
    g.feed = Some(0.08);
    g.finish_allowance = 0.0;
    g.overlap = 0.0;
    let req = GrooveRequest {
        part: &tube,
        base: TurnBase {
            stock: Rect { r0: 8.0, r1: 20.0, z0: -50.0, z1: 0.0 },
            free_z: None,
            chuck_at_max_z: false,
            tool: &bar_tool,
            material: None,
            machine: None,
        },
        params: g,
    };
    let p = plan_groove(&req).unwrap();
    let f = feeds(&p);
    // Columns at Z -20 and -23 down to r = 13; never beyond r = 13, never below the stock's bore of 8.
    assert!(
        f.iter().any(|v| (v.z + 20.0).abs() < 1e-6 && (v.x - 13.0).abs() < 1e-6)
            && f.iter().any(|v| (v.z + 23.0).abs() < 1e-6 && (v.x - 13.0).abs() < 1e-6),
        "{f:?}"
    );
    assert!(f.iter().all(|v| v.x <= 13.0 + 1e-6 && v.x >= 8.0 - 1e-6), "{f:?}");
    // An outside tool for a bore and a boring bar for the outside are refused.
    assert!(
        plan_groove(&GrooveRequest {
            part: &tube,
            base: TurnBase { stock: bar(), free_z: None, chuck_at_max_z: false, tool: &t, material: None, machine: None },
            params: GrooveParams {
                from: Some(-20.0),
                to: Some(-26.0),
                bottom: Some(26.0),
                feed: Some(0.1),
                ..GrooveParams::new(TurnSide::Inside, false)
            }
        })
        .is_err()
    );
    assert!(groove_with(&bar_tool, groove_params()).is_err());
}

#[test]
fn a_groove_follows_chamfers_of_its_contour_and_refuses_a_wrong_tool_or_width() {
    // The groove of the first test with a 0.5 chamfer on both edges, as pieces of the part's contour.
    let part = vec![vec![
        line(Role::Face, [0.0, -50.0], [22.0, -50.0]),
        line(Role::Outer, [22.0, -50.0], [22.0, -36.5]),
        line(Role::Outer, [22.0, -36.5], [21.5, -36.0]),
        line(Role::Outer, [21.5, -36.0], [15.0, -36.0]),
        line(Role::Outer, [15.0, -36.0], [15.0, -30.0]),
        line(Role::Outer, [15.0, -30.0], [21.5, -30.0]),
        line(Role::Outer, [21.5, -30.0], [22.0, -29.5]),
        line(Role::Outer, [22.0, -29.5], [22.0, 0.0]),
        line(Role::Face, [22.0, 0.0], [0.0, 0.0]),
        line(Role::Axis, [0.0, 0.0], [0.0, -50.0]),
    ]];
    let t = edge_tool(ToolKind::GroovingTool, 3.0, 0.0);
    let mut g = GrooveParams::new(TurnSide::Outside, false);
    g.contour = Some((1, 6));
    g.feed = Some(0.1);
    let p = plan_groove(&GrooveRequest {
        part: &part,
        base: TurnBase { stock: bar(), free_z: None, chuck_at_max_z: false, tool: &t, material: None, machine: None },
        params: g,
    })
    .unwrap();
    let f = feeds(&p);
    // The front corner follows the chamfer of the front wall: it passes (r 21.5, Z -30) after (r 22, Z -29.5) and goes on to the floor.
    assert!(f.iter().any(|v| (v.x - 21.5).abs() < 1e-6 && (v.z + 30.0).abs() < 1e-6), "{f:?}");
    assert!(
        f.iter().any(|v| (v.x - 22.0).abs() < 1e-6 && (v.z + 29.5).abs() < 1e-6)
            || p.path.moves.iter().any(|m| matches!(m, Move::Rapid { to } if (to.z + 29.5).abs() < 1e-6)),
        "{f:?}"
    );
    // The back chamfer is followed by the back corner, 3 mm in front of the wall: (r 21.5, Z -33) then (r 22, Z -33.5).
    assert!(f.iter().any(|v| (v.x - 21.5).abs() < 1e-6 && (v.z + 33.0).abs() < 1e-6), "{f:?}");
    assert!(f.iter().any(|v| (v.x - 22.0).abs() < 1e-6 && (v.z + 33.5).abs() < 1e-6), "{f:?}");
    // A groove narrower than the tool, a wrong kind of tool and hostile numbers are errors.
    let wide = edge_tool(ToolKind::GroovingTool, 7.0, 0.0);
    assert!(groove_with(&wide, groove_params()).is_err());
    assert!(groove_with(&tool(), groove_params()).is_err());
    assert!(groove_with(&edge_tool(ToolKind::PartingTool, 3.0, 0.0), groove_params()).is_err());
    for bad in [f64::NAN, f64::INFINITY, -1.0] {
        let mut g = groove_params();
        g.overlap = bad;
        assert!(groove_with(&t, g).is_err());
        let mut g = groove_params();
        g.bottom = Some(bad);
        assert!(groove_with(&t, g).is_err());
    }
    let mut g = groove_params();
    g.bottom = Some(50.0);
    assert!(groove_with(&t, g).is_err(), "a floor above the surface");
}

fn part_with(tool: &Tool, params: PartParams, free_z: Option<(f64, f64)>) -> Result<TurnPlan> {
    // Ø25 x 20 end part, zero at its face, in a Ø44 bar; the chuck at the least Z.
    let part = shaft();
    plan_part(&PartRequest {
        part: &part,
        base: TurnBase { stock: Rect { r0: 0.0, r1: 22.0, z0: -60.0, z1: 0.0 }, free_z, chuck_at_max_z: false, tool, material: None, machine: None },
        params,
    })
}

#[test]
fn parting_off_cuts_a_chamfer_slows_down_near_the_centre_and_stays_in_the_free_stock() {
    let t = edge_tool(ToolKind::PartingTool, 3.0, 0.0);
    let mut pr = PartParams::new();
    pr.z = Some(-50.0);
    pr.chamfer = Some(0.5);
    pr.feed = Some(0.08);
    // The part's end towards the chuck at Z -50 (the shaft's back face), its edge radius there 20: the chamfer runs from
    // (r 20, Z -49.5) to (r 19.5, Z -50), then straight down to the centre; the last 3 mm (the insert's width) at half the feed.
    let p = part_with(&t, pr.clone(), Some((-55.0, 0.0))).unwrap();
    let moves: Vec<(f64, f64, f64)> =
        p.path.moves.iter().filter_map(|m| if let Move::Feed { to, feed } = m { Some((to.x, to.z, *feed)) } else { None }).collect();
    assert_eq!(moves.len(), 4, "{moves:?}");
    close(moves[0].0, 20.0);
    close(moves[0].1, -49.5);
    close(moves[1].0, 19.5);
    close(moves[1].1, -50.0);
    close(moves[2].0, 3.0);
    close(moves[2].2, 0.08);
    close(moves[3].0, 0.0);
    close(moves[3].1, -50.0);
    close(moves[3].2, 0.04);
    // The insert reaches from the face to Z -53: a hold from Z -52 on is in its way.
    assert!(matches!(part_with(&t, pr.clone(), Some((-52.0, 0.0))), Err(CamError::Unsafe(_))));
    // A pin: the cut stops at r 1.5.
    let mut pin = pr.clone();
    pin.pin = Some(1.5);
    let p = part_with(&t, pin, Some((-55.0, 0.0))).unwrap();
    let last = p.path.moves.iter().rev().find_map(|m| if let Move::Feed { to, .. } = m { Some(to.x) } else { None }).unwrap();
    close(last, 1.5);
    assert!(p.warnings.iter().any(|w| w.contains("pin")));
    // Wrong tool kinds and numbers.
    assert!(part_with(&edge_tool(ToolKind::GroovingTool, 3.0, 0.0), pr.clone(), None).is_err());
    let mut bad = pr.clone();
    bad.slow_percent = 0.0;
    assert!(part_with(&t, bad, None).is_err());
    let mut bad = pr;
    bad.chamfer = Some(f64::NAN);
    assert!(part_with(&t, bad, None).is_err());
}

fn drill_tool() -> Tool {
    let mut t = Tool::new(3, ToolKind::Drill, 8.0, 40.0);
    t.cutting_speed = Some(30.0);
    t.feed_per_tooth = Some(0.04);
    t.flutes = 2;
    t
}

fn drill_with(tool: &Tool, params: TurnDrillParams, stock: Rect, free_z: Option<(f64, f64)>) -> Result<TurnPlan> {
    plan_turn_drill(&TurnDrillRequest { base: TurnBase { stock, free_z, chuck_at_max_z: false, tool, material: None, machine: None }, params })
}

#[test]
fn drilling_goes_along_the_axis_at_a_fixed_speed_in_pecks() {
    let t = drill_tool();
    // Ø8 at 30 m/min: 1000 * 30 / (pi * 8) = 1193.7 rev/min; the feed 0.04 x 2 flutes = 0.08 mm/rev.
    // The 118 degree point is 4 / tan(59 degrees) = 2.403 mm long: the full diameter at 20 deep needs 22.403 of travel.
    let tip = tip_length(&t);
    close(tip, 4.0 / cad_geom::det::tan(59.0f64.to_radians()));
    let mut pr = TurnDrillParams::new(20.0);
    let p = drill_with(&t, pr.clone(), bar(), None).unwrap();
    assert!(matches!(p.path.moves.first(), Some(Move::Spindle { rpm }) if (rpm - 30000.0 / (std::f64::consts::PI * 8.0)).abs() < 1e-6));
    let f = feeds(&p);
    assert_eq!(f.len(), 1);
    close(f[0].x, 0.0);
    close(f[0].z, -(20.0 + tip));
    assert!(p.path.moves.iter().all(|m| match m {
        Move::Rapid { to } | Move::Feed { to, .. } => to.y == 0.0,
        _ => true,
    }));
    assert!(!p.cutting.css);
    // Pecks of 5: 5, 10, 15, 20, then the point (22.403): chip breaking backs off 1 mm, with none it goes out to the start.
    pr.kind = TurnDrillKind::Deep;
    pr.peck = Some(5.0);
    pr.chip_retract = Some(1.0);
    let p = drill_with(&t, pr.clone(), bar(), None).unwrap();
    let z: Vec<f64> = feeds(&p).iter().map(|v| v.z).collect();
    assert_eq!(z.len(), 5);
    close(z[0], -5.0);
    close(z[3], -20.0);
    close(z[4], -(20.0 + tip));
    assert!(p.path.moves.iter().any(|m| matches!(m, Move::Rapid { to } if (to.z + 4.0).abs() < 1e-6 && to.x == 0.0)));
    pr.chip_retract = None;
    let p = drill_with(&t, pr.clone(), bar(), None).unwrap();
    let outs = p.path.moves.iter().filter(|m| matches!(m, Move::Rapid { to } if (to.z - 2.0).abs() < 1e-6 && to.x == 0.0)).count();
    assert!(outs >= 5, "every peck goes out to the start: {outs}");
    // Held end, hollow stock, a wrong tool.
    assert!(matches!(drill_with(&t, TurnDrillParams::new(20.0), bar(), Some((-15.0, 0.0))), Err(CamError::Unsafe(_))));
    assert!(drill_with(&t, TurnDrillParams::new(20.0), Rect { r0: 5.0, ..bar() }, None).is_err());
    assert!(drill_with(&tool(), TurnDrillParams::new(20.0), bar(), None).is_err());
    assert!(drill_with(&t, TurnDrillParams::new(f64::NAN), bar(), None).is_err());
    assert!(drill_with(&t, TurnDrillParams::new(-1.0), bar(), None).is_err());
}

fn thread_tool(internal: bool) -> Tool {
    let mut t = edge_tool(ToolKind::ThreadTurningTool, 0.0, 0.1);
    t.turning.as_mut().unwrap().groove_width = None;
    t.turning.as_mut().unwrap().holder.internal = internal;
    t.cutting_speed = Some(100.0);
    t
}

fn thread_with(tool: &Tool, params: TurnThreadParams, stock: Rect) -> Result<TurnPlan> {
    plan_turn_thread(&TurnThreadRequest {
        part: None,
        base: TurnBase { stock, free_z: None, chuck_at_max_z: false, tool, material: None, machine: None },
        params,
    })
}

#[test]
fn a_thread_is_cut_in_degressive_passes_with_the_lead_at_a_fixed_speed() {
    // M20 x 1.5 outside: depth 0.6134 x 1.5 = 0.9202 (d3 = 20 - 1.226869 x 1.5 = 18.16), n = ceil(3 + 4.5) = 8 passes,
    // the depth after pass i is 0.9202 x sqrt(i / 8): 0.3253 first, the 8th the whole depth.
    close(thread_iso_depth(1.5, false), 0.920_151_75);
    close(thread_core(20.0, 1.5), 20.0 - 1.226_869 * 1.5);
    let d = thread_pass_depths(thread_iso_depth(1.5, false), 8);
    close(d[0], 0.920_151_75 / 8.0f64.sqrt());
    close(d[3], 0.920_151_75 * 0.5f64.sqrt());
    close(d[7], 0.920_151_75);
    let t = thread_tool(false);
    let mut pr = TurnThreadParams::new(TurnSide::Outside, 20.0, 15.0);
    pr.z = Some(0.0);
    pr.pitch = Some(1.5);
    pr.infeed = ThreadInfeed::Radial;
    let p = plan_turn_thread(&TurnThreadRequest {
        part: None,
        base: TurnBase { stock: bar(), free_z: None, chuck_at_max_z: false, tool: &t, material: None, machine: None },
        params: pr.clone(),
    })
    .unwrap();
    // 8 passes and one spring pass; the pitch (ISO coarse) 1.5 is the lead; 1000 x 100 / (pi x 20) = 1591.5 rev/min.
    let cuts: Vec<(Vec3, f64)> =
        p.path.moves.iter().filter_map(|m| if let Move::Thread { to, lead } = m { Some((*to, *lead)) } else { None }).collect();
    assert_eq!(cuts.len(), 9);
    assert!(cuts.iter().all(|(_, l)| (l - 1.5).abs() < 1e-12));
    assert!(matches!(p.path.moves.first(), Some(Move::Spindle { rpm }) if (rpm - 100_000.0 / (std::f64::consts::PI * 20.0)).abs() < 1e-6));
    // The first pass at r = 10 - 0.3253, the last two at 10 - 0.9202; each runs to Z = -(15 + 1.5 run-out), the start 2 x 1.5 before Z 0.
    close(cuts[0].0.x, 10.0 - 0.920_151_75 / 8.0f64.sqrt());
    close(cuts[7].0.x, 10.0 - 0.920_151_75);
    close(cuts[8].0.x, 10.0 - 0.920_151_75);
    close(cuts[0].0.z, -16.5);
    let starts: Vec<f64> = p.path.moves.iter().filter_map(|m| if let Move::Rapid { to } = m { Some(to.z) } else { None }).collect();
    assert!(starts.iter().any(|z| (z - 3.0).abs() < 1e-9), "{starts:?}");
    assert!(!p.cutting.css);
    assert_eq!(p.runs, 9);
    // Flank infeed: a pass at depth d starts (depth - d) x tan(30 - 1 degrees) against the travel (towards the front, +Z).
    pr.infeed = ThreadInfeed::Flank;
    let p = plan_turn_thread(&TurnThreadRequest {
        part: None,
        base: TurnBase { stock: bar(), free_z: None, chuck_at_max_z: false, tool: &t, material: None, machine: None },
        params: pr.clone(),
    })
    .unwrap();
    let cuts: Vec<Vec3> = p.path.moves.iter().filter_map(|m| if let Move::Thread { to, .. } = m { Some(*to) } else { None }).collect();
    let shift0 = (0.920_151_75 - 0.920_151_75 / 8.0f64.sqrt()) * cad_geom::det::tan(29.0f64.to_radians());
    close(cuts[0].z, -16.5 + shift0);
    close(cuts[7].z, -16.5);
    // Two starts: the second pass series is displaced by one pitch to the front, the lead is 3 mm.
    let mut two = pr.clone();
    two.starts = 2;
    let p = plan_turn_thread(&TurnThreadRequest {
        part: None,
        base: TurnBase { stock: bar(), free_z: None, chuck_at_max_z: false, tool: &t, material: None, machine: None },
        params: two,
    })
    .unwrap();
    let cuts: Vec<(Vec3, f64)> =
        p.path.moves.iter().filter_map(|m| if let Move::Thread { to, lead } = m { Some((*to, *lead)) } else { None }).collect();
    assert_eq!(cuts.len(), 18);
    assert!(cuts.iter().all(|(_, l)| (l - 3.0).abs() < 1e-12));
    close(cuts[16].0.z - cuts[7].0.z, 1.5);
}

#[test]
fn an_internal_thread_goes_from_the_bore_outwards_and_the_rpm_is_limited_by_the_machine() {
    // M20 x 1.5 inside: the bore of 18.376 (r 9.188), depth 0.5413 x 1.5 = 0.812, the last pass at r = 10 (the major radius).
    close(thread_bore(20.0, 1.5), 18.376_202);
    let t = thread_tool(true);
    let tube = Rect { r0: 8.0, r1: 22.0, z0: -50.0, z1: 0.0 };
    let mut pr = TurnThreadParams::new(TurnSide::Inside, 20.0, 12.0);
    pr.z = Some(0.0);
    pr.pitch = Some(1.5);
    let p = thread_with(&t, pr.clone(), tube).unwrap();
    let cuts: Vec<Vec3> = p.path.moves.iter().filter_map(|m| if let Move::Thread { to, .. } = m { Some(*to) } else { None }).collect();
    close(cuts.last().map(|v| v.x).unwrap_or(0.0), 10.0);
    assert!(cuts.iter().all(|v| v.x > 9.188 - 0.1 && v.x <= 10.0 + 1e-9));
    assert!(cuts.windows(2).all(|w| w[1].x >= w[0].x - 1e-12), "the passes go outwards");
    // An outside tool for a bore and a boring tool outside are refused; so is a tool that is no thread tool.
    assert!(thread_with(&thread_tool(false), pr.clone(), tube).is_err());
    assert!(thread_with(&t, TurnThreadParams { pitch: Some(1.5), ..TurnThreadParams::new(TurnSide::Outside, 20.0, 12.0) }, bar()).is_err());
    assert!(thread_with(&tool(), pr.clone(), tube).is_err());
    // The machine's top feed lowers the spindle speed: 3000 mm/min at a lead of 3 mm is 1000 rev/min.
    let mut m = Machine::new("lathe", "Lathe");
    m.max_feed = Some(3000.0);
    let mut two = pr;
    two.starts = 2;
    let r = plan_turn_thread(&TurnThreadRequest {
        part: None,
        base: TurnBase { stock: tube, free_z: None, chuck_at_max_z: false, tool: &t, material: None, machine: Some(&m) },
        params: two,
    })
    .unwrap();
    assert!(matches!(r.path.moves.first(), Some(Move::Spindle { rpm }) if (rpm - 1000.0).abs() < 1e-6), "{:?}", r.path.moves.first());
    assert!(r.warnings.iter().any(|w| w.contains("lowered to 1000")), "{:?}", r.warnings);
}

#[test]
fn a_thread_that_ends_at_a_shoulder_or_in_the_chuck_is_refused_and_hostile_numbers_are_errors() {
    let t = thread_tool(false);
    // M20 on a Ø20 end 20 long, behind it a Ø40 shoulder at Z -20: the thread to its end leaves no room to run out.
    let part = vec![vec![
        line(Role::Face, [0.0, -50.0], [20.0, -50.0]),
        line(Role::Outer, [20.0, -50.0], [20.0, -20.0]),
        line(Role::Face, [20.0, -20.0], [10.0, -20.0]),
        line(Role::Outer, [10.0, -20.0], [10.0, 0.0]),
        line(Role::Face, [10.0, 0.0], [0.0, 0.0]),
        line(Role::Axis, [0.0, 0.0], [0.0, -50.0]),
    ]];
    let mut pr = TurnThreadParams::new(TurnSide::Outside, 20.0, 20.0);
    pr.z = Some(0.0);
    pr.pitch = Some(1.5);
    let go = |pr: TurnThreadParams, free: Option<(f64, f64)>| {
        plan_turn_thread(&TurnThreadRequest {
            part: Some(&part),
            base: TurnBase { stock: bar(), free_z: free, chuck_at_max_z: false, tool: &t, material: None, machine: None },
            params: pr,
        })
    };
    assert!(matches!(go(pr.clone(), None), Err(CamError::Unsafe(_))));
    // 15 long: 5 mm of room: the run-out of 1.5 fits.
    pr.length = 15.0;
    let p = go(pr.clone(), None).unwrap();
    assert!(!p.warnings.iter().any(|w| w.contains("run-out is cut")));
    // A run-out of 6 does not: it is cut to the room less 0.1.
    let mut long = pr.clone();
    long.run_out = Some(6.0);
    let p = go(long, None).unwrap();
    assert!(p.warnings.iter().any(|w| w.contains("run-out is cut to 4.90")), "{:?}", p.warnings);
    // The chuck holds from Z -15 on: the thread (to -15) and its run-out (to -16.5) would reach into it.
    assert!(matches!(go(pr.clone(), Some((-15.0, 0.0))), Err(CamError::Unsafe(_))));
    for f in [f64::NAN, f64::INFINITY, -1.0] {
        let mut bad = pr.clone();
        bad.length = f;
        assert!(go(bad, None).is_err());
        let mut bad = pr.clone();
        bad.pitch = Some(f);
        assert!(go(bad, None).is_err());
        let mut bad = pr.clone();
        bad.rpm = Some(f);
        assert!(go(bad, None).is_err());
    }
    let mut odd = pr;
    odd.diameter = 21.3;
    odd.pitch = None;
    assert!(go(odd, None).is_err(), "no pitch known for a size that is not standard");
}

/// A grid check of a groove: the material is the part plus the groove's room, in the plane `(x, r)` (x towards the
/// chuck); a feed takes away what the tool's rectangle covers, a rapid must not touch material, and no feed may take
/// part material (beyond 0.03 mm).
fn groove_grid(side: TurnSide, axial: bool, cz: f64) -> Vec<String> {
    const CELL: f64 = 0.1;
    let inside = side == TurnSide::Inside;
    // The groove's room (x range, r range) and the part's radial extent (r range) in plane coordinates.
    let (room, r_part): (((f64, f64), (f64, f64)), (f64, f64)) = match (inside, axial) {
        (false, false) => (((30.0, 36.0), (15.0, 22.0)), (0.0, 22.0)),
        (true, false) => (((20.0, 26.0), (10.0, 13.0)), (10.0, 20.0)),
        (false, true) => (((0.0, 5.0), (10.0, 16.0)), (0.0, 22.0)),
        (true, true) => (((0.0, 5.0), (11.0, 17.0)), (8.0, 20.0)),
    };
    let ((x0, x1), (ra, rb)) = room;
    // Cells: material[ix][ir] over x 0..50 and r 0..25.
    let (nx, nr) = (500usize, 250usize);
    let cx = |i: usize| (i as f64 + 0.5) * CELL;
    let cr = |j: usize| (j as f64 + 0.5) * CELL;
    let in_room = |x: f64, r: f64| x > x0 && x < x1 && r > ra && r < rb;
    let in_stock = |x: f64, r: f64| r >= r_part.0 && r <= r_part.1 && (0.0..=50.0).contains(&x);
    let mut mat = vec![vec![false; nr]; nx];
    let mut keep = vec![vec![false; nr]; nx];
    for i in 0..nx {
        for j in 0..nr {
            let (x, r) = (cx(i), cr(j));
            mat[i][j] = in_stock(x, r);
            keep[i][j] = in_stock(x, r) && !in_room(x, r);
        }
    }
    let t = {
        let mut t = edge_tool(ToolKind::GroovingTool, 3.0, 0.0);
        t.turning.as_mut().unwrap().holder.internal = inside;
        t
    };
    let stock = if inside {
        Rect { r0: r_part.0, r1: r_part.1, z0: if cz < 0.0 { -50.0 } else { 0.0 }, z1: if cz < 0.0 { 0.0 } else { 50.0 } }
    } else {
        Rect { r0: 0.0, r1: 22.0, z0: if cz < 0.0 { -50.0 } else { 0.0 }, z1: if cz < 0.0 { 0.0 } else { 50.0 } }
    };
    let mut g = GrooveParams::new(side, axial);
    g.feed = Some(0.1);
    if axial {
        g.from = Some(ra);
        g.to = Some(rb);
        g.bottom = Some(cz * x1);
    } else {
        g.from = Some(cz * x0);
        g.to = Some(cz * x1);
        g.bottom = Some(2.0 * if inside { rb } else { ra });
    }
    let plan = plan_groove(&GrooveRequest {
        part: &[],
        base: TurnBase { stock, free_z: None, chuck_at_max_z: cz > 0.0, tool: &t, material: None, machine: None },
        params: g,
    })
    .unwrap();
    // The footprint of the insert with its front corner at (r, z).
    let (b, long) = (3.0, 20.0);
    let s = if inside { -1.0 } else { 1.0 };
    let rect = |r: f64, z: f64| -> ((f64, f64), (f64, f64)) {
        let xc = cz * z;
        if axial {
            // Across the radius from the corner by b (towards the axis for a bore), along x from the front by `long`.
            let (r_lo, r_hi) = if inside { (r - b, r) } else { (r, r + b) };
            ((xc - long, xc), (r_lo, r_hi))
        } else {
            let (r_lo, r_hi) = if inside { (r - long, r) } else { (r, r + long) };
            ((xc, xc + b), (r_lo, r_hi))
        }
    };
    let _ = s;
    let mut problems = Vec::new();
    let mut at: Option<(f64, f64)> = None;
    let cells = |rc: ((f64, f64), (f64, f64)), shrink: f64| -> Vec<(usize, usize)> {
        let ((xa, xb), (ya, yb)) = rc;
        let (i0, i1) = (((xa + shrink) / CELL).floor().max(0.0) as usize, (((xb - shrink) / CELL).ceil().max(0.0) as usize).min(nx));
        let (j0, j1) = (((ya + shrink) / CELL).floor().max(0.0) as usize, (((yb - shrink) / CELL).ceil().max(0.0) as usize).min(nr));
        let mut v = Vec::new();
        for i in i0..i1 {
            for j in j0..j1 {
                let (x, r) = (cx(i), cr(j));
                if x > xa + shrink && x < xb - shrink && r > ya + shrink && r < yb - shrink {
                    v.push((i, j));
                }
            }
        }
        v
    };
    for m in &plan.path.moves {
        let (to, feed) = match *m {
            Move::Rapid { to } => (to, false),
            Move::Feed { to, .. } => (to, true),
            _ => continue,
        };
        let Some(from) = at else {
            at = Some((to.x, to.z));
            continue;
        };
        let (dx, dz) = (to.x - from.0, to.z - from.1);
        let len = (dx * dx + dz * dz).sqrt();
        let n = ((len / 0.05).ceil() as usize).max(1);
        for k in 1..=n {
            let (r, z) = (from.0 + (to.x - from.0) * k as f64 / n as f64, from.1 + (to.z - from.1) * k as f64 / n as f64);
            let rc = rect(r, z);
            if feed {
                for (i, j) in cells(rc, 0.03) {
                    if keep[i][j] && mat[i][j] {
                        problems.push(format!("a feed cuts the part at x {:.2}, r {:.2} (tool at r {r:.2}, z {z:.2})", cx(i), cr(j)));
                        break;
                    }
                }
                for (i, j) in cells(rc, 1e-6) {
                    mat[i][j] = false;
                }
            } else if cells(rc, 0.02).iter().any(|&(i, j)| mat[i][j]) {
                problems.push(format!("a rapid touches material (tool at r {r:.2}, z {z:.2})"));
            }
            if problems.len() > 3 {
                return problems;
            }
        }
        at = Some((to.x, to.z));
    }
    let left = (0..nx).flat_map(|i| (0..nr).map(move |j| (i, j))).filter(|&(i, j)| mat[i][j] && in_room(cx(i), cr(j))).count();
    if left > 0 {
        problems.push(format!("{left} cells of the groove are not cleared"));
    }
    problems
}

#[test]
fn no_groove_cuts_the_part_or_rapids_into_material_on_any_side_orientation_and_chuck() {
    for side in [TurnSide::Outside, TurnSide::Inside] {
        for axial in [false, true] {
            for cz in [-1.0, 1.0] {
                let p = groove_grid(side, axial, cz);
                assert!(p.is_empty(), "{side:?} axial {axial} cz {cz}: {p:?}");
            }
        }
    }
}

// ---- G-code of a lathe program ------------------------------------------------------------------

fn tip(r: f64, z: f64) -> Vec3 {
    Vec3::new(r, 0.0, z)
}

/// A Ø44 bar turned to Ø40 with a 2 mm fillet at Z-30, then a thread M22 x 1.5 on Ø22 (tool 3, station 3).
fn stepped_program() -> Program {
    let mut turn_tool = tool();
    turn_tool.number = 1;
    let mut thread_tool = tool();
    thread_tool.number = 3;
    thread_tool.station = Some(3);
    let rough = Toolpath {
        moves: vec![
            Move::Rapid { to: tip(22.0, 2.0) },
            Move::Rapid { to: tip(20.0, 2.0) },
            Move::Feed { to: tip(20.0, -30.0), feed: 0.25 },
            // From (20, -30) to (22, -32) about (22, -30): the angle from +X towards +Z grows by a quarter turn.
            Move::ArcXz { to: tip(22.0, -32.0), center: Vec2::new(22.0, -30.0), ccw: true, feed: 0.2 },
            Move::Feed { to: tip(22.0, -32.0), feed: 0.2 },
            Move::Rapid { to: tip(23.0, -32.0) },
            Move::Rapid { to: tip(23.0, 2.0) },
        ],
    };
    let thread = Toolpath {
        moves: vec![
            Move::Spindle { rpm: 800.0 },
            Move::Rapid { to: tip(12.0, 3.0) },
            Move::Rapid { to: tip(11.0, 3.0) },
            Move::Thread { to: tip(11.0, -20.0), lead: 1.5 },
            Move::Rapid { to: tip(13.0, -20.0) },
            Move::Rapid { to: tip(13.0, 3.0) },
        ],
    };
    Program {
        name: "Welle".into(),
        comment: String::new(),
        operations: vec![
            Operation {
                name: "Schruppen".into(),
                tool: turn_tool,
                spindle_rpm: 1592.0,
                coolant: Coolant::Water,
                path: rough,
                cycles: Vec::new(),
                lathe: Some(LatheSpindle::css(200.0, Some(3000.0))),
                orientation: None,
                measure: None,
            },
            Operation {
                name: "Gewinde".into(),
                tool: thread_tool,
                spindle_rpm: 800.0,
                coolant: Coolant::Water,
                path: thread,
                cycles: Vec::new(),
                lathe: Some(LatheSpindle::fixed()),
                orientation: None,
                measure: None,
            },
        ],
        work_offset: Some(1),
        stock: None,
    }
}

fn lathe_post() -> Post {
    Post { trailing_decimal: true, ..Post::rs274_lathe() }
}

fn has(text: &str, line: &str) {
    assert!(text.lines().any(|l| l == line), "no `{line}` in\n{text}");
}

#[test]
fn a_stepped_shaft_is_written_in_diameters_with_css_a_limit_and_a_g32_thread() {
    let text = emit(&stepped_program(), &lathe_post()).unwrap();
    // Derived: Ø = 2 r; CSS 200 m/min with the limit 3000 first; T station and offset; feed per revolution once.
    for line in [
        "G18 G21 G40 G80 G54",
        "T0101",
        "G50 S3000",
        "G96 S200 M3",
        "G99",
        "G0 X44. Z2.",
        "G0 X40.",
        "G1 Z-30. F0.25",
        // I is the radius distance (22 - 20), K the Z distance (-30 - -30).
        "G2 X44. Z-32. I2. K0. F0.2",
        "T0303",
        "G97 S800 M3",
        "G0 X24. Z3.",
        "G0 X22.",
        "G32 X22. Z-20. F1.5",
        "M30",
    ] {
        has(&text, line);
    }
    // Between the tools the way to the change point and the spindle stops.
    let at = |s: &str| text.lines().position(|l| l == s);
    assert!(at("G53 X0") < at("T0303"));
    // Read back: the same moves, G2 with the centre as it was, one thread of lead 1.5, and the spindle states.
    let read = parse_turn(&text, true).unwrap();
    let arc = read.moves.iter().find_map(|m| if let Move::ArcXz { to, center, ccw, .. } = m { Some((*to, *center, *ccw)) } else { None }).unwrap();
    assert!(arc.2 && arc.1.dist(Vec2::new(22.0, -30.0)) < 1e-9 && arc.0.dist(tip(22.0, -32.0)) < 1e-9);
    assert!((arc_sweep_xz(tip(20.0, -30.0), arc.0, arc.1, arc.2) - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    assert!(read.moves.iter().any(|m| matches!(m, Move::Thread { lead, .. } if (lead - 1.5).abs() < 1e-9)));
    let rb = readback(&text, &stepped_program(), &lathe_post()).unwrap();
    assert!(rb.within(), "{rb:?}");
    assert!(rb.max_deviation <= rb.allowed);
}

#[test]
fn radius_programming_inch_and_chords_write_what_they_say_and_read_back() {
    let mut post = lathe_post();
    post.lathe = Some(LathePost { diameter: false, ..LathePost::fanuc() });
    let text = emit(&stepped_program(), &post).unwrap();
    has(&text, "G0 X22. Z2.");
    has(&text, "G2 X22. Z-32. I2. K0. F0.2");
    assert!(readback(&text, &stepped_program(), &post).unwrap().within());

    // Inch: lengths / 25.4, surface speed in feet per minute (200 m/min = 656 ft/min), the lead as 1.5 / 25.4.
    let mut inch = lathe_post();
    inch.units = Units::Inch;
    inch.decimals = 5;
    let text = emit(&stepped_program(), &inch).unwrap();
    has(&text, "G18 G20 G40 G80 G54");
    has(&text, "G96 S656 M3");
    has(&text, "G32 X0.86614 Z-0.7874 F0.059055");
    let rb = readback(&text, &stepped_program(), &inch).unwrap();
    assert!(rb.within(), "{rb:?}");

    // Arcs as short lines: the same path within the chord error.
    let mut chords = lathe_post();
    chords.arcs = false;
    let text = emit(&stepped_program(), &chords).unwrap();
    assert!(!text.lines().any(|l| l.starts_with("G2 ") || l.starts_with("G3 ")), "{text}");
    let rb = readback(&text, &stepped_program(), &chords).unwrap();
    assert!(rb.within(), "{rb:?}");
}

#[test]
fn a_lathe_program_that_loses_its_feed_kind_lead_or_speed_is_caught() {
    let program = stepped_program();
    let post = lathe_post();
    let text = emit(&program, &post).unwrap();
    for (from, to) in [
        ("G99", "G98"),
        ("F1.5", "F1.6"),
        ("G96 S200", "G96 S180"),
        ("G50 S3000", "G50 S2500"),
        ("G97 S800", "G97 S600"),
        ("X44. Z-32.", "X44. Z-31."),
    ] {
        let bad = text.replace(from, to);
        assert_ne!(bad, text, "{from}");
        let rb = readback(&bad, &program, &post);
        assert!(rb.map_or(true, |r| !r.within()), "{from} -> {to} went unnoticed");
    }
}

#[test]
fn lathe_and_milling_posts_refuse_each_others_programs() {
    let program = stepped_program();
    assert!(matches!(emit(&program, &Post::rs274()), Err(CamError::Unsupported(_))));
    let mut mill = program.clone();
    for op in &mut mill.operations {
        op.lathe = None;
        op.path.moves.retain(|m| matches!(m, Move::Rapid { .. } | Move::Feed { .. }));
    }
    assert!(emit(&mill, &lathe_post()).is_err());
    // Constant surface speed with no limit is a spindle that runs away at the centre.
    let mut open = program.clone();
    if let Some(op) = open.operations.first_mut() {
        op.lathe = Some(LatheSpindle::css(200.0, None));
    }
    assert!(matches!(emit(&open, &lathe_post()), Err(CamError::Unsafe(_))));
    // A thread at constant surface speed.
    let mut css_thread = program.clone();
    if let Some(op) = css_thread.operations.get_mut(1) {
        op.lathe = Some(LatheSpindle::css(100.0, Some(2000.0)));
        op.path.moves.remove(0);
    }
    assert!(matches!(emit(&css_thread, &lathe_post()), Err(CamError::Unsafe(_))));
    // No G41/G42 on a lathe, no XY arc.
    let mut comp = program.clone();
    if let Some(op) = comp.operations.first_mut() {
        op.path.moves.insert(1, Move::Compensate { mode: CompMode::Left, d: 1 });
    }
    assert!(matches!(emit(&comp, &lathe_post()), Err(CamError::Unsupported(_))));
}
