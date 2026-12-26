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

fn sim_run(part: &[Vec<ProfileSeg>], st: Rect, side: TurnSide, kinds: &[(TurnKind, Dir, Option<RoughStrategy>)], contour: Option<(usize, usize)>) -> Vec<String> {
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
    let on_chamfer: Vec<f64> = feeds(&p).iter().filter(|v| ((v.x + v.z + 10.0) * std::f64::consts::FRAC_1_SQRT_2 - expect).abs() < 1e-6).map(|v| v.x).collect();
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
    pr.sections = vec![Section { range: SectionRange::Angle { from: 80f64.to_radians(), to: 100f64.to_radians() }, direction: Some(Dir::Backward), feed: None }];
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
    let req = TurnRequest { part: &tube(), stock: tube_stock, free_z: None, chuck_at_max_z: false, tool: &t, material: None, machine: None, params: pr };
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
    let log = sim_run(&shaft(), face_stock(), TurnSide::Outside, &[(TurnKind::Rough, Dir::Forward, None), (TurnKind::Finish, Dir::Forward, None)], Some((1, 2)));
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
