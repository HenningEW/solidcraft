//! Tests of the turning simulation with numbers worked out by hand (see each test).

use std::f64::consts::TAU;

use cad_values::Vec3;

use super::*;
use crate::tool::Tool;
use crate::turn_profile::{Rect, Role};
use crate::turn_tool::{tests::tool_with, turn_tool};
use crate::turning::Hand;
use crate::workholding::{HoldEnd, HoldKind, Workholding};
use crate::*;

fn feed(r: f64, z: f64) -> Move {
    Move::Feed { to: Vec3::new(r, 0.0, z), feed: 0.2 }
}

fn rapid(r: f64, z: f64) -> Move {
    Move::Rapid { to: Vec3::new(r, 0.0, z) }
}

fn path(moves: Vec<Move>) -> Toolpath {
    Toolpath { moves }
}

/// A sharp insert with its imaginary tip at the nose centre: a 90° main edge, a 55° point.
fn sharp() -> CutterSpec {
    let w = Wedge {
        lo: std::f64::consts::FRAC_PI_2,
        hi: std::f64::consts::FRAC_PI_2 + 55f64.to_radians(),
        rho: 0.0,
        edge: 15.0,
        round: false,
        hand: Hand::Right,
        clearance: None,
        tip: (0.0, 0.0),
        kappa_known: true,
    };
    CutterSpec::Insert { wedge: w, orientation: 9, shank: None, holder_length: 60.0 }
}

fn bar() -> Rect {
    Rect { r0: 0.0, r1: 20.0, z0: -50.0, z1: 0.0 }
}

fn lathe(stock: Rect, zones: Vec<Zone>) -> Lathe {
    Lathe::new(&stock, zones, Options::default()).unwrap()
}

fn real_wedge(hand: Hand) -> Wedge {
    turn_tool(&tool_with("DNMG150408", 93.0, hand), TurnSide::Outside).unwrap().wedge
}

/// A step: Ø25 from the front face z = 0 to the shoulder at z = -20 (the sharp tip at r 12.5 all the way, then out).
fn step_path() -> Toolpath {
    path(vec![rapid(25.0, 2.0), rapid(12.5, 2.0), feed(12.5, -20.0), feed(21.0, -20.0), rapid(25.0, -20.0), rapid(25.0, 2.0)])
}

#[test]
fn a_stepped_cylinder_loses_pi_times_the_difference_of_the_squares_times_the_length() {
    // Ø40 stock, cut down to Ø25 over 20 mm with a sharp tip: V = pi (20^2 - 12.5^2) 20 = 15315.6 mm^3.
    // The cell edge lies on the shoulder (-20 is a multiple of 0.1), so only rounding is left.
    let mut l = lathe(bar(), vec![]);
    let cutter = Cutter::new(&sharp(), TurnSide::Outside, false).unwrap();
    let out = l.run(0, &cutter, &step_path());
    let want = PI * (20.0 * 20.0 - 12.5 * 12.5) * 20.0;
    assert!((out.removed - want).abs() < 1e-3 * want, "removed {} wanted {want}", out.removed);
    assert!((l.initial_volume() - PI * 400.0 * 50.0).abs() < 1e-6);
    assert_eq!(out.collisions, 0, "{:?}", l.collisions());
    // The runs: a Ø25 stretch of 20 mm and the Ø40 stretch of 30.
    let runs = l.runs(1e-6, 50);
    assert_eq!(runs.len(), 2, "{runs:?}");
    assert!((runs[1].z1 - 0.0).abs() < 1e-9 && (runs[1].rings[0].1 - 12.5).abs() < 1e-9 && (runs[0].rings[0].1 - 20.0).abs() < 1e-9);
}

#[test]
fn the_nose_radius_leaves_the_corner_of_the_shoulder() {
    // A radius of 0.8 in the corner: the area missing from the sharp corner is (1 - pi/4) rho^2, turned about the centroid
    // at about r = 12.5 + 0.22 rho... checked with bounds: more than the sharp cut leaves, less than 0.3 mm^2 x 2 pi x 13.
    let mut w = real_wedge(Hand::Right);
    w.rho = 0.8;
    let spec = CutterSpec::Insert { wedge: w, orientation: 9, shank: None, holder_length: 60.0 };
    let cutter = Cutter::new(&spec, TurnSide::Outside, false).unwrap();
    // With orientation 9 the programmed point is the nose centre: go to 12.5 + 0.8 and the shoulder at -20 + 0.8.
    let mut l = lathe(bar(), vec![]);
    l.run(0, &cutter, &path(vec![rapid(25.0, 2.0), rapid(13.3, 2.0), feed(13.3, -19.2), feed(21.0, -19.2)]));
    let ideal = PI * (20.0 * 20.0 - 12.5 * 12.5) * 20.0;
    let left = ideal - (l.initial_volume() - l.volume());
    // The corner: (1 - pi/4) 0.8^2 = 0.1373 mm^2 with its centroid about 0.23 mm off the walls: ring volume about 2 pi 12.8 x 0.1373 = 11.
    assert!(left > 5.0 && left < 25.0, "{left}");
}

#[test]
fn a_holder_of_the_wrong_hand_stands_in_the_stock_and_the_right_one_does_not() {
    let (r, l, z) = (real_wedge(Hand::Right), real_wedge(Hand::Left), 2.0);
    for (wedge, hand, expect) in [(r, "right", false), (l, "left", true)] {
        let spec = CutterSpec::Insert { wedge, orientation: 3, shank: Some(20.0), holder_length: 60.0 };
        let cutter = Cutter::new(&spec, TurnSide::Outside, false).unwrap();
        let mut lat = lathe(bar(), vec![]);
        // Down to r 25 at the free end, then in to the tip at r 15 (above the stock's surface 20: all air): the tip stands at z = 2.
        lat.run(0, &cutter, &path(vec![rapid(26.0, z), rapid(15.0, z)]));
        let hits = lat.collisions().0.iter().filter(|c| c.kind == CollisionKind::HolderInMaterial).count();
        assert_eq!(hits > 0, expect, "{hand}: {:?}", lat.collisions());
    }
}

#[test]
fn a_rapid_through_the_material_is_found_and_one_in_the_air_is_not() {
    let cutter = Cutter::new(&sharp(), TurnSide::Outside, false).unwrap();
    let mut l = lathe(bar(), vec![]);
    let out = l.run(0, &cutter, &path(vec![rapid(25.0, 2.0), rapid(10.0, -30.0)]));
    assert!(out.collisions >= 1);
    let c = &l.collisions().0[0];
    assert_eq!((c.kind, c.rapid, c.mv), (CollisionKind::RapidInMaterial, true, 1));
    assert!(c.at[0] < 20.0 + 1.0 && c.depth > 0.05);
    let mut l = lathe(bar(), vec![]);
    let out = l.run(0, &cutter, &path(vec![rapid(25.0, 2.0), rapid(22.0, -30.0), rapid(22.0, 2.0)]));
    assert_eq!(out.collisions, 0, "{:?}", l.collisions());
}

#[test]
fn the_jaws_and_the_grip_of_the_chuck_are_locked_zones() {
    // Chuck on the far end (z -50 .. -30 gripped), Ø100 holder with a 30 mm body behind.
    let hold = Workholding {
        kind: HoldKind::Chuck,
        end: HoldEnd::Min,
        length: 20.0,
        diameter: 100.0,
        depth: 0.0,
        jaws: 0,
        jaw_width: 0.0,
        jaw_height: 0.0,
        body_length: 30.0,
    };
    let zones = hold.zones(&bar());
    let cutter = Cutter::new(&sharp(), TurnSide::Outside, false).unwrap();
    // A rapid to r 30 at z -40: in the jaws (r 20 .. 50, z -50 .. -30), where there is no stock.
    let mut l = lathe(bar(), zones.clone());
    l.run(0, &cutter, &path(vec![rapid(60.0, -40.0), rapid(30.0, -40.0)]));
    assert!(l.collisions().0.iter().any(|c| c.kind == CollisionKind::ToolInZone(ZoneRole::Jaws)), "{:?}", l.collisions());
    // A cut into the gripped stock (r 10 at z -40) is in the grip.
    let mut l = lathe(bar(), zones.clone());
    l.run(0, &cutter, &path(vec![rapid(25.0, -29.0), feed(10.0, -29.0), feed(10.0, -40.0)]));
    assert!(l.collisions().0.iter().any(|c| c.kind == CollisionKind::ToolInZone(ZoneRole::Grip)), "{:?}", l.collisions());
    // In the free part, away from the chuck, nothing.
    let mut l = lathe(bar(), zones);
    l.run(0, &cutter, &path(vec![rapid(25.0, 2.0), rapid(15.0, 2.0), feed(15.0, -20.0), rapid(25.0, -20.0)]));
    assert!(l.collisions().0.is_empty(), "{:?}", l.collisions());
}

#[test]
fn a_thread_leaves_the_crests_and_removes_the_rings_by_pappus() {
    // M20 x 2 outside, depth 0.6134 x 2 = 1.2268: the tool tip runs at r = 10 - 1.2268 = 8.7732 over 20 mm.
    // The profile: flat 0.25 at the tip, widening with tan 30° on each side: at the crest radius 10 it is
    // 0.25 + 2 x 1.2268 x tan 30° = 1.6666 mm wide, so the crest stays 0.3334 wide. One groove is a trapezoid of the area
    // 1.2268 x (0.25 + 1.6666) / 2 = 1.1757 mm^2 whose centroid is at (0.25 + 2 x 1.6666) / (3 x 1.9166) x 1.2268 = 0.7646 above the tip.
    let d = 0.6134 * 2.0;
    let rt = 10.0 - d;
    let stock = Rect { r0: 0.0, r1: 10.0, z0: -30.0, z1: 0.0 };
    let spec = CutterSpec::Thread { angle: 60.0, pitch: 2.0 };
    let cutter = Cutter::new(&spec, TurnSide::Outside, false).unwrap();
    let mut l = Lathe::new(&stock, vec![], Options { cell: 0.02, tolerance: 0.05 }).unwrap();
    let out = l.run(0, &cutter, &path(vec![rapid(12.0, 2.0), rapid(rt, 2.0), Move::Thread { to: Vec3::new(rt, 0.0, -20.0), lead: 2.0 }]));
    let area = d * (0.25 + (0.25 + 2.0 * d * det::tan(30f64.to_radians()))) / 2.0;
    let wt = 0.25 + 2.0 * d * det::tan(30f64.to_radians());
    let centroid = 10.0 - d + d * (0.25 + 2.0 * wt) / (3.0 * (0.25 + wt));
    let ring = area * TAU * centroid;
    // Grooves at z = 0 (half in the stock), -2, ..., -20 (ten in full).
    let want = 10.5 * ring;
    assert!((out.removed - want).abs() < 0.02 * want, "removed {} wanted {want}", out.removed);
    // Crest between two grooves: z = -1 is untouched (r 10), the groove's centre z = -4 is at the tip radius.
    let at = |z: f64| l.grid.cols[((z - stock.z0) / l.grid.dz).floor() as usize][0].1;
    assert!((at(-1.0) - 10.0).abs() < 1e-9 && (at(-4.0) - rt).abs() < 1e-6, "{} {}", at(-1.0), at(-4.0));
    assert_eq!(l.threaded().len(), 1);
}

#[test]
fn an_axial_groove_splits_the_columns_into_two_rings() {
    // A blade 4 wide with its front corner at r 8 plunges to z = -10: r 8 .. 12 is gone over 10 mm: V = pi (12^2 - 8^2) 10.
    let cutter = Cutter::new(&CutterSpec::Blade { width: 4.0, rho: 0.0, axial: true }, TurnSide::Outside, false).unwrap();
    let mut l = lathe(bar(), vec![]);
    l.run(0, &cutter, &path(vec![rapid(8.0, 2.0), feed(8.0, -10.0), rapid(8.0, 2.0)]));
    let want = PI * (144.0 - 64.0) * 10.0;
    let got = l.initial_volume() - l.volume();
    assert!((got - want).abs() < 2e-3 * want, "{got} {want}");
    let col = &l.grid.cols[((-5.0 - bar().z0) / l.grid.dz) as usize];
    assert_eq!(col, &vec![(0.0, 8.0), (12.0, 20.0)]);
}

#[test]
fn a_radial_groove_has_the_blade_width_towards_the_chuck() {
    // Front corner at z = -20, 3 wide, cut down to r 15: the rings r 15 .. 20 over z -23 .. -20.
    let cutter = Cutter::new(&CutterSpec::Blade { width: 3.0, rho: 0.0, axial: false }, TurnSide::Outside, false).unwrap();
    let mut l = lathe(bar(), vec![]);
    l.run(0, &cutter, &path(vec![rapid(25.0, -20.0), feed(15.0, -20.0), rapid(25.0, -20.0)]));
    let want = PI * (400.0 - 225.0) * 3.0;
    assert!((l.initial_volume() - l.volume() - want).abs() < 2e-3 * want);
    let runs = l.runs(1e-6, 10);
    let groove = runs.iter().find(|r| r.rings[0].1 < 16.0).unwrap();
    assert!((groove.z0 + 23.0).abs() < 1e-6 && (groove.z1 + 20.0).abs() < 1e-6, "{runs:?}");
}

#[test]
fn a_drill_makes_a_bore_with_a_cone_at_its_end() {
    // Ø10 drill, 118° point, to the tip at z = -20: cylinder of 5 mm radius from z 0 to -(20 - cone), cone length 5 / tan 59° = 3.0045.
    let cutter = Cutter::new(&CutterSpec::Drill { diameter: 10.0, tip_angle: 118.0 }, TurnSide::Outside, false).unwrap();
    let mut l = lathe(bar(), vec![]);
    l.run(0, &cutter, &path(vec![rapid(0.0, 2.0), feed(0.0, -20.0), rapid(0.0, 2.0)]));
    let cone = 5.0 / det::tan(59f64.to_radians());
    let want = PI * 25.0 * (20.0 - cone) + PI * 25.0 * cone / 3.0;
    let got = l.initial_volume() - l.volume();
    assert!((got - want).abs() < 0.01 * want, "{got} {want}");
}

#[test]
fn a_bore_is_cut_from_the_inside_with_the_inside_frame() {
    // A tube Ø40 / Ø16: a boring tip at r 8 going to r 10 over z 0 .. -20 takes pi (10^2 - 8^2) 20.
    let tube = Rect { r0: 8.0, r1: 20.0, z0: -50.0, z1: 0.0 };
    let cutter = Cutter::new(&sharp(), TurnSide::Inside, false).unwrap();
    let mut l = lathe(tube, vec![]);
    let out = l.run(0, &cutter, &path(vec![rapid(7.0, 2.0), rapid(10.0, 2.0), feed(10.0, -20.0), feed(7.0, -20.0)]));
    let want = PI * (100.0 - 64.0) * 20.0;
    assert!((out.removed - want).abs() < 2e-3 * want, "{} {want}", out.removed);
}

#[test]
fn the_chuck_at_the_other_end_mirrors_everything() {
    let mut l = lathe(Rect { r0: 0.0, r1: 20.0, z0: 0.0, z1: 50.0 }, vec![]);
    let cutter = Cutter::new(&sharp(), TurnSide::Outside, true).unwrap();
    // Mirror image of the step: the free end is at z = 0, the chuck at z = 50.
    let out = l.run(0, &cutter, &path(vec![rapid(25.0, -2.0), rapid(12.5, -2.0), feed(12.5, 20.0), feed(21.0, 20.0)]));
    let want = PI * (400.0 - 156.25) * 20.0;
    assert!((out.removed - want).abs() < 1e-3 * want, "{}", out.removed);
}

fn line(role: Role, from: [f64; 2], to: [f64; 2]) -> ProfileSeg {
    ProfileSeg { kind: Kind::Line, role, from, to, centre: None, radius: None, sweep: None }
}

/// The part of the first tests: Ø25 from z 0 to -20, Ø40 from -20 to -50.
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

#[test]
fn the_contour_gives_signed_distances_and_the_radii_at_a_z() {
    let c = Contour::new(&shaft()).unwrap();
    assert_eq!(c.intervals_at(-10.0), vec![(0.0, 12.5)]);
    assert_eq!(c.intervals_at(-30.0), vec![(0.0, 20.0)]);
    assert!((c.signed(14.5, -10.0) - 2.0).abs() < 1e-9);
    assert!((c.signed(10.0, -10.0) + 2.5).abs() < 1e-9);
    // Beside the shoulder the distance is to the wall, not the difference of the radii.
    assert!((c.signed(16.0, -19.0) - 1.0).abs() < 1e-9, "{}", c.signed(16.0, -19.0));
    assert_eq!(c.z_range(), (-50.0, 0.0));
}

#[test]
fn the_comparison_finds_rest_and_overcut_and_skips_the_locked_and_threaded_stretches() {
    let contour = Contour::new(&shaft()).unwrap();
    let cutter = Cutter::new(&sharp(), TurnSide::Outside, false).unwrap();
    let cmp = Compare { allowance: 0.0, tolerance: 0.15, z_range: (-50.0, 0.0), skip: vec![] };
    // The exact step: nothing beyond the tolerance (the sharp tip leaves no corner).
    let mut l = lathe(bar(), vec![]);
    l.run(0, &cutter, &step_path());
    let d = l.deviation(&contour, &cmp);
    assert!(d.max_rest < 0.15 && d.max_overcut < 0.15 && d.regions.is_empty(), "{d:?}");
    // Left 1 mm on the cylinder: rest of 1 mm, one region, volume pi (13.5^2 - 12.5^2) 20 = 1633.6.
    let mut l = lathe(bar(), vec![]);
    l.run(0, &cutter, &path(vec![rapid(25.0, 2.0), rapid(13.5, 2.0), feed(13.5, -20.0), feed(21.0, -20.0)]));
    let d = l.deviation(&contour, &cmp);
    assert!((d.max_rest - 1.0).abs() < 0.11, "{d:?}");
    assert!(d.regions.iter().any(|r| r.kind == Deviating::Rest && r.max > 0.9));
    assert!((d.rest_volume - PI * (13.5 * 13.5 - 156.25) * 20.0).abs() < 0.02 * 1633.6, "{}", d.rest_volume);
    // The allowance of 1 mm makes it no deviation.
    let ok = l.deviation(&contour, &Compare { allowance: 1.0, ..cmp.clone() });
    assert!(ok.regions.is_empty(), "{ok:?}");
    // Cut 1 mm too deep: an overcut of 1 mm.
    let mut l = lathe(bar(), vec![]);
    l.run(0, &cutter, &path(vec![rapid(25.0, 2.0), rapid(11.5, 2.0), feed(11.5, -20.0), feed(21.0, -20.0)]));
    let d = l.deviation(&contour, &cmp);
    assert!((d.max_overcut - 1.0).abs() < 0.11, "{d:?}");
    assert!(d.regions.iter().any(|r| r.kind == Deviating::Overcut));
    // The stretch of the overcut left out: nothing is reported there.
    let skipped = l.deviation(&contour, &Compare { skip: vec![(-21.0, 1.0)], ..cmp });
    assert!(skipped.regions.is_empty() && skipped.max_overcut < 0.15, "{skipped:?}");
}

#[test]
fn hostile_sizes_are_refused_not_followed() {
    assert!(Lathe::new(&bar(), vec![], Options { cell: 0.0, tolerance: 0.05 }).is_err());
    assert!(Lathe::new(&bar(), vec![], Options { cell: f64::NAN, tolerance: 0.05 }).is_err());
    assert!(Lathe::new(&bar(), vec![], Options { cell: 1e-9, tolerance: 0.05 }).is_err());
    assert!(Lathe::new(&bar(), vec![], Options { cell: 0.1, tolerance: -1.0 }).is_err());
    assert!(Lathe::new(&Rect { r0: 5.0, r1: 1.0, z0: 0.0, z1: 1.0 }, vec![], Options::default()).is_err());
    assert!(Cutter::new(&CutterSpec::Drill { diameter: 0.0, tip_angle: 118.0 }, TurnSide::Outside, false).is_err());
    assert!(Cutter::new(&CutterSpec::Blade { width: f64::INFINITY, rho: 0.0, axial: false }, TurnSide::Outside, false).is_err());
    assert!(Cutter::new(&CutterSpec::Thread { angle: 60.0, pitch: -1.0 }, TurnSide::Outside, false).is_err());
    // A path with absurd numbers does not hang or panic.
    let cutter = Cutter::new(&sharp(), TurnSide::Outside, false).unwrap();
    let mut l = lathe(bar(), vec![]);
    l.run(0, &cutter, &path(vec![rapid(1e9, 1e9), feed(-1e9, -1e9)]));
}

fn planned(
    kind: TurnKind,
    side: TurnSide,
    stock: Rect,
    part: &[Vec<ProfileSeg>],
    tool: &Tool,
    allowance: f64,
    contour: Option<(usize, usize)>,
) -> Toolpath {
    let mut pr = TurnParams::new(kind, side);
    pr.depth = Some(2.5);
    pr.allowance = allowance;
    pr.allowance_axial = allowance;
    pr.contour = contour;
    let req = TurnRequest { part, stock, free_z: None, chuck_at_max_z: false, tool, material: None, machine: None, params: pr };
    plan_turning(&req).unwrap().path
}

#[test]
fn the_planners_own_paths_run_without_collision_and_without_overcut() {
    // The false alarm check: roughing (0.3 left) and finishing of the shaft, then facing the end, with a 95° tool and holder.
    let part = shaft();
    let stock = Rect { r0: 0.0, r1: 20.0, z0: -50.0, z1: 2.0 };
    let tool = tool_with("CNMG120408", 95.0, Hand::Right);
    let tt = turn_tool(&tool, TurnSide::Outside).unwrap();
    let spec = CutterSpec::Insert { wedge: tt.wedge, orientation: tt.orientation, shank: Some(20.0), holder_length: 50.0 };
    let cutter = Cutter::new(&spec, TurnSide::Outside, false).unwrap();
    let mut l = lathe(stock, vec![]);
    let contour = Contour::new(&part).unwrap();
    let cmp = Compare { allowance: 0.0, tolerance: 0.15, z_range: (-50.0, 0.0), skip: vec![] };
    let mut removed = 0.0;
    for (n, (kind, al)) in [(TurnKind::Face, 0.0), (TurnKind::Rough, 0.3), (TurnKind::Finish, 0.0)].into_iter().enumerate() {
        let p = planned(kind, TurnSide::Outside, stock, &part, &tool, al, None);
        let out = l.run(n, &cutter, &p);
        removed += out.removed;
        assert_eq!(out.collisions, 0, "{kind:?}: {:?}", l.collisions());
        let d = l.deviation(&contour, &Compare { allowance: al, ..cmp.clone() });
        eprintln!("{kind:?}: removed {:.1} rest {:.3} overcut {:.3} regions {:?}", out.removed, d.max_rest, d.max_overcut, d.regions);
        assert!(d.max_overcut < 0.15, "{kind:?}: overcut {d:?}");
        if kind == TurnKind::Rough {
            // The roughing leaves the allowance (0.3) plus the little the stepping of the passes leaves; never more than a pass.
            assert!(d.max_rest < 0.3 + 2.5 + 0.2, "{d:?}");
        }
    }
    assert!(removed > 0.0);
}

#[test]
fn the_planners_bore_runs_without_collision_with_the_boring_bar() {
    use crate::turn_tool::tests::tool_with;
    let part: Vec<Vec<ProfileSeg>> = vec![vec![
        line(Role::Face, [10.0, -40.0], [20.0, -40.0]),
        line(Role::Outer, [20.0, -40.0], [20.0, 0.0]),
        line(Role::Face, [20.0, 0.0], [10.0, 0.0]),
        line(Role::Inner, [10.0, 0.0], [10.0, -40.0]),
    ]];
    let stock = Rect { r0: 8.0, r1: 20.0, z0: -45.0, z1: 0.0 };
    let mut tool = tool_with("CCMT09T304", 95.0, Hand::Right);
    if let Some(t) = tool.turning.as_mut() {
        t.holder.internal = true;
    }
    let tt = turn_tool(&tool, TurnSide::Inside).unwrap();
    let spec = CutterSpec::Insert { wedge: tt.wedge, orientation: tt.orientation, shank: Some(6.0), holder_length: 40.0 };
    let cutter = Cutter::new(&spec, TurnSide::Inside, false).unwrap();
    let mut l = lathe(stock, vec![]);
    let contour = Contour::new(&part).unwrap();
    for (n, (kind, al)) in [(TurnKind::Rough, 0.2), (TurnKind::Finish, 0.0)].into_iter().enumerate() {
        let p = planned(kind, TurnSide::Inside, stock, &part, &tool, al, None);
        let out = l.run(n, &cutter, &p);
        assert_eq!(out.collisions, 0, "{kind:?}: {:?}", l.collisions());
        let d = l.deviation(&contour, &Compare { allowance: al, tolerance: 0.15, z_range: (-40.0, 0.0), skip: vec![] });
        eprintln!("{kind:?}: removed {:.1} rest {:.3} overcut {:.3} {:?}", out.removed, d.max_rest, d.max_overcut, d.regions);
        assert!(d.max_overcut < 0.15, "{kind:?}: {d:?}");
    }
}

/// What one operation of [`scenario`] did.
struct Ran {
    kind: TurnKind,
    collisions: Vec<crate::turn_simulate::Collision>,
    overcut: f64,
    path: Toolpath,
    warnings: Vec<String>,
}

/// The setup of the engine's turning tests: Ø44 stock from z `z0` to 1, the shaft of `shaft()` (Ø25 x 20, Ø40 x 30, ending at z -50), a chuck
/// of `grip` mm holding the far end of the stock (`None`: nothing is held), a DNMG tool of the hand and the approach angle with a 20 mm shank
/// and a holder of `holder` mm; facing, roughing (0.5 left) and finishing, each simulated on the stock the one before left.
fn scenario(z0: f64, grip: Option<f64>, hand: Hand, kappa: f64, dir: Dir, holder: f64) -> Vec<Ran> {
    scenario_with(&shaft(), z0, grip, hand, kappa, dir, holder, RoughStrategy::Longitudinal)
}

#[allow(clippy::too_many_arguments)]
fn scenario_with(
    part: &[Vec<ProfileSeg>],
    z0: f64,
    grip: Option<f64>,
    hand: Hand,
    kappa: f64,
    dir: Dir,
    holder: f64,
    strategy: RoughStrategy,
) -> Vec<Ran> {
    let stock = Rect { r0: 0.0, r1: 22.0, z0, z1: 1.0 };
    let hold = grip.map(|length| Workholding {
        kind: HoldKind::Chuck,
        end: HoldEnd::Min,
        length,
        diameter: 100.0,
        depth: 0.0,
        jaws: 0,
        jaw_width: 0.0,
        jaw_height: 0.0,
        body_length: 30.0,
    });
    let tool = tool_with("DNMG150408", kappa, hand);
    let tt = turn_tool(&tool, TurnSide::Outside).unwrap();
    let spec = CutterSpec::Insert { wedge: tt.wedge, orientation: tt.orientation, shank: Some(20.0), holder_length: holder };
    let cutter = Cutter::new(&spec, TurnSide::Outside, false).unwrap();
    let mut l = lathe(stock, hold.map(|h| h.zones(&stock)).unwrap_or_default());
    let contour = Contour::new(part).unwrap();
    let mut out = Vec::new();
    for (n, (kind, al)) in [(TurnKind::Face, 0.0), (TurnKind::Rough, 0.5), (TurnKind::Finish, 0.0)].into_iter().enumerate() {
        let mut pr = TurnParams::new(kind, TurnSide::Outside);
        pr.depth = Some(2.5);
        pr.allowance = al;
        pr.allowance_axial = al;
        pr.direction = dir;
        pr.strategy = strategy;
        let req = TurnRequest {
            part,
            stock,
            free_z: hold.and_then(|h| h.free(&stock)),
            chuck_at_max_z: false,
            tool: &tool,
            material: None,
            machine: None,
            params: pr,
        };
        let plan = plan_turning(&req).unwrap();
        let before = l.collisions().0.len();
        l.run(n, &cutter, &plan.path);
        let d = l.deviation(&contour, &Compare { allowance: al, tolerance: 0.15, z_range: (-50.0, 0.0), skip: vec![] });
        out.push(Ran { kind, collisions: l.collisions().0[before..].to_vec(), overcut: d.max_overcut, path: plan.path, warnings: plan.warnings });
    }
    out
}

fn kinds(r: &Ran) -> Vec<CollisionKind> {
    r.collisions.iter().map(|c| c.kind).collect()
}

#[test]
fn a_free_zone_keeps_the_whole_insert_out_of_the_grip_and_the_jaws() {
    // The chuck holds z -70 .. -50, the part ends at -50: before, the nose centre went up to the zone's edge and the nose ran 0.1 to 0.55 mm into it
    // (6 collisions in roughing, 6 in finishing). Now the centre stops the insert's reach towards the chuck (the nose radius 0.8 of a 93° DNMG,
    // whose edges lean away) and 0.1 mm before the zone: the tip of a tool in orientation 3 lies the nose radius further, at z = -50 + 0.1.
    for (kappa, hand) in [(93.0, Hand::Right), (95.0, Hand::Right)] {
        let ran = scenario(-70.0, Some(20.0), hand, kappa, Dir::Forward, 50.0);
        for r in &ran {
            assert!(r.collisions.is_empty(), "{kappa}° {:?}: {:?}", r.kind, r.collisions);
            assert!(r.overcut < 0.15, "{:?}: overcut {}", r.kind, r.overcut);
        }
        let lowest = ran[1].path.moves.iter().chain(&ran[2].path.moves).filter_map(|m| m.target()).map(|t| t.z).fold(f64::INFINITY, f64::min);
        assert!((lowest - (-49.9)).abs() < 1e-6, "{lowest}");
        // The end that is left is no surprise: a note says how much.
        assert!(ran[2].warnings.iter().any(|w| w.contains("before the held end are not cut")), "{:?}", ran[2].warnings);
    }
}

#[test]
fn stock_beyond_the_part_is_left_for_parting_and_the_trailing_edge_never_cuts_the_end_face() {
    // The stock reaches 20 mm past the part's end (z -50) towards the chuck, once held over 10 mm and once with nothing held: roughing used to run down to
    // the axis there and the trailing edge of the insert (32° from the axis, rising 0.53 per 1 along it) cut the part's end face up to 5.9 mm deep.
    for (z0, grip) in [(-70.0, Some(10.0)), (-70.0, None), (-50.0, None)] {
        for (kappa, dir) in [(93.0, Dir::Forward), (95.0, Dir::Forward), (93.0, Dir::Backward)] {
            let ran = scenario(z0, grip, Hand::Right, kappa, dir, 50.0);
            for r in &ran {
                assert!(r.overcut < 0.15, "z0 {z0} {grip:?} {kappa}° {dir:?} {:?}: overcut {}", r.kind, r.overcut);
                if dir == Dir::Forward {
                    assert!(r.collisions.is_empty(), "z0 {z0} {grip:?} {kappa}° {:?}: {:?}", r.kind, r.collisions);
                }
            }
            if z0 < -50.0 && dir == Dir::Forward {
                assert!(ran[1].warnings.iter().any(|w| w.contains("left for parting off")), "{:?}", ran[1].warnings);
            }
        }
    }
}

#[test]
fn the_wedge_of_the_insert_knows_its_reach_towards_and_away_from_the_chuck() {
    // 55° DNMG, nose radius 0.8, edges checked over 8 mm. Right-hand 93°: the edges leave at 93° and 148°. The leading one leans back (its end
    // lies at 0.8 x sin 93° + 8 x cos 93° = 0.38 from the centre), so the nose circle is what reaches furthest towards the chuck: 0.8. The trailing one
    // ends at -(0.8 x sin 32° + 8 x cos 32°) = -7.208. The left-hand tool is the mirror image.
    let r = real_wedge(Hand::Right);
    let l = real_wedge(Hand::Left);
    assert!((r.forward_extent() - 0.8).abs() < 1e-9, "{}", r.forward_extent());
    assert!((r.backward_extent() - 7.2079).abs() < 1e-3, "{}", r.backward_extent());
    assert!((l.backward_extent() - 0.8).abs() < 1e-9 && (l.forward_extent() - 7.2079).abs() < 1e-3);
}

#[test]
fn a_left_hand_tool_keeps_its_whole_reach_out_of_the_chuck_and_says_what_it_cannot_check() {
    // The left-hand insert reaches 7.2 mm towards the chuck (its trailing edge lies on that side) and its holder lies there too. The planner keeps the
    // insert 0.1 mm off the held end and the front approach waits that far before the stock; the holder is not planned: a short one (5 mm, less than the
    // insert's reach) stays clear of the jaws, a long one (50 mm) lies in them, which is true to the tool and not a fault of the model.
    for dir in [Dir::Forward, Dir::Backward] {
        let short = scenario(-70.0, Some(20.0), Hand::Left, 93.0, dir, 5.0);
        for r in &short {
            let zone: Vec<_> = kinds(r)
                .into_iter()
                .filter(|k| matches!(k, CollisionKind::ToolInZone(_) | CollisionKind::HolderInZone(_) | CollisionKind::RapidInMaterial))
                .collect();
            assert!(zone.is_empty(), "{dir:?} {:?}: {:?}", r.kind, r.collisions);
            assert!(r.overcut < 0.15, "{dir:?} {:?}: overcut {}", r.kind, r.overcut);
        }
        assert!(short[1].warnings.iter().any(|w| w.contains("left-hand tool's holder lies on the chuck side")), "{:?}", short[1].warnings);
        let long = scenario(-70.0, Some(20.0), Hand::Left, 93.0, dir, 50.0);
        assert!(
            long[1].collisions.iter().any(|c| matches!(c.kind, CollisionKind::HolderInZone(ZoneRole::Jaws))),
            "{dir:?}: {:?}",
            long[1].collisions
        );
        assert!(long.iter().all(|r| r.collisions.iter().all(|c| !matches!(c.kind, CollisionKind::ToolInZone(_)))), "{dir:?}");
    }
}

#[test]
fn a_holder_stands_out_of_the_insert_so_the_nose_can_round_a_corner() {
    // The holder's flat side begins where the trailing edge's checked stretch ends: 0.8 x cos 148° + 8 x sin 148° = 3.56 mm above the nose centre
    // (before it began at the nose's lowest point, -0.8, and every nose rolling round a convex corner ran into the part behind it).
    let w = real_wedge(Hand::Right);
    let spec = CutterSpec::Insert { wedge: w, orientation: 3, shank: Some(20.0), holder_length: 50.0 };
    let c = Cutter::new(&spec, TurnSide::Outside, false).unwrap();
    let holder = c.holder.as_ref().unwrap();
    let lowest = holder.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    let highest = holder.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
    let rise = 0.8 * det::cos(148f64.to_radians()) + 8.0 * det::sin(148f64.to_radians());
    assert!((lowest - rise).abs() < 1e-9 && (highest - (rise + 20.0)).abs() < 1e-9, "{lowest} {highest} {rise}");
}

#[test]
fn contour_parallel_roughing_keeps_the_same_distances() {
    for strategy in [RoughStrategy::Longitudinal, RoughStrategy::ContourParallel] {
        for (z0, grip) in [(-70.0, Some(20.0)), (-70.0, Some(10.0)), (-70.0, None)] {
            let ran = scenario_with(&shaft(), z0, grip, Hand::Right, 93.0, Dir::Forward, 50.0, strategy);
            for r in &ran {
                assert!(r.collisions.is_empty(), "{strategy:?} z0 {z0} {grip:?} {:?}: {:?}", r.kind, r.collisions);
                assert!(r.overcut < 0.15, "{strategy:?} z0 {z0} {grip:?} {:?}: overcut {}", r.kind, r.overcut);
            }
        }
    }
}

#[test]
fn a_left_hand_tool_turns_a_plain_cylinder_away_from_the_chuck_without_a_collision() {
    // A Ø30 cylinder from z 0 to -40 on Ø44 stock held over 20 mm at z -70 .. -50 (10 mm clear of the part's end): the left-hand tool (its holder on the
    // chuck side) goes away from the chuck, so it stands over what it has cut; its 5 mm holder (the nose is at most 2 mm past the cut) ends short of the grip.
    let line = |from: [f64; 2], to: [f64; 2]| ProfileSeg { kind: Kind::Line, role: Role::Outer, from, to, centre: None, radius: None, sweep: None };
    let cyl = vec![vec![
        line([0.0, -40.0], [15.0, -40.0]),
        line([15.0, -40.0], [15.0, 0.0]),
        line([15.0, 0.0], [0.0, 0.0]),
        line([0.0, 0.0], [0.0, -40.0]),
    ]];
    let ran = scenario_with(&cyl, -70.0, Some(20.0), Hand::Left, 93.0, Dir::Backward, 5.0, RoughStrategy::Longitudinal);
    for r in ran.iter().skip(1) {
        assert!(r.collisions.is_empty(), "{:?}: {:?}", r.kind, r.collisions);
    }
}

/// A Ø10 drill with a 90° point on the outside, the chuck at the stock end with the least Z. Its point is
/// 5 mm long (r / tan 45°) and its body 200 mm more; it comes from the side of greater Z, so the offsets from
/// the programmed point (the tip) are: the tip (0, 0), the lip (5, +5), the far lip (5, +205) and the axis (0, +205).
#[test]
fn the_outlines_of_a_drill_are_offsets_from_its_tip_towards_greater_z() {
    let cutter = Cutter::new(&CutterSpec::Drill { diameter: 10.0, tip_angle: 90.0 }, TurnSide::Outside, false).unwrap();
    let (body, holder) = cutter.outlines();
    assert!(holder.is_empty(), "a drill has no holder");
    assert_eq!(body.len(), 4, "{body:?}");
    for want in [[0.0, 0.0], [5.0, 5.0], [5.0, 205.0], [0.0, 205.0]] {
        assert!(body.iter().any(|p| (p[0] - want[0]).abs() < 1e-9 && (p[1] - want[1]).abs() < 1e-9), "{want:?} in {body:?}");
    }
    // The chuck at the other end turns the offsets: the drill then comes from the side of smaller Z.
    let other = Cutter::new(&CutterSpec::Drill { diameter: 10.0, tip_angle: 90.0 }, TurnSide::Outside, true).unwrap();
    assert!(other.outlines().0.iter().any(|p| (p[1] + 205.0).abs() < 1e-9), "{:?}", other.outlines().0);
}

/// An insert with a holder gives both outlines. Its far corner is the checked 8 mm along both edges from the nose
/// centre: in the plane (8 cos 145°, 8 (1 + sin 145°)) = (-6.553, 12.589), so with the chuck at the least Z (z = -x) the offset is (12.589, 6.553).
#[test]
fn an_insert_in_its_holder_gives_two_outlines() {
    let w = Wedge {
        lo: std::f64::consts::FRAC_PI_2,
        hi: std::f64::consts::FRAC_PI_2 + 55f64.to_radians(),
        rho: 0.4,
        edge: 15.0,
        round: false,
        hand: Hand::Right,
        clearance: None,
        tip: (0.0, 0.0),
        kappa_known: true,
    };
    let spec = CutterSpec::Insert { wedge: w, orientation: 9, shank: Some(20.0), holder_length: 60.0 };
    let cutter = Cutter::new(&spec, TurnSide::Outside, false).unwrap();
    let (body, holder) = cutter.outlines();
    assert!(body.len() >= 4 && holder.len() >= 4, "{} {}", body.len(), holder.len());
    // The holder's shank is 20 mm wide in the plane: its extent along r is 20.
    let (lo, hi) = holder.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min(p[0]), hi.max(p[0])));
    assert!((hi - lo - 20.0).abs() < 1e-9, "{lo} {hi}");
    assert!(body.iter().any(|p| (p[0] - 12.5886).abs() < 1e-3 && (p[1] - 6.5532).abs() < 1e-3), "{body:?}");
}
