//! Tests of the turning simulation with numbers worked out by hand (see each test).

use cad_values::Vec3;

use super::*;
use crate::turn_profile::{Role, Rect};
use crate::turn_tool::{turn_tool, tests::tool_with};
use crate::turning::Hand;
use crate::tool::Tool;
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
    let hold = Workholding { kind: HoldKind::Chuck, end: HoldEnd::Min, length: 20.0, diameter: 100.0, body_length: 30.0 };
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

fn planned(kind: TurnKind, side: TurnSide, stock: Rect, part: &[Vec<ProfileSeg>], tool: &Tool, allowance: f64, contour: Option<(usize, usize)>) -> Toolpath {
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
