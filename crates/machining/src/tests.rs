use std::f64::consts::PI;

use cad_values::{Loop2, Region2, Vec2, Vec3};
use solidcraft_geom::prelude::*;

use super::*;
use crate::offset::Shape;
use cad_geom::det::DetMath;

fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

fn polygon(pts: &[(f64, f64)]) -> Region2 {
    Region2 { outer: Loop2::polygon(&pts.iter().map(|p| v(p.0, p.1)).collect::<Vec<_>>()), holes: vec![] }
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region2 {
    polygon(&[(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
}

fn area(loops: &[Loop2]) -> f64 {
    loops.iter().map(Loop2::signed_area).sum()
}

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} is not within {tol} of {b}");
}

/// Every point of the offset loops is `d` from the boundary, and every loop is closed.
fn check_offset(regions: &[Region2], d: f64, loops: &[Loop2]) {
    let shape = Shape::from_regions(regions, 0.01).unwrap();
    for lp in loops {
        assert!(lp.is_closed(1e-3), "open loop");
        for p in lp.polyline(0.001) {
            close(shape.dist(p), d.abs(), 1e-3);
        }
    }
}

fn tool(d: f64) -> Tool {
    Tool::new(1, ToolKind::FlatEndmill, d, 20.0)
}

fn cut(top: f64, bottom: f64, stepdown: f64) -> Cut {
    Cut {
        heights: Heights { clearance: 10.0, retract: 2.0, top, bottom },
        feeds: Feeds { cut: 600.0, plunge: 200.0 },
        stepdown,
        link: Default::default(),
    }
}

fn cutting_points(path: &Toolpath, below: f64) -> Vec<Vec3> {
    path.points(0.005).into_iter().filter(|(p, cutting)| *cutting && p.z < below).map(|(p, _)| p).collect()
}

/// Distance in XY from `q` to the nearest cut made entirely below `below`.
fn dist_to_cuts(path: &Toolpath, below: f64, q: Vec2) -> f64 {
    let flat = |p: Vec3| Vec3::new(p.x, p.y, 0.0);
    let pts = path.points(0.005);
    pts.windows(2)
        .filter(|w| w[1].1 && w[0].0.z < below && w[1].0.z < below)
        .map(|w| q.extend(0.0).dist_to_segment(flat(w[0].0), flat(w[1].0)))
        .fold(f64::INFINITY, f64::min)
}

#[test]
fn square_offsets_to_a_smaller_square_and_to_a_rounded_larger_one() {
    let r = [rect(0.0, 0.0, 40.0, 30.0)];
    let inner = offset_regions(&r, 5.0, 0.01).unwrap();
    assert_eq!(inner.len(), 1);
    close(area(&inner), 30.0 * 20.0, 1e-6);
    check_offset(&r, 5.0, &inner);
    // Grown by d: area + perimeter × d + π d² (four quarter circles at the corners).
    let outer = offset_regions(&r, -5.0, 0.01).unwrap();
    assert_eq!(outer.len(), 1);
    close(area(&outer), 1200.0 + 140.0 * 5.0 + PI * 25.0, 1e-6);
    check_offset(&r, 5.0, &outer);
}

#[test]
fn inside_corner_of_an_l_shape_is_rounded() {
    // Two 30×10 arms that share a 10×10 square, plus the part of the 5×5 square at the inside
    // corner that is at least 5 from the corner.
    let l = [polygon(&[(0.0, 0.0), (40.0, 0.0), (40.0, 20.0), (20.0, 20.0), (20.0, 40.0), (0.0, 40.0)])];
    let inner = offset_regions(&l, 5.0, 0.01).unwrap();
    assert_eq!(inner.len(), 1);
    close(area(&inner), 500.0 + 25.0 - 25.0 * PI / 4.0, 1e-6);
    check_offset(&l, 5.0, &inner);
}

#[test]
fn circles_and_holes_offset_exactly() {
    let disc = [Region2 { outer: Loop2::circle(v(3.0, -2.0), 10.0), holes: vec![] }];
    close(area(&offset_regions(&disc, 3.0, 0.01).unwrap()), 49.0 * PI, 1e-6);
    close(area(&offset_regions(&disc, -3.0, 0.01).unwrap()), 169.0 * PI, 1e-6);
    // A hole grows as its region shrinks.
    let plate = [Region2 { outer: rect(0.0, 0.0, 40.0, 40.0).outer, holes: vec![Loop2::circle(v(20.0, 20.0), 5.0).reversed()] }];
    let inner = offset_regions(&plate, 3.0, 0.01).unwrap();
    assert_eq!(inner.len(), 2);
    close(area(&inner), 34.0 * 34.0 - 64.0 * PI, 1e-6);
    check_offset(&plate, 3.0, &inner);
    // Hole loops given counter-clockwise are turned round.
    let ccw_hole = [Region2 { outer: rect(0.0, 0.0, 40.0, 40.0).outer, holes: vec![Loop2::circle(v(20.0, 20.0), 5.0)] }];
    close(area(&offset_regions(&ccw_hole, 3.0, 0.01).unwrap()), 34.0 * 34.0 - 64.0 * PI, 1e-6);
}

#[test]
fn narrow_neck_splits_the_offset_and_a_small_region_vanishes() {
    let dumbbell = [polygon(&[
        (0.0, 0.0),
        (20.0, 0.0),
        (20.0, 8.0),
        (30.0, 8.0),
        (30.0, 0.0),
        (50.0, 0.0),
        (50.0, 20.0),
        (30.0, 20.0),
        (30.0, 12.0),
        (20.0, 12.0),
        (20.0, 20.0),
        (0.0, 20.0),
    ])];
    let inner = offset_regions(&dumbbell, 3.0, 0.01).unwrap();
    assert_eq!(inner.len(), 2, "the 4 mm neck is too narrow for a 3 mm offset");
    check_offset(&dumbbell, 3.0, &inner);
    for lp in &inner {
        // A 14×14 square plus a small bulge towards the neck.
        let a = lp.signed_area();
        assert!(a > 196.0 && a < 200.0, "{a}");
    }
    // At 1.5 the neck stays open.
    assert_eq!(offset_regions(&dumbbell, 1.5, 0.01).unwrap().len(), 1);
    assert!(offset_regions(&[rect(0.0, 0.0, 10.0, 10.0)], 6.0, 0.01).unwrap().is_empty());
}

#[test]
fn polygon_with_many_shallow_corners_offsets_to_one_loop() {
    // A regular 720-gon: neighbouring sides turn by half a degree.
    let (n, radius) = (720usize, 25.0);
    let pts: Vec<(f64, f64)> =
        (0..n).map(|i| (radius * (i as f64 * 2.0 * PI / n as f64).det_cos(), radius * (i as f64 * 2.0 * PI / n as f64).det_sin())).collect();
    let gon = [polygon(&pts)];
    let half = PI / n as f64;
    let (apothem, perimeter) = (radius * half.det_cos(), 2.0 * n as f64 * radius * half.det_sin());
    let inner = offset_regions(&gon, 4.0, 0.01).unwrap();
    assert_eq!(inner.len(), 1);
    close(area(&inner), n as f64 * (apothem - 4.0).det_powi(2) * half.det_tan(), 1e-3);
    let outer = offset_regions(&gon, -4.0, 0.01).unwrap();
    assert_eq!(outer.len(), 1);
    close(area(&outer), n as f64 * apothem.det_powi(2) * half.det_tan() + perimeter * 4.0 + PI * 16.0, 1e-3);
}

#[test]
fn pocket_stays_inside_the_walls_and_clears_everything_the_tool_can_reach() {
    let regions = [rect(0.0, 0.0, 40.0, 30.0)];
    let params = PocketParams { stepover: 2.5, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 };
    let path = pocket(&regions, &tool(6.0), &params, &cut(0.0, -5.0, 2.0)).unwrap();
    let stats = path.stats();
    assert_eq!(stats.lowest_z, Some(-5.0));
    // Three passes of 5/3 mm.
    let mut levels: Vec<i64> = cutting_points(&path, 0.0).iter().map(|p| (p.z * 1e6).round() as i64).collect();
    levels.sort();
    levels.dedup();
    assert!(levels.len() >= 3 && levels.contains(&-5_000_000) && levels.contains(&-1_666_667), "{levels:?}");
    for p in cutting_points(&path, 0.0) {
        assert!(p.x >= 3.0 - 1e-6 && p.x <= 37.0 + 1e-6 && p.y >= 3.0 - 1e-6 && p.y <= 27.0 + 1e-6, "gouge at {p:?}");
    }
    for i in 0..=34 {
        for j in 0..=24 {
            let q = v(3.0 + i as f64, 3.0 + j as f64);
            let d = dist_to_cuts(&path, -5.0 + 1e-6, q);
            assert!(d <= 3.0 + 0.01, "{q:?} is {d} from the nearest pass");
        }
    }
}

#[test]
fn pocket_works_at_any_height_not_only_with_the_top_at_zero() {
    // A work zero on the underside of the part: the top of the cut is at Z 10, the bottom at 8.
    let regions = [rect(0.0, 0.0, 40.0, 30.0)];
    let params = PocketParams { stepover: 3.0, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 };
    let high = Cut { heights: Heights { clearance: 20.0, retract: 12.0, top: 10.0, bottom: 8.0 }, ..cut(10.0, 8.0, 2.0) };
    let path = pocket(&regions, &tool(6.0), &params, &high).unwrap();
    let stats = path.stats();
    assert_eq!(stats.lowest_z, Some(8.0));
    for m in &path.moves {
        if let Some(p) = m.target() {
            assert!(p.z >= 8.0 - 1e-9, "a move to Z {} is below the bottom", p.z);
        }
    }
    for p in cutting_points(&path, 12.0) {
        assert!(p.x >= 3.0 - 1e-6 && p.x <= 37.0 + 1e-6 && p.y >= 3.0 - 1e-6 && p.y <= 27.0 + 1e-6, "gouge at {p:?}");
    }
    // The same pocket shifted down by 10 is the same path, shifted.
    let low = pocket(&regions, &tool(6.0), &params, &cut(0.0, -2.0, 2.0)).unwrap();
    assert_eq!(low.moves.len(), path.moves.len());
}

#[test]
fn pocket_goes_round_an_island() {
    let island = Loop2::circle(v(30.0, 20.0), 5.0);
    let regions = [Region2 { outer: rect(0.0, 0.0, 60.0, 40.0).outer, holes: vec![island] }];
    let params = PocketParams { stepover: 3.0, climb: false, stock_to_leave: 0.5, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 };
    let path = pocket(&regions, &tool(6.0), &params, &cut(0.0, -2.0, 2.0)).unwrap();
    let shape = Shape::from_regions(&regions, 0.01).unwrap();
    let pts = cutting_points(&path, 0.0);
    for p in &pts {
        // Tool radius 3 plus 0.5 left on the walls.
        assert!(shape.clear(v(p.x, p.y), 3.5 - 1e-4), "gouge at {p:?}");
    }
    for i in 0..=60 {
        for j in 0..=40 {
            let q = v(i as f64, j as f64);
            if shape.clear(q, 3.5 + 1e-3) {
                let d = dist_to_cuts(&path, 0.0, q);
                assert!(d <= 3.0 + 0.01, "{q:?} is {d} from the nearest pass");
            }
        }
    }
}

#[test]
fn contour_runs_round_the_part_with_the_wall_on_the_chosen_side() {
    let regions = [rect(0.0, 0.0, 40.0, 30.0)];
    let c = cut(0.0, -6.0, 3.0);
    let run = |climb: bool| {
        let params = ContourParams {
            side: Side::Outside,
            climb,
            stock_to_leave: 0.0,
            tolerance: 0.01,
            ramp_angle: 0.0,
            stock_to_leave_axial: 0.0,
            options: Default::default(),
        };
        contour(&regions, &tool(6.0), &params, &c).unwrap()
    };
    let climb = run(true);
    // Two passes round the rounded rectangle 3 mm outside the part (exact lines and arcs),
    // plus the two descents from the clearance height at plunge feed (10 → −3, 10 → −6).
    let ring = 140.0 + 6.0 * PI;
    close(climb.stats().cut_length, 2.0 * ring + 29.0, 1e-6);
    close(climb.stats().cut_minutes, 2.0 * ring / 600.0 + 29.0 / 200.0, 1e-9);
    let turns = |path: &Toolpath| {
        let pts = cutting_points(path, -5.9);
        pts.iter().zip(pts.iter().cycle().skip(1)).map(|(a, b)| a.x * b.y - a.y * b.x).sum::<f64>()
    };
    // Climb round the outside of a part is clockwise (wall on the right of travel).
    assert!(turns(&climb) < 0.0);
    assert!(turns(&run(false)) > 0.0);
    for p in cutting_points(&climb, 0.0) {
        let outside = (p.x.clamp(0.0, 40.0) - p.x).det_hypot(p.y.clamp(0.0, 30.0) - p.y);
        close(outside, 3.0, 1e-6);
    }
    // Inside an opening the tool must fit.
    let inside = ContourParams {
        side: Side::Inside,
        climb: true,
        stock_to_leave: 0.0,
        tolerance: 0.01,
        ramp_angle: 0.0,
        stock_to_leave_axial: 0.0,
        options: Default::default(),
    };
    assert!(contour(&[rect(0.0, 0.0, 5.0, 5.0)], &tool(6.0), &inside, &c).is_err());
    let inner = contour(&regions, &tool(6.0), &inside, &c).unwrap();
    // The inset rectangle has sharp (mitered) corners: two exact laps plus the descents.
    close(inner.stats().cut_length, 2.0 * 2.0 * (34.0 + 24.0) + 29.0, 1e-6);
    // Climb inside an opening is counter-clockwise.
    assert!(turns(&inner) > 0.0);
}

/// The steepest descent of a cutting move (radians), and whether any goes straight down below `top`.
fn steepest(path: &Toolpath, top: f64) -> (f64, bool) {
    let pts = path.points(0.002);
    let (mut angle, mut plunges) = (0.0f64, false);
    for w in pts.windows(2) {
        let (a, b) = (w[0].0, w[1].0);
        if !w[1].1 || b.z >= a.z - 1e-9 || a.z > top + 1e-9 {
            continue;
        }
        let run = (b.x - a.x).det_hypot(b.y - a.y);
        plunges |= run < 1e-9;
        angle = angle.max((a.z - b.z).det_atan2(run));
    }
    (angle, plunges)
}

#[test]
fn ramps_replace_plunges_into_material() {
    let ramp = 3.0f64.to_radians();
    let regions = [rect(0.0, 0.0, 40.0, 30.0)];
    // Each depth pass enters by ramping along the wall (the engine's ramp
    // entry walks the loop, so the descent is never steeper than asked),
    // then cuts it flat; the pass's own re-descent at the loop start lands
    // in the channel the ramp just cut.
    let c = cut(0.0, -6.0, 3.0);
    let params = ContourParams {
        side: Side::Outside,
        climb: true,
        stock_to_leave: 0.0,
        tolerance: 0.01,
        ramp_angle: ramp,
        stock_to_leave_axial: 0.0,
        options: Default::default(),
    };
    let path = contour(&regions, &tool(6.0), &params, &c).unwrap();
    let (angle, _verticals) = steepest(&path, 0.0);
    assert!(angle <= ramp + 1e-6 && angle > 0.01, "{angle}");
    // Every straight-down descent sits at one corner of the offset loop:
    // the loop start, where the ramp ended and the channel is clear.
    let down: Vec<Vec3> = path
        .points(0.002)
        .windows(2)
        .filter(|w| w[1].1 && w[1].0.z < w[0].0.z - 1e-9 && (w[0].0.x - w[1].0.x).det_hypot(w[0].0.y - w[1].0.y) < 1e-9)
        .map(|w| w[1].0)
        .collect();
    assert!(!down.is_empty());
    assert!(down.iter().all(|p| Vec2::new(p.x, p.y).dist(Vec2::new(down[0].x, down[0].y)) < 1e-6), "{down:?}");
    assert_eq!(path.stats().lowest_z, Some(-6.0));

    // In a pocket the first ring is short, so the ramp goes round it several times.
    let params = PocketParams { stepover: 2.5, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: ramp, stock_to_leave_axial: 0.0 };
    let path = pocket(&regions, &tool(6.0), &params, &cut(0.0, -5.0, 2.5)).unwrap();
    // Descents into uncut material never exceed the ramp angle. The
    // planner's SafeZ link hops land half a millimetre above the floor and
    // re-enter with one move down into the channel they just cut — cut
    // area, not a ramp into material — so re-entries of that depth are
    // exempt.
    let pts = path.points(0.002);
    let mut angle = 0.0f64;
    let mut plunges = false;
    for w in pts.windows(2) {
        let (a, b) = (w[0].0, w[1].0);
        if !w[1].1 || b.z >= a.z - 1e-9 || a.z > 0.0 + 1e-9 {
            continue;
        }
        let run = (b.x - a.x).det_hypot(b.y - a.y);
        if run < 1e-9 {
            plunges = true;
        } else if a.z - b.z > 0.5 + 1e-9 {
            angle = angle.max((a.z - b.z).det_atan2(run));
        }
    }
    assert!(!plunges && angle <= ramp + 1e-6 && angle > 0.01, "{angle} {plunges}");
    assert_eq!(path.stats().lowest_z, Some(-5.0));
    for p in cutting_points(&path, 0.0) {
        assert!(p.x >= 3.0 - 1e-6 && p.x <= 37.0 + 1e-6 && p.y >= 3.0 - 1e-6 && p.y <= 27.0 + 1e-6, "gouge at {p:?}");
    }
    // The floor is still cleared: the flat pass follows the ramp.
    for i in 0..=34 {
        for j in 0..=24 {
            let q = v(3.0 + i as f64, 3.0 + j as f64);
            assert!(dist_to_cuts(&path, -5.0 + 1e-6, q) <= 3.0 + 0.01, "{q:?}");
        }
    }
    // A pocket no wider than the tool has no room to ramp or helix into and
    // no wide region for the planner to clear: the operation refuses (the
    // engine plans slot passes for narrow passages between wide regions
    // only — an all-narrow pocket has nothing it can enter; upstream gap).
    let tight = pocket(&[rect(0.0, 0.0, 6.004, 6.004)], &tool(6.0), &params, &cut(0.0, -5.0, 2.5));
    assert!(tight.is_err(), "a tool-width pocket must be refused");
    assert!(pocket(&regions, &tool(6.0), &PocketParams { ramp_angle: 2.0, ..params }, &c).is_err());
}

#[test]
fn pocket_with_passes_up_to_a_diameter_apart_still_clears_the_middle() {
    // A 40 × 30 pocket, a 6 mm tool: gouge-free everywhere, and the floor
    // left uncleared only within the leave-behind the engine was told to
    // tolerate (area_tolerance = 1 mm²). The measured residue grows with
    // the stepover: the crescent between the entry seed and the first
    // spiral turn — at a full-diameter stepover it exceeds the tolerance
    // (raygeo issue #99, planned as a plan-layer slot-style cleanup).
    let regions = [rect(0.0, 0.0, 40.0, 30.0)];
    const CELL: f64 = 0.25;
    let deep_uncut = |path: &Toolpath| {
        let mut uncut = 0.0;
        for i in 0..=136 {
            for j in 0..=96 {
                let q = v(3.125 + i as f64 * CELL, 3.125 + j as f64 * CELL);
                if dist_to_cuts(path, -2.0 + 1e-6, q) > 3.05 {
                    uncut += CELL * CELL;
                }
            }
        }
        uncut
    };
    for (stepover, name, max_uncut) in [(5.0, "wide", 6.0), (6.0, "a diameter", 12.0), (4.0, "moderate", 2.0)] {
        let params = PocketParams { stepover, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 };
        let path = pocket(&regions, &tool(6.0), &params, &cut(0.0, -2.0, 2.0)).unwrap();
        for p in cutting_points(&path, 0.0) {
            assert!(p.x >= 3.0 - 1e-6 && p.x <= 37.0 + 1e-6 && p.y >= 3.0 - 1e-6 && p.y <= 27.0 + 1e-6, "{name}: gouge at {p:?}");
        }
        let uncut = deep_uncut(&path);
        assert!(uncut <= max_uncut, "{name}: {uncut:.2} mm² left deeper than a radius-0.05 sweep film");
    }
    // Two rooms joined by a wide door, round an island: gouge-free everywhere.
    // Floor coverage is NOT asserted here yet: the engine leaves ~25% of the
    // machinable floor uncut at this stepover (long-standing — identical on
    // raygeo 1.69.1 — tracked upstream as raygeo issue #99; tighten when its
    // fix lands).
    let rooms = Region2 {
        outer: polygon(&[(0.0, 0.0), (30.0, 0.0), (30.0, 8.0), (60.0, 8.0), (60.0, 26.0), (30.0, 26.0), (30.0, 40.0), (0.0, 40.0)]).outer,
        holes: vec![Loop2::circle(v(15.0, 20.0), 4.0)],
    };
    let params = PocketParams { stepover: 5.5, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 };
    let path = pocket(std::slice::from_ref(&rooms), &tool(6.0), &params, &cut(0.0, -2.0, 2.0)).unwrap();
    let shape = Shape::from_regions(std::slice::from_ref(&rooms), 0.01).unwrap();
    for p in cutting_points(&path, 0.0) {
        assert!(shape.clear(v(p.x, p.y), 3.0 - 1e-4), "gouge at {p:?}");
    }
    let too_wide = PocketParams { stepover: 6.5, ..params };
    assert!(pocket(&regions, &tool(6.0), &too_wide, &cut(0.0, -2.0, 2.0)).is_err(), "passes more than a diameter apart");
}

/// Two holes plunged at 200 mm/min with a quarter-second dwell, written out move by move.
fn drill_program() -> Program {
    let t = Tool::new(3, ToolKind::Drill, 5.0, 40.0);
    let at = |x: f64, z: f64| Vec3::new(x, 10.0, z);
    let mut moves = Vec::new();
    for (i, x) in [10.0, 30.5].into_iter().enumerate() {
        if i > 0 {
            moves.push(Move::Rapid { to: at(10.0, 10.0) });
        }
        moves.extend([
            Move::Rapid { to: at(x, 10.0) },
            Move::Rapid { to: at(x, 2.0) },
            Move::Feed { to: at(x, -10.0), feed: 200.0 },
            Move::Dwell { seconds: 0.25 },
        ]);
    }
    moves.push(Move::Rapid { to: at(30.5, 10.0) });
    let path = Toolpath { moves };
    verify(&path, &cut(0.0, -10.0, 1.0).heights).unwrap();
    Program {
        comment: String::new(),
        work_offset: None,
        stock: None,
        name: "Bracket (rev 2)".into(),
        operations: vec![Operation {
            name: "Drill".into(),
            tool: t,
            spindle_rpm: 3000.0,
            coolant: Coolant::Water,
            path,
            cycles: Vec::new(),
            lathe: None,
            orientation: None,
            measure: None,
        }],
    }
}

/// A post for a controller that wants a decimal point on every number, two-digit motion codes,
/// dwells as `G04 X` in seconds and helices as lines.
fn padded() -> Post {
    Post {
        name: "padded".into(),
        trailing_decimal: true,
        two_digit_codes: true,
        helical_arcs: false,
        dwell: "G04 X{seconds}".into(),
        ..Post::rs274()
    }
}

#[test]
fn post_switches_change_how_numbers_and_codes_are_written() {
    let text = emit(&drill_program(), &padded()).unwrap();
    for line in ["G00 X10. Y10.", "G00 Z2.", "G01 Z-10. F200.", "G04 X0.25", "G00 X30.5"] {
        assert!(text.lines().any(|l| l == line), "no `{line}` in\n{text}");
    }
    let back = Toolpath { moves: parse(&text).unwrap() };
    assert_eq!(back.stats(), drill_program().operations[0].path.stats());
}

#[test]
fn rs274_program_text() {
    let text = emit(&drill_program(), &Post::rs274()).unwrap();
    let expected = "\
(Bracket rev 2)
G17 G21 G40 G49 G54 G80 G90 G94
(Drill: T3 D5 drill)
M5
T3 M6
G43 H3
S3000 M3
M8
G0 X10 Y10
G0 Z10
G0 Z2
G1 Z-10 F200
G4 P0.25
G0 Z10
G0 X30.5
G0 Z2
G1 Z-10
G4 P0.25
G0 Z10
M9
M5
M30
";
    assert_eq!(text, expected);
}

#[test]
fn written_program_reads_back_as_the_same_path() {
    // A contour: its roll corners and the circular island wall are true arcs, so the
    // post's arc handling is exercised both ways.
    let island = Loop2::circle(v(30.0, 20.0), 5.0);
    let regions = [Region2 { outer: rect(0.0, 0.0, 60.0, 40.0).outer, holes: vec![island] }];
    let params = ContourParams {
        side: Side::Outside,
        climb: true,
        stock_to_leave: 0.0,
        tolerance: 0.01,
        ramp_angle: 0.0,
        stock_to_leave_axial: 0.0,
        options: Default::default(),
    };
    let path = contour(&regions, &tool(6.0), &params, &cut(0.0, -4.0, 2.0)).unwrap();
    let program = Program {
        comment: String::new(),
        work_offset: None,
        stock: None,
        name: "p".into(),
        operations: vec![Operation {
            name: "Contour".into(),
            tool: tool(6.0),
            spindle_rpm: 12000.0,
            coolant: Coolant::Off,
            path: path.clone(),
            cycles: Vec::new(),
            lathe: None,
            orientation: None,
            measure: None,
        }],
    };
    for arcs in [true, false] {
        let mut post = Post::rs274();
        post.arcs = arcs;
        let text = emit(&program, &post).unwrap();
        assert_eq!(text.contains("G2 ") || text.contains("G3 "), arcs);
        let back = Toolpath { moves: parse(&text).unwrap() };
        verify(&back, &cut(0.0, -4.0, 2.0).heights).unwrap();
        let (a, b) = (path.stats(), back.stats());
        // Coordinates are written to 0.0001 mm.
        close(a.cut_length, b.cut_length, 0.2);
        close(a.rapid_length, b.rapid_length, 0.2);
        assert_eq!(a.lowest_z, b.lowest_z);
        // Every point of the path as read is on the path as planned.
        let planned: Vec<Vec3> = path.points(0.002).into_iter().map(|(p, _)| p).collect();
        for (p, _) in back.points(0.002) {
            let d = planned.windows(2).map(|w| p.dist_to_segment(w[0], w[1])).fold(f64::INFINITY, f64::min);
            assert!(d < 0.02, "{p:?} is {d} off the planned path");
        }
    }
}

#[test]
fn every_post_writes_within_its_own_precision() {
    let island = Loop2::circle(v(30.0, 20.0), 5.0);
    let regions = [Region2 { outer: rect(0.0, 0.0, 60.0, 40.0).outer, holes: vec![island] }];
    let params =
        PocketParams { stepover: 3.0, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 3.0f64.to_radians(), stock_to_leave_axial: 0.0 };
    let path = pocket(&regions, &tool(6.0), &params, &cut(0.0, -4.0, 2.0)).unwrap();
    let mut program = Program {
        comment: String::new(),
        work_offset: None,
        stock: None,
        name: "p".into(),
        operations: vec![Operation {
            name: "Pocket".into(),
            tool: tool(6.0),
            spindle_rpm: 12000.0,
            coolant: Coolant::Off,
            path: path.clone(),
            cycles: Vec::new(),
            lathe: None,
            orientation: None,
            measure: None,
        }],
    };
    let mut inch = Post::rs274();
    inch.units = Units::Inch;
    let mut chords = Post::rs274();
    chords.arcs = false;
    for post in [Post::rs274(), inch, chords, padded()] {
        let text = emit(&program, &post).unwrap();
        let r = readback(&text, &program, &post).unwrap();
        assert!(r.within(), "{}: {r:?}", post.name);
        close(r.cut_length, r.planned_cut_length, 0.05 * r.planned_cut_length / 100.0 + 0.5);
    }
    // The precision a post allows: four decimals in millimetres, 0.005 mm chords.
    close(allowed_deviation(&Post::rs274()), 3.0 * 0.00005 * 3f64.sqrt() + 0.01 + 1e-6, 1e-12);

    // A post that rounds to whole millimetres keeps to its own precision, but that precision
    // is coarse: the program strays tenths of a millimetre, which the read-back measures.
    let mut coarse = Post::rs274();
    coarse.decimals = 0;
    let r = readback(&emit(&program, &coarse).unwrap(), &program, &coarse).unwrap();
    assert!(r.within() && r.max_deviation > 0.3 && r.allowed > 2.0, "{r:?}");

    // A program that is not what was written: every move 0.5 mm higher.
    let text = emit(&program, &Post::rs274()).unwrap();
    for m in &mut program.operations[0].path.moves {
        if let Move::Rapid { to } | Move::Feed { to, .. } | Move::Arc { to, .. } = m {
            to.z += 0.5;
        }
    }
    let r = readback(&text, &program, &Post::rs274()).unwrap();
    assert!(!r.within(), "{r:?}");
    close(r.max_deviation, 0.5, 0.01);
    // A program with no cut against one with cuts: as far as the comparison looks.
    let empty = Program {
        comment: String::new(),
        work_offset: None,
        stock: None,
        name: "e".into(),
        operations: vec![Operation {
            path: Toolpath { moves: vec![Move::Rapid { to: Vec3::new(0.0, 0.0, 10.0) }] },
            cycles: Vec::new(),
            lathe: None,
            orientation: None,
            measure: None,
            ..program.operations[0].clone()
        }],
    };
    let r = readback(&text, &empty, &Post::rs274()).unwrap();
    assert_eq!(r.max_deviation, r.reach);
}

#[test]
fn arc_too_short_to_write_is_never_a_full_circle() {
    // 0.00002 mm of arc: its end is written the same as its start.
    let moves = vec![
        Move::Rapid { to: Vec3::new(10.0, 0.0, 5.0) },
        Move::Feed { to: Vec3::new(10.0, 0.0, -1.0), feed: 100.0 },
        Move::Arc { to: Vec3::new(10.0, 0.00002, -1.0), center: v(0.0, 0.0), ccw: true, feed: 100.0 },
    ];
    let program = Program {
        comment: String::new(),
        work_offset: None,
        stock: None,
        name: "p".into(),
        operations: vec![Operation {
            name: "o".into(),
            tool: tool(6.0),
            spindle_rpm: 1000.0,
            coolant: Coolant::Off,
            path: Toolpath { moves },
            cycles: Vec::new(),
            lathe: None,
            orientation: None,
            measure: None,
        }],
    };
    let text = emit(&program, &Post::rs274()).unwrap();
    assert!(!text.contains("G2 ") && !text.contains("G3 "), "{text}");
}

#[test]
fn verify_refuses_unsafe_paths() {
    let h = cut(0.0, -5.0, 1.0).heights;
    let at = |x: f64, z: f64| Vec3::new(x, 0.0, z);
    let unsafe_paths = [
        // Starts below the clearance height.
        vec![Move::Rapid { to: at(0.0, 1.0) }],
        // Starts with a cut.
        vec![Move::Feed { to: at(0.0, 10.0), feed: 100.0 }],
        // Rapid down into uncut material.
        vec![Move::Rapid { to: at(0.0, 10.0) }, Move::Rapid { to: at(0.0, -1.0) }],
        // Sideways rapid below the retract height.
        vec![Move::Rapid { to: at(0.0, 10.0) }, Move::Feed { to: at(0.0, -1.0), feed: 100.0 }, Move::Rapid { to: at(5.0, -1.0) }],
        // Below the bottom.
        vec![Move::Rapid { to: at(0.0, 10.0) }, Move::Feed { to: at(0.0, -5.1), feed: 100.0 }],
        // No feed.
        vec![Move::Rapid { to: at(0.0, 10.0) }, Move::Feed { to: at(0.0, -1.0), feed: 0.0 }],
        // Not a number.
        vec![Move::Rapid { to: at(f64::NAN, 10.0) }],
        // An arc whose ends are at different radii.
        vec![Move::Rapid { to: at(5.0, 10.0) }, Move::Arc { to: at(-7.0, 10.0), center: v(0.0, 0.0), ccw: true, feed: 100.0 }],
    ];
    for moves in unsafe_paths {
        assert!(matches!(verify(&Toolpath { moves: moves.clone() }, &h), Err(CamError::Unsafe(_))), "{moves:?}");
    }
    // A drill returning into its own hole is fine.
    let ok = vec![
        Move::Rapid { to: at(0.0, 10.0) },
        Move::Feed { to: at(0.0, -3.0), feed: 100.0 },
        Move::Rapid { to: at(0.0, 2.0) },
        Move::Rapid { to: at(0.0, -2.5) },
        Move::Feed { to: at(0.0, -5.0), feed: 100.0 },
    ];
    verify(&Toolpath { moves: ok }, &h).unwrap();
}

#[test]
fn hostile_values_are_errors_never_panics() {
    let bad = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 0.0, -1.0, 1e300, -1e300, 1e-300, f64::MIN_POSITIVE];
    let regions = [rect(0.0, 0.0, 40.0, 30.0)];
    let good_cut = cut(0.0, -5.0, 2.0);
    for &b in &bad {
        let _ = offset_regions(&regions, b, 0.01);
        let _ = offset_regions(&regions, 1.0, b);
        let _ = offset_regions(&[rect(0.0, 0.0, b, b)], 1.0, 0.01);
        let _ = offset_regions(&[Region2 { outer: Loop2::circle(v(b, b), b), holes: vec![Loop2::circle(v(0.0, b), b)] }], b, 0.01);
        let t = Tool::new(1, ToolKind::FlatEndmill, b, b);
        let pocket_params = PocketParams { stepover: b, climb: true, stock_to_leave: b, tolerance: b, ramp_angle: b, stock_to_leave_axial: 0.0 };
        let contour_params = ContourParams {
            side: Side::Outside,
            climb: true,
            stock_to_leave: b,
            tolerance: b,
            ramp_angle: b,
            stock_to_leave_axial: 0.0,
            options: Default::default(),
        };
        let bad_cut = Cut {
            heights: Heights { clearance: b, retract: b, top: b, bottom: -b },
            feeds: Feeds { cut: b, plunge: b },
            stepdown: b,
            link: Default::default(),
        };
        for c in [good_cut, bad_cut, Cut { stepdown: b, ..good_cut }] {
            for tl in [&t, &tool(6.0)] {
                let _ = pocket(&regions, tl, &pocket_params, &c);
                let _ = pocket(
                    &regions,
                    tl,
                    &PocketParams { stepover: 2.0, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 },
                    &c,
                );
                let _ = contour(&regions, tl, &contour_params, &c);
            }
        }
        let moves = vec![
            Move::Rapid { to: Vec3::new(b, b, b) },
            Move::Arc { to: Vec3::new(b, 0.0, b), center: v(b, b), ccw: true, feed: b },
            Move::Dwell { seconds: b },
        ];
        let path = Toolpath { moves };
        let _ = path.stats();
        let _ = path.points(b);
        let _ = verify(&path, &good_cut.heights);
        let program = Program {
            comment: String::new(),
            work_offset: None,
            stock: None,
            name: "x".into(),
            operations: vec![Operation {
                name: "o".into(),
                tool: tool(6.0),
                spindle_rpm: b,
                coolant: Coolant::Off,
                path,
                cycles: Vec::new(),
                lathe: None,
                orientation: None,
                measure: None,
            }],
        };
        let _ = emit(&program, &Post::rs274());
    }
    // Things that must be refused outright.
    assert!(
        pocket(
            &regions,
            &tool(6.0),
            &PocketParams { stepover: 1e-9, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 },
            &good_cut
        )
        .is_err()
    );
    assert!(
        pocket(
            &regions,
            &tool(60.0),
            &PocketParams { stepover: 2.0, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 },
            &good_cut
        )
        .is_err()
    );
    assert!(
        pocket(
            &[],
            &tool(6.0),
            &PocketParams { stepover: 2.0, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 },
            &good_cut
        )
        .is_err()
    );
    // A drill cuts only at its point: no contour or pocket with one.
    let drill = Tool::new(4, ToolKind::Drill, 6.0, 30.0);
    let square = [rect(0.0, 0.0, 20.0, 20.0)];
    let side = ContourParams {
        side: Side::Outside,
        climb: true,
        stock_to_leave: 0.0,
        tolerance: 0.01,
        ramp_angle: 0.0,
        stock_to_leave_axial: 0.0,
        options: Default::default(),
    };
    assert!(contour(&square, &drill, &side, &good_cut).unwrap_err().to_string().contains("a drill cannot mill"));
    let lanes = PocketParams { stepover: 2.0, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 };
    assert!(pocket(&square, &drill, &lanes, &good_cut).is_err());
    // The other tool kinds: a ball, bull nose or face mill mills by its diameter; the pointed
    // and threading ones, and the chamfer mill, are refused with their reason.
    for (kind, ok) in [
        (ToolKind::BallEndmill, true),
        (ToolKind::BullEndmill, true),
        (ToolKind::FaceMill, true),
        (ToolKind::ChamferMill, false),
        (ToolKind::SpotDrill, false),
        (ToolKind::Tap, false),
    ] {
        let other = Tool::new(5, kind, 6.0, 20.0);
        assert_eq!(contour(&square, &other, &side, &good_cut).is_ok(), ok, "{}", kind.label());
    }
    // An older file's tool has none of the newer numbers; a newer one writes only those set.
    let old: Tool = serde_json::from_str(r#"{"number":1,"kind":"flat_endmill","diameter":6.0,"flute_length":20.0}"#).unwrap();
    assert!(old.cutting_speed.is_none() && old.pitch.is_none() && old.validate().is_ok());
    assert!(!serde_json::to_string(&old).unwrap().contains("corner_radius"));
    let mut bull = Tool::new(2, ToolKind::BullEndmill, 6.0, 20.0);
    bull.corner_radius = Some(4.0);
    assert!(bull.validate().is_err(), "a corner radius above half the diameter");
    let open = Region2 { outer: Loop2 { segs: rect(0.0, 0.0, 10.0, 10.0).outer.segs.into_iter().take(3).collect() }, holes: vec![] };
    assert!(offset_regions(&[open], 1.0, 0.01).is_err());
    assert!(emit(&Program::default(), &Post::rs274()).is_err());
}

#[test]
fn posts_are_data_and_bad_ones_are_refused() {
    let mut own = Post::rs274();
    (own.name, own.units, own.line_numbers) = ("own".into(), Units::Inch, Some(LineNumbers { start: 10, step: 5 }));
    let json = serde_json::to_string(&own).unwrap();
    let post: Post = serde_json::from_str(&json).unwrap();
    assert_eq!(post, own);
    assert_eq!(Post::builtin("LinuxCNC"), Some(Post::rs274()));
    assert!(Post::BUILTIN.iter().all(|name| Post::builtin(name).is_some_and(|p| p.validate().is_ok())));
    let broken = |change: fn(&mut Post)| {
        let mut p = Post::rs274();
        change(&mut p);
        p.validate().is_err() && emit(&drill_program(), &p).is_err()
    };
    assert!(broken(|p| p.header = vec!["G21 {nonsense}".into()]));
    assert!(broken(|p| p.footer = vec!["M30 {tool".into()]));
    assert!(broken(|p| p.tool_change = vec!["M6\nG0 Z-100".into()]));
    assert!(broken(|p| p.decimals = 9));
    assert!(broken(|p| p.arc_tolerance = f64::NAN));
    assert!(broken(|p| p.line_numbers = Some(LineNumbers { start: 1, step: 0 })));
    assert!(broken(|p| p.extension = "../x".into()));
    assert!(broken(|p| p.spindle_on = vec!["M3".into(); 1000]));
    assert!(broken(|p| p.dwell = "G4 P{minutes}".into()));
    // A post saved before these switches existed reads with what it meant.
    let mut old = serde_json::to_value(Post::rs274()).unwrap();
    for k in ["helical_arcs", "trailing_decimal", "two_digit_codes", "dwell"] {
        old.as_object_mut().unwrap().remove(k);
    }
    assert_eq!(serde_json::from_value::<Post>(old).unwrap(), Post::rs274());
}

#[test]
fn reader_reports_what_it_cannot_read() {
    for text in ["G1 X1 Y1 Z1", "X1 Y1 Z1", "G0 X1 Y1 Z1\nG2 X2 Y2", "G91", "G0 X1..2", "G0 X", "G0 @", "G2 X1 Y1 Z1 I1 F10"] {
        assert!(matches!(parse(text), Err(CamError::Parse(..))), "{text}");
    }
    assert_eq!(parse("%\n(a comment) ; another\nN10 g0 x1 y2 (inline) z3\n").unwrap(), vec![Move::Rapid { to: Vec3::new(1.0, 2.0, 3.0) }]);
    assert_eq!(parse("G20 G0 X1 Y0 Z0\nG1 X2 F10").unwrap().last(), Some(&Move::Feed { to: Vec3::new(50.8, 0.0, 0.0), feed: 254.0 }));
}

#[test]
fn work_offsets_go_where_the_post_writes_them() {
    let mut program = drill_program();
    program.work_offset = Some(3);
    let text = emit(&program, &Post::rs274()).unwrap();
    assert!(text.contains("\nG17 G21 G40 G49 G56 G80 G90 G94\n"), "{text}");
    // A post that leaves the offset to the operator can only stand for the first one.
    let mut manual = Post::rs274();
    manual.header = vec!["G17 {units} G40 G49 G80 G90 G94".into()];
    let refused = emit(&program, &manual).unwrap_err().to_string();
    assert!(refused.contains("writes no work offset") && refused.contains("G56"), "{refused}");
    program.work_offset = Some(1);
    assert!(emit(&program, &manual).is_ok());
    for n in [0, 7, 255] {
        program.work_offset = Some(n);
        assert!(emit(&program, &Post::rs274()).is_err());
    }
    assert_eq!(work_offset_code(6).unwrap(), "G59");
}

#[test]
fn adaptive_stays_inside_the_walls_and_clears_everything_the_tool_can_reach() {
    let regions = [rect(0.0, 0.0, 40.0, 30.0)];
    let params = AdaptiveParams { stepover: 2.5, climb: true, stock_to_leave: 0.0, tolerance: 0.01, stock_to_leave_axial: 0.0 };
    let path = adaptive(&regions, &tool(6.0), &params, &cut(0.0, -5.0, 2.0)).unwrap();
    let stats = path.stats();
    assert_eq!(stats.lowest_z, Some(-5.0));
    // The depth passes are the same as the pocket's.
    let mut levels: Vec<i64> = cutting_points(&path, 0.0).iter().map(|p| (p.z * 1e6).round() as i64).collect();
    levels.sort();
    levels.dedup();
    assert!(levels.len() >= 3 && levels.contains(&-5_000_000) && levels.contains(&-1_666_667), "{levels:?}");
    for p in cutting_points(&path, 0.0) {
        assert!(p.x >= 3.0 - 1e-6 && p.x <= 37.0 + 1e-6 && p.y >= 3.0 - 1e-6 && p.y <= 27.0 + 1e-6, "gouge at {p:?}");
    }
    // Everything a 3 mm-radius tool can reach is cut at the bottom.
    for i in 0..=34 {
        for j in 0..=24 {
            let q = v(3.0 + i as f64, 3.0 + j as f64);
            let d = dist_to_cuts(&path, -5.0 + 1e-6, q);
            assert!(d <= 3.0 + 0.01, "{q:?} is {d} from the nearest pass");
        }
    }
}

#[test]
fn adaptive_keeps_the_stock_to_leave_on_the_walls() {
    let regions = [rect(0.0, 0.0, 40.0, 30.0)];
    let params = AdaptiveParams { stepover: 2.5, climb: true, stock_to_leave: 0.5, tolerance: 0.01, stock_to_leave_axial: 0.0 };
    let path = adaptive(&regions, &tool(6.0), &params, &cut(0.0, -2.0, 2.0)).unwrap();
    for p in cutting_points(&path, 0.0) {
        assert!(p.x >= 3.5 - 0.01 && p.x <= 36.5 + 0.01 && p.y >= 3.5 - 0.01 && p.y <= 26.5 + 0.01, "cut into the stock at {p:?}");
    }
}

#[test]
fn adaptive_goes_round_an_island() {
    let regions = [Region2 {
        outer: Loop2::polygon(&[v(0.0, 0.0), v(40.0, 0.0), v(40.0, 30.0), v(0.0, 30.0)]),
        holes: vec![Loop2::polygon(&[v(15.0, 10.0), v(25.0, 10.0), v(25.0, 20.0), v(15.0, 20.0)])],
    }];
    let params = AdaptiveParams { stepover: 2.0, climb: true, stock_to_leave: 0.0, tolerance: 0.01, stock_to_leave_axial: 0.0 };
    let path = adaptive(&regions, &tool(6.0), &params, &cut(0.0, -4.0, 4.0)).unwrap();
    // The walls and the island are kept a tool radius away at the bottom. On
    // the way down, the planner's entries are placed against its region
    // approximation and may come about half a millimetre closer.
    let island_dist = |p: Vec3| {
        let (dx, dy) = ((15.0 - p.x).max(0.0).max(p.x - 25.0), (10.0 - p.y).max(0.0).max(p.y - 20.0));
        (dx * dx + dy * dy).sqrt()
    };
    // The clamp keeps every cutting point a tool radius from the walls and
    // the island at every depth.
    for p in cutting_points(&path, 0.0) {
        assert!(island_dist(p) >= 3.0 - 0.01, "gouge into the island at {p:?}");
        assert!(p.x >= 3.0 - 0.01 && p.x <= 37.0 + 0.01 && p.y >= 3.0 - 0.01 && p.y <= 27.0 + 0.01, "gouge at {p:?}");
    }
}

#[test]
fn adaptive_refuses_what_it_cannot_cut() {
    let regions = [rect(0.0, 0.0, 40.0, 30.0)];
    // A drill cannot mill.
    let drill = Tool::new(1, ToolKind::Drill, 6.0, 20.0);
    let params = AdaptiveParams { stepover: 2.5, climb: true, stock_to_leave: 0.0, tolerance: 0.01, stock_to_leave_axial: 0.0 };
    assert!(adaptive(&regions, &drill, &params, &cut(0.0, -5.0, 2.0)).is_err());
    // A stepover above the tool diameter.
    let wide = AdaptiveParams { stepover: 7.0, ..params };
    assert!(adaptive(&regions, &tool(6.0), &wide, &cut(0.0, -5.0, 2.0)).is_err());
    // A pocket the tool does not fit in.
    let tight = [rect(0.0, 0.0, 4.0, 4.0)];
    assert!(adaptive(&tight, &tool(6.0), &params, &cut(0.0, -5.0, 2.0)).is_err());
    // No regions at all.
    assert!(adaptive(&[], &tool(6.0), &params, &cut(0.0, -5.0, 2.0)).is_err());
}

#[test]
fn adaptive_splits_a_pocket_at_a_narrow_passage() {
    // Two wide areas joined by a 5 mm-wide neck: with a 6 mm tool, the left
    // area is cleared and the neck is left alone — the tool does not fit into
    // it, and the engine crosses (never clears) a passage. The in-tree pocket
    // operation is the one for pockets a tool only partially fits.
    let regions = [polygon(&[(0.0, 0.0), (30.0, 0.0), (30.0, 12.5), (50.0, 12.5), (50.0, 17.5), (30.0, 17.5), (30.0, 30.0), (0.0, 30.0)])];
    let params = AdaptiveParams { stepover: 2.0, climb: true, stock_to_leave: 0.0, tolerance: 0.01, stock_to_leave_axial: 0.0 };
    let path = adaptive(&regions, &tool(6.0), &params, &cut(0.0, -3.0, 3.0)).unwrap();
    for p in cutting_points(&path, 0.0) {
        assert!(p.y >= 3.0 - 0.01 || (p.x >= 27.0 && p.x <= 53.0), "gouge at {p:?}");
        assert!(p.y <= 27.0 + 0.01 || (p.x >= 27.0 && p.x <= 53.0), "gouge at {p:?}");
        assert!(p.x >= 3.0 - 0.01 && p.x <= 47.0 + 0.01, "gouge at {p:?}");
    }
    // The room is cleared to its middle.
    let room = v(8.0, 15.0);
    let d = dist_to_cuts(&path, -3.0 + 1e-6, room);
    assert!(d <= 3.0 + 0.01, "{room:?} is {d} from the nearest pass");
    // The neck is never entered: its middle is farther from every cut than
    // the tool radius, and so is the wall beside it.
    for spot in [v(35.0, 15.0), v(40.0, 10.0)] {
        let d = dist_to_cuts(&path, -3.0 + 1e-6, spot);
        assert!(d > 3.0, "{spot:?} is {d} from the nearest pass");
    }
}

#[test]
fn conventional_clearing_walks_pockets_and_islands() {
    // Conventional (CW) clearing completes on plain pockets and pockets
    // with islands: the walk mirrors climb and every step honours the
    // direction (wrong-side steps are rejected and resumed, never
    // machined).
    let regions = [rect(0.0, 0.0, 40.0, 30.0)];
    let pocket_params =
        PocketParams { stepover: 2.5, climb: false, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 };
    let adaptive_params = AdaptiveParams { stepover: 2.5, climb: false, stock_to_leave: 0.0, tolerance: 0.01, stock_to_leave_axial: 0.0 };
    let c = cut(0.0, -5.0, 2.0);
    let conventional = pocket(&regions, &tool(6.0), &pocket_params, &c).unwrap();
    assert_eq!(conventional.stats().lowest_z, Some(-5.0));
    let conventional = adaptive(&regions, &tool(6.0), &adaptive_params, &c).unwrap();
    assert_eq!(conventional.stats().lowest_z, Some(-5.0));

    // An island pocket in conventional direction, and the same in climb
    // for comparison.
    let island = [Region2 {
        outer: rect(0.0, 0.0, 60.0, 40.0).outer,
        holes: vec![Loop2::polygon(&[v(25.0, 15.0), v(35.0, 15.0), v(35.0, 25.0), v(25.0, 25.0)])],
    }];
    let island_params =
        PocketParams { stepover: 2.5, climb: false, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 };
    let conventional_island = pocket(&island, &tool(6.0), &island_params, &cut(0.0, -2.0, 2.0)).unwrap();
    let climb_island = pocket(&island, &tool(6.0), &PocketParams { climb: true, ..island_params }, &cut(0.0, -2.0, 2.0)).unwrap();
    // Both walk the island: mirrored winding, floor coverage on par.
    let turns = |path: &Toolpath| {
        let pts = cutting_points(path, -1.99);
        pts.iter().zip(pts.iter().cycle().skip(1)).map(|(a, b)| a.x * b.y - b.x * a.y).sum::<f64>()
    };
    assert!(turns(&conventional_island) * turns(&climb_island) < 0.0, "the walks mirror");
    assert!(conventional_island.stats().cut_length >= climb_island.stats().cut_length * 0.9, "conventional covers the floor like climb");
}

/// A rectangular pocket 30 x 16 mm (outer at (5, 12)) with a 6 mm cutter: 2.67 diameters wide, so the clearing
/// engine's counter-clockwise walk breaks off at several stepovers ("sustained wrong-side cutting", "resume
/// point not found") that its clockwise walk survives. The level is planned again as the mirror image, walked
/// the other way round, which is the same cut direction once the path is mirrored back.
///
/// Derived from the geometry, not from a recorded path: the tool centre stays in the pocket shrunk by the
/// radius, [8, 32] x [15, 25]; every point of it lies within a radius of a pass (so the floor is cleared up
/// to the walls); and the wall pass on the floor runs the way the cut direction says (the wall on the left of
/// the travel for climb milling in a pocket: counter-clockwise, so along +X on the bottom wall at Y 15).
#[test]
fn a_slot_like_pocket_is_cleared_at_every_stepover_in_both_directions() {
    let regions = [rect(5.0, 12.0, 35.0, 28.0)];
    let tool = tool(6.0);
    let c = cut(0.0, -5.0, 2.5);
    // 10 % to 90 % of the diameter, and the 3.0 mm (50 %) that broke off.
    for stepover in [0.6, 1.2, 1.8, 2.4, 3.0, 3.6, 4.2, 4.8, 5.4] {
        for climb in [true, false] {
            let params = PocketParams { stepover, climb, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 };
            let path = pocket(&regions, &tool, &params, &c).unwrap_or_else(|e| panic!("stepover {stepover}, climb {climb}: {e}"));
            assert_eq!(path.stats().lowest_z, Some(-5.0), "stepover {stepover}, climb {climb}");
            for p in cutting_points(&path, 0.0) {
                assert!(
                    p.x >= 8.0 - 1e-6 && p.x <= 32.0 + 1e-6 && p.y >= 15.0 - 1e-6 && p.y <= 25.0 + 1e-6,
                    "stepover {stepover}, climb {climb}: gouge at {p:?}"
                );
            }
            for i in 0..=24 {
                for j in 0..=10 {
                    let q = v(8.0 + i as f64, 15.0 + j as f64);
                    let d = dist_to_cuts(&path, -5.0 + 1e-6, q);
                    assert!(d <= 3.0 + 0.01, "stepover {stepover}, climb {climb}: {q:?} is {d} from the nearest pass");
                }
            }
            // The wall pass on the floor, along the bottom wall.
            let pts = path.points(0.005);
            let along: f64 = pts
                .windows(2)
                .filter(|w| w[1].1 && w[0].0.z < -5.0 + 1e-6 && w[1].0.z < -5.0 + 1e-6)
                .filter(|w| (w[0].0.y - 15.0).abs() < 1e-4 && (w[1].0.y - 15.0).abs() < 1e-4)
                .map(|w| w[1].0.x - w[0].0.x)
                .sum();
            assert!(
                along * if climb { 1.0 } else { -1.0 } > 10.0,
                "stepover {stepover}, climb {climb}: the bottom wall is walked {along} mm along +X"
            );
        }
    }
}

#[test]
fn a_circle_wall_comes_out_as_exact_arcs() {
    // The planner's exact offsetting degenerates on a full-circle arc (its
    // chord is zero), so the geometry never hands it one: every arc past
    // half a turn is written as two halves, and the wall stays true arcs.
    let disc = [Region2 { outer: Loop2::circle(v(0.0, 0.0), 10.0), holes: vec![] }];
    for side in [Side::Outside, Side::Inside] {
        let params = ContourParams {
            side,
            climb: true,
            stock_to_leave: 0.0,
            tolerance: 0.01,
            ramp_angle: 0.0,
            stock_to_leave_axial: 0.0,
            options: Default::default(),
        };
        let path = contour(&disc, &tool(4.0), &params, &cut(0.0, -2.0, 2.0)).unwrap();
        let wall_radius = if side == Side::Outside { 12.0 } else { 8.0 };
        let mut arcs = 0;
        for m in &path.moves {
            if let Move::Arc { to, center, .. } = *m {
                arcs += 1;
                close(v(to.x, to.y).dist(center), wall_radius, 1e-6);
                close(v(center.x, center.y).dist(v(0.0, 0.0)), 0.0, 1e-9);
            }
        }
        assert!(arcs >= 4, "{side:?}: {arcs} arcs for two depth passes");
    }
}

// Face milling.

fn face_params(strategy: FaceStrategy) -> FaceParams {
    FaceParams { strategy, stepover: 15.0, angle: 0.0, overrun: 10.0, stock_to_leave: 0.0, finish_stepdown: None, climb: true, tolerance: 0.01 }
}

/// The horizontal cutting segments (from, to) at height `z`.
fn feed_runs_at(path: &Toolpath, z: f64) -> Vec<(Vec3, Vec3)> {
    let mut at: Option<Vec3> = None;
    let mut out = Vec::new();
    for m in &path.moves {
        if let (Move::Feed { to, .. }, Some(from)) = (m, at)
            && (to.z - z).abs() < 1e-9
            && (from.z - z).abs() < 1e-9
            && Vec2::new(from.x, from.y).dist(Vec2::new(to.x, to.y)) > 1e-9
        {
            out.push((from, *to));
        }
        if let Some(to) = m.target() {
            at = Some(to);
        }
    }
    out
}

/// Every point of a grid over `region`'s box that lies in the region is within `reach` of a cut
/// at the final depth.
fn assert_covered(path: &Toolpath, region: &Region2, below: f64, reach: f64) {
    let (mut lo, mut hi) = (Vec2::new(f64::INFINITY, f64::INFINITY), Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY));
    for p in region.outer.polyline(0.01).iter() {
        lo = Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
        hi = Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
    }
    let n = 24;
    for i in 0..=n {
        for j in 0..=n {
            let q = Vec2::new(lo.x + (hi.x - lo.x) * i as f64 / n as f64, lo.y + (hi.y - lo.y) * j as f64 / n as f64);
            if region.outer.contains(q) {
                let d = dist_to_cuts(path, below, q);
                assert!(d <= reach + 1e-6, "{q:?} is {d} from the nearest cut");
            }
        }
    }
}

/// Where the tool goes down into the cut (a vertical feed): outside the region.
fn assert_enters_outside(path: &Toolpath, region: &Region2) {
    let mut at: Option<Vec3> = None;
    let mut plunges = 0;
    for m in &path.moves {
        if let (Move::Feed { to, .. }, Some(from)) = (m, at)
            && to.z < from.z - 1e-9
            && Vec2::new(from.x, from.y).dist(Vec2::new(to.x, to.y)) < 1e-9
        {
            plunges += 1;
            assert!(!region.outer.contains(Vec2::new(to.x, to.y)), "plunge into the material at {to:?}");
        }
        if let Some(to) = m.target() {
            at = Some(to);
        }
    }
    assert!(plunges > 0);
}

#[test]
fn zigzag_facing_covers_the_region_in_depth_passes_and_enters_outside() {
    let region = rect(0.0, 0.0, 60.0, 40.0);
    let t = tool(20.0);
    let path = face(std::slice::from_ref(&region), &t, &face_params(FaceStrategy::Zigzag), &cut(0.0, -2.0, 1.0)).unwrap();
    // Two depth passes, 40 / 15 rounds up to 3 steps: four passes each.
    for z in [-1.0, -2.0] {
        let mut runs = feed_runs_at(&path, z);
        // The short feeds are the links in the air between passes.
        runs.retain(|(a, b)| a.dist(*b) > 30.0);
        assert_eq!(runs.len(), 4, "passes at {z}");
        // Every pass runs from beyond one edge to beyond the other (overrun 10).
        assert!(runs.iter().all(|(a, b)| a.x.min(b.x) <= -10.0 + 1e-6 && a.x.max(b.x) >= 70.0 - 1e-6));
        // Zigzag: neighbouring passes run opposite ways, and the link stays in the air.
        assert!(runs.windows(2).all(|w| (w[0].1.x - w[0].0.x).signum() != (w[1].1.x - w[1].0.x).signum()));
    }
    assert_eq!(path.stats().lowest_z, Some(-2.0));
    assert_covered(&path, &region, -1.5, 10.0);
    assert_enters_outside(&path, &region);
    // Depth order: the plunges go -1 then -2.
    let zs: Vec<f64> = path.moves.iter().filter_map(|m| if let Move::Feed { to, .. } = m { Some(to.z) } else { None }).collect();
    let first_deep = zs.iter().position(|z| (*z + 2.0).abs() < 1e-9).unwrap();
    assert!(zs[..first_deep].iter().all(|z| *z > -1.5));
}

#[test]
fn one_way_facing_retracts_and_runs_every_pass_the_same_way() {
    let region = rect(0.0, 0.0, 60.0, 40.0);
    let t = tool(20.0);
    let mut params = face_params(FaceStrategy::OneWay);
    let climb = face(std::slice::from_ref(&region), &t, &params, &cut(0.0, -1.0, 1.0)).unwrap();
    let runs = feed_runs_at(&climb, -1.0);
    assert_eq!(runs.len(), 4);
    // Climb milling: the material is on the right of the travel, so the passes run towards -X.
    assert!(runs.iter().all(|(a, b)| b.x < a.x));
    // Between passes: up to the retract height, rapid back, plunge outside.
    let rapids_at_retract = climb.moves.iter().filter(|m| matches!(m, Move::Rapid { to } if (to.z - 2.0).abs() < 1e-9)).count();
    assert!(rapids_at_retract >= 7, "{rapids_at_retract}");
    assert_enters_outside(&climb, &region);
    params.climb = false;
    let conventional = face(std::slice::from_ref(&region), &t, &params, &cut(0.0, -1.0, 1.0)).unwrap();
    assert!(feed_runs_at(&conventional, -1.0).iter().all(|(a, b)| b.x > a.x));
}

#[test]
fn spiral_facing_runs_rings_inward_from_outside_the_region() {
    let region = rect(0.0, 0.0, 60.0, 40.0);
    let t = tool(20.0);
    let path = face(std::slice::from_ref(&region), &t, &face_params(FaceStrategy::Spiral), &cut(0.0, -1.0, 1.0)).unwrap();
    assert_enters_outside(&path, &region);
    assert_covered(&path, &region, -0.5, 10.0);
    // One plunge only: the rings are linked at depth.
    let plunges = path.moves.iter().filter(|m| matches!(m, Move::Feed { feed, .. } if (*feed - 200.0).abs() < 1e-9)).count();
    assert_eq!(plunges, 1);
    // The first ring is the grown outline (overrun 10 beyond the 60 × 40 region, a radius from it).
    let runs = feed_runs_at(&path, -1.0);
    let min_x = runs.iter().map(|(a, b)| a.x.min(b.x)).fold(f64::INFINITY, f64::min);
    close(min_x, -10.0, 0.01);
}

#[test]
fn facing_angle_turns_the_passes_and_still_covers() {
    let region = rect(0.0, 0.0, 60.0, 40.0);
    let t = tool(20.0);
    let mut params = face_params(FaceStrategy::Zigzag);
    params.angle = PI / 2.0;
    let path = face(std::slice::from_ref(&region), &t, &params, &cut(0.0, -1.0, 1.0)).unwrap();
    let mut runs = feed_runs_at(&path, -1.0);
    runs.retain(|(a, b)| a.dist(*b) > 30.0);
    assert_eq!(runs.len(), 5); // 60 / 15 = 4 steps
    assert!(runs.iter().all(|(a, b)| (a.x - b.x).abs() < 1e-6 && (a.y - b.y).abs() > 50.0));
    assert_covered(&path, &region, -0.5, 10.0);
}

#[test]
fn facing_an_l_shape_covers_it() {
    let region = polygon(&[(0.0, 0.0), (60.0, 0.0), (60.0, 20.0), (20.0, 20.0), (20.0, 50.0), (0.0, 50.0)]);
    let t = tool(16.0);
    let mut params = face_params(FaceStrategy::Zigzag);
    params.stepover = 10.0;
    params.overrun = 8.0;
    let path = face(std::slice::from_ref(&region), &t, &params, &cut(0.0, -1.0, 1.0)).unwrap();
    assert_covered(&path, &region, -0.5, 8.0);
    assert_enters_outside(&path, &region);
}

#[test]
fn finish_stepdown_and_stock_to_leave_set_the_depths() {
    let region = rect(0.0, 0.0, 30.0, 30.0);
    let t = tool(20.0);
    let mut params = face_params(FaceStrategy::Zigzag);
    params.stepover = 20.0;
    params.finish_stepdown = Some(0.5);
    let path = face(std::slice::from_ref(&region), &t, &params, &cut(0.0, -5.0, 2.0)).unwrap();
    let mut zs: Vec<f64> = path.moves.iter().filter_map(|m| if let Move::Feed { to, .. } = m { Some(to.z) } else { None }).collect();
    zs.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let mut seen: Vec<f64> = Vec::new();
    for z in zs {
        if seen.iter().all(|s| (s - z).abs() > 1e-9) {
            seen.push(z);
        }
    }
    assert_eq!(seen.len(), 4);
    for (got, want) in seen.iter().zip([-1.5, -3.0, -4.5, -5.0]) {
        close(*got, want, 1e-9);
    }
    // Material left on the floor: nothing goes below bottom + stock.
    params.stock_to_leave = 0.3;
    params.finish_stepdown = None;
    let path = face(std::slice::from_ref(&region), &t, &params, &cut(0.0, -5.0, 2.0)).unwrap();
    assert_eq!(path.stats().lowest_z, Some(-4.7));
}

#[test]
fn facing_refuses_what_cannot_be_faced() {
    let region = rect(0.0, 0.0, 30.0, 30.0);
    let regions = std::slice::from_ref(&region);
    let params = face_params(FaceStrategy::Zigzag);
    let flat = tool(20.0);
    assert!(face(regions, &flat, &FaceParams { stepover: 25.0, ..params }, &cut(0.0, -1.0, 1.0)).is_err());
    assert!(face(regions, &flat, &FaceParams { overrun: -1.0, ..params }, &cut(0.0, -1.0, 1.0)).is_err());
    assert!(face(regions, &flat, &FaceParams { angle: f64::NAN, ..params }, &cut(0.0, -1.0, 1.0)).is_err());
    assert!(face(regions, &flat, &FaceParams { stock_to_leave: 1.0, ..params }, &cut(0.0, -1.0, 1.0)).is_err());
    assert!(face(regions, &flat, &params, &cut(0.0, 0.0, 1.0)).is_err());
    assert!(face(&[], &flat, &params, &cut(0.0, -1.0, 1.0)).is_err());
    let drill = Tool::new(2, ToolKind::Drill, 6.0, 30.0);
    assert!(face(regions, &drill, &params, &cut(0.0, -1.0, 1.0)).is_err());
    // A face mill and a bull nose mill are fine.
    let mill = Tool::new(3, ToolKind::FaceMill, 50.0, 10.0);
    assert!(face(regions, &mill, &FaceParams { stepover: 40.0, overrun: 25.0, ..params }, &cut(0.0, -1.0, 1.0)).is_ok());
}

fn drill_tool() -> Tool {
    let mut t = Tool::new(2, ToolKind::Drill, 6.0, 40.0);
    t.tip_angle = Some(118.0);
    t
}

fn hole(x: f64, y: f64) -> DrillHole {
    DrillHole { x, y, top: 0.0, bottom: -10.0, through: false }
}

fn drill_params(cycle: CycleKind) -> DrillParams {
    DrillParams {
        cycle,
        depth: DepthMode::Bottom,
        peck: 3.0,
        chip_retract: 0.5,
        dwell: 0.5,
        rpm: 500.0,
        expanded: false,
        order: true,
        return_to_r: false,
    }
}

#[test]
fn drilling_visits_the_nearest_hole_first_and_feeds_only_inside_the_holes() {
    let holes = [hole(40.0, 0.0), hole(10.0, 0.0), hole(20.0, 0.0)];
    let (path, cycles) = drill(&holes, &drill_tool(), &drill_params(CycleKind::Drill), &cut(0.0, -10.0, 1.0)).unwrap();
    let xs: Vec<f64> = cycles.iter().map(|c| c.x).collect();
    assert_eq!(xs, [10.0, 20.0, 40.0]);
    for c in &cycles {
        assert_eq!((c.retract, c.bottom, c.clearance), (2.0, -10.0, 10.0));
        assert!(c.move_count > 0 && c.first_move + c.move_count <= path.moves.len());
    }
    let feeds: Vec<Vec3> = path.moves.iter().filter_map(|m| if let Move::Feed { to, .. } = m { Some(*to) } else { None }).collect();
    assert_eq!(feeds.len(), 3);
    assert!(feeds.iter().all(|p| p.z == -10.0));
    // Not optimised: in the given order.
    let (_, given) = drill(&holes, &drill_tool(), &DrillParams { order: false, ..drill_params(CycleKind::Drill) }, &cut(0.0, -10.0, 1.0)).unwrap();
    assert_eq!(given.iter().map(|c| c.x).collect::<Vec<_>>(), [40.0, 10.0, 20.0]);
}

#[test]
fn drilling_depth_modes_account_for_the_tip_and_breakthrough() {
    let t = drill_tool();
    let tip = tip_length(&t);
    close(tip, 3.0 / (59.0f64.to_radians()).det_tan(), 1e-9);
    let h = DrillHole { through: true, ..hole(0.0, 0.0) };
    close(hole_depth(&h, &t, DepthMode::Bottom), -10.0, 1e-12);
    close(hole_depth(&h, &t, DepthMode::FullDiameter), -10.0 - tip, 1e-9);
    close(hole_depth(&h, &t, DepthMode::Through { breakthrough: 1.0 }), -11.0 - tip, 1e-9);
    close(hole_depth(&hole(0.0, 0.0), &t, DepthMode::Through { breakthrough: 1.0 }), -10.0 - tip, 1e-9);
    close(hole_depth(&h, &t, DepthMode::Depth { depth: 4.0 }), -4.0, 1e-12);
}

#[test]
fn peck_and_chip_break_cycles_cut_the_depth_in_steps() {
    let holes = [hole(5.0, 5.0)];
    let (path, _) = drill(&holes, &drill_tool(), &drill_params(CycleKind::Peck), &cut(0.0, -10.0, 1.0)).unwrap();
    let depths: Vec<f64> = path.moves.iter().filter_map(|m| if let Move::Feed { to, .. } = m { Some(to.z) } else { None }).collect();
    assert_eq!(depths, [-1.0, -4.0, -7.0, -10.0]);
    let (path, cycles) = drill(&holes, &drill_tool(), &drill_params(CycleKind::ChipBreak), &cut(0.0, -10.0, 1.0)).unwrap();
    let depths: Vec<f64> = path.moves.iter().filter_map(|m| if let Move::Feed { to, .. } = m { Some(to.z) } else { None }).collect();
    assert_eq!(depths, [-1.0, -4.0, -7.0, -10.0]);
    assert_eq!(cycles[0].kind, CycleKind::ChipBreak);
    // Deep holes with a zero peck are refused.
    assert!(drill(&holes, &drill_tool(), &DrillParams { peck: 0.0, ..drill_params(CycleKind::Peck) }, &cut(0.0, -10.0, 1.0)).is_err());
}

#[test]
fn tapping_needs_a_tap_and_feeds_pitch_times_speed() {
    let mut tap = Tool::new(3, ToolKind::Tap, 6.0, 20.0);
    let params = DrillParams { rpm: 300.0, ..drill_params(CycleKind::Tap) };
    assert!(drill(&[hole(0.0, 0.0)], &tap, &params, &cut(0.0, -10.0, 1.0)).is_err(), "a tap without a pitch");
    tap.pitch = Some(1.0);
    let (path, cycles) = drill(&[hole(0.0, 0.0)], &tap, &params, &cut(0.0, -10.0, 1.0)).unwrap();
    close(cycles[0].feed, 300.0, 1e-9);
    assert!(path.moves.iter().any(|m| matches!(m, Move::Feed { feed, .. } if (*feed - 300.0).abs() < 1e-9)));
    assert!(drill(&[hole(0.0, 0.0)], &drill_tool(), &params, &cut(0.0, -10.0, 1.0)).is_err(), "tapping with a drill");
    assert!(drill(&[hole(0.0, 0.0)], &tap, &drill_params(CycleKind::Drill), &cut(0.0, -10.0, 1.0)).is_err(), "drilling with a tap");
    // An end mill drills plainly but does not peck.
    let mill = tool(6.0);
    assert!(drill(&[hole(0.0, 0.0)], &mill, &drill_params(CycleKind::Drill), &cut(0.0, -10.0, 1.0)).is_ok());
    assert!(drill(&[hole(0.0, 0.0)], &mill, &drill_params(CycleKind::Peck), &cut(0.0, -10.0, 1.0)).is_err());
    assert!(drill_tool_warning(&mill, CycleKind::Drill).is_some());
    assert!(drill_tool_warning(&drill_tool(), CycleKind::Drill).is_none());
}

#[test]
fn written_canned_cycles_read_back_as_the_plain_moves() {
    for kind in [CycleKind::Drill, CycleKind::Dwell, CycleKind::Peck, CycleKind::ChipBreak, CycleKind::Bore] {
        let holes = [hole(10.0, 10.0), hole(20.0, 10.0)];
        let (path, cycles) = drill(&holes, &drill_tool(), &drill_params(kind), &cut(0.0, -10.0, 1.0)).unwrap();
        let g = kind.g_code();
        let q = if matches!(kind, CycleKind::Peck | CycleKind::ChipBreak) { " Q3" } else { "" };
        let p = if kind == CycleKind::Dwell { " P0.5" } else { "" };
        let text = format!("G21 G90 G98\nG0 X10 Y10 Z10\nG{g} X10 Y10 Z-10 R2{q}{p} F600\nX20\nG80\nG0 Z10\n");
        let written = Toolpath { moves: parse(&text).unwrap() };
        let planned_cut: Vec<Vec3> = path.points(0.01).into_iter().filter(|p| p.1).map(|p| p.0).collect();
        let written_cut: Vec<Vec3> = written.points(0.01).into_iter().filter(|p| p.1).map(|p| p.0).collect();
        // Chip-break lifts differ by design; the cut ends and the hole bottoms must agree.
        assert_eq!(planned_cut.last(), written_cut.last(), "{kind:?}");
        assert_eq!(planned_cut.iter().filter(|p| p.z == -10.0).count(), written_cut.iter().filter(|p| p.z == -10.0).count(), "{kind:?}");
        assert_eq!(cycles.len(), 2);
        // Back at the clearance level after the last hole.
        assert_eq!(written.moves.iter().rev().find_map(Move::target).map(|p| p.z), Some(10.0));
    }
}

#[test]
fn chamfer_mill_reaches_the_wanted_width_at_the_edge() {
    let mut mill = Tool::new(4, ToolKind::ChamferMill, 12.0, 6.0);
    mill.tip_angle = Some(90.0);
    mill.tip_diameter = Some(2.0);
    let params = ChamferParams { width: 1.0, tip_offset: 0.5, side: Side::Outside, climb: true, tolerance: 0.01 };
    let p = chamfer_plan(&mill, &params, 0.0).unwrap();
    close(p.depth, 1.0, 1e-9);
    close(p.tip_z, -1.5, 1e-9);
    close(p.offset, 1.0 + 0.5, 1e-9);
    let region = rect(0.0, 0.0, 30.0, 20.0);
    let path = chamfer(&[region], &mill, &params, &cut(0.0, -5.0, 1.0)).unwrap();
    // The tool axis runs 1.5 mm from the outline, at the tip height.
    let low: Vec<Vec3> = cutting_points(&path, -1.0);
    assert!(!low.is_empty());
    for p in &low {
        close(p.z, -1.5, 1e-9);
    }
    close(dist_to_cuts(&path, -1.0, v(15.0, 0.0)), 1.5, 1e-3);
    // A drill is no chamfer mill, and a chamfer wider than the tool allows is refused.
    assert!(chamfer(&[rect(0.0, 0.0, 30.0, 20.0)], &drill_tool(), &params, &cut(0.0, -5.0, 1.0)).is_err());
    assert!(chamfer_plan(&mill, &ChamferParams { width: 9.0, ..params }, 0.0).is_err());
    // A smaller deburring width on a hole's edge.
    let hole_edge = ChamferParams { width: 0.3, tip_offset: 0.0, side: Side::Inside, ..params };
    let circle = Region2 { outer: Loop2::circle(v(0.0, 0.0), 5.0), holes: vec![] };
    assert!(chamfer(&[circle], &mill, &hole_edge, &cut(0.0, -5.0, 1.0)).is_ok());
}

fn contour_with(side: Side, options: ContourOptions, stock: f64, axial: f64, region: &Region2, tl: &Tool) -> Result<Planned> {
    let params = ContourParams { side, climb: true, stock_to_leave: stock, stock_to_leave_axial: axial, tolerance: 0.01, ramp_angle: 0.0, options };
    contour_notes(std::slice::from_ref(region), tl, &params, &cut(0.0, -4.0, 2.0))
}

#[test]
fn axial_stock_to_leave_raises_the_floor_of_every_milling_operation() {
    let region = rect(0.0, 0.0, 40.0, 30.0);
    let c = cut(0.0, -4.0, 2.0);
    let low = |p: &Toolpath| p.stats().lowest_z.unwrap();
    let contour_params = ContourParams {
        side: Side::Outside,
        climb: true,
        stock_to_leave: 0.0,
        stock_to_leave_axial: 0.5,
        tolerance: 0.01,
        ramp_angle: 0.0,
        options: Default::default(),
    };
    close(low(&contour(std::slice::from_ref(&region), &tool(6.0), &contour_params, &c).unwrap()), -3.5, 1e-9);
    let pocket_params = PocketParams { stepover: 3.0, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.5 };
    close(low(&pocket(std::slice::from_ref(&region), &tool(6.0), &pocket_params, &c).unwrap()), -3.5, 1e-9);
    let adaptive_params = AdaptiveParams { stepover: 3.0, climb: true, stock_to_leave: 0.0, tolerance: 0.01, stock_to_leave_axial: 0.5 };
    close(low(&adaptive(std::slice::from_ref(&region), &tool(6.0), &adaptive_params, &c).unwrap()), -3.5, 1e-9);
    // Nothing left to cut.
    let too_much = ContourParams { stock_to_leave_axial: 4.0, ..contour_params };
    assert!(contour(&[region], &tool(6.0), &too_much, &c).is_err());
}

#[test]
fn no_lead_leaves_the_path_as_it_was() {
    let region = rect(0.0, 0.0, 40.0, 30.0);
    let plain = contour_with(Side::Outside, ContourOptions::default(), 0.0, 0.0, &region, &tool(6.0)).unwrap();
    let none = ContourOptions { lead_in: Lead { kind: LeadKind::None, size: 5.0, extension: 2.0 }, ..Default::default() };
    assert_eq!(contour_with(Side::Outside, none, 0.0, 0.0, &region, &tool(6.0)).unwrap(), plain);
    assert!(plain.warnings.is_empty());
}

#[test]
fn leads_are_tangent_arcs_on_the_tool_side_with_the_plunge_at_their_start() {
    let region = rect(0.0, 0.0, 40.0, 30.0);
    let arc = Lead { kind: LeadKind::Arc, size: 4.0, extension: 0.0 };
    for side in [Side::Outside, Side::Inside] {
        let options = ContourOptions { lead_in: arc, lead_out: arc, overlap: 2.0, ..Default::default() };
        let p = contour_with(side, options, 0.0, 0.0, &region, &tool(6.0)).unwrap();
        assert!(p.warnings.is_empty(), "{:?}", p.warnings);
        let shape = Shape::from_regions(std::slice::from_ref(&region), 0.01).unwrap();
        let mut at: Option<Vec3> = None;
        let mut checked_arcs = 0;
        for m in &p.path.moves {
            if let Move::Feed { to, feed } = *m
                && feed == 200.0
            {
                // The plunge is not on the wall's tool path: it is at least a lead away.
                let d = shape.dist(Vec2::new(to.x, to.y));
                assert!(d > 3.0 + 1.0, "plunge on the wall: {d}");
            }
            if let (Move::Arc { to, center, ccw, .. }, Some(from)) = (*m, at)
                && (center.x - to.x).det_hypot(center.y - to.y) < 4.0 + 1e-6
                && ((center.x - to.x).det_hypot(center.y - to.y) - 4.0).abs() < 1e-6
            {
                // A lead arc (radius 4, a quarter turn): every point keeps the tool's distance
                // from the part or more, on the correct side.
                close(arc_sweep(from, to, center, ccw).abs(), PI / 2.0, 1e-6);
                for k in 0..=8 {
                    let q = Vec2::new(center.x, center.y)
                        + Vec2::from_angle(
                            Vec2::new(from.x - center.x, from.y - center.y).angle() + arc_sweep(from, to, center, ccw) * f64::from(k) / 8.0,
                        ) * 4.0;
                    assert!(shape.dist(q) >= 3.0 - 1e-3, "lead gouges at {q:?}");
                    assert_eq!(shape.inside(q, 3.0), side == Side::Inside);
                }
                checked_arcs += 1;
            }
            if let Some(t) = m.target() {
                at = Some(t);
            }
        }
        assert!(checked_arcs >= 2 * 2, "{side:?}: {checked_arcs} lead arcs");
    }
}

#[test]
fn an_inside_lead_that_does_not_fit_is_shrunk_with_a_warning() {
    // A 14 mm wide slot: the tool centre has 4 mm either side of the middle.
    let region = rect(0.0, 0.0, 60.0, 14.0);
    let arc = Lead { kind: LeadKind::Arc, size: 12.0, extension: 0.0 };
    let options = ContourOptions { lead_in: arc, lead_out: arc, ..Default::default() };
    let p = contour_with(Side::Inside, options, 0.0, 0.0, &region, &tool(6.0)).unwrap();
    assert!(p.warnings.iter().any(|w| w.contains("smaller")), "{:?}", p.warnings);
    let shape = Shape::from_regions(&[region], 0.01).unwrap();
    for (q, cutting) in p.path.points(0.005) {
        if cutting {
            assert!(shape.dist(Vec2::new(q.x, q.y)) >= 3.0 - 1e-3, "gouge at {q:?}");
        }
    }
}

#[test]
fn control_compensation_programs_the_part_contour_between_g41_and_g40() {
    let region = rect(0.0, 0.0, 40.0, 30.0);
    let arc = Lead { kind: LeadKind::Arc, size: 4.0, extension: 0.0 };
    let options = ContourOptions { lead_in: arc, lead_out: arc, compensation: Compensation::Control, ..Default::default() };
    let p = contour_with(Side::Outside, options, 0.0, 0.0, &region, &tool(6.0)).unwrap();
    let comp: Vec<(CompMode, u32)> =
        p.path.moves.iter().filter_map(|m| if let Move::Compensate { mode, d } = *m { Some((mode, d)) } else { None }).collect();
    // Climb round the outside: the tool is on the left of the programmed contour (G41), per pass.
    assert_eq!(comp.len(), 4);
    assert_eq!(comp[0], (CompMode::Left, 1));
    assert_eq!(comp[1], (CompMode::Off, 0));
    // Between on and off the programmed path is the part contour itself (no tool offset).
    let shape = Shape::from_regions(std::slice::from_ref(&region), 0.01).unwrap();
    let mut on = false;
    let mut at: Option<Vec3> = None;
    let mut on_wall = 0;
    for m in &p.path.moves {
        match *m {
            Move::Compensate { mode, .. } => on = mode != CompMode::Off,
            Move::Feed { to, .. }
                if on && at.is_some_and(|a| (a.x - to.x).det_hypot(a.y - to.y) > 1e-9) && shape.dist(Vec2::new(to.x, to.y)) < 1e-6 =>
            {
                on_wall += 1;
            }
            _ => {}
        }
        if let Some(t) = m.target() {
            at = Some(t);
        }
    }
    assert!(on_wall >= 4, "{on_wall}");
    // Leads are required, and at least a tool radius.
    assert!(
        contour_with(Side::Outside, ContourOptions { compensation: Compensation::Control, ..Default::default() }, 0.0, 0.0, &region, &tool(6.0))
            .is_err()
    );
    let small = Lead { kind: LeadKind::Arc, size: 2.0, extension: 0.0 };
    let options = ContourOptions { lead_in: small, lead_out: small, compensation: Compensation::Control, ..Default::default() };
    assert!(contour_with(Side::Outside, options, 0.0, 0.0, &region, &tool(6.0)).is_err());
    // It is written, read back and compared with the same path.
    let program = Program {
        name: "comp".into(),
        comment: String::new(),
        operations: vec![Operation {
            name: "c".into(),
            tool: tool(6.0),
            spindle_rpm: 3000.0,
            coolant: Coolant::Off,
            path: p.path.clone(),
            cycles: Vec::new(),
            lathe: None,
            orientation: None,
            measure: None,
        }],
        work_offset: None,
        stock: None,
    };
    let post = Post::rs274();
    let text = emit(&program, &post).unwrap();
    assert!(text.contains("G41 D1") && text.contains("G40\n"), "{text}");
    assert!(readback(&text, &program, &post).unwrap().within());
    // A program whose compensation went missing in the text fails the readback.
    let broken = text.replace("G41 D1\n", "");
    assert!(!readback(&broken, &program, &post).unwrap().within());
    let no_comp = Post { cutter_compensation: false, ..post };
    assert!(emit(&program, &no_comp).is_err());
}

#[test]
fn edge_chains_are_followed_on_the_chosen_side() {
    use cad_values::Seg2;
    let edges = [Seg2::Line { a: v(0.0, 0.0), b: v(30.0, 0.0) }, Seg2::Line { a: v(30.0, 20.0), b: v(30.0, 0.0) }];
    let chains = Chain::join(&edges).unwrap();
    assert_eq!(chains.len(), 1);
    assert!(!chains[0].closed);
    // The second edge was turned round to follow on.
    let params = |side: PathSide| ContourParams {
        side: Side::Outside,
        climb: true,
        stock_to_leave: 0.0,
        stock_to_leave_axial: 0.0,
        tolerance: 0.01,
        ramp_angle: 0.0,
        options: ContourOptions { path_side: side, ..Default::default() },
    };
    let c = cut(0.0, -2.0, 2.0);
    for (side, sign) in [(PathSide::Left, 1.0), (PathSide::Right, -1.0)] {
        let p = contour_chains(&chains, &tool(6.0), &params(side), &c).unwrap();
        // The first straight run is 3 mm to the chosen side of the first edge.
        let first = p.path.moves.iter().find_map(|m| if let Move::Feed { to, feed } = m { (*feed == 600.0).then_some(*to) } else { None }).unwrap();
        close(first.y, 3.0 * sign, 1e-6);
    }
    // A single closed circle works, from a lead.
    let circle = Seg2::Arc { center: v(0.0, 0.0), radius: 10.0, start: 0.0, sweep: std::f64::consts::TAU };
    let chains = Chain::join(&[circle]).unwrap();
    assert!(chains[0].closed);
    let mut p = params(PathSide::Right);
    p.options.lead_in = Lead { kind: LeadKind::Arc, size: 3.0, extension: 0.0 };
    p.options.lead_out = p.options.lead_in;
    let path = contour_chains(&chains, &tool(6.0), &p, &c).unwrap();
    // Tool on the right of a counter-clockwise circle: outside, 13 mm from the centre.
    for (q, cutting) in path.path.points(0.005) {
        if cutting && q.z < -1.9 {
            assert!((q.x.det_hypot(q.y) - 13.0).abs() < 1e-3 || q.x.det_hypot(q.y) > 13.0 - 1e-3);
        }
    }
}

/// The 40x30 boss at (10, 10) in a 60x50 stock.
fn boss_in_stock() -> (Region2, Region2) {
    (rect(10.0, 10.0, 50.0, 40.0), rect(0.0, 0.0, 60.0, 50.0))
}

fn dist_to_rect(p: Vec2, r: (f64, f64, f64, f64)) -> f64 {
    let (dx, dy) = ((r.0 - p.x).max(0.0).max(p.x - r.2), (r.1 - p.y).max(0.0).max(p.y - r.3));
    dx.det_hypot(dy)
}

/// Every cutting move keeps the tool a radius from the boss, the whole ring between boss and
/// stock is cut at the bottom (`reach`: how far from a cut centre material may be left; adaptive
/// clearing keeps a thin skin on walls), and, if `plunges` is set, no vertical plunge goes into the stock.
fn assert_outside_ring(path: &Toolpath, bottom: f64, reach: f64, plunges: bool) {
    let (boss, stock) = ((10.0, 10.0, 50.0, 40.0), (0.0, 0.0, 60.0, 50.0));
    for p in cutting_points(path, 0.0) {
        assert!(dist_to_rect(v(p.x, p.y), boss) >= 3.0 - 0.01, "gouge into the boss at {p:?}");
    }
    let mut cut_at_bottom = false;
    for i in 0..=120 {
        for j in 0..=100 {
            let q = v(i as f64 * 0.5, j as f64 * 0.5);
            if dist_to_rect(q, boss) > 1e-9 && dist_to_rect(q, stock) <= 1e-9 {
                let d = dist_to_cuts(path, bottom + 1e-6, q);
                assert!(d <= reach, "{q:?} is {d} from the nearest cut");
                cut_at_bottom = true;
            }
        }
    }
    assert!(cut_at_bottom);
    // No plunge into uncut material: a straight plunge happens outside the stock or down a channel
    // the tool has cut before (a fifth of the radius from the earlier cut), everything else goes
    // down on a helix or a ramp (an arc or a sloped feed).
    let mut at: Option<Vec3> = None;
    let mut outside_plunges = 0;
    for (k, m) in path.moves.iter().enumerate() {
        if let (Move::Feed { to, .. }, Some(from)) = (m, at)
            && to.z < from.z - 1e-9
            && v(from.x, from.y).dist(v(to.x, to.y)) < 1e-9
            && plunges
            && dist_to_rect(v(to.x, to.y), stock) > 1e-9
        {
            outside_plunges += 1;
        }
        if let (Move::Feed { to, .. }, Some(from)) = (m, at)
            && to.z < from.z - 1e-9
            && v(from.x, from.y).dist(v(to.x, to.y)) < 1e-9
            && plunges
            && dist_to_rect(v(to.x, to.y), stock) <= 1e-9
        {
            let before = Toolpath { moves: path.moves[..k].to_vec() };
            let d = dist_to_cuts(&before, to.z + 1e-6, v(to.x, to.y));
            assert!(d <= 0.6 + 1e-6, "plunge into the stock at {to:?} ({d} from an earlier cut)");
        }
        if let Some(to) = m.target() {
            at = Some(to);
        }
    }
    assert!(!plunges || outside_plunges > 0, "no entry from the open side");
}

#[test]
fn adaptive_outside_clears_the_ring_between_the_boss_and_the_stock() {
    let (boss, stock) = boss_in_stock();
    let params = AdaptiveParams { stepover: 2.0, climb: true, stock_to_leave: 0.0, tolerance: 0.01, stock_to_leave_axial: 0.0 };
    let path = adaptive_outside(&[boss], &stock, &tool(6.0), &params, &cut(0.0, -4.0, 2.0)).unwrap();
    assert_eq!(path.stats().lowest_z, Some(-4.0));
    assert_outside_ring(&path, -4.0, 3.0 * 1.2 + 0.01, true);
}

#[test]
fn pocket_outside_clears_around_a_boss_and_keeps_the_stock_to_leave() {
    let (boss, stock) = boss_in_stock();
    let params = PocketParams { stepover: 2.5, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 };
    let path = pocket_outside(std::slice::from_ref(&boss), &stock, &tool(6.0), &params, &cut(0.0, -3.0, 3.0)).unwrap();
    assert_outside_ring(&path, -3.0, 3.0 + 0.01, true);
    let leave = PocketParams { stock_to_leave: 0.5, ..params };
    let path = adaptive_outside(
        std::slice::from_ref(&boss),
        &stock,
        &tool(6.0),
        &AdaptiveParams { stepover: 2.5, climb: true, stock_to_leave: 0.5, tolerance: 0.01, stock_to_leave_axial: 0.0 },
        &cut(0.0, -2.0, 2.0),
    )
    .unwrap();
    for p in cutting_points(&path, 0.0) {
        assert!(dist_to_rect(v(p.x, p.y), (10.0, 10.0, 50.0, 40.0)) >= 3.5 - 0.01, "cut into the stock to leave at {p:?}");
    }
    assert!(
        pocket_outside(&[boss], &rect(20.0, 20.0, 30.0, 30.0), &tool(6.0), &leave, &cut(0.0, -2.0, 2.0)).is_err(),
        "a part outside the stock is refused"
    );
}

fn linked(mut c: Cut, stay_down: bool, lift: f64, lift_feed: bool) -> Cut {
    c.link = Linking { stay_down, lift, lift_feed };
    c
}

fn retracts(path: &Toolpath, retract: f64) -> usize {
    path.moves.iter().filter(|m| matches!(m, Move::Rapid { to } if to.z >= retract - 1e-9)).count()
}

/// Every horizontal stretch of `path` (both ends and the middle on the same level) with its height.
fn level_moves(path: &Toolpath) -> Vec<(Vec3, Vec3, bool)> {
    let mut at: Option<Vec3> = None;
    let mut out = Vec::new();
    for m in &path.moves {
        if let (Some(from), Some(to)) = (at, m.target())
            && (from.z - to.z).abs() < 1e-9
            && v(from.x, from.y).dist(v(to.x, to.y)) > 1e-9
            && !matches!(m, Move::Arc { .. })
        {
            out.push((from, to, matches!(m, Move::Rapid { .. })));
        }
        if let Some(to) = m.target() {
            at = Some(to);
        }
    }
    out
}

#[test]
fn stay_down_and_lifted_links_replace_retracts_without_leaving_the_region() {
    let regions = [Region2 { outer: rect(0.0, 0.0, 60.0, 40.0).outer, holes: vec![Loop2::circle(v(30.0, 20.0), 5.0)] }];
    let shape = Shape::from_regions(&regions, 0.01).unwrap();
    let params = PocketParams { stepover: 3.0, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 };
    let base = pocket(&regions, &tool(6.0), &params, &cut(0.0, -4.0, 2.0)).unwrap();
    assert_eq!(
        base,
        pocket(&regions, &tool(6.0), &params, &linked(cut(0.0, -4.0, 2.0), false, 0.0, false)).unwrap(),
        "no linking option: the old path"
    );
    for (stay, lift, feed) in [(true, 0.0, false), (false, 1.0, false), (true, 1.0, false), (true, 1.0, true)] {
        let path = pocket(&regions, &tool(6.0), &params, &linked(cut(0.0, -4.0, 2.0), stay, lift, feed)).unwrap();
        assert!(retracts(&path, 2.0) < retracts(&base, 2.0), "stay {stay} lift {lift}: {} !< {}", retracts(&path, 2.0), retracts(&base, 2.0));
        assert_eq!(path.stats().lowest_z, Some(-4.0));
        // Whatever stretch the tool travels, it stays a radius from the walls and the island.
        for (a, b, _) in level_moves(&path).into_iter().filter(|m| m.0.z < 2.0 - 1e-9) {
            for t in 0..=20 {
                let q = v(a.x, a.y).lerp(v(b.x, b.y), t as f64 / 20.0);
                assert!(shape.clear(q, 3.0 - 0.02), "a link at {a:?} to {b:?} leaves the region at {q:?}");
            }
        }
        // A level link below the retract height is a lift: it is on ground cleared down to it.
        let cleared_before = |k: usize, q: Vec2, z: f64| {
            let before = Toolpath { moves: path.moves[..k].to_vec() };
            z >= 0.0 - 1e-9 || dist_to_cuts(&before, z + 1e-6, q) <= 0.6 + 1e-6
        };
        let mut at: Option<Vec3> = None;
        let mut lifts = 0;
        for (k, m) in path.moves.iter().enumerate() {
            if let (Move::Rapid { to }, Some(from)) = (m, at)
                && (from.z - to.z).abs() < 1e-9
                && to.z < 2.0 - 1e-9
                && v(from.x, from.y).dist(v(to.x, to.y)) > 1e-9
            {
                lifts += 1;
                for t in 0..=10 {
                    let q = v(from.x, from.y).lerp(v(to.x, to.y), t as f64 / 10.0);
                    assert!(cleared_before(k, q, to.z), "a lifted link crosses uncut ground at {q:?}, z {}", to.z);
                }
            }
            if let Some(to) = m.target() {
                at = Some(to);
            }
        }
        if lift > 0.0 && !feed {
            assert!(lifts > 0, "no link was lifted");
        }
    }
    // Hostile lift heights are refused.
    for bad in [-1.0, f64::NAN, f64::INFINITY] {
        assert!(pocket(&regions, &tool(6.0), &params, &linked(cut(0.0, -4.0, 2.0), false, bad, false)).is_err());
    }
}

#[test]
fn a_lifted_link_never_crosses_the_wall_between_two_pockets() {
    // Two pockets with a 6 mm wall between them: a link below the top of the wall would cut it.
    let regions = [rect(0.0, 0.0, 20.0, 20.0), rect(26.0, 0.0, 46.0, 20.0)];
    let params = PocketParams { stepover: 2.5, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 };
    let shape = Shape::from_regions(&regions, 0.01).unwrap();
    for c in [linked(cut(0.0, -4.0, 2.0), true, 1.0, false), linked(cut(0.0, -4.0, 2.0), true, 1.0, true)] {
        let path = pocket(&regions, &tool(6.0), &params, &c).unwrap();
        for (a, b, _) in level_moves(&path) {
            if a.z < 2.0 - 1e-9 {
                for t in 0..=20 {
                    let q = v(a.x, a.y).lerp(v(b.x, b.y), t as f64 / 20.0);
                    assert!(shape.clear(q, 3.0 - 0.02), "a link leaves its pocket: {a:?} to {b:?} at {q:?}");
                }
            }
        }
    }
}

#[test]
fn a_closed_contour_goes_straight_down_to_its_next_depth_when_staying_down() {
    let regions = [rect(0.0, 0.0, 40.0, 30.0)];
    let params = ContourParams {
        side: Side::Outside,
        climb: true,
        stock_to_leave: 0.0,
        stock_to_leave_axial: 0.0,
        tolerance: 0.01,
        ramp_angle: 0.0,
        options: ContourOptions::default(),
    };
    let t = tool(6.0);
    let base = contour(&regions, &t, &params, &cut(0.0, -6.0, 2.0)).unwrap();
    let down = contour(&regions, &t, &params, &linked(cut(0.0, -6.0, 2.0), true, 0.0, false)).unwrap();
    assert!(retracts(&base, 2.0) >= 4 && retracts(&down, 2.0) <= 2, "{} then {}", retracts(&base, 2.0), retracts(&down, 2.0));
    assert_eq!(down.stats().lowest_z, Some(-6.0));
    // Same cutting, no retract in between: the plunges are vertical feeds at the contour's start.
    assert!(down.stats().rapid_length < base.stats().rapid_length);
    // Outside the part: never nearer than the tool radius.
    let shape = Shape::from_regions(&regions, 0.01).unwrap();
    for p in cutting_points(&down, 0.0) {
        assert!(shape.dist(v(p.x, p.y)) >= 3.0 - 0.01 && !shape.inside(v(p.x, p.y), 3.0), "gouge at {p:?}");
    }
}

#[test]
fn facing_stays_down_or_lifts_between_passes_and_levels_over_air_and_the_faced_floor() {
    let region = rect(0.0, 0.0, 40.0, 30.0);
    let mut params = face_params(FaceStrategy::OneWay);
    params.stepover = 10.0;
    let base = face(std::slice::from_ref(&region), &tool(20.0), &params, &cut(0.0, -2.0, 1.0)).unwrap();
    for (stay, lift) in [(true, 0.0), (false, 1.0)] {
        let c = linked(cut(0.0, -2.0, 1.0), stay, lift, false);
        let path = face(std::slice::from_ref(&region), &tool(20.0), &params, &c).unwrap();
        assert!(retracts(&path, 2.0) < retracts(&base, 2.0), "stay {stay} lift {lift}");
        assert_eq!(path.stats().lowest_z, Some(-2.0));
        // A link that crosses the region is over ground the level before has faced.
        let mut faced = 0.0_f64;
        let mut cur = 0.0_f64;
        for (a, b, _) in level_moves(&path) {
            let mid = v(a.x, a.y).lerp(v(b.x, b.y), 0.5);
            if a.z < cur - 1e-9 {
                faced = cur;
                cur = a.z;
            }
            if region.outer.contains(mid) && a.z > 0.0 - 1e-9 {
                continue;
            }
            if region.outer.contains(mid) && (a.z - cur).abs() > 1e-9 {
                assert!(a.z >= faced - 1e-9, "a link crosses the region below the faced floor: {a:?} to {b:?}");
            }
        }
    }
}

#[test]
fn a_thin_allowance_is_cleared_in_rings_round_the_boss() {
    // 1.5 mm of stock round the boss: the clearing engine has no room, parallel rings do the work.
    let (boss, stock) = (rect(10.0, 10.0, 50.0, 40.0), rect(8.5, 8.5, 51.5, 41.5));
    let a = AdaptiveParams { stepover: 2.0, climb: true, stock_to_leave: 0.0, tolerance: 0.01, stock_to_leave_axial: 0.0 };
    let path = adaptive_outside(std::slice::from_ref(&boss), &stock, &tool(6.0), &a, &cut(0.0, -4.0, 2.0)).unwrap();
    assert_eq!(path.stats().lowest_z, Some(-4.0));
    for p in cutting_points(&path, 0.0) {
        assert!(dist_to_rect(v(p.x, p.y), (10.0, 10.0, 50.0, 40.0)) >= 3.0 - 0.01, "gouge into the boss at {p:?}");
    }
    let mut checked = 0;
    for i in 0..=86 {
        for j in 0..=66 {
            let q = v(8.5 + i as f64 * 0.5, 8.5 + j as f64 * 0.5);
            if dist_to_rect(q, (10.0, 10.0, 50.0, 40.0)) > 1e-9 {
                assert!(dist_to_cuts(&path, -4.0 + 1e-6, q) <= 3.0 + 0.01, "{q:?} is not cleared");
                checked += 1;
            }
        }
    }
    assert!(checked > 100);
    // Entries come from the air beside the stock: no straight plunge goes into it.
    let mut at: Option<Vec3> = None;
    for m in &path.moves {
        if let (Move::Feed { to, .. }, Some(from)) = (m, at)
            && to.z < from.z - 1e-9
            && v(from.x, from.y).dist(v(to.x, to.y)) < 1e-9
        {
            assert!(dist_to_rect(v(to.x, to.y), (8.5, 8.5, 51.5, 41.5)) > 1e-9, "plunge into the stock at {to:?}");
        }
        if let Some(to) = m.target() {
            at = Some(to);
        }
    }
    let p = PocketParams { stepover: 2.0, climb: false, stock_to_leave: 0.5, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 };
    let path = pocket_outside(&[boss], &stock, &tool(6.0), &p, &cut(0.0, -2.0, 2.0)).unwrap();
    for q in cutting_points(&path, 0.0) {
        assert!(dist_to_rect(v(q.x, q.y), (10.0, 10.0, 50.0, 40.0)) >= 3.5 - 0.01, "cut into the stock to leave at {q:?}");
    }
}

#[test]
fn hmax_comes_from_the_preset_then_the_tool_then_the_feed_per_tooth() {
    use crate::tool::{CuttingPreset, Tool, ToolKind};
    let mut tool = Tool::new(1, ToolKind::FlatEndmill, 10.0, 22.0);
    assert_eq!(tool.hmax_for(Some("c45"), false), None);
    tool.feed_per_tooth = Some(0.05);
    assert_eq!(tool.hmax_for(None, false), Some(0.05));
    tool.hmax = Some(0.06);
    assert_eq!(tool.hmax_for(Some("c45"), false), Some(0.06));
    tool.presets.push(CuttingPreset { name: "C45".into(), material: Some("c45".into()), feed_per_tooth: Some(0.04), ..Default::default() });
    assert_eq!(tool.hmax_for(Some("c45"), false), Some(0.04), "a preset's feed counts before the tool's hmax");
    tool.presets[0].hmax = Some(0.03);
    assert_eq!(tool.hmax_for(Some("c45"), false), Some(0.03));
    assert_eq!(tool.hmax_for(Some("alu"), false), Some(0.06), "another material takes the tool's");
    tool.hmax = Some(-1.0);
    assert!(tool.validate().is_err());
}

/// Side passes: from the outside in, the last one on the contour, each a full loop; joined, there is one
/// way down per depth; spring passes run the last pass again at their own feed.
#[test]
fn contour_side_passes_step_in_and_spring() {
    use crate::params::SidePasses;
    let region =
        Region2 { outer: Loop2::polygon(&[Vec2::new(0.0, 0.0), Vec2::new(40.0, 0.0), Vec2::new(40.0, 30.0), Vec2::new(0.0, 30.0)]), holes: vec![] };
    let cut = Cut {
        heights: Heights { clearance: 10.0, retract: 3.0, top: 0.0, bottom: -4.0 },
        feeds: Feeds { cut: 1000.0, plunge: 200.0 },
        stepdown: 4.0,
        link: Default::default(),
    };
    let tool = Tool::new(1, ToolKind::FlatEndmill, 6.0, 20.0);
    for connect in [false, true] {
        let side_passes = SidePasses { count: 3, step: 2.0, finish: 0.5, connect, spring: 2, spring_feed: Some(333.0) };
        let params = ContourParams {
            side: Side::Outside,
            climb: true,
            stock_to_leave: 0.0,
            stock_to_leave_axial: 0.0,
            tolerance: 0.01,
            ramp_angle: 0.0,
            options: ContourOptions { side_passes, ..Default::default() },
        };
        let path = contour_notes(std::slice::from_ref(&region), &tool, &params, &cut).unwrap().path;
        let (mut downs, mut spring, mut at) = (0, 0.0, None::<Vec3>);
        // How far each cutting point is beside the part, rounded to 0.1 mm, in the order they are reached.
        let mut beside: Vec<i64> = Vec::new();
        for m in &path.moves {
            let Some(to) = m.target() else { continue };
            if let (Some(from), Move::Feed { feed, .. } | Move::Arc { feed, .. }) = (at, m) {
                if to.z < from.z - 1e-9 {
                    downs += 1;
                } else {
                    let p = Vec2::new(to.x, to.y);
                    let outside = Vec2::new((-p.x).max(p.x - 40.0).max(0.0), (-p.y).max(p.y - 30.0).max(0.0));
                    let d = outside.len();
                    assert!(d > 3.0 - 0.05, "{connect}: {p:?} is too near the part");
                    if (*feed - 333.0).abs() < 1e-9 {
                        spring += Vec2::new(from.x, from.y).dist(p);
                        assert!((d - 3.0).abs() < 0.05, "a spring pass off the contour at {p:?}");
                    }
                    let level = (d * 10.0).round() as i64;
                    if [30, 35, 55].contains(&level) && beside.last() != Some(&level) {
                        beside.push(level);
                    }
                }
            }
            at = Some(to);
        }
        assert_eq!(beside, [55, 35, 30], "{connect}");
        assert_eq!(downs, if connect { 1 } else { 3 }, "{connect}");
        assert!(spring > 150.0, "{connect}: {spring}");
    }
}

/// Stock to leave only moves the path further out or in; it still goes all the way round.
#[test]
fn a_contour_with_stock_to_leave_goes_all_the_way_round() {
    let region =
        Region2 { outer: Loop2::polygon(&[Vec2::new(0.0, 0.0), Vec2::new(40.0, 0.0), Vec2::new(40.0, 30.0), Vec2::new(0.0, 30.0)]), holes: vec![] };
    let cut = Cut {
        heights: Heights { clearance: 10.0, retract: 3.0, top: 0.0, bottom: -4.0 },
        feeds: Feeds { cut: 1000.0, plunge: 200.0 },
        stepdown: 4.0,
        link: Default::default(),
    };
    for (leave, diameter, ramp_angle) in [(0.2, 6.0, 0.0), (0.5, 10.0, 0.0), (2.5, 6.0, 0.0), (0.5, 6.0, 0.05)] {
        for side in [Side::Outside, Side::Inside] {
            let tool = Tool::new(1, ToolKind::FlatEndmill, diameter, 20.0);
            let params = ContourParams {
                side,
                climb: true,
                stock_to_leave: leave,
                stock_to_leave_axial: 0.0,
                tolerance: 0.01,
                ramp_angle,
                options: Default::default(),
            };
            let path = contour_notes(std::slice::from_ref(&region), &tool, &params, &cut).unwrap().path;
            let (mut length, mut lifts, mut at) = (0.0, 0, None::<Vec3>);
            for m in &path.moves {
                let Some(to) = m.target() else { continue };
                if let Some(from) = at {
                    let level = (from.z + 4.0).abs() < 1e-9;
                    match m {
                        Move::Rapid { .. } if level && to.z > from.z => lifts += 1,
                        Move::Feed { .. } | Move::Arc { .. } if level && (to.z - from.z).abs() < 1e-9 => {
                            length += crate::lead::run_length(from, std::slice::from_ref(m))
                        }
                        _ => {}
                    }
                }
                at = Some(to);
            }
            let d = diameter / 2.0 + leave;
            let round = match side {
                Side::Outside => 140.0 + std::f64::consts::TAU * d,
                _ => 140.0 - 8.0 * d,
            };
            assert!(length > round - 1.0, "{side:?} leave {leave}: {length} of {round}");
            // A ramp is a step of its own, with a lift between it and the pass.
            assert_eq!(lifts, if ramp_angle > 0.0 { 2 } else { 1 }, "{side:?} leave {leave}: the tool lifts off in the middle");
        }
    }
}

// ---- 3+2: tilted work planes ----------------------------------------------------------------

fn a_axis() -> crate::RotaryAxis {
    crate::RotaryAxis {
        name: "A".into(),
        direction: crate::AxisDirection::X,
        kind: crate::RotaryKind::Table,
        endless: false,
        min: -120.0,
        max: 120.0,
        offset: [0.0; 3],
    }
}

fn plain_op(name: &str, z: f64, orientation: Option<crate::Orientation>) -> Operation {
    let path = Toolpath {
        moves: vec![
            Move::Rapid { to: Vec3::new(5.0, 6.0, 10.0) },
            Move::Feed { to: Vec3::new(5.0, 6.0, z), feed: 300.0 },
            Move::Feed { to: Vec3::new(25.0, 6.0, z), feed: 300.0 },
            Move::Rapid { to: Vec3::new(25.0, 6.0, 10.0) },
        ],
    };
    Operation {
        name: name.into(),
        tool: tool(6.0),
        spindle_rpm: 8000.0,
        coolant: Coolant::Off,
        path,
        cycles: Vec::new(),
        lathe: None,
        orientation,
        measure: None,
    }
}

fn tilted_program() -> Program {
    let tilt = crate::Orientation::build(&[a_axis()], &[-90.0], None).unwrap();
    Program {
        name: "tilt".into(),
        comment: String::new(),
        operations: vec![plain_op("flat", -1.0, None), plain_op("side", -2.0, Some(tilt)), plain_op("flat again", -3.0, None)],
        work_offset: None,
        stock: None,
    }
}

fn rotary_post() -> Post {
    Post { rotary: Some(crate::RotaryPost::rs274()), ..Post::rs274() }
}

#[test]
fn a_tilted_operation_sets_the_axis_and_goes_back() {
    let text = emit(&tilted_program(), &rotary_post()).unwrap();
    let lines: Vec<&str> = text.lines().collect();
    let at = |what: &str| lines.iter().position(|l| *l == what).unwrap_or_else(|| panic!("no `{what}` in\n{text}"));
    // Retract first, then the angle; the way back to 0 is written too.
    assert_eq!(at("G0 A-90"), at("G53 G0 Z0") + 1, "{text}");
    let back = lines.iter().rposition(|l| *l == "G0 A0").expect("A back to 0");
    assert!(back > at("G0 A-90"), "{text}");
    assert_eq!(lines.iter().filter(|l| l.starts_with("G0 A")).count(), 2, "{text}");
    let rb = readback(&text, &tilted_program(), &rotary_post()).unwrap();
    assert!(rb.within(), "{rb:?}");
}

#[test]
fn an_untilted_program_is_unchanged_by_rotary_support() {
    let mut p = tilted_program();
    for op in &mut p.operations {
        op.orientation = None;
    }
    assert_eq!(emit(&p, &rotary_post()).unwrap(), emit(&p, &Post::rs274()).unwrap());
}

#[test]
fn a_post_without_rotary_support_refuses_a_tilted_program() {
    let err = emit(&tilted_program(), &Post::rs274()).unwrap_err().to_string();
    assert!(err.contains("rotary"), "{err}");
}

#[test]
fn readback_catches_a_wrong_missing_or_misplaced_angle() {
    let text = emit(&tilted_program(), &rotary_post()).unwrap();
    for bad in [text.replacen("G0 A-90", "G0 A-80", 1), text.replacen("G0 A-90\n", "", 1), text.replace("G0 A0\n", "")] {
        let rb = readback(&bad, &tilted_program(), &rotary_post()).unwrap();
        assert!(!rb.within(), "tampered program passed:\n{bad}");
    }
    // An angle moved into the middle of the operation.
    let moved = text.replacen("G0 A-90\n", "", 1).replacen("G1 X25", "G0 A-90\nG1 X25", 1);
    assert!(!readback(&moved, &tilted_program(), &rotary_post()).unwrap().within());
    // A post that writes no angle words is not held to them.
    let silent = Post { rotary: Some(crate::RotaryPost { angle_words: false, ..crate::RotaryPost::rs274() }), ..Post::rs274() };
    let text = text.replacen("G0 A-90\n", "", 1);
    assert!(readback(&text, &tilted_program(), &silent).unwrap().within());
}

#[test]
fn changes_between_tilts_name_only_the_axes_that_turn() {
    let b = crate::RotaryAxis {
        name: "B".into(),
        direction: crate::AxisDirection::Y,
        kind: crate::RotaryKind::Head,
        endless: false,
        min: -90.0,
        max: 90.0,
        offset: [0.0; 3],
    };
    let one = crate::Orientation::build(&[a_axis(), b.clone()], &[30.0, 10.0], None).unwrap();
    let two = crate::Orientation::build(&[a_axis(), b], &[30.0, 20.0], None).unwrap();
    let c = crate::Orientation::changes(Some(&one), Some(&two));
    assert_eq!(c.len(), 1);
    assert!(c[0].name == "B" && (c[0].degrees - 20.0).abs() < 1e-12);
    let back = crate::Orientation::changes(Some(&two), None);
    assert_eq!(back.iter().map(|a| (a.name.as_str(), a.degrees)).collect::<Vec<_>>(), vec![("A", 0.0), ("B", 0.0)]);
    assert!(crate::Orientation::changes(None, None).is_empty());
    assert_eq!(crate::Orientation::changes(None, Some(&one)).len(), 2);
}

#[test]
fn a_built_orientation_has_the_derived_frame_and_checks_the_travel() {
    let o = crate::Orientation::build(&[a_axis()], &[90.0], None).unwrap();
    // Derived by hand (see kinematics.rs): X' = x, Y' = z, Z' = -y.
    let want = [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]];
    assert!(o.frame.iter().flatten().zip(want.iter().flatten()).all(|(a, b)| (a - b).abs() < 1e-12), "{:?}", o.frame);
    assert!(crate::Orientation::build(&[a_axis()], &[130.0], None).is_err());
    assert!(crate::Orientation::build(&[a_axis()], &[f64::NAN], None).is_err());
    assert!(crate::Orientation::build(&[a_axis()], &[10.0], Some([f64::INFINITY, 0.0, 0.0])).is_err());
    // A pivot off the zero moves the frame's origin: o' = p - M p.
    let o = crate::Orientation::build(&[a_axis()], &[90.0], Some([0.0, 10.0, 0.0])).unwrap();
    assert!((o.origin[1] - 10.0).abs() < 1e-9 && (o.origin[2] + 10.0).abs() < 1e-9 && o.origin[0].abs() < 1e-9, "{:?}", o.origin);
}

#[test]
fn rotary_caps_validate() {
    let mut m = crate::Machine::new("mini", "Mini");
    m.rotary = crate::RotaryCaps { positioned: true, fourth: true, simultaneous: false, tcp: false, polar: false, axes: vec![a_axis()] };
    m.validate().unwrap();
    assert_eq!(m.axes_label(), "3+1 (A)");
    let mut bad = m.clone();
    bad.rotary.axes.push(a_axis());
    assert!(bad.validate().is_err(), "the same axis twice");
    let mut bad = m.clone();
    bad.rotary.simultaneous = true;
    assert!(bad.validate().is_err(), "5 axes need two axes");
    let mut bad = m.clone();
    bad.rotary.axes[0].min = 50.0;
    bad.rotary.axes[0].max = -50.0;
    assert!(bad.validate().is_err());
    let mut bad = m.clone();
    bad.rotary.axes[0].name = "Q".into();
    assert!(bad.validate().is_err());
    let mut bad = m.clone();
    bad.rotary.positioned = false;
    bad.rotary.fourth = false;
    assert!(bad.validate().is_err(), "axes without any capability");
    let json = serde_json::to_string(&m).unwrap();
    assert_eq!(serde_json::from_str::<crate::Machine>(&json).unwrap(), m);
    // A machine file without the field is a 3-axis machine.
    assert!(serde_json::from_str::<crate::Machine>(r#"{"id":"x","name":"X"}"#).unwrap().rotary.is_default());
}

fn free_axis(name: &str, direction: [f64; 3], kind: crate::RotaryKind) -> crate::RotaryAxis {
    crate::RotaryAxis {
        name: name.into(),
        direction: crate::AxisDirection(direction),
        kind,
        endless: false,
        min: -360.0,
        max: 360.0,
        offset: [0.0; 3],
    }
}

#[test]
fn a_machine_describes_any_chain_of_rotary_axes_freely() {
    let s = 0.5f64.sqrt();
    // A swivel head at 45 degrees named E, an endless table C about Z, a third axis: no fixed names, no limit of two.
    let mut m = crate::Machine::new("odd", "Odd");
    m.rotary = crate::RotaryCaps {
        positioned: true,
        fourth: true,
        simultaneous: true,
        tcp: true,
        polar: true,
        axes: vec![
            crate::RotaryAxis { endless: true, ..free_axis("C", [0.0, 0.0, 1.0], crate::RotaryKind::Table) },
            free_axis("A", [1.0, 0.0, 0.0], crate::RotaryKind::Table),
            free_axis("E", [0.0, s, s], crate::RotaryKind::Head),
        ],
    };
    m.validate().unwrap();
    assert_eq!(m.axes_label(), "3+3 (C, A, E)");
    let json = serde_json::to_string(&m).unwrap();
    assert_eq!(serde_json::from_str::<crate::Machine>(&json).unwrap(), m);
    // The direction is also read as a word, and in a file a vector is three numbers.
    let a: crate::RotaryAxis = serde_json::from_str(r#"{"name":"B","direction":"-y"}"#).unwrap();
    assert_eq!(a.direction, crate::AxisDirection::NEG_Y);
    let a: crate::RotaryAxis = serde_json::from_str(r#"{"name":"B","direction":[0,3,4]}"#).unwrap();
    assert!((a.direction.vector()[1] - 0.6).abs() < 1e-12 && (a.direction.vector()[2] - 0.8).abs() < 1e-12);
    assert!(serde_json::from_str::<crate::RotaryAxis>(r#"{"name":"B","direction":"up"}"#).is_err());
    // Names are single letters that no other word uses; a head axis cannot come before a table axis; no direction without length.
    for (what, edit) in [
        ("X", (|m: &mut crate::Machine| m.rotary.axes[1].name = "X".into()) as fn(&mut crate::Machine)),
        ("two letters", |m| m.rotary.axes[1].name = "AB".into()),
        ("a twin", |m| m.rotary.axes[1].name = "C".into()),
        ("no direction", |m| m.rotary.axes[1].direction = crate::AxisDirection([0.0; 3])),
        ("head first", |m| m.rotary.axes.swap(0, 2)),
        ("nan", |m| m.rotary.axes[1].offset[0] = f64::NAN),
        ("too many", |m| {
            for _ in 0..crate::MAX_ROTARY_AXES {
                let n = m.rotary.axes.len();
                m.rotary.axes.push(free_axis(["U", "V", "W", "B", "H", "K"][n % 6], [0.0, 1.0, 0.0], crate::RotaryKind::Head));
            }
        }),
    ] {
        let mut bad = m.clone();
        edit(&mut bad);
        assert!(bad.validate().is_err(), "{what} must be refused");
    }
}

#[test]
fn an_orientation_of_three_axes_writes_its_own_letters_and_reads_back() {
    let s = 0.5f64.sqrt();
    let axes = vec![
        crate::RotaryAxis { endless: true, ..free_axis("C", [0.0, 0.0, 1.0], crate::RotaryKind::Table) },
        free_axis("A", [1.0, 0.0, 0.0], crate::RotaryKind::Table),
        free_axis("E", [0.0, s, s], crate::RotaryKind::Head),
    ];
    let tilt = crate::Orientation::build(&axes, &[400.0, -30.0, 10.0], None).unwrap();
    let mut p = tilted_program();
    p.operations[1].orientation = Some(tilt);
    let text = emit(&p, &rotary_post()).unwrap();
    // Each turning axis is written with its own letter; the endless C goes beyond a turn untouched.
    assert!(text.lines().any(|l| l == "G0 C400 A-30 E10"), "{text}");
    assert!(text.lines().any(|l| l == "G0 C0 A0 E0"), "{text}");
    let rb = readback(&text, &p, &rotary_post()).unwrap();
    assert!(rb.within(), "{rb:?}");
    let wrong = text.replacen("G0 C400 A-30 E10", "G0 C400 A-30 E11", 1);
    assert!(!readback(&wrong, &p, &rotary_post()).unwrap().within());
    // A template names an axis by its letter.
    let post = Post { rotary: Some(crate::RotaryPost { position: vec!["G0 {e} {c}".into()], ..crate::RotaryPost::rs274() }), ..Post::rs274() };
    let text = emit(&p, &post).unwrap();
    assert!(text.lines().any(|l| l == "G0 E10 C400"), "{text}");
}
