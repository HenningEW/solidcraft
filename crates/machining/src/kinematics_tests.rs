use super::*;
use cad_geom::det::DetMath;

const X: [f64; 3] = [1.0, 0.0, 0.0];
const Y: [f64; 3] = [0.0, 1.0, 0.0];
const Z: [f64; 3] = [0.0, 0.0, 1.0];

fn axis(d: [f64; 3]) -> ChainAxis {
    ChainAxis { direction: d, min: -360.0, max: 360.0, endless: false, point: [0.0; 3] }
}

fn near(a: [f64; 3], b: [f64; 3]) -> bool {
    (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9)
}

#[test]
fn a_plus_90_about_x_is_derived_by_hand() {
    // R(+X, 90) = [[1,0,0],[0,0,-1],[0,1,0]]: z -> (0,-1,0), y -> (0,0,1), x -> x.
    let m = chain_rotation(&[axis(X)], &[90.0]).unwrap();
    assert!(near(apply(&m, Z), [0.0, -1.0, 0.0]));
    assert!(near(column(&m, 0), [1.0, 0.0, 0.0]) && near(column(&m, 1), [0.0, 0.0, 1.0]) && near(column(&m, 2), [0.0, -1.0, 0.0]));
    // Tilted (x, y, z) = (1, 2, 3) is the workpiece point (x, -z, y) = (1, -3, 2).
    assert!(near(from_tilted(&m, [0.0; 3], [1.0, 2.0, 3.0]), [1.0, -3.0, 2.0]));
    assert!(near(to_tilted(&m, [0.0; 3], [1.0, -3.0, 2.0]), [1.0, 2.0, 3.0]));
}

#[test]
fn a_minus_90_gives_a_tool_pointing_to_plus_y() {
    let m = chain_rotation(&[axis(X)], &[-90.0]).unwrap();
    assert!(near(apply(&m, Z), [0.0, 1.0, 0.0]));
    assert!(near(from_tilted(&m, [0.0; 3], [1.0, 2.0, 3.0]), [1.0, 3.0, -2.0]));
}

#[test]
fn a_face_normal_plus_y_needs_a_minus_90() {
    let s = solve(&[axis(X)], Y).unwrap();
    assert_eq!(s.len(), 1);
    assert!((s[0].angles[0] + 90.0).abs() < 1e-9 && s[0].within_limits && !s[0].singular);
    let s = solve(&[axis(X)], [0.0, -1.0, 0.0]).unwrap();
    assert!((s[0].angles[0] - 90.0).abs() < 1e-9);
}

#[test]
fn a_negative_direction_flips_the_sign() {
    let s = solve(&[axis([-1.0, 0.0, 0.0])], Y).unwrap();
    assert!((s[0].angles[0] - 90.0).abs() < 1e-9);
}

#[test]
fn one_axis_cannot_reach_a_normal_off_its_circle() {
    // About X the tool axis stays in the Y-Z plane.
    assert!(solve(&[axis(X)], X).unwrap().is_empty());
    assert!(solve(&[axis(X)], [1.0, 1.0, 0.0]).unwrap().is_empty());
}

#[test]
fn travel_limits_and_equivalent_angles() {
    let limited = ChainAxis { direction: X, min: -10.0, max: 120.0, ..axis(X) };
    // +Y needs -90, outside the travel, and 270 is outside too.
    let s = solve(&[limited], Y).unwrap();
    assert_eq!(s.len(), 1);
    assert!(!s[0].within_limits);
    // With 0..360 the same normal is reached at 270.
    let s = solve(&[ChainAxis { min: 0.0, max: 360.0, ..axis(X) }], Y).unwrap();
    assert!(s[0].within_limits && (s[0].angles[0] - 270.0).abs() < 1e-9);
    assert!(check_travel(&[limited], &["A"], &[130.0]).is_err());
    assert!(check_travel(&[limited], &["A"], &[100.0]).is_ok());
}

#[test]
fn a_chain_on_the_tool_axis_is_singular() {
    // A lone C axis (about Z) cannot tilt the tool: only +Z is reachable, with C free.
    let s = solve(&[axis(Z)], Z).unwrap();
    assert!(s[0].singular && s[0].angles == vec![0.0]);
    assert!(solve(&[axis(Z)], X).unwrap().is_empty());
}

#[test]
fn table_table_c_on_a_has_two_solutions() {
    // List: workpiece to tool: [C (about Z), A (about X)]. M z = R_C(c) R_A(a) z.
    // R_A(a) z = (0, -sin a, cos a); target (0, 1, 0): sin a = -1 -> a = -90, c = 0 (R_C(c) turns it:
    // the target is the image of (0,-sin a,cos a) under R_C(c)): the second solution is a = +90, c = 180.
    let chain = [axis(Z), axis(X)];
    let s = solve(&chain, Y).unwrap();
    assert_eq!(s.len(), 2);
    assert!(s.iter().any(|v| (v.angles[0]).abs() < 1e-9 && (v.angles[1] + 90.0).abs() < 1e-9), "{s:?}");
    assert!(s.iter().any(|v| (v.angles[0].abs() - 180.0).abs() < 1e-9 && (v.angles[1] - 90.0).abs() < 1e-9), "{s:?}");
    for v in &s {
        assert!(near(tool_axis(&chain, &v.angles).unwrap(), Y));
    }
}

#[test]
fn a_tilted_diagonal_normal_roundtrips() {
    let n = [1.0, 2.0, 2.0];
    let l = 3.0;
    let n = [n[0] / l, n[1] / l, n[2] / l];
    for chain in [[axis(Z), axis(X)], [axis(Z), axis(Y)], [axis(X), axis(Y)], [axis(Y), axis(X)]] {
        for v in solve(&chain, n).unwrap() {
            assert!(near(tool_axis(&chain, &v.angles).unwrap(), n), "{chain:?} {v:?}");
        }
    }
}

#[test]
fn the_tool_along_the_outer_axis_is_singular_in_the_outer_angle() {
    // [C, A]: target +Z means A = 0 and C free.
    let s = solve(&[axis(Z), axis(X)], Z).unwrap();
    assert!(s[0].singular);
    assert!(near(tool_axis(&[axis(Z), axis(X)], &s[0].angles).unwrap(), Z));
}

#[test]
fn hostile_input_is_refused() {
    assert!(solve(&[], Z).is_err());
    assert!(solve(&[axis(X)], [0.0; 3]).is_err());
    assert!(solve(&[axis(X)], [f64::NAN, 0.0, 1.0]).is_err());
    assert!(solve(&[axis(X), axis(X)], Z).is_err());
    assert!(solve(&[axis(X), axis(Y), axis(Z)], Z).is_err());
    assert!(solve(&[ChainAxis { min: 0.0, max: 1.0, ..axis([2.0, 0.0, 0.0]) }], Z).is_err());
    assert!(chain_rotation(&[axis(X)], &[f64::INFINITY]).is_err());
    assert!(chain_rotation(&[axis(X)], &[1.0, 2.0]).is_err());
}

#[test]
fn rotation_about_a_pivot_keeps_the_pivot_fixed() {
    let m = chain_rotation(&[axis(X)], &[90.0]).unwrap();
    let p = [5.0, 10.0, 20.0];
    let o = origin_about(&m, p);
    // The pivot has tilted coordinates (0,0,0)... in the frame with origin o it maps to itself.
    // p = o + M q  =>  q = M^T (p - o) = M^T (M p) = p: the pivot keeps its coordinates.
    assert!(near(to_tilted(&m, o, p), p));
    assert!(near(from_tilted(&m, o, [0.0; 3]), o));
}

#[test]
fn a_head_b_and_a_table_c_reach_the_side_in_two_ways() {
    // [C table about Z, B head about Y]: M z = R_C(c) R_B(b) z with R_B(b) z = (sin b, 0, cos b) and
    // R_C(c) (x, y, z) = (x cos c - y sin c, x sin c + y cos c, z). Target +X: cos b = 0 and
    // sin b cos c = 1: b = 90, c = 0, or b = -90, c = 180.
    let chain = [axis(Z), axis(Y)];
    let s = solve(&chain, X).unwrap();
    assert_eq!(s.len(), 2, "{s:?}");
    assert!(s.iter().any(|v| v.angles[0].abs() < 1e-9 && (v.angles[1] - 90.0).abs() < 1e-9), "{s:?}");
    assert!(s.iter().any(|v| (v.angles[0].abs() - 180.0).abs() < 1e-9 && (v.angles[1] + 90.0).abs() < 1e-9), "{s:?}");
    // With the head limited to 0..100 degrees only the first is inside the travel, and it comes first.
    let limited = [axis(Z), ChainAxis { min: 0.0, max: 100.0, ..axis(Y) }];
    let s = solve(&limited, X).unwrap();
    assert!(s[0].within_limits && !s[1].within_limits, "{s:?}");
}

#[test]
fn an_axis_offset_moves_the_origin_of_the_tilted_plane() {
    // A = 90 about the line through (0, 0, -50) along X. R(X, 90) maps (x, y, z) to (x, -z, y); the
    // translation that keeps (0, 0, -50) in place is t = p - R p = (0,0,-50) - (0,50,0) = (0,-50,-50).
    let on_a_line = ChainAxis { point: [0.0, 0.0, -50.0], ..axis(X) };
    let (m, t) = chain_pose(&[on_a_line], &[90.0], None).unwrap();
    assert!(near(t, [0.0, -50.0, -50.0]), "{t:?}");
    assert!(near(apply(&m, [0.0, 0.0, -50.0]), [0.0, 50.0, 0.0]));
    assert!(near(add(apply(&m, [0.0, 0.0, -50.0]), t), [0.0, 0.0, -50.0]));
    // A pivot named by the operation replaces the axis' own point and gives origin_about.
    let (m0, t0) = chain_pose(&[on_a_line], &[90.0], Some([5.0, 10.0, 20.0])).unwrap();
    assert!(near(t0, origin_about(&m0, [5.0, 10.0, 20.0])));
    // Axes that do not meet: A about X through z = -50 carries C about Z through (30, 0, 0). At A = 90 the C line
    // (30,0,0) goes to (30, 0, 0) + t... the point on C's line stands at M_A * (30,0,0) + t_A = (30, -50, -50).
    let chain = [on_a_line, ChainAxis { point: [30.0, 0.0, 0.0], ..axis(Z) }];
    let (_, t2) = chain_pose(&chain, &[90.0, 0.0], None).unwrap();
    assert!(near(t2, [0.0, -50.0, -50.0]), "a rotation by 0 adds nothing: {t2:?}");
    let (m3, t3) = chain_pose(&chain, &[90.0, 90.0], None).unwrap();
    // The C turn is about the line through (30,0,0) after A carried it: the carried point stays fixed in the map.
    let carried = add(apply(&chain_pose(&chain[..1], &[90.0], None).unwrap().0, [30.0, 0.0, 0.0]), chain_pose(&chain[..1], &[90.0], None).unwrap().1);
    assert!(near(add(apply(&m3, [30.0, 0.0, 0.0]), t3), carried), "{t3:?}");
}

#[test]
fn an_oblique_axis_at_45_degrees_turns_z_to_y_by_half_a_turn() {
    // About d = (0, s, s) with s = 1/sqrt 2: R(d, 180) z = 2 (d . z) d - z = 2 s (0, s, s) - (0,0,1) = (0, 1, 0).
    let s = 0.5f64.sqrt();
    let chain = [axis([0.0, s, s])];
    let sol = solve(&chain, Y).unwrap();
    assert_eq!(sol.len(), 1);
    assert!((sol[0].angles[0].abs() - 180.0).abs() < 1e-9, "{sol:?}");
    assert!(near(tool_axis(&chain, &sol[0].angles).unwrap(), Y));
    // A direction off that cone cannot be reached by the single axis.
    assert!(solve(&chain, X).unwrap().is_empty());
}

#[test]
fn an_endless_axis_ignores_its_travel() {
    let endless = ChainAxis { min: 0.0, max: 10.0, endless: true, ..axis(X) };
    let s = solve(&[endless], Y).unwrap();
    assert!(s[0].within_limits && (s[0].angles[0] + 90.0).abs() < 1e-9, "{s:?}");
    assert!(check_travel(&[endless], &["A"], &[1000.0]).is_ok());
    assert!(check_travel(&[ChainAxis { endless: false, ..endless }], &["A"], &[1000.0]).is_err());
}

#[test]
fn a_fixed_axis_leaves_two_to_solve_in_a_longer_chain() {
    // [C fixed at 90 about Z, A about X]: M z = R_Z(90) (0, -sin a, cos a) = (sin a, 0, cos a) for R_Z(90)(x, y) = (-y, x).
    // Target +X: a = 90.
    let chain = [axis(Z), axis(X)];
    let s = solve_fixed(&chain, X, &[Some(90.0), None]).unwrap();
    assert_eq!(s.len(), 1, "{s:?}");
    assert!((s[0].angles[0] - 90.0).abs() < 1e-9 && (s[0].angles[1] - 90.0).abs() < 1e-9, "{s:?}");
    // Three axes: the two outer ones turn, the middle one is fixed at 0, and the result runs forward again.
    let three = [axis(Z), axis(X), axis(Y)];
    let n = [1.0 / 3.0, 2.0 / 3.0, 2.0 / 3.0];
    for fixed in [[None, None, Some(30.0)], [Some(20.0), None, None], [None, Some(-40.0), None]] {
        for v in solve_fixed(&three, n, &fixed).unwrap() {
            assert!(near(tool_axis(&three, &v.angles).unwrap(), n), "{fixed:?} {v:?}");
        }
    }
    assert!(solve(&three, n).is_err(), "three free axes cannot be solved");
    assert!(solve_fixed(&three, n, &[None, None]).is_err());
}

#[test]
fn forward_and_back_reproduce_the_tool_axis_and_the_tip_for_every_chain_shape() {
    // Only chains whose innermost axis is not along the tool (Z) at 0: there the tool axis fixes every angle (up to the
    // two solutions), so the angles that made it must come back. The other kind, [.., Z], cannot do that by
    // geometry: see `an_axis_along_the_tool_cannot_be_read_back_from_the_tool_axis`.
    let s = 0.5f64.sqrt();
    let (p1, p2) = ([10.0, -20.0, 30.0], [0.0, 5.0, -15.0]);
    let shapes: Vec<Vec<ChainAxis>> = vec![
        vec![axis(X)],
        vec![axis(Z), axis(Y)],
        vec![axis(Z), axis(X)],
        // Lines that do not meet.
        vec![ChainAxis { point: p1, ..axis(Z) }, ChainAxis { point: p2, ..axis(X) }],
        vec![ChainAxis { point: p1, ..axis(X) }, ChainAxis { point: p2, ..axis(Y) }],
        vec![axis(Z), axis([0.0, s, s])],
    ];
    // A target every shape reaches by construction: the tool axis it has at some angles.
    for chain in shapes {
        let angles: Vec<f64> = (0..chain.len()).map(|i| 25.0 + 17.0 * i as f64).collect();
        let (m, t) = chain_pose(&chain, &angles, None).unwrap();
        let axis_out = column(&m, 2);
        let tip_in_tilted = [3.0, -4.0, 5.0];
        let tip = from_tilted(&m, t, tip_in_tilted);
        let solutions = solve(&chain, axis_out).unwrap();
        for sol in &solutions {
            assert!(!sol.singular, "{chain:?} {sol:?}");
            let (m2, t2) = chain_pose(&chain, &sol.angles, None).unwrap();
            assert!(near(column(&m2, 2), axis_out), "{chain:?} {sol:?}");
            // The other solution has the same tool axis but another tilted plane (its X', Y' and, with offsets, its
            // origin), so the same tilted coordinates are another point there: only the same angles give the same tip.
            if sol.angles.iter().zip(&angles).all(|(a, b)| (a - b).abs() < 1e-6) {
                assert!(near(from_tilted(&m2, t2, tip_in_tilted), tip), "{chain:?}");
            }
        }
        assert!(
            solutions.iter().any(|s| s.angles.iter().zip(&angles).all(|(a, b)| (a - b).abs() < 1e-6)),
            "the angles that made it come back: {chain:?}"
        );
    }
}

#[test]
fn an_axis_along_the_tool_cannot_be_read_back_from_the_tool_axis() {
    // Chain [A about X, C about Z], workpiece to tool, so C is next to the tool. The tool axis is
    //   M z = R_X(a) R_Z(c) z = R_X(a) z = (0, -sin a, cos a),  because R_Z(c) z = z for every c.
    // c is not in it: no inverse of the tool axis alone can give c back, whatever the offsets (they move the origin t,
    // never a direction). `a` is unique, as (0, -sin a, cos a) passes each direction once per turn. So the one right
    // answer to a = 25, c = 42 is a = 25 with c free, set to 0 and flagged `singular`.
    let (p1, p2) = ([10.0, -20.0, 30.0], [0.0, 5.0, -15.0]);
    let chain = [ChainAxis { point: p1, ..axis(X) }, ChainAxis { point: p2, ..axis(Z) }];
    let (m, t) = chain_pose(&chain, &[25.0, 42.0], None).unwrap();
    let (sin_a, cos_a) = 25.0f64.to_radians().det_sin_cos();
    assert!(near(column(&m, 2), [0.0, -sin_a, cos_a]));
    let s = solve(&chain, column(&m, 2)).unwrap();
    assert_eq!(s.len(), 1, "{s:?}");
    assert!(s[0].singular && s[0].within_limits, "{s:?}");
    assert!((s[0].angles[0] - 25.0).abs() < 1e-9 && s[0].angles[1] == 0.0, "{s:?}");
    let (m0, t0) = chain_pose(&chain, &s[0].angles, None).unwrap();
    assert!(near(column(&m0, 2), column(&m, 2)));
    // The two poses are not the same one: T_A T_C q = T_A (R_Z(42) (q - p2) + p2), so pose (25, 42) at q is pose (25, 0) at q
    // turned by 42 about the C line. A caller must run the code and the plane with the SAME angles, those of the solution.
    let q = [3.0, -4.0, 5.0];
    let (sin_c, cos_c) = 42.0f64.to_radians().det_sin_cos();
    let d = [q[0] - p2[0], q[1] - p2[1]];
    let turned = [cos_c * d[0] - sin_c * d[1] + p2[0], sin_c * d[0] + cos_c * d[1] + p2[1], q[2]];
    let tip = from_tilted(&m, t, q);
    assert!(near(from_tilted(&m0, t0, turned), tip));
    assert!(!near(from_tilted(&m0, t0, q), tip));
    // With C held at its angle nothing is free any more: both angles and the tip come back.
    let s = solve_fixed(&chain, column(&m, 2), &[None, Some(42.0)]).unwrap();
    assert_eq!(s.len(), 1, "{s:?}");
    assert!(!s[0].singular && (s[0].angles[0] - 25.0).abs() < 1e-9 && s[0].angles[1] == 42.0, "{s:?}");
    let (m1, t1) = chain_pose(&chain, &s[0].angles, None).unwrap();
    assert!(near(from_tilted(&m1, t1, q), tip));
}

#[test]
fn the_pose_of_offset_axes_matches_numbers_worked_out_by_hand() {
    // Right-hand rule, thumb along the axis, a quarter turn: about +X, Y goes to Z and Z to -Y: (x, y, z) -> (x, -z, y);
    // about +Z, X goes to Y and Y to -X: (x, y, z) -> (-y, x, z). A line through p: subtract p, turn, add p.
    let a = ChainAxis { point: [10.0, -20.0, 30.0], ..axis(X) };
    let c = ChainAxis { point: [0.0, 5.0, -15.0], ..axis(Z) };
    let q = [3.0, -4.0, 5.0];
    let check = |chain: &[ChainAxis], angles: &[f64], point: [f64; 3], tool: [f64; 3]| {
        let (m, t) = chain_pose(chain, angles, None).unwrap();
        assert!(near(from_tilted(&m, t, q), point), "{chain:?} {angles:?}: {:?}", from_tilted(&m, t, q));
        assert!(near(column(&m, 2), tool), "{chain:?} {angles:?}: {:?}", column(&m, 2));
        (m, t)
    };
    // A alone: q - p = (-7, 16, -25) -> (-7, 25, 16) -> + p = (3, 5, 46).
    check(&[a], &[90.0], [3.0, 5.0, 46.0], [0.0, -1.0, 0.0]);
    // A at -90, (x, y, z) -> (x, z, -y): (-7, 16, -25) -> (-7, -25, -16) -> (3, -45, 14).
    check(&[a], &[-90.0], [3.0, -45.0, 14.0], [0.0, 1.0, 0.0]);
    // C alone: q - p = (3, -9, 20) -> (9, 3, 20) -> + p = (9, 8, 5).
    check(&[c], &[90.0], [9.0, 8.0, 5.0], [0.0, 0.0, 1.0]);
    // [A, C]: the axis next to the tool turns first. C gives (9, 8, 5); then A: (-1, 28, -25) -> (-1, 25, 28) -> (9, 5, 58).
    // The origin goes the same way: (0, 0, 0) -> C (5, 5, 0) -> A: (-5, 25, -30) -> (-5, 30, 25) -> (5, 10, 55).
    let (m, t) = check(&[a, c], &[90.0, 90.0], [9.0, 5.0, 58.0], [0.0, -1.0, 0.0]);
    assert!(near(t, [5.0, 10.0, 55.0]), "{t:?}");
    // X' = A(C(x)) = A(y) = z and Y' = A(C(y)) = A(-x) = -x.
    assert!(near(column(&m, 0), Z) && near(column(&m, 1), [-1.0, 0.0, 0.0]), "{m:?}");
    // [C, A], the other order: A gives (3, 5, 46); then C: (3, 0, 61) -> (0, 3, 61) -> (0, 8, 46). Tool: -y -> x.
    check(&[c, a], &[90.0, 90.0], [0.0, 8.0, 46.0], [1.0, 0.0, 0.0]);
}
