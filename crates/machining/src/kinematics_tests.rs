use super::*;

const X: [f64; 3] = [1.0, 0.0, 0.0];
const Y: [f64; 3] = [0.0, 1.0, 0.0];
const Z: [f64; 3] = [0.0, 0.0, 1.0];

fn axis(d: [f64; 3]) -> ChainAxis {
    ChainAxis { direction: d, min: -360.0, max: 360.0 }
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
    let limited = ChainAxis { direction: X, min: -10.0, max: 120.0 };
    // +Y needs -90, outside the travel, and 270 is outside too.
    let s = solve(&[limited], Y).unwrap();
    assert_eq!(s.len(), 1);
    assert!(!s[0].within_limits);
    // With 0..360 the same normal is reached at 270.
    let s = solve(&[ChainAxis { direction: X, min: 0.0, max: 360.0 }], Y).unwrap();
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
    assert!(solve(&[ChainAxis { direction: [2.0, 0.0, 0.0], min: 0.0, max: 1.0 }], Z).is_err());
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
