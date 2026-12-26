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
