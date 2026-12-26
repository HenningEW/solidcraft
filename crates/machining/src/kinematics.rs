//! Rotary-axis kinematics of a milling machine: the tool axis (a direction in the workpiece
//! frame) as a function of the angles of one or two rotary axes, and back.
//!
//! **Why here and not in solidcore:** this is no geometry of a body but the description of what a
//! *machine* can reach (axes, their order, their limits, the choice between two solutions). It
//! computes with plain numbers on three-vectors and has no kernel dependency, so it stays with
//! the machine model it serves (`machine.rs`); the vector arithmetic is the small fixed set of a
//! 3x3 rotation (below). Sine, cosine and the inverse functions are the deterministic ones of
//! `cad_geom::det` (the same bits on every platform).
//!
//! # Conventions (fixed here, tested in `kinematics_tests.rs`)
//!
//! * Angles are degrees. Every angle is the rotation **of the tool relative to the workpiece,
//!   right-handed about the axis direction** (ISO 841 / ISO 230): positive A turns the tool
//!   from +Z towards -Y about +X. A table axis turns the workpiece the opposite way physically,
//!   which is already taken into account: the sign is the same for table and head axes. An axis
//!   whose machine direction is reversed is given as `-X`, `-Y` or `-Z` (the direction is signed).
//! * The axes of a chain are listed **from the workpiece to the tool**: for a table with C on A
//!   (the workpiece sits on C, C on A) the list is `[C, A]`; for a head with B above A (the tool
//!   sits on A) it is `[B, A]`; for a head and a table `[C(table), B(head)]`. The rotation of
//!   the whole chain is `M = R1(a1) * R2(a2) * ...`, so the tool axis in the workpiece frame is
//!   `M * (0, 0, 1)` and the tilted plane's axes X', Y', Z' are the columns of `M` (the workpiece
//!   frame turned by the same rotation). All angles at 0 give the identity: no tilt.
//! * A rotation `R(d, a)` about the unit direction `d` by `a` is the right-handed one:
//!   `R(+X, a) = [[1,0,0],[0,cos a,-sin a],[0,sin a,cos a]]`.
//!
//! Hand-derived anchor (the tests check it): A = +90 about +X gives `M * z = (0, -1, 0)` and the
//! tilted axes X' = (1,0,0), Y' = (0,0,1), Z' = (0,-1,0): a point with tilted coordinates
//! `(x, y, z)` is the workpiece point `(x, -z, y)`. A = -90 gives the tool axis `(0, 1, 0)` and
//! `(x, y, z)` -> `(x, z, -y)`.

use cad_geom::det;

use crate::{Result, invalid};

/// Most rotary axes in a chain (5-axis machines have two).
pub const MAX_CHAIN: usize = 2;

/// A rotation matrix, row-major: `m[row][col]`; its columns are the images of X, Y and Z.
pub type Mat3 = [[f64; 3]; 3];

/// The identity.
pub const IDENTITY: Mat3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// One rotary axis of a chain: its signed unit direction and its travel in degrees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChainAxis {
    pub direction: [f64; 3],
    pub min: f64,
    pub max: f64,
}

/// One way to reach a tool axis.
#[derive(Clone, Debug, PartialEq)]
pub struct Solution {
    /// The angle of each axis of the chain (degrees), in the chain's order, inside the travel
    /// when `within_limits`.
    pub angles: Vec<f64>,
    /// Every angle lies in its axis' travel (a multiple of 360 degrees added or taken is tried).
    pub within_limits: bool,
    /// An angle is not fixed by the tool axis here (the tool axis lies along an axis, so that axis
    /// can turn without moving it): it was set to 0. Near this pose a 5-axis path flips the axes.
    pub singular: bool,
}

const EPS: f64 = 1.0e-9;

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn scale(a: [f64; 3], k: f64) -> [f64; 3] {
    [a[0] * k, a[1] * k, a[2] * k]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn len(a: [f64; 3]) -> f64 {
    det::sqrt(dot(a, a))
}

fn unit(a: [f64; 3]) -> Option<[f64; 3]> {
    let l = len(a);
    (l.is_finite() && l > EPS).then(|| scale(a, 1.0 / l))
}

/// `m * v`.
pub fn apply(m: &Mat3, v: [f64; 3]) -> [f64; 3] {
    [dot(m[0], v), dot(m[1], v), dot(m[2], v)]
}

/// `a * b`.
pub fn mul(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut out = [[0.0; 3]; 3];
    for (i, row) in out.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    out
}

/// The transposed matrix, which is the inverse of a rotation.
pub fn transpose(m: &Mat3) -> Mat3 {
    [[m[0][0], m[1][0], m[2][0]], [m[0][1], m[1][1], m[2][1]], [m[0][2], m[1][2], m[2][2]]]
}

/// Column `i` of `m`: the image of the `i`-th axis.
pub fn column(m: &Mat3, i: usize) -> [f64; 3] {
    [m[0][i], m[1][i], m[2][i]]
}

/// The right-handed rotation about the unit direction `d` by `degrees` (Rodrigues' formula).
pub fn rotation(d: [f64; 3], degrees: f64) -> Mat3 {
    let (s, c) = det::sin_cos(degrees.to_radians());
    let t = 1.0 - c;
    let [x, y, z] = d;
    [[t * x * x + c, t * x * y - s * z, t * x * z + s * y], [t * x * y + s * z, t * y * y + c, t * y * z - s * x], [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]
}

/// The signed angle (degrees, -180 to 180) from `a` to `b` about the unit direction `d`, for two
/// vectors square to `d`.
fn signed_angle(d: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    det::atan2(dot(d, cross(a, b)), dot(a, b)).to_degrees()
}

/// An angle in -180 to 180 degrees.
pub fn wrap_degrees(a: f64) -> f64 {
    let r = a.rem_euclid(360.0);
    if r > 180.0 { r - 360.0 } else { r }
}

/// `angle` (or the angle a multiple of 360 degrees away) inside `min..=max`, if there is one.
pub fn fit_to_travel(angle: f64, min: f64, max: f64) -> Option<f64> {
    let base = wrap_degrees(angle);
    [0.0, -360.0, 360.0, -720.0, 720.0].into_iter().map(|k| base + k).find(|a| *a >= min - 1.0e-7 && *a <= max + 1.0e-7).map(|a| a.clamp(min, max))
}

fn check_chain(chain: &[ChainAxis]) -> Result<()> {
    if chain.is_empty() || chain.len() > MAX_CHAIN {
        return invalid(format!("a rotary chain has 1 to {MAX_CHAIN} axes"));
    }
    for axis in chain {
        let l = len(axis.direction);
        if !axis.direction.iter().all(|v| v.is_finite()) || (l - 1.0).abs() > 1.0e-9 {
            return invalid("a rotary axis direction must be a unit vector");
        }
        if !(axis.min.is_finite() && axis.max.is_finite() && axis.min <= axis.max) {
            return invalid("a rotary axis needs a travel with its least angle not above its greatest");
        }
    }
    if let [a, b] = chain
        && len(cross(a.direction, b.direction)) < 1.0e-6
    {
        return invalid("the two rotary axes of a chain must not be parallel");
    }
    Ok(())
}

/// The rotation `M` of a chain at `angles` (degrees, one per axis, the chain's order): the tilted
/// plane's axes are its columns, `M * z` is the tool axis. The angles are not checked against the
/// travel (see [`check_travel`]).
pub fn chain_rotation(chain: &[ChainAxis], angles: &[f64]) -> Result<Mat3> {
    check_chain(chain)?;
    if angles.len() != chain.len() || angles.iter().any(|a| !a.is_finite() || a.abs() > 1.0e6) {
        return invalid(format!("the rotary chain has {} axes: give one finite angle for each", chain.len()));
    }
    let mut m = IDENTITY;
    for (axis, angle) in chain.iter().zip(angles) {
        m = mul(&m, &rotation(axis.direction, *angle));
    }
    Ok(m)
}

/// The tool axis (a unit vector in the workpiece frame) at `angles`.
pub fn tool_axis(chain: &[ChainAxis], angles: &[f64]) -> Result<[f64; 3]> {
    Ok(apply(&chain_rotation(chain, angles)?, [0.0, 0.0, 1.0]))
}

/// Says which axis' travel an angle leaves, as a message for the user; `Ok` when all are inside.
pub fn check_travel(chain: &[ChainAxis], names: &[&str], angles: &[f64]) -> Result<()> {
    for (i, (axis, angle)) in chain.iter().zip(angles).enumerate() {
        if fit_to_travel(*angle, axis.min, axis.max).is_none() || (*angle < axis.min - 1.0e-7 || *angle > axis.max + 1.0e-7) {
            let name = names.get(i).copied().unwrap_or("?");
            return invalid(format!("axis {name}: {angle:.3} degrees is outside its travel ({} to {} degrees)", axis.min, axis.max));
        }
    }
    Ok(())
}

/// The angles that bring the tool axis to `target` (a direction in the workpiece frame, need not
/// be a unit vector): none when it cannot be reached, one or two otherwise, those inside the
/// travel first, then by the smaller sum of angles. Every solution is checked by running the
/// chain forward again.
pub fn solve(chain: &[ChainAxis], target: [f64; 3]) -> Result<Vec<Solution>> {
    check_chain(chain)?;
    let Some(t) = unit(target).filter(|t| t.iter().all(|v| v.is_finite())) else { return invalid("the tool axis is not a direction") };
    let ez = [0.0, 0.0, 1.0];
    // Each candidate: the angles in the chain's order, and whether an axis was free.
    let mut found: Vec<(Vec<f64>, bool)> = Vec::new();
    // `outer` = the first axis of the chain (turns the workpiece frame last), `inner` = the one
    // next to the tool; the tool axis is outer(inner(z)).
    match chain {
        [only] => {
            let d = only.direction;
            let (pz, pt) = (sub(ez, scale(d, dot(ez, d))), sub(t, scale(d, dot(t, d))));
            if (dot(ez, d) - dot(t, d)).abs() > 1.0e-7 {
                return Ok(Vec::new());
            }
            if len(pz) < 1.0e-7 {
                found.push((vec![0.0], true));
            } else {
                found.push((vec![signed_angle(d, pz, pt)], false));
            }
        }
        [outer, inner] => {
            let (d_out, d_in) = (outer.direction, inner.direction);
            let c = dot(ez, d_in);
            let k = dot(t, d_out) - c * dot(d_in, d_out);
            let mut phis: Vec<(f64, bool)> = Vec::new();
            let r2 = 1.0 - c * c;
            if r2 < 1.0e-12 {
                // The tool axis lies along the inner axis: it stays z whatever the inner angle.
                if (dot(ez, d_out) - dot(t, d_out)).abs() <= 1.0e-7 {
                    phis.push((0.0, true));
                }
            } else {
                let r = det::sqrt(r2);
                let Some(e1) = unit(sub(ez, scale(d_in, c))) else { return Ok(Vec::new()) };
                let e2 = cross(d_in, e1);
                let (a1, a2) = (dot(e1, d_out), dot(e2, d_out));
                let amp = r * det::sqrt(a1 * a1 + a2 * a2);
                if amp < 1.0e-9 {
                    // The inner axis is parallel to the outer one's direction in effect: no angle of
                    // it changes the component the outer axis keeps.
                    if k.abs() <= 1.0e-7 {
                        phis.push((0.0, true));
                    }
                } else {
                    let q = k / amp;
                    if q.abs() <= 1.0 + 1.0e-9 {
                        let q = q.clamp(-1.0, 1.0);
                        let (psi, spread) = (det::atan2(a2, a1).to_degrees(), det::acos(q).to_degrees());
                        phis.push((psi + spread, false));
                        if spread > 1.0e-6 {
                            phis.push((psi - spread, false));
                        }
                    }
                }
            }
            for (phi, free_inner) in phis {
                let u = apply(&rotation(d_in, phi), ez);
                let (pu, pt) = (sub(u, scale(d_out, dot(u, d_out))), sub(t, scale(d_out, dot(t, d_out))));
                if len(pu) < 1.0e-7 || len(pt) < 1.0e-7 {
                    // The tool axis lies along the outer axis: the outer angle is free.
                    found.push((vec![0.0, phi], true));
                } else {
                    found.push((vec![signed_angle(d_out, pu, pt), phi], free_inner));
                }
            }
        }
        _ => return invalid(format!("a rotary chain has 1 to {MAX_CHAIN} axes")),
    }
    let mut out: Vec<Solution> = Vec::new();
    for (angles, singular) in found {
        let angles: Vec<f64> = angles.into_iter().map(wrap_degrees).collect();
        let back = tool_axis(chain, &angles)?;
        if len(sub(back, t)) > 1.0e-6 {
            continue;
        }
        let fitted: Vec<Option<f64>> = chain.iter().zip(&angles).map(|(a, v)| fit_to_travel(*v, a.min, a.max)).collect();
        let within = fitted.iter().all(Option::is_some);
        let angles = if within { fitted.into_iter().flatten().collect() } else { angles };
        let angles: Vec<f64> = angles.into_iter().map(|a| if a.abs() < 1.0e-9 { 0.0 } else { a }).collect();
        if !out.iter().any(|s: &Solution| s.angles.iter().zip(&angles).all(|(a, b)| (a - b).abs() < 1.0e-6)) {
            out.push(Solution { angles, within_limits: within, singular });
        }
    }
    out.sort_by(|a, b| {
        let sum = |s: &Solution| s.angles.iter().map(|v| v.abs()).sum::<f64>();
        b.within_limits.cmp(&a.within_limits).then(sum(a).total_cmp(&sum(b)))
    });
    Ok(out)
}

/// The vector `v` in a frame with the origin `o` and axes `m`'s columns (workpiece -> tilted).
pub fn to_tilted(m: &Mat3, o: [f64; 3], v: [f64; 3]) -> [f64; 3] {
    apply(&transpose(m), sub(v, o))
}

/// A tilted-frame point in the workpiece frame.
pub fn from_tilted(m: &Mat3, o: [f64; 3], v: [f64; 3]) -> [f64; 3] {
    add(o, apply(m, v))
}

/// The origin of the tilted frame when the tilt is a rotation of the work coordinate system about
/// the point `pivot` (workpiece frame): `pivot - M * pivot`. The work zero itself stays the origin
/// of the machine coordinates: a point with tilted coordinates `q` is then written as `q` (plus
/// the zero) when the rotary axes really pass through `pivot`.
pub fn origin_about(m: &Mat3, pivot: [f64; 3]) -> [f64; 3] {
    sub(pivot, apply(m, pivot))
}

#[cfg(test)]
#[path = "kinematics_tests.rs"]
mod tests;
