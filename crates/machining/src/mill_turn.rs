//! Milling with driven tools on a turned workpiece: where the work plane of a milling operation lies on the
//! workpiece, and how its path becomes the path of a driven tool.
//!
//! A milling strategy plans in a flat work plane with Z up out of the material. On a lathe that plane is either
//!
//! * the **end face** ([`Place::Face`]): square to the turning axis, at the free end, Z' pointing away from the stock; the
//!   rotary axis (C) can index the plane about the axis; or
//! * a **side plane** ([`Place::Side`]): touching the cylinder at the angle C, Z' pointing radially out, X' along the axis
//!   (towards the chuck), Y' round the surface.
//!
//! A path in the end face goes out as X, Y, Z of the setup (the control converts, [`DrivenMode::Face`]) or, where the
//! control cannot, converted here to a radius and a C angle ([`DrivenMode::Polar`], see [`crate::polar`]). A path in a side
//! plane is a path in radius (X), C and Z ([`DrivenMode::Lateral`]) at one C angle: it can reach what lies on the line
//! of the surface along the axis (holes on a centre line, slots along Z); anything off that line needs a Y axis or the C axis
//! to interpolate, and is refused with that said.
//!
//! Nothing here knows a control: the moves and the name of the mode go to the post.

use cad_geom::det;

use crate::path::{Move, Toolpath};
use crate::polar::{PolarSpec, to_polar};
use crate::program::{DrivenMode, DrivenWork};
use crate::{CamError, Result, invalid};
use cad_values::{Vec2, Vec3};

/// Where a milling operation's plane lies on the workpiece.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Place {
    /// The end face, indexed by `c` degrees about the axis. `out` is +1 where the free end looks to +Z, else -1.
    Face { c: f64, out: f64 },
    /// The cylinder's side at the C angle `c` degrees.
    Side { c: f64 },
}

/// A work plane in setup coordinates: its X', Y' and Z' axes and its origin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneFrame {
    pub x: [f64; 3],
    pub y: [f64; 3],
    pub z: [f64; 3],
    pub origin: [f64; 3],
}

impl PlaneFrame {
    /// The setup coordinates of the plane's point `(x, y, z)`.
    pub fn point(&self, p: Vec3) -> Vec3 {
        let c = |i: usize| self.origin[i] + p.x * self.x[i] + p.y * self.y[i] + p.z * self.z[i];
        Vec3::new(c(0), c(1), c(2))
    }

    /// Whether the plane's X'Y' turns the other way round than the setup's XY (a mirrored plane: arcs change their sense).
    fn mirrored(&self) -> bool {
        self.x[0] * self.y[1] - self.x[1] * self.y[0] < 0.0
    }
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// The end face at `z_face`, looking to `out` (+1 or -1 along Z), indexed by `c` degrees: X' at `c` from X, Z' = out, Y' = Z' x X'.
pub fn face_frame(z_face: f64, out: f64, c: f64) -> PlaneFrame {
    let (s, co) = det::sin_cos(c.to_radians());
    let x = [co, s, 0.0];
    let z = [0.0, 0.0, out];
    PlaneFrame { x, y: cross(z, x), z, origin: [0.0, 0.0, z_face] }
}

/// The plane touching the cylinder at `c` degrees: Z' radial (cos c, sin c, 0), X' = -Z, Y' = Z' x X' = (-sin c, cos c, 0); the origin is on the axis at Z 0.
pub fn side_frame(c: f64) -> PlaneFrame {
    let (s, co) = det::sin_cos(c.to_radians());
    let z = [co, s, 0.0];
    let x = [0.0, 0.0, -1.0];
    PlaneFrame { x, y: cross(z, x), z, origin: [0.0; 3] }
}

/// The plane of `place` for a stock whose free end is at `z_face`.
pub fn frame_of(place: Place, z_face: f64) -> PlaneFrame {
    match place {
        Place::Face { c, out } => face_frame(z_face, out, c),
        Place::Side { c } => side_frame(c),
    }
}

/// Where the plane a face normal (setup coordinates) names lies: the end face when the normal runs along the axis and
/// looks out of the free end, a side plane when it is radial.
///
/// # Errors
/// A normal that is not a unit vector, one that points into the held end, or a slanted one (needs a tilting tool: not built).
pub fn place_of_normal(normal: [f64; 3], chuck_at_max_z: bool) -> Result<Place> {
    let len = det::sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]);
    if !len.is_finite() || len < 1.0e-9 {
        return invalid("the face has no direction");
    }
    let n = [normal[0] / len, normal[1] / len, normal[2] / len];
    let out = if chuck_at_max_z { -1.0 } else { 1.0 };
    if n[2].abs() > 1.0 - 1.0e-6 {
        if n[2] * out < 0.0 {
            return invalid("that face looks into the chuck: the held end cannot be machined (turn the part round in another setup)");
        }
        return Ok(Place::Face { c: 0.0, out });
    }
    if n[2].abs() < 1.0e-6 {
        return Ok(Place::Side { c: det::atan2(n[1], n[0]).to_degrees() });
    }
    invalid("that face is slanted to the turning axis: working it needs a tool that tilts (a B axis), which this machine model does not have")
}

/// How the end face's path is written.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FaceOutput {
    /// X and Y as they are; the control interpolates the rotary axis itself.
    Cartesian,
    /// Converted here to a radius and a C angle.
    Polar,
}

/// What the conversion needs to know of the stock.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stock {
    /// The bore's radius and the outer radius (mm).
    pub r0: f64,
    pub r1: f64,
    /// The free stretch of Z (not held).
    pub free: (f64, f64),
    /// The Z of the end face worked on.
    pub z_face: f64,
    /// The tool is brought round the stock at this radius and (for the end face) height before a move between places.
    pub safe_radius: f64,
    /// The distance above the face at which the tool goes round (mm).
    pub safe_height: f64,
}

/// A path as a driven tool's: the moves, the work and what to tell.
#[derive(Clone, Debug, PartialEq)]
pub struct Driven {
    pub path: Toolpath,
    /// The path as seen in the setup (X, Y, Z), for showing; the plane's own for a side plane.
    pub shown: Toolpath,
    pub work: DrivenWork,
    pub warnings: Vec<String>,
}

/// The deepest a path of a side plane may be off the centre line before it is refused (mm).
const OFF_LINE: f64 = 0.05;

fn finite(v: Vec3) -> Result<Vec3> {
    if [v.x, v.y, v.z].iter().all(|c| c.is_finite() && c.abs() <= 1.0e9) {
        Ok(v)
    } else {
        Err(CamError::Unsafe("a coordinate of the path is not a finite number".into()))
    }
}

/// The plane path of an end face in setup coordinates: the plane's frame applied, arcs kept (their sense flips with a mirror).
fn face_to_setup(path: &Toolpath, frame: &PlaneFrame, warnings: &mut Vec<String>) -> Result<Toolpath> {
    let mirrored = frame.mirrored();
    let mut moves = Vec::with_capacity(path.moves.len());
    let mut dropped_speed = false;
    for m in &path.moves {
        match *m {
            Move::Rapid { to } => moves.push(Move::Rapid { to: frame.point(finite(to)?) }),
            Move::Feed { to, feed } => moves.push(Move::Feed { to: frame.point(finite(to)?), feed }),
            Move::Arc { to, center, ccw, feed } => {
                let c = frame.point(Vec3::new(center.x, center.y, 0.0));
                moves.push(Move::Arc { to: frame.point(finite(to)?), center: Vec2::new(c.x, c.y), ccw: ccw != mirrored, feed });
            }
            Move::Dwell { .. } => moves.push(*m),
            Move::Spindle { .. } => dropped_speed = true,
            Move::Compensate { .. } => {
                return invalid("the control's cutter compensation cannot be used for a driven tool: compensate in SolidCraft");
            }
            Move::ArcXz { .. } | Move::Thread { .. } => return invalid("a turning move has no place in the path of a milling operation"),
        }
    }
    if dropped_speed {
        warnings.push("a speed change inside the path was left out: the driven tool runs at the operation's speed".into());
    }
    Ok(Toolpath { moves })
}

/// The first point of a path that has one.
fn first_target(path: &Toolpath) -> Option<Vec3> {
    path.moves.iter().find_map(Move::target)
}

/// A cut must not go into the held end: with the free end looking to +Z (`out` > 0) nothing below the free stretch's least Z, else nothing above its greatest.
/// Cuts in the air before the face are free to go anywhere.
fn check_feeds_free(path: &Toolpath, free: (f64, f64), out: f64) -> Result<()> {
    for m in &path.moves {
        if let Move::Feed { to, .. } | Move::Arc { to, .. } = m
            && (if out >= 0.0 { to.z < free.0 - 1.0e-6 } else { to.z > free.1 + 1.0e-6 })
        {
            return Err(CamError::Unsafe(format!(
                "a cut reaches Z {:.3}, into the held end (the free stretch is {:.3} to {:.3}; the chuck holds the rest)",
                to.z, free.0, free.1
            )));
        }
    }
    Ok(())
}

/// A milling path of the end face as a driven tool's.
///
/// # Errors
/// Compensation, a cut outside the free stretch, a path through the axis (when converting: or too near it), a C angle outside `range`.
pub fn face_to_driven(
    path: &Toolpath,
    frame: &PlaneFrame,
    how: FaceOutput,
    stock: &Stock,
    range: Option<(f64, f64)>,
    tolerance: f64,
) -> Result<Driven> {
    let mut warnings = Vec::new();
    let setup_path = face_to_setup(path, frame, &mut warnings)?;
    check_feeds_free(&setup_path, stock.free, frame.z[2])?;
    let spec = PolarSpec { range, ..PolarSpec::new(tolerance) };
    // Converted always: the control's own conversion cannot go through the centre either, and the angle must be reachable.
    let polar = to_polar(&setup_path, &spec)?;
    let diameter = 2.0 * stock.r1;
    let Some(first) = first_target(&setup_path) else {
        return Ok(Driven {
            path: setup_path.clone(),
            shown: setup_path,
            work: DrivenWork { mode: DrivenMode::Face, y_offset: 0.0, diameter },
            warnings,
        });
    };
    let safe_z = frame.origin[2] + frame.z[2] * stock.safe_height;
    match how {
        FaceOutput::Cartesian => {
            // The way round the stock: out to the safe radius in the direction of the first point, above the face.
            let r = det::hypot(first.x, first.y);
            let (ux, uy) = if r > 1.0e-9 { (first.x / r, first.y / r) } else { (1.0, 0.0) };
            let mut moves = vec![Move::Rapid { to: Vec3::new(stock.safe_radius * ux, stock.safe_radius * uy, safe_z) }];
            moves.extend(setup_path.moves.iter().copied());
            Ok(Driven { path: Toolpath { moves }, shown: setup_path, work: DrivenWork { mode: DrivenMode::Face, y_offset: 0.0, diameter }, warnings })
        }
        FaceOutput::Polar => {
            let c0 = polar.first_angle.unwrap_or(0.0);
            let mut moves = vec![Move::Rapid { to: Vec3::new(stock.safe_radius, c0, safe_z) }];
            moves.extend(polar.path.moves.iter().copied());
            Ok(Driven {
                path: Toolpath { moves },
                shown: setup_path,
                work: DrivenWork { mode: DrivenMode::Polar, y_offset: 0.0, diameter },
                warnings,
            })
        }
    }
}

/// A milling path of a side plane at `c` degrees as a driven tool's: X the radius (the plane's Z'), C fixed, Z = -X'.
///
/// # Errors
/// A path off the centre line (Y' not 0: needs the Y axis, said), an arc, compensation, a cut that reaches the axis or the bore, a cut outside the free stretch.
pub fn side_to_driven(path: &Toolpath, c: f64, stock: &Stock, z_face_safe: f64) -> Result<Driven> {
    let frame = side_frame(c);
    let mut warnings = Vec::new();
    let mut moves = Vec::with_capacity(path.moves.len() + 1);
    let mut dropped_speed = false;
    let mut shown = Vec::with_capacity(path.moves.len());
    let map = |to: Vec3| -> Result<Vec3> {
        let to = finite(to)?;
        if to.y.abs() > OFF_LINE {
            return Err(CamError::Unsafe(format!(
                "the path leaves the centre line of the surface by {:.3} mm (Y' {:.3}): a side plane without a Y axis reaches only holes and slots on that line (along Z at C {c:.1}); for others use a machine with a Y axis or the unrolled operations (machining.turn.driven.lateral_mill)",
                to.y.abs(),
                to.y
            )));
        }
        Ok(Vec3::new(to.z, c, -to.x))
    };
    for m in &path.moves {
        match *m {
            Move::Rapid { to } => {
                moves.push(Move::Rapid { to: map(to)? });
                shown.push(Move::Rapid { to: frame.point(to) });
            }
            Move::Feed { to, feed } => {
                let t = map(to)?;
                if t.x < stock.r0 - 1.0e-6 {
                    return Err(CamError::Unsafe(format!(
                        "a cut reaches radius {:.3} mm, inside the stock's bore or past the axis (radius {:.3} mm)",
                        t.x, stock.r0
                    )));
                }
                if t.z < stock.free.0 - 1.0e-6 || t.z > stock.free.1 + 1.0e-6 {
                    return Err(CamError::Unsafe(format!(
                        "a cut reaches Z {:.3}, outside the free stretch {:.3} to {:.3} (the chuck holds the rest)",
                        t.z, stock.free.0, stock.free.1
                    )));
                }
                moves.push(Move::Feed { to: t, feed });
                shown.push(Move::Feed { to: frame.point(to), feed });
            }
            Move::Dwell { .. } => {
                moves.push(*m);
                shown.push(*m);
            }
            Move::Spindle { .. } => dropped_speed = true,
            Move::Arc { .. } => {
                return invalid(
                    "an arc in a side plane cannot be written: the tool would have to move across the surface (use the unrolled operations, machining.turn.driven.lateral_mill, or a machine with a Y axis)",
                );
            }
            Move::Compensate { .. } => {
                return invalid("the control's cutter compensation cannot be used for a driven tool: compensate in SolidCraft");
            }
            Move::ArcXz { .. } | Move::Thread { .. } => return invalid("a turning move has no place in the path of a milling operation"),
        }
    }
    if dropped_speed {
        warnings.push("a speed change inside the path was left out: the driven tool runs at the operation's speed".into());
    }
    // The way round the stock: radially out above the face at the angle, before the first move of the plane.
    let mut out = vec![Move::Rapid { to: Vec3::new(stock.safe_radius, c, z_face_safe) }];
    out.append(&mut moves);
    Ok(Driven {
        path: Toolpath { moves: out },
        shown: Toolpath { moves: shown },
        work: DrivenWork { mode: DrivenMode::Lateral, y_offset: 0.0, diameter: 2.0 * stock.r1 },
        warnings,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn near(a: [f64; 3], b: [f64; 3]) -> bool {
        a.iter().zip(b).all(|(p, q)| (p - q).abs() < 1.0e-9)
    }

    fn stock() -> Stock {
        Stock { r0: 0.0, r1: 20.0, free: (-60.0, 0.0), z_face: 0.0, safe_radius: 25.0, safe_height: 5.0 }
    }

    /// X' = -Z, Z' = radial: the point (x', y', z') = (1, 2, 3) of the plane at C 0 is at X 3 (radius), Y 2 and Z -1.
    #[test]
    fn the_side_plane_at_c0_maps_x_to_minus_z_and_z_to_the_radius() {
        let f = side_frame(0.0);
        assert!(near(f.x, [0.0, 0.0, -1.0]) && near(f.y, [0.0, 1.0, 0.0]) && near(f.z, [1.0, 0.0, 0.0]));
        let p = f.point(v(1.0, 2.0, 3.0));
        assert!((p.x - 3.0).abs() < 1e-12 && (p.y - 2.0).abs() < 1e-12 && (p.z + 1.0).abs() < 1e-12, "{p:?}");
        // At C 90 the radial direction is Y and the surface runs along -X.
        let g = side_frame(90.0);
        assert!(near(g.z, [0.0, 1.0, 0.0]) && near(g.y, [-1.0, 0.0, 0.0]));
        let q = g.point(v(0.0, 0.0, 20.0));
        assert!(q.x.abs() < 1e-12 && (q.y - 20.0).abs() < 1e-12 && q.z.abs() < 1e-12, "{q:?}");
        // Right-handed whatever the angle.
        for c in [0.0, 33.0, 90.0, 215.0] {
            let f = side_frame(c);
            assert!(near(cross(f.x, f.y), f.z), "{c}");
        }
    }

    /// The end face looking to -Z (the chuck at the larger Z... free end at Z0 looking to -Z): Y' flips so the plane stays right-handed.
    #[test]
    fn the_face_plane_is_right_handed_and_indexes_about_the_axis() {
        let f = face_frame(0.0, 1.0, 0.0);
        assert!(near(f.x, [1.0, 0.0, 0.0]) && near(f.y, [0.0, 1.0, 0.0]) && near(f.z, [0.0, 0.0, 1.0]));
        let b = face_frame(-5.0, -1.0, 0.0);
        assert!(near(b.y, [0.0, -1.0, 0.0]) && near(b.z, [0.0, 0.0, -1.0]) && b.mirrored());
        let c = face_frame(0.0, 1.0, 90.0);
        let p = c.point(v(10.0, 0.0, 0.0));
        assert!(p.x.abs() < 1e-12 && (p.y - 10.0).abs() < 1e-12, "{p:?}");
        // A point 2 above the face is 2 further out along Z'.
        assert!((b.point(v(0.0, 0.0, 2.0)).z + 7.0).abs() < 1e-12);
    }

    #[test]
    fn a_face_normal_names_the_place_or_says_why_not() {
        assert_eq!(place_of_normal([0.0, 0.0, 1.0], false).unwrap(), Place::Face { c: 0.0, out: 1.0 });
        assert_eq!(place_of_normal([0.0, 0.0, -1.0], true).unwrap(), Place::Face { c: 0.0, out: -1.0 });
        let held = place_of_normal([0.0, 0.0, -1.0], false).unwrap_err().to_string();
        assert!(held.contains("chuck"), "{held}");
        let Place::Side { c } = place_of_normal([0.0, 1.0, 0.0], false).unwrap() else { panic!("a side plane") };
        assert!((c - 90.0).abs() < 1e-9);
        let Place::Side { c } = place_of_normal([-1.0, 0.0, 0.0], false).unwrap() else { panic!("a side plane") };
        assert!((c.abs() - 180.0).abs() < 1e-9);
        let slanted = place_of_normal([0.0, std::f64::consts::FRAC_1_SQRT_2, std::f64::consts::FRAC_1_SQRT_2], false).unwrap_err().to_string();
        assert!(slanted.contains("B axis"), "{slanted}");
        assert!(place_of_normal([0.0, 0.0, 0.0], false).is_err() && place_of_normal([f64::NAN, 0.0, 1.0], false).is_err());
    }

    /// A hole drilled on the centre line of the surface, in the plane at C 90, 5 mm from the face: the radial moves at C 90 and Z -5,
    /// down from the clearance 3 mm above the surface (radius 23) to 6 mm deep (radius 14).
    #[test]
    fn a_hole_on_the_centre_line_becomes_a_radial_move_at_the_angle() {
        let plan = Toolpath {
            moves: vec![
                Move::Rapid { to: v(5.0, 0.0, 23.0) },
                Move::Feed { to: v(5.0, 0.0, 14.0), feed: 80.0 },
                Move::Rapid { to: v(5.0, 0.0, 23.0) },
            ],
        };
        let d = side_to_driven(&plan, 90.0, &stock(), 5.0).unwrap();
        let got: Vec<(f64, f64, f64)> = d.path.moves.iter().map(|m| m.target().unwrap()).map(|t| (t.x, t.y, t.z)).collect();
        assert_eq!(got, vec![(25.0, 90.0, 5.0), (23.0, 90.0, -5.0), (14.0, 90.0, -5.0), (23.0, 90.0, -5.0)]);
        assert_eq!(d.work.mode, DrivenMode::Lateral);
        assert!(matches!(d.path.moves[2], Move::Feed { feed, .. } if feed == 80.0));
        // Shown in the setup: the hole is on the +Y side at Z -5.
        let end = d.shown.moves[1].target().unwrap();
        assert!(end.x.abs() < 1e-9 && (end.y - 14.0).abs() < 1e-9 && (end.z + 5.0).abs() < 1e-9, "{end:?}");
    }

    #[test]
    fn what_is_off_the_centre_line_or_beyond_the_stock_is_refused_with_the_reason() {
        let off = Toolpath { moves: vec![Move::Rapid { to: v(5.0, 3.0, 23.0) }, Move::Feed { to: v(5.0, 3.0, 14.0), feed: 80.0 }] };
        let e = side_to_driven(&off, 0.0, &stock(), 5.0).unwrap_err().to_string();
        assert!(e.contains("Y axis"), "{e}");
        let past = Toolpath { moves: vec![Move::Rapid { to: v(5.0, 0.0, 23.0) }, Move::Feed { to: v(5.0, 0.0, -2.0), feed: 80.0 }] };
        assert!(side_to_driven(&past, 0.0, &stock(), 5.0).unwrap_err().to_string().contains("axis"));
        let into_chuck = Toolpath { moves: vec![Move::Rapid { to: v(-70.0, 0.0, 23.0) }, Move::Feed { to: v(-70.0, 0.0, 14.0), feed: 80.0 }] };
        assert!(side_to_driven(&into_chuck, 0.0, &stock(), 5.0).unwrap_err().to_string().contains("free stretch"));
        let arc = Toolpath {
            moves: vec![
                Move::Rapid { to: v(5.0, 0.0, 23.0) },
                Move::Arc { to: v(0.0, 0.0, 23.0), center: Vec2::new(2.5, 0.0), ccw: true, feed: 80.0 },
            ],
        };
        assert!(side_to_driven(&arc, 0.0, &stock(), 5.0).is_err());
    }

    /// The end face with the control converting: X and Y stay, mirrored planes flip their arcs; with polar output the same path is
    /// a radius and an angle. The centre of a circle of radius 5 at (10, 0): its start (15, 0) is at r 15, C 0; the half way (10, 5) at r 11.18, C 26.57.
    #[test]
    fn an_end_face_path_is_written_cartesian_or_as_radius_and_angle() {
        let plan = Toolpath {
            moves: vec![
                Move::Rapid { to: v(15.0, 0.0, 3.0) },
                Move::Feed { to: v(15.0, 0.0, -2.0), feed: 60.0 },
                Move::Arc { to: v(5.0, 0.0, -2.0), center: Vec2::new(10.0, 0.0), ccw: true, feed: 120.0 },
            ],
        };
        let frame = face_frame(0.0, 1.0, 0.0);
        let cart = face_to_driven(&plan, &frame, FaceOutput::Cartesian, &stock(), None, 0.01).unwrap();
        assert_eq!(cart.work.mode, DrivenMode::Face);
        assert!(matches!(cart.path.moves[0], Move::Rapid { to } if (to.x - 25.0).abs() < 1e-9 && to.y.abs() < 1e-9 && (to.z - 5.0).abs() < 1e-9));
        assert!(matches!(cart.path.moves[3], Move::Arc { ccw: true, .. }), "an arc stays an arc");
        let pol = face_to_driven(&plan, &frame, FaceOutput::Polar, &stock(), None, 0.01).unwrap();
        assert_eq!(pol.work.mode, DrivenMode::Polar);
        assert!(pol.path.moves.len() > 6, "the arc is cut into chords");
        let last = pol.path.moves.last().unwrap().target().unwrap();
        assert!((last.x - 5.0).abs() < 1e-9 && last.y.abs() < 1e-9, "ends at r 5, C 0: {last:?}");
        // A circle round (10, 0) reaches no further than the angle asin(5/10) = 30 degrees either side.
        let top = pol.path.moves.iter().filter_map(Move::target).map(|t| t.y).fold(f64::MIN, f64::max);
        let bottom = pol.path.moves.iter().filter_map(Move::target).map(|t| t.y).fold(f64::MAX, f64::min);
        assert!(top <= 30.0 + 1e-6 && top > 29.0 && bottom >= -1e-9, "{top} {bottom}");
        // The back end of the stock (the chuck at the larger Z): the plane is mirrored, an arc turns the other way in the setup.
        let back = face_frame(-60.0, -1.0, 0.0);
        let m = face_to_driven(&plan, &back, FaceOutput::Cartesian, &Stock { free: (-60.0, 0.0), ..stock() }, None, 0.01);
        let m = m.unwrap();
        assert!(matches!(m.path.moves[3], Move::Arc { ccw: false, .. }), "mirrored: {:?}", m.path.moves[3]);
    }

    #[test]
    fn a_path_through_the_axis_or_into_the_chuck_is_refused() {
        let frame = face_frame(0.0, 1.0, 0.0);
        let through = Toolpath { moves: vec![Move::Rapid { to: v(-5.0, 0.0, -1.0) }, Move::Feed { to: v(5.0, 0.0, -1.0), feed: 60.0 }] };
        assert!(face_to_driven(&through, &frame, FaceOutput::Cartesian, &stock(), None, 0.01).unwrap_err().to_string().contains("axis"));
        // The face is at Z 0 looking to +Z, the free stretch -60 to 0: a cut to Z -70 goes 10 mm into the chuck, one to Z +70 stays in the air.
        let deep = Toolpath { moves: vec![Move::Rapid { to: v(10.0, 0.0, 3.0) }, Move::Feed { to: v(10.0, 0.0, -70.0), feed: 60.0 }] };
        assert!(face_to_driven(&deep, &frame, FaceOutput::Cartesian, &stock(), None, 0.01).unwrap_err().to_string().contains("held end"));
        let air = Toolpath { moves: vec![Move::Rapid { to: v(10.0, 0.0, 3.0) }, Move::Feed { to: v(10.0, 0.0, 70.0), feed: 60.0 }] };
        assert!(face_to_driven(&air, &frame, FaceOutput::Cartesian, &stock(), None, 0.01).is_ok());
        let comp = Toolpath { moves: vec![Move::Compensate { mode: crate::path::CompMode::Left, d: 1 }] };
        assert!(face_to_driven(&comp, &frame, FaceOutput::Polar, &stock(), None, 0.01).is_err());
        let range = Some((-10.0, 10.0));
        let wide = Toolpath { moves: vec![Move::Rapid { to: v(10.0, 0.0, -1.0) }, Move::Feed { to: v(0.0, 10.0, -1.0), feed: 60.0 }] };
        assert!(face_to_driven(&wide, &frame, FaceOutput::Polar, &stock(), range, 0.01).is_err());
    }
}
