//! The side-view outline of a cutting tool, drawn from its numbers: what the tool library shows
//! beside a tool so its type, diameter, flute length, corner radius and tip angle can be seen.
//!
//! The outline is in the tool's own coordinates: millimetres, the axis at `x = 0`, the tip at
//! `y = 0` and the shank upwards. It is for display only; the cutting paths never read it.

/// How the lower end of a tool is shaped.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Profile {
    /// A flat end: flat end mills and face mills.
    Flat,
    /// A flat end with a rounded corner.
    Bull,
    /// A full half round end.
    Ball,
    /// A cone: chamfer mills, drills and spot drills, by their included angle.
    Cone,
    /// A flat end with a short lead taper: taps.
    Tap,
}

impl Profile {
    /// The profile of a tool kind as the library names it (`flat_endmill`, `drill` ...).
    pub fn of_kind(kind: &str) -> Profile {
        match kind {
            "bull_endmill" => Profile::Bull,
            "ball_endmill" | "probe" => Profile::Ball,
            "chamfer_mill" | "drill" | "spot_drill" => Profile::Cone,
            "tap" => Profile::Tap,
            _ => Profile::Flat,
        }
    }
}

/// The numbers a tool is drawn from. Missing or unusable ones (zero, negative, not a number) take
/// a plain default, so a half typed tool still shows something.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Shape {
    pub diameter: f64,
    pub flute_length: f64,
    pub overall_length: Option<f64>,
    pub shank_diameter: Option<f64>,
    pub corner_radius: Option<f64>,
    /// The included angle of a cone, in degrees.
    pub tip_angle: Option<f64>,
    /// The flat at the tip of a chamfer mill.
    pub tip_diameter: Option<f64>,
    pub pitch: Option<f64>,
}

/// The drawn tool.
#[derive(Clone, Debug, PartialEq)]
pub struct Outline {
    /// The closed outline, going round once.
    pub points: Vec<[f64; 2]>,
    /// Where the flutes end, measured from the tip.
    pub flute_top: f64,
    /// Where the lower end (the tip shape) ends and the straight flutes start.
    pub lower: f64,
    /// The overall length drawn.
    pub height: f64,
    /// The widest part.
    pub width: f64,
}

const ARC_STEPS: usize = 10;

fn positive(value: Option<f64>) -> Option<f64> {
    value.filter(|v| v.is_finite() && *v > 0.0)
}

/// The outline of a tool of `profile`, or `None` when it has no usable diameter or flute length.
pub fn outline(profile: Profile, shape: &Shape) -> Option<Outline> {
    let radius = positive(Some(shape.diameter))? / 2.0;
    let wanted_flutes = positive(Some(shape.flute_length))?;
    let shank = positive(shape.shank_diameter).map_or(radius, |d| d / 2.0);
    let mut half: Vec<[f64; 2]> = vec![[0.0, 0.0]];
    // The height the lower end takes before the straight flutes start.
    let lower = match profile {
        Profile::Flat => {
            half.push([radius, 0.0]);
            0.0
        }
        Profile::Bull | Profile::Ball => {
            let wanted = if profile == Profile::Ball { radius } else { positive(shape.corner_radius).unwrap_or(0.0) };
            let corner = wanted.min(radius).min(wanted_flutes);
            if radius - corner > 1e-9 {
                half.push([radius - corner, 0.0]);
            }
            // No corner radius yet: a flat end, without the arc's repeated points.
            let steps = if corner > 1e-9 { ARC_STEPS } else { 0 };
            for step in 1..=steps {
                // A quarter circle by the rational parametrisation: exact ends, no trigonometry.
                let t = step as f64 / steps as f64;
                let (cos, sin) = ((1.0 - t * t) / (1.0 + t * t), 2.0 * t / (1.0 + t * t));
                half.push([radius - corner + corner * sin, corner - corner * cos]);
            }
            corner
        }
        Profile::Cone => {
            let included = positive(shape.tip_angle).unwrap_or(90.0).clamp(10.0, 170.0);
            let flat = positive(shape.tip_diameter).map_or(0.0, |d| (d / 2.0).min(radius * 0.95));
            let height = (radius - flat) / cad_geom::det::tan(included.to_radians() / 2.0);
            half.push([flat, 0.0]);
            half.push([radius, height]);
            height
        }
        Profile::Tap => {
            let lead = positive(shape.pitch).map_or(radius * 0.4, |p| p * 2.0).min(radius).min(wanted_flutes);
            half.push([radius - lead * 0.5, 0.0]);
            half.push([radius, lead]);
            lead
        }
    };
    let flute_top = wanted_flutes.max(lower);
    half.push([radius, flute_top]);
    let height = positive(shape.overall_length).map_or(flute_top * 1.9, |l| l.max(flute_top * 1.05)).max(flute_top + radius * 0.5);
    if (shank - radius).abs() > f64::EPSILON {
        half.push([shank, flute_top]);
    }
    half.push([shank, height]);
    half.push([0.0, height]);
    // A zero length step (a point tip, a full width shank) is no corner.
    half.dedup();
    let mut points: Vec<[f64; 2]> = half.clone();
    // The left side runs back down, without repeating the axis points.
    points.extend(half.iter().rev().skip(1).take(half.len().saturating_sub(2)).map(|[x, y]| [-x, *y]));
    Some(Outline { points, flute_top, lower, height, width: 2.0 * radius.max(shank) })
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_geom::det::DetMath;

    fn shape() -> Shape {
        Shape { diameter: 6.0, flute_length: 20.0, overall_length: Some(60.0), shank_diameter: Some(6.0), ..Shape::default() }
    }

    fn widest(outline: &Outline) -> f64 {
        outline.points.iter().map(|p| p[0].abs()).fold(0.0, f64::max)
    }

    #[test]
    fn flat_end_mill_is_a_plain_rectangle() {
        let outline = outline(Profile::Flat, &shape()).unwrap();
        assert_eq!((outline.height, outline.flute_top, outline.width), (60.0, 20.0, 6.0));
        assert!(outline.points.iter().all(|p| p[0].abs() <= 3.0 && (0.0..=60.0).contains(&p[1])));
        assert!(outline.points.contains(&[3.0, 0.0]) && outline.points.contains(&[-3.0, 0.0]));
    }

    #[test]
    fn ball_end_mill_ends_in_a_half_round() {
        let outline = outline(Profile::Ball, &shape()).unwrap();
        // The lowest points are on the axis: no flat of the cutting diameter remains.
        assert!(outline.points.iter().filter(|p| p[1] < 1e-9).all(|p| p[0].abs() < 1e-9));
        // A point on the arc is on the circle round (0, 3).
        assert!(outline.points.iter().any(|p| (p[1] > 0.5 && p[1] < 2.9) && ((p[0] * p[0] + (p[1] - 3.0).det_powi(2)).sqrt() - 3.0).abs() < 1e-9));
    }

    #[test]
    fn bull_nose_corner_radius_is_limited_by_the_tool() {
        let mut s = shape();
        s.corner_radius = Some(1.0);
        let outline = outline(Profile::Bull, &s).unwrap();
        // The flat end is 2 mm half wide; the full diameter is reached 1 mm up.
        assert!(outline.points.contains(&[2.0, 0.0]));
        assert!(outline.points.iter().any(|p| (p[0] - 3.0).abs() < 1e-9 && (p[1] - 1.0).abs() < 1e-9));
        s.corner_radius = Some(50.0);
        let big = super::outline(Profile::Bull, &s).unwrap();
        assert!(widest(&big) <= 3.0 + 1e-9, "a huge radius cannot widen the tool");
    }

    #[test]
    fn drill_point_follows_the_included_angle() {
        let mut s = shape();
        s.tip_angle = Some(90.0);
        let outline = outline(Profile::Cone, &s).unwrap();
        // A 90 degree point on a 3 mm radius is 3 mm tall and ends at a point.
        assert!(outline.points.iter().any(|p| (p[0] - 3.0).abs() < 1e-9 && (p[1] - 3.0).abs() < 1e-9));
        assert!(outline.points.contains(&[0.0, 0.0]));
        s.tip_angle = Some(118.0);
        let blunt = super::outline(Profile::Cone, &s).unwrap();
        let top = blunt.points.iter().find(|p| (p[0] - 3.0).abs() < 1e-9).map(|p| p[1]).unwrap();
        assert!((top - 3.0 / cad_geom::det::tan(59f64.to_radians())).abs() < 1e-9);
    }

    #[test]
    fn chamfer_mill_keeps_its_tip_flat() {
        let mut s = shape();
        s.tip_angle = Some(90.0);
        s.tip_diameter = Some(2.0);
        let outline = outline(Profile::Cone, &s).unwrap();
        assert!(outline.points.contains(&[1.0, 0.0]) && outline.points.contains(&[-1.0, 0.0]));
        // From a 1 mm to a 3 mm radius at 45 degrees takes 2 mm.
        assert!(outline.points.iter().any(|p| (p[0] - 3.0).abs() < 1e-9 && (p[1] - 2.0).abs() < 1e-9));
    }

    #[test]
    fn narrow_shank_steps_in_above_the_flutes() {
        let mut s = shape();
        s.shank_diameter = Some(4.0);
        let outline = outline(Profile::Tap, &s).unwrap();
        assert!(outline.points.contains(&[2.0, 20.0]) && outline.points.contains(&[2.0, 60.0]));
        assert_eq!(outline.width, 6.0);
    }

    #[test]
    fn outline_is_symmetric_and_closed_once() {
        for profile in [Profile::Flat, Profile::Bull, Profile::Ball, Profile::Cone, Profile::Tap] {
            let outline = outline(profile, &shape()).unwrap();
            for [x, y] in &outline.points {
                if x.abs() > 1e-9 {
                    assert!(outline.points.iter().any(|[a, b]| (a + x).abs() < 1e-9 && (b - y).abs() < 1e-9), "{profile:?}: mirror of {x},{y}");
                }
            }
            let mut seen = outline.points.clone();
            seen.dedup();
            assert_eq!(seen.len(), outline.points.len(), "{profile:?}: no repeated corner");
        }
    }

    #[test]
    fn unusable_numbers_give_no_outline_or_a_plain_default() {
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(outline(Profile::Flat, &Shape { diameter: bad, ..shape() }).is_none());
            assert!(outline(Profile::Flat, &Shape { flute_length: bad, ..shape() }).is_none());
        }
        let s = Shape { diameter: 6.0, flute_length: 20.0, overall_length: Some(f64::NAN), shank_diameter: Some(-3.0), ..Shape::default() };
        let outline = outline(Profile::Flat, &s).unwrap();
        assert!(outline.height > outline.flute_top && outline.width == 6.0);
        // A flute length longer than the overall length still draws a tool longer than its flutes.
        let long = Shape { overall_length: Some(10.0), ..shape() };
        assert!(super::outline(Profile::Flat, &long).unwrap().height > 20.0);
    }

    #[test]
    fn kinds_map_to_profiles() {
        assert_eq!(Profile::of_kind("spot_drill"), Profile::Cone);
        assert_eq!(Profile::of_kind("face_mill"), Profile::Flat);
        assert_eq!(Profile::of_kind("tap"), Profile::Tap);
        assert_eq!(Profile::of_kind("anything else"), Profile::Flat);
    }
}
