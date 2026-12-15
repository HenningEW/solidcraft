//! Cutting data: how the spindle speed, the cutting speed at the edge, the feed per tooth and the
//! feed rate follow from each other and from the tool's diameter and flutes.
//!
//! * `n = vc * 1000 / (pi * D)` and `vc = pi * D * n / 1000` (vc in m/min, D in mm, n in rev/min)
//! * `vf = fz * z * n` and `fz = vf / (z * n)` (fz in mm per tooth, z flutes, vf in mm/min)

use std::f64::consts::PI;

/// The four numbers of a tool's cutting data; each may be unknown.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Cutting {
    /// Cutting speed at the edge (m/min).
    pub vc: Option<f64>,
    /// Feed per tooth (mm).
    pub fz: Option<f64>,
    /// Spindle speed (rev/min).
    pub n: Option<f64>,
    /// Feed rate (mm/min).
    pub vf: Option<f64>,
}

fn positive(v: Option<f64>) -> Option<f64> {
    v.filter(|v| v.is_finite() && *v > 0.0)
}

/// Spindle speed (rev/min) for a cutting speed (m/min) on a tool of `diameter` (mm).
pub fn spindle_speed(vc: f64, diameter: f64) -> Option<f64> {
    positive(Some(vc * 1000.0 / (PI * diameter)))
}

/// Cutting speed (m/min) of a tool of `diameter` (mm) turning at `n` rev/min.
pub fn cutting_speed(n: f64, diameter: f64) -> Option<f64> {
    positive(Some(PI * diameter * n / 1000.0))
}

/// Feed rate (mm/min) from the feed per tooth (mm), the flutes and the spindle speed.
pub fn feed_rate(fz: f64, flutes: u32, n: f64) -> Option<f64> {
    positive(Some(fz * f64::from(flutes) * n))
}

/// Feed per tooth (mm) from the feed rate (mm/min), the flutes and the spindle speed.
pub fn feed_per_tooth(vf: f64, flutes: u32, n: f64) -> Option<f64> {
    positive(Some(vf / (f64::from(flutes) * n)))
}

/// Fill what is unknown in `known` from what is known, for a tool of `diameter` (mm) with
/// `flutes` edges. A value that is given is never changed, even when the others would
/// give another one. Nothing is made up: a value that cannot be worked out stays `None`.
pub fn solve(diameter: f64, flutes: u32, known: Cutting) -> Cutting {
    let mut c = Cutting { vc: positive(known.vc), fz: positive(known.fz), n: positive(known.n), vf: positive(known.vf) };
    if flutes == 0 || !(diameter > 0.0) || !diameter.is_finite() {
        return c;
    }
    // Speed first: the feed rate needs the spindle speed.
    if c.n.is_none() {
        c.n = c.vc.and_then(|vc| spindle_speed(vc, diameter));
    }
    if c.vc.is_none() {
        c.vc = c.n.and_then(|n| cutting_speed(n, diameter));
    }
    if c.vf.is_none() {
        c.vf = c.fz.zip(c.n).and_then(|(fz, n)| feed_rate(fz, flutes, n));
    }
    if c.fz.is_none() {
        c.fz = c.vf.zip(c.n).and_then(|(vf, n)| feed_per_tooth(vf, flutes, n));
    }
    c
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: Option<f64>, b: f64) -> bool {
        a.is_some_and(|a| (a - b).abs() < 1.0e-6 * b.abs().max(1.0))
    }

    #[test]
    fn the_formulas_agree_with_each_other() {
        // 6 mm cutter at 150 m/min: about 7957.75 rev/min.
        let n = spindle_speed(150.0, 6.0);
        assert!(near(n, 150_000.0 / (PI * 6.0)));
        assert!(near(cutting_speed(n.unwrap_or_default(), 6.0), 150.0));
        // 0.05 mm per tooth, 2 flutes, 8000 rev/min: 800 mm/min.
        assert!(near(feed_rate(0.05, 2, 8000.0), 800.0));
        assert!(near(feed_per_tooth(800.0, 2, 8000.0), 0.05));
    }

    #[test]
    fn empty_values_fill_from_the_given_ones() {
        let c = solve(6.0, 2, Cutting { vc: Some(150.0), fz: Some(0.05), ..Cutting::default() });
        assert!(near(c.n, 150_000.0 / (PI * 6.0)));
        assert!(near(c.vf, 0.05 * 2.0 * c.n.unwrap_or_default()));
        let c = solve(6.0, 2, Cutting { n: Some(8000.0), ..Cutting::default() });
        assert!(near(c.vc, PI * 6.0 * 8.0));
        assert_eq!((c.fz, c.vf), (None, None));
        let c = solve(6.0, 2, Cutting { n: Some(8000.0), vf: Some(800.0), ..Cutting::default() });
        assert!(near(c.fz, 0.05));
    }

    #[test]
    fn a_given_value_is_never_changed() {
        let c = solve(6.0, 2, Cutting { vc: Some(150.0), n: Some(5000.0), vf: Some(300.0), ..Cutting::default() });
        assert_eq!((c.vc, c.n, c.vf), (Some(150.0), Some(5000.0), Some(300.0)));
        assert!(near(c.fz, 0.03));
    }

    #[test]
    fn hostile_numbers_give_nothing() {
        assert_eq!(solve(0.0, 2, Cutting { vc: Some(100.0), ..Cutting::default() }).n, None);
        assert_eq!(solve(6.0, 0, Cutting { n: Some(100.0), fz: Some(0.1), ..Cutting::default() }).vf, None);
        let c = solve(6.0, 2, Cutting { vc: Some(f64::NAN), fz: Some(-1.0), ..Cutting::default() });
        assert_eq!(c, Cutting::default());
    }
}
