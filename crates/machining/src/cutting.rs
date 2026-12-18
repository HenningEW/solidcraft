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

/// The thickest chip (mm) of a flat end mill that cuts `ae` (mm) wide with the feed per tooth `fz`, on a tool of
/// `diameter`. From half the diameter on the chip is `fz` thick; a narrower cut makes it thinner,
/// `hmax = 2·fz·sqrt(a·(1-a))` with `a = ae/diameter`.
pub fn chip_thickness(fz: f64, ae: f64, diameter: f64) -> Option<f64> {
    let a = (ae / diameter).clamp(0.0, 1.0);
    positive(Some(fz)).filter(|_| diameter > 0.0 && a > 0.0).map(|fz| if a >= 0.5 { fz } else { 2.0 * fz * (a * (1.0 - a)).sqrt() })
}

/// The feed per tooth (mm) that makes the thickest chip `hmax` in a cut `ae` wide: the inverse of
/// [`chip_thickness`]. A cut narrower than half the diameter takes a larger feed than `hmax`.
pub fn feed_for_chip(hmax: f64, ae: f64, diameter: f64) -> Option<f64> {
    let a = (ae / diameter).clamp(0.0, 1.0);
    positive(Some(hmax)).filter(|_| diameter > 0.0 && a > 0.0).map(|h| if a >= 0.5 { h } else { h / (2.0 * (a * (1.0 - a)).sqrt()) })
}

/// The feed per tooth (mm) at which the feed marks of a side cut stay `rz` (mm) deep on a wall: the
/// scallop of a tooth path, `rz = fz² / (4·diameter)`. A theory value, runout and deflection not in it.
pub fn feed_for_roughness(rz: f64, diameter: f64) -> Option<f64> {
    positive(Some(rz)).filter(|_| diameter > 0.0).map(|rz| (4.0 * diameter * rz).sqrt())
}

/// The depth of the feed marks (mm) a side cut with the feed per tooth `fz` leaves: the inverse of
/// [`feed_for_roughness`].
pub fn roughness_of_feed(fz: f64, diameter: f64) -> Option<f64> {
    positive(Some(fz)).filter(|_| diameter > 0.0).map(|fz| fz * fz / (4.0 * diameter))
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

#[cfg(test)]
mod chip_tests {
    use super::*;

    #[test]
    fn a_narrow_cut_makes_a_thin_chip_and_wide_ones_are_fz() {
        assert_eq!(chip_thickness(0.05, 6.0, 12.0), Some(0.05));
        assert_eq!(chip_thickness(0.05, 12.0, 12.0), Some(0.05));
        let thin = chip_thickness(0.05, 0.6, 12.0).unwrap();
        assert!((thin - 2.0 * 0.05 * (0.05f64 * 0.95).sqrt()).abs() < 1e-12 && thin < 0.025, "{thin}");
        assert_eq!(chip_thickness(0.05, 0.0, 12.0), None);
    }

    #[test]
    fn the_feed_for_a_chip_inverts_the_chip() {
        for ae in [0.2, 0.6, 2.0, 5.9, 6.0, 9.0] {
            let fz = feed_for_chip(0.04, ae, 12.0).unwrap();
            assert!((chip_thickness(fz, ae, 12.0).unwrap() - 0.04).abs() < 1e-12, "{ae}");
        }
    }

    #[test]
    fn roughness_and_feed_go_both_ways() {
        let fz = feed_for_roughness(0.0063, 12.0).unwrap();
        assert!((fz - 0.5498).abs() < 1e-3, "{fz}");
        assert!((roughness_of_feed(fz, 12.0).unwrap() - 0.0063).abs() < 1e-12);
        assert_eq!(feed_for_roughness(0.0, 12.0), None);
    }
}
