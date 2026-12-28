//! The feed worked out from the thickest chip the tool may cut (`hmax`) and, for the wall of a
//! contour, from the roughness asked of it (Rz).
//!
//! * From the chip: the feed per tooth that makes the thickest chip `hmax` in a cut `ae` wide
//!   ([`crate::feed_for_chip`]): `hmax` itself from half the diameter on, more where the cut is narrower.
//!   Where the width of the cut is not known, `hmax` counts as the feed per tooth (a full slot).
//! * From the roughness: `fz = sqrt(4·D·Rz)` ([`crate::feed_for_roughness`]).
//!
//! The smaller feed per tooth wins. The feed rate is `fz · flutes · rpm`, never more than the machine
//! holds and never more than [`MOST_FASTER`] times the feed the operation was given.

use crate::path::{Move, Toolpath};
use crate::{feed_for_chip, feed_for_roughness};

/// How much faster than the given feed the automatic feed may be (narrow cuts give thin chips).
pub const MOST_FASTER: f64 = 4.0;

/// What the feed is worked out from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChipFeed {
    pub diameter: f64,
    pub flutes: u32,
    /// Spindle speed (rev/min).
    pub rpm: f64,
    /// The thickest chip the tool may cut (mm).
    pub hmax: f64,
    /// How wide the cut is (mm); `None`: not known.
    pub ae: Option<f64>,
    /// The roughness asked of the wall (mm).
    pub rz: Option<f64>,
    /// The feed the operation was given (mm/min): only moves with this feed change.
    pub given: f64,
    /// The fastest cutting feed of the machine (mm/min).
    pub machine_max: Option<f64>,
}

/// What was worked out.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChipFeeds {
    /// The feed per tooth (mm) and the feed rate (mm/min).
    pub fz: f64,
    pub feed: f64,
    /// Whether the roughness set the feed per tooth.
    pub by_roughness: bool,
}

impl ChipFeed {
    /// The feed asked for, `None` when the numbers do not allow one.
    pub fn solve(&self) -> Option<ChipFeeds> {
        let ok = |v: f64| v.is_finite() && v > 0.0;
        if !(ok(self.diameter) && ok(self.rpm) && ok(self.hmax) && ok(self.given) && self.flutes > 0) {
            return None;
        }
        let by_chip = match self.ae {
            Some(ae) if ok(ae) => feed_for_chip(self.hmax, ae.min(self.diameter), self.diameter)?,
            _ => self.hmax,
        };
        let by_rz = self.rz.filter(|r| ok(*r)).and_then(|r| feed_for_roughness(r, self.diameter));
        let fz = by_chip.min(by_rz.unwrap_or(f64::INFINITY));
        let mut feed = fz * f64::from(self.flutes) * self.rpm;
        feed = feed.min(self.given * MOST_FASTER);
        if let Some(max) = self.machine_max.filter(|m| ok(*m)) {
            feed = feed.min(max);
        }
        Some(ChipFeeds { fz: feed / (f64::from(self.flutes) * self.rpm), feed, by_roughness: by_rz.is_some_and(|r| r < by_chip) })
    }

    /// Writes the feed into every level cutting move that has the given feed; returns how many.
    pub fn apply(&self, path: &mut Toolpath) -> usize {
        let Some(solved) = self.solve() else { return 0 };
        let mut at: Option<cad_values::Vec3> = None;
        let mut changed = 0;
        for m in &mut path.moves {
            let target = m.target();
            match m {
                Move::Feed { to, feed } | Move::Arc { to, feed, .. }
                    if (*feed - self.given).abs() < 1e-9 && at.is_some_and(|p| (p.z - to.z).abs() < 1e-9) =>
                {
                    *feed = solved.feed;
                    changed += 1;
                }
                _ => {}
            }
            at = target.or(at);
        }
        changed
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_values::{Vec2, Vec3};

    fn base() -> ChipFeed {
        ChipFeed { diameter: 12.0, flutes: 4, rpm: 3000.0, hmax: 0.04, ae: None, rz: None, given: 1000.0, machine_max: None }
    }

    #[test]
    fn a_wide_cut_takes_hmax_as_the_feed_per_tooth() {
        // ae = 6 = D/2: fz = hmax = 0.04, feed = 0.04 * 4 * 3000 = 480.
        let s = ChipFeed { ae: Some(6.0), ..base() }.solve().unwrap();
        assert!((s.fz - 0.04).abs() < 1e-12 && (s.feed - 480.0).abs() < 1e-9 && !s.by_roughness);
        // Unknown width counts as a full slot.
        assert!((base().solve().unwrap().feed - 480.0).abs() < 1e-9);
    }

    #[test]
    fn a_narrow_cut_may_feed_more_but_not_beyond_the_limits() {
        // ae = 0.6: a = 0.05, fz = 0.04 / (2 sqrt(0.05*0.95)) = 0.09177, feed = 1101.3 (below 4 * 1000).
        let s = ChipFeed { ae: Some(0.6), ..base() }.solve().unwrap();
        assert!((s.fz - 0.04 / (2.0 * (0.05_f64 * 0.95).sqrt())).abs() < 1e-9, "{s:?}");
        assert!((s.feed - 12.0 * 4.0 * 3000.0 * s.fz / 12.0).abs() < 1e-6);
        // Very narrow: held to 4 times the given feed, then to the machine.
        let thin = ChipFeed { ae: Some(0.01), ..base() }.solve().unwrap();
        assert!((thin.feed - 4000.0).abs() < 1e-9);
        let held = ChipFeed { ae: Some(0.01), machine_max: Some(2500.0), ..base() }.solve().unwrap();
        assert!((held.feed - 2500.0).abs() < 1e-9);
    }

    #[test]
    fn the_roughness_limits_the_wall() {
        // Rz = 0.0063 mm on D = 12: fz = sqrt(4*12*0.0063) = 0.5499 would be above hmax: hmax wins. Rz = 0.0001: fz = 0.0693 > 0.04, still hmax.
        // Rz = 0.00002: fz = sqrt(4*12*0.00002) = 0.030984 < 0.04: the roughness wins.
        let s = ChipFeed { rz: Some(0.00002), ..base() }.solve().unwrap();
        assert!((s.fz - (4.0_f64 * 12.0 * 0.00002).sqrt()).abs() < 1e-12 && s.by_roughness);
        assert!(!ChipFeed { rz: Some(0.0063), ..base() }.solve().unwrap().by_roughness);
    }

    #[test]
    fn only_level_cuts_with_the_given_feed_change() {
        let mut path = Toolpath {
            moves: vec![
                Move::Rapid { to: Vec3::new(0.0, 0.0, 5.0) },
                Move::Feed { to: Vec3::new(0.0, 0.0, -1.0), feed: 1000.0 },
                Move::Feed { to: Vec3::new(10.0, 0.0, -1.0), feed: 1000.0 },
                Move::Arc { to: Vec3::new(10.0, 10.0, -1.0), center: Vec2::new(10.0, 5.0), ccw: true, feed: 1000.0 },
                Move::Feed { to: Vec3::new(20.0, 10.0, -1.0), feed: 700.0 },
            ],
        };
        assert_eq!(base().apply(&mut path), 2);
        assert!(matches!(path.moves[1], Move::Feed { feed, .. } if feed == 1000.0));
        assert!(matches!(path.moves[2], Move::Feed { feed, .. } if (feed - 480.0).abs() < 1e-9));
        assert!(matches!(path.moves[4], Move::Feed { feed, .. } if feed == 700.0));
    }

    #[test]
    fn hostile_numbers_change_nothing() {
        let mut path = Toolpath::default();
        for bad in [ChipFeed { rpm: 0.0, ..base() }, ChipFeed { hmax: f64::NAN, ..base() }, ChipFeed { flutes: 0, ..base() }] {
            assert!(bad.solve().is_none() && bad.apply(&mut path) == 0);
        }
    }
}
