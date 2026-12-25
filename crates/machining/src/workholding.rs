//! How a workpiece is held, the same for every technology: a chuck, a collet, a center or a vise
//! take hold of one end of the stock over some length. What they hold is locked: no cut may go
//! there, and the holder's body is a collision zone.
//!
//! The stock end is named along the work Z axis, so the same description serves a lathe (a chuck
//! on the far end) and a mill (a vise on the underside).

use serde::{Deserialize, Serialize};

use crate::turn_profile::Rect;
use crate::{Result, invalid};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HoldKind {
    /// Jaw chuck.
    #[default]
    Chuck,
    Collet,
    /// A center (tailstock or live center) holding the stock end.
    Center,
    Vise,
    Other,
}

/// Which end of the stock along work Z the holder is at.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HoldEnd {
    /// The end with the least Z: the far end of a part turned towards the chuck.
    #[default]
    Min,
    Max,
}

/// What a locked zone is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ZoneRole {
    /// The stock inside the holder: nothing is cut there.
    Grip,
    /// The jaws or the holder's nose around the gripped stock.
    Jaws,
    /// The holder's body behind the stock end.
    Body,
}

/// A locked zone in the `(r, z)` half section.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Zone {
    pub role: ZoneRole,
    pub rect: Rect,
}

/// The most any length of a holder may be (mm).
const MOST: f64 = 1.0e5;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Workholding {
    #[serde(default)]
    pub kind: HoldKind,
    #[serde(default)]
    pub end: HoldEnd,
    /// How far the holder takes hold of the stock from its end (mm).
    pub length: f64,
    /// The holder's outer diameter, which the jaws and the body fill (mm).
    pub diameter: f64,
    /// How far the holder's body reaches back behind the stock end (mm, default none).
    #[serde(default)]
    pub body_length: f64,
}

impl Workholding {
    pub fn validate(&self) -> Result<()> {
        let ok = |v: f64| v.is_finite() && (0.0..=MOST).contains(&v);
        if !(ok(self.length) && self.length > 0.0) {
            return invalid("the clamped length must be above 0 and within 100000 mm");
        }
        if !(ok(self.diameter) && self.diameter > 0.0) {
            return invalid("the holder's diameter must be above 0 and within 100000 mm");
        }
        if !ok(self.body_length) {
            return invalid("the holder's body length must be 0 to 100000 mm");
        }
        Ok(())
    }

    /// The zone the holder locks on `stock`, whose half section is `rect`: the gripped stock,
    /// the jaws around it, and the body behind its end.
    pub fn zones(&self, stock: &Rect) -> Vec<Zone> {
        let grip = self.length.min(stock.z1 - stock.z0);
        let (g0, g1, b0, b1) = match self.end {
            HoldEnd::Min => (stock.z0, stock.z0 + grip, stock.z0 - self.body_length, stock.z0),
            HoldEnd::Max => (stock.z1 - grip, stock.z1, stock.z1, stock.z1 + self.body_length),
        };
        let reach = 0.5 * self.diameter;
        let mut zones = vec![Zone { role: ZoneRole::Grip, rect: Rect { z0: g0, z1: g1, ..*stock } }];
        if reach > stock.r1 {
            zones.push(Zone { role: ZoneRole::Jaws, rect: Rect { r0: stock.r1, r1: reach, z0: g0, z1: g1 } });
        }
        if self.body_length > 0.0 {
            zones.push(Zone { role: ZoneRole::Body, rect: Rect { r0: 0.0, r1: reach.max(stock.r1), z0: b0, z1: b1 } });
        }
        zones
    }

    /// The stretch of the stock along Z that is free to cut: what the holder does not hold.
    pub fn free(&self, stock: &Rect) -> Option<(f64, f64)> {
        let grip = self.length.min(stock.z1 - stock.z0);
        let range = match self.end {
            HoldEnd::Min => (stock.z0 + grip, stock.z1),
            HoldEnd::Max => (stock.z0, stock.z1 - grip),
        };
        (range.1 - range.0 > 1e-9).then_some(range)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hold() -> Workholding {
        Workholding { kind: HoldKind::Chuck, end: HoldEnd::Min, length: 20.0, diameter: 100.0, body_length: 30.0 }
    }

    #[test]
    fn a_chuck_on_the_far_end_locks_grip_jaws_and_body() {
        // Stock Ø50, from z -80 to 0: gripped over z -80..-60.
        let stock = Rect { r0: 0.0, r1: 25.0, z0: -80.0, z1: 0.0 };
        let z = hold().zones(&stock);
        assert_eq!(z.len(), 3);
        assert_eq!(z[0], Zone { role: ZoneRole::Grip, rect: Rect { r0: 0.0, r1: 25.0, z0: -80.0, z1: -60.0 } });
        assert_eq!(z[1], Zone { role: ZoneRole::Jaws, rect: Rect { r0: 25.0, r1: 50.0, z0: -80.0, z1: -60.0 } });
        assert_eq!(z[2], Zone { role: ZoneRole::Body, rect: Rect { r0: 0.0, r1: 50.0, z0: -110.0, z1: -80.0 } });
        assert_eq!(hold().free(&stock), Some((-60.0, 0.0)));
    }

    #[test]
    fn the_other_end_and_a_grip_longer_than_the_stock() {
        let stock = Rect { r0: 5.0, r1: 25.0, z0: 0.0, z1: 15.0 };
        let h = Workholding { end: HoldEnd::Max, body_length: 0.0, ..hold() };
        let z = h.zones(&stock);
        // The grip is the whole stock, nothing is free, and a tube keeps its bore.
        assert_eq!(z.len(), 2);
        assert_eq!(z[0].rect, Rect { r0: 5.0, r1: 25.0, z0: 0.0, z1: 15.0 });
        assert_eq!(h.free(&stock), None);
        let short = Workholding { length: 5.0, ..h };
        assert_eq!(short.free(&stock), Some((0.0, 10.0)));
    }

    #[test]
    fn hostile_numbers_are_refused() {
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY, 1e9] {
            assert!(Workholding { length: bad, ..hold() }.validate().is_err());
            assert!(Workholding { diameter: bad, ..hold() }.validate().is_err());
        }
        assert!(Workholding { body_length: -1.0, ..hold() }.validate().is_err());
        assert!(hold().validate().is_ok());
    }
}
