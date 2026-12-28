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
/// Most jaws a chuck is given.
pub const MOST_JAWS: u8 = 12;

fn no_jaws(v: &u8) -> bool {
    *v == 0
}

fn is_zero(v: &f64) -> bool {
    *v == 0.0
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Workholding {
    #[serde(default)]
    pub kind: HoldKind,
    #[serde(default)]
    pub end: HoldEnd,
    /// How far the holder takes hold of the stock from its end (mm).
    pub length: f64,
    /// The holder's outer diameter, which the jaws and the body fill (mm). For a vise, which is
    /// rectangular, the width across the jaws.
    pub diameter: f64,
    /// A rectangular holder's depth, the other side of its footprint (mm); 0 for a round one, whose
    /// `diameter` is all. In the half section of a turned part the holder reaches half the larger side.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub depth: f64,
    /// How many jaws a chuck has (0: not stated). One lies on C0, which points along work X+, and the others
    /// follow at equal angles, so the tool can work between them.
    #[serde(default, skip_serializing_if = "no_jaws")]
    pub jaws: u8,
    /// One jaw as a box: its width across (tangential, mm) and its height (radial, mm, from the stock's surface
    /// outward). 0 for either: not stated, the jaw is drawn as a third of the pitch wide and out to the chuck's radius.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub jaw_width: f64,
    #[serde(default, skip_serializing_if = "is_zero")]
    pub jaw_height: f64,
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
        if self.jaws > MOST_JAWS {
            return invalid("a chuck has at most 12 jaws");
        }
        if !(ok(self.jaw_width) && ok(self.jaw_height)) {
            return invalid("a jaw's width and height must be 0 to 100000 mm");
        }
        if !ok(self.depth) {
            return invalid("the holder's depth must be 0 to 100000 mm");
        }
        if !ok(self.body_length) {
            return invalid("the holder's body length must be 0 to 100000 mm");
        }
        Ok(())
    }

    /// The angles (radians, counter-clockwise from work X+) of the jaws' centres: the first on C0, the rest at equal
    /// angles. Empty when the number of jaws is not stated.
    pub fn jaw_angles(&self) -> Vec<f64> {
        (0..self.jaws).map(|k| std::f64::consts::TAU * f64::from(k) / f64::from(self.jaws)).collect()
    }

    /// The zone the holder locks on `stock`, whose half section is `rect`: the gripped stock,
    /// the jaws around it, and the body behind its end.
    pub fn zones(&self, stock: &Rect) -> Vec<Zone> {
        let grip = self.length.min(stock.z1 - stock.z0);
        let (g0, g1, b0, b1) = match self.end {
            HoldEnd::Min => (stock.z0, stock.z0 + grip, stock.z0 - self.body_length, stock.z0),
            HoldEnd::Max => (stock.z1 - grip, stock.z1, stock.z1, stock.z1 + self.body_length),
        };
        let reach = 0.5 * self.diameter.max(self.depth);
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

/// A holder kept in the library: a name for the holder and the description a setup copies.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HolderEntry {
    /// The key: letters, digits, `-`, `_`, `.`.
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub notes: String,
    pub hold: Workholding,
}

/// The holder library: the chucks, collets and vises a user clamps with, in one file beside the other libraries.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct HolderLibrary {
    #[serde(default)]
    pub holders: Vec<HolderEntry>,
}

/// Most holders one library holds.
const MOST_HOLDERS: usize = 256;

impl HolderLibrary {
    pub fn validate(&self) -> Result<()> {
        if self.holders.len() > MOST_HOLDERS {
            return invalid("the holder library holds at most 256 holders");
        }
        for (i, h) in self.holders.iter().enumerate() {
            h.check()?;
            if self.holders[..i].iter().any(|o| o.id == h.id) {
                return invalid(format!("two holders have the id `{}`", h.id));
            }
        }
        Ok(())
    }

    /// Add the holder, or replace the one with its id.
    pub fn upsert(&mut self, entry: HolderEntry) -> Result<()> {
        entry.check()?;
        match self.holders.iter_mut().find(|h| h.id == entry.id) {
            Some(old) => *old = entry,
            None => {
                if self.holders.len() >= MOST_HOLDERS {
                    return invalid("the holder library holds at most 256 holders");
                }
                self.holders.push(entry);
            }
        }
        Ok(())
    }

    /// Take the holder with `id` out; whether there was one.
    pub fn remove(&mut self, id: &str) -> bool {
        let before = self.holders.len();
        self.holders.retain(|h| h.id != id);
        self.holders.len() != before
    }
}

impl HolderEntry {
    fn check(&self) -> Result<()> {
        let key = !self.id.is_empty() && self.id.len() <= 64 && self.id.chars().all(|c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.'));
        if !key {
            return invalid(format!("`{}` is not a holder id: use letters, digits, `.`, `-` and `_` (at most 64)", self.id));
        }
        if self.name.trim().is_empty() || self.name.len() > 200 {
            return invalid("a holder needs a name of at most 200 characters");
        }
        if self.notes.len() > 4000 {
            return invalid("the holder's notes are at most 4000 characters");
        }
        self.hold.validate()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hold() -> Workholding {
        Workholding {
            kind: HoldKind::Chuck,
            end: HoldEnd::Min,
            length: 20.0,
            diameter: 100.0,
            depth: 0.0,
            jaws: 0,
            jaw_width: 0.0,
            jaw_height: 0.0,
            body_length: 30.0,
        }
    }

    #[test]
    fn the_library_adds_replaces_removes_and_refuses_a_bad_holder() {
        let entry = |id: &str| HolderEntry { id: id.into(), name: "Chuck".into(), notes: String::new(), hold: hold() };
        let mut lib = HolderLibrary::default();
        lib.upsert(entry("k1")).expect("adds");
        lib.upsert(HolderEntry { name: "Renamed".into(), ..entry("k1") }).expect("replaces");
        assert_eq!(lib.holders.len(), 1);
        assert_eq!(lib.holders[0].name, "Renamed");
        assert!(lib.upsert(entry("../x")).is_err());
        assert!(lib.upsert(HolderEntry { name: " ".into(), ..entry("k2") }).is_err());
        assert!(lib.upsert(HolderEntry { hold: Workholding { length: -1.0, ..hold() }, ..entry("k3") }).is_err());
        assert!(lib.validate().is_ok());
        assert!(lib.remove("k1") && !lib.remove("k1"));
    }

    #[test]
    fn jaws_sit_at_equal_angles_with_the_first_on_c0() {
        let three = Workholding { jaws: 3, ..hold() };
        let a = three.jaw_angles();
        assert_eq!(a.len(), 3);
        assert_eq!(a[0], 0.0);
        assert!((a[1] - std::f64::consts::TAU / 3.0).abs() < 1e-12);
        assert!(hold().jaw_angles().is_empty());
        assert!(Workholding { jaws: 13, ..hold() }.validate().is_err());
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
