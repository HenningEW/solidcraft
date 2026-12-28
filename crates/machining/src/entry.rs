//! The way down into full material: a winding descent that is wider at the top than at the bottom (so
//! chips get out and the cutter's side does not rub), a ramp to and fro, a bore that is already there, or
//! straight down in pecks. Going down the cutter works with its end only, so it runs at its own
//! feed and its own spindle speed.

use std::f64::consts::PI;

use cad_values::{Vec2, Vec3};
use serde::{Deserialize, Serialize};

use crate::path::{MAX_MOVES, Move};
use crate::{CamError, Result, invalid};
use cad_geom::det::DetMath;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EntryKind {
    /// The gentlest that fits: a bore already there, then winding down, then a ramp.
    #[default]
    Auto,
    Helix,
    Ramp,
    /// Into a bore that is already there.
    Hole,
    Plunge,
}

/// How the cutter goes down.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Entry {
    pub kind: EntryKind,
    /// How steep the way down is (radians).
    pub angle: f64,
    /// How much wider the winding way down is towards the top: the angle of its wall (radians).
    pub taper: f64,
    /// The feed of the cutter's centre on the way down (mm/min); `None`: the plunge feed.
    pub feed: Option<f64>,
    /// The spindle speeds on the way down and after it; `None`: the operation's speed throughout.
    pub speeds: Option<(f64, f64)>,
}

impl Default for Entry {
    fn default() -> Entry {
        Entry { kind: EntryKind::Auto, angle: 3.0_f64.to_radians(), taper: 3.0_f64.to_radians(), feed: None, speeds: None }
    }
}

impl Entry {
    pub fn validate(&self) -> Result<()> {
        if !(self.angle >= 0.001) || !(self.angle <= 1.2) {
            return invalid("the entry angle is between 0.1 and 68 degrees");
        }
        if !(0.0..=0.8).contains(&self.taper) {
            return invalid("the taper of the entry is between 0 and 45 degrees");
        }
        let speeds = self.speeds.map_or([1.0; 2], |(a, b)| [a, b]);
        if self.feed.is_some_and(|f| !(f > 0.0) || !(f <= 1.0e6)) || speeds.iter().any(|n| !(*n > 0.0) || !(*n <= 1.0e6)) {
            return invalid("the entry's feed and speeds must be above 0");
        }
        Ok(())
    }

    /// The spindle change before the way down, or the one after it.
    pub(crate) fn speed(&self, down: bool, moves: &mut Vec<Move>) {
        if let Some((slow, work)) = self.speeds
            && (slow - work).abs() > 0.5
        {
            moves.push(Move::Spindle { rpm: if down { slow } else { work } });
        }
    }
}

/// The way down at `c` from height `from` to `z`, with the cutter of radius `r`.
pub(crate) struct Descent {
    pub c: Vec2,
    pub r: f64,
    pub from: f64,
    pub z: f64,
    /// The widest circle the cutter's centre may run on here.
    pub room: f64,
    pub feed: f64,
}

/// The circle the cutter's centre ends on at the bottom of a winding descent: a bore 1.8 times the
/// cutter's diameter.
pub(crate) fn helix_radius(r: f64, room: f64) -> f64 {
    room.min(0.8 * r)
}

impl Descent {
    /// Where the winding way down starts: on the circle at the top, towards +X.
    pub fn start(&self, entry: &Entry) -> Vec2 {
        self.c + Vec2::new(self.radius_at(entry, self.from), 0.0)
    }

    fn radius_at(&self, entry: &Entry, z: f64) -> f64 {
        (helix_radius(self.r, self.room) + (z - self.z).max(0.0) * entry.taper.det_tan()).min(self.room)
    }

    /// Winds down counter-clockwise from [`Descent::start`] at height `from`. Returns where the
    /// cutter's centre is at the end, on the bottom circle about `c`.
    pub fn wind(&self, entry: &Entry, moves: &mut Vec<Move>) -> Result<Vec2> {
        // Half turns, each as deep as the angle allows on its circle.
        let mut steps: Vec<f64> = Vec::new();
        let (mut z, mut sum) = (self.from, 0.0);
        while z > self.z + 1e-9 {
            let step = PI * self.radius_at(entry, z) * entry.angle.det_tan();
            if !(step > 1e-6) || steps.len() >= MAX_MOVES / 4 {
                return Err(CamError::TooLarge("the way down into the material has too many turns".into()));
            }
            z -= step;
            sum += step;
            steps.push(step);
        }
        let scale = if sum > 0.0 { (self.from - self.z) / sum } else { 1.0 };
        let (mut side, mut z, mut now) = (1.0, self.from, self.radius_at(entry, self.from));
        let last = steps.len();
        for (k, step) in steps.into_iter().enumerate() {
            z = if k + 1 == last { self.z } else { z - step * scale };
            let next = self.radius_at(entry, z);
            // Half a turn that ends on the next, smaller circle: about a point a little off the middle.
            let to = self.c - Vec2::new(next * side, 0.0);
            let center = self.c + Vec2::new((now - next) * 0.5 * side, 0.0);
            moves.push(Move::Arc { to: to.extend(z), center, ccw: true, feed: self.feed });
            (side, now) = (-side, next);
        }
        Ok(self.c + Vec2::new(now * side, 0.0))
    }

    /// To and fro along `u` about `c`, `half` to each side, from height `from`; ends at `c + u * half` or
    /// the other end. The cutter starts at `c + u * half`.
    pub fn ramp(&self, entry: &Entry, u: Vec2, half: f64, moves: &mut Vec<Move>) -> Result<Vec2> {
        let n = ((self.from - self.z) / (2.0 * half * entry.angle.det_tan())).ceil().max(1.0);
        if !(n < (MAX_MOVES / 4) as f64) {
            return Err(CamError::TooLarge("the ramp into the material has too many legs".into()));
        }
        let mut side = 1.0;
        for k in 1..=n as usize {
            side = -side;
            let z = if k == n as usize { self.z } else { self.from + (self.z - self.from) * k as f64 / n };
            moves.push(Move::Feed { to: (self.c + u * (half * side)).extend(z), feed: self.feed });
        }
        // Level once more: the last leg leaves a slope.
        moves.push(Move::Feed { to: (self.c - u * (half * side)).extend(self.z), feed: self.feed });
        Ok(self.c - u * (half * side))
    }

    /// Straight down at `c`, lifting every half diameter so the chips get out.
    pub fn plunge(&self, moves: &mut Vec<Move>) {
        let n = ((self.from - self.z) / self.r).ceil().clamp(1.0, 10_000.0) as usize;
        for k in 1..=n {
            let z = self.from + (self.z - self.from) * k as f64 / n as f64;
            moves.push(Move::Feed { to: self.c.extend(z), feed: self.feed });
            if k < n {
                moves.push(Move::Rapid { to: self.c.extend(self.from) });
                moves.push(Move::Rapid { to: Vec3::new(self.c.x, self.c.y, z + 0.5_f64.min(0.5 * (self.from - z))) });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_geom::prelude::*;

    #[test]
    fn the_helix_is_wider_at_the_top_and_never_steeper_than_asked() {
        let entry = Entry::default();
        let way = Descent { c: Vec2::new(10.0, 5.0), r: 5.0, from: 0.2, z: -20.0, room: 30.0, feed: 100.0 };
        let mut moves = vec![Move::Feed { to: way.start(&entry).extend(way.from), feed: 100.0 }];
        let end = way.wind(&entry, &mut moves).unwrap();
        assert!((end.dist(way.c) - 4.0).abs() < 1e-9, "{end:?}");
        assert!((way.start(&entry).dist(way.c) - (4.0 + 20.2 * 3.0_f64.to_radians().det_tan())).abs() < 1e-9);
        let mut pos: Option<Vec3> = None;
        for m in &moves {
            let to = m.target().unwrap();
            if let (Some(from), Move::Arc { center, ccw, .. }) = (pos, m) {
                let (a, b) = (Vec2::new(from.x, from.y), Vec2::new(to.x, to.y));
                assert!((a.dist(*center) - b.dist(*center)).abs() < 1e-9, "a round arc");
                let length = a.dist(*center) * crate::path::arc_sweep(from, to, *center, *ccw).abs();
                let steep = ((from.z - to.z) / length).det_atan();
                assert!(steep > 0.0 && steep <= entry.angle * 1.02, "{}", steep.to_degrees());
            }
            pos = Some(to);
        }
        assert!((pos.unwrap().z + 20.0).abs() < 1e-12);
        // Little room: the taper stops at the wall.
        let tight = Descent { room: 4.5, ..way };
        assert!((tight.start(&entry).dist(tight.c) - 4.5).abs() < 1e-9);
    }
}
