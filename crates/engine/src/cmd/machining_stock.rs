//! The raw material of a setup as the milling planners see it: its box, and where the stock is round
//! (a cylinder, a tube, a cylinder made around the part) its true shape, so nothing is cut in the
//! corners beside a round bar or in a tube's bore. Where the shape cannot be read with certainty it is not
//! guessed: the box is used and a note says so.

use cad_geom::vec_geom::Vec2Geom;
use cad_values::{Loop2, Region2, Vec2, Vec3};
use solidcraft_doc::machining::{CamSetup, CamStock};
use solidcraft_machining::{Field, Move, Toolpath};

use super::machining::{WorkFrame, part_box, stock_local};
use crate::Session;

/// How far (mm) a box may differ from the round stock it is said to hold.
const FIT: f64 = 1.0e-3;

/// Round stock about a point of the work plane, along the tool axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Round {
    pub centre: Vec2,
    pub outer: f64,
    /// A tube's bore; 0 for a bar.
    pub inner: f64,
}

impl Round {
    pub(super) fn holds(&self, p: Vec2) -> bool {
        let d = p.dist(self.centre);
        d <= self.outer && d >= self.inner
    }
}

/// What a roughing planner may take as material to start from.
#[derive(Clone, Debug)]
pub(super) struct RawMaterial {
    pub lo: [f64; 3],
    pub hi: [f64; 3],
    pub round: Option<Round>,
    /// The box is the setup's own stock (not made up from the part): beside it there is only air.
    pub exact: bool,
    /// What the user should know about how the material was found.
    pub notes: Vec<String>,
}

impl RawMaterial {
    /// The stock seen from above: a rectangle, or the circle of a round stock (a tube's bore is left to the field).
    pub(super) fn outline(&self) -> Region2 {
        outline_of(self.lo, self.hi, self.round)
    }

    /// Takes the material out of `field` where the stock is not: round stock's corners and a tube's bore.
    pub(super) fn trim(&self, field: &mut Field) {
        if let Some(round) = self.round {
            field.keep_where(|p| round.holds(p));
        }
    }
}

impl RawMaterial {
    /// Whether a cutter of radius `r` with its centre at `p` stands wholly in the air: beside the stock or in a tube's
    /// bore. A margin of 0.2 mm keeps it clear of rounding. Only the setup's own stock counts.
    pub(super) fn air_around(&self, p: Vec2, r: f64) -> bool {
        if !self.exact {
            return false;
        }
        let m = r + 0.2;
        if let Some(round) = self.round {
            let d = p.dist(round.centre);
            return d > round.outer + m || d + m < round.inner;
        }
        let (dx, dy) = ((self.lo[0] - p.x).max(p.x - self.hi[0]).max(0.0), (self.lo[1] - p.y).max(p.y - self.hi[1]).max(0.0));
        (dx * dx + dy * dy).sqrt() > m
    }
}

/// Where a level cut at feed runs over air only (see [`RawMaterial::air_around`]) the cutter lifts to `retract`, crosses at
/// rapid and goes down again: no feed moves in the air. The feed stops at the last place before the air and goes on at the
/// first one after it, where the path itself was cutting at that depth already.
pub(super) fn lift_over_air(path: Toolpath, raw: &RawMaterial, r: f64, retract: f64) -> Toolpath {
    if !raw.exact {
        return path;
    }
    let step = (r / 2.0).max(0.2);
    let mut out: Vec<Move> = Vec::with_capacity(path.moves.len());
    let mut pos: Option<Vec3> = None;
    for m in path.moves {
        let (Move::Feed { to, feed }, Some(from)) = (m, pos) else {
            out.push(m);
            if let Some(t) = m.target() {
                pos = Some(t);
            }
            continue;
        };
        pos = Some(to);
        let len = Vec2::new(from.x, from.y).dist(Vec2::new(to.x, to.y));
        let n = (len / step).ceil().max(1.0) as usize;
        let at = |k: usize| {
            let t = k as f64 / n as f64;
            Vec3::new(from.x + (to.x - from.x) * t, from.y + (to.y - from.y) * t, from.z + (to.z - from.z) * t)
        };
        let air: Vec<bool> = (0..=n).map(|k| raw.air_around(Vec2::new(at(k).x, at(k).y), r)).collect();
        if (to.z - from.z).abs() > 1e-9 {
            // A way down (plunge, ramp) wholly in the air is no cut: rapid.
            out.push(if air.iter().all(|a| *a) { Move::Rapid { to } } else { m });
            continue;
        }
        // Even a short feed wholly in the air (a link through a tube's bore) is a lift; only a point is left as it is.
        if len < 1e-6 {
            out.push(m);
            continue;
        }
        let (mut k, mut done) = (0, 0);
        while k < n {
            if !(air[k] && air[k + 1]) {
                k += 1;
                continue;
            }
            let mut e = k + 1;
            while e < n && air[e + 1] {
                e += 1;
            }
            let (start, end) = (k.saturating_sub(1), (e + 1).min(n));
            if done < start {
                out.push(Move::Feed { to: at(start), feed });
            }
            let (a, b) = (at(start), at(end));
            if a.z < retract - 1e-9 {
                out.push(Move::Rapid { to: Vec3::new(a.x, a.y, retract) });
            }
            out.push(Move::Rapid { to: Vec3::new(b.x, b.y, retract.max(b.z)) });
            if b.z < retract - 1e-9 {
                out.push(Move::Rapid { to: b });
            }
            (done, k) = (end, end);
        }
        if done < n {
            out.push(Move::Feed { to, feed });
        }
    }
    Toolpath { moves: out }
}

pub(super) fn outline_of(lo: [f64; 3], hi: [f64; 3], round: Option<Round>) -> Region2 {
    match round {
        Some(r) => Region2 { outer: Loop2::circle(r.centre, r.outer), holes: Vec::new() },
        None => {
            let (a, b) = (Vec2::new(lo[0], lo[1]), Vec2::new(hi[0], hi[1]));
            Region2 { outer: Loop2::polygon(&[a, Vec2::new(b.x, a.y), b, Vec2::new(a.x, b.y)]), holes: Vec::new() }
        }
    }
}

/// The setup's raw material. With a stock in the setup: its box and, if round, its shape. Without: the part's
/// bounding box with `margin` (mm) all round, and a note. `None` when there is neither stock nor part.
pub(super) fn raw_material(s: &Session, setup: &CamSetup, frame: &WorkFrame, margin: f64) -> Option<RawMaterial> {
    let part = part_box(s, setup, frame);
    if let Some((lo, hi)) = stock_local(setup, frame) {
        let (round, note) = round_shape(setup, frame, lo, hi, part);
        return Some(RawMaterial { lo, hi, round, exact: true, notes: note.into_iter().collect() });
    }
    let (lo, hi) = part?;
    let m = margin.max(0.0);
    Some(RawMaterial {
        lo: [lo[0] - m, lo[1] - m, lo[2] - m],
        hi: [hi[0] + m, hi[1] + m, hi[2] + m],
        round: None,
        exact: false,
        notes: vec![format!(
            "the setup has no stock: the part's bounding box plus {m:.2} mm all round is taken as the raw material (give the setup a stock for a true result)"
        )],
    })
}

/// The round shape of the setup's stock inside its box `lo..hi`, or why it is not used. `part` is the part's box,
/// needed to recognise the box of a cylinder made around the part.
pub(super) fn round_shape(
    setup: &CamSetup,
    frame: &WorkFrame,
    lo: [f64; 3],
    hi: [f64; 3],
    part: Option<([f64; 3], [f64; 3])>,
) -> (Option<Round>, Option<String>) {
    let (kind, diameter, bore) = match &setup.stock_spec {
        CamStock::Cylinder { diameter, .. } => ("cylinder", Some(*diameter), 0.0),
        CamStock::Tube { outer_diameter, inner_diameter, .. } => ("tube", Some(*outer_diameter), *inner_diameter),
        CamStock::RelativeCylinder { .. } => ("round", None, 0.0),
        CamStock::FromPreceding { .. } | CamStock::FromSolid { .. } => {
            return (
                None,
                Some("the setup's stock is taken from another solid or the preceding setup: only its bounding box is known, so cutting may run in the air where the stock is not".into()),
            );
        }
        _ => return (None, None),
    };
    let unread = |why: &str| {
        (
            None,
            Some(format!(
                "the setup's {kind} stock cannot be read as a round shape ({why}): its bounding box is used, so cutting may run in the air beside it"
            )),
        )
    };
    if !axis_is_work_z(setup, frame) {
        return unread("its axis is not the tool axis");
    }
    let (w, d) = (hi[0] - lo[0], hi[1] - lo[1]);
    if (w - d).abs() > FIT {
        return unread("its box is not square about the axis");
    }
    match (diameter, &setup.stock_spec, part) {
        (Some(dia), ..) if (w - dia).abs() > FIT => return unread("its box is not as wide as its diameter"),
        (None, CamStock::RelativeCylinder { radial_offset, .. }, Some((plo, phi))) => {
            // The box of a cylinder made around the part reaches the part's half diagonal plus the radial offset from its middle.
            let (dx, dy) = (phi[0] - plo[0], phi[1] - plo[1]);
            let reach = (dx * dx + dy * dy).sqrt() / 2.0 + radial_offset;
            let middle = [(plo[0] + phi[0]) / 2.0, (plo[1] + phi[1]) / 2.0];
            if (w / 2.0 - reach).abs() > FIT || (lo[0] + w / 2.0 - middle[0]).abs() > FIT || (lo[1] + d / 2.0 - middle[1]).abs() > FIT {
                return unread("its box does not match the part and the radial offset");
            }
        }
        (None, _, None) => return unread("there is no part to measure it from"),
        _ => {}
    }
    if !(bore >= 0.0) || bore >= w {
        return unread("its bore is not smaller than its outside");
    }
    (Some(Round { centre: Vec2::new(lo[0] + w / 2.0, lo[1] + d / 2.0), outer: w / 2.0, inner: bore / 2.0 }), None)
}

/// Whether the round stock's axis is the work Z axis: with picked axes the stock is made in the work frame; otherwise it
/// stands along the model's Z, which must then be the tool axis, with X and Y along model axes (so the box stays exact).
fn axis_is_work_z(setup: &CamSetup, frame: &WorkFrame) -> bool {
    if setup.wcs_orientation.from_picks() {
        return true;
    }
    let along = |v: cad_values::Vec3, axis: usize| [v.x, v.y, v.z][axis].abs() > 1.0 - 1e-9;
    along(frame.z, 2) && (along(frame.x, 0) || along(frame.x, 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn session(spec: serde_json::Value, stock: serde_json::Value) -> Session {
        let mut s = Session::default();
        s.execute("solid.box", &json!({"corner": [0, 0, 0], "length": 60, "width": 40, "height": 20, "body_name": "Teil"})).unwrap();
        s.execute("machining.setup", &json!({"name": "Oben", "work_origin": [0, 0, 20], "stock": stock, "stock_spec": spec})).unwrap();
        s
    }

    fn material(s: &Session) -> RawMaterial {
        let setup = &s.doc.machining.setups[0];
        let frame = super::super::machining::work_frame(setup).unwrap();
        raw_material(s, setup, &frame, 0.5).unwrap()
    }

    /// A 30 mm cylinder on the middle of the 60 x 40 part: its box is 30 square about (30, 20).
    #[test]
    fn a_cylinder_is_round_about_the_middle_of_its_box() {
        let s = session(json!({"kind": "cylinder", "diameter": 30, "height": 20}), json!({"min": [15, 5, 0], "max": [45, 35, 20]}));
        let m = material(&s);
        assert!(m.notes.is_empty(), "{:?}", m.notes);
        let round = m.round.unwrap();
        assert!((round.outer - 15.0).abs() < 1e-9 && round.inner == 0.0 && round.centre.dist(Vec2::new(30.0, 20.0)) < 1e-9, "{round:?}");
        // The corner of the box is outside the bar, a point on its axis inside.
        assert!(!round.holds(Vec2::new(16.0, 6.0)) && round.holds(Vec2::new(30.0, 20.0)));
    }

    #[test]
    fn a_tube_has_no_material_in_its_bore() {
        let s = session(
            json!({"kind": "tube", "outer_diameter": 30, "inner_diameter": 10, "height": 20}),
            json!({"min": [15, 5, 0], "max": [45, 35, 20]}),
        );
        let round = material(&s).round.unwrap();
        assert!((round.inner - 5.0).abs() < 1e-9 && !round.holds(Vec2::new(30.0, 22.0)) && round.holds(Vec2::new(30.0, 30.0)));
    }

    /// A box that does not match the diameter says so and stays a box: nothing is guessed.
    #[test]
    fn a_stock_that_does_not_fit_its_description_stays_a_box_with_a_note() {
        let s = session(json!({"kind": "cylinder", "diameter": 30, "height": 20}), json!({"min": [0, 0, 0], "max": [60, 40, 20]}));
        let m = material(&s);
        assert!(m.round.is_none() && m.notes.len() == 1 && m.notes[0].contains("cannot be read"), "{:?}", m.notes);
    }

    /// A feed across a tube's bore becomes a lift, a rapid and a way down; the feed stops where the cutter still touches the tube.
    #[test]
    fn a_feed_across_a_bore_is_lifted_over_it() {
        let s = session(
            json!({"kind": "tube", "outer_diameter": 30, "inner_diameter": 16, "height": 20}),
            json!({"min": [17, 5, 0], "max": [47, 35, 20]}),
        );
        let m = material(&s);
        let path = Toolpath {
            moves: vec![
                Move::Rapid { to: Vec3::new(22.0, 20.0, 5.0) },
                Move::Feed { to: Vec3::new(22.0, 20.0, -10.0), feed: 100.0 },
                Move::Feed { to: Vec3::new(42.0, 20.0, -10.0), feed: 100.0 },
            ],
        };
        let lifted = lift_over_air(path, &m, 5.0, 3.0);
        // The axis is at (32, 20). The cutter (radius 5 + 0.2 margin) stands wholly in the bore (radius 8) within 2.8 mm of
        // it: no feed ends there, the cutter lifts to 3 and crosses at rapid.
        let feeds: Vec<Vec3> = lifted.moves.iter().filter_map(|mv| if let Move::Feed { to, .. } = mv { Some(*to) } else { None }).collect();
        assert!(feeds.iter().all(|f| (f.x - 32.0).abs() >= 2.8 || (f.x - 22.0).abs() < 1e-9), "{feeds:?}");
        assert!(lifted.moves.iter().any(|mv| matches!(mv, Move::Rapid { to } if (to.z - 3.0).abs() < 1e-9 && to.x > 32.0)), "{:?}", lifted.moves);
    }

    /// Without stock the part's box plus the margin is the raw material, and it says so.
    #[test]
    fn without_a_stock_the_part_box_with_a_margin_is_taken() {
        let mut s = Session::default();
        s.execute("solid.box", &json!({"corner": [0, 0, 0], "length": 60, "width": 40, "height": 20, "body_name": "Teil"})).unwrap();
        s.execute("machining.setup", &json!({"name": "Oben", "work_origin": [0, 0, 20]})).unwrap();
        let m = material(&s);
        assert!(m.round.is_none() && m.notes.len() == 1 && m.notes[0].contains("no stock"), "{:?}", m.notes);
        assert!((m.lo[0] + 0.5).abs() < 1e-6 && (m.hi[0] - 60.5).abs() < 1e-6 && (m.hi[2] - 0.5).abs() < 1e-6, "{:?} {:?}", m.lo, m.hi);
    }
}
