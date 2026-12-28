//! The turned part in the 3D view of the Manufacture workspace: the half section of the part's profile
//! (`machining.turn.profile`) with its roles in their own colours and strokes (outer wall, bore, shoulders
//! and end faces, the axis), the stock as a rectangle of the half section with its end rings, and what the
//! workholding locks (the gripped stock, the jaws, the holder's body). The half section lies in the half plane
//! of the work X axis, `(r, z)` being `o + r x + z z` of the setup's work frame. The profile is read again
//! when the design changes; a setup that is no lathe setup shows none of this.

use egui::{Align2, Color32, FontId, Pos2, Shape, Stroke, vec2};
use serde_json::{Value, json};
use solidcraft_engine::doc::machining::CamStock;

use crate::SolveApp;
use crate::manufacture_material::Frame;

/// What a line of the profile is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Role {
    Outer,
    Inner,
    Face,
    Axis,
}

impl Role {
    fn of(name: &str) -> Option<Role> {
        match name {
            "outer" => Some(Role::Outer),
            "inner" => Some(Role::Inner),
            "face" => Some(Role::Face),
            "axis" => Some(Role::Axis),
            _ => None,
        }
    }
}

/// One line or arc of the profile as a polyline in `(r, z)`.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Line {
    pub role: Role,
    pub points: Vec<[f64; 2]>,
}

/// What a locked zone is: the stock in the holder, the jaws around it, the holder's body behind it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Held {
    Grip,
    Jaws,
    Body,
}

/// A locked zone of the half section: `r` from the axis, `z` along it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Zone {
    pub held: Held,
    pub r: [f64; 2],
    pub z: [f64; 2],
}

/// The turned part as the view shows it, for one design revision of one setup.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct TurnView {
    pub revision: u64,
    pub setup: String,
    pub frame: Option<Frame>,
    pub lines: Vec<Line>,
    /// The stock's half section: `[r_in, r_out, z_from, z_to]`.
    pub stock: Option<[f64; 4]>,
    pub zones: Vec<Zone>,
    /// The profile is the hull cylinder of the part's box, not the part's own faces.
    pub hull: bool,
    /// What the profile command said or why it gave nothing.
    pub notes: Vec<String>,
}

fn pair(v: &Value) -> Option<[f64; 2]> {
    Some([v.get(0)?.as_f64()?, v.get(1)?.as_f64()?]).filter(|p| p.iter().all(|x| x.is_finite()))
}

fn triple(v: &Value) -> Option<[f64; 3]> {
    Some([v.get(0)?.as_f64()?, v.get(1)?.as_f64()?, v.get(2)?.as_f64()?]).filter(|p| p.iter().all(|x| x.is_finite()))
}

/// An arc about `centre` from `from` through the signed `sweep` (radians, positive counter-clockwise), a point every 10° at most.
fn arc_points(from: [f64; 2], centre: [f64; 2], sweep: f64) -> Vec<[f64; 2]> {
    let n = ((sweep.abs() / std::f64::consts::PI * 18.0 - 1e-9).ceil() as usize).clamp(1, 72);
    let d = [from[0] - centre[0], from[1] - centre[1]];
    (0..=n)
        .map(|k| {
            let a = sweep * k as f64 / n as f64;
            let (s, c) = cad_geom::det::sin_cos(a);
            [centre[0] + d[0] * c - d[1] * s, centre[1] + d[0] * s + d[1] * c]
        })
        .collect()
}

impl TurnView {
    /// The view from a `machining.turn.profile` reply.
    pub(crate) fn from_reply(revision: u64, setup: &str, reply: &Value) -> TurnView {
        let f = &reply["frame"];
        let frame = match (triple(&f["o"]), triple(&f["x"]), triple(&f["y"]), triple(&f["z"])) {
            (Some(o), Some(x), Some(y), Some(z)) => Some(Frame { o, x, y, z }),
            _ => None,
        };
        let mut lines = Vec::new();
        for segment in reply["profile"].as_array().into_iter().flatten().flat_map(|l| l["segments"].as_array().into_iter().flatten()) {
            let (Some(role), Some(from), Some(to)) = (segment["role"].as_str().and_then(Role::of), pair(&segment["from"]), pair(&segment["to"]))
            else {
                continue;
            };
            let points = match (segment["kind"].as_str(), pair(&segment["centre"]), segment["sweep"].as_f64()) {
                (Some("arc"), Some(centre), Some(sweep)) if sweep.is_finite() => arc_points(from, centre, sweep),
                _ => vec![from, to],
            };
            lines.push(Line { role, points });
        }
        let stock = reply["stock"]["dimensions"].as_object().and_then(|_| {
            let d = &reply["stock"]["dimensions"];
            let (outer, z0, z1) = (d["outer_diameter"].as_f64()?, d["z_min"].as_f64()?, d["z_max"].as_f64()?);
            let inner = d["min_inner_diameter"].as_f64().unwrap_or(0.0);
            Some([0.5 * inner, 0.5 * outer, z0, z1])
        });
        let zones = reply["clamp"]["zones"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|z| {
                let held = match z["role"].as_str()? {
                    "grip" => Held::Grip,
                    "jaws" => Held::Jaws,
                    "body" => Held::Body,
                    _ => return None,
                };
                Some(Zone { held, r: [z["r_min"].as_f64()?, z["r_max"].as_f64()?], z: [z["z_min"].as_f64()?, z["z_max"].as_f64()?] })
            })
            .collect();
        let notes = reply["warnings"].as_array().into_iter().flatten().filter_map(Value::as_str).map(str::to_owned).collect();
        TurnView { revision, setup: setup.to_owned(), frame, lines, stock, zones, hull: reply["profile_from"] == "hull", notes }
    }

    /// A view that has nothing to show, with why.
    fn failed(revision: u64, setup: &str, why: String) -> TurnView {
        TurnView { revision, setup: setup.to_owned(), notes: vec![why], ..TurnView::default() }
    }
}

/// The setup the view shows a turned part for: the previewed one when it is a lathe setup, that is it turns, holds its
/// stock, or has round stock.
fn wanted(app: &SolveApp) -> Option<String> {
    let setup = crate::manufacture::previewed_setup(app)?;
    let round = matches!(setup.stock_spec, CamStock::Cylinder { .. } | CamStock::Tube { .. } | CamStock::RelativeCylinder { .. });
    // A vise is not round: it is drawn as a box round the stock, never as the revolved holder of a lathe.
    let held_round = setup.workholding.is_some_and(|h| h.kind != solidcraft_machining::workholding::HoldKind::Vise);
    (round || held_round || setup.operations.iter().any(|op| op.is_turning())).then(|| setup.name.clone())
}

/// Whether the previewed setup has round stock (and no setup window shows its box): the half section stands for it.
pub(crate) fn round_stock(app: &SolveApp) -> bool {
    if app.dialog.as_ref().is_some_and(|d| matches!(d.kind, crate::dialogs::Kind::ManufactureSetup(_))) {
        return false;
    }
    crate::manufacture::previewed_setup(app)
        .is_some_and(|s| matches!(s.stock_spec, CamStock::Cylinder { .. } | CamStock::Tube { .. } | CamStock::RelativeCylinder { .. }))
}

/// Read the profile again when the design changed since it was read.
pub(crate) fn refresh(app: &mut SolveApp) {
    let Some(name) = wanted(app) else {
        app.manufacture.turn_view = None;
        return;
    };
    let revision = app.session.revision;
    if app.manufacture.turn_view.as_ref().is_some_and(|v| v.revision == revision && v.setup == name) {
        return;
    }
    app.manufacture.turn_view = Some(match app.run("machining.turn.profile", json!({"setup": name})) {
        Ok(reply) => TurnView::from_reply(revision, &name, &reply),
        Err(why) => TurnView::failed(revision, &name, why),
    });
}

/// The stroke of a profile line: the outside solid and strong, a bore solid in the warning colour, shoulders and end faces
/// thinner in the selection colour, the axis dashed and dim (the third value says so).
fn stroke_of(role: Role, t: &solidcraft_theme::Tokens) -> (Stroke, bool) {
    match role {
        Role::Outer => (Stroke::new(2.6, t.accent), false),
        Role::Inner => (Stroke::new(2.2, t.warning), false),
        Role::Face => (Stroke::new(1.8, t.sel_edge), false),
        Role::Axis => (Stroke::new(1.2, t.text_dim), true),
    }
}

fn zone_colour(held: Held, t: &solidcraft_theme::Tokens) -> Color32 {
    match held {
        Held::Grip => t.warning,
        Held::Jaws => t.principal_axis_1,
        Held::Body => t.text_dim,
    }
}

/// The ring of radius `r` at `z` about the axis, as screen points; `None` where a point is behind the camera.
fn ring(frame: &Frame, proj: &crate::viewport::Proj, r: f64, z: f64) -> Option<Vec<Pos2>> {
    (0..36)
        .map(|i| {
            let (s, c) = cad_geom::det::sin_cos(f64::from(i) / 36.0 * std::f64::consts::TAU);
            proj.on_screen_at(frame.to_model([r * c, r * s, z]))
        })
        .collect()
}

/// A rectangle of the half section as a filled polygon with its outline, and the rings at its ends.
fn paint_rect(
    painter: &egui::Painter,
    proj: &crate::viewport::Proj,
    frame: &Frame,
    r: [f64; 2],
    z: [f64; 2],
    colour: Color32,
    fill: u8,
    rings: bool,
) {
    let corners = [(r[0], z[0]), (r[1], z[0]), (r[1], z[1]), (r[0], z[1])].map(|(r, z)| proj.on_screen_at(frame.to_model([r, 0.0, z])));
    if let [Some(a), Some(b), Some(c), Some(d)] = corners {
        let tint = colour.gamma_multiply(f32::from(fill) / 255.0);
        painter.add(Shape::convex_polygon(vec![a, b, c, d], tint, Stroke::new(1.2, colour)));
    }
    if rings {
        for at in z {
            if let Some(points) = ring(frame, proj, r[1], at) {
                painter.add(Shape::closed_line(points, Stroke::new(1.0, colour.gamma_multiply(0.8))));
            }
        }
    }
}

/// Draw the turned part over the model: the locked zones, the stock, the profile and a key to them.
pub(crate) fn paint(app: &SolveApp, painter: &egui::Painter, proj: &crate::viewport::Proj) {
    let Some(view) = &app.manufacture.turn_view else { return };
    let Some(frame) = &view.frame else { return };
    let t = solidcraft_theme::Tokens::get();
    for zone in &view.zones {
        let colour = zone_colour(zone.held, &t);
        // The gripped stock is inside the stock's own rectangle: only its outline and a lighter fill.
        paint_rect(painter, proj, frame, zone.r, zone.z, colour, if zone.held == Held::Grip { 40 } else { 70 }, zone.held != Held::Grip);
    }
    if let Some([r0, r1, z0, z1]) = view.stock
        && !crate::manufacture_sim::material_replaces_stock(app)
    {
        let edge = t.origin_plane_hover;
        let corners = [(r0, z0), (r1, z0), (r1, z1), (r0, z1)].map(|(r, z)| proj.on_screen_at(frame.to_model([r, 0.0, z])));
        if let [Some(a), Some(b), Some(c), Some(d)] = corners {
            painter.add(Shape::convex_polygon(vec![a, b, c, d], edge.gamma_multiply(28.0 / 255.0), Stroke::NONE));
            painter.extend(Shape::dashed_line(&[a, b, c, d, a], Stroke::new(1.4, edge), 6.0, 4.0));
        }
        for at in [z0, z1] {
            if let Some(points) = ring(frame, proj, r1, at) {
                painter.add(Shape::closed_line(points, Stroke::new(1.0, edge.gamma_multiply(0.8))));
            }
        }
    }
    for line in &view.lines {
        let points: Vec<Pos2> = line.points.iter().filter_map(|p| proj.on_screen_at(frame.to_model([p[0], 0.0, p[1]]))).collect();
        if points.len() < 2 {
            continue;
        }
        let (stroke, dashed) = stroke_of(line.role, &t);
        if dashed || view.hull {
            painter.extend(Shape::dashed_line(&points, stroke, 6.0, 4.0));
        } else {
            painter.add(Shape::line(points, stroke));
        }
    }
    paint_key(app, painter, view, &t);
}

/// The key at the lower left: the roles of the profile and the zones that are there.
fn paint_key(app: &SolveApp, painter: &egui::Painter, view: &TurnView, t: &solidcraft_theme::Tokens) {
    let mut rows: Vec<(Color32, &str)> = Vec::new();
    for (role, id) in [
        (Role::Outer, "manufacture.turn_role_outer"),
        (Role::Inner, "manufacture.turn_role_inner"),
        (Role::Face, "manufacture.turn_role_face"),
        (Role::Axis, "manufacture.turn_role_axis"),
    ] {
        if view.lines.iter().any(|l| l.role == role) {
            rows.push((stroke_of(role, t).0.color, id));
        }
    }
    for (held, id) in
        [(Held::Grip, "manufacture.turn_zone_grip"), (Held::Jaws, "manufacture.turn_zone_jaws"), (Held::Body, "manufacture.turn_zone_body")]
    {
        if view.zones.iter().any(|z| z.held == held) {
            rows.push((zone_colour(held, t), id));
        }
    }
    let font = FontId::proportional(t.font_small);
    let mut at = painter.clip_rect().left_bottom() + vec2(t.space_12, -t.space_12);
    if view.hull {
        painter.text(at, Align2::LEFT_BOTTOM, app.tr_by_id("manufacture.turn_hull"), font.clone(), t.warning);
        at.y -= t.font_small + t.space_6;
    }
    for (colour, id) in rows.into_iter().rev() {
        painter.line_segment([at + vec2(0.0, -0.5 * t.font_small), at + vec2(t.space_12 * 1.5, -0.5 * t.font_small)], Stroke::new(2.4, colour));
        painter.text(at + vec2(t.space_12 * 2.0, 0.0), Align2::LEFT_BOTTOM, app.tr_by_id(id), font.clone(), t.text);
        at.y -= t.font_small + t.space_6;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    /// A quarter arc of radius 3 about (9.5, -3) from (12.5, -3) to (9.5, 0) turns counter-clockwise by 90°: it starts and ends
    /// where it should, every point is 3 from the centre, and no step is wider than 10°.
    #[test]
    fn an_arc_is_a_polyline_on_its_circle() {
        let points = arc_points([12.5, -3.0], [9.5, -3.0], std::f64::consts::FRAC_PI_2);
        assert!(near(points[0][0], 12.5) && near(points[0][1], -3.0));
        let last = points[points.len() - 1];
        assert!(near(last[0], 9.5) && near(last[1], 0.0), "{last:?}");
        assert_eq!(points.len(), 10, "90° in steps of at most 10° is 9 steps");
        for p in &points {
            let d = ((p[0] - 9.5) * (p[0] - 9.5) + (p[1] + 3.0) * (p[1] + 3.0)).sqrt();
            assert!((d - 3.0).abs() < 1e-9, "{p:?}");
        }
        assert_eq!(arc_points([1.0, 0.0], [0.0, 0.0], 0.0).len(), 2, "a zero sweep is a line");
    }

    /// A reply of the profile command: the roles, the stock's rectangle and the three zones come over as they are, a line the view does
    /// not know and a zone without numbers are left out.
    #[test]
    fn the_view_reads_a_profile_reply() {
        let reply = json!({
            "frame": {"o": [1, 2, 3], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]},
            "profile_from": "section",
            "profile": [{"segments": [
                {"kind": "line", "role": "outer", "from": [10, 0], "to": [10, -20]},
                {"kind": "arc", "role": "outer", "from": [10, 0], "to": [7, 3], "centre": [7, 0], "radius": 3, "sweep": std::f64::consts::FRAC_PI_2},
                {"kind": "line", "role": "inner", "from": [5, 0], "to": [5, -12]},
                {"kind": "line", "role": "face", "from": [10, -20], "to": [0, -20]},
                {"kind": "line", "role": "axis", "from": [0, -20], "to": [0, 0]},
                {"kind": "line", "role": "tilted", "from": [0, 0], "to": [1, 1]}]}],
            "stock": {"kind": "tube", "dimensions": {"outer_diameter": 44.0, "min_inner_diameter": 8.0, "z_min": -80.0, "z_max": 1.0}},
            "clamp": {"zones": [
                {"role": "grip", "r_min": 4.0, "r_max": 22.0, "z_min": -80.0, "z_max": -60.0},
                {"role": "jaws", "r_min": 22.0, "r_max": 50.0, "z_min": -80.0, "z_max": -60.0},
                {"role": "body", "r_min": 0.0, "r_max": 50.0, "z_min": -110.0, "z_max": -80.0},
                {"role": "grip", "r_min": 4.0}]},
            "warnings": ["a note"]});
        let v = TurnView::from_reply(7, "Turn", &reply);
        assert_eq!((v.revision, v.setup.as_str(), v.hull), (7, "Turn", false));
        assert_eq!(v.frame.map(|f| f.o), Some([1.0, 2.0, 3.0]));
        assert_eq!(v.lines.iter().map(|l| l.role).collect::<Vec<_>>(), [Role::Outer, Role::Outer, Role::Inner, Role::Face, Role::Axis]);
        assert_eq!(v.lines[0].points, [[10.0, 0.0], [10.0, -20.0]]);
        assert_eq!(v.lines[1].points.len(), 10, "the quarter arc");
        assert_eq!(v.stock, Some([4.0, 22.0, -80.0, 1.0]));
        assert_eq!(v.zones.len(), 3);
        assert_eq!(v.zones[1], Zone { held: Held::Jaws, r: [22.0, 50.0], z: [-80.0, -60.0] });
        assert_eq!(v.notes, ["a note"]);
        let hull = TurnView::from_reply(1, "T", &json!({"profile_from": "hull", "profile": []}));
        assert!(hull.hull && hull.frame.is_none() && hull.lines.is_empty() && hull.stock.is_none() && hull.zones.is_empty());
    }

    /// The setup's profile is read for a lathe setup only, again after a change, and not for a mill's: stock Ø44 holds the shaft from z -50
    /// to 0 (the end face at z 0 is the zero), the chuck takes 20 mm of the stock end.
    #[test]
    fn manufacture_turn_view_follows_the_setup() {
        use crate::scenario::Harness;
        let mut h = Harness::new();
        h.app.run("sketch.create", json!({"plane": {"origin": [0, 0, 0], "x_dir": [1, 0, 0], "y_dir": [0, 0, 1]}})).unwrap();
        h.app.run("sketch.line", json!({"points": [[0, 0], [12.5, 0], [12.5, -20], [20, -20], [20, -50], [0, -50]], "closed": true})).unwrap();
        h.app.run("sketch.finish", json!({})).unwrap();
        h.app.run("solid.revolve", json!({"axis": "Z", "angle": "360 deg", "body_name": "Shaft"})).unwrap();
        h.app.run("machining.setup", json!({"name": "Mill", "work_origin": [0, 0, 0]})).unwrap();
        refresh(&mut h.app);
        assert!(h.app.manufacture.turn_view.is_none(), "a plain setup shows no turned part");
        h.app
            .run(
                "machining.setup",
                json!({"name": "Mill", "stock_spec": {"kind": "cylinder", "diameter": 44, "height": 71},
                   "workholding": {"kind": "chuck", "end": "min", "length": 20, "diameter": 100, "body_length": 30}}),
            )
            .unwrap();
        refresh(&mut h.app);
        let v = h.app.manufacture.turn_view.clone().expect("a round stock is a lathe setup");
        assert!(v.frame.is_some() && !v.hull, "{:?}", v.notes);
        // Stock from the part's least z (-50) up 71: z -50 to 21; the chuck holds -50 to -30.
        assert_eq!(v.stock, Some([0.0, 22.0, -50.0, 21.0]));
        assert_eq!(v.zones.iter().find(|z| z.held == Held::Grip).map(|z| z.z), Some([-50.0, -30.0]));
        // The outer walls Ø25 and Ø40, the step between them, the end face and the axis: all four roles.
        for role in [Role::Outer, Role::Face, Role::Axis] {
            assert!(v.lines.iter().any(|l| l.role == role), "{role:?}");
        }
        assert!(!round_stock(&h.app) || h.app.dialog.is_none());
        // Nothing changed: not read again; a change reads it again.
        let again = h.app.manufacture.turn_view.clone();
        refresh(&mut h.app);
        assert_eq!(h.app.manufacture.turn_view, again);
        h.app.run("machining.setup", json!({"name": "Mill", "workholding": null})).unwrap();
        refresh(&mut h.app);
        let v = h.app.manufacture.turn_view.clone().expect("round stock alone still turns");
        assert!(v.zones.is_empty(), "no holder, no zones");
    }
}
