//! The pages of the roughing window: one slider from gentle to fast, the cutting data it leads to
//! (typed values win, empty ones show the worked out value), the whole part or picked faces, and how
//! the tool goes down.

use crate::SolveApp;
use crate::dialogs::shown_expr;
use crate::dialogs::tool_body::ToolBody;
use crate::dialogs_manufacture::{Operation, decimal, number};
use crate::selection::SelInput;
use crate::tool_form::{Control, Field};
use serde_json::{Value, json};
use solidcraft_engine::doc::expr::Kind as ValueKind;
use solidcraft_engine::doc::machining::{CamEntryKind, CamRoughParams};
use solidcraft_machining::{AutoData, AutoNote};

/// The ways down, by their command values and shown texts.
const ENTRIES: [(&str, &str, CamEntryKind); 5] = [
    ("auto", "manufacture.entry_auto", CamEntryKind::Auto),
    ("helix", "manufacture.entry_helix", CamEntryKind::Helix),
    ("ramp", "manufacture.entry_ramp", CamEntryKind::Ramp),
    ("open", "manufacture.entry_open", CamEntryKind::Open),
    ("plunge", "manufacture.entry_plunge", CamEntryKind::Plunge),
];

/// What a roughing window holds besides the common fields. An empty text is worked out.
#[derive(Clone, Debug)]
pub(crate) struct RoughUi {
    /// The whole part instead of picked faces.
    pub(crate) model: bool,
    /// Percent, from gentle to fast.
    pub(crate) pace: f64,
    pub(crate) rest: bool,
    /// One area through all its depths before the next.
    pub(crate) area_by_area: bool,
    step_up: String,
    /// An index into [`ENTRIES`].
    pub(crate) entry: usize,
    entry_angle: String,
    taper: String,
    pub(crate) speed: String,
    feed_per_tooth: String,
    entry_speed: String,
    entry_feed_per_tooth: String,
    link_feed: String,
    link_distance: String,
    /// How far the cutter may bend (mm); empty: 0.05 (roughing).
    max_deflection: String,
    /// Percent, from lifting to staying down.
    pub(crate) stay_down: f64,
    /// The worked out data and what it was worked out for.
    asked: Option<(u64, Value)>,
    pub(crate) data: Option<Result<AutoData, String>>,
}

impl RoughUi {
    pub(crate) fn new() -> RoughUi {
        RoughUi {
            model: true,
            pace: 50.0,
            rest: false,
            area_by_area: false,
            step_up: String::new(),
            entry: 0,
            entry_angle: String::new(),
            taper: "3 deg".into(),
            speed: String::new(),
            feed_per_tooth: String::new(),
            entry_speed: String::new(),
            entry_feed_per_tooth: String::new(),
            link_feed: String::new(),
            link_distance: String::new(),
            max_deflection: String::new(),
            stay_down: 80.0,
            asked: None,
            data: None,
        }
    }

    pub(crate) fn of(p: &CamRoughParams, model: bool) -> RoughUi {
        let plain = |v: Option<f64>| v.map(|v| v.to_string()).unwrap_or_default();
        RoughUi {
            model,
            pace: (p.pace * 100.0).round(),
            // The whole part is always cut in what is left; picked faces only when asked to.
            rest: p.rest && !model,
            area_by_area: p.area_by_area,
            step_up: p.step_up.as_ref().map(|e| shown_expr(e, ValueKind::Length)).unwrap_or_default(),
            entry: ENTRIES.iter().position(|e| e.2 == p.entry).unwrap_or(0),
            entry_angle: p.entry_angle.as_ref().map(|e| shown_expr(e, ValueKind::Angle)).unwrap_or_default(),
            taper: shown_expr(&p.taper, ValueKind::Angle),
            speed: plain(p.cutting_speed),
            feed_per_tooth: plain(p.feed_per_tooth),
            entry_speed: plain(p.entry_speed),
            entry_feed_per_tooth: plain(p.entry_feed_per_tooth),
            link_feed: plain(p.link_feed),
            link_distance: p.link_distance.as_ref().map(|e| shown_expr(e, ValueKind::Length)).unwrap_or_default(),
            max_deflection: plain(p.max_deflection),
            stay_down: (p.stay_down.unwrap_or(0.8) * 100.0).round(),
            asked: None,
            data: None,
        }
    }

    /// The typed rows.
    pub(crate) fn texts(&mut self) -> [&mut String; 10] {
        [
            &mut self.max_deflection,
            &mut self.step_up,
            &mut self.entry_angle,
            &mut self.taper,
            &mut self.speed,
            &mut self.feed_per_tooth,
            &mut self.entry_speed,
            &mut self.entry_feed_per_tooth,
            &mut self.link_feed,
            &mut self.link_distance,
        ]
    }
}

/// A newly chosen tool: its depth per pass, and levels for slopes a tenth of its diameter apart.
pub(crate) fn fill(c: &mut Operation) {
    let Some(tool) = c.tools.get(c.chosen) else { return };
    let mm = |v: f64| format!("{} mm", (v * 1.0e3).round() / 1.0e3);
    if let Ok(read) = serde_json::from_value::<solidcraft_machining::Tool>(tool.tool.clone()) {
        c.stepdown = mm(solidcraft_machining::rough_stepdown(&read, c.material.as_ref().map(|m| m.0.as_str())));
        c.rough.step_up = mm(read.diameter * 0.1);
    }
    if let Some(coolant) = crate::dialogs_manufacture::json_coolant(&tool.tool["coolant"]) {
        c.coolant = coolant;
    }
}

/// The roughing part of the operation's command.
pub(crate) fn write(app: &SolveApp, c: &Operation, params: &mut Value) -> Result<(), String> {
    let r = &c.rough;
    let doc = &app.session.doc;
    let length = |text: &str| crate::length_input::expression(doc, &decimal(text), ValueKind::Length);
    let angle = |text: &str| crate::length_input::expression(doc, &decimal(text), ValueKind::Angle);
    params["pace"] = json!((r.pace / 100.0).clamp(0.0, 1.0));
    params["rest"] = json!(r.model || r.rest);
    params["region"] = json!(if c.outside && !r.model { "outside" } else { "pocket" });
    params["entry"] = json!(ENTRIES.get(r.entry).map_or("auto", |e| e.0));
    params["taper"] = json!(if r.taper.trim().is_empty() { "0 deg".to_owned() } else { angle(&r.taper) });
    if !r.entry_angle.trim().is_empty() {
        params["entry_angle"] = json!(angle(&r.entry_angle));
    }
    if r.model && number(&r.step_up).is_none_or(|v| v > 0.0) && !r.step_up.trim().is_empty() {
        params["step_up"] = json!(length(&r.step_up));
    }
    params["area_by_area"] = json!(r.area_by_area);
    params["stay_down"] = json!((r.stay_down / 100.0).clamp(0.0, 1.0));
    if !r.link_distance.trim().is_empty() {
        params["link_distance"] = json!(length(&r.link_distance));
    }
    for (key, text, what) in [
        ("link_feed", &r.link_feed, "manufacture.link_feed"),
        ("max_deflection", &r.max_deflection, "manufacture.max_deflection"),
        ("cutting_speed", &r.speed, "manufacture.cutting_speed"),
        ("feed_per_tooth", &r.feed_per_tooth, "manufacture.feed_per_tooth"),
        ("entry_speed", &r.entry_speed, "manufacture.entry_speed"),
        ("entry_feed_per_tooth", &r.entry_feed_per_tooth, "manufacture.entry_feed_per_tooth"),
    ] {
        if !text.trim().is_empty() {
            let what = app.tr_by_id(what);
            params[key] = json!(number(text).filter(|v| *v > 0.0).ok_or_else(|| tr!(app, "manufacture.needs_number", what = what).to_owned())?);
        }
    }
    Ok(())
}

/// Works the cutting data out again when the design or the window's values changed.
fn refresh(app: &SolveApp, c: &mut Operation) {
    let Some(tool) = c.tools.get(c.chosen) else {
        (c.rough.asked, c.rough.data) = (None, None);
        return;
    };
    let mut params = json!({"setup": c.setup, "tool": tool.tool, "stepdown": crate::length_input::expression(&app.session.doc, &decimal(&crate::dialogs_manufacture::stepdown_or_auto(c)), ValueKind::Length)});
    if let Err(error) = write(app, c, &mut params) {
        (c.rough.asked, c.rough.data) = (None, Some(Err(error)));
        return;
    }
    let revision = app.session.revision;
    if c.rough.asked.as_ref().is_some_and(|(r, asked)| *r == revision && *asked == params) {
        return;
    }
    c.rough.data = Some(solidcraft_engine::cmd::planned_rough(&app.session, &params));
    c.rough.asked = Some((revision, params));
}

fn pace_label(percent: f64) -> String {
    format!("{percent:.0} %")
}

/// What has to be said about the cutting data.
fn note(app: &SolveApp, note: AutoNote) -> &str {
    match note {
        AutoNote::NoMaterial => tr!(app, "manufacture.note_no_material"),
        AutoNote::NoPreset => tr!(app, "manufacture.note_no_preset"),
        AutoNote::FromMaterial => tr!(app, "manufacture.note_from_material"),
        AutoNote::HardnessOutside => tr!(app, "manufacture.note_hardness"),
        AutoNote::RpmLimited => tr!(app, "manufacture.note_rpm"),
        AutoNote::FeedLimited => tr!(app, "manufacture.note_feed"),
        AutoNote::PowerLimited => tr!(app, "manufacture.note_power"),
        AutoNote::NoForce => tr!(app, "manufacture.note_no_force"),
        AutoNote::DeeperThanFlutes => tr!(app, "manufacture.note_flutes"),
        AutoNote::DeflectionAngle => tr!(app, "manufacture.note_bend_angle"),
        AutoNote::DeflectionFeed => tr!(app, "manufacture.note_bend_feed"),
        AutoNote::DeflectionExceeded => tr!(app, "manufacture.note_bend_exceeded"),
    }
}

/// The slider and the cutting data it leads to.
pub(crate) fn tool_rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    let mut moved = false;
    let mut pace = c.rough.pace;
    host.show([
        Field::hint("manufacture_pace_label", tr!(app, "manufacture.pace")),
        Field::control(
            "manufacture_pace",
            Control::Slider { label: "", value: &mut pace, range: 0.0..=100.0, logarithmic: false, format: pace_label, changed: &mut moved },
        ),
        Field::hint("manufacture_pace_hint", tr!(app, "manufacture.pace_hint")),
    ]);
    c.rough.pace = pace.round().clamp(0.0, 100.0);
    refresh(app, c);
    let data = c.rough.data.as_ref().and_then(|d| d.as_ref().ok()).cloned();
    let shown =
        |v: fn(&AutoData) -> f64, digits: usize, unit: &str| data.as_ref().map_or_else(|| unit.to_owned(), |d| format!("{:.digits$} {unit}", v(d)));
    let hints = [
        shown(|d| d.speed, 0, "m/min"),
        shown(|d| d.feed_per_tooth, 3, "mm"),
        shown(|d| d.entry_speed, 0, "m/min"),
        shown(|d| d.entry_feed_per_tooth, 3, "mm"),
    ];
    let summary = data.as_ref().map(|d| {
        let n = |v: f64, digits: usize| format!("{v:.digits$}");
        let base =
            tr!(app, "manufacture.rough_values", n = &n(d.rpm, 0), vf = &n(d.feed, 0), angle = &n(d.angle.to_degrees(), 0), hm = &n(d.chip, 3))
                .to_owned();
        let entry =
            tr!(app, "manufacture.rough_entry_values", n = &n(d.entry_rpm, 0), vf = &n(d.entry_feed, 0), angle = &n(d.entry_angle, 1)).to_owned();
        let load =
            d.force.zip(d.power).map(|(force, power)| tr!(app, "manufacture.rough_load", force = &n(force, 0), power = &n(power, 2)).to_owned());
        let from = d.catalogue_speed.map(|v| tr!(app, "manufacture.rough_catalogue", vc = &n(v, 0)).to_owned());
        (base, entry, load, from)
    });
    let notes: Vec<&str> = data.iter().flat_map(|d| d.notes.iter().map(|n| note(app, *n))).collect();
    let ids: Vec<String> = (0..notes.len()).map(|i| format!("manufacture_rough_note_{i}")).collect();
    let error = c.rough.data.as_ref().and_then(|d| d.as_ref().err()).cloned();
    let bend = data.as_ref().and_then(|d| {
        d.deflection.map(|b| tr!(app, "manufacture.rough_bend", bend = &format!("{b:.4}"), limit = &format!("{:.4}", d.deflection_limit)).to_owned())
    });
    let detail = c.detail;
    let r = &mut c.rough;
    let mut fields = Vec::new();
    if detail {
        fields.push(
            Field::expr("manufacture_rough_speed", tr!(app, "manufacture.cutting_speed"), &mut r.speed, &hints[0])
                .with_help(tr!(app, "manufacture.rough_auto_help")),
        );
        fields.push(
            Field::expr("manufacture_rough_feed", tr!(app, "manufacture.feed_per_tooth"), &mut r.feed_per_tooth, &hints[1])
                .with_help(tr!(app, "manufacture.rough_auto_help")),
        );
        fields.push(
            Field::expr("manufacture_entry_speed", tr!(app, "manufacture.entry_speed"), &mut r.entry_speed, &hints[2])
                .with_help(tr!(app, "manufacture.rough_auto_help")),
        );
        fields.push(
            Field::expr("manufacture_entry_feed", tr!(app, "manufacture.entry_feed_per_tooth"), &mut r.entry_feed_per_tooth, &hints[3])
                .with_help(tr!(app, "manufacture.rough_auto_help")),
        );
        fields.push(
            Field::expr("manufacture_max_deflection", tr!(app, "manufacture.max_deflection"), &mut r.max_deflection, "0.05 mm")
                .with_help(tr!(app, "manufacture.max_deflection_help")),
        );
    }
    if let Some((base, entry, load, from)) = &summary {
        if let Some(from) = from {
            fields.push(Field::hint("manufacture_rough_catalogue", from));
        }
        fields.push(Field::hint("manufacture_rough_values", base));
        if let Some(load) = load {
            fields.push(Field::hint("manufacture_rough_load", load));
        }
        fields.push(Field::hint("manufacture_rough_entry_values", entry));
    }
    if let Some(bend) = &bend {
        fields.push(Field::hint("manufacture_rough_bend", bend));
    }
    for (id, text) in ids.iter().zip(&notes) {
        fields.push(Field::warning(id, text));
    }
    if let Some(error) = &error {
        fields.push(Field::warning("manufacture_rough_error", error));
    }
    let shown = host.show(fields);
    let machine = c.setup_machine(app);
    crate::dialogs_manufacture::coolant_rows(app, host, machine.as_deref(), &mut c.coolant) | shown
}

pub(crate) fn geometry_rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation, inputs: &[SelInput]) -> bool {
    let modes = [tr!(app, "manufacture.rough_part"), tr!(app, "manufacture.rough_faces")];
    let mut mode = usize::from(!c.rough.model);
    let entered = host.show([Field::choice("manufacture_rough_mode", tr!(app, "manufacture.region"), &mut mode, &modes)]);
    if c.rough.model != (mode == 0) {
        c.rough.model = mode == 0;
        c.heights.rough_region(c.rough.model);
    }
    if c.rough.model {
        return entered | host.show([Field::hint("manufacture_rough_part", tr!(app, "manufacture.rough_part_hint"))]);
    }
    let mut fields = Vec::new();
    if inputs.first().is_none_or(|input| input.items.is_empty()) && crate::dialogs_manufacture::picked_edges(inputs, 1).is_empty() {
        fields.push(Field::hint("manufacture_pick_faces", tr!(app, "manufacture.pick_faces")));
    }
    fields.push(
        Field::toggle("manufacture_outside", tr!(app, "manufacture.clear_outside"), &mut c.outside)
            .with_help(tr!(app, "manufacture.clear_outside_help")),
    );
    fields.push(Field::toggle("manufacture_rest", tr!(app, "manufacture.rest"), &mut c.rough.rest).with_help(tr!(app, "manufacture.rest_help")));
    entered | host.show(fields)
}

/// The Steps page: depth of a cut, the stock left.
pub(crate) fn step_rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    refresh(app, c);
    let mut fields = Vec::new();
    if c.detail {
        fields.push(
            Field::expr("manufacture_stepdown", tr!(app, "manufacture.stepdown"), &mut c.stepdown, tr!(app, "manufacture.automatic"))
                .with_help(tr!(app, "manufacture.rough_stepdown_help")),
        );
    }
    if c.rough.model && c.detail {
        fields.push(
            Field::expr("manufacture_step_up", tr!(app, "manufacture.step_up"), &mut c.rough.step_up, "")
                .with_help(tr!(app, "manufacture.step_up_help")),
        );
    }
    if c.detail {
        fields.push(
            Field::toggle("manufacture_area_by_area", tr!(app, "manufacture.area_by_area"), &mut c.rough.area_by_area)
                .with_help(tr!(app, "manufacture.area_by_area_help")),
        );
    }
    fields.push(Field::expr("manufacture_stock", tr!(app, "manufacture.stock_radial"), &mut c.stock_to_leave, "0 mm"));
    if c.detail {
        fields.push(
            Field::expr("manufacture_stock_axial", tr!(app, "manufacture.stock_axial"), &mut c.stock_axial, "0 mm")
                .with_help(tr!(app, "manufacture.stock_axial_help")),
        );
    }
    host.show(fields)
}

pub(crate) fn option_rows(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    refresh(app, c);
    let directions = [tr!(app, "manufacture.climb"), tr!(app, "manufacture.conventional")];
    let entries = ENTRIES.map(|(_, label, _)| app.tr_by_id(label));
    let angle = c
        .rough
        .data
        .as_ref()
        .and_then(|d| d.as_ref().ok())
        .map_or_else(|| "3°".to_owned(), |d| format!("{}°", (d.entry_angle * 10.0).round() / 10.0));
    let mut fields = Vec::new();
    if !c.detail {
        fields.push(Field::binary("manufacture_direction", tr!(app, "manufacture.direction"), &mut c.conventional, directions));
        let mut moved = false;
        let mut stay = c.rough.stay_down;
        let mut entered = host.show(fields);
        entered |= host.show([
            Field::hint("manufacture_stay_down_label", tr!(app, "manufacture.rough_stay")),
            Field::control(
                "manufacture_stay_down",
                Control::Slider { label: "", value: &mut stay, range: 0.0..=100.0, logarithmic: false, format: pace_label, changed: &mut moved },
            ),
            Field::hint("manufacture_stay_down_hint", tr!(app, "manufacture.rough_stay_hint")),
        ]);
        c.rough.stay_down = stay.round().clamp(0.0, 100.0);
        return entered;
    }
    let (entry, plunge, winds) = (c.rough.entry, c.rough.entry == 4, matches!(c.rough.entry, 0 | 1));
    fields.push(
        Field::choice("manufacture_entry", tr!(app, "manufacture.entry"), &mut c.rough.entry, &entries).with_help(tr!(app, "manufacture.entry_help")),
    );
    if plunge {
        fields.push(Field::warning("manufacture_entry_plunge", tr!(app, "manufacture.entry_plunge_note")));
    } else if entry != 3 {
        fields.push(
            Field::expr("manufacture_entry_angle", tr!(app, "manufacture.entry_angle"), &mut c.rough.entry_angle, &angle)
                .with_help(tr!(app, "manufacture.entry_angle_help")),
        );
    }
    if winds {
        fields.push(
            Field::expr("manufacture_taper", tr!(app, "manufacture.taper"), &mut c.rough.taper, "0°").with_help(tr!(app, "manufacture.taper_help")),
        );
    }
    fields.push(Field::binary("manufacture_direction", tr!(app, "manufacture.direction"), &mut c.conventional, directions));
    fields.push(Field::expr("manufacture_tolerance", tr!(app, "manufacture.tolerance"), &mut c.tolerance, ""));
    let mut moved = false;
    let mut stay = c.rough.stay_down;
    let mut entered = host.show(fields);
    let r = &mut c.rough;
    entered |= host.show([
        Field::hint("manufacture_stay_down_label", tr!(app, "manufacture.rough_stay")),
        Field::control(
            "manufacture_stay_down",
            Control::Slider { label: "", value: &mut stay, range: 0.0..=100.0, logarithmic: false, format: pace_label, changed: &mut moved },
        ),
        Field::hint("manufacture_stay_down_hint", tr!(app, "manufacture.rough_stay_hint")),
        Field::expr("manufacture_link_distance", tr!(app, "manufacture.link_distance"), &mut r.link_distance, "")
            .with_help(tr!(app, "manufacture.link_distance_help")),
        Field::expr("manufacture_link_feed", tr!(app, "manufacture.link_feed"), &mut r.link_feed, "")
            .with_help(tr!(app, "manufacture.link_feed_help")),
    ]);
    r.stay_down = stay.round().clamp(0.0, 100.0);
    entered
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dialogs::Kind;
    use crate::dialogs_manufacture::{commands, for_operation, start};
    use crate::scenario::Harness;
    use cad_geom::det::DetMath;

    /// The window starts on the whole part with everything worked out, makes the operation and opens
    /// again on what was typed; switched to picked faces it measures its depth from them.
    #[test]
    fn manufacture_roughing_window_works_out_its_data_and_edits() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        h.app
            .run("machining.setup", json!({"name":"Top","work_origin":[0,0,10],"stock":{"min":[-2,-2,0],"max":[42,32,11]},"material":"C45"}))
            .unwrap();
        h.app.manufacture.library = vec![json!({"number":7,"kind":"flat_endmill","diameter":10.0,"flute_length":22.0,"flutes":4,
            "presets":[{"name":"C45","material":"c45","cutting_speed":120.0,"feed_per_tooth":0.05}]})];
        let Some((Kind::Manufacture(mut c), inputs)) = start(&h.app, "ui.manufacture.op.rough") else { panic!("no window") };
        assert!(c.on_part() && c.stepdown == "20 mm" && c.rough.step_up == "1 mm" && c.rough.speed.is_empty());
        refresh(&h.app, &mut c);
        let middle = c.rough.data.clone().unwrap().unwrap();
        assert_eq!((middle.catalogue_speed, middle.entry_angle), (Some(120.0), 3.0));
        c.rough.pace = 0.0;
        refresh(&h.app, &mut c);
        assert!((c.rough.data.clone().unwrap().unwrap().speed - 120.0).abs() < 1e-6 && middle.speed > 120.0);
        c.rough.entry_feed_per_tooth = "0,015".into();
        c.rough.entry = 2;
        for (id, params) in commands(&h.app, &c, &inputs).unwrap() {
            h.app.run(&id, params).unwrap();
        }
        let Ok((Kind::Manufacture(again), mut inputs)) = for_operation(&h.app, &c.name) else { panic!("no window") };
        assert!(
            again.on_part()
                && again.rough.pace == 0.0
                && again.rough.entry == 2
                && again.rough.entry_feed_per_tooth == "0.015"
                && again.rough.speed.is_empty()
        );
        let mut faces = again;
        faces.rough.model = false;
        faces.heights.rough_region(false);
        faces.outside = true;
        assert!(commands(&h.app, &faces, &inputs).is_err(), "faces must be picked");
        inputs[0].items.push(crate::dialogs::face_sel_on(&h.app.session, None, cad_values::Vec3::new(20.0, 15.0, 10.0)).unwrap());
        let made = commands(&h.app, &faces, &inputs).unwrap();
        let params = &made.last().unwrap().1;
        assert!(
            params["bottom_from"] == "geometry" && params["region"] == "outside" && params["rest"] == false && params.get("step_up").is_none(),
            "{params}"
        );
    }

    /// The mode is saved with the operation; the bend limit holds the cutter and a limit typed in the
    /// detail mode lets it bend more; an empty depth per pass is the tool's own, not an error.
    #[test]
    fn manufacture_mode_and_bend_limit_are_saved_and_hold_the_cutter() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        h.app
            .run("machining.setup", json!({"name":"Top","work_origin":[0,0,10],"stock":{"min":[-2,-2,0],"max":[42,32,11]},"material":"C45"}))
            .unwrap();
        h.app.manufacture.library =
            vec![json!({"number":7,"kind":"flat_endmill","diameter":10.0,"flute_length":22.0,"overhang":40.0,"tool_material":"carbide","flutes":4,
            "presets":[{"name":"C45","material":"c45","cutting_speed":120.0,"feed_per_tooth":0.05}]})];
        let Some((Kind::Manufacture(mut c), inputs)) = start(&h.app, "ui.manufacture.op.rough") else { panic!("no window") };
        assert!(!c.detail, "a window starts simple");
        c.rough.pace = 100.0;
        c.rough.max_deflection = "0.01".into();
        refresh(&h.app, &mut c);
        let held = c.rough.data.clone().unwrap().unwrap();
        // Ø10 carbide, 40 mm out of the holder, flutes 22 mm, standard depth per pass ap = 20 mm (the window's
        // "20 mm"). The force acts in the middle of the cut, so the cutter bends over
        // L_eff = (L - ap/2).max(D/2).min(L) = 40 - 10 = 30 mm. Core d = 0.8·10 = 8 mm, I = π·8⁴/64 = 64π mm⁴,
        // E = 600000 N/mm²: k = 3·E·I/L_eff³ = 3·600000·64π/27000 = 13404 N/mm, so 0.01 mm allows at most
        // F = 0.01·k = 134.04 N. The planner reports 134.0413 N and 0.0100 mm for this tool, and notes DeflectionAngle and
        // DeflectionFeed: the pace asked for (100 %) wants more than that, so the limit binds.
        assert!((held.deflection_limit - 0.01).abs() < 1e-12 && held.deflection.unwrap() <= 0.01 + 1e-9, "{held:?}");
        let k = 3.0 * 600_000.0 * (std::f64::consts::PI * 8.0_f64.det_powi(4) / 64.0) / 30.0_f64.det_powi(3);
        assert!((k - 13_404.1).abs() < 0.1, "{k}");
        assert!(held.force.unwrap() <= 0.01 * k + 1e-6, "{held:?}");
        // It binds: the cutter really sits at the limit, not far below it (a limit that does not bind proves nothing).
        assert!(held.deflection.unwrap() > 0.0095 && held.force.unwrap() > 0.95 * 0.01 * k, "{held:?}");
        c.rough.max_deflection = "0.5".into();
        refresh(&h.app, &mut c);
        let loose = c.rough.data.clone().unwrap().unwrap();
        assert!(
            (loose.deflection_limit - 0.5).abs() < 1e-12 && loose.angle >= held.angle && loose.force.unwrap() > held.force.unwrap(),
            "{loose:?} {held:?}"
        );
        c.detail = true;
        c.stepdown = String::new();
        for (id, params) in commands(&h.app, &c, &inputs).unwrap() {
            h.app.run(&id, params).unwrap();
        }
        let Ok((Kind::Manufacture(again), _)) = for_operation(&h.app, &c.name) else { panic!("no window") };
        assert!(again.detail && again.rough.max_deflection == "0.5" && !again.stepdown.trim().is_empty(), "{:?}", again.stepdown);
    }
}
