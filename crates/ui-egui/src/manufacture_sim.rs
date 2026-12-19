//! The simulation of the toolpaths of a setup, played on the part in the 3D view: the cutter runs along the
//! path, the ground it has swept is shown under it, and the colour tells how far the feed has been taken down.
//! It reads the ordered points `machining.toolpaths` gives with `sim: true`; no window of its own, only a bar at
//! the bottom of the view.

use egui::{Align2, Color32, Pos2, Stroke, vec2};
use serde_json::json;

use crate::SolveApp;

/// The speed of a rapid move in the simulation (mm/min) when the machine's is not known.
const RAPID: f64 = 5000.0;
/// Most points drawn of one operation in one frame.
const MOST_DRAWN: usize = 6000;

/// One operation as the simulation plays it.
#[derive(Clone, Debug)]
pub(crate) struct SimOp {
    pub name: String,
    /// The cutter's radius (mm).
    pub radius: f64,
    /// `[x, y, z, feed]` in model coordinates; feed 0 is a rapid move.
    pub points: Vec<[f64; 4]>,
    /// The time (s) at which each point is reached, from the start of the whole simulation.
    pub at: Vec<f64>,
    /// The usual cutting feed of the operation (mm/min), the colours' scale: faster moves count as full.
    pub usual: f64,
}

/// A running or paused simulation.
#[derive(Clone, Debug)]
pub(crate) struct Sim {
    pub ops: Vec<SimOp>,
    /// The simulated seconds played so far, and in all.
    pub time: f64,
    pub total: f64,
    pub playing: bool,
    /// How many times faster than the machine it runs.
    pub speed: f64,
}

impl Sim {
    fn build(app: &mut SolveApp, setup: &str) -> Result<Sim, String> {
        let reply = app.run("machining.toolpaths", json!({"setup": setup, "sim": true}))?;
        let mut ops = Vec::new();
        let mut clock = 0.0;
        for op in reply["operations"].as_array().into_iter().flatten() {
            let points: Vec<[f64; 4]> = serde_json::from_value(op["sim"].clone()).unwrap_or_default();
            if points.len() < 2 {
                continue;
            }
            let number = op["tool"].as_u64().unwrap_or(0) as u32;
            let radius = app.session.doc.machining.tool(number).map_or(3.0, |t| t.diameter * 0.5);
            let mut at = Vec::with_capacity(points.len());
            at.push(clock);
            for w in points.windows(2) {
                let len = ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2) + (w[1][2] - w[0][2]).powi(2)).sqrt();
                let feed = if w[1][3] > 0.0 { w[1][3] } else { RAPID };
                clock += len / feed * 60.0;
                at.push(clock);
            }
            let usual = usual_feed(&points);
            ops.push(SimOp { name: op["name"].as_str().unwrap_or_default().to_owned(), radius, points, at, usual });
        }
        if ops.is_empty() {
            return Err("no toolpath".into());
        }
        Ok(Sim { ops, time: 0.0, total: clock.max(1e-6), playing: true, speed: 20.0 })
    }

    /// How many points of `op` have been reached, and where the cutter stands between the last of them and the next.
    fn reached(&self, op: &SimOp) -> (usize, Option<[f64; 3]>) {
        let n = op.at.partition_point(|t| *t <= self.time);
        if n == 0 {
            return (0, None);
        }
        if n >= op.points.len() {
            let p = op.points[op.points.len() - 1];
            return (n, Some([p[0], p[1], p[2]]));
        }
        let (a, b) = (op.points[n - 1], op.points[n]);
        let span = (op.at[n] - op.at[n - 1]).max(1e-9);
        let f = ((self.time - op.at[n - 1]) / span).clamp(0.0, 1.0);
        (n, Some([a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f]))
    }

    /// Where the cutter stands now, and the operation it is in.
    fn cutter(&self) -> Option<(&SimOp, [f64; 3])> {
        let op = self.ops.iter().rev().find(|op| op.at.first().is_some_and(|t| *t <= self.time)).or(self.ops.first())?;
        self.reached(op).1.map(|p| (op, p))
    }
}

/// The feed most of the level cutting runs at, by length: links are faster and plunges slower, but neither is
/// what the cutting is measured against.
fn usual_feed(points: &[[f64; 4]]) -> f64 {
    let mut level: Vec<(f64, f64)> = points
        .windows(2)
        .filter(|w| w[1][3] > 0.0 && (w[1][2] - w[0][2]).abs() < 1e-6)
        .map(|w| (w[1][3], (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])))
        .collect();
    level.sort_by(|a, b| a.0.total_cmp(&b.0));
    let half = level.iter().map(|(_, len)| len).sum::<f64>() * 0.5;
    let mut run = 0.0;
    for (feed, len) in &level {
        run += len;
        if run >= half {
            return feed.max(1.0);
        }
    }
    1.0
}

fn clock_text(seconds: f64) -> String {
    let s = seconds.max(0.0).round() as u64;
    format!("{}:{:02}", s / 60, s % 60)
}

/// The bar at the bottom of the view: start, or play/pause, the position and the speed.
pub(crate) fn bar(app: &mut SolveApp, ctx: &egui::Context) {
    let t = solidcraft_theme::Tokens::get();
    let tr = |app: &SolveApp, id: &'static str| app.tr_by_id(id).to_owned();
    let (start_text, play_text, pause_text, close_text, speed_text) = (
        tr(app, "manufacture.sim_start"),
        tr(app, "manufacture.sim_play"),
        tr(app, "manufacture.sim_pause"),
        tr(app, "manufacture.sim_close"),
        tr(app, "manufacture.sim_speed"),
    );
    let mut action = None;
    egui::Area::new(egui::Id::new("manufacture_sim_bar")).anchor(Align2::CENTER_BOTTOM, vec2(0.0, -14.0)).show(ctx, |ui| {
        egui::Frame::popup(ui.style()).show(ui, |ui| {
            ui.horizontal(|ui| match &mut app.manufacture.sim {
                None => {
                    if ui.button(&start_text).clicked() {
                        action = Some(0);
                    }
                }
                Some(sim) => {
                    if ui.button(if sim.playing { &pause_text } else { &play_text }).clicked() {
                        if !sim.playing && sim.time >= sim.total {
                            sim.time = 0.0;
                        }
                        sim.playing = !sim.playing;
                    }
                    ui.add(egui::Slider::new(&mut sim.time, 0.0..=sim.total).show_value(false).trailing_fill(true));
                    ui.label(format!("{} / {}", clock_text(sim.time), clock_text(sim.total)));
                    ui.add(egui::DragValue::new(&mut sim.speed).range(1.0..=2000.0).speed(1.0).prefix(format!("{speed_text} ")).suffix("×"));
                    if let Some((op, _)) = sim.cutter() {
                        ui.colored_label(t.form_ink, op.name.clone());
                    }
                    if ui.button(&close_text).clicked() {
                        action = Some(1);
                    }
                }
            });
        });
    });
    match action {
        Some(0) => {
            let setup = app.manufacture.picked.as_ref().map(|(s, _)| s.clone()).or_else(|| app.session.doc.machining.setups.first().map(|s| s.name.clone()));
            if let Some(setup) = setup {
                match Sim::build(app, &setup) {
                    Ok(sim) => app.manufacture.sim = Some(sim),
                    Err(error) => app.set_status(error, true),
                }
            }
        }
        Some(_) => app.manufacture.sim = None,
        None => {}
    }
    if let Some(sim) = &mut app.manufacture.sim
        && sim.playing
    {
        let dt = f64::from(ctx.input(|i| i.stable_dt)).min(0.1);
        sim.time += dt * sim.speed;
        if sim.time >= sim.total {
            sim.time = sim.total;
            sim.playing = false;
        }
        ctx.request_repaint();
    }
}

/// Draw what the cutter has done so far and the cutter itself over the model.
pub(crate) fn paint(app: &SolveApp, painter: &egui::Painter, proj: &crate::viewport::Proj) {
    let Some(sim) = &app.manufacture.sim else { return };
    let t = solidcraft_theme::Tokens::get();
    let mut now: Option<(Pos2, f32, [f64; 3])> = None;
    for op in &sim.ops {
        let (n, here) = sim.reached(op);
        if n == 0 {
            continue;
        }
        let stride = n.div_ceil(MOST_DRAWN).max(1);
        // The pixel size of a millimetre where the cutter is, for the width of what it has swept.
        let per_mm = |p: [f64; 3]| -> f32 {
            match (proj.on_screen_at(p), proj.on_screen_at([p[0] + 1.0, p[1], p[2]])) {
                (Some(a), Some(b)) => a.distance(b).max(0.05),
                _ => 1.0,
            }
        };
        let scale = here.map_or(1.0, per_mm);
        let width = (2.0 * op.radius as f32 * scale).clamp(1.0, 400.0);
        let mut run: Vec<(Pos2, f64)> = Vec::new();
        let flush = |run: &mut Vec<(Pos2, f64)>| {
            if run.len() >= 2 {
                let points: Vec<Pos2> = run.iter().map(|(p, _)| *p).collect();
                // The swept ground, then the centre line coloured by how far the feed is from the fastest.
                painter.add(egui::Shape::line(points.clone(), Stroke::new(width, Color32::from_rgba_unmultiplied(t.accent.r(), t.accent.g(), t.accent.b(), 60))));
                for pair in run.windows(2) {
                    let slow = (1.0 - pair[1].1 / op.usual).clamp(0.0, 1.0) as f32;
                    let colour = lerp(t.accent, t.warning, slow);
                    painter.line_segment([pair[0].0, pair[1].0], Stroke::new(1.4, colour));
                }
            }
            run.clear();
        };
        for (i, p) in op.points.iter().enumerate().take(n) {
            let last = i + 1 == n;
            // Never leave out a point where rapid and feed change over: two cuts would be joined across a rapid.
            let turn = op.points.get(i + 1).is_some_and(|q| (q[3] > 0.0) != (p[3] > 0.0)) || (i > 0 && (op.points[i - 1][3] > 0.0) != (p[3] > 0.0));
            if i % stride != 0 && !last && !turn {
                continue;
            }
            let Some(s) = proj.on_screen_at([p[0], p[1], p[2]]) else {
                flush(&mut run);
                continue;
            };
            if p[3] > 0.0 {
                run.push((s, p[3]));
            } else {
                flush(&mut run);
            }
        }
        if let Some(h) = here
            && let Some(s) = proj.on_screen_at(h)
        {
            if op.at.last().is_none_or(|end| sim.time < *end) || now.is_none() {
                now = Some((s, op.radius as f32 * scale, h));
            }
            if let Some(last) = run.last() {
                run.push((s, last.1));
            }
        }
        flush(&mut run);
    }
    if let Some((s, radius, _)) = now {
        painter.circle_stroke(s, radius.max(3.0), Stroke::new(2.0, t.sel_edge));
        painter.circle_filled(s, 2.5, t.sel_edge);
    }
}

fn lerp(a: Color32, b: Color32, f: f32) -> Color32 {
    let mix = |x: u8, y: u8| (f32::from(x) + (f32::from(y) - f32::from(x)) * f).round() as u8;
    Color32::from_rgb(mix(a.r(), b.r()), mix(a.g(), b.g()), mix(a.b(), b.b()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario::Harness;

    /// The simulation of a roughing operation has its time, the cutter's size and a place for the cutter.
    #[test]
    fn manufacture_simulation_plays_the_toolpath() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        h.app.run("machining.tool.define", json!({"number":1,"diameter":10,"flute_length":22,"flutes":4,"cutting_speed":120,"feed_per_tooth":0.05})).unwrap();
        h.app.run("machining.setup", json!({"name":"Top","stock":{"min":[-5,-5,0],"max":[45,35,11]},"material":"C45"})).unwrap();
        h.app.run("machining.op.rough", json!({"setup":"Top","name":"R","tool":1,"stepdown":20,"top_from":"stock_top","retract_from":"stock_top","clearance_from":"stock_top","bottom_from":"model_bottom","bottom":0})).unwrap();
        let mut sim = Sim::build(&mut h.app, "Top").unwrap();
        assert!(sim.total > 1.0 && sim.ops.len() == 1 && (sim.ops[0].radius - 5.0).abs() < 1e-9);
        assert!(sim.ops[0].usual > 1.0);
        sim.time = 0.5 * sim.total;
        assert!(sim.cutter().is_some());
    }

    /// Fast links and slow plunges do not set the colour scale.
    #[test]
    fn manufacture_simulation_colours_against_the_cutting_feed() {
        let points = [[0.0, 0.0, 0.0, 0.0], [100.0, 0.0, 0.0, 600.0], [120.0, 0.0, 0.0, 1800.0], [120.0, 0.0, -5.0, 100.0]];
        assert_eq!(usual_feed(&points), 600.0);
    }
}
