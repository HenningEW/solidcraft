//! The simulation of the toolpaths of a setup, played on the part in the 3D view: the cutter runs along the
//! path, the ground it has swept is shown under it, and the colour tells how far the feed has been taken down.
//! The path is coloured by feed class (see [`FeedClass`]) and can show the points that are one program line each.
//! It reads the ordered points `machining.toolpaths` gives with `sim: true`; started by the ribbon's Simulate button; no window of its own, only a bar
//! at the bottom of the view while it runs.

use egui::{Align2, Color32, Pos2, Stroke, vec2};
use serde_json::json;

use crate::SolveApp;
use crate::manufacture_material as mat;
use crate::ui_kit::{self, BackingTooltipExt as _};
use cad_geom::det::DetMath;

/// The spindle speed a turning feed (mm/rev) is shown at (rev/min): display only.
const TURN_NOMINAL_RPM: f64 = 1000.0;
/// The speed of a rapid move in the simulation (mm/min) when the machine's is not known.
const RAPID: f64 = 5000.0;
/// The newest moves, drawn bright; older ones stay as a faint trace.
const TRAIL: usize = 250;
/// Most cells across the ground the cutter has swept.
const MOST_CELLS: f64 = 512.0;

/// Most point markers drawn in one frame; above it only every n-th is drawn and the bar says so.
const MOST_MARKS: usize = 20_000;
/// A feed within this share below the usual cutting feed still counts as the usual one (and as much above it).
const FEED_BAND: f64 = 0.1;
/// Most feed values the legend lists; the rest are summed up as "other".
const MOST_LEGEND_FEEDS: usize = 6;

/// What a drawn move is, told from its feed `f` against the operation's usual cutting feed `u`:
/// a rapid has no feed; a move that goes down and is slower than `0.9 u` is entry (plunge, ramp, helix);
/// any other move slower than `0.9 u` is reduced (full slot, corner slow-down, retract at feed);
/// `0.9 u` to `1.1 u` is the normal cutting feed; faster than `1.1 u` is a link at connection feed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum FeedClass {
    Rapid,
    Entry,
    Reduced,
    Normal,
    Link,
}

impl FeedClass {
    const ALL: [FeedClass; 5] = [FeedClass::Rapid, FeedClass::Entry, FeedClass::Reduced, FeedClass::Normal, FeedClass::Link];

    /// The class of the move from `a` to `b` (points `[x, y, z, feed]`) in an operation whose usual feed is `usual`.
    pub(crate) fn of(a: &[f64; 4], b: &[f64; 4], usual: f64) -> FeedClass {
        if b[3] <= 0.0 {
            return FeedClass::Rapid;
        }
        let u = usual.max(1.0);
        if b[3] < u * (1.0 - FEED_BAND) {
            if b[2] < a[2] - 1e-6 { FeedClass::Entry } else { FeedClass::Reduced }
        } else if b[3] > u * (1.0 + FEED_BAND) {
            FeedClass::Link
        } else {
            FeedClass::Normal
        }
    }

    /// The colours come from theme tokens and differ in hue and lightness, so they stay apart for the common
    /// kinds of colour blindness: blue, orange, magenta and a neutral ink; rapids are grey and dashed.
    fn colour(self, t: &solidcraft_theme::Tokens) -> Color32 {
        match self {
            FeedClass::Rapid => t.text_dim,
            FeedClass::Entry => t.principal_axis_1,
            FeedClass::Reduced => t.warning,
            FeedClass::Normal => t.accent,
            FeedClass::Link => t.text,
        }
    }

    fn label_id(self) -> &'static str {
        match self {
            FeedClass::Rapid => "manufacture.sim_class_rapid",
            FeedClass::Entry => "manufacture.sim_class_entry",
            FeedClass::Reduced => "manufacture.sim_class_reduced",
            FeedClass::Normal => "manufacture.sim_class_normal",
            FeedClass::Link => "manufacture.sim_class_link",
        }
    }
}

/// One operation as the simulation plays it.
#[derive(Clone, Debug)]
pub(crate) struct SimOp {
    pub name: String,
    /// The cutter's radius (mm).
    pub radius: f64,
    /// How long the cutting edge is (mm), as far as the cutter is drawn.
    pub length: f64,
    /// The cutter's axis from the tip toward the holder in model coordinates: `(0, 0, 1)` upright, tilted for a 3+2 operation.
    pub axis: [f64; 3],
    /// `[x, y, z, feed]` in model coordinates; feed 0 is a rapid move.
    pub points: Vec<[f64; 4]>,
    /// The time (s) at which each point is reached, from the start of the whole simulation.
    pub at: Vec<f64>,
    /// The usual cutting feed of the operation (mm/min), the colours' scale: faster moves count as full.
    pub usual: f64,
    /// Indices into `points` of the points that end a program line (an arc is one line, its chords are not marked).
    pub marks: Vec<usize>,
    /// The program lines of motion of the whole operation (also those past the points the view was given).
    pub lines: usize,
    /// A turning tool's outline from `machining.turn.simulate`, drawn in place of the milling cutter.
    pub outline: Option<TurnOutline>,
}

/// The insert and its holder as offsets `[dr, dz]` from the programmed point, with the work X and Z axes in the model.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct TurnOutline {
    pub x: [f64; 3],
    pub z: [f64; 3],
    pub body: Vec<[f64; 2]>,
    pub holder: Vec<[f64; 2]>,
}

/// The outline of operation `name` in a `machining.turn.simulate` reply.
fn turn_outline(reply: &serde_json::Value, name: &str, frame: &mat::Frame) -> Option<TurnOutline> {
    let op = reply["operations"].as_array()?.iter().find(|o| o["name"] == name)?;
    let list = |v: &serde_json::Value| -> Vec<[f64; 2]> { serde_json::from_value::<Vec<[f64; 2]>>(v.clone()).unwrap_or_default() };
    let body = list(&op["cutter"]["body"]);
    (body.len() >= 3).then(|| TurnOutline { x: frame.x, z: frame.z, body, holder: list(&op["cutter"]["holder"]) })
}

/// A running or paused simulation.
#[derive(Debug)]
pub(crate) struct Sim {
    pub ops: Vec<SimOp>,
    /// The simulated seconds played so far, and in all.
    pub time: f64,
    pub total: f64,
    pub playing: bool,
    /// How many times faster than the machine it runs.
    pub speed: f64,
    /// What has been swept so far, seen from above; `None` where the tool's axis is not the model's Z.
    pub ground: Option<Ground>,
    /// Whether the points that are one program line each are drawn.
    pub points: bool,
    /// Per feed class, the distinct feeds (mm/min, rounded) of the shown operations that the legend lists.
    pub legend: Vec<(FeedClass, Vec<i64>)>,
    /// How many feed values did not fit into the legend.
    pub legend_other: usize,
    /// The stock minus what the cutter has taken, run beside the window; `None` without a stock in the setup.
    pub material: Option<mat::Material>,
    /// The names of the operations of the material's plan, in its order (for the progress window).
    pub plan_names: Vec<String>,
    /// When the simulation was set up ([`crate::now_ms`]): the material's run is timed from here.
    pub started: f64,
}

/// The toolpaths of a simulation being planned beside the window thread, while they are.
pub(crate) struct Job {
    setup: String,
    revision: u64,
    started: f64,
    done: std::sync::mpsc::Receiver<Vec<Result<serde_json::Value, String>>>,
    progress: std::sync::Arc<solidcraft_engine::doc::progress::Progress>,
}

impl Job {
    /// What the planning is on, and how long it has run (seconds).
    pub(crate) fn state(&self) -> (Option<solidcraft_engine::doc::progress::Phase>, f64) {
        (self.progress.phase(), ((crate::now_ms() - self.started) / 1000.0).max(0.0))
    }
}

impl Drop for Job {
    /// Closing the card, a newer design or leaving stops the planning nobody waits for.
    fn drop(&mut self) {
        self.progress.cancel();
    }
}

/// Starts the planning of `setup`'s simulation on a copy of the session. False where it cannot run beside the window
/// (no threads, or the app plans on its own thread); the caller then builds the simulation at once.
#[cfg(not(target_arch = "wasm32"))]
fn start_job(app: &mut SolveApp, setup: &str) -> bool {
    if app.apply_off_thread.is_none() {
        return false;
    }
    let lathe = app.session.doc.machining.setup(setup).is_some_and(|s| s.operations.iter().any(|o| o.is_turning()));
    let mut commands = vec![("machining.toolpaths".to_owned(), json!({"setup": setup, "sim": true}))];
    if lathe {
        commands.push(("machining.turn.simulate".to_owned(), json!({"setup": setup, "steps": true, "max_runs": 300})));
    }
    let ahead = app.session.ahead();
    let (tx, rx) = std::sync::mpsc::channel();
    let progress = std::sync::Arc::new(solidcraft_engine::doc::progress::Progress::default());
    let watching = progress.clone();
    let spawned = std::thread::Builder::new().name("simulation".into()).spawn(move || {
        let replies = solidcraft_engine::doc::progress::watch(watching, || ahead.replies(&commands));
        let _ = tx.send(replies.into_iter().map(|r| r.map_err(|e| e.to_string())).collect());
    });
    if spawned.is_err() {
        return false;
    }
    app.manufacture.sim_job = Some(Job { setup: setup.to_owned(), revision: app.session.revision, started: crate::now_ms(), done: rx, progress });
    true
}

#[cfg(target_arch = "wasm32")]
fn start_job(_app: &mut SolveApp, _setup: &str) -> bool {
    false
}

/// Takes the planned simulation in when it is done; a newer design drops it. Call once a frame.
pub(crate) fn poll_job(app: &mut SolveApp, ctx: &egui::Context) {
    let Some(job) = app.manufacture.sim_job.as_ref() else { return };
    if job.revision != app.session.revision {
        app.manufacture.sim_job = None;
        return;
    }
    match job.done.try_recv() {
        Ok(mut replies) => {
            let Some(job) = app.manufacture.sim_job.take() else { return };
            let turn = if replies.len() > 1 { replies.pop() } else { None };
            match replies.pop() {
                Some(Ok(reply)) => match Sim::assemble(app, &job.setup, reply, turn) {
                    Ok(sim) => app.manufacture.sim = Some(sim),
                    Err(error) => app.set_status(error, true),
                },
                Some(Err(error)) => app.set_status(error, true),
                None => {}
            }
            ctx.request_repaint();
        }
        Err(std::sync::mpsc::TryRecvError::Empty) => ctx.request_repaint_after(std::time::Duration::from_millis(100)),
        Err(std::sync::mpsc::TryRecvError::Disconnected) => app.manufacture.sim_job = None,
    }
}

/// The height the cutter has cleared each cell of the ground down to.
#[derive(Clone, Debug)]
pub(crate) struct Ground {
    low: [f64; 2],
    pub cell: f64,
    nx: usize,
    ny: usize,
    /// Lowest height cut per cell, row by row; infinite where nothing has been.
    pub height: Vec<f32>,
    /// The lowest and highest height of any cutting move, the colours' scale.
    span: [f64; 2],
    /// Per operation, how many of its moves are in the picture.
    done: Vec<usize>,
}

impl Ground {
    fn new(ops: &[SimOp]) -> Option<Ground> {
        let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        let mut radius = f64::INFINITY;
        for op in ops {
            radius = radius.min(op.radius);
            for p in op.points.iter().filter(|p| p[3] > 0.0) {
                for i in 0..3 {
                    let r = if i < 2 { op.radius } else { 0.0 };
                    low[i] = low[i].min(p[i] - r);
                    high[i] = high[i].max(p[i] + r);
                }
            }
        }
        let (w, h) = (high[0] - low[0], high[1] - low[1]);
        if !(w > 0.0 && h > 0.0 && w.is_finite() && h.is_finite()) {
            return None;
        }
        let cell = (w.max(h) / MOST_CELLS).max(radius / 20.0).max(0.05);
        let (nx, ny) = ((w / cell).ceil() as usize + 1, (h / cell).ceil() as usize + 1);
        if nx.saturating_mul(ny) > 1_000_000 {
            return None;
        }
        Some(Ground { low: [low[0], low[1]], cell, nx, ny, height: vec![f32::INFINITY; nx * ny], span: [low[2], high[2]], done: vec![0; ops.len()] })
    }

    /// The cutter of radius `r` goes from `a` to `b`: every cell under it is down to the height it had there.
    fn sweep(&mut self, a: [f64; 4], b: [f64; 4], r: f64) {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let len2 = dx * dx + dy * dy;
        let index = |v: f64, low: f64, n: usize| (((v - low) / self.cell).floor().max(0.0) as usize).min(n - 1);
        let (x0, x1) = (index(a[0].min(b[0]) - r, self.low[0], self.nx), index(a[0].max(b[0]) + r, self.low[0], self.nx));
        let (y0, y1) = (index(a[1].min(b[1]) - r, self.low[1], self.ny), index(a[1].max(b[1]) + r, self.low[1], self.ny));
        for j in y0..=y1 {
            let y = self.low[1] + (j as f64 + 0.5) * self.cell;
            for i in x0..=x1 {
                let x = self.low[0] + (i as f64 + 0.5) * self.cell;
                let f = if len2 > 1e-12 { (((x - a[0]) * dx + (y - a[1]) * dy) / len2).clamp(0.0, 1.0) } else { 1.0 };
                if (x - a[0] - dx * f).det_hypot(y - a[1] - dy * f) <= r {
                    // Straight down, the whole disc is at the lower end.
                    let z = if len2 > 1e-12 { a[2] + (b[2] - a[2]) * f } else { a[2].min(b[2]) };
                    if let Some(h) = self.height.get_mut(j * self.nx + i) {
                        *h = h.min(z as f32);
                    }
                }
            }
        }
    }
}

impl Sim {
    fn build(app: &mut SolveApp, setup: &str) -> Result<Sim, String> {
        let reply = app.run("machining.toolpaths", json!({"setup": setup, "sim": true}))?;
        Sim::assemble(app, setup, reply, None)
    }

    /// The simulation of `setup` from its `machining.toolpaths` `reply` (with `sim`) and, for a lathe, the reply of
    /// `machining.turn.simulate` when it was run beside the window; without it that is run here.
    fn assemble(app: &mut SolveApp, setup: &str, reply: serde_json::Value, turn: Option<Result<serde_json::Value, String>>) -> Result<Sim, String> {
        let mut ops = Vec::new();
        let mut clock = 0.0;
        let hidden = crate::manufacture::hidden_ops(app, setup);
        // A lathe's stock comes from the setup's stock spec (a cylinder), not from a box: the frame alone is what it needs.
        let lathe_setup = app.session.doc.machining.setup(setup).is_some_and(|s| s.operations.iter().any(|o| o.is_turning()));
        let inputs = material_inputs(&reply).or_else(|| if lathe_setup { material_frame(&reply).map(|f| (f, ([0.0; 3], [0.0; 3]))) } else { None });
        let mut plan_ops: Vec<mat::PlanOp> = Vec::new();
        let mut plan_names: Vec<String> = Vec::new();
        let mut plan_times: Vec<Vec<f64>> = Vec::new();
        let mut incomplete = false;
        // A lathe setup: the material is the rotation body of `machining.turn.simulate`, not the dexel grid of a mill.
        let lathe = lathe_setup;
        let mut turn_ops: Vec<(String, Vec<[f64; 4]>)> = Vec::new();
        let mut turn_times: Vec<Vec<f64>> = Vec::new();
        for op in reply["operations"].as_array().into_iter().flatten() {
            let name = op["name"].as_str().unwrap_or_default().to_owned();
            let is_hidden = hidden.contains(&name);
            let mut points: Vec<[f64; 4]> = serde_json::from_value(op["sim"].clone()).unwrap_or_default();
            if lathe {
                // A turning feed is mm per revolution: shown as mm/min at a nominal 1000 rev/min (the time comes from the plan).
                for p in &mut points {
                    p[3] *= TURN_NOMINAL_RPM;
                }
            }
            if points.len() < 2 {
                // An operation that could not be planned leaves its work undone in the material.
                incomplete |= op["error"].is_string();
                continue;
            }
            incomplete |= op["sim_truncated"].as_bool().unwrap_or(false);
            let number = op["tool"].as_u64().unwrap_or(0) as u32;
            let tool = app.session.doc.machining.tool(number).cloned();
            let radius = tool.as_ref().map_or(3.0, |t| t.diameter * 0.5);
            let length = tool.as_ref().map_or(3.0 * radius, |t| t.flute_length);
            let marks: Vec<usize> = serde_json::from_value(op["marks"].clone()).unwrap_or_default();
            let marks: Vec<usize> = marks.into_iter().filter(|&i| i < points.len()).collect();
            let mut at = Vec::with_capacity(points.len());
            // The cutter's axis in the model: upright unless the operation is tilted (3+2), drawn even when it cannot be simulated.
            let work_axis = tool_axis(&op["tilt"]["tool_axis"]);
            let axis = match (op["tilt"].is_null(), material_frame(&reply)) {
                (false, Some(f)) => [0, 1, 2].map(|i| f.x[i] * work_axis[0] + f.y[i] * work_axis[1] + f.z[i] * work_axis[2]),
                _ => [0.0, 0.0, 1.0],
            };
            if is_hidden {
                // A hidden operation still cuts, in its place in the program, without taking time.
                at.resize(points.len(), clock);
            } else if lathe {
                // The plan's own time (feeds are per revolution), spread over the path by its length.
                let seconds = op["total_minutes"].as_f64().unwrap_or(0.0).max(0.0) * 60.0;
                let mut lengths = vec![0.0];
                for w in points.windows(2) {
                    let d = ((w[1][0] - w[0][0]).det_powi(2) + (w[1][1] - w[0][1]).det_powi(2) + (w[1][2] - w[0][2]).det_powi(2)).sqrt();
                    lengths.push(lengths.last().copied().unwrap_or(0.0) + d);
                }
                let all = lengths.last().copied().unwrap_or(0.0).max(1e-9);
                at.extend(lengths.iter().map(|l| clock + seconds * l / all));
                clock += seconds;
            } else {
                at.push(clock);
                for w in points.windows(2) {
                    let len = ((w[1][0] - w[0][0]).det_powi(2) + (w[1][1] - w[0][1]).det_powi(2) + (w[1][2] - w[0][2]).det_powi(2)).sqrt();
                    let feed = if w[1][3] > 0.0 { w[1][3] } else { RAPID };
                    clock += len / feed * 60.0;
                    at.push(clock);
                }
            }
            if lathe {
                if let Some((frame, _)) = &inputs {
                    let work = points.iter().map(|p| {
                        let w = frame.to_work([p[0], p[1], p[2]]);
                        [w[0], w[1], w[2], p[3]]
                    });
                    turn_ops.push((name.clone(), work.collect()));
                    turn_times.push(at.clone());
                } else {
                    incomplete = true;
                }
            } else if let (Some((frame, _)), Some(tool)) = (&inputs, tool) {
                // A tilted (3+2) operation cuts with its tilted tool axis (setup coordinates, as the points are in work coordinates).
                let work = points.iter().map(|p| {
                    let w = frame.to_work([p[0], p[1], p[2]]);
                    [w[0], w[1], w[2], p[3]]
                });
                plan_names.push(name.clone());
                plan_ops.push(mat::PlanOp { tool, points: work.collect(), marks: marks.clone(), axis: work_axis });
                plan_times.push(at.clone());
            } else {
                incomplete = true;
            }
            if is_hidden {
                continue;
            }
            let usual = usual_feed(&points);
            let lines = op["lines"].as_u64().map_or(marks.len(), |n| n as usize);
            ops.push(SimOp { name, radius, length, axis, points, at, usual, marks, lines, outline: None });
        }
        if ops.is_empty() {
            return Err("no toolpath".into());
        }
        let upright = crate::manufacture::upright(app);
        let ground = if upright && !lathe { Ground::new(&ops) } else { None };
        let (legend, legend_other) = legend_of(&ops);
        let turn_reply = match (&inputs, lathe && !turn_ops.is_empty()) {
            (Some(_), true) => match turn {
                Some(done) => done.ok(),
                None => app.run("machining.turn.simulate", json!({"setup": setup, "steps": true, "max_runs": 300})).ok(),
            },
            _ => None,
        };
        if let (Some(r), Some((frame, _))) = (&turn_reply, &inputs) {
            for op in &mut ops {
                op.outline = turn_outline(r, &op.name, frame);
            }
        }
        let turned = match (&inputs, &turn_reply) {
            (Some((frame, _)), Some(r)) => crate::manufacture_turn::material(r, *frame, &turn_ops, turn_times, incomplete),
            _ => None,
        };
        let material = if lathe {
            turned
        } else {
            inputs.filter(|_| !plan_ops.is_empty()).map(|(frame, stock)| {
                let smallest = plan_ops.iter().map(|op| op.tool.diameter).fold(f64::INFINITY, f64::min);
                let cell = mat::cell_for(smallest, [stock.1[0] - stock.0[0], stock.1[1] - stock.0[1]]);
                let model = part_triangles(app, setup, &frame);
                mat::Material::new(mat::Plan { frame, stock, cell, ops: plan_ops, model }, plan_times, incomplete)
            })
        };
        Ok(Sim {
            ops,
            time: 0.0,
            total: clock.max(1e-6),
            playing: true,
            speed: 8.0,
            ground,
            points: false,
            legend,
            legend_other,
            material,
            plan_names,
            started: crate::now_ms(),
        })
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

    /// Bring the swept ground to the present moment; going back starts it over.
    pub(crate) fn update_ground(&mut self) {
        let counts: Vec<usize> = self.ops.iter().map(|op| op.at.partition_point(|t| *t <= self.time)).collect();
        let Some(ground) = &mut self.ground else { return };
        if ground.done.iter().zip(&counts).any(|(done, now)| now < done) {
            ground.height.fill(f32::INFINITY);
            ground.done.fill(0);
        }
        for (k, (op, &now)) in self.ops.iter().zip(&counts).enumerate() {
            let from = ground.done.get(k).copied().unwrap_or(0).max(1);
            for i in from..now {
                if let (Some(a), Some(b)) = (op.points.get(i - 1), op.points.get(i))
                    && b[3] > 0.0
                {
                    ground.sweep(*a, *b, op.radius);
                }
            }
            if let Some(done) = ground.done.get_mut(k) {
                *done = now;
            }
        }
    }

    /// The program line nearest to the cutter: its number in the operation (1-based), the operation's lines and the
    /// point `[x, y, z]`. Of the last line reached and the next one, the one closer to the cutter.
    fn nearest_line(&self) -> Option<(usize, usize, [f64; 3])> {
        let (op, at) = self.cutter()?;
        let k = marks_reached(self, op);
        let dist = |m: usize| {
            op.points.get(m).map_or(f64::INFINITY, |p| (p[0] - at[0]).det_powi(2) + (p[1] - at[1]).det_powi(2) + (p[2] - at[2]).det_powi(2))
        };
        let pick = match (k.checked_sub(1), op.marks.get(k)) {
            (Some(before), Some(&after)) => {
                if dist(op.marks[before]) <= dist(after) {
                    before
                } else {
                    k
                }
            }
            (Some(before), None) => before,
            (None, Some(_)) => k,
            (None, None) => return None,
        };
        let p = op.points.get(*op.marks.get(pick)?)?;
        Some((pick + 1, op.lines, [p[0], p[1], p[2]]))
    }

    /// Where the cutter stands now, and the operation it is in.
    fn cutter(&self) -> Option<(&SimOp, [f64; 3])> {
        let op = self.ops.iter().rev().find(|op| op.at.first().is_some_and(|t| *t <= self.time)).or(self.ops.first())?;
        self.reached(op).1.map(|p| (op, p))
    }
}

/// The unit tool axis of an operation's `tilt` (setup coordinates); upright when it has none or it is not a direction.
fn tool_axis(v: &serde_json::Value) -> [f64; 3] {
    let up = [0.0, 0.0, 1.0];
    let Ok(a) = serde_json::from_value::<[f64; 3]>(v.clone()) else { return up };
    let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    if a.iter().all(|x| x.is_finite()) && l > 1e-9 { a.map(|x| x / l) } else { up }
}

/// The work frame and the stock box (work coordinates) of a `machining.toolpaths` reply with `sim`.
fn material_frame(reply: &serde_json::Value) -> Option<mat::Frame> {
    let v3 = |v: &serde_json::Value| serde_json::from_value::<[f64; 3]>(v.clone()).ok().filter(|a| a.iter().all(|x| x.is_finite()));
    let frame = &reply["frame"];
    Some(mat::Frame { o: v3(&frame["o"])?, x: v3(&frame["x"])?, y: v3(&frame["y"])?, z: v3(&frame["z"])? })
}

fn material_inputs(reply: &serde_json::Value) -> Option<(mat::Frame, ([f64; 3], [f64; 3]))> {
    let v3 = |v: &serde_json::Value| serde_json::from_value::<[f64; 3]>(v.clone()).ok().filter(|a| a.iter().all(|x| x.is_finite()));
    let frame = &reply["frame"];
    let frame = mat::Frame { o: v3(&frame["o"])?, x: v3(&frame["x"])?, y: v3(&frame["y"])?, z: v3(&frame["z"])? };
    let stock = (v3(&reply["stock"]["min"])?, v3(&reply["stock"]["max"])?);
    Some((frame, stock))
}

/// The display triangles of the setup's part (the bodies it names, else all) in work coordinates.
fn part_triangles(app: &SolveApp, setup: &str, frame: &mat::Frame) -> Vec<[[f64; 3]; 3]> {
    let named: Vec<String> = app.session.doc.machining.setup(setup).map(|s| s.model_bodies.clone()).unwrap_or_default();
    let world = crate::open_meshing::session_world(&app.session);
    let mut out = Vec::new();
    for body in world.bodies.iter().filter(|b| named.is_empty() || named.contains(&b.name)) {
        let mesh = body.mesh();
        let at = |i: u32| mesh.positions.get(i as usize).map(|p| frame.to_work([p.x, p.y, p.z]));
        for t in &mesh.triangles {
            if let (Some(a), Some(b), Some(c)) = (at(t[0]), at(t[1]), at(t[2])) {
                out.push([a, b, c]);
            }
        }
    }
    out
}

/// The feed most of the level cutting runs at, by length: links are faster and plunges slower, but neither is
/// what the cutting is measured against.
fn usual_feed(points: &[[f64; 4]]) -> f64 {
    let mut level: Vec<(f64, f64)> = points
        .windows(2)
        .filter(|w| w[1][3] > 0.0 && (w[1][2] - w[0][2]).abs() < 1e-6)
        .map(|w| (w[1][3], (w[1][0] - w[0][0]).det_hypot(w[1][1] - w[0][1])))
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

/// The classes present in the operations with their distinct feeds, at most [`MOST_LEGEND_FEEDS`] values in all
/// (slowest first, class by class); the number of values left out.
fn legend_of(ops: &[SimOp]) -> (Vec<(FeedClass, Vec<i64>)>, usize) {
    let mut seen: std::collections::BTreeMap<FeedClass, std::collections::BTreeSet<i64>> = std::collections::BTreeMap::new();
    for op in ops {
        for w in op.points.windows(2) {
            let class = FeedClass::of(&w[0], &w[1], op.usual);
            let feeds = seen.entry(class).or_default();
            if class != FeedClass::Rapid {
                feeds.insert(w[1][3].round() as i64);
            }
        }
    }
    let (mut room, mut other) = (MOST_LEGEND_FEEDS, 0);
    let mut out = Vec::new();
    for class in FeedClass::ALL {
        let Some(feeds) = seen.get(&class) else { continue };
        let mut shown = Vec::new();
        for &f in feeds {
            if room > 0 {
                shown.push(f);
                room -= 1;
            } else {
                other += 1;
            }
        }
        out.push((class, shown));
    }
    (out, other)
}

/// Every how many marks one is drawn, so that at most [`MOST_MARKS`] are.
fn mark_stride(count: usize) -> usize {
    count.div_ceil(MOST_MARKS).max(1)
}

/// How many of the marks of `op` the cutter has reached.
fn marks_reached(sim: &Sim, op: &SimOp) -> usize {
    let reached = op.at.partition_point(|time| *time <= sim.time);
    op.marks.partition_point(|&m| m < reached)
}

/// `12345` as `12 345` (no-break space).
fn grouped(n: usize) -> String {
    let digits = n.to_string();
    let mut out = String::new();
    for (i, c) in digits.chars().enumerate() {
        if i > 0 && (digits.len() - i).is_multiple_of(3) {
            out.push('\u{a0}');
        }
        out.push(c);
    }
    out
}

fn clock_text(seconds: f64) -> String {
    let s = seconds.max(0.0).round() as u64;
    format!("{}:{:02}", s / 60, s % 60)
}

/// The ribbon button: start the simulation of the picked (else the first) setup, or stop it when it is on.
pub(crate) fn toggle(app: &mut SolveApp) {
    if app.manufacture.sim.take().is_some() {
        return;
    }
    // A simulation that is being planned is not started a second time; its card cancels it.
    if app.manufacture.sim_job.is_some() {
        return;
    }
    let setup = app.manufacture.picked.as_ref().map(|(s, _)| s.clone()).or_else(|| app.session.doc.machining.setups.first().map(|s| s.name.clone()));
    if let Some(setup) = setup {
        if start_job(app, &setup) {
            return;
        }
        match Sim::build(app, &setup) {
            Ok(sim) => app.manufacture.sim = Some(sim),
            Err(error) => app.set_status(error, true),
        }
    }
}

/// The texts of the legend under the bar, made before the bar is drawn (they need the language).
struct LegendTexts {
    /// Per class: its label and the feeds in mm/min.
    classes: Vec<(FeedClass, String, String)>,
    /// `1 Name: 4 312 lines` per operation, and whether it is the one the cutter is in.
    ops: Vec<(String, bool)>,
    /// The program line nearest to the cutter, while paused.
    near: Option<String>,
    /// Said when the markers are thinned out.
    thinned: Option<String>,
}

fn legend_texts(app: &SolveApp) -> LegendTexts {
    let Some(sim) = &app.manufacture.sim else { return LegendTexts { classes: Vec::new(), ops: Vec::new(), near: None, thinned: None } };
    let mut classes: Vec<(FeedClass, String, String)> = sim
        .legend
        .iter()
        .map(|(class, feeds)| {
            (*class, app.tr_by_id(class.label_id()).to_owned(), feeds.iter().map(|f| grouped((*f).max(0) as usize)).collect::<Vec<_>>().join(" · "))
        })
        .collect();
    if sim.legend_other > 0
        && let Some(last) = classes.last_mut()
    {
        let other = format!("+{} {}", sim.legend_other, app.tr_by_id("manufacture.sim_other"));
        last.2 = if last.2.is_empty() { other } else { format!("{} · {other}", last.2) };
    }
    let current = sim.cutter().map(|(op, _)| op as *const SimOp);
    let ops = sim
        .ops
        .iter()
        .enumerate()
        .map(|(i, op)| {
            (
                app.fill(msg!("manufacture.sim_op_lines", number = &(i + 1).to_string(), name = &op.name, count = &grouped(op.lines))),
                current == Some(op as *const SimOp),
            )
        })
        .collect();
    let near = if sim.playing {
        None
    } else {
        sim.nearest_line().map(|(line, of, p)| {
            app.fill(msg!(
                "manufacture.sim_line_at",
                line = &grouped(line),
                count = &grouped(of),
                x = &format!("{:.3}", p[0]),
                y = &format!("{:.3}", p[1]),
                z = &format!("{:.3}", p[2])
            ))
        })
    };
    let thinned = sim.cutter().and_then(|(op, _)| {
        let stride = mark_stride(marks_reached(sim, op));
        (sim.points && stride > 1).then(|| app.fill(msg!("manufacture.sim_every", n = &stride.to_string())))
    });
    LegendTexts { classes, ops, near, thinned }
}

/// The legend under the controls: a swatch per feed class with its feeds, the operations with their program
/// lines, the line nearest to the paused cutter.
fn paint_legend(ui: &mut egui::Ui, info: &LegendTexts, t: &solidcraft_theme::Tokens) {
    ui.horizontal_wrapped(|ui| {
        for (class, label, feeds) in &info.classes {
            let (rect, _) = ui.allocate_exact_size(vec2(22.0, 10.0), egui::Sense::hover());
            let stroke = Stroke::new(2.5, class.colour(t));
            if *class == FeedClass::Rapid {
                ui.painter().extend(egui::Shape::dashed_line(&[rect.left_center(), rect.right_center()], stroke, 5.0, 3.0));
            } else {
                ui.painter().line_segment([rect.left_center(), rect.right_center()], stroke);
            }
            let text = if feeds.is_empty() { label.clone() } else { format!("{label}: {feeds} mm/min") };
            ui.label(text);
            ui.add_space(6.0);
        }
    });
    ui.horizontal_wrapped(|ui| {
        for (text, current) in &info.ops {
            if *current {
                ui.strong(text);
            } else {
                ui.label(text);
            }
        }
    });
    if let Some(near) = &info.near {
        ui.label(near);
    }
    if let Some(thinned) = &info.thinned {
        ui.label(thinned);
    }
}

/// How loud a line about the material is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Level {
    Info,
    Warn,
    Error,
}

/// The texts of the material row under the bar, made before the bar is drawn (they need the language).
struct MaterialTexts {
    toggle: String,
    toggle_tip: String,
    compare: String,
    compare_tip: String,
    lines: Vec<(String, Level)>,
    /// The colours of the comparison with their names, while it is drawn.
    legend: Vec<(mat::Class, String)>,
}

fn material_texts(app: &SolveApp) -> MaterialTexts {
    let tr = |id: &'static str| app.tr_by_id(id).to_owned();
    let mut lines = Vec::new();
    let mut legend = Vec::new();
    if let Some(m) = app.manufacture.sim.as_ref().and_then(|sim| sim.material.as_ref()) {
        if let Some(why) = &m.failed {
            lines.push((app.fill(msg!("manufacture.sim_material_failed", reason = why)), Level::Error));
        } else if !m.done {
            let percent = (m.frontier * 100).checked_div(m.total).unwrap_or(100);
            lines.push((app.fill(msg!("manufacture.sim_material_busy", percent = &percent.to_string())), Level::Info));
        }
        let (rapid, shank) = (&m.totals.rapid_lines, &m.totals.shank_lines);
        let more = if m.totals.approximate || !m.done { "+" } else { "" };
        if *rapid > 0 {
            lines.push((app.fill(msg!("manufacture.sim_rapid_hits", count = &format!("{rapid}{more}"))), Level::Error));
        }
        if *shank > 0 {
            lines.push((app.fill(msg!("manufacture.sim_shank_hits", count = &format!("{shank}{more}"))), Level::Error));
        }
        if m.totals.skipped_moves > 0 {
            lines.push((app.fill(msg!("manufacture.sim_skipped", count = &grouped(m.totals.skipped_moves))), Level::Warn));
        }
        if m.incomplete {
            lines.push((tr("manufacture.sim_incomplete"), Level::Warn));
        }
        if m.mesh.as_ref().is_some_and(|mesh| mesh.truncated) {
            lines.push((tr("manufacture.sim_mesh_truncated"), Level::Warn));
        }
        lines.push((app.fill(msg!("manufacture.sim_material_cell", cell = &format!("{:.2}", m.cell))), Level::Info));
        if m.show && m.compare {
            for (class, id) in [
                (mat::Class::Stock, "manufacture.sim_class_stock"),
                (mat::Class::Rest(0), "manufacture.sim_class_rest"),
                (mat::Class::OnSize, "manufacture.sim_class_onsize"),
                (mat::Class::Gouge, "manufacture.sim_class_gouge"),
            ] {
                legend.push((class, tr(id)));
            }
        }
    } else {
        lines.push((tr("manufacture.sim_no_material"), Level::Info));
    }
    MaterialTexts {
        toggle: tr("manufacture.sim_material"),
        toggle_tip: tr("manufacture.sim_material_tip"),
        compare: tr("manufacture.sim_compare"),
        compare_tip: tr("manufacture.sim_compare_tip"),
        lines,
        legend,
    }
}

/// The colour of a kind of material: the stock plain, rest from blue to magenta by how much, on size green, a gouge red.
fn class_colour(class: mat::Class, t: &solidcraft_theme::Tokens) -> Color32 {
    match class {
        mat::Class::Stock => lerp(t.body, t.warning, 0.25),
        mat::Class::OnSize => t.form_success,
        mat::Class::Rest(step) => lerp(t.accent, t.principal_axis_1, f32::from(step) / 3.0),
        mat::Class::Gouge => t.error,
    }
}

/// The material that is drawn now: while it is on and the first picture of it has arrived.
fn shown_material(app: &SolveApp) -> Option<&mat::Material> {
    if !crate::manufacture::active(app) {
        return None;
    }
    app.manufacture.sim.as_ref()?.material.as_ref().filter(|m| m.show && m.mesh.is_some())
}

/// What the material draws follows: the view builds its scene again when this changes.
pub(crate) fn hash_material(app: &SolveApp, h: &mut impl std::hash::Hasher) {
    use std::hash::Hash;
    if let Some(m) = shown_material(app) {
        (m.revision, m.compare).hash(h);
    }
}

/// Whether the material stands where the glass stock block would.
pub(crate) fn material_replaces_stock(app: &SolveApp) -> bool {
    shown_material(app).is_some()
}

/// The remaining material as a lit body in the highlight scene: its faces in the colour of their class (all one colour
/// without the comparison).
pub(crate) fn draw_material(sc: &mut crate::gpu::GpuScene, app: &SolveApp) {
    let Some(m) = shown_material(app) else { return };
    let Some(mesh) = &m.mesh else { return };
    let t = solidcraft_theme::Tokens::get();
    let mut colour = |class: mat::Class| sc.color(crate::viewport::c4(class_colour(class, &t)));
    let stock = colour(mat::Class::Stock);
    let (on_size, gouge) = (colour(mat::Class::OnSize), colour(mat::Class::Gouge));
    let rest = [0u8, 1, 2, 3].map(|step| colour(mat::Class::Rest(step)));
    for q in &mesh.quads {
        let c = if !m.compare {
            stock
        } else {
            match q.class {
                mat::Class::Stock => stock,
                mat::Class::OnSize => on_size,
                mat::Class::Gouge => gouge,
                mat::Class::Rest(step) => rest.get(usize::from(step)).copied().unwrap_or(stock),
            }
        };
        for k in [0, 1, 2, 0, 2, 3] {
            sc.tri(q.p[k], q.ns[k], c);
        }
    }
}

/// A cross where the cutter ran into material: rapid collisions in the error colour, neck or shank at feed in the warning
/// colour; the ones the cutter has not got to yet are faint.
fn paint_hits(m: &mat::Material, position: usize, painter: &egui::Painter, proj: &crate::viewport::Proj, t: &solidcraft_theme::Tokens) {
    for (hits, colour) in [(&m.totals.rapid_marks, t.error), (&m.totals.shank_marks, t.warning)] {
        for hit in hits {
            let Some(p) = proj.on_screen_at(m.frame.to_model(hit.at)) else { continue };
            let reached = m.position_of(hit.op, hit.point) < position;
            let colour = if reached { colour } else { colour.gamma_multiply(0.4) };
            let stroke = Stroke::new(if reached { 2.4 } else { 1.4 }, colour);
            painter.circle_stroke(p, 8.0, stroke);
            painter.line_segment([p + vec2(-5.0, -5.0), p + vec2(5.0, 5.0)], stroke);
            painter.line_segment([p + vec2(-5.0, 5.0), p + vec2(5.0, -5.0)], stroke);
        }
    }
}

/// The row under the legend: the switches of the material, what is wrong with it, the colours of the comparison.
fn paint_material_row(ui: &mut egui::Ui, material: Option<&mut mat::Material>, texts: &MaterialTexts, t: &solidcraft_theme::Tokens) {
    ui.horizontal_wrapped(|ui| {
        if let Some(m) = material {
            ui_kit::checkbox(ui, &texts.toggle, &mut m.show).backing_on_hover_text(&texts.toggle_tip);
            ui.add_enabled_ui(m.show, |ui| {
                ui_kit::checkbox(ui, &texts.compare, &mut m.compare).backing_on_hover_text(&texts.compare_tip);
            });
        }
        for (text, level) in &texts.lines {
            match level {
                Level::Info => ui.label(text),
                Level::Warn => ui.colored_label(t.warning, text),
                Level::Error => ui.colored_label(t.error, text),
            };
        }
        for (class, label) in &texts.legend {
            let (rect, _) = ui.allocate_exact_size(vec2(14.0, 10.0), egui::Sense::hover());
            ui.painter().rect_filled(rect, 2.0, class_colour(*class, t));
            ui.label(label);
        }
    });
}

/// The bar at the bottom of the view while a simulation is on: play/pause, the position and the speed.
pub(crate) fn bar(app: &mut SolveApp, ctx: &egui::Context) {
    poll_job(app, ctx);
    if app.manufacture.sim.is_none() {
        return;
    }
    let t = solidcraft_theme::Tokens::get();
    let tr = |app: &SolveApp, id: &'static str| app.tr_by_id(id).to_owned();
    let (play_text, pause_text, close_text, speed_text) =
        (tr(app, "manufacture.sim_play"), tr(app, "manufacture.sim_pause"), tr(app, "manufacture.sim_close"), tr(app, "manufacture.sim_speed"));
    let mut close = false;
    let points_text = tr(app, "manufacture.sim_points");
    let points_tip = tr(app, "manufacture.sim_points_tip");
    let info = legend_texts(app);
    let material = material_texts(app);
    let screen = ctx.content_rect();
    let anchor = egui::pos2(screen.center().x, screen.bottom() - 14.0);
    // A fixed width: the wrapped rows below would otherwise take their width from last frame's card, which they change
    // themselves (clock, percent and counts change every frame), and the whole card would flicker at the window's edge.
    // Rounded, and taken from the window alone, so that it does not change from frame to frame.
    let width = (screen.width() - 48.0).clamp(320.0, 1100.0).round();
    ui_kit::Container::navigation_card(ctx, egui::Id::unique("manufacture_sim_bar"), anchor, Align2::CENTER_BOTTOM, |ui| {
        ui.set_width(width);
        ui.vertical(|ui| {
            // First row: play, the position slider and the clock. The slider is given exactly what is left, else it takes
            // the whole row and the buttons after it get no room and show only "…".
            let font = egui::TextStyle::Button.resolve(ui.style());
            let measure = |ui: &egui::Ui, text: &str| ui.painter().layout_no_wrap(text.to_owned(), font.clone(), t.form_ink).size().x.ceil();
            let pad = 2.0 * ui.spacing().button_padding.x + 4.0;
            let play_width = measure(ui, &play_text).max(measure(ui, &pause_text)) + pad;
            let clock_width = measure(ui, "000:00 / 000:00");
            let gap = ui.spacing().item_spacing.x;
            let slider_width = (width - play_width - clock_width - 2.0 * gap).max(60.0);
            ui.horizontal(|ui| {
                let Some(sim) = &mut app.manufacture.sim else { return };
                ui.allocate_ui_with_layout(vec2(play_width, ui.spacing().interact_size.y), egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                    if ui_kit::button(ui, if sim.playing { &pause_text } else { &play_text }, ui_kit::Button::Normal).clicked() {
                        if !sim.playing && sim.time >= sim.total {
                            sim.time = 0.0;
                        }
                        sim.playing = !sim.playing;
                    }
                });
                ui.allocate_ui_with_layout(
                    vec2(slider_width, ui.spacing().interact_size.y),
                    egui::Layout::left_to_right(egui::Align::Center),
                    |ui| {
                        ui_kit::slider(ui, &mut sim.time, 0.0..=sim.total, ui_kit::Slider { show_value: false, ..Default::default() });
                    },
                );
                ui.allocate_ui_with_layout(vec2(clock_width, ui.spacing().interact_size.y), egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                    ui.label(format!("{} / {}", clock_text(sim.time), clock_text(sim.total)));
                });
            });
            // Second row, wrapped: with a narrow window the rest goes on a further line, and nothing is cut short.
            ui.horizontal_wrapped(|ui| {
                ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                let Some(sim) = &mut app.manufacture.sim else { return };
                ui.label(&speed_text);
                ui_kit::number_field(ui, &mut sim.speed, 1.0..=2000.0, 1.0, "×");
                ui_kit::checkbox(ui, &points_text, &mut sim.points).backing_on_hover_text(&points_tip);
                if let Some((op, _)) = sim.cutter() {
                    ui.colored_label(t.form_ink, op.name.clone());
                }
                if ui_kit::button(ui, &close_text, ui_kit::Button::Normal).clicked() {
                    close = true;
                }
            });
            paint_legend(ui, &info, &t);
            paint_material_row(ui, app.manufacture.sim.as_mut().and_then(|sim| sim.material.as_mut()), &material, &t);
        });
    });
    if close {
        app.manufacture.sim = None;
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
    if let Some(sim) = &mut app.manufacture.sim {
        sim.update_ground();
        let time = sim.time;
        if let Some(m) = &mut sim.material {
            let (position, part) = m.position_part(time);
            m.want_part(position, part);
            m.poll(ctx);
            if m.busy() {
                ctx.request_repaint_after(std::time::Duration::from_millis(100));
            }
        }
    }
}

/// Draw what the cutter has done so far and the cutter itself over the model.
pub(crate) fn paint(app: &SolveApp, painter: &egui::Painter, proj: &crate::viewport::Proj) {
    let Some(sim) = &app.manufacture.sim else { return };
    let t = solidcraft_theme::Tokens::get();
    if let Some(m) = &sim.material {
        paint_hits(m, m.position(sim.time), painter, proj, &t);
    }
    // The solid material stands where the ground would be drawn.
    if let Some(ground) = sim.ground.as_ref().filter(|_| !material_replaces_stock(app)) {
        paint_ground(ground, painter, proj, t.accent, t.principal_axis_1);
    }
    let cutter = sim.cutter();
    paint_path(sim, cutter.map(|(op, _)| op), painter, proj, &t);
    if sim.points
        && let Some((op, _)) = cutter
    {
        paint_marks(sim, op, painter, proj, &t);
    }
    if let Some((op, at)) = cutter {
        match &op.outline {
            Some(outline) => paint_turn_cutter(painter, proj, at, outline, &t),
            None => paint_cutter(painter, proj, at, op.axis, op.radius, op.length, t.sel_edge),
        }
    }
}

/// The path so far, each move in the colour of its feed class: rapids dashed and only while recent, the newest
/// [`TRAIL`] moves of the current operation bright, older ones faint.
fn paint_path(sim: &Sim, current: Option<&SimOp>, painter: &egui::Painter, proj: &crate::viewport::Proj, t: &solidcraft_theme::Tokens) {
    for op in &sim.ops {
        let (n, _) = sim.reached(op);
        let is_current = current.is_some_and(|c| std::ptr::eq(c, op));
        let newest = if is_current { n.saturating_sub(TRAIL) } else { n };
        for i in 1..n {
            let (Some(a), Some(b)) = (op.points.get(i - 1), op.points.get(i)) else { continue };
            let (Some(p), Some(q)) = (proj.on_screen_at([a[0], a[1], a[2]]), proj.on_screen_at([b[0], b[1], b[2]])) else { continue };
            let new = i >= newest;
            let class = FeedClass::of(a, b, op.usual);
            let colour = class.colour(t);
            if class == FeedClass::Rapid {
                // Rapids only while they are recent, dashed so they never read as cutting.
                if new {
                    painter.extend(egui::Shape::dashed_line(&[p, q], Stroke::new(1.2, colour), 5.0, 4.0));
                }
                continue;
            }
            let stroke = if new { Stroke::new(2.0, colour) } else { Stroke::new(0.6, colour.gamma_multiply(0.35)) };
            painter.line_segment([p, q], stroke);
        }
    }
}

/// A small dot at each point of the current operation that ends a program line, as far as it has been reached;
/// above [`MOST_MARKS`] only every n-th (the bar says so).
fn paint_marks(sim: &Sim, op: &SimOp, painter: &egui::Painter, proj: &crate::viewport::Proj, t: &solidcraft_theme::Tokens) {
    let shown = marks_reached(sim, op);
    let stride = mark_stride(shown);
    let clip = painter.clip_rect();
    for &m in op.marks.iter().take(shown).step_by(stride) {
        let Some(p) = op.points.get(m) else { continue };
        let Some(at) = proj.on_screen_at([p[0], p[1], p[2]]) else { continue };
        if clip.contains(at) {
            painter.circle_filled(at, 2.5, t.text);
            painter.circle_stroke(at, 2.5, Stroke::new(0.8, t.viewport_top));
        }
    }
}

/// The cells the cutter has cleared, each drawn once, at its height and coloured by its depth; runs of equal
/// height along a row are one patch.
fn paint_ground(ground: &Ground, painter: &egui::Painter, proj: &crate::viewport::Proj, high: Color32, low: Color32) {
    let mut mesh = egui::Mesh::default();
    let [bottom, top] = ground.span;
    for j in 0..ground.ny {
        let Some(row) = ground.height.get(j * ground.nx..(j + 1) * ground.nx) else { continue };
        let y = ground.low[1] + j as f64 * ground.cell;
        let mut i = 0;
        while i < row.len() {
            let h = row[i];
            // Short patches keep the perspective true.
            let mut end = i + 1;
            while end < row.len() && end - i < 12 && (row[end] - h).abs() < 1e-3 {
                end += 1;
            }
            if h.is_finite() {
                let z = f64::from(h);
                let (x0, x1) = (ground.low[0] + i as f64 * ground.cell, ground.low[0] + end as f64 * ground.cell);
                let corners = [[x0, y, z], [x1, y, z], [x1, y + ground.cell, z], [x0, y + ground.cell, z]].map(|p| proj.on_screen_at(p));
                if let [Some(a), Some(b), Some(c), Some(d)] = corners {
                    let depth = ((top - z) / (top - bottom).max(1e-6)).clamp(0.0, 1.0) as f32;
                    let colour = lerp(high, low, depth).gamma_multiply(0.45);
                    let base = mesh.vertices.len() as u32;
                    for p in [a, b, c, d] {
                        mesh.colored_vertex(p, colour);
                    }
                    mesh.add_triangle(base, base + 1, base + 2);
                    mesh.add_triangle(base, base + 2, base + 3);
                }
            }
            i = end;
        }
    }
    painter.add(egui::Shape::mesh(mesh));
}

/// A turning tool: the holder as a faint polygon behind the insert, the insert filled, both in the work X-Z plane at the programmed point.
fn paint_turn_cutter(painter: &egui::Painter, proj: &crate::viewport::Proj, at: [f64; 3], outline: &TurnOutline, t: &solidcraft_theme::Tokens) {
    let frame = mat::Frame { o: at, x: outline.x, y: [0.0; 3], z: outline.z };
    let place = |list: &[[f64; 2]]| -> Option<Vec<Pos2>> { list.iter().map(|d| proj.on_screen_at(frame.to_model([d[0], 0.0, d[1]]))).collect() };
    let colour = t.sel_edge;
    if let Some(holder) = place(&outline.holder).filter(|p| p.len() >= 3) {
        painter.add(egui::Shape::convex_polygon(holder, colour.gamma_multiply(0.12), Stroke::new(1.2, t.text_dim)));
    }
    if let Some(body) = place(&outline.body) {
        painter.add(egui::Shape::convex_polygon(body, colour.gamma_multiply(0.55), Stroke::new(1.6, colour)));
    }
}

/// The cutter as a cylinder of its own size along `axis` (from the tip toward the holder): the end that cuts filled, the flank as lines.
fn paint_cutter(painter: &egui::Painter, proj: &crate::viewport::Proj, at: [f64; 3], axis: [f64; 3], radius: f64, length: f64, colour: Color32) {
    // Two directions across the axis (the plain x and y when it is upright).
    let flat = (axis[0] * axis[0] + axis[1] * axis[1]).sqrt();
    let (u, v) = if flat < 1e-9 {
        ([1.0, 0.0, 0.0], [0.0, axis[2].signum(), 0.0])
    } else {
        let u = [-axis[1] / flat, axis[0] / flat, 0.0];
        (u, [axis[1] * u[2] - axis[2] * u[1], axis[2] * u[0] - axis[0] * u[2], axis[0] * u[1] - axis[1] * u[0]])
    };
    let ring = |along: f64| -> Vec<Pos2> {
        (0..32)
            .filter_map(|i| {
                let a = f64::from(i) / 32.0 * std::f64::consts::TAU;
                let (c, s) = (radius * a.det_cos(), radius * a.det_sin());
                proj.on_screen_at([0, 1, 2].map(|k| at[k] + c * u[k] + s * v[k] + along * axis[k]))
            })
            .collect()
    };
    let (foot, head) = (ring(0.0), ring(length));
    if foot.len() < 32 || head.len() < 32 {
        return;
    }
    let stroke = Stroke::new(1.6, colour);
    painter.add(egui::Shape::convex_polygon(foot.clone(), colour.gamma_multiply(0.35), stroke));
    painter.add(egui::Shape::closed_line(head.clone(), stroke));
    for i in (0..32).step_by(4) {
        painter.line_segment([foot[i], head[i]], Stroke::new(1.0, colour));
    }
}

fn lerp(a: Color32, b: Color32, f: f32) -> Color32 {
    a.lerp_to_gamma(b, f)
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
        h.app
            .run("machining.tool.define", json!({"number":1,"diameter":10,"flute_length":22,"flutes":4,"cutting_speed":120,"feed_per_tooth":0.05}))
            .unwrap();
        h.app.run("machining.setup", json!({"name":"Top","stock":{"min":[-5,-5,0],"max":[45,35,11]},"material":"C45"})).unwrap();
        h.app.run("machining.op.rough", json!({"setup":"Top","name":"R","tool":1,"stepdown":20,"top_from":"stock_top","retract_from":"stock_top","clearance_from":"stock_top","bottom_from":"model_bottom","bottom":0})).unwrap();
        let mut sim = Sim::build(&mut h.app, "Top").unwrap();
        assert!(sim.total > 1.0 && sim.ops.len() == 1 && (sim.ops[0].radius - 5.0).abs() < 1e-9);
        assert!(sim.ops[0].usual > 1.0);
        sim.time = 0.5 * sim.total;
        sim.update_ground();
        assert!(sim.cutter().is_some());
        let swept = |sim: &Sim| sim.ground.as_ref().unwrap().height.iter().filter(|h| h.is_finite()).count();
        let half = swept(&sim);
        sim.time = sim.total;
        sim.update_ground();
        assert!(half > 0 && swept(&sim) > half);
        // Going back takes the ground back with it.
        sim.time = 0.0;
        sim.update_ground();
        assert!(swept(&sim) < half);
    }

    /// The material simulation is planned with the simulation: the stock in the work frame, every operation's points, and a
    /// position that counts all of them once the time has run out.
    #[test]
    fn manufacture_simulation_plans_the_material() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        h.app
            .run("machining.tool.define", json!({"number":1,"diameter":10,"flute_length":22,"flutes":4,"cutting_speed":120,"feed_per_tooth":0.05}))
            .unwrap();
        h.app.run("machining.setup", json!({"name":"Top","stock":{"min":[-5,-5,0],"max":[45,35,11]},"material":"C45"})).unwrap();
        h.app.run("machining.op.rough", json!({"setup":"Top","name":"R","tool":1,"stepdown":20,"top_from":"stock_top","retract_from":"stock_top","clearance_from":"stock_top","bottom_from":"model_bottom","bottom":0})).unwrap();
        let sim = Sim::build(&mut h.app, "Top").unwrap();
        let m = sim.material.as_ref().expect("material");
        let points: usize = sim.ops.iter().map(|op| op.points.len()).sum();
        assert_eq!(m.total, points);
        assert_eq!(m.position(0.0), 1);
        assert_eq!(m.position(sim.total + 1.0), points);
        // A 10 mm cutter on a 50 x 40 stock: the longest side over 500 columns, 0.1 mm (200 000 columns).
        assert!((m.cell - 0.1).abs() < 1e-12, "{}", m.cell);
        assert!(!m.incomplete);
    }

    /// A lathe setup shows the rotation body: one picture of the stock and one after each operation, the sim's position picks the
    /// one after the operation reached, the collisions are markers, and no dexel machine or swept ground is made.
    #[test]
    fn manufacture_simulation_shows_the_turned_part() {
        let mut h = Harness::new();
        for (id, p) in [
            ("sketch.create", json!({"plane": {"origin": [0, 0, 0], "x_dir": [1, 0, 0], "y_dir": [0, 0, 1]}})),
            ("sketch.line", json!({"points": [[0, 0], [12.5, 0], [12.5, -20], [20, -20], [20, -50], [0, -50]], "closed": true})),
            ("sketch.finish", json!({})),
            ("solid.revolve", json!({"axis": "Z", "angle": "360 deg", "body_name": "Shaft"})),
            (
                "machining.setup",
                json!({"name": "Turn", "stock_spec": {"kind": "relative_cylinder", "radial_offset": 2, "front_offset": 1, "back_offset": 20, "round_up": 0},
                       "workholding": {"kind": "chuck", "end": "min", "length": 20, "diameter": 100, "body_length": 30}}),
            ),
            (
                "machining.tool.define",
                json!({"number": 1, "kind": "turning_tool", "cutting_speed": 200, "turning": {"insert": {"code": "DNMG150408"}, "holder": {"hand": "right", "approach_angle": 93, "shank_width": 20, "shank_height": 20}}}),
            ),
            ("machining.turn.face", json!({"setup": "Turn", "name": "Face", "tool": 1})),
            ("machining.turn.rough", json!({"setup": "Turn", "name": "Rough", "tool": 1, "depth": 2.5, "allowance": 0.5})),
            ("machining.turn.finish", json!({"setup": "Turn", "name": "Finish", "tool": 1})),
        ] {
            h.app.run(id, p).unwrap();
        }
        let shown = h.app.run("machining.toolpaths", json!({"setup": "Turn", "sim": true})).unwrap();
        assert!(material_frame(&shown).is_some());
        let turned = h.app.run("machining.turn.simulate", json!({"setup": "Turn", "steps": true, "max_runs": 300})).unwrap();
        assert!(turned["stock"]["rings"].is_array(), "{}", turned.to_string().chars().take(300).collect::<String>());
        let mut sim = Sim::build(&mut h.app, "Turn").unwrap();
        assert!(sim.ground.is_none(), "a lathe has no swept ground seen from above");
        assert_eq!(sim.ops.len(), 3);
        // The time is the plan's, not mm/min of a feed per revolution: minutes, not days.
        assert!(sim.total > 10.0 && sim.total < 3.0 * 3600.0, "{}", sim.total);
        let ctx = egui::Context::default();
        let m = sim.material.as_mut().expect("material");
        assert!(m.done && !m.incomplete);
        let points: usize = sim.ops.iter().map(|op| op.points.len()).sum();
        assert_eq!(m.total, points);
        // The stock before anything: a plain cylinder (outside, two ends); after the last operation the stepped shaft, more faces.
        m.want(0);
        m.poll(&ctx);
        let stock = m.mesh.clone().expect("picture of the stock");
        m.want(points);
        m.poll(&ctx);
        let done = m.mesh.clone().expect("picture after the last operation");
        assert!(done.quads.len() > stock.quads.len(), "{} vs {}", done.quads.len(), stock.quads.len());
        assert!(m.revision >= 2);
        // After the facing alone the stock has lost its front mm: the picture is in between.
        m.want(sim.ops[0].points.len());
        m.poll(&ctx);
        let faced = m.mesh.clone().expect("picture after the first operation");
        assert!(!std::sync::Arc::ptr_eq(&faced, &stock) && !std::sync::Arc::ptr_eq(&faced, &done));
        // The material that is left is coloured against the part: the shoulder's corner is rest, the rest is on size.
        assert!(done.quads.iter().any(|q| q.class == mat::Class::OnSize), "no quad on size");
        // The collisions of the plan (the nose runs up to its radius past the held end) are markers at the reached operations.
        let hits = m.totals.rapid_marks.len() + m.totals.shank_marks.len();
        assert_eq!(hits, m.totals.rapid_lines + m.totals.shank_lines);
        assert!(m.totals.removed_volume > 20_000.0);
    }

    /// The ribbon button starts the simulation and, pressed again, stops it.
    #[test]
    fn manufacture_simulate_button_starts_and_stops() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        h.app
            .run("machining.tool.define", json!({"number":1,"diameter":10,"flute_length":22,"flutes":4,"cutting_speed":120,"feed_per_tooth":0.05}))
            .unwrap();
        h.app.run("machining.setup", json!({"name":"Top","stock":{"min":[-5,-5,0],"max":[45,35,11]},"material":"C45"})).unwrap();
        h.app.run("machining.op.rough", json!({"setup":"Top","name":"R","tool":1,"stepdown":20,"top_from":"stock_top","retract_from":"stock_top","clearance_from":"stock_top","bottom_from":"model_bottom","bottom":0})).unwrap();
        assert!(crate::manufacture::run_button(&mut h.app, "ui.manufacture.simulate"));
        assert!(h.app.manufacture.sim.is_some());
        assert!(crate::manufacture::run_button(&mut h.app, "ui.manufacture.simulate"));
        assert!(h.app.manufacture.sim.is_none());
    }

    /// Fast links and slow plunges do not set the colour scale.
    #[test]
    fn manufacture_simulation_colours_against_the_cutting_feed() {
        let points = [[0.0, 0.0, 0.0, 0.0], [100.0, 0.0, 0.0, 600.0], [120.0, 0.0, 0.0, 1800.0], [120.0, 0.0, -5.0, 100.0]];
        assert_eq!(usual_feed(&points), 600.0);
    }
    /// The feed classes: rapid, entry (down and slow), reduced (slow), normal (within 10 % of the usual feed), link (faster).
    #[test]
    fn manufacture_simulation_feed_classes() {
        let up = [0.0, 0.0, 0.0, 0.0];
        let level = |f: f64| [1.0, 0.0, 0.0, f];
        assert_eq!(FeedClass::of(&up, &level(0.0), 600.0), FeedClass::Rapid);
        assert_eq!(FeedClass::of(&up, &[0.0, 0.0, -2.0, 200.0], 600.0), FeedClass::Entry);
        assert_eq!(FeedClass::of(&[0.0, 0.0, -2.0, 0.0], &[0.0, 0.0, 0.0, 200.0], 600.0), FeedClass::Reduced);
        assert_eq!(FeedClass::of(&up, &level(300.0), 600.0), FeedClass::Reduced);
        assert_eq!(FeedClass::of(&up, &level(560.0), 600.0), FeedClass::Normal);
        assert_eq!(FeedClass::of(&up, &level(640.0), 600.0), FeedClass::Normal);
        assert_eq!(FeedClass::of(&up, &level(1800.0), 600.0), FeedClass::Link);
        // A fast plunge is no entry.
        assert_eq!(FeedClass::of(&up, &[0.0, 0.0, -2.0, 600.0], 600.0), FeedClass::Normal);
    }

    /// A 3+2 operation (the A table turned to -90 degrees on a machine with one rotary axis) is simulated with the tool axis
    /// the engine reports: the material is complete, the cutter is drawn along that axis (+Y: the tool's +Z turned about +X
    /// by -90 degrees), and the retract lies farther out along it than the cut; the upright operations keep +Z.
    #[test]
    fn manufacture_simulation_cuts_a_tilted_operation_with_its_axis() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10,"body_name":"Block"})).unwrap();
        h.app
            .run(
                "machining.tool.define",
                json!({"number":1,"diameter":6,"flute_length":20,"spindle_rpm":8000,"feed":600,"plunge_feed":200,"stepdown":1}),
            )
            .unwrap();
        h.app
            .run("machining.machines.save", json!({"id":"mini","name":"Minimill","post":"linuxcnc","rotary":{"positioned":true,"fourth":true,"axes":[{"name":"A","direction":"x","kind":"table","min":-120,"max":120}]}}))
            .unwrap();
        h.app.run("machining.setup", json!({"name":"Top","machine":"mini","work_origin":[0,0,10],"stock":{"min":[0,0,0],"max":[40,30,10]}})).unwrap();
        h.app
            .run(
                "machining.op.contour",
                json!({"setup":"Top","name":"Upright","tool":1,"outer":[[2,2],[38,2],[38,28],[2,28]],"side":"on","bottom":-1,"stepdown":1}),
            )
            .unwrap();
        h.app
            .run("machining.op.contour", json!({"setup":"Top","name":"Side","tool":1,"outer":[[2,2],[38,2],[38,8],[2,8]],"side":"on","top":30,"bottom":29,"clearance":40,"retract":35,"stepdown":1,"orientation":{"angles":{"A":-90}}}))
            .unwrap();
        let sim = Sim::build(&mut h.app, "Top").unwrap();
        let material = sim.material.as_ref().expect("a material");
        assert!(!material.incomplete, "the tilted operation is simulated too");
        let side = sim.ops.iter().find(|o| o.name == "Side").expect("the tilted operation");
        let near = |a: [f64; 3], b: [f64; 3]| a.iter().zip(&b).all(|(x, y)| (x - y).abs() < 1e-9);
        assert!(near(side.axis, [0.0, 1.0, 0.0]), "{:?}", side.axis);
        assert!(sim.ops.iter().filter(|o| o.name != "Side").all(|o| near(o.axis, [0.0, 0.0, 1.0])));
        // Along the axis the retract lies farther out than the cutting points.
        let along = |p: &[f64; 4]| p[1];
        let cut_min = side.points.iter().filter(|p| p[3] > 0.0).map(along).fold(f64::INFINITY, f64::min);
        let far = side.points.iter().map(along).fold(f64::NEG_INFINITY, f64::max);
        assert!(far > cut_min + 1.0, "retract {far} vs cut {cut_min}");
    }

    /// The legend lists at most six feeds and counts the rest; the markers are thinned above the limit.
    #[test]
    fn manufacture_simulation_legend_and_marker_limit() {
        let points: Vec<[f64; 4]> = (0..12).map(|i| [f64::from(i), 0.0, 0.0, if i == 0 { 0.0 } else { 100.0 * f64::from(i) }]).collect();
        let n = points.len();
        let op = SimOp {
            name: "R".into(),
            radius: 3.0,
            length: 10.0,
            axis: [0.0, 0.0, 1.0],
            points,
            at: (0..n).map(|i| i as f64).collect(),
            usual: 600.0,
            marks: (0..n).collect(),
            lines: n,
            outline: None,
        };
        let (legend, other) = legend_of(&[op]);
        let listed: usize = legend.iter().filter(|(c, _)| *c != FeedClass::Rapid).map(|(_, f)| f.len()).sum();
        assert_eq!((listed, other), (MOST_LEGEND_FEEDS, 11 - MOST_LEGEND_FEEDS));
        assert_eq!((mark_stride(10), mark_stride(MOST_MARKS), mark_stride(MOST_MARKS + 1), mark_stride(100_000)), (1, 1, 2, 5));
        assert_eq!(grouped(4312), "4\u{a0}312");
    }

    /// With the points on, the simulation of a roughing operation knows its program lines, and the nearest one to a paused cutter.
    #[test]
    fn manufacture_simulation_knows_program_lines() {
        let mut h = Harness::new();
        h.app.run("solid.box", json!({"corner":[0,0,0],"length":40,"width":30,"height":10})).unwrap();
        h.app
            .run("machining.tool.define", json!({"number":1,"diameter":10,"flute_length":22,"flutes":4,"cutting_speed":120,"feed_per_tooth":0.05}))
            .unwrap();
        h.app.run("machining.setup", json!({"name":"Top","stock":{"min":[-5,-5,0],"max":[45,35,11]},"material":"C45"})).unwrap();
        h.app.run("machining.op.rough", json!({"setup":"Top","name":"R","tool":1,"stepdown":20,"top_from":"stock_top","retract_from":"stock_top","clearance_from":"stock_top","bottom_from":"model_bottom","bottom":0})).unwrap();
        let mut sim = Sim::build(&mut h.app, "Top").unwrap();
        let op = &sim.ops[0];
        assert!(!op.marks.is_empty() && op.marks.len() <= op.points.len() && op.lines >= op.marks.len());
        assert!(op.marks.windows(2).all(|w| w[0] <= w[1]));
        assert!(!sim.legend.is_empty());
        sim.playing = false;
        sim.time = 0.5 * sim.total;
        let (line, of, _) = sim.nearest_line().unwrap();
        assert!(line >= 1 && line <= of);
    }
}
