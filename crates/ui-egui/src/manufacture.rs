//! The Manufacture workspace (fork): setups, tools and 2D milling operations on the model, their
//! toolpaths drawn over the view, and machine code out. Everything it changes goes through the
//! `machining.*` commands, so a script or an agent does exactly what its buttons do.

use egui::{Stroke, vec2};
use serde_json::{Value, json};

use crate::SolveApp;
use cad_geom::det::DetMath;

/// The ribbon tab the workspace opens on; its others are [`crate::workspace::MANUFACTURE_TABS`].
pub const TAB: &str = "CAM MILLING";

/// One operation's toolpath as the view draws it, in model coordinates.
#[derive(Clone, Debug, Default)]
pub(crate) struct ShownOp {
    /// The setup the operation belongs to.
    pub setup: String,
    pub name: String,
    pub error: Option<String>,
    /// What the planner warns about.
    pub warnings: Vec<String>,
    pub rapid: Vec<Vec<[f64; 3]>>,
    pub feed: Vec<Vec<[f64; 3]>>,
    /// The feed moves that change height (plunges, ramps), which are also in `feed`.
    pub plunge: Vec<Vec<[f64; 3]>>,
    pub cut_length: f64,
    /// Roughing: how long it cuts.
    pub minutes: Option<f64>,
    /// Roughing: removal rate, mean and highest (cm³/min).
    pub removal_rate: Option<(f64, f64)>,
    /// The whole time of the operation: cuts, dwells and rapids (minutes).
    pub total_minutes: Option<f64>,
    /// The openings of the holes a drilling operation works on.
    pub holes: Vec<[f64; 3]>,
}

/// One operation's line of the result window.
#[derive(Clone, Debug)]
pub(crate) struct ResultRow {
    pub name: String,
    pub error: Option<String>,
    pub warnings: Vec<String>,
    /// Straight moves of the path (rapids and feeds).
    pub moves: usize,
    pub length: f64,
    pub minutes: Option<f64>,
    pub rate: Option<(f64, f64)>,
}

impl ResultRow {
    pub(crate) fn of(op: &ShownOp) -> Self {
        let moves = op.rapid.iter().chain(&op.feed).map(|line| line.len().saturating_sub(1)).sum();
        Self {
            name: if op.name.is_empty() { op.setup.clone() } else { op.name.clone() },
            error: op.error.clone(),
            warnings: op.warnings.clone(),
            moves,
            length: op.cut_length,
            minutes: op.total_minutes.or(op.minutes),
            rate: op.removal_rate,
        }
    }
}

/// What a planning made, said in a window until it is closed.
pub(crate) struct PlanResult {
    /// When it ended (ms).
    pub at: f64,
    pub rows: Vec<ResultRow>,
}

/// Window-local state of the workspace; the setups themselves live in the design.
#[derive(Default)]
pub struct State {
    pub(crate) previous_tab: Option<String>,
    /// The design revision the shown toolpaths were made for.
    pub(crate) shown_revision: Option<u64>,
    pub(crate) shown: Vec<ShownOp>,
    /// The setup (and operation) the Browser row last picked: its toolpath is drawn heavier.
    pub(crate) picked: Option<(String, Option<String>)>,
    /// The tools of the tool library file, as `machining.library.list` gave them when a window
    /// that offers them was last opened.
    pub(crate) library: Vec<Value>,
    /// The tool library window, while it is open.
    pub(crate) library_window: Option<crate::manufacture_library::Window>,
    /// The machines of the machine list file, as `machining.machines.list` gave them when a window
    /// that offers them was last opened.
    pub(crate) machines: Vec<Value>,
    /// The machine list window, while it is open.
    pub(crate) machines_window: Option<crate::manufacture_machines::Window>,
    /// The workpiece materials of the material library file when a window that offers them was last
    /// opened; `None` before that.
    pub(crate) materials: Option<Vec<solidcraft_machining::Material>>,
    /// The material library window, while it is open.
    pub(crate) materials_window: Option<crate::manufacture_materials::Window>,
    /// The post files of the posts folder, as `machining.posts.list` gave them.
    pub(crate) posts: Vec<Value>,
    /// The post library window, while it is open.
    pub(crate) posts_window: Option<crate::manufacture_posts::Window>,
    /// The holders of the holder library file when a window that offers them was last opened.
    pub(crate) holders: Vec<Value>,
    /// The holder library window, while it is open.
    pub(crate) holders_window: Option<crate::manufacture_holders::Window>,
    /// The window that edits an operation's contour or limit, while it is open.
    pub(crate) contour_window: Option<crate::manufacture_contour_window::Window>,
    /// The toolpaths being planned off the window thread, while they are.
    pub(crate) planning: Option<Planning>,
    /// What the last planning that was shown made, for the result window.
    pub(crate) result: Option<PlanResult>,
    /// The progress window was shown for the planning under way: its errors are said there too.
    pub(crate) progress_shown: bool,
    /// The simulation of a setup's toolpaths, while it is on.
    pub(crate) sim: Option<crate::manufacture_sim::Sim>,
    /// The simulation's toolpaths being planned off the window thread, while they are.
    pub(crate) sim_job: Option<crate::manufacture_sim::Job>,
    /// The operations whose saved toolpaths no longer stand (a file opened with paths planned on
    /// another model): not planned again until the person asks ([`crate::manufacture_stale`]).
    pub(crate) stale: Vec<solidcraft_engine::toolpath_cache::StaleToolpath>,
    /// The notice of `stale` is shown (until it is put off).
    pub(crate) stale_notice: bool,
    /// The turned part's half section, stock and holder in the view, for a lathe setup.
    pub(crate) turn_view: Option<crate::manufacture_turn_view::TurnView>,
}

pub fn active(app: &SolveApp) -> bool {
    crate::workspace::manufacture_tab(&app.ui.tab)
}

/// Enter or leave the workspace. It shows the Model view, so the other workspaces are left first.
pub fn enter(app: &mut SolveApp, on: bool) -> Result<(), String> {
    if !on {
        if active(app) {
            app.ui.tab = app.manufacture.previous_tab.take().filter(|tab| !crate::workspace::manufacture_tab(tab)).unwrap_or_else(|| "MODEL".into());
        }
        return Ok(());
    }
    if active(app) {
        return Ok(());
    }
    if app.session.active_sketch.is_some() || app.tool.is_some() || app.dialog.is_some() {
        return Err(tr!(app, "manufacture.finish_first").to_owned());
    }
    app.manufacture.previous_tab = Some(app.ui.tab.clone());
    app.ui.tab = TAB.into();
    app.manufacture.shown_revision = None;
    Ok(())
}

/// The toolpaths of the setups of one design revision, being planned off the window thread.
pub(crate) struct Planning {
    revision: u64,
    started: f64,
    done: std::sync::mpsc::Receiver<Vec<(String, Result<Value, String>)>>,
    progress: std::sync::Arc<solidcraft_engine::doc::progress::Progress>,
}

impl Planning {
    /// What the planning is on, and how long it has run (seconds).
    pub(crate) fn state(&self) -> (Option<solidcraft_engine::doc::progress::Phase>, f64) {
        (self.progress.phase(), ((crate::now_ms() - self.started) / 1000.0).max(0.0))
    }
}

impl Drop for Planning {
    /// A newer design (or leaving the workspace) stops the plan nobody waits for.
    fn drop(&mut self) {
        self.progress.cancel();
    }
}

/// What a `machining.toolpaths` reply of `setup` shows.
fn shown_ops(setup: &str, reply: &Value) -> Vec<ShownOp> {
    let polylines = |v: &Value| -> Vec<Vec<[f64; 3]>> { serde_json::from_value(v.clone()).unwrap_or_default() };
    reply["operations"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|op| ShownOp {
            setup: setup.to_owned(),
            name: op["name"].as_str().unwrap_or_default().to_owned(),
            error: op["error"].as_str().map(str::to_owned),
            warnings: op["warnings"].as_array().into_iter().flatten().filter_map(Value::as_str).map(str::to_owned).collect(),
            minutes: op["rough"]["minutes"].as_f64(),
            removal_rate: op["rough"]["removal_rate"]["mean"].as_f64().zip(op["rough"]["removal_rate"]["peak"].as_f64()),
            total_minutes: op["total_minutes"].as_f64(),
            rapid: polylines(&op["rapid"]),
            feed: polylines(&op["feed"]),
            plunge: polylines(&op["plunge"]),
            cut_length: op["cut_length"].as_f64().unwrap_or_default(),
            holes: polylines(&json!([op["holes"].clone()])).into_iter().next().unwrap_or_default(),
        })
        .collect()
}

/// Remake the shown toolpaths when the design changed since they were made. A big part with a small
/// cutter takes seconds to plan: with the app's off-thread waiting on (`apply_off_thread`) the planning
/// runs on a copy of the session while the window stays alive, and the paths come in when it is done.
fn refresh(app: &mut SolveApp, ctx: &egui::Context) {
    let revision = app.session.revision;
    let stale = app.manufacture.planning.as_ref().is_some_and(|p| p.revision != revision) || app.manufacture.shown_revision != Some(revision);
    if stale {
        app.manufacture.planning = None;
    }
    if let Some(got) = app.manufacture.planning.as_ref().map(|p| p.done.try_recv()) {
        match got {
            Ok(replies) => {
                app.manufacture.planning = None;
                app.manufacture.result = None;
                for (setup, reply) in replies {
                    match reply {
                        Ok(reply) => {
                            // Kept with the design: a save writes them, an open shows them as they are.
                            app.session.store_toolpaths(&setup, &reply);
                            app.manufacture.shown.extend(shown_ops(&setup, &reply));
                        }
                        Err(error) => app.manufacture.shown.push(ShownOp { setup, name: String::new(), error: Some(error), ..ShownOp::default() }),
                    }
                }
                // Said to the user: in the result window when the card was shown, else in the status line.
                let card = std::mem::take(&mut app.manufacture.progress_shown);
                crate::manufacture_progress::finished(app, card);
            }
            Err(std::sync::mpsc::TryRecvError::Empty) => ctx.request_repaint_after(std::time::Duration::from_millis(100)),
            // The worker died without an answer: nothing more to wait for.
            Err(std::sync::mpsc::TryRecvError::Disconnected) => app.manufacture.planning = None,
        }
        return;
    }
    if app.manufacture.shown_revision == Some(revision) {
        return;
    }
    app.manufacture.shown_revision = Some(revision);
    app.manufacture.shown.clear();
    app.manufacture.result = None;
    // A setup whose saved paths all stand is shown as it is; one opened with paths that no longer
    // stand waits for the person (`manufacture_stale`); the others are planned.
    let mut setups: Vec<String> = Vec::new();
    for setup in app.session.doc.machining.setups.iter().map(|setup| setup.name.clone()).collect::<Vec<_>>() {
        if let Some(reply) = app.session.cached_toolpaths(&setup) {
            app.manufacture.shown.extend(shown_ops(&setup, &reply));
        } else if !app.session.toolpaths_held(&setup) {
            setups.push(setup);
        }
    }
    let stale = app.session.stale_toolpaths();
    app.manufacture.stale_notice |= !stale.is_empty() && app.manufacture.stale.is_empty();
    app.manufacture.stale = stale;
    #[cfg(not(target_arch = "wasm32"))]
    if app.apply_off_thread.is_some() && !setups.is_empty() {
        let commands: Vec<(String, Value)> = setups.iter().map(|setup| ("machining.toolpaths".to_owned(), json!({"setup": setup}))).collect();
        let ahead = app.session.ahead();
        let (tx, rx) = std::sync::mpsc::channel();
        let progress = std::sync::Arc::new(solidcraft_engine::doc::progress::Progress::default());
        let watching = progress.clone();
        let names = setups.clone();
        let spawned = std::thread::Builder::new().name("toolpaths".into()).spawn(move || {
            let replies = solidcraft_engine::doc::progress::watch(watching, || ahead.replies(&commands));
            let _ = tx.send(names.into_iter().zip(replies).map(|(name, reply)| (name, reply.map_err(|e| e.to_string()))).collect());
        });
        if spawned.is_ok() {
            app.manufacture.planning = Some(Planning { revision, started: crate::now_ms(), done: rx, progress });
            ctx.request_repaint_after(std::time::Duration::from_millis(100));
            return;
        }
    }
    for setup in setups {
        let Ok(reply) = app.run("machining.toolpaths", json!({"setup": setup})) else { continue };
        app.manufacture.shown.extend(shown_ops(&setup, &reply));
    }
    crate::manufacture_progress::finished(app, false);
}

/// Seconds the toolpaths have been planned for, while they are (for the note in the view).
pub(crate) fn planning_seconds(app: &SolveApp) -> Option<f64> {
    app.manufacture.planning.as_ref().map(|p| ((crate::now_ms() - p.started) / 1000.0).max(0.0))
}

/// The names of the operations of `setup` that are hidden in the Browser.
pub(crate) fn hidden_ops(app: &SolveApp, setup: &str) -> Vec<String> {
    app.manufacture
        .shown
        .iter()
        .filter(|op| op.setup == setup && !painted(app).iter().any(|p| p.setup == op.setup && p.name == op.name))
        .map(|op| op.name.clone())
        .collect()
}

/// Whether the shown setup's tool axis is the model's Z.
pub(crate) fn upright(app: &SolveApp) -> bool {
    let frame = frame_preview(app);
    let (o, z) = (in_model(frame, [0.0; 3]), in_model(frame, [0.0, 0.0, 1.0]));
    z[2] - o[2] > 0.999_999
}

/// The places of the operations (setup name, operation name) whose toolpaths the view draws.
pub(crate) fn visible_ops<'a>(cam: &'a solidcraft_engine::doc::machining::CamSettings, ops: &'a [(&str, &str)]) -> impl Iterator<Item = usize> + 'a {
    ops.iter().enumerate().filter(|(_, (setup, name))| cam.op_shown(setup, name)).map(|(i, _)| i)
}

/// The shown operations whose toolpaths are drawn: a hidden operation or setup draws none.
fn painted(app: &SolveApp) -> Vec<&ShownOp> {
    let names: Vec<(&str, &str)> = app.manufacture.shown.iter().map(|op| (op.setup.as_str(), op.name.as_str())).collect();
    visible_ops(&app.session.doc.machining, &names).filter_map(|i| app.manufacture.shown.get(i)).collect()
}

/// Open the setup window on the first setup (or a new one) and the model shown.
fn open_setup(app: &mut SolveApp) {
    let picked = app.manufacture.picked.as_ref().map(|(setup, _)| setup.clone());
    open_setup_named(app, picked.as_deref());
}

/// [`open_setup`] on the setup `name` (the first setup without one).
fn open_setup_named(app: &mut SolveApp, name: Option<&str>) {
    if app.dialog.is_some() || app.tool.is_some() {
        let text = tr!(app, "manufacture.finish_first_edit").to_owned();
        app.set_status(text, true);
        return;
    }
    // A machine list that cannot be read only leaves the machines out.
    let _ = crate::manufacture_machines::refresh(app);
    let _ = crate::manufacture_materials::refresh(app);
    let _ = crate::manufacture_holders::refresh(app);
    match crate::dialogs_manufacture_setup::open_setup(app, name) {
        Ok((kind, inputs)) => {
            app.dialog = Some(crate::dialogs::Dialog::new(kind, inputs));
            app.view_windows.start_tool_panel(app.docs.current_tab());
        }
        Err(error) => app.set_status(error, true),
    }
}

/// Run a command a Browser row's eye or menu asked for, and say so when it fails.
pub(crate) fn run_browser_command(app: &mut SolveApp, id: &str, params: Value) {
    if let Err(error) = app.run(id, params) {
        app.set_status(error, true);
    }
    app.manufacture.shown_revision = None;
}

/// Open the window of the Browser row `target`: an operation's, or its setup's.
pub(crate) fn edit_target(app: &mut SolveApp, target: &crate::manufacture_browser::Target) {
    match target {
        crate::manufacture_browser::Target::Setup(setup) => open_setup_named(app, Some(setup)),
        crate::manufacture_browser::Target::Op { setup, name } => edit_operation(app, setup, name),
        crate::manufacture_browser::Target::Geometry { setup, name, limit } => crate::manufacture_contour_window::open(app, setup, name, *limit),
    }
}

/// Read the tool library file again, for the windows that offer its tools. A library that cannot
/// be read offers none, and the window that wanted it says why.
pub(crate) fn refresh_library(app: &mut SolveApp) -> Result<(), String> {
    match app.run("machining.library.list", json!({})) {
        Ok(reply) => {
            app.manufacture.library = reply["tools"].as_array().cloned().unwrap_or_default();
            Ok(())
        }
        Err(error) => {
            app.manufacture.library.clear();
            Err(error)
        }
    }
}

/// Open the window of the operation `name` on what is stored, for editing: OK replaces it.
pub(crate) fn edit_operation(app: &mut SolveApp, setup: &str, name: &str) {
    if app.dialog.is_some() || app.tool.is_some() {
        let text = tr!(app, "manufacture.finish_first_edit").to_owned();
        app.set_status(text, true);
        return;
    }
    // A library that cannot be read only leaves its tools out; the design's own are offered.
    let _ = refresh_library(app);
    let _ = crate::manufacture_machines::refresh(app);
    let _ = crate::manufacture_materials::refresh(app);
    // A lathe operation has its own window; it is never loaded into the milling one.
    let turning = app.session.doc.machining.setup(setup).and_then(|s| s.operations.iter().find(|o| o.name() == name)).is_some_and(|o| o.is_turning());
    let measuring = app.session.doc.machining.setup(setup).and_then(|s| s.operations.iter().find(|o| o.name() == name)).is_some_and(|o| matches!(o, solidcraft_engine::doc::machining::CamOperation::Measure { .. }));
    let opened = if measuring {
        crate::dialogs_manufacture_measure::for_operation(app, Some(setup), name)
    } else if turning {
        crate::dialogs_manufacture_turn::for_operation(app, Some(setup), name)
    } else {
        crate::dialogs_manufacture::for_operation_in(app, Some(setup), name)
    };
    match opened {
        Ok((kind, inputs)) => {
            app.dialog = Some(crate::dialogs::Dialog::new(kind, inputs));
            app.view_windows.start_tool_panel(app.docs.current_tab());
        }
        Err(error) => app.set_status(error, true),
    }
}

/// Run a Manufacture ribbon button (`ui.manufacture.*`): `true` when `id` is one of them. They
/// act on the design and the picked faces the way the `machining.*` commands do.
pub(crate) fn run_button(app: &mut SolveApp, id: &str) -> bool {
    let Some(button) = id.strip_prefix("ui.manufacture.") else { return false };
    match button {
        "setup" => open_setup(app),
        "machines" => crate::manufacture_machines::toggle(app),
        "tool_library" => crate::manufacture_library::toggle(app),
        "materials" => crate::manufacture_materials::toggle(app),
        "posts" => crate::manufacture_posts::toggle(app),
        "holders" => crate::manufacture_holders::toggle(app),
        // An operation's window offers the library's tools beside the design's: read the library
        // now, and let the normal start open the window.
        "op.rough" | "op.face" | "op.contour" | "op.pocket" | "op.adaptive" | "op.drill" | "op.tap" | "op.chamfer" | "op.thread" | "op.turn_face"
        | "op.turn_rough" | "op.turn_finish" | "op.turn_groove" | "op.turn_part" | "op.turn_drill" | "op.turn_thread" => {
            let _ = refresh_library(app);
            let _ = crate::manufacture_machines::refresh(app);
            let _ = crate::manufacture_materials::refresh(app);
            return false;
        }
        "simulate" => crate::manufacture_sim::toggle(app),
        "post" => crate::manufacture_output::open(app),
        _ => return false,
    }
    true
}

/// Keep the shown toolpaths up to date and show the workspace's windows. The setups and
/// operations themselves are rows of the Browser ([`crate::manufacture_browser`]).
pub(crate) fn overlays(app: &mut SolveApp, ui: &mut egui::Ui) {
    refresh(app, ui.ctx());
    crate::manufacture_turn_view::refresh(app);
    crate::manufacture_library::show(app, ui.ctx());
    crate::manufacture_machines::show(app, ui.ctx());
    crate::manufacture_materials::show(app, ui.ctx());
    crate::manufacture_posts::show(app, ui.ctx());
    crate::manufacture_holders::show(app, ui.ctx());
    crate::manufacture_contour_window::show(app, ui.ctx());
    crate::manufacture_sim::bar(app, ui.ctx());
    crate::manufacture_progress::show(app, ui.ctx());
    crate::manufacture_stale::show(app, ui.ctx());
}

/// What the view knows of the operation `name` of `setup`: its toolpath, or why there is none.
pub(crate) fn shown_op<'a>(app: &'a SolveApp, setup: &str, name: &str) -> Option<&'a ShownOp> {
    app.manufacture.shown.iter().find(|op| op.setup == setup && op.name == name)
}

/// The stock box the 3D view shows (least corner, greatest corner, in the model, or in work coordinates relative to the zero with [`frame_preview`]), while the
/// workspace is active: what the open setup window describes (so editing it updates the view
/// live), else the stock the first setup stores, the very box the toolpath planner reads
/// (`CamSetup::stock`). `None` without a setup, a stock or in another workspace.
/// The setup whose stock and work zero the view shows: the one the Browser picked, else the first.
/// `None` when it is hidden (its eye).
pub(crate) fn previewed_setup(app: &SolveApp) -> Option<&solidcraft_engine::doc::machining::CamSetup> {
    let cam = &app.session.doc.machining;
    let picked = app.manufacture.picked.as_ref().and_then(|(setup, _)| cam.setup(setup));
    picked.or_else(|| cam.setups.first()).filter(|setup| cam.setup_shown(&setup.name))
}

pub(crate) fn stock_preview(app: &SolveApp) -> Option<([f64; 3], [f64; 3])> {
    if !active(app) {
        return None;
    }
    if let Some(dialog) = &app.dialog
        && let crate::dialogs::Kind::ManufactureSetup(c) = &dialog.kind
        && let Some(stock) = crate::dialogs_manufacture_setup::stock_of_window(app, c, &dialog.inputs)
    {
        return Some(stock);
    }
    let stock = previewed_setup(app)?.stock?;
    Some((stock.min, stock.max))
}

/// The picked work frame the 3D view shows (zero, X, Y and Z axes in the model), while the
/// workspace is active: what the open setup window describes (live), else the setup's stored
/// frame. `None` with the model's axes: the stock box and the triad are then axis-aligned.
pub(crate) fn frame_preview(app: &SolveApp) -> Option<[[f64; 3]; 4]> {
    if !active(app) {
        return None;
    }
    if let Some(dialog) = &app.dialog
        && let crate::dialogs::Kind::ManufactureSetup(c) = &dialog.kind
    {
        return crate::dialogs_manufacture_setup::frame_of_window(app, c, &dialog.inputs);
    }
    let setup = previewed_setup(app)?;
    setup.wcs_orientation.from_picks().then(|| [setup.work_origin, setup.wcs.x_axis, setup.wcs.y_axis, setup.wcs.z_axis()])
}

/// A point of the stock's own frame (work coordinates for a picked frame, else the model's) in the model.
fn in_model(frame: Option<[[f64; 3]; 4]>, p: [f64; 3]) -> [f64; 3] {
    match frame {
        None => p,
        Some([o, x, y, z]) => [0, 1, 2].map(|i| o[i] + x[i] * p[0] + y[i] * p[1] + z[i] * p[2]),
    }
}

/// The program zero the 3D view shows (model coordinates) and its zero point (54 for
/// the first), while the workspace is active: what the open setup window describes (live), else the
/// first setup's stored zero. `None` without a setup or in another workspace.
pub(crate) fn zero_preview(app: &SolveApp) -> Option<([f64; 3], u32)> {
    if !active(app) {
        return None;
    }
    if let Some(dialog) = &app.dialog
        && let crate::dialogs::Kind::ManufactureSetup(c) = &dialog.kind
        && let Some(zero) = crate::dialogs_manufacture_setup::zero_of_window(app, c, &dialog.inputs)
    {
        return Some(zero);
    }
    let setup = previewed_setup(app)?;
    Some((setup.work_origin, 53 + u32::from(setup.work_offset)))
}

/// The program zero as an XYZ triad in the reference-geometry layer (no pick, no hover). The
/// axes are as long as a tenth of the stock's diagonal (20 mm without stock).
pub(crate) fn draw_zero(sc: &mut crate::gpu::GpuScene, app: &SolveApp) {
    let Some((at, _)) = zero_preview(app) else { return };
    let length = stock_preview(app).map_or(20.0, |(lo, hi)| (0..3).map(|i| (hi[i] - lo[i]).det_powi(2)).sum::<f64>().sqrt() * 0.1).clamp(5.0, 200.0);
    let t = solidcraft_theme::Tokens::get();
    let from = at.map(|v| v as f32);
    let frame = frame_preview(app);
    for (axis, colour) in [t.axis_x, t.axis_y, t.axis_z].into_iter().enumerate() {
        let mut to = from;
        match frame {
            Some(f) => (0..3).for_each(|i| to[i] += (f[axis + 1][i] * length) as f32),
            None => to[axis] += length as f32,
        }
        let colour = sc.color(crate::viewport::c4(colour));
        sc.guide_line(from, to, colour, 2.5);
    }
}

/// The stock as a glass block in the highlight scene: translucent faces and the twelve edges, in
/// the reference-geometry layer (depth-tested, drawn after the opaque model, no depth written, no
/// pick, no hover, not cut by a section). The box is grown by a hair so a stock face that lies on
/// a part face (offset 0) does not fight it for depth.
pub(crate) fn draw_stock(sc: &mut crate::gpu::GpuScene, app: &SolveApp) {
    draw_jaws(sc, app);
    // The simulation's material takes the stock's place.
    if crate::manufacture_sim::material_replaces_stock(app) {
        return;
    }
    // Round stock is drawn as its half section with the turned part.
    if crate::manufacture_turn_view::round_stock(app) {
        return;
    }
    let Some((lo, hi)) = stock_preview(app) else { return };
    let (stock_lo, stock_hi) = (lo, hi);
    let diagonal = (0..3).map(|i| (hi[i] - lo[i]).det_powi(2)).sum::<f64>().sqrt();
    let grow = (diagonal * 1.0e-3).max(0.01);
    let (lo, hi) = (lo.map(|v| v - grow), hi.map(|v| v + grow));
    let t = solidcraft_theme::Tokens::get();
    let base = t.origin_plane_hover;
    let fill = sc.color(crate::viewport::c4(base.gamma_multiply(46.0 / 255.0)));
    let edge = sc.color(crate::viewport::c4(base.gamma_multiply(220.0 / 255.0)));
    let frame = frame_preview(app);
    let corner = |i: usize| {
        in_model(frame, [if i & 1 == 0 { lo[0] } else { hi[0] }, if i & 2 == 0 { lo[1] } else { hi[1] }, if i & 4 == 0 { lo[2] } else { hi[2] }])
            .map(|v| v as f32)
    };
    // Each face as its four corners (bit 0 is X, 1 is Y, 2 is Z).
    const FACES: [[usize; 4]; 6] = [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]];
    for q in FACES {
        for k in [0, 1, 2, 0, 2, 3] {
            sc.guide_tri(corner(q[k]), fill);
        }
    }
    for i in 0..8usize {
        for bit in [1usize, 2, 4] {
            if i & bit == 0 {
                sc.guide_line(corner(i), corner(i | bit), edge, 1.4);
            }
        }
    }
    draw_vise(sc, app, (stock_lo, stock_hi), frame);
}

/// The holder of the setup (the open window's, live, else the stored one) when it is a vise: a
/// rectangular box about the stock, `length` of the stock's held end deep with the body behind it.
/// Round holders are drawn with the turned part.
pub(crate) fn holder_preview(app: &SolveApp) -> Option<solidcraft_machining::workholding::Workholding> {
    if !active(app) {
        return None;
    }
    if let Some(dialog) = &app.dialog
        && let crate::dialogs::Kind::ManufactureSetup(c) = &dialog.kind
    {
        return crate::dialogs_manufacture_setup::holder_of_window(app, c);
    }
    previewed_setup(app)?.workholding
}

/// The vise's box in the stock's frame: its width across X and depth across Y centred on the stock, from the
/// stock's held end `length` along Z, and its body `body_length` further out.
fn vise_box(hold: &solidcraft_machining::workholding::Workholding, stock: ([f64; 3], [f64; 3])) -> Option<([f64; 3], [f64; 3])> {
    use solidcraft_machining::workholding::{HoldEnd, HoldKind};
    if hold.kind != HoldKind::Vise {
        return None;
    }
    let (lo, hi) = stock;
    let (cx, cy) = ((lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0);
    let width = hold.diameter.max(hi[0] - lo[0]);
    let depth = if hold.depth > 0.0 { hold.depth } else { hold.diameter }.max(hi[1] - lo[1]);
    let grip = hold.length.min(hi[2] - lo[2]);
    let (z0, z1) = match hold.end {
        HoldEnd::Min => (lo[2] - hold.body_length, lo[2] + grip),
        HoldEnd::Max => (hi[2] - grip, hi[2] + hold.body_length),
    };
    Some(([cx - width / 2.0, cy - depth / 2.0, z0], [cx + width / 2.0, cy + depth / 2.0, z1]))
}

/// The jaws of a chuck that has a number of them: boxes round the stock's axis, the first on C0 (work X+), the
/// others at equal angles, from the stock's radius out to the chuck's, along the gripped length.
fn draw_jaws(sc: &mut crate::gpu::GpuScene, app: &SolveApp) {
    use solidcraft_machining::workholding::{HoldEnd, HoldKind};
    let Some(hold) = holder_preview(app).filter(|h| h.kind == HoldKind::Chuck && h.jaws > 0) else { return };
    let Some((lo, hi)) = stock_preview(app) else { return };
    let (cx, cy) = ((lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0);
    let r0 = (hi[0] - lo[0]).min(hi[1] - lo[1]) / 2.0;
    let r1 = if hold.jaw_height > 0.0 { r0 + hold.jaw_height } else { hold.diameter / 2.0 };
    if r1 <= r0 {
        return;
    }
    let grip = hold.length.min(hi[2] - lo[2]);
    let (z0, z1) = match hold.end {
        HoldEnd::Min => (lo[2], lo[2] + grip),
        HoldEnd::Max => (hi[2] - grip, hi[2]),
    };
    let width = if hold.jaw_width > 0.0 { hold.jaw_width } else { (0.35 * std::f64::consts::TAU * (r0 + r1) / 2.0 / f64::from(hold.jaws)).max(2.0) };
    let t = solidcraft_theme::Tokens::get();
    let edge = sc.color(crate::viewport::c4(t.warning));
    let frame = frame_preview(app);
    for angle in hold.jaw_angles() {
        let (sin, cos) = (angle.det_sin(), angle.det_cos());
        let corner = |i: usize| {
            let r = if i & 1 == 0 { r0 } else { r1 };
            let s = if i & 2 == 0 { -width / 2.0 } else { width / 2.0 };
            let z = if i & 4 == 0 { z0 } else { z1 };
            in_model(frame, [cx + r * cos - s * sin, cy + r * sin + s * cos, z]).map(|v| v as f32)
        };
        for i in 0..8usize {
            for bit in [1usize, 2, 4] {
                if i & bit == 0 {
                    sc.guide_line(corner(i), corner(i | bit), edge, 2.0);
                }
            }
        }
    }
}

/// The vise as an outline round the stock, in the warning colour, so the window's width and depth can be seen.
fn draw_vise(sc: &mut crate::gpu::GpuScene, app: &SolveApp, stock: ([f64; 3], [f64; 3]), frame: Option<[[f64; 3]; 4]>) {
    let Some((lo, hi)) = holder_preview(app).and_then(|hold| vise_box(&hold, stock)) else { return };
    let t = solidcraft_theme::Tokens::get();
    let edge = sc.color(crate::viewport::c4(t.warning));
    let corner = |i: usize| {
        in_model(frame, [if i & 1 == 0 { lo[0] } else { hi[0] }, if i & 2 == 0 { lo[1] } else { hi[1] }, if i & 4 == 0 { lo[2] } else { hi[2] }])
            .map(|v| v as f32)
    };
    for i in 0..8usize {
        for bit in [1usize, 2, 4] {
            if i & bit == 0 {
                sc.guide_line(corner(i), corner(i | bit), edge, 2.0);
            }
        }
    }
}

/// The levels the open operation window's Heights page describes.
fn shown_levels(app: &SolveApp) -> Vec<crate::dialogs_manufacture_heights::Level> {
    match app.dialog.as_ref().map(|dialog| &dialog.kind) {
        Some(crate::dialogs::Kind::Manufacture(c)) if active(app) => crate::dialogs_manufacture_heights::shown(c),
        _ => Vec::new(),
    }
}

/// The heights of the open operation window as planes over the stock: the levels that bound the
/// cutting filled, the travel levels as outlines.
pub(crate) fn draw_heights(sc: &mut crate::gpu::GpuScene, app: &SolveApp) {
    let t = solidcraft_theme::Tokens::get();
    for level in shown_levels(app) {
        let base = if level.cuts { t.accent } else { t.warning };
        let edge = sc.color(crate::viewport::c4(base));
        let corners = level.corners.map(|p| p.map(|v| v as f32));
        if level.cuts {
            let fill = sc.color(crate::viewport::c4(base.gamma_multiply(40.0 / 255.0)));
            for k in [0, 1, 2, 0, 2, 3] {
                sc.guide_tri(corners[k], fill);
            }
        }
        for i in 0..4 {
            sc.guide_line(corners[i], corners[(i + 1) % 4], edge, 1.8);
        }
    }
}

/// Everything [`draw_stock`], [`draw_zero`] and [`draw_heights`] draw follows.
pub(crate) fn hash_drawn(app: &SolveApp, h: &mut impl std::hash::Hasher) {
    use std::hash::Hash;
    stock_preview(app).map(|(lo, hi)| (lo.map(f64::to_bits), hi.map(f64::to_bits))).hash(h);
    zero_preview(app).map(|(at, offset)| (at.map(f64::to_bits), offset)).hash(h);
    holder_preview(app).map(|hold| format!("{hold:?}")).hash(h);
    frame_preview(app).map(|f| f.map(|v| v.map(f64::to_bits))).hash(h);
    crate::manufacture_sim::hash_material(app, h);
    for level in shown_levels(app) {
        (level.corners.map(|p| p.map(f64::to_bits)), level.cuts).hash(h);
    }
}

/// A ring and a cross at the opening of a hole.
fn hole_marker(painter: &egui::Painter, proj: &crate::viewport::Proj, at: [f64; 3], stroke: Stroke) {
    let Some(p) = proj.on_screen_at(at) else { return };
    painter.circle_stroke(p, 7.0, stroke);
    painter.line_segment([p - vec2(4.0, 0.0), p + vec2(4.0, 0.0)], stroke);
    painter.line_segment([p - vec2(0.0, 4.0), p + vec2(0.0, 4.0)], stroke);
}

/// Draw the shown toolpaths over the model: feed moves solid blue, plunges and ramps magenta, rapids thin, dashed and orange, the program zero's label, and
/// a marker at every drilled hole; while a drilling window is open, at the holes it has selected.
pub(crate) fn paint(app: &SolveApp, painter: &egui::Painter, proj: &crate::viewport::Proj) {
    if !active(app) {
        return;
    }
    crate::manufacture_turn_view::paint(app, painter, proj);
    crate::manufacture_sim::paint(app, painter, proj);
    let t = solidcraft_theme::Tokens::get();
    if let Some(seconds) = planning_seconds(app) {
        let note = tr!(app, "manufacture.planning", seconds = &format!("{seconds:.0}"));
        painter.text(
            painter.clip_rect().left_top() + vec2(t.space_12, t.space_12),
            egui::Align2::LEFT_TOP,
            note,
            egui::FontId::proportional(t.font_small),
            t.warning,
        );
    }
    if let Some((at, offset)) = zero_preview(app)
        && let Some(p) = proj.on_screen_at(at)
    {
        painter.text(
            p + vec2(t.space_6, t.space_6),
            egui::Align2::LEFT_TOP,
            tr!(app, "manufacture.zero_n", n = &(offset - 53).to_string()),
            egui::FontId::proportional(t.font_small),
            t.form_ink,
        );
    }
    for level in shown_levels(app) {
        if let Some(p) = proj.on_screen_at(level.corners[1]) {
            let colour = if level.cuts { t.accent } else { t.warning };
            painter.text(
                p + vec2(t.space_6, 0.0),
                egui::Align2::LEFT_CENTER,
                app.tr_by_id(level.label),
                egui::FontId::proportional(t.font_small),
                colour,
            );
        }
    }
    let marker = Stroke::new(1.6, t.accent);
    // While the simulation runs it draws the toolpaths itself.
    let ops = if app.manufacture.sim.is_some() { Vec::new() } else { painted(app) };
    for op in &ops {
        for at in &op.holes {
            hole_marker(painter, proj, *at, marker);
        }
    }
    if let Some(dialog) = &app.dialog
        && let crate::dialogs::Kind::Manufacture(c) = &dialog.kind
        && let Some(list) = &c.drill.holes
    {
        let picked = Stroke::new(2.2, t.sel_edge);
        for row in list.rows.iter().filter(|r| r.selected) {
            hole_marker(painter, proj, row.position, picked);
        }
    }
    let (feed, rapid, plunge) = (Stroke::new(1.8, t.accent), Stroke::new(1.0, t.warning), Stroke::new(2.2, t.principal_axis_1));
    let picked = |op: &ShownOp| {
        app.manufacture.picked.as_ref().is_some_and(|(setup, name)| *setup == op.setup && name.as_ref().is_none_or(|name| *name == op.name))
    };
    for op in &ops {
        // The picked row's toolpath is drawn heavier.
        let heavier = |stroke: Stroke| if picked(op) { Stroke::new(stroke.width + 1.6, stroke.color) } else { stroke };
        let (feed, rapid, plunge) = (heavier(feed), heavier(rapid), heavier(plunge));
        for (runs, stroke) in [(&op.feed, feed), (&op.plunge, plunge)] {
            for run in runs {
                let points: Vec<egui::Pos2> = run.iter().filter_map(|p| proj.on_screen_at(*p)).collect();
                if points.len() >= 2 {
                    painter.add(egui::Shape::line(points, stroke));
                }
            }
        }
        // Rapids are dashed, so they never read as cutting.
        for run in &op.rapid {
            let points: Vec<egui::Pos2> = run.iter().filter_map(|p| proj.on_screen_at(*p)).collect();
            if points.len() >= 2 {
                painter.extend(egui::Shape::dashed_line(&points, rapid, 5.0, 4.0));
            }
        }
    }
}
