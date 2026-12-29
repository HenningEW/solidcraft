//! The window that shows a manufacture computation running: after OK closes an operation's
//! window the toolpaths are planned beside the window thread ([`crate::manufacture`]), and this
//! card names the operation and how far it is. It closes itself when the planning ends; when an
//! operation could not be planned it stays, saying why, until it is closed.

use solidcraft_engine::doc::progress::Phase;

use crate::{SolveApp, tr};

/// How long the planning runs before the card shows: a quick one needs none.
const SHOWN_AFTER_SECONDS: f64 = 0.15;

/// The text and the bar of a planning that is on `phase`, `seconds` into it.
/// `(operation line, step line, fraction)`; the fraction is `None` while nothing was reported.
pub(crate) fn lines(app: &SolveApp, phase: Option<&Phase>, seconds: f64) -> (String, String, Option<f32>) {
    lines_of(app, phase, seconds, false)
}

/// As [`lines`]; with `moves` the step is a move of the cutter's path, not a depth step.
pub(crate) fn lines_of(app: &SolveApp, phase: Option<&Phase>, seconds: f64, moves: bool) -> (String, String, Option<f32>) {
    let secs = format!("{seconds:.0}");
    match phase {
        None => (tr!(app, "manufacture.progress.working", seconds = &secs).to_string(), String::new(), None),
        Some(p) => {
            let head = tr!(app, "manufacture.progress.operation", name = &p.label, n = &(p.index + 1).to_string(), total = &p.count.to_string());
            let step = match p.stage {
                Some((step, steps)) if moves => {
                    tr!(app, "manufacture.progress.moves", step = &step.to_string(), steps = &steps.to_string(), seconds = &secs)
                }
                Some((step, steps)) => tr!(app, "manufacture.progress.stage", step = &step.to_string(), steps = &steps.to_string(), seconds = &secs),
                None => tr!(app, "manufacture.progress.working", seconds = &secs),
            };
            (head.to_string(), step.to_string(), p.fraction())
        }
    }
}

/// What the card is for.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Work {
    /// The toolpaths of the shown operations.
    Planning,
    /// The toolpaths of a simulation that is starting.
    SimPlanning,
    /// The material the simulation takes off, being run through the program.
    Material,
}

/// What the material of the simulation is on while its first run through the program is not over:
/// the operation (name, place) and the move in it, and the seconds it has run.
fn material_phase(app: &SolveApp) -> Option<(Phase, f64)> {
    let sim = app.manufacture.sim.as_ref()?;
    let m = sim.material.as_ref().filter(|m| !m.done && m.failed.is_none() && m.busy())?;
    let (op, count, done, points) = m.frontier_place();
    let label = sim.plan_names.get(op).cloned().unwrap_or_default();
    let stage = (points > 0).then(|| ((done + 1).min(points), points));
    Some((Phase { label, index: op, count, stage }, ((crate::now_ms() - sim.started) / 1000.0).max(0.0)))
}

pub(crate) fn show(app: &mut SolveApp, ctx: &egui::Context) {
    let running = if let Some(planning) = app.manufacture.planning.as_ref() {
        let (phase, seconds) = planning.state();
        Some((Work::Planning, phase, seconds))
    } else if let Some(job) = app.manufacture.sim_job.as_ref() {
        let (phase, seconds) = job.state();
        Some((Work::SimPlanning, phase, seconds))
    } else {
        material_phase(app).map(|(phase, seconds)| (Work::Material, Some(phase), seconds))
    };
    if let Some((work, phase, seconds)) = running {
        ctx.request_repaint_after(std::time::Duration::from_millis(100));
        if seconds < SHOWN_AFTER_SECONDS {
            return;
        }
        if work == Work::Planning {
            app.manufacture.progress_shown = true;
        }
        let (head, step, fraction) = lines_of(app, phase.as_ref(), seconds, work != Work::Planning);
        let mut cancel = false;
        crate::ui_kit::Window::new(egui::Id::new("sc_manufacture_progress"), "settings", tr!(app, "manufacture.progress.title")).show_passive_body(
            ctx,
            |ui| {
                ui.label(head);
                match fraction {
                    Some(f) => {
                        crate::ui_kit::progress(ui, "manufacture", f);
                    }
                    None => {
                        ui.spinner();
                    }
                }
                if !step.is_empty() {
                    ui.label(step);
                }
                cancel = crate::ui_kit::button(ui, app.tr_label("Cancel"), crate::ui_kit::Button::Normal).clicked();
            },
        );
        if cancel {
            match work {
                // Dropping the planning stops it. The paths stay empty until the design changes.
                Work::Planning => {
                    app.manufacture.planning = None;
                    app.manufacture.progress_shown = false;
                }
                Work::SimPlanning => app.manufacture.sim_job = None,
                // The material's thread ends with the simulation.
                Work::Material => app.manufacture.sim = None,
            }
            let text = tr!(app, "manufacture.progress.cancelled").to_string();
            app.set_status(text, false);
        }
        return;
    }
    if app.manufacture.planning_errors.is_empty() {
        return;
    }
    let rows: Vec<String> = app
        .manufacture
        .planning_errors
        .iter()
        .map(|(name, why)| tr!(app, "manufacture.progress.failed_row", name = name, why = why).to_string())
        .collect();
    let mut close = false;
    let (closed, _) =
        crate::ui_kit::Window::new(egui::Id::new("sc_manufacture_progress_failed"), "settings", tr!(app, "manufacture.progress.failed_title"))
            .fields()
            .actions("", tr!(app, "manufacture.library.close"), None)
            .show(ctx, true, |ui| {
                for row in &rows {
                    ui.colored_label(solidcraft_theme::Tokens::get().error, row);
                }
            });
    close |= closed;
    if close {
        app.manufacture.planning_errors.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_card_names_the_operation_and_its_step_and_knows_how_far_it_is() {
        let h = crate::scenario::Harness::new();
        let phase = Phase { label: "Rough".into(), index: 0, count: 2, stage: Some((5, 12)) };
        let (head, step, fraction) = lines(&h.app, Some(&phase), 3.0);
        assert!(head.contains("Rough"), "{head}");
        assert!(step.contains("5") && step.contains("12"), "{step}");
        assert!((fraction.unwrap_or(0.0) - (4.0 / 12.0) / 2.0).abs() < 1e-6);
        assert_eq!(lines(&h.app, None, 1.0).2, None);
        // A simulation names its steps moves.
        let (_, moves, _) = lines_of(&h.app, Some(&phase), 3.0, true);
        assert_ne!(moves, step);
        assert!(moves.contains("5") && moves.contains("12"), "{moves}");
    }
}
