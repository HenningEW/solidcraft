//! The window that shows a manufacture computation running: after OK closes an operation's
//! window the toolpaths are planned beside the window thread ([`crate::manufacture`]), and this
//! card names the operation and how far it is. When the planning ends the card gives way to a result
//! window (what each operation made: moves, path length, time, removal rate, warnings, errors); it stays
//! until it is closed when something is wrong. A planning too quick for the card is said in the status line.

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
                // A fixed least width: the lines change with every phase and would resize the card.
                ui.set_min_width(340.0);
                ui.label(head);
                match fraction {
                    Some(f) => {
                        crate::ui_kit::progress(ui, "manufacture", f);
                        ui.label(format!("{:.0} %", f * 100.0));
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
    show_result(app, ctx);
}

/// How long a result without warnings or errors stays before it closes itself (seconds); at least this long, or until it is closed.
const CLEAN_RESULT_SECONDS: f64 = 6.0;

/// One operation's line in the result, and whether it has to stay until it is closed.
fn result_row(app: &SolveApp, row: &crate::manufacture::ResultRow) -> String {
    let time = row.minutes.map_or_else(|| "–".to_owned(), |m| format!("{m:.1}"));
    tr!(app, "manufacture.result.row", name = &row.name, moves = &row.moves.to_string(), length = &format!("{:.1}", row.length), time = &time)
        .to_string()
}

/// What the planning of the shown operations made: said in a window when the card was shown, else in the status line.
/// Called when a planning is over; `card` says the progress card was on screen.
pub(crate) fn finished(app: &mut SolveApp, card: bool) {
    let rows: Vec<crate::manufacture::ResultRow> = app.manufacture.shown.iter().map(crate::manufacture::ResultRow::of).collect();
    if rows.is_empty() {
        return;
    }
    if card {
        app.manufacture.result = Some(crate::manufacture::PlanResult { at: crate::now_ms(), rows });
        return;
    }
    let problems = rows.iter().filter(|r| r.error.is_some() || !r.warnings.is_empty()).count();
    let moves: usize = rows.iter().map(|r| r.moves).sum();
    let minutes: f64 = rows.iter().filter_map(|r| r.minutes).sum();
    let (text, error) = if problems > 0 {
        let first = rows
            .iter()
            .find_map(|r| r.error.as_ref().map(|e| format!("{}: {e}", r.name)).or_else(|| r.warnings.first().map(|w| format!("{}: {w}", r.name))));
        (
            tr!(
                app,
                "manufacture.result.toast_problem",
                n = &problems.to_string(),
                total = &rows.len().to_string(),
                first = &first.unwrap_or_default()
            )
            .to_string(),
            rows.iter().any(|r| r.error.is_some()),
        )
    } else if let [one] = rows.as_slice() {
        (tr!(app, "manufacture.result.toast_one", summary = &result_row(app, one)).to_string(), false)
    } else {
        (
            tr!(app, "manufacture.result.toast_many", n = &rows.len().to_string(), moves = &moves.to_string(), time = &format!("{minutes:.1}"))
                .to_string(),
            false,
        )
    };
    app.set_localized_status(text, error);
}

/// The result window: it stays when something is wrong, else for a few seconds, and it closes with its button.
fn show_result(app: &mut SolveApp, ctx: &egui::Context) {
    let Some(result) = app.manufacture.result.as_ref() else { return };
    let problem = result.rows.iter().any(|r| r.error.is_some() || !r.warnings.is_empty());
    let age = ((crate::now_ms() - result.at) / 1000.0).max(0.0);
    if !problem && age >= CLEAN_RESULT_SECONDS {
        app.manufacture.result = None;
        return;
    }
    if !problem {
        ctx.request_repaint_after(std::time::Duration::from_millis(500));
    }
    let title = if problem { tr!(app, "manufacture.result.title_problem") } else { tr!(app, "manufacture.result.title") }.to_string();
    let t = solidcraft_theme::Tokens::get();
    let blocks: Vec<(String, Option<String>, Vec<String>, Option<String>)> = result
        .rows
        .iter()
        .map(|r| {
            let head = if r.error.is_some() {
                tr!(app, "manufacture.progress.failed_row", name = &r.name, why = r.error.as_deref().unwrap_or_default()).to_string()
            } else {
                result_row(app, r)
            };
            let rate = r
                .rate
                .map(|(mean, peak)| tr!(app, "manufacture.result.rate", mean = &format!("{mean:.1}"), peak = &format!("{peak:.1}")).to_string());
            let warnings = r.warnings.iter().map(|w| tr!(app, "manufacture.result.warning", text = w).to_string()).collect();
            (head, r.error.clone(), warnings, rate)
        })
        .collect();
    let (closed, _) = crate::ui_kit::Window::new(egui::Id::new("sc_manufacture_result"), "settings", &title)
        .fields()
        .actions("", tr!(app, "manufacture.library.close"), None)
        .show(ctx, true, |ui| {
            ui.set_min_width(360.0);
            for (head, error, warnings, rate) in &blocks {
                if error.is_some() {
                    ui.colored_label(t.error, head);
                } else {
                    ui.label(head);
                }
                if let Some(rate) = rate {
                    ui.label(rate);
                }
                for w in warnings {
                    ui.colored_label(t.warning, w);
                }
            }
        });
    if closed {
        app.manufacture.result = None;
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
