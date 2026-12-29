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
    let secs = format!("{seconds:.0}");
    match phase {
        None => (tr!(app, "manufacture.progress.working", seconds = &secs).to_string(), String::new(), None),
        Some(p) => {
            let head = tr!(app, "manufacture.progress.operation", name = &p.label, n = &(p.index + 1).to_string(), total = &p.count.to_string());
            let step = match p.stage {
                Some((step, steps)) => tr!(app, "manufacture.progress.stage", step = &step.to_string(), steps = &steps.to_string(), seconds = &secs),
                None => tr!(app, "manufacture.progress.working", seconds = &secs),
            };
            (head.to_string(), step.to_string(), p.fraction())
        }
    }
}

pub(crate) fn show(app: &mut SolveApp, ctx: &egui::Context) {
    if let Some(planning) = app.manufacture.planning.as_ref() {
        let (phase, seconds) = planning.state();
        ctx.request_repaint_after(std::time::Duration::from_millis(100));
        if seconds < SHOWN_AFTER_SECONDS {
            return;
        }
        app.manufacture.progress_shown = true;
        let (head, step, fraction) = lines(app, phase.as_ref(), seconds);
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
            // Dropping the planning stops it. The paths stay empty until the design changes.
            app.manufacture.planning = None;
            app.manufacture.progress_shown = false;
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
    }
}
