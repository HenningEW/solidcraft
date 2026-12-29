//! The notice for toolpaths a design file saved that no longer stand: the model (or an operation)
//! changed since they were planned. They are not planned again on their own; this card names the
//! operations and offers to recalculate them ([`solidcraft_engine::Session::release_toolpaths`]).

use solidcraft_engine::toolpath_cache::Standing;

use crate::{SolveApp, tr};

/// The operations whose saved toolpaths do not stand, as one list for the message.
fn operation_list(app: &SolveApp) -> String {
    let mut names: Vec<&str> = app.manufacture.stale.iter().map(|s| s.op.as_str()).collect();
    names.dedup();
    names.join(", ")
}

/// Whether the model itself changed, not only an operation or the program.
fn model_changed(app: &SolveApp) -> bool {
    app.manufacture.stale.iter().any(|s| s.reason == Standing::ModelChanged)
}

/// Show the notice while there are stale toolpaths and it was not put off.
pub(crate) fn show(app: &mut SolveApp, ctx: &egui::Context) {
    if app.manufacture.stale.is_empty() || !app.manufacture.stale_notice {
        return;
    }
    let ops = operation_list(app);
    let text = if model_changed(app) {
        tr!(app, "manufacture.stale.model", ops = &ops).to_string()
    } else {
        tr!(app, "manufacture.stale.other", ops = &ops).to_string()
    };
    let (closed, action) = crate::ui_kit::Window::new(egui::Id::new("sc_manufacture_stale"), "settings", tr!(app, "manufacture.stale.title"))
        .fields()
        .actions(tr!(app, "manufacture.stale.recalc"), tr!(app, "manufacture.stale.later"), None)
        .show(ctx, true, |ui| {
            ui.label(&text);
        });
    if action == crate::ui_kit::Action::Ok {
        recalculate(app);
    } else if closed {
        app.manufacture.stale_notice = false;
    }
}

/// Plan the held toolpaths now: the hold ends and the view plans what stands no longer.
pub(crate) fn recalculate(app: &mut SolveApp) {
    app.session.release_toolpaths();
    app.manufacture.stale.clear();
    app.manufacture.stale_notice = false;
    app.manufacture.shown_revision = None;
}
