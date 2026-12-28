//! What the thread milling window holds and shows besides the common fields of an operation window
//! ([`crate::dialogs_manufacture`]): internal or external threads, the thread's size and the passes.
//! An empty size field leaves that value to the engine (the model's thread, else ISO metric coarse).

use crate::SolveApp;
use crate::dialogs::shown_expr;
use crate::dialogs::tool_body::ToolBody;
use crate::dialogs_manufacture::{Operation, number};
use crate::tool_form::Field;
use serde_json::{Value, json};
use solidcraft_engine::doc::expr::Kind as ValueKind;
use solidcraft_engine::doc::machining::{CamThreadHand, CamThreadParams};

/// What a thread milling window holds.
#[derive(Clone, Debug)]
pub struct ThreadUi {
    /// Threads on bosses; else in holes.
    pub external: bool,
    pub diameter: String,
    pub pitch: String,
    pub length: String,
    /// An index into automatic, right, left.
    pub hand: usize,
    pub passes: String,
    pub spring_passes: String,
    pub allowance: String,
    pub lead_clearance: String,
}

impl ThreadUi {
    pub(crate) fn new() -> ThreadUi {
        ThreadUi {
            external: false,
            diameter: String::new(),
            pitch: String::new(),
            length: String::new(),
            hand: 0,
            passes: "2".into(),
            spring_passes: "0".into(),
            allowance: "0 mm".into(),
            lead_clearance: "1 mm".into(),
        }
    }

    /// The window opened on a stored operation.
    pub(crate) fn of(params: &CamThreadParams, external: bool) -> ThreadUi {
        let length = |e: &str| shown_expr(e, ValueKind::Length);
        let optional = |e: &Option<solidcraft_engine::doc::Expr>| e.as_ref().map_or_else(String::new, |e| length(e.as_str()));
        ThreadUi {
            external,
            diameter: optional(&params.diameter),
            pitch: optional(&params.pitch),
            length: optional(&params.length),
            hand: match params.hand {
                None => 0,
                Some(CamThreadHand::Right) => 1,
                Some(CamThreadHand::Left) => 2,
            },
            passes: params.passes.to_string(),
            spring_passes: params.spring_passes.to_string(),
            allowance: length(&params.allowance),
            lead_clearance: length(&params.lead_clearance),
        }
    }

    /// The fields a decimal comma may be typed into.
    pub(crate) fn texts(&mut self) -> [&mut String; 5] {
        [&mut self.diameter, &mut self.pitch, &mut self.length, &mut self.allowance, &mut self.lead_clearance]
    }

    /// The thread settings of `machining.op.thread`. `length` turns a typed text into the
    /// command's expression.
    pub(crate) fn write(&self, app: &SolveApp, length: impl Fn(&str) -> String, params: &mut Value) -> Result<(), String> {
        for (key, text) in [
            ("diameter", &self.diameter),
            ("pitch", &self.pitch),
            ("length", &self.length),
            ("allowance", &self.allowance),
            ("lead_clearance", &self.lead_clearance),
        ] {
            if !text.trim().is_empty() {
                params[key] = json!(length(text));
            }
        }
        match self.hand {
            1 => params["hand"] = json!("right"),
            2 => params["hand"] = json!("left"),
            _ => {}
        }
        for (key, text, what) in
            [("passes", &self.passes, "manufacture.thread.passes"), ("spring_passes", &self.spring_passes, "manufacture.thread.spring_passes")]
        {
            let whole = number(text)
                .filter(|n| (0.0..=100.0).contains(n) && n.fract() == 0.0)
                .ok_or_else(|| tr!(app, "manufacture.needs_number", what = app.tr_by_id(what)).to_owned())?;
            params[key] = json!(whole as u32);
        }
        Ok(())
    }
}

/// Internal or external, at the top of the Tool page.
pub(crate) fn type_row(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    let types = [tr!(app, "manufacture.thread.internal"), tr!(app, "manufacture.thread.external")];
    host.show([Field::binary("manufacture_thread_type", tr!(app, "manufacture.thread.type"), &mut c.thread.external, types)])
}

/// The thread's size and the passes.
pub(crate) fn steps_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    let t = &mut c.thread;
    let external = t.external;
    let auto = tr!(app, "manufacture.automatic");
    let mut fields = vec![
        Field::expr("manufacture_thread_diameter", tr!(app, "manufacture.thread.diameter"), &mut t.diameter, auto)
            .with_help(tr!(app, "manufacture.thread.diameter_help")),
        Field::expr("manufacture_thread_pitch", tr!(app, "manufacture.pitch"), &mut t.pitch, auto)
            .with_help(tr!(app, "manufacture.thread.pitch_help")),
        Field::expr("manufacture_thread_length", tr!(app, "manufacture.thread.length"), &mut t.length, auto)
            .with_help(tr!(app, "manufacture.thread.length_help")),
        Field::expr("manufacture_thread_passes", tr!(app, "manufacture.thread.passes"), &mut t.passes, "")
            .with_help(tr!(app, "manufacture.thread.passes_help")),
        Field::expr("manufacture_thread_spring", tr!(app, "manufacture.thread.spring_passes"), &mut t.spring_passes, "")
            .with_help(tr!(app, "manufacture.thread.spring_passes_help")),
        Field::expr("manufacture_thread_allowance", tr!(app, "manufacture.thread.allowance"), &mut t.allowance, "")
            .with_help(tr!(app, "manufacture.thread.allowance_help")),
    ];
    if external {
        fields.push(
            Field::expr("manufacture_thread_lead", tr!(app, "manufacture.thread.lead_clearance"), &mut t.lead_clearance, "")
                .with_help(tr!(app, "manufacture.thread.lead_clearance_help")),
        );
    }
    host.show(fields)
}

/// The thread's hand and the cut direction.
pub(crate) fn options_page(app: &SolveApp, host: &mut impl ToolBody, c: &mut Operation) -> bool {
    let hands = [tr!(app, "manufacture.automatic"), tr!(app, "manufacture.thread.right"), tr!(app, "manufacture.thread.left")];
    let directions = [tr!(app, "manufacture.climb"), tr!(app, "manufacture.conventional")];
    host.show([
        Field::choice("manufacture_thread_hand", tr!(app, "manufacture.thread.hand"), &mut c.thread.hand, &hands)
            .with_help(tr!(app, "manufacture.thread.hand_help")),
        Field::binary("manufacture_direction", tr!(app, "manufacture.direction"), &mut c.conventional, directions),
    ])
}
