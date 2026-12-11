//! The sandbox: one fresh Boa context per run, scripts driven with an instruction budget.

use std::future::Future;
use std::pin::pin;
use std::task::{Poll, Waker};

use boa_engine::{Context, JsString, JsValue, Script, Source, property::Attribute};
use solidcraft_machining::CamError;

use crate::Limits;

/// VM cost units between two looks at the budget. Small enough to stop a runaway within
/// milliseconds, large enough that polling costs nothing measurable.
const SLICE: u32 = 20_000;

pub(crate) const HOST: &str = include_str!("host.js");

/// A sandboxed JavaScript context with a shared instruction budget.
pub(crate) struct Sandbox {
    ctx: Context,
    slices_left: u64,
}

fn failed(what: &str, e: impl std::fmt::Display) -> CamError {
    CamError::Invalid(format!("{what}: {e}"))
}

impl Sandbox {
    pub(crate) fn new(limits: &Limits) -> Sandbox {
        let mut ctx = Context::default();
        let rt = ctx.runtime_limits_mut();
        rt.set_loop_iteration_limit(limits.loop_iterations);
        rt.set_recursion_limit(limits.recursion);
        Sandbox { ctx, slices_left: limits.max_cost / u64::from(SLICE) + 1 }
    }

    /// Makes `text` the value of the global variable `name`.
    pub(crate) fn set_text(&mut self, name: &'static str, text: &str) -> Result<(), CamError> {
        let value = JsValue::from(JsString::from(text));
        self.ctx
            .register_global_property(JsString::from(name), value, Attribute::all())
            .map_err(|e| failed("post sandbox", e))
    }

    /// Runs `source` to its end, within the budget; returns the text it evaluates to, if any.
    pub(crate) fn run(&mut self, what: &str, source: &str) -> Result<Option<String>, CamError> {
        let script = Script::parse(Source::from_bytes(source), None, &mut self.ctx).map_err(|e| failed(what, e))?;
        let value = {
            let mut future = pin!(script.evaluate_async_with_budget(&mut self.ctx, SLICE));
            let mut cx = std::task::Context::from_waker(Waker::noop());
            loop {
                match future.as_mut().poll(&mut cx) {
                    Poll::Ready(result) => break result.map_err(|e| failed(what, e))?,
                    Poll::Pending => {
                        if self.slices_left == 0 {
                            return Err(CamError::TooLarge(format!("{what}: the post script used more than its share of computing time")));
                        }
                        self.slices_left -= 1;
                    }
                }
            }
        };
        Ok(value.as_string().map(|s| s.to_std_string_escaped()))
    }
}
