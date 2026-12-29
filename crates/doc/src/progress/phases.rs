//! What a long computation (CAM toolpath planning) is on, for a progress window: a name, its
//! place among several, and the step inside it. Cheap to report; nothing happens unless the
//! work is watched ([`super::watch`]).

use super::{CURRENT, Progress};

/// The part of a computation being worked on.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Phase {
    /// What is computed (an operation's name).
    pub label: String,
    /// Its place from 0 among `count`.
    pub index: usize,
    pub count: usize,
    /// The step inside it, 1-based: (step, steps), when the computation reports them.
    pub stage: Option<(usize, usize)>,
}

impl Phase {
    /// How far the whole is, 0 to 1: finished parts plus the share of the current one.
    /// `None` without a count.
    pub fn fraction(&self) -> Option<f32> {
        if self.count == 0 {
            return None;
        }
        let inside = match self.stage {
            Some((step, steps)) if steps > 0 => (step.saturating_sub(1).min(steps) as f64) / steps as f64,
            _ => 0.0,
        };
        Some((((self.index.min(self.count) as f64) + inside) / self.count as f64).clamp(0.0, 1.0) as f32)
    }
}

impl Progress {
    /// What the watched computation is on, as [`phase`] and [`stage`] reported it.
    pub fn phase(&self) -> Option<Phase> {
        self.phase.lock().ok().and_then(|p| p.clone())
    }
}

/// Tell the watcher the computation is on part `index` (from 0) of `count`, called `label`;
/// the step inside it starts over.
pub fn phase(label: &str, index: usize, count: usize) {
    with(|slot| *slot = Some(Phase { label: label.to_owned(), index, count, stage: None }));
}

/// Tell the watcher the current part is on step `step` of `steps` (1-based, such as a depth
/// pass of a roughing).
pub fn stage(step: usize, steps: usize) {
    with(|slot| {
        if let Some(p) = slot {
            p.stage = Some((step.min(steps), steps));
        }
    });
}

fn with(f: impl FnOnce(&mut Option<Phase>)) {
    CURRENT.with(|c| {
        if let Some(cur) = c.borrow().as_ref()
            && let Ok(mut slot) = cur.progress.phase.lock()
        {
            f(&mut slot);
        }
    });
}

#[cfg(test)]
mod tests {
    use super::super::watch;
    use super::*;
    use std::sync::Arc;

    #[test]
    fn a_watched_computation_reports_its_part_and_step_and_unwatched_ones_nothing() {
        phase("ignored", 0, 1);
        let p = Arc::new(Progress::default());
        assert_eq!(p.phase(), None);
        watch(p.clone(), || {
            phase("Rough", 1, 4);
            assert_eq!(p.phase().and_then(|x| x.fraction()), Some(0.25));
            stage(3, 10);
            let now = p.phase().unwrap_or_else(|| Phase { label: String::new(), index: 0, count: 0, stage: None });
            assert_eq!((now.label.as_str(), now.stage), ("Rough", Some((3, 10))));
            // Two of ten steps are done: a fifth of the way through the second quarter.
            assert!((now.fraction().unwrap_or(0.0) - 0.30).abs() < 1e-6);
            phase("Contour", 2, 4);
            assert_eq!(p.phase().map(|x| x.stage), Some(None), "a new part starts its steps over");
        });
        assert_eq!(Phase { label: String::new(), index: 0, count: 0, stage: None }.fraction(), None);
    }
}
