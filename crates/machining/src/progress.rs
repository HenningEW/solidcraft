//! Progress and stop request of a long planning, handed to whoever watches the thread it runs
//! on. The planner only calls [`step`]; the caller decides what that means ([`watching`]).

use std::cell::RefCell;
use std::rc::Rc;

type Hook = Rc<dyn Fn(usize, usize) -> bool>;

thread_local! {
    static HOOK: RefCell<Option<Hook>> = const { RefCell::new(None) };
}

/// Run `f` with `hook` told each step (1-based step, steps) of the planning on this thread; it
/// answers whether to go on.
pub fn watching<R>(hook: impl Fn(usize, usize) -> bool + 'static, f: impl FnOnce() -> R) -> R {
    struct Restore(Option<Hook>);
    impl Drop for Restore {
        fn drop(&mut self) {
            let previous = self.0.take();
            HOOK.with(|h| *h.borrow_mut() = previous);
        }
    }
    let _restore = Restore(HOOK.with(|h| h.borrow_mut().replace(Rc::new(hook))));
    f()
}

/// The planner is on step `step` of `steps`. False when the watcher wants it to stop.
/// Always true when nothing watches.
pub(crate) fn step(step: usize, steps: usize) -> bool {
    let hook = HOOK.with(|h| h.borrow().clone());
    hook.is_none_or(|hook| hook(step, steps))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;

    #[test]
    fn steps_reach_the_watcher_which_can_stop_the_planning() {
        assert!(step(1, 3), "nothing watches: go on");
        let seen = Rc::new(Cell::new((0, 0)));
        let into = seen.clone();
        let stopped = watching(
            move |i, n| {
                into.set((i, n));
                i < 2
            },
            || (step(1, 3), step(2, 3)),
        );
        assert_eq!(stopped, (true, false));
        assert_eq!(seen.get(), (2, 3));
        assert!(step(3, 3), "the watch ended with its scope");
    }
}
