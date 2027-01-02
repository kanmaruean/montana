//! Ending work that nobody waits for any more.
//!
//! The preview works a graph out again at every edit, and a single node can take many seconds. A
//! caller that may lose interest runs the work with a [`StopSign`] in sight ([`StopSign::watched`])
//! and raises it from another thread. The long loops of this crate look for it with [`check`],
//! which then unwinds to the caller, so that nothing half done is ever returned. Without a sign,
//! as in every command, export and test that doesn't set one up, `check` does nothing.
//!
//! A sign is seen on the thread it was set up on. Code that shares work out hands it on to its
//! threads ([`current`] and [`with`]; [`crate::parallel`] does), and code that catches panics uses
//! [`catch_failure`], so that a stop isn't taken for a failure to work around.

use std::any::Any;
use std::cell::RefCell;
use std::panic::{AssertUnwindSafe, catch_unwind, resume_unwind};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

/// Tells work on other threads that its result isn't wanted any more.
#[derive(Debug, Clone, Default)]
pub struct StopSign(Arc<AtomicBool>);

/// What [`check`] unwinds with.
struct Stopped;

thread_local! {
    static SIGN: RefCell<Option<StopSign>> = const { RefCell::new(None) };
}

impl StopSign {
    pub fn new() -> Self {
        Self::default()
    }

    /// Ends the work that watches this sign, at its next [`check`]. There is no way back.
    pub fn raise(&self) {
        self.0.store(true, Ordering::Relaxed);
    }

    pub fn is_raised(&self) -> bool {
        self.0.load(Ordering::Relaxed)
    }

    /// [`check`] for work on a thread that this sign can't be set up on.
    pub(crate) fn check(&self) {
        if self.is_raised() {
            leave();
        }
    }

    /// What `f` gives, or `None` when the sign ended it. A panic goes on as it was.
    pub fn watched<T>(&self, f: impl FnOnce() -> T) -> Option<T> {
        match catch_unwind(AssertUnwindSafe(|| with(Some(self.clone()), f))) {
            Ok(out) => Some(out),
            Err(why) if is_stop(why.as_ref()) => None,
            Err(panic) => resume_unwind(panic),
        }
    }
}

/// The sign that work on this thread watches, to hand on to other threads.
pub fn current() -> Option<StopSign> {
    SIGN.with_borrow(Clone::clone)
}

/// Runs `f` with `sign` in sight, as on the thread that [`current`] was asked on.
pub fn with<T>(sign: Option<StopSign>, f: impl FnOnce() -> T) -> T {
    struct Before(Option<StopSign>);
    impl Drop for Before {
        fn drop(&mut self) {
            SIGN.set(self.0.take());
        }
    }
    let _before = Before(SIGN.replace(sign));
    f()
}

/// Ends the work on this thread if nobody waits for it any more. Cheap enough for every turn of a
/// loop that does more than a few additions.
#[inline]
pub fn check() {
    if SIGN.with_borrow(|sign| sign.as_ref().is_some_and(StopSign::is_raised)) {
        leave();
    }
}

#[cold]
fn leave() {
    // Something dropped on the way out may do work of its own, and a second unwind would end the
    // whole program.
    if !std::thread::panicking() {
        resume_unwind(Box::new(Stopped));
    }
}

/// Whether what ended a piece of work, as `catch_unwind` or a thread's `join` gives it, was
/// [`check`] and not a panic.
pub fn is_stop(why: &(dyn Any + Send)) -> bool {
    why.is::<Stopped>()
}

/// What a thread gave, as its `join` tells it; a stop or a panic there goes on here.
pub fn joined<T>(ended: std::thread::Result<T>) -> T {
    ended.unwrap_or_else(|why| resume_unwind(why))
}

/// `catch_unwind` for code that goes on after a panic in `f`: a stop isn't caught.
pub fn catch_failure<T>(f: impl FnOnce() -> T) -> std::thread::Result<T> {
    catch_unwind(AssertUnwindSafe(f)).map_err(|why| {
        if is_stop(why.as_ref()) {
            resume_unwind(why);
        }
        why
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn work_ends_where_it_looks_for_a_raised_sign() {
        let sign = StopSign::new();
        assert_eq!(
            sign.watched(|| {
                check();
                1
            }),
            Some(1)
        );
        let mut turns = 0;
        let out = sign.watched(|| {
            loop {
                turns += 1;
                if turns == 5 {
                    sign.raise();
                }
                check();
            }
        });
        assert_eq!((out, turns), (None::<()>, 5));
        // Only what watches it ends.
        check();
        assert!(current().is_none());
        assert_eq!(
            StopSign::new().watched(|| {
                check();
                2
            }),
            Some(2)
        );
    }

    #[test]
    fn a_stop_is_no_failure_and_a_failure_no_stop() {
        let sign = StopSign::new();
        let caught = sign.watched(|| catch_failure(|| panic!("broken")).is_err());
        assert_eq!(caught, Some(true));
        sign.raise();
        assert_eq!(sign.watched(|| catch_failure(check).is_err()), None);
        let panic = catch_unwind(AssertUnwindSafe(|| sign.watched(|| panic!("broken"))));
        assert!(!is_stop(panic.unwrap_err().as_ref()));
    }

    #[test]
    fn what_is_dropped_on_the_way_out_may_look_too() {
        struct Busy;
        impl Drop for Busy {
            fn drop(&mut self) {
                check();
            }
        }
        let sign = StopSign::new();
        sign.raise();
        let out = sign.watched(|| {
            let _busy = Busy;
            check();
        });
        assert!(out.is_none());
    }
}
