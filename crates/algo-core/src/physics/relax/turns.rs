//! Threads that go through the same few parts of a model thousands of times, and what they use to
//! show each other numbers on the way.

use std::sync::atomic::Ordering::{AcqRel, Acquire, Relaxed, Release};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize};

use glam::DVec3;

use crate::{parallel, stop};

/// Looks at the turn before a waiting thread lets others have its core.
const LOOKS: usize = 500;

/// Takes `parts` parts through turns on `threads` threads: `part` is called once for each turn and
/// part, and when all parts are done with a turn, `between` once, which says whether there is
/// another turn. Nothing of a turn overlaps with `between` or another turn.
pub(super) fn take_turns(
    threads: usize,
    parts: usize,
    part: impl Fn(usize, usize) + Sync,
    between: impl Fn(usize) -> bool + Sync,
) {
    /// Ends the work of all threads when one leaves, by a stop or a panic too.
    struct Leaving<'a>(&'a AtomicBool);
    impl Drop for Leaving<'_> {
        fn drop(&mut self) {
            self.0.store(true, Release);
        }
    }
    let turn = Apart(AtomicUsize::new(0));
    let left = Apart(AtomicUsize::new(parts));
    let over = Apart(AtomicBool::new(false));
    // Turns that each part was taken for.
    let taken: Vec<_> = (0..parts).map(|_| Apart(AtomicUsize::new(0))).collect();
    let arrived = AtomicUsize::new(0);
    parallel::run(threads, || {
        let _leaving = Leaving(&over.0);
        let me = arrived.fetch_add(1, Relaxed);
        let mine = me * parts / threads..(me + 1) * parts / threads;
        // Its own parts first, whose data is in its cache, then those of others, which begin at
        // the other end.
        let order: Vec<usize> = mine
            .clone()
            .chain((mine.end..parts).chain(0..mine.start).rev())
            .collect();
        let mut now = 0;
        loop {
            stop::check();
            for &k in &order {
                let free = &taken[k].0;
                // Fails when another thread has it, and when this one is late and the turn is over.
                if free.load(Relaxed) != now
                    || free
                        .compare_exchange(now, now + 1, Relaxed, Relaxed)
                        .is_err()
                {
                    continue;
                }
                part(now, k);
                if left.0.fetch_sub(1, AcqRel) == 1 {
                    if !between(now) {
                        return;
                    }
                    left.0.store(parts, Relaxed);
                    turn.0.store(now + 1, Release);
                }
            }
            let mut looks = 0;
            loop {
                let next = turn.0.load(Acquire);
                if next != now {
                    now = next;
                    break;
                }
                if over.0.load(Acquire) {
                    return;
                }
                looks += 1;
                if looks < LOOKS {
                    std::hint::spin_loop();
                } else {
                    std::thread::yield_now();
                }
            }
        }
    });
}

/// Keeps what threads write to at once out of each other's cache lines.
#[repr(align(128))]
pub(super) struct Apart<T>(pub T);

/// A number that one thread writes and others read, in different turns.
#[derive(Default)]
pub(super) struct Shown(AtomicU64);

impl Shown {
    pub fn set(&self, x: f64) {
        self.0.store(x.to_bits(), Relaxed);
    }

    pub fn get(&self) -> f64 {
        f64::from_bits(self.0.load(Relaxed))
    }
}

/// A point like that.
#[derive(Default)]
pub(super) struct Place([Shown; 3]);

impl Place {
    pub fn set(&self, p: DVec3) {
        self.0[0].set(p.x);
        self.0[1].set(p.y);
        self.0[2].set(p.z);
    }

    pub fn get(&self) -> DVec3 {
        DVec3::new(self.0[0].get(), self.0[1].get(), self.0[2].get())
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Mutex;

    use super::*;

    #[test]
    fn each_part_is_taken_once_in_each_turn() {
        for (threads, parts) in [(1, 1), (1, 5), (2, 2), (3, 7), (7, 7), (7, 20)] {
            let counts: Vec<_> = (0..parts).map(|_| AtomicUsize::new(0)).collect();
            let turns = Mutex::new(Vec::new());
            take_turns(
                threads,
                parts,
                |turn, k| {
                    assert_eq!(counts[k].fetch_add(1, Relaxed), turn);
                },
                |turn| {
                    assert!(counts.iter().all(|c| c.load(Relaxed) == turn + 1));
                    turns.lock().unwrap().push(turn);
                    turn + 1 < 300
                },
            );
            assert_eq!(*turns.lock().unwrap(), (0..300).collect::<Vec<_>>());
        }
    }

    #[test]
    fn a_stop_or_a_panic_ends_all_threads() {
        for threads in [1, 4] {
            let sign = stop::StopSign::new();
            let out = sign.watched(|| {
                take_turns(
                    threads,
                    8,
                    |turn, k| {
                        if (turn, k) == (20, 5) {
                            sign.raise();
                        }
                    },
                    |_| true,
                );
            });
            assert!(out.is_none());
            for in_between in [false, true] {
                let out = stop::catch_failure(|| {
                    take_turns(
                        threads,
                        8,
                        |turn, k| assert!(in_between || (turn, k) != (20, 5)),
                        |turn| {
                            assert!(turn < 30);
                            true
                        },
                    );
                });
                assert!(out.is_err());
            }
        }
    }
}
