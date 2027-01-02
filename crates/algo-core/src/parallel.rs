//! Work shared out over the processor's cores.
//!
//! What comes out never depends on how many there are: every part writes to its own place, and
//! whatever is put together from parts is put together in their order.

use std::cell::Cell;
use std::ops::Range;
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

use crate::stop;

/// Most threads one piece of work gets.
const MOST_THREADS: usize = 16;
/// Parts for each thread, so that one with little to do in its part takes another.
const PARTS_EACH: usize = 4;

thread_local! {
    /// Most cores that work begun on this thread may use.
    static LIMIT: Cell<usize> = const { Cell::new(MOST_THREADS) };
}

/// Cores that work begun on this thread may use.
pub fn cores() -> usize {
    let most = LIMIT.get();
    if most < 2 {
        return 1;
    }
    std::thread::available_parallelism()
        .map_or(1, |n| n.get())
        .min(most)
}

/// Runs `f` with at most `most` cores for the work it begins on this thread: for callers that run
/// several things side by side themselves, each of which would otherwise take all cores.
pub fn with_cores<T>(most: usize, f: impl FnOnce() -> T) -> T {
    struct Before(usize);
    impl Drop for Before {
        fn drop(&mut self) {
            LIMIT.set(self.0);
        }
    }
    let _before = Before(LIMIT.replace(most.clamp(1, MOST_THREADS)));
    f()
}

/// How many threads to share `work` units out to, when it takes `each` of them to be worth one.
pub(crate) fn threads_for(work: usize, each: usize) -> usize {
    match work / each {
        0 | 1 => 1,
        worth => cores().min(worth),
    }
}

/// `0..len` in equal parts for `threads`, in order; one part for one thread.
pub(crate) fn parts(len: usize, threads: usize) -> Vec<Range<usize>> {
    let count = if threads < 2 { 1 } else { threads * PARTS_EACH };
    let size = len.div_ceil(count).max(1);
    (0..len.div_ceil(size))
        .map(|k| k * size..((k + 1) * size).min(len))
        .collect()
}

/// Runs `work` on `threads` threads, this one among them. A panic goes on as it was, and so does a
/// stop (see [`crate::stop`]).
pub(crate) fn run(threads: usize, work: impl Fn() + Sync) {
    if threads < 2 {
        return work();
    }
    let sign = stop::current();
    std::thread::scope(|scope| {
        let others: Vec<_> = (1..threads)
            .map(|_| scope.spawn(|| stop::with(sign.clone(), || with_cores(1, &work))))
            .collect();
        with_cores(1, &work);
        for other in others {
            stop::joined(other.join());
        }
    });
}

/// `f` of every item, in the order of the items.
pub(crate) fn map<I: Sync, T: Send>(
    items: &[I],
    threads: usize,
    f: impl Fn(&I) -> T + Sync,
) -> Vec<T> {
    let f = |item| {
        stop::check();
        f(item)
    };
    if threads < 2 || items.len() < 2 {
        return items.iter().map(f).collect();
    }
    let next = AtomicUsize::new(0);
    let done = Mutex::new(Vec::with_capacity(items.len()));
    run(threads.min(items.len()), || {
        loop {
            let k = next.fetch_add(1, Ordering::Relaxed);
            let Some(item) = items.get(k) else { break };
            let out = f(item);
            done.lock()
                .expect("nothing panics while it is held")
                .push((k, out));
        }
    });
    let mut done = done.into_inner().expect("every thread has ended");
    done.sort_unstable_by_key(|(k, _)| *k);
    done.into_iter().map(|(_, out)| out).collect()
}

/// Fills `data`, rows of `row` values, in parts of whole rows: `f` gets the rows of a part and
/// their values.
pub(crate) fn fill<T: Send>(
    data: &mut [T],
    row: usize,
    threads: usize,
    f: impl Fn(Range<usize>, &mut [T]) + Sync,
) {
    let f = |rows, part: &mut [T]| {
        stop::check();
        f(rows, part);
    };
    let mut left = Vec::new();
    let mut rest = data;
    for rows in parts(rest.len() / row, threads) {
        let (part, after) = rest.split_at_mut(rows.len() * row);
        rest = after;
        left.push((rows, part));
    }
    if threads < 2 || left.len() < 2 {
        return left.into_iter().for_each(|(rows, part)| f(rows, part));
    }
    left.reverse();
    let threads = threads.min(left.len());
    let left = Mutex::new(left);
    run(threads, || {
        loop {
            let part = left.lock().expect("nothing panics while it is held").pop();
            let Some((rows, part)) = part else { break };
            f(rows, part);
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parts_cover_everything_once_and_in_order() {
        for (len, threads) in [(0, 4), (1, 4), (7, 1), (7, 3), (100, 3), (1000, 16)] {
            let all: Vec<usize> = parts(len, threads).into_iter().flatten().collect();
            assert_eq!(all, (0..len).collect::<Vec<_>>());
        }
        let squares = map(&(0..100).collect::<Vec<usize>>(), 7, |k| k * k);
        assert!(squares.iter().enumerate().all(|(k, &s)| s == k * k));
        let mut data = vec![0; 30 * 7];
        fill(&mut data, 7, 5, |rows, part| {
            for (row, values) in rows.zip(part.chunks_mut(7)) {
                values.fill(row);
            }
        });
        assert!(data.iter().enumerate().all(|(i, &v)| v == i / 7));
    }

    #[test]
    fn limits_hold_inside_and_end_with_the_call() {
        with_cores(1, || {
            assert_eq!(cores(), 1);
            assert_eq!(threads_for(1_000_000, 1), 1);
        });
        let before = cores();
        let inside = map(&[0; 8], 4, |_| cores());
        assert_eq!(inside, [1; 8], "parts don't share out their own work again");
        assert_eq!(cores(), before);
        assert_eq!(threads_for(10, 100), 1, "too little to share out");
    }

    #[test]
    fn a_stop_reaches_every_thread_and_ends_the_whole() {
        for threads in [1, 4] {
            let sign = stop::StopSign::new();
            let begun = AtomicUsize::new(0);
            let out = sign.watched(|| {
                map(&[0; 1000], threads, |_| {
                    if begun.fetch_add(1, Ordering::SeqCst) == 10 {
                        sign.raise();
                    }
                    assert!(stop::current().is_some());
                })
            });
            assert!(out.is_none());
            assert!(
                begun.into_inner() <= 11 + threads,
                "each thread ends at its next part"
            );
        }
    }

    #[test]
    #[should_panic(expected = "part 5")]
    fn a_panic_keeps_its_message() {
        map(&(0..50).collect::<Vec<usize>>(), 2, |&k| {
            assert!(k != 5, "part {k}")
        });
    }
}
