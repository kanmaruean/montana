//! Runs of the page's graph that are under way, so that an edit can end the one it makes outdated.
//!
//! The page gives each run a name, and when its graph changes in the meantime it sends the newer
//! graph to `/api/stop` with that name. What the run still has to do is then only done as far as the
//! newer graph needs it too (see [`algo_graph::stop`]), and its request is answered with `stopped`.
//! Other windows' runs, exports and requests without a name go on to their end.

use std::collections::{BTreeMap, VecDeque};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use algo_graph::stop::{Run, Wanted};

/// Most names kept that were told to stop and aren't under way.
const MOST_EARLY: usize = 16;

#[derive(Debug, Default)]
pub struct Runs(Mutex<Named>);

#[derive(Debug, Default)]
struct Named {
    under_way: BTreeMap<String, Arc<Run>>,
    /// Told to stop before they began, as each request comes over a connection of its own, or
    /// just after they ended.
    early: VecDeque<(String, Arc<Run>)>,
}

/// A run under way, until this is dropped.
pub struct UnderWay<'a> {
    pub run: Arc<Run>,
    name: Option<String>,
    runs: &'a Runs,
}

impl Runs {
    /// A run begins. One without a name can't be stopped.
    pub fn begin(&self, name: Option<String>) -> UnderWay<'_> {
        let mut named = self.named();
        let early = named
            .early
            .iter()
            .position(|(n, _)| Some(n) == name.as_ref());
        let run = early
            .and_then(|k| named.early.remove(k))
            .map_or_else(Arc::default, |(_, run)| run);
        if let Some(name) = &name {
            named.under_way.insert(name.clone(), Arc::clone(&run));
        }
        UnderWay {
            run,
            name,
            runs: self,
        }
    }

    /// The run called `name` is outdated, by a graph that needs what is `wanted`.
    pub fn outdated(&self, name: &str, wanted: Wanted) {
        let mut named = self.named();
        if let Some(run) = named.under_way.get(name) {
            return run.outdated(wanted);
        }
        let known = named.early.iter().position(|(n, _)| n == name);
        let run = known
            .and_then(|k| named.early.remove(k))
            .map_or_else(Arc::default, |(_, run)| run);
        run.outdated(wanted);
        named.early.push_back((name.to_string(), run));
        if named.early.len() > MOST_EARLY {
            named.early.pop_front();
        }
    }

    /// Ends every run that has a name: the window is closed.
    pub fn end_all(&self) {
        for run in self.named().under_way.values() {
            run.outdated(Wanted::default());
        }
    }

    fn named(&self) -> MutexGuard<'_, Named> {
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }
}

impl Drop for UnderWay<'_> {
    fn drop(&mut self) {
        if let Some(name) = &self.name {
            self.runs.named().under_way.remove(name);
        }
    }
}
