//! Runs that end early once a newer version of the graph has taken their place.
//!
//! A [`Run`] evaluates a graph on one thread and can be told from another that it is
//! [`outdated`](Run::outdated), and by which graph. It then goes on only as long as what it works
//! out is of use for that graph: a node that the newer graph has with the same inputs is finished
//! and kept in the cache, where the next run finds it, and any other is stopped in the middle, as
//! soon as its operator looks for it (see [`algo_core::stop`]). Nodes that were done before stay in
//! the cache too, and nothing of a stopped one gets in.

use std::collections::BTreeMap;
use std::sync::{Mutex, MutexGuard, PoisonError};
use std::time::Duration;

use algo_core::stop::{StopSign, check};

use crate::error::{GraphError, Result};
use crate::eval::{EvalCache, EvalOutput, evaluate_inner, signatures_at_all_levels};
use crate::registry::NodeRegistry;
use crate::schema::GraphDoc;

/// An evaluation that another thread can end, see the [module](self).
#[derive(Debug, Default)]
pub struct Run {
    sign: StopSign,
    now: Mutex<Now>,
}

#[derive(Debug, Default)]
struct Now {
    /// The node being worked on; `None` between two.
    step: Option<Step>,
    /// What the graph that replaces this one needs.
    wanted: Option<Wanted>,
}

/// Work on one node, or on what is shown of it. Nodes inside a group are named as
/// `group node/inner node`.
#[derive(Debug, Clone)]
pub struct Step {
    pub node: String,
    /// The signature of what comes out.
    pub signature: u64,
    /// For a result that is rough, or made from a rough one (see [`crate::rough`]): its signature
    /// if everything were in full.
    pub in_full: u64,
}

/// What a graph needs: its nodes with their signatures.
#[derive(Debug, Default, Clone)]
pub struct Wanted {
    signatures: BTreeMap<String, u64>,
    /// It is for a quick look, for which rough results do.
    rough: bool,
}

impl Wanted {
    /// What a run of `doc` needs, in full or `rough`. A graph that can't run needs nothing.
    pub fn by(doc: &GraphDoc, registry: &NodeRegistry, rough: bool) -> Self {
        Self {
            signatures: signatures_at_all_levels(doc, registry),
            rough,
        }
    }

    fn has(&self, step: &Step) -> bool {
        let wanted = self.signatures.get(&step.node);
        wanted == Some(&step.signature) || self.rough && wanted == Some(&step.in_full)
    }
}

impl Run {
    pub fn new() -> Self {
        Self::default()
    }

    /// [`evaluate_cached`](crate::evaluate_cached), or with a `rough` time
    /// [`evaluate_rough`](crate::evaluate_rough). [`GraphError::Stopped`] when it was ended; the
    /// cache then holds every node that was done.
    pub fn evaluate(
        &self,
        doc: &GraphDoc,
        registry: &NodeRegistry,
        cache: &mut EvalCache,
        rough: Option<Duration>,
    ) -> Result<EvalOutput> {
        evaluate_inner(doc, registry, Some(cache), rough, Some(self))
    }

    /// Another graph takes the place of this run's. Later calls replace what earlier ones said,
    /// but what was stopped stays so.
    pub fn outdated(&self, by: Wanted) {
        let mut now = self.now();
        if now.step.as_ref().is_some_and(|step| !by.has(step)) {
            self.sign.raise();
        }
        now.wanted = Some(by);
    }

    /// Work on a node that belongs to this run, such as the layer it is shown with:
    /// [`GraphError::Stopped`] when it isn't wanted any more, before or while `f` runs.
    pub fn work<T>(&self, step: Step, f: impl FnOnce() -> T) -> Result<T> {
        self.begin(step)?;
        let out = self.watched(f);
        self.end();
        out
    }

    /// Says what is worked on from now on, unless nobody wants it.
    pub(crate) fn begin(&self, step: Step) -> Result<()> {
        let mut now = self.now();
        if self.sign.is_raised() || now.wanted.as_ref().is_some_and(|w| !w.has(&step)) {
            return Err(GraphError::Stopped);
        }
        now.step = Some(step);
        Ok(())
    }

    /// Between two nodes nothing is stopped: whether to go on is for the next one to say.
    pub(crate) fn end(&self) {
        self.now().step = None;
    }

    pub(crate) fn watched<T>(&self, f: impl FnOnce() -> T) -> Result<T> {
        let out = self.sign.watched(|| {
            check();
            f()
        });
        out.ok_or(GraphError::Stopped)
    }

    fn now(&self) -> MutexGuard<'_, Now> {
        self.now.lock().unwrap_or_else(PoisonError::into_inner)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

    use algo_core::{CoreError, DataTree, Value, ValueType};
    use serde_json::{Value as JsonValue, json};

    use super::*;
    use crate::registry::{NodeMeta, NodeOp, OutputPortSpec, ParamAccess, port};
    use crate::{default_registry, evaluate};

    /// Gives its input back once it may, and looks for a stop until then.
    #[derive(Clone, Default)]
    struct Slow {
        begun: Arc<AtomicUsize>,
        may_end: Arc<AtomicBool>,
    }

    impl NodeOp for Slow {
        fn meta(&self) -> NodeMeta {
            NodeMeta {
                op: "test_slow".into(),
                category: "test".into(),
                description: String::new(),
                inputs: vec![port("x", ValueType::Number, ParamAccess::Item, None, "")],
                outputs: vec![OutputPortSpec {
                    name: "x".into(),
                    value_type: ValueType::Number,
                    description: String::new(),
                }],
            }
        }

        fn eval(
            &self,
            inputs: &BTreeMap<String, DataTree<Value>>,
        ) -> std::result::Result<BTreeMap<String, DataTree<Value>>, CoreError> {
            self.begun.fetch_add(1, Ordering::SeqCst);
            while !self.may_end.load(Ordering::SeqCst) {
                check();
                std::thread::sleep(Duration::from_millis(1));
            }
            Ok(BTreeMap::from([("x".into(), inputs["x"].clone())]))
        }
    }

    fn doc(graph: &JsonValue) -> GraphDoc {
        serde_json::from_value(graph.clone()).unwrap()
    }

    fn with_slow() -> (Slow, NodeRegistry) {
        let slow = Slow::default();
        let mut registry = default_registry();
        registry.register(slow.clone());
        (slow, registry)
    }

    /// Runs `graph`, and once its slow node has begun says that `newer` replaces it.
    fn replaced(
        graph: &JsonValue,
        newer: &JsonValue,
        (slow, registry): &(Slow, NodeRegistry),
        cache: &mut EvalCache,
    ) -> Result<EvalOutput> {
        let run = Run::new();
        let begun = slow.begun.load(Ordering::SeqCst);
        slow.may_end.store(false, Ordering::SeqCst);
        std::thread::scope(|scope| {
            scope.spawn(|| {
                while slow.begun.load(Ordering::SeqCst) == begun {
                    std::thread::yield_now();
                }
                run.outdated(Wanted::by(&doc(newer), registry, false));
                slow.may_end.store(
                    run.now().step.is_some() && !run.sign.is_raised(),
                    Ordering::SeqCst,
                );
            });
            run.evaluate(&doc(graph), registry, cache, None)
        })
    }

    /// `first + 1`, slowly, and `second` added to it.
    fn sum(first: f64, second: f64) -> JsonValue {
        json!({
            "nodes": [
                { "id": "before", "op": "math_add", "inputs": { "a": first, "b": 1.0 } },
                { "id": "slow", "op": "test_slow" },
                { "id": "after", "op": "math_add", "inputs": { "b": second } }
            ],
            "wires": [{ "from": "before.result", "to": "slow.x" }, { "from": "slow.x", "to": "after.a" }],
            "outputs": ["after.result"]
        })
    }

    fn number(out: &EvalOutput) -> f64 {
        out.outputs[0]
            .1
            .iter_items()
            .next()
            .unwrap()
            .as_number()
            .unwrap()
    }

    #[test]
    fn a_node_that_changed_is_stopped_and_leaves_what_was_there() {
        let setup = with_slow();
        let (slow, registry) = &setup;
        slow.may_end.store(true, Ordering::SeqCst);
        let mut cache = EvalCache::new();
        Run::new()
            .evaluate(&doc(&sum(1.0, 1.0)), registry, &mut cache, None)
            .unwrap();

        let ended = replaced(&sum(2.0, 1.0), &sum(3.0, 1.0), &setup, &mut cache);
        assert!(matches!(ended, Err(GraphError::Stopped)));
        // Back to the first graph: its slow result is still there.
        let back = Run::new()
            .evaluate(&doc(&sum(1.0, 1.0)), registry, &mut cache, None)
            .unwrap();
        assert_eq!(
            (number(&back), cache.ran()),
            (3.0, &["before".to_string()][..])
        );

        slow.may_end.store(true, Ordering::SeqCst);
        let newest = Run::new()
            .evaluate(&doc(&sum(3.0, 1.0)), registry, &mut cache, None)
            .unwrap();
        assert_eq!(number(&newest), 5.0);
    }

    #[test]
    fn a_node_that_is_still_needed_is_finished_and_used() {
        let setup = with_slow();
        let (slow, registry) = &setup;
        let mut cache = EvalCache::new();
        let ended = replaced(&sum(1.0, 1.0), &sum(1.0, 5.0), &setup, &mut cache);
        assert!(
            matches!(ended, Err(GraphError::Stopped)),
            "its last node isn't needed"
        );
        let newer = Run::new()
            .evaluate(&doc(&sum(1.0, 5.0)), registry, &mut cache, None)
            .unwrap();
        assert_eq!(
            (number(&newer), cache.ran()),
            (7.0, &["after".to_string()][..])
        );
        assert_eq!(slow.begun.load(Ordering::SeqCst), 1);

        // Nothing changed for the run but where a node stands in the window: it has its answer.
        let mut moved = sum(2.0, 1.0);
        moved["nodes"][0]["pos"] = json!([4, 5]);
        assert_eq!(
            number(&replaced(&sum(2.0, 1.0), &moved, &setup, &mut cache).unwrap()),
            4.0
        );
        // A graph that can't run needs nothing.
        let broken = json!({ "nodes": [{ "id": "slow", "op": "no_such_op" }] });
        assert!(replaced(&sum(3.0, 1.0), &broken, &setup, &mut cache).is_err());
    }

    #[test]
    fn nodes_inside_groups_are_told_apart_and_loops_end_between_passes() {
        let setup = with_slow();
        let (slow, registry) = &setup;
        let grouped = |first: f64, second: f64| {
            let inner = sum(0.0, 0.0);
            json!({
                "groups": { "both": {
                    "nodes": inner["nodes"], "wires": inner["wires"],
                    "inputs": [{ "name": "first", "to": ["before.a"] }, { "name": "second", "to": ["after.b"] }],
                    "outputs": [{ "name": "sum", "from": "after.result" }],
                } },
                "nodes": [{ "id": "g", "op": "group:both", "inputs": { "first": first, "second": second } }],
                "wires": [], "outputs": ["g.sum"]
            })
        };
        let mut cache = EvalCache::new();
        assert!(replaced(&grouped(1.0, 1.0), &grouped(1.0, 2.0), &setup, &mut cache).is_err());
        let newer = Run::new()
            .evaluate(&doc(&grouped(1.0, 2.0)), registry, &mut cache, None)
            .unwrap();
        assert_eq!(
            (number(&newer), slow.begun.load(Ordering::SeqCst)),
            (4.0, 1)
        );
        assert!(replaced(&grouped(3.0, 2.0), &grouped(4.0, 2.0), &setup, &mut cache).is_err());
        slow.may_end.store(true, Ordering::SeqCst);
        let newer = Run::new()
            .evaluate(&doc(&grouped(4.0, 2.0)), registry, &mut cache, None)
            .unwrap();
        assert_eq!(number(&newer), 7.0);

        let looped = |by: f64| {
            json!({
                "nodes": [
                    { "id": "s", "op": "loop_start", "inputs": { "data_0": 0.0, "iterations": 1000 } },
                    { "id": "slow", "op": "test_slow" },
                    { "id": "add", "op": "math_add", "inputs": { "b": by } },
                    { "id": "e", "op": "loop_end" }
                ],
                "wires": [
                    { "from": "s.loop", "to": "e.loop" }, { "from": "s.data_0", "to": "slow.x" },
                    { "from": "slow.x", "to": "add.a" }, { "from": "add.result", "to": "e.data_0" }
                ],
                "outputs": ["e.data_0"]
            })
        };
        assert!(matches!(
            replaced(&looped(1.0), &looped(2.0), &setup, &mut cache),
            Err(GraphError::Stopped)
        ));
    }

    #[test]
    fn a_rough_result_is_only_wanted_for_a_quick_look() {
        let (_, registry) = with_slow();
        let graph = doc(&sum(1.0, 1.0));
        let in_full = Wanted::by(&graph, &registry, false).signatures["slow"];
        let begin = |step: u64, rough: bool| {
            let run = Run::new();
            run.outdated(Wanted::by(&graph, &registry, rough));
            run.begin(Step {
                node: "slow".into(),
                signature: step,
                in_full,
            })
            .is_ok()
        };
        assert!(begin(in_full, false) && begin(in_full, true) && begin(7, true));
        assert!(!begin(7, false));
    }

    /// Ends real work at many moments; whatever the cache then holds must do for a full run.
    #[test]
    fn a_run_after_stopped_ones_gives_what_a_run_alone_gives() {
        let graph = |size: f64| {
            json!({
                "nodes": [
                    { "id": "block", "op": "brep_box", "inputs": { "size_x": size, "size_y": 4.0, "size_z": 2.0 } },
                    { "id": "drill", "op": "brep_cylinder", "inputs": { "radius": 0.8, "height": 6.0 } },
                    { "id": "part", "op": "brep_difference" },
                    { "id": "mesh", "op": "brep_to_mesh" },
                    { "id": "fill", "op": "tpms_lattice", "inputs": {
                        "cell_x": 1.5, "cell_y": 1.5, "cell_z": 1.5, "thickness": 0.3, "voxel_size": 0.1 } }
                ],
                "wires": [
                    { "from": "block.brep", "to": "part.a" }, { "from": "drill.brep", "to": "part.b" },
                    { "from": "part.brep", "to": "mesh.brep" }, { "from": "mesh.mesh", "to": "fill.shape" }
                ],
                "outputs": ["mesh.mesh", "fill.mesh"]
            })
        };
        let registry = default_registry();
        let meshes = |out: &EvalOutput| -> Vec<algo_core::Mesh> {
            let items = out.outputs.iter().flat_map(|(_, tree)| tree.iter_items());
            items.map(|v| v.as_mesh().unwrap().clone()).collect()
        };
        let begun = std::time::Instant::now();
        let alone = meshes(&evaluate(&doc(&graph(4.0)), &registry).unwrap());
        let whole = begun.elapsed();
        let mut cache = EvalCache::new();
        for k in 0..12 {
            let run = Run::new();
            // Every other time it is the graph that is asked for in the end.
            let size = if k % 2 == 0 {
                4.0
            } else {
                4.0 + f64::from(k) / 10.0
            };
            std::thread::scope(|scope| {
                scope.spawn(|| {
                    std::thread::sleep(whole.mul_f64(f64::from(k) / 12.0));
                    run.outdated(Wanted::default());
                });
                let _ = run.evaluate(&doc(&graph(size)), &registry, &mut cache, None);
            });
        }
        let after = Run::new()
            .evaluate(&doc(&graph(4.0)), &registry, &mut cache, None)
            .unwrap();
        assert_eq!(meshes(&after), alone);
    }
}
