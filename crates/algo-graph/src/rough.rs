//! Rough lattices and pipes, for a window that draws a model again while a slider is dragged.
//!
//! `multipipe`, `lattice_mesh` and `tpms_lattice` sample space in cells of `voxel_size`, and take
//! most of a graph's time. [`evaluate_rough`] gives those that take long bigger cells. The result
//! is only for looking at, so three things are kept apart:
//!
//! - Nothing is counted or measured from a rough mesh: a node is only rough when whatever comes
//!   after it gives meshes and nothing else ([`meshes_after`]).
//! - A rough result has another signature in the [`EvalCache`](crate::EvalCache) than the full
//!   one, and so has everything made from it. A full run never takes it, and a rough run takes
//!   the full one where it is still there.
//! - Cells stay small enough for the thinnest part ([`ACROSS_WALL`]), so that walls don't open up.
//!
//! Nodes inside loops and groups always run in full.

use std::collections::{BTreeMap, BTreeSet};
use std::hash::{DefaultHasher, Hash, Hasher};
use std::time::Duration;

use algo_core::{DataTree, Value, ValueType};

use crate::error::Result;
use crate::eval::{EvalCache, EvalOutput, Evaluator, evaluate_inner};
use crate::registry::NodeRegistry;
use crate::schema::GraphDoc;

type Inputs = BTreeMap<String, DataTree<Value>>;

/// Most times as big as asked for that cells get, however long the node takes.
const MOST: f64 = 3.0;
/// Less than this isn't worth a rougher look.
const LEAST: f64 = 1.15;
/// Cells across the thinnest wall. From `sqrt(3)` up, no line between two sampled points next to
/// each other, the diagonal of a cell included, crosses it with both ends outside, so it gets no
/// holes: with 1.5 a gyroid had a thousand.
pub(crate) const ACROSS_WALL: f64 = 1.8;
/// Cells across the thinnest strut. They hold together from `sqrt(3)` up too, but lose more of
/// their thickness than walls do.
pub(crate) const ACROSS_STRUT: f64 = 2.2;

/// Operators that take anything and give back what they were given, moved, sorted or picked. The
/// ports of others say by their type that only meshes come out.
const SAME_KIND: [&str; 12] = [
    "flatten",
    "flip_tree",
    "graft",
    "if_else",
    "list_item",
    "merge_lists",
    "mirror",
    "orient",
    "polar_array",
    "reverse_list",
    "simplify_tree",
    "trim_tree",
];

/// [`evaluate_cached`](crate::evaluate_cached) for one frame of a drag: nodes that took longer
/// than `time` when they last ran in full give a rough mesh, if they can and nothing is worked
/// out from it. Never for results that are saved, exported or measured.
pub fn evaluate_rough(
    doc: &GraphDoc,
    registry: &NodeRegistry,
    cache: &mut EvalCache,
    time: Duration,
) -> Result<EvalOutput> {
    evaluate_inner(doc, registry, Some(cache), Some(time), None)
}

/// How much bigger cells have to be for a node that takes `full` to take about `time`: its time
/// goes at least with the number of cells on the surface. `None` when it is quick enough.
pub(crate) fn times_for(full: Duration, time: Duration) -> Option<f64> {
    let times = (full.as_secs_f64() / time.as_secs_f64().max(1e-9))
        .sqrt()
        .min(MOST);
    (times >= LEAST).then_some(times)
}

/// What a node that took `took` with cells `times` as big would take in full, at the least.
pub(crate) fn full_time(took: Duration, times: f64) -> Duration {
    took.mul_f64(times * times)
}

/// The nodes that use what `node_id` gives, directly or through others, if meshes are all that
/// comes out of them; `None` when a number, a point, a drawing or the like does, or may.
pub(crate) fn meshes_after(ev: &Evaluator<'_>, node_id: &str) -> Option<BTreeSet<String>> {
    let mut after = BTreeSet::from([node_id.to_string()]);
    let mut from: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
    for ((to, _), src) in ev.incoming {
        from.entry(to).or_default().push(&src.node_id);
    }
    for id in ev.order {
        let sources = from.get(id.as_str()).map(Vec::as_slice).unwrap_or_default();
        if !sources.iter().any(|s| after.contains(*s)) {
            continue;
        }
        let op = ev.node_lookup.get(id.as_str())?.op.as_str();
        let in_loop = ev.plan.owner.contains_key(id);
        if in_loop || crate::groups::group_name(op).is_some() {
            return None;
        }
        let outputs = ev.registry.get(op)?.meta().outputs;
        let meshes = outputs.iter().all(|p| p.value_type == ValueType::Mesh);
        if !meshes && !SAME_KIND.contains(&op) {
            return None;
        }
        after.insert(id.clone());
    }
    after.remove(node_id);
    Some(after)
}

/// The signature of a result made with `node_id` rough, from that of the same result in full.
pub(crate) fn rough_signature(full: u64, node_id: &str, times: f64) -> u64 {
    let mut h = DefaultHasher::new();
    ("rough", full, node_id, times.to_bits()).hash(&mut h);
    h.finish()
}

/// `inputs` with `voxel_size` up to `times` as big, and made bigger no further than `most`.
/// `None` when that leaves nothing to gain, or when the inputs are wrong, which the node says best
/// itself.
pub(crate) fn coarser_cells(inputs: &Inputs, times: f64, most: f64) -> Option<Inputs> {
    let sizes = inputs.get("voxel_size")?;
    let mut gained = false;
    let mut coarse = DataTree::new();
    for (path, items) in sizes.branches() {
        let mut branch = Vec::with_capacity(items.len());
        for item in items {
            let size = item.as_number().ok().filter(|s| *s > 0.0)?;
            let bigger = (size * times).min(most);
            gained |= bigger >= size * LEAST;
            branch.push(Value::Number(bigger.max(size)));
        }
        coarse.insert_branch(path.clone(), branch);
    }
    let mut inputs = inputs.clone();
    inputs.insert("voxel_size".into(), coarse);
    gained.then_some(inputs)
}

/// The smallest number on an input that is above zero; infinity when there is none.
pub(crate) fn smallest(inputs: &Inputs, port: &str) -> f64 {
    let numbers = inputs.get(port).into_iter().flat_map(DataTree::iter_items);
    numbers
        .filter_map(|v| v.as_number().ok())
        .filter(|v| *v > 0.0)
        .fold(f64::INFINITY, f64::min)
}

#[cfg(test)]
mod tests {
    use algo_core::Mesh;
    use serde_json::{Value as JsonValue, json};

    use super::*;
    use crate::{default_registry, evaluate, evaluate_cached};

    fn doc(graph: &JsonValue) -> GraphDoc {
        serde_json::from_value(graph.clone()).unwrap()
    }

    /// The edges of a box as pipes, and `more` nodes.
    fn frame(radius: f64, more: &[JsonValue], wires: &[[&str; 2]], outputs: &[&str]) -> JsonValue {
        let corner = |k: usize| json!([(k & 1) * 4, (k >> 1 & 1) * 4, (k >> 2) * 4]);
        let ends: Vec<(usize, usize)> = (0..8)
            .flat_map(|a| [1, 2, 4].map(|bit| (a, a | bit)))
            .filter(|(a, b)| a != b)
            .collect();
        let mut nodes = vec![
            json!({ "id": "edges", "op": "line", "inputs": {
                "start": ends.iter().map(|e| corner(e.0)).collect::<Vec<_>>(),
                "end": ends.iter().map(|e| corner(e.1)).collect::<Vec<_>>() } }),
            json!({ "id": "pipes", "op": "multipipe", "inputs": { "radius": radius, "voxel_size": 0.1 } }),
        ];
        if wires.iter().any(|w| w[1] == "pipes.radius") {
            nodes[1]["inputs"].as_object_mut().unwrap().remove("radius");
        }
        nodes.extend_from_slice(more);
        let wires: Vec<JsonValue> = [["edges.curve", "pipes.curves"]]
            .iter()
            .chain(wires)
            .map(|[from, to]| json!({ "from": from, "to": to }))
            .collect();
        json!({ "nodes": nodes, "wires": wires, "outputs": outputs })
    }

    fn rough(graph: &JsonValue, cache: &mut EvalCache) -> EvalOutput {
        evaluate_rough(&doc(graph), &default_registry(), cache, Duration::ZERO).unwrap()
    }

    fn full(graph: &JsonValue, cache: &mut EvalCache) -> EvalOutput {
        evaluate_cached(&doc(graph), &default_registry(), cache).unwrap()
    }

    fn mesh(out: &EvalOutput, k: usize) -> &Mesh {
        out.outputs[k]
            .1
            .iter_items()
            .next()
            .unwrap()
            .as_mesh()
            .unwrap()
    }

    /// Corners less edges plus faces: 2 for each closed piece, less 2 for each tunnel through it.
    fn euler(m: &Mesh) -> i64 {
        let stats = m.stats();
        assert!(stats.is_watertight, "{stats:?}");
        stats.vertex_count as i64 - stats.face_count as i64 / 2
    }

    const MIRRORED: [&str; 2] = ["pipes.mesh", "copy.geometry"];

    fn mirrored(radius: f64) -> JsonValue {
        let copy = json!({ "id": "copy", "op": "mirror" });
        frame(
            radius,
            &[copy],
            &[["pipes.mesh", "copy.geometry"]],
            &MIRRORED,
        )
    }

    #[test]
    fn a_rough_run_leaves_full_runs_as_they_were() {
        let registry = default_registry();
        let mut cache = EvalCache::new();
        full(&mirrored(0.3), &mut cache);
        // Nothing changed, so the full meshes are there to take.
        let same = rough(&mirrored(0.3), &mut cache);
        assert!(cache.ran().is_empty());

        let moved = mirrored(0.31);
        let drag = rough(&moved, &mut cache);
        for k in 0..2 {
            assert!(mesh(&drag, k).faces().len() * 2 < mesh(&same, k).faces().len());
            assert_eq!(
                euler(mesh(&drag, k)),
                euler(mesh(&same, k)),
                "no pipe is lost"
            );
        }
        rough(&moved, &mut cache);
        assert!(
            cache.ran().is_empty(),
            "the same frame again is not worked out again"
        );

        let released = full(&moved, &mut cache);
        assert_eq!(
            cache.ran(),
            ["pipes", "copy"],
            "whatever was rough runs again"
        );
        let alone = evaluate(&doc(&moved), &registry).unwrap();
        for k in 0..2 {
            assert_eq!(mesh(&released, k), mesh(&alone, k));
        }
    }

    #[test]
    fn nothing_is_counted_from_a_rough_mesh() {
        let node = |id: &str, op: &str| json!({ "id": id, "op": op });
        let cases = [
            (
                vec![node("n", "populate_mesh")],
                vec![["pipes.mesh", "n.mesh"]],
                "n.points",
            ),
            (
                vec![node("n", "section_curves")],
                vec![["pipes.mesh", "n.shape"]],
                "n.curves",
            ),
            (
                vec![json!({ "id": "n", "op": "script", "inputs": { "code": "a = 1;" } })],
                vec![["pipes.mesh", "n.x"]],
                "n.a",
            ),
            // Through another node.
            (
                vec![node("m", "merge_mesh"), node("n", "list_length")],
                vec![["pipes.mesh", "m.meshes"], ["m.mesh", "n.list"]],
                "n.length",
            ),
        ];
        for (nodes, wires, output) in cases {
            let graph = |r: f64| frame(r, &nodes, &wires, &["pipes.mesh", output]);
            let mut cache = EvalCache::new();
            full(&graph(0.3), &mut cache);
            let drag = rough(&graph(0.31), &mut cache);
            let alone = evaluate(&doc(&graph(0.31)), &default_registry()).unwrap();
            assert_eq!(mesh(&drag, 0), mesh(&alone, 0), "{output}");
            // Not shown, so nobody reads what it would give.
            let mut hidden = graph(0.32);
            hidden["outputs"] = json!(["pipes.mesh"]);
            let drag = rough(&hidden, &mut cache);
            assert!(mesh(&drag, 0).faces().len() * 2 < mesh(&alone, 0).faces().len());
        }
    }

    #[test]
    fn nodes_in_groups_and_loops_run_in_full() {
        let group = |r: f64| {
            let inner = frame(r, &[], &[], &[]);
            json!({
                "groups": { "cage": {
                    "nodes": inner["nodes"], "wires": inner["wires"],
                    "inputs": [{ "name": "radius", "to": ["pipes.radius"] }],
                    "outputs": [{ "name": "mesh", "from": "pipes.mesh" }],
                } },
                "nodes": [{ "id": "g", "op": "group:cage", "inputs": { "radius": r } }],
                "wires": [], "outputs": ["g.mesh"]
            })
        };
        // The pipes get a pass's mesh as the next pass's data, and the loop gives the last.
        let looped = |r: f64| {
            let nodes = [
                json!({ "id": "s", "op": "loop_start", "inputs": { "data_0": r, "iterations": 2 } }),
                json!({ "id": "e", "op": "loop_end" }),
            ];
            let wires = [
                ["s.loop", "e.loop"],
                ["s.data_0", "pipes.radius"],
                ["s.data_0", "e.data_0"],
                ["pipes.mesh", "e.data_1"],
            ];
            frame(r, &nodes, &wires, &["e.data_1"])
        };
        for graph in [&group as &dyn Fn(f64) -> JsonValue, &looped] {
            let mut cache = EvalCache::new();
            full(&graph(0.3), &mut cache);
            let drag = rough(&graph(0.31), &mut cache);
            let alone = evaluate(&doc(&graph(0.31)), &default_registry()).unwrap();
            assert_eq!(mesh(&drag, 0), mesh(&alone, 0));
        }
    }

    #[test]
    fn cells_stay_small_enough_for_thin_parts_and_wired_inputs_count() {
        let registry = default_registry();
        let size = |op: &str, inputs: JsonValue, times: f64| -> Option<f64> {
            let inputs: Inputs = inputs
                .as_object()
                .unwrap()
                .iter()
                .map(|(port, v)| {
                    let v = match v {
                        JsonValue::String(s) => Value::Text(s.as_str().into()),
                        v => Value::Number(v.as_f64().unwrap()),
                    };
                    (port.clone(), DataTree::from_list(vec![v]))
                })
                .collect();
            let coarse = registry.get(op).unwrap().coarser(&inputs, times)?;
            coarse["voxel_size"]
                .iter_items()
                .next()
                .unwrap()
                .as_number()
                .ok()
        };
        let near = |found: Option<f64>, size: f64| {
            assert!((found.unwrap() - size).abs() < 1e-9, "{found:?}")
        };
        near(
            size(
                "multipipe",
                json!({ "radius": 1.0, "voxel_size": 0.1 }),
                3.0,
            ),
            0.3,
        );
        near(
            size(
                "multipipe",
                json!({ "radius": 0.22, "voxel_size": 0.1 }),
                3.0,
            ),
            0.2,
        );
        assert_eq!(
            size(
                "multipipe",
                json!({ "radius": 0.11, "voxel_size": 0.1 }),
                3.0
            ),
            None
        );
        assert_eq!(
            size(
                "multipipe",
                json!({ "radius": 1.0, "voxel_size": -0.1 }),
                3.0
            ),
            None
        );
        near(
            size(
                "lattice_mesh",
                json!({ "radius": 1.0, "skin": 0.0, "voxel_size": 0.1 }),
                3.0,
            ),
            0.3,
        );
        near(
            size(
                "lattice_mesh",
                json!({ "radius": 1.0, "skin": 0.36, "voxel_size": 0.1 }),
                3.0,
            ),
            0.2,
        );
        let sheet = |thickness: f64, cell: f64| {
            let sizes = json!({ "mode": "sheet", "thickness": thickness, "offset": 0.0, "skin": 0.0,
                "cell_x": cell, "cell_y": 9.0, "cell_z": 9.0, "voxel_size": 0.1 });
            size("tpms_lattice", sizes, 3.0)
        };
        near(sheet(0.36, 9.0), 0.2);
        near(sheet(0.64, 2.0), 0.2);
        assert_eq!(
            registry
                .get("box")
                .unwrap()
                .coarser(&Inputs::new(), 3.0)
                .map(|_| ()),
            None
        );

        let wired = |radius: f64| {
            let nodes =
                [json!({ "id": "r", "op": "math_mul", "inputs": { "a": radius, "b": 1.0 } })];
            frame(
                1.0,
                &nodes,
                &[["r.result", "pipes.radius"]],
                &["pipes.mesh"],
            )
        };
        let mut cache = EvalCache::new();
        let thick = euler(mesh(&full(&wired(0.3), &mut cache), 0));
        let thin = rough(&wired(0.12), &mut cache);
        assert_eq!(euler(mesh(&thin, 0)), thick);
    }

    #[test]
    fn a_gyroid_keeps_its_walls_whole() {
        let graph = |t: f64| {
            json!({
                "nodes": [
                    { "id": "b", "op": "box", "inputs": { "size_x": 6.0, "size_y": 6.0, "size_z": 6.0 } },
                    { "id": "g", "op": "tpms_lattice", "inputs": {
                        "cell_x": 6.0, "cell_y": 6.0, "cell_z": 6.0, "thickness": t, "voxel_size": 0.2 } }
                ],
                "wires": [{ "from": "b.mesh", "to": "g.shape" }],
                "outputs": ["g.mesh"]
            })
        };
        let mut cache = EvalCache::new();
        let whole = full(&graph(0.6), &mut cache);
        let drag = rough(&graph(0.61), &mut cache);
        assert!(mesh(&drag, 0).faces().len() < mesh(&whole, 0).faces().len() * 2 / 3);
        assert_eq!(euler(mesh(&drag, 0)), euler(mesh(&whole, 0)));
    }

    #[test]
    fn quick_nodes_stay_in_full() {
        let ms = Duration::from_millis;
        assert_eq!(times_for(ms(40), ms(50)), None);
        assert_eq!(times_for(ms(60), ms(50)), None, "too little to gain");
        assert_eq!(times_for(ms(200), ms(50)), Some(2.0));
        assert_eq!(times_for(ms(60_000), ms(50)), Some(MOST));
    }
}
