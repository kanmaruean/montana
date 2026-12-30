use algo_core::Drawing;
use algo_core::drawing::{Shape, write_dxf};
use serde_json::{Value as Json, json};

use crate::{GraphDoc, default_registry, evaluate};

/// A chain of nodes, each wired to the next one's `drawing`: the drawing at its end and the texts
/// that `hidden` gives there.
fn chain(nodes: &[(&str, Json)]) -> Result<(Drawing, Vec<String>), String> {
    let id = |i: usize| format!("n{i}");
    let mut all: Vec<Json> = nodes.iter().enumerate().map(|(i, (op, inputs))| json!({ "id": id(i), "op": op, "inputs": inputs })).collect();
    let mut wires: Vec<Json> =
        (1..nodes.len()).map(|i| json!({ "from": format!("{}.drawing", id(i - 1)), "to": format!("{}.drawing", id(i)) })).collect();
    // Notes are written on a drawing.
    if nodes[0].0 == "drawing_notes" {
        all.push(json!({ "id": "edge", "op": "rectangle", "inputs": { "width": 200, "depth": 100 } }));
        all.push(json!({ "id": "plan", "op": "drawing_curves", "inputs": {} }));
        wires.push(json!({ "from": "edge.curve", "to": "plan.curves" }));
        wires.push(json!({ "from": "plan.drawing", "to": "n0.drawing" }));
    }
    let last = nodes.len() - 1;
    let mut outputs = vec![format!("n{last}.drawing")];
    if nodes[last].0 == "text_backgrounds" {
        outputs.push(format!("n{last}.hidden"));
    }
    let doc = json!({ "version": "0.1", "nodes": all, "wires": wires, "outputs": outputs });
    let doc: GraphDoc = serde_json::from_value(doc).unwrap();
    let out = evaluate(&doc, &default_registry()).map_err(|e| e.to_string())?;
    let hidden = out.outputs.get(1).map(|(_, t)| t.iter_items().map(|v| v.as_text().unwrap().to_string()).collect());
    Ok((out.collect_drawing().unwrap(), hidden.unwrap_or_default()))
}

/// Two notes, the second's leader on two points.
fn notes() -> (&'static str, Json) {
    ("drawing_notes", json!({
        "points": [[0, 0, 0], [40, 0, 0], [70, 0, 0]], "texts": ["ROOF\nTILES", "BATTENS"], "tips_per_note": [1, 2], "offset_mm": [[15, 20, 0]]
    }))
}

fn dxf(d: &Drawing) -> String {
    let mut out = Vec::new();
    write_dxf(d, &mut out).unwrap();
    String::from_utf8(out).unwrap()
}

fn count(file: &str, entity: &str) -> usize {
    file.lines().collect::<Vec<_>>().windows(2).filter(|w| w[0].trim() == "0" && w[1] == entity).count()
}

#[test]
fn notes_are_multileaders_until_they_are_not() {
    let plain = dxf(&chain(&[notes()]).unwrap().0);
    assert_eq!([count(&plain, "MULTILEADER"), count(&plain, "MTEXT")], [0, 2]);
    let file = dxf(&chain(&[notes(), ("drawing_multileaders", json!({}))]).unwrap().0);
    assert_eq!([count(&file, "MULTILEADER"), count(&file, "MTEXT"), count(&file, "LEADER")], [2, 0, 0]);
    assert!(file.contains("AC1024"));
    // Off, last in the graph, gives what there was before.
    let off = chain(&[notes(), ("drawing_multileaders", json!({})), ("drawing_multileaders", json!({ "on": false }))]).unwrap().0;
    assert_eq!(dxf(&off), plain);
}

#[test]
fn texts_get_a_background_and_lose_it() {
    let (d, hidden) = chain(&[notes(), ("text_backgrounds", json!({ "margin": 0.25, "color": 2 }))]).unwrap();
    let grounds: Vec<_> = d.entities.iter().filter_map(|e| e.ground).collect();
    assert_eq!(grounds.len(), 2);
    assert!(grounds.iter().all(|g| g.color == Some(2) && g.margin == 0.25) && hidden.is_empty());
    let plain = dxf(&chain(&[notes()]).unwrap().0);
    let off = chain(&[notes(), ("text_backgrounds", json!({})), ("text_backgrounds", json!({ "on": false }))]).unwrap().0;
    assert_eq!(dxf(&off), plain);
    // Notes on top of each other are named.
    let near = ("drawing_notes", json!({ "points": [[0, 0, 0], [3, 0, 0]], "texts": ["ROOF", "BATTENS"], "arrow": false }));
    let (_, hidden) = chain(&[near, ("text_backgrounds", json!({}))]).unwrap();
    assert!(hidden.len() == 1 && hidden[0].contains("ROOF") && hidden[0].contains("BATTENS"), "{hidden:?}");
}

#[test]
fn both_come_back_from_a_file() {
    let (d, _) = chain(&[notes(), ("drawing_multileaders", json!({})), ("text_backgrounds", json!({}))]).unwrap();
    let (back, _) = chain(&[("import_dxf", json!({ "file": dxf(&d) }))]).unwrap();
    assert_eq!(back.entities.iter().filter(|e| matches!(e.shape, Shape::Note(_)) && e.ground.is_some()).count(), 2);
    assert_eq!(count(&dxf(&back), "MULTILEADER"), 2);
}

#[test]
fn what_goes_wrong_is_said_with_a_way_out() {
    let error = |op: &str, inputs: Json| chain(&[notes(), (op, inputs)]).unwrap_err();
    let e = error("drawing_multileaders", json!({ "layers": ["REMARKS"] }));
    assert!(e.contains("REMARKS") && e.contains("its texts lie on: NOTES"), "{e}");
    let e = error("text_backgrounds", json!({ "layers": ["REMARKS"] }));
    assert!(e.contains("its texts lie on: NOTES"), "{e}");
    for (input, value) in [("margin", json!(5)), ("margin", json!(-1)), ("color", json!(256)), ("color", json!(-1))] {
        let e = error("text_backgrounds", json!({ input: value }));
        assert!(e.contains(input), "{e}");
    }
    let e = chain(&[("text_backgrounds", json!({ "drawing": null }))]).unwrap_err();
    assert!(e.contains("drawing"), "{e}");
}
