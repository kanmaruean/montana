use serde_json::{Value as Json, json};

use crate::{EvalOutput, GraphDoc, default_registry, evaluate};

fn eval(inputs: Json) -> Result<EvalOutput, String> {
    let doc: GraphDoc = serde_json::from_value(json!({
        "version": "0.1",
        "nodes": [{ "id": "d", "op": "signal_diagram", "inputs": inputs }],
        "wires": [],
        "outputs": ["d.places", "d.notes", "d.width_mm", "d.height_mm", "d.bottom_left", "d.crossings", "d.drawing"]
    })).unwrap();
    evaluate(&doc, &default_registry()).map_err(|e| e.to_string())
}

fn texts(out: &EvalOutput, i: usize) -> Vec<String> {
    out.outputs[i].1.iter_items().map(|v| v.as_text().unwrap().to_string()).collect()
}

fn simple() -> Json {
    json!({
        "devices": ["CAM-1..2 | Camera | | | SDI", "SW-1 | Switcher | | IN 1..2 | OUT"],
        "cables": ["CAM-1..2/SDI | SW-1/IN 1..2 | video | V-1..2"]
    })
}

#[test]
fn places_go_out_and_back_in() {
    let mut inputs = simple();
    let out = eval(inputs.clone()).unwrap();
    let places = texts(&out, 0);
    assert_eq!(places.len(), 3);
    assert!(places[0].starts_with("CAM-1 | ") && places[2].starts_with("SW-1 | "), "{places:?}");
    inputs["places"] = json!(places);
    assert_eq!(texts(&eval(inputs.clone()).unwrap(), 0), places);
    inputs["places"] = json!(["SW-1 | 100 | 50"]);
    let moved = eval(inputs.clone()).unwrap();
    assert_eq!(texts(&moved, 0)[2], "SW-1 | 100 | 50");
    // The corner moves the drawing, and the next thing goes under it.
    inputs["top_left"] = json!([20.0, 280.0, 0.0]);
    let there = eval(inputs).unwrap();
    let number = |o: &EvalOutput, i: usize| o.outputs[i].1.iter_items().next().unwrap().as_number().unwrap();
    let corner = there.outputs[4].1.iter_items().next().unwrap().as_point().unwrap();
    assert_eq!((corner.x, corner.y), (20.0, 280.0 - number(&moved, 3)));
    let (lo, hi) = there.collect_drawing().unwrap().bounds().unwrap();
    assert!(lo.x >= 20.0 && lo.y >= corner.y && hi.y <= 280.0 && hi.x <= 20.0 + number(&moved, 2));
}

#[test]
fn lists_come_from_a_spreadsheet_too() {
    let out = eval(json!({
        "separator": ",",
        "heading_row": true,
        "devices": "ID,Name,Group,In,Out\nCAM-1,Camera,,,SDI\nCAM-2,Camera,,,SDI\nSW-1,Switcher,,\"IN 1, IN 2\",OUT\n",
        "cables": "From,To,Kind,Label\nCAM-1/SDI,SW-1/IN 1,video,V-1\nCAM-2/SDI,SW-1/IN 2,video,V-2\n"
    })).unwrap();
    let drawn = eval(simple()).unwrap();
    let places: Vec<String> = texts(&drawn, 0).iter().map(|p| p.replace(" | ", ",")).collect();
    assert_eq!(texts(&out, 0), places);
    assert_eq!(out.collect_drawing().unwrap(), drawn.collect_drawing().unwrap());
    // Feeding `places` output back in with `heading_row: true` keeps every device placement.
    let round = eval(json!({
        "separator": ",",
        "heading_row": true,
        "devices": "ID,Name,Group,In,Out\nCAM-1,Camera,,,SDI\nCAM-2,Camera,,,SDI\nSW-1,Switcher,,\"IN 1, IN 2\",OUT\n",
        "cables": "From,To,Kind,Label\nCAM-1/SDI,SW-1/IN 1,video,V-1\nCAM-2/SDI,SW-1/IN 2,video,V-2\n",
        "places": places
    })).unwrap();
    assert_eq!(texts(&round, 0), places);
}

#[test]
fn the_signal_diagram_example_evaluates_cleanly() {
    let raw = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/drawing_signal_diagram.json")).unwrap();
    let doc: GraphDoc = serde_json::from_str(&raw).unwrap();
    let out = evaluate(&doc, &default_registry()).unwrap();
    assert!(out.collect_drawing().unwrap().bounds().is_some());
}

#[test]
fn mistakes_stop_it_unless_told_otherwise() {
    let mut inputs = simple();
    inputs["cables"] = json!(["CAM-1/SDI | SW-1/IN 1", "CAM-2/SDI | SW-1/IN 1", "CAM-3/SDI | SW-1/IN 2"]);
    let err = eval(inputs.clone()).map(|_| ()).unwrap_err();
    assert!(err.contains("2 mistakes") && err.contains("port 'IN 1' of 'SW-1' is used twice") && err.contains("'CAM-3', and there is no such device"), "{err}");
    inputs["stop_at_mistakes"] = json!(false);
    let notes = texts(&eval(inputs).unwrap(), 1);
    assert_eq!(notes.len(), 3, "{notes:?}");
    assert_eq!(notes[2], "no cable goes to CAM-2");
    for (port, value, says) in [
        ("order", json!("best"), "use listed or untangled"),
        ("text_height_mm", json!(0.1), "from 0.5 to 50"),
        ("device_color", json!(300), "device_color must be from 1 to 255"),
        ("gap_mm", json!(-1.0), "gap_mm must be from 0"),
    ] {
        let mut inputs = simple();
        inputs[port] = value;
        let err = eval(inputs).map(|_| ()).unwrap_err();
        assert!(err.contains(says), "{err}");
    }
}
