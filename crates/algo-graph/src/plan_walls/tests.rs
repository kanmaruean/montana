use base64::Engine;
use serde_json::{Value as Json, json};

use super::*;
use crate::eval::EvalOutput;
use crate::nodes::default_registry;
use crate::{GraphDoc, evaluate};

fn run(doc: Json) -> Result<EvalOutput, String> {
    let doc: GraphDoc = serde_json::from_value(doc).unwrap();
    evaluate(&doc, &default_registry()).map_err(|e| e.to_string())
}

fn items<'a>(out: &'a EvalOutput, end: &str) -> Vec<&'a Value> {
    out.outputs
        .iter()
        .find(|(e, _)| e == end)
        .unwrap()
        .1
        .iter_items()
        .collect()
}

fn said(out: &EvalOutput, end: &str) -> Vec<String> {
    items(out, end)
        .iter()
        .map(|v| v.as_text().unwrap().to_string())
        .collect()
}

/// The example with its plan in it, and other inputs for `plan_walls`.
fn example(inputs: Json) -> Json {
    let mut doc: Json =
        serde_json::from_str(include_str!("../../../../examples/plan_to_walls_ifc.json")).unwrap();
    for node in doc["nodes"].as_array_mut().unwrap() {
        match node["id"].as_str().unwrap() {
            "plan" => {
                node["inputs"] =
                    json!({ "file": include_str!("../../../../examples/files/guest_house.dxf") })
            }
            "find" => {
                for (k, v) in inputs.as_object().unwrap() {
                    node["inputs"][k] = v.clone();
                }
            }
            _ => {}
        }
    }
    doc
}

#[test]
fn the_example_plan_becomes_a_building() {
    let out = run(example(json!({}))).unwrap();
    let house = items(&out, "house.building")[0]
        .as_building()
        .unwrap()
        .clone();
    assert_eq!((house.walls.len(), house.rooms.len()), (9, 5));
    let mut names: Vec<String> = house
        .walls
        .iter()
        .flat_map(|w| &w.openings)
        .filter_map(|o| o.name.clone())
        .collect();
    names.sort();
    assert_eq!(names.iter().filter(|n| n.starts_with("Window")).count(), 9);
    assert_eq!(names.iter().filter(|n| n.starts_with("Door")).count(), 4);
    assert_eq!(names.iter().filter(|n| n.starts_with("Opening")).count(), 1);
    // The walls take up what their lines on the plan enclose, 15.016 m2 with the openings filled.
    let (bodies, _) = house.wall_bodies().unwrap();
    let volume: f64 = bodies.iter().map(|b| b.volumes()[0]).sum();
    let drawn = 15.016 * 2.7;
    assert!((volume - drawn).abs() < 0.01, "{volume}");
    let unsure = said(&out, "find.unsure");
    assert!(
        unsure.len() == 1
            && unsure[0].starts_with("1. Opening 1: named as a door, but no swing is drawn"),
        "{unsure:?}"
    );
    assert!(
        said(&out, "find.report")
            .iter()
            .any(|l| l.starts_with("100.0% of the lines"))
    );
    let marked = items(&out, "marked.drawing")[0].as_drawing().unwrap();
    assert!(
        ["A-WALL", "FOUND-WALLS", "FOUND-DOORS", "FOUND-UNSURE"]
            .iter()
            .all(|n| marked.all_layers().iter().any(|l| l.name == *n))
    );
}

#[test]
fn heights_level_and_unit_reach_the_outputs() {
    let mut doc = example(
        json!({ "level_mm": 3000.0, "window_sill_mm": 800.0, "window_height_mm": 1400.0, "door_height_mm": 2200.0, "fixes": [] }),
    );
    let ends = [
        "lines",
        "thickness_mm",
        "opening_points",
        "opening_width_mm",
        "opening_height_mm",
        "opening_kind",
        "door_opens_to",
        "opening_names",
    ];
    doc["outputs"] = json!(ends.map(|e| format!("find.{e}")));
    let nodes = doc["nodes"].as_array_mut().unwrap();
    nodes.retain(|n| ["plan", "find"].contains(&n["id"].as_str().unwrap()));
    doc["wires"]
        .as_array_mut()
        .unwrap()
        .retain(|w| w["to"] == "find.drawing");
    let out = run(doc).unwrap();
    assert_eq!(
        (
            items(&out, "find.lines").len(),
            items(&out, "find.thickness_mm").len()
        ),
        (9, 9)
    );
    assert!(
        items(&out, "find.lines").iter().all(|l| l
            .as_curve()
            .unwrap()
            .points()
            .iter()
            .all(|p| p.z == 3000.0))
    );
    let kinds = said(&out, "find.opening_kind");
    let count = |k: &str| kinds.iter().filter(|x| *x == k).count();
    assert_eq!(
        (
            count("window"),
            count("opening"),
            count("door_double"),
            count("door_left"),
            count("door_right")
        ),
        (9, 2, 1, 1, 1)
    );
    for (i, kind) in kinds.iter().enumerate() {
        let (z, h) = if kind == "window" {
            (3800.0, 1400.0)
        } else {
            (3000.0, 2200.0)
        };
        assert_eq!(
            items(&out, "find.opening_points")[i].as_point().unwrap().z,
            z
        );
        assert_eq!(
            items(&out, "find.opening_height_mm")[i]
                .as_number()
                .unwrap(),
            h
        );
    }
    for end in &ends[2..] {
        assert_eq!(items(&out, &format!("find.{end}")).len(), 14, "{end}");
    }
}

#[test]
fn an_area_takes_a_part_of_the_drawing() {
    let mut doc = example(json!({ "fixes": [], "wall_layers": ["a-wall"] }));
    doc["nodes"].as_array_mut().unwrap().push(json!({ "id": "left", "op": "rectangle", "inputs": { "center": [0, 4000, 0], "width": 9120, "depth": 12000 } }));
    doc["wires"]
        .as_array_mut()
        .unwrap()
        .push(json!({ "from": "left.curve", "to": "find.area" }));
    doc["wires"]
        .as_array_mut()
        .unwrap()
        .retain(|w| w["to"] != "walls.lines" && w["from"] != "walls.building");
    doc["outputs"] = json!(["find.names"]);
    let nodes = doc["nodes"].as_array_mut().unwrap();
    nodes.retain(|n| ["plan", "find", "left"].contains(&n["id"].as_str().unwrap()));
    doc["wires"]
        .as_array_mut()
        .unwrap()
        .retain(|w| w["to"].as_str().unwrap().starts_with("find."));
    let few = items(&run(doc).unwrap(), "find.names").len();
    assert!((3..9).contains(&few), "{few}");
}

#[test]
fn wrong_inputs_say_what_to_do() {
    for (inputs, why) in [
        (json!({ "drawn_as": "outlines" }), "use faces or middles"),
        (
            json!({ "plain_gaps": "doors" }),
            "use opening, open or wall",
        ),
        (json!({ "wall_layers": ["WALLS"] }), "the layers are:"),
        (
            json!({ "door_height_mm": 0.0 }),
            "door_height_mm must be more than 0",
        ),
        (
            json!({ "window_sill_mm": -1.0 }),
            "window_sill_mm must be 0 or more",
        ),
        (
            json!({ "fixes": ["Door 40: remove"] }),
            "there is no `Door 40`",
        ),
    ] {
        let err = run(example(inputs)).map(|_| ()).unwrap_err();
        assert!(err.contains(why), "{err}");
    }
    let nothing = json!({ "version": "0.1", "nodes": [{ "id": "f", "op": "plan_walls" }], "wires": [], "outputs": ["f.lines"] });
    assert!(
        run(nothing)
            .map(|_| ())
            .unwrap_err()
            .contains("give a plan")
    );
}

#[test]
fn a_scanned_room_becomes_walls_of_one_face() {
    let file = base64::engine::general_purpose::STANDARD
        .encode(include_bytes!("../../../../examples/files/studio_scan.ply"));
    let out = run(json!({
        "version": "0.1",
        "nodes": [
            { "id": "scan", "op": "import_scan", "inputs": { "file": format!("data:;base64,{file}") } },
            { "id": "size", "op": "scan_scale", "inputs": { "from": [[-7316, 2110, -8406], [8681, -349, -3626]], "to": [[11257, -1058, -882], [3507, -1730, 8564]], "distance": [6400.0, 4200.0], "fit_radius": 800.0 } },
            { "id": "level", "op": "scan_level", "inputs": { "up": [0, -1, 0] } },
            { "id": "cut", "op": "scan_section", "inputs": { "thickness": 150.0, "tolerance": 20.0 } },
            { "id": "find", "op": "plan_walls", "inputs": { "line_thickness_mm": 200.0, "tolerance_mm": 20.0, "rooms": [[0, 0, 0]] } },
            { "id": "walls", "op": "building_walls", "inputs": { "height": 2600.0, "model_unit_m": 0.001 } }
        ],
        "wires": [
            { "from": "scan.cloud", "to": "size.scan" }, { "from": "size.scan", "to": "level.scan" }, { "from": "level.scan", "to": "cut.scan" },
            { "from": "cut.lines", "to": "find.lines" }, { "from": "find.lines", "to": "walls.lines" }, { "from": "find.thickness_mm", "to": "walls.thickness_mm" }
        ],
        "outputs": ["find.lines", "find.thickness_mm", "find.report", "find.unsure", "walls.building"]
    }))
    .unwrap();
    // 6400 x 4200 inside: middles of walls 200 thick stand 100 further out.
    let ends: Vec<_> = items(&out, "find.lines")
        .iter()
        .flat_map(|l| l.as_curve().unwrap().points().to_vec())
        .collect();
    let (x, y) = ends.iter().fold((0.0f64, 0.0f64), |(x, y), p| {
        (x.max(p.x.abs()), y.max(p.y.abs()))
    });
    assert!(
        (x - 3300.0).abs() < 15.0 && (y - 2200.0).abs() < 15.0,
        "{x} {y} {:?}",
        said(&out, "find.unsure")
    );
}
