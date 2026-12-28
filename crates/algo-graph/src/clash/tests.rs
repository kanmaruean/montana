use algo_core::Value;
use serde_json::{Value as Json, json};

use crate::{EvalOutput, GraphDoc, default_registry, evaluate};

const OUTPUTS: [&str; 12] = [
    "count",
    "clashes",
    "table",
    "points",
    "depths_mm",
    "gaps_mm",
    "zones",
    "clashing",
    "mesh",
    "touching",
    "not_checked",
    "report",
];

/// The nodes and wires given, with a `clash_check` called `c` and all it puts out.
fn try_run(mut nodes: Json, wires: &[(&str, &str)], inputs: Json) -> Result<EvalOutput, String> {
    nodes
        .as_array_mut()
        .unwrap()
        .push(json!({ "id": "c", "op": "clash_check", "inputs": inputs }));
    let wires: Vec<Json> = wires
        .iter()
        .map(|(from, to)| json!({ "from": from, "to": to }))
        .collect();
    let graph =
        json!({ "nodes": nodes, "wires": wires, "outputs": OUTPUTS.map(|o| format!("c.{o}")) });
    evaluate(
        &serde_json::from_value::<GraphDoc>(graph).unwrap(),
        &default_registry(),
    )
    .map_err(|e| e.to_string())
}

fn items(out: &EvalOutput, port: &str) -> Vec<Value> {
    out.outputs
        .iter()
        .find(|(e, _)| e == &format!("c.{port}"))
        .unwrap()
        .1
        .iter_items()
        .cloned()
        .collect()
}

fn texts(out: &EvalOutput, port: &str) -> Vec<String> {
    items(out, port)
        .iter()
        .map(|v| v.as_text().unwrap().to_string())
        .collect()
}

fn numbers(out: &EvalOutput, port: &str) -> Vec<f64> {
    items(out, port)
        .iter()
        .map(|v| v.as_number().unwrap())
        .collect()
}

/// A steel frame of two columns and a beam in metres.
fn frame() -> [Json; 2] {
    [
        json!({ "id": "lines", "op": "line", "inputs": {
            "start": [[0, 0, 0], [6, 0, 0], [0, 0, 3]], "end": [[0, 0, 3], [6, 0, 3], [6, 0, 3]] } }),
        json!({ "id": "f", "op": "building_frame", "inputs": { "section": "rectangle 200x300", "names": ["", "", "Main beam"] } }),
    ]
}

#[test]
fn units_in_mm_against_a_frame_in_metres() {
    let [lines, f] = frame();
    // Under the beam (its underside is at 2850): one hung on it, one 60 mm into it, one 120 mm below.
    let nodes = json!([lines, f, { "id": "u", "op": "brep_box", "inputs": {
        "center": [[1000, 0, 2650], [3000, 0, 2710], [5000, 0, 2530]], "size_x": 600, "size_y": 400, "size_z": 400 } }]);
    let wires = [
        ("lines.curve", "f.elements"),
        ("u.brep", "c.parts"),
        ("f.building", "c.against"),
    ];
    let run = |inputs: Json| try_run(nodes.clone(), &wires, inputs);
    let given = json!({ "names": ["Fan", "Fan", "Heater"], "kinds": "unit", "clearance_mm": 150, "model_unit_m": 0.001 });
    let out = run(given).unwrap();
    assert_eq!(items(&out, "count"), [Value::Int(2)]);
    assert_eq!(
        texts(&out, "clashes"),
        [
            "Fan [2] (unit) and Main beam (beam) overlap, 60 mm deep, at (3000, 0, 2880)",
            "Heater (unit) and Main beam (beam) are 120 mm apart and need 150 mm, at (5000, 0, 2790)",
        ]
    );
    assert_eq!(
        texts(&out, "touching"),
        ["Fan [1] (unit) and Main beam (beam)"]
    );
    assert_eq!(numbers(&out, "gaps_mm").len(), 2);
    assert!(
        (numbers(&out, "depths_mm")[0] - 60.0).abs() < 0.1
            && (numbers(&out, "gaps_mm")[1] - 120.0).abs() < 1e-6
    );
    assert!(texts(&out, "not_checked").is_empty());
    let report = texts(&out, "report");
    assert_eq!(report[0], "2 clashes: 1 overlapping, 1 too close");
    assert!(
        report[1].starts_with("3 parts checked with each other and against 3: 3 pairs near"),
        "{report:?}"
    );
    assert_eq!(texts(&out, "table")[0].lines().count(), 3);
    assert_eq!(
        (items(&out, "zones").len(), items(&out, "clashing").len()),
        (2, 3)
    );
    assert!(
        out.collect_table()
            .unwrap()
            .starts_with("number,clash,part,")
    );

    // Left in the frame's metres, the units are taken for boxes 600 m wide.
    let out = run(json!({})).unwrap();
    assert!(
        texts(&out, "report")
            .iter()
            .any(|l| l.contains("check that both are in one unit")),
        "{:?}",
        texts(&out, "report")
    );
    // Pairs can be left out by name and kind.
    let out = run(
        json!({ "names": ["A", "B", "C"], "ignore": ["b | BEAM", "Door*"], "model_unit_m": 0.001 }),
    )
    .unwrap();
    assert_eq!(items(&out, "count"), [Value::Int(0)]);
    let report = texts(&out, "report");
    assert!(
        report.iter().any(|l| l == "Left out by `b | BEAM`: 1 pair"),
        "{report:?}"
    );
    assert!(
        report
            .iter()
            .any(|l| l.starts_with("`Door*` leaves nothing out")),
        "{report:?}"
    );
    assert!(
        out.collect_table()
            .unwrap()
            .ends_with("0,no clashes,,,,,,,,,,,,,\n")
    );
}

#[test]
fn a_building_is_held_against_itself_but_for_its_joints() {
    let [lines, f] = frame();
    let nodes = json!([lines, f,
        { "id": "wall", "op": "line", "inputs": { "start": [[3, -2, 0]], "end": [[3, 2, 0]] } },
        { "id": "w", "op": "building_walls", "inputs": {
            "height": 3.5, "opening_points": [[3, 1, 0]], "opening_kind": "door", "opening_names": ["Door D1"] } },
        { "id": "both", "op": "merge_lists" }]);
    let wires = [
        ("lines.curve", "f.elements"),
        ("wall.curve", "w.lines"),
        ("f.building", "both.a"),
        ("w.building", "both.b"),
        ("both.list", "c.parts"),
    ];
    let out = try_run(
        nodes,
        &wires,
        json!({ "names": ["", "North"], "clearance_mm": [0, 0] }),
    )
    .unwrap();
    // The beam runs through the wall; it meets the columns, and the door is in the wall.
    let [clash] = &texts(&out, "clashes")[..] else {
        panic!("{:?}", texts(&out, "clashes"))
    };
    assert!(
        clash.starts_with("Main beam (beam) and North: Wall 1 (wall) overlap, 100 mm deep"),
        "{clash}"
    );
    assert!(
        texts(&out, "report")
            .iter()
            .any(|l| l.starts_with("Left out: 3 pairs")),
        "{:?}",
        texts(&out, "report")
    );
}

#[test]
fn what_cannot_be_checked_is_an_error_or_said() {
    let one = json!([{ "id": "u", "op": "brep_box", "inputs": { "size_x": 10, "size_y": 10, "size_z": 10 } }]);
    let err = |nodes: &Json, from: &str, inputs: Json| {
        try_run(nodes.clone(), &[(from, "c.parts")], inputs).unwrap_err()
    };
    assert!(err(&one, "u.brep", json!({})).contains("nothing to check"));
    let points = json!([{ "id": "p", "op": "point", "inputs": { "x": [0, 1], "y": 0, "z": 0 } }]);
    assert!(err(&points, "p.point", json!({})).contains("item 0 of `parts` is a point"));
    let two = json!([{ "id": "u", "op": "brep_box", "inputs": { "center": [[0, 0, 0], [5, 0, 0]], "size_x": 10, "size_y": 10, "size_z": 10 } }]);
    for (inputs, says) in [
        (json!({ "tolerance_mm": 0 }), "tolerance_mm must be > 0"),
        (json!({ "names": ["A"] }), "names has 1 values for 2"),
        (
            json!({ "clearance_mm": -1 }),
            "clearance_mm must be 0 or more",
        ),
        (json!({ "ignore": "A |" }), "A |"),
    ] {
        let e = err(&two, "u.brep", inputs);
        assert!(e.contains(says), "{e}");
    }
    let out = try_run(two, &[("u.brep", "c.parts")], json!({})).unwrap();
    assert_eq!(texts(&out, "clashes").len(), 1);
}

#[test]
fn the_example_has_the_mistakes_it_says() {
    let graph: GraphDoc =
        serde_json::from_str(include_str!("../../../../examples/clash_plant_room.json")).unwrap();
    let out = evaluate(&graph, &default_registry()).unwrap();
    let texts = |port: &str| -> Vec<String> {
        let (_, tree) = out
            .outputs
            .iter()
            .find(|(e, _)| e == &format!("check.{port}"))
            .unwrap();
        tree.iter_items()
            .map(|v| v.as_text().unwrap().to_string())
            .collect()
    };
    assert_eq!(
        texts("clashes"),
        [
            "Chiller (unit) and Back wall (wall) are 350 mm apart and need 600 mm, at (2.000, 5.900, 0.800)",
            "Main duct (duct) and Beam 2 (beam) overlap, 40 mm deep, at (4.000, 2.250, 2.870)",
            "Branch duct (duct) and Riser (pipe) overlap, 100 mm deep, at (6.100, 2.300, 2.150)",
            "Supply pipe (pipe) and Side wall (wall) overlap, 100 mm deep, at (-0.175, 5.375, 1.200)",
        ]
    );
    assert_eq!(
        (texts("touching").len(), texts("not_checked").len()),
        (9, 0)
    );
}

/// Two floors 3 m apart in metres, with a half turn stair through the hole it needs in the upper
/// one and a room beside it, against a box.
fn stairwell(floor_thickness_mm: f64, center: [f64; 3], size: [f64; 3]) -> EvalOutput {
    let slab = |z: f64| json!({ "center": [2, 0.5, z], "width": 9, "depth": 5 });
    let [size_x, size_y, size_z] = size;
    let nodes = json!([
        { "id": "ground", "op": "rectangle", "inputs": slab(0.0) },
        { "id": "above", "op": "rectangle", "inputs": slab(3.0) },
        { "id": "den", "op": "rectangle", "inputs": { "center": [5, 0.5, 0], "width": 2, "depth": 4 } },
        { "id": "stairs", "op": "building_stairs", "inputs": { "starts": [[0, 0, 0]], "height": 3, "shape": "half_left" } },
        { "id": "base", "op": "building_slabs", "inputs": { "kind": "base" } },
        { "id": "floor", "op": "building_slabs", "inputs": { "kind": "floor", "thickness_mm": floor_thickness_mm } },
        { "id": "rooms", "op": "building_rooms", "inputs": { "height": 2.5 } },
        { "id": "slabs", "op": "merge_lists", "inputs": {} },
        { "id": "rest", "op": "merge_lists", "inputs": {} },
        { "id": "all", "op": "merge_lists", "inputs": {} },
        { "id": "house", "op": "building_join", "inputs": {} },
        { "id": "duct", "op": "box", "inputs": { "center": center, "size_x": size_x, "size_y": size_y, "size_z": size_z } },
        { "id": "p", "op": "merge_lists", "inputs": {} }
    ]);
    let wires = [
        ("ground.curve", "base.outlines"),
        ("above.curve", "floor.outlines"),
        ("stairs.openings", "floor.openings"),
        ("den.curve", "rooms.outlines"),
        ("base.building", "slabs.a"),
        ("floor.building", "slabs.b"),
        ("stairs.building", "rest.a"),
        ("rooms.building", "rest.b"),
        ("slabs.list", "all.a"),
        ("rest.list", "all.b"),
        ("all.list", "house.parts"),
        ("house.building", "p.a"),
        ("duct.mesh", "p.b"),
        ("p.list", "c.parts"),
    ];
    try_run(nodes, &wires, json!({ "names": ["", "Duct"] })).unwrap()
}

#[test]
fn stairs_are_checked_and_rooms_are_said_to_be_space() {
    // Through both flights, and through the room beside them.
    let out = stairwell(200.0, [2.0, 0.5, 1.4], [8.0, 0.2, 0.2]);
    let clashes = texts(&out, "clashes");
    assert_eq!(clashes.len(), 1, "{clashes:?}");
    assert!(
        clashes[0].contains("Stair 1 (stair)") && clashes[0].contains("Duct"),
        "{clashes:?}"
    );
    // The stair stands on one slab and reaches the edge of the other.
    let touching = texts(&out, "touching");
    for slab in ["Base slab 1 (base)", "Floor 1 (floor)"] {
        assert!(
            touching
                .iter()
                .any(|t| t.contains("Stair 1") && t.contains(slab)),
            "{touching:?}"
        );
    }
    assert_eq!(texts(&out, "not_checked"), [] as [&str; 0]);
    let report = texts(&out, "report");
    assert!(
        report
            .iter()
            .any(|l| l.contains("1 room") && l.contains("space")),
        "{report:?}"
    );

    // Under the lower flight there is room for it, and a floor thicker than the stair was made
    // for runs into the flight that reaches under it.
    let out = stairwell(400.0, [2.4, -0.3, 0.2], [0.2, 0.2, 0.2]);
    let clashes = texts(&out, "clashes");
    assert_eq!(clashes.len(), 1, "{clashes:?}");
    assert!(
        clashes[0].contains("Floor 1 (floor)") && clashes[0].contains("Stair 1 (stair)"),
        "{clashes:?}"
    );
}
