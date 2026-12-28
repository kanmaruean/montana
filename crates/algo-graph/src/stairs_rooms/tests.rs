use std::collections::BTreeMap;

use algo_core::building::{End, StairShape};
use algo_core::ifc_import::{IfcObject, IfcOptions, read_ifc};
use algo_core::ifc::write_ifc;
use algo_core::{Building, Mesh};
use serde_json::{Value as Json, json};

use crate::{EvalOutput, GraphDoc, default_registry, evaluate};

fn try_run(graph: Json) -> crate::Result<EvalOutput> {
    evaluate(&serde_json::from_value::<GraphDoc>(graph).unwrap(), &default_registry())
}

fn numbers(out: &EvalOutput, end: &str) -> Vec<f64> {
    out.outputs.iter().find(|(e, _)| e == end).unwrap().1.iter_items().map(|v| v.as_number().unwrap()).collect()
}

fn volume(m: &Mesh) -> f64 {
    let v = m.vertices();
    m.faces().iter().map(|t| t.map(|i| v[i as usize] - v[0])).map(|[a, b, c]| a.dot(b.cross(c)) / 6.0).sum()
}

/// The objects of the IFC file a building makes, read back in metres.
fn read_back(b: &Building, kinds: &[&str]) -> Vec<IfcObject> {
    let mut file = Vec::new();
    write_ifc(b, "Test", &mut file).unwrap();
    let only = kinds.iter().map(|k| k.to_string()).collect();
    let read = read_ifc(std::str::from_utf8(&file).unwrap(), &IfcOptions { scale: 1e-3, only, ..Default::default() }).unwrap();
    assert_eq!(read.notes, Vec::<String>::new());
    read.objects
}

#[test]
fn the_example_house_reads_back_as_it_was_made() {
    let doc: GraphDoc = serde_json::from_str(include_str!("../../../../examples/gabled_house_ifc.json")).unwrap();
    let out = evaluate(&doc, &default_registry()).unwrap();
    let report = serde_json::to_value(out.inspection_report(&doc)).unwrap();
    let stats = &report["outputs"][0]["building_stats"];
    assert_eq!([&stats["walls"], &stats["slabs"], &stats["stairs"], &stats["doors"], &stats["windows"]], [15, 4, 1, 8, 9]);
    assert_eq!(report["outputs"][1]["building_stats"]["rooms"], 8);
    assert!(out.collect_merged_mesh().unwrap().stats().is_watertight);

    let b = out.collect_building().unwrap();
    let on = b.on_storey(&b.levels());
    assert_eq!((on.stairs, on.rooms), (vec![0], vec![0, 0, 0, 0, 1, 1, 1, 1]));
    // Attic walls that meet at a corner are cut off there at the same height, by whole planes.
    let bodies = b.wall_bodies().unwrap().0;
    assert_eq!(bodies.iter().filter(|w| w.top.is_some()).count(), 7);
    assert!(bodies.iter().filter_map(|w| w.top.as_ref()).all(|t| t.planes_do() && t.cells.iter().all(|c| c.end != End::Height)));

    let kinds = ["IfcWall", "IfcSlab", "IfcStairFlight", "IfcSpace"];
    let objects = read_back(&b, &kinds);
    let mut by_kind: BTreeMap<&str, Vec<f64>> = BTreeMap::new();
    for o in &objects {
        assert!(o.mesh.stats().is_watertight, "{}", o.name);
        by_kind.entry(o.kind.as_str()).or_default().push(volume(&o.mesh));
    }
    let stair = &b.stair_bodies().unwrap()[0];
    let landing = stair.landings[0].size.x * stair.landings[0].size.y * stair.landings[0].thickness;
    let slabs = b.slab_bodies().unwrap();
    for (kind, want) in kinds.into_iter().zip([
        bodies.iter().map(|w| w.volumes()[1]).collect::<Vec<_>>(),
        slabs.iter().map(|s| s.areas()[1] * s.thickness).chain([landing]).collect(),
        stair.flights.iter().map(|f| f.volume()).collect(),
        numbers(&out, "rooms.volumes_m3"),
    ]) {
        let got = &by_kind[kind];
        assert_eq!(got.len(), want.len(), "{kind}");
        for (got, want) in got.iter().zip(want) {
            assert!((got - want).abs() < 1e-4 * want, "{kind}: {got} for {want}");
        }
    }
}

/// A stair with the hole it asks for in the slab above, drawn in millimetres.
fn stair_graph(stair: Json) -> Json {
    let mut inputs = json!({ "starts": [2000, 3000, 0], "height": 3200, "model_unit_m": 0.001 });
    inputs.as_object_mut().unwrap().extend(stair.as_object().unwrap().clone());
    json!({ "nodes": [
        { "id": "st", "op": "building_stairs", "inputs": inputs },
        { "id": "ring", "op": "polyline", "inputs": { "points": [[-9000, -9000, 3200], [15000, -9000, 3200], [15000, 15000, 3200], [-9000, 15000, 3200]], "closed": true } },
        { "id": "f", "op": "building_slabs", "inputs": { "model_unit_m": 0.001 } }
    ], "wires": [
        { "from": "ring.curve", "to": "f.outlines" }, { "from": "st.openings", "to": "f.openings" }
    ], "outputs": ["st.building", "f.building", "st.risers", "st.riser_mm", "st.arrivals", "f.areas_m2"] })
}

#[test]
fn stairs_climb_to_the_floor_above_in_equal_steps() {
    for shape in StairShape::ALL {
        for direction in [json!([1, 0, 0]), json!([0, -1, 0]), json!([1, 2, 5])] {
            let out = try_run(stair_graph(json!({ "shape": shape.as_str(), "direction": direction }))).unwrap();
            assert_eq!((numbers(&out, "st.risers"), numbers(&out, "st.riser_mm")), (vec![18.0], vec![3200.0 / 18.0]));
            let arrival = out.outputs[4].1.iter_items().next().unwrap().as_point().unwrap();
            assert!((arrival.z - 3200.0).abs() < 1e-9);
            // The hole is as big as the stair, and nothing of the stair is in the slab: together
            // they fill what each fills alone.
            let b = out.collect_building().unwrap();
            let hole = b.slab_bodies().unwrap()[0].hole_areas()[0];
            assert!((numbers(&out, "f.areas_m2")[0] - (24.0 * 24.0 - hole)).abs() < 1e-9);
            let top = |o: &IfcObject| o.mesh.vertices().iter().map(|p| p.z).fold(0.0, f64::max);
            let flights = read_back(&b, &["IfcStairFlight"]);
            assert_eq!(flights.len(), if shape == StairShape::Straight { 1 } else { 2 });
            // The last tread is one step below the floor, or the flight reaches the slab's underside.
            let highest = flights.iter().map(top).fold(0.0, f64::max);
            assert!((highest - 3.2 * 17.0 / 18.0).abs() < 1e-6, "{shape}: {highest}");
        }
    }
    let out = try_run(stair_graph(json!({ "risers": 20, "first_risers": 8, "shape": "quarter_right" }))).unwrap();
    let b = out.collect_building().unwrap();
    assert_eq!((b.stairs[0].risers, b.stairs[0].first_risers, numbers(&out, "st.riser_mm")), (20, 8, vec![160.0]));
}

/// Four walls around 6 by 4 m under a shed roof, and a room in them.
fn hut(rooms: Json, roof_from: f64) -> Json {
    let mut inputs = json!({ "points": [1, 1, 0], "names": "Shed", "numbers": "01" });
    let list = inputs.as_object_mut().unwrap();
    list.extend(rooms.as_object().unwrap().clone());
    list.retain(|_, v| !v.is_null());
    json!({ "nodes": [
        { "id": "ring", "op": "polyline", "inputs": { "points": [[0, 0, 0], [6, 0, 0], [6, 4, 0], [0, 4, 0]], "closed": true } },
        { "id": "plane", "op": "polyline", "inputs": { "points": [[roof_from, -1, 3], [7, -1, 3], [7, 5, 6], [roof_from, 5, 6]], "closed": true } },
        { "id": "roof", "op": "building_slabs", "inputs": { "outline_at": "bottom" } },
        { "id": "w", "op": "building_walls", "inputs": { "height": 9, "side": "right",
            "opening_points": [[3, 0, 0], [6, 3, 1]], "opening_kind": "auto" } },
        { "id": "all", "op": "merge_lists" },
        { "id": "r", "op": "building_rooms", "inputs": inputs }
    ], "wires": [
        { "from": "ring.curve", "to": "w.lines" }, { "from": "plane.curve", "to": "roof.outlines" },
        { "from": "roof.building", "to": "w.roofs" }, { "from": "roof.building", "to": "all.a" },
        { "from": "w.building", "to": "all.b" }, { "from": "all.list", "to": "r.building" }
    ], "outputs": ["w.building", "roof.building", "r.building", "w.areas_m2", "w.volumes_m3", "r.areas_m2", "r.volumes_m3", "r.mesh", "w.mesh"] })
}

#[test]
fn walls_and_rooms_stop_under_the_roof() {
    let out = try_run(hut(json!({}), -1.0)).unwrap();
    // The roof's underside climbs half a metre per metre from 3.5 at y = 0.
    let hole = 0.9 * 2.1;
    let sides = [6.2 * 3.45 - hole, 4.2 * 4.5 - hole, 6.2 * 5.55, 4.2 * 4.5];
    for (got, want) in numbers(&out, "w.areas_m2").iter().zip(sides) {
        assert!((got - want).abs() < 1e-9, "{got} for {want}");
    }
    assert!((numbers(&out, "r.areas_m2")[0] - 24.0).abs() < 1e-9 && (numbers(&out, "r.volumes_m3")[0] - 24.0 * 4.5).abs() < 1e-9);
    // What the walls and the room fill together is the whole block under the roof.
    let block = 6.4 * 4.4 * 4.5;
    let filled = numbers(&out, "w.volumes_m3").iter().sum::<f64>() + 2.0 * hole * 0.2 + 24.0 * 4.5;
    assert!((filled - block).abs() < 1e-9, "{filled} for {block}");
    let b = out.collect_building().unwrap();
    assert_eq!((b.rooms[0].name.as_deref(), b.rooms[0].number.as_deref()), (Some("Shed"), Some("01")));
    // The room itself doesn't show with the walls, and its own mesh is the room.
    let mesh = |end: &str| out.outputs.iter().find(|(e, _)| e == end).unwrap().1.iter_items().next().unwrap().as_mesh().unwrap().clone();
    assert!((volume(&mesh("r.mesh")) - 108.0).abs() < 1e-9);
    let doors = b.clone().to_mesh().unwrap().faces().len();
    assert!(mesh("w.mesh").stats().is_watertight && doors > mesh("w.mesh").faces().len());

    // A height of its own, below the roof all over.
    let out = try_run(hut(json!({ "height": 2.5 }), -1.0)).unwrap();
    assert!((numbers(&out, "r.volumes_m3")[0] - 60.0).abs() < 1e-9);

    // A roof over a part only: the walls beside it keep their height, in the file too.
    let out = try_run(hut(json!({ "height": 9 }), 2.0)).unwrap();
    assert!((numbers(&out, "r.volumes_m3")[0] - (2.0 * 4.0 * 9.0 + 16.0 * 4.5)).abs() < 1e-9);
    let b = out.collect_building().unwrap();
    let want: Vec<f64> = numbers(&out, "w.volumes_m3").into_iter().chain(numbers(&out, "r.volumes_m3")).collect();
    for (o, want) in read_back(&b, &["IfcWall", "IfcSpace"]).iter().zip(want) {
        assert!((volume(&o.mesh) - want).abs() < 1e-4 * want, "{}: {} for {want}", o.name, volume(&o.mesh));
    }
}

#[test]
fn wrong_inputs_say_what_to_change() {
    for (stair, says) in [
        (json!({ "shape": "spiral" }), "shape must be one of straight, straight_landing, quarter_left, quarter_right, half_left, half_right, got 'spiral'"),
        (json!({ "risers": -1 }), "risers must be 0 or more"),
        (json!({ "risers": 1 }), "stair 0: a straight stair needs at least 2 risers, got 1"),
        (json!({ "max_riser_mm": 0 }), "max_riser_mm must be more than 0"),
        (json!({ "direction": [0, 0, 1] }), "level part"),
        (json!({ "shape": "half_left", "landing_mm": 200, "names": "Main" }), "stair 'Main': the first flight reaches"),
        (json!({ "going_mm": 0 }), "the going must be at least 1 mm"),
    ] {
        let err = try_run(stair_graph(stair.clone())).unwrap_err().to_string();
        assert!(err.contains(says), "{stair}: {err}");
    }
    for (room, says) in [
        (json!({ "points": null }), "wire in `points`"),
        (json!({ "points": [9, 9, 0] }), "points 0: is not closed in by walls"),
        (json!({ "points": [[1, 1, 0], [2, 2, 0]], "names": null, "numbers": null }), "points 1: is in the same room as point 0"),
        (json!({ "points": [6.1, 1, 0] }), "points 0: lies in a wall"),
        (json!({ "names": ["A", "B"] }), "names has 2 values for 1 rooms"),
        (json!({ "points": [1, 1, 20], "height": 2 }), "is not closed in"),
    ] {
        let err = try_run(hut(room.clone(), -1.0)).unwrap_err().to_string();
        assert!(err.contains(says), "{room}: {err}");
    }
    assert!(try_run(hut(json!({}), 2.0)).unwrap_err().to_string().contains("room 'Shed': part of the room has no slab above it"));
    // A window that reaches into the slope, and a roof that is only a floor.
    let mut g = hut(json!({}), -1.0);
    g["nodes"][3]["inputs"]["opening_points"] = json!([[3, 0, 1.4]]);
    let err = try_run(g).unwrap_err().to_string();
    assert!(err.contains("opening 0 reaches 3500 mm above the wall's foot, but there the roof cuts the wall off at 3400 mm"), "{err}");
    let mut g = hut(json!({}), -1.0);
    g["nodes"][2]["inputs"]["kind"] = json!("floor");
    assert!(try_run(g).unwrap_err().to_string().contains("no slab of kind `roof`"));
}
