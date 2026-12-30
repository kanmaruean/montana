use algo_core::ifc::write_ifc;
use algo_core::ifc_import::{IfcOptions, read_ifc};
use serde_json::{Value as Json, json};

use super::*;
use crate::{EvalOutput, GraphDoc, default_registry, evaluate};

fn try_run(graph: Json) -> crate::Result<EvalOutput> {
    evaluate(&serde_json::from_value::<GraphDoc>(graph).unwrap(), &default_registry())
}

/// Boxes 200 x 100 x 50 around the origin (or at `centers`), and equipment made of them.
fn graph(centers: Json, inputs: Json) -> Json {
    json!({
        "nodes": [
            { "id": "box", "op": "box", "inputs": { "center": centers, "size_x": 200, "size_y": 100, "size_z": 50 } },
            { "id": "e", "op": "building_equipment", "inputs": inputs }
        ],
        "wires": [{ "from": "box.mesh", "to": "e.parts" }],
        "outputs": ["e.building", "e.mesh", "e.report"]
    })
}

fn run(centers: Json, inputs: Json) -> (Building, Vec<String>) {
    let out = try_run(graph(centers, inputs)).unwrap();
    let report = out.outputs[2].1.iter_items().map(|v| v.as_text().unwrap().to_string()).collect();
    (out.collect_building().unwrap(), report)
}

fn error(centers: Json, inputs: Json) -> String {
    try_run(graph(centers, inputs)).unwrap_err().to_string()
}

fn middles(b: &Building) -> Vec<[f64; 3]> {
    b.equipment.iter().map(|e| e.placed_mesh(1.0).unwrap().bbox().unwrap().center().map(|v| (v * 1e6).round() / 1e6)).collect()
}

#[test]
fn one_part_goes_to_every_point_and_shares_its_shape() {
    let (b, report) = run(
        json!([0, 0, 25]),
        json!({ "points": [[1, 2, 3], [4, 2, 3]], "angles_deg": [0, 90], "kinds": "speaker", "names": "Speaker", "parts_unit_m": 0.001, "properties": ["ID=A; Set.Note=a; b", ""] }),
    );
    assert_eq!(middles(&b), [[1.0, 2.0, 3.025], [4.0, 2.0, 3.025]]);
    assert!(Arc::ptr_eq(&b.equipment[0].shape, &b.equipment[1].shape));
    let size = b.equipment[1].placed_mesh(1.0).unwrap().bbox().unwrap().size();
    assert!((size[0] - 0.1).abs() < 1e-12 && (size[1] - 0.2).abs() < 1e-12);
    assert_eq!(b.equipment[1].name.as_deref(), Some("Speaker 2"));
    let want = [["", "ID", "A"], ["Set", "Note", "a; b"]].map(|p| p.map(String::from));
    assert_eq!((b.equipment[0].properties.as_slice(), b.equipment[1].properties.len()), (&want[..], 0));
    assert_eq!(report, ["2 objects (2 speaker) of 1 shape with 12 triangles", "Largest: Speaker 1, 200 x 100 x 50 mm"]);
}

#[test]
fn parts_that_stand_where_they_belong_stay_there() {
    // Copies drawn in place have the same shape in the file, by their undersides.
    let (b, _) = run(json!([[1000, 0, 25], [7000, 500, 2025]]), json!({ "kinds": ["duct", "IfcDuctFitting.BEND"], "parts_unit_m": 0.001 }));
    assert_eq!(middles(&b), [[1.0, 0.0, 0.025], [7.0, 0.5, 2.025]]);
    assert_eq!(b.equipment[1].place.origin(), DVec3::new(7.0, 0.5, 2.0));
    assert_eq!(b.equipment[0].shape.mesh.vertices(), b.equipment[1].shape.mesh.vertices());
    // One plane carries both along, keeping them apart.
    let plane = json!({ "origin": [0, 0, 10], "x_axis": [0, 1, 0] });
    let (b, _) = run(json!([[1000, 0, 25], [7000, 500, 2025]]), json!({ "planes": plane, "parts_unit_m": 0.001 }));
    assert_eq!(middles(&b), [[0.0, 1.0, 10.025], [-0.5, 7.0, 12.025]]);
}

#[test]
fn what_does_not_fit_together_is_said() {
    let two = json!([[0, 0, 0], [500, 0, 0]]);
    assert!(error(json!([0, 0, 0]), json!({ "points": [[0, 0, 0]], "planes": "XY" })).contains("not both"));
    assert!(error(two.clone(), json!({ "points": [[0, 0, 0], [1, 0, 0], [2, 0, 0]] })).contains("2 parts for 3 places"));
    assert!(error(json!([[0, 0, 0], [500, 0, 0], [1000, 0, 0]]), json!({ "points": [[0, 0, 0], [1, 0, 0]] })).contains("2 points for 3 parts"));
    assert!(error(two.clone(), json!({ "points": [0, 0, 0] })).contains("in one place"));
    assert!(error(two.clone(), json!({ "angles_deg": 90 })).contains("angles_deg"));
    assert!(error(two.clone(), json!({ "kinds": ["duct", "dukt"] })).contains("kinds 1: unknown kind of equipment 'dukt'"));
    assert!(error(two.clone(), json!({ "names": ["a", "b", "c"] })).contains("names has 3 values"));
    assert!(error(two, json!({ "properties": "SP-01" })).contains("Name=value"));
    // Millimetres taken for metres are pointed out, and so is a class IFC4 lacks.
    let (_, report) = run(json!([0, 0, 0]), json!({ "kinds": "IfcSign" }));
    assert!(report[2].contains("Object 1") && report[2].contains("parts_unit_m"), "{report:?}");
    assert!(report[3].starts_with("IFC4 has no IfcSign: 1 object written as"), "{report:?}");
}

#[test]
fn a_file_goes_out_and_in_again() {
    let speaker = include_str!("../../../../examples/files/wall_speaker.ifc");
    let ports = [("meshes", "parts"), ("names", "names"), ("kinds", "kinds"), ("types", "products"), ("materials", "materials"), ("planes", "base_planes")];
    let wires: Vec<Json> = ports.iter().map(|(a, b)| json!({ "from": format!("i.{a}"), "to": format!("e.{b}") })).collect();
    let mut file = speaker.to_string();
    let first = read_ifc(speaker, &IfcOptions::default()).unwrap().objects;
    for _ in 0..2 {
        let graph = json!({
            "nodes": [
                { "id": "i", "op": "import_ifc", "inputs": { "file": file } },
                { "id": "e", "op": "building_equipment", "inputs": { "parts_unit_m": 0.001 } }
            ],
            "wires": wires.clone(),
            "outputs": ["e.building"]
        });
        let mut out = Vec::new();
        write_ifc(&try_run(graph).unwrap().collect_building().unwrap(), "Again", &mut out).unwrap();
        file = String::from_utf8(out).unwrap();
        let again = read_ifc(&file, &IfcOptions::default()).unwrap().objects;
        for (a, b) in first.iter().zip(&again) {
            assert_eq!((&a.name, &a.kind, &a.type_name, a.materials.join(", ")), (&b.name, &b.kind, &b.type_name, b.materials.join(", ")));
            assert!(a.size.distance(b.size) < 1e-3 && a.place.origin().distance(b.place.origin()) < 1e-3);
            assert_eq!(a.mesh.faces().len(), b.mesh.faces().len());
            // The file says which faces have which colour, in an order of its own.
            let colors = |m: &Mesh| {
                let mut colors = m.face_colors().unwrap().to_vec();
                colors.sort_unstable();
                colors
            };
            assert_eq!(colors(&a.mesh), colors(&b.mesh));
        }
        assert_eq!(first.len(), again.len());
    }
}

#[test]
fn the_example_office_is_clear_and_complete() {
    let doc: GraphDoc = serde_json::from_str(include_str!("../../../../examples/office_equipment_ifc.json")).unwrap();
    let out = evaluate(&doc, &default_registry()).unwrap();
    assert_eq!(out.outputs[3].1.item_count(), 0, "nothing is in the way");
    let report = serde_json::to_value(out.inspection_report(&doc)).unwrap();
    let stats = &report["outputs"][0]["building_stats"];
    assert_eq!(stats["equipment"]["speaker"], 6);
    assert_eq!((&stats["storeys"][1]["equipment"], &stats["storeys"][2]["equipment"]), (&json!(6), &json!(1)));
    assert_eq!(stats["openings"], 8);
    let mut file = Vec::new();
    write_ifc(&out.collect_building().unwrap(), "", &mut file).unwrap();
    let options = IfcOptions { only: vec!["IfcAudioVisualAppliance".into()], ..Default::default() };
    let read = read_ifc(std::str::from_utf8(&file).unwrap(), &options).unwrap();
    assert_eq!((read.objects.len(), read.notes.len()), (7, 0));
}

#[test]
fn a_clash_check_names_equipment_in_a_building() {
    let mut graph = graph(json!([[1000, 0, 25], [1100, 0, 25]]), json!({ "kinds": ["duct", "cable_tray"], "names": ["", "Tray"], "parts_unit_m": 0.001 }));
    graph["nodes"].as_array_mut().unwrap().push(json!({ "id": "c", "op": "clash_check" }));
    graph["wires"].as_array_mut().unwrap().push(json!({ "from": "e.building", "to": "c.parts" }));
    graph["outputs"] = json!(["c.clashes"]);
    let out = try_run(graph).unwrap();
    let clashes: Vec<&str> = out.outputs[0].1.iter_items().map(|v| v.as_text().unwrap()).collect();
    assert!(clashes.len() == 1 && clashes[0].starts_with("Duct 1 (duct) and Tray (cable_tray) overlap"), "{clashes:?}");
}
