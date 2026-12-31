use algo_core::drawing::Drawing;
use base64::Engine;
use serde_json::{Value as Json, json};

use super::*;
use crate::eval::EvalOutput;
use crate::nodes::default_registry;
use crate::{GraphDoc, evaluate};

fn studio() -> String {
    let file = include_bytes!("../../../../examples/files/studio_scan.ply");
    format!(
        "data:;base64,{}",
        base64::engine::general_purpose::STANDARD.encode(file)
    )
}

fn run(nodes: Json, wires: Json, outputs: Json) -> Result<EvalOutput, String> {
    let doc: GraphDoc = serde_json::from_value(
        json!({ "version": "0.1", "nodes": nodes, "wires": wires, "outputs": outputs }),
    )
    .unwrap();
    evaluate(&doc, &default_registry()).map_err(|e| e.to_string())
}

fn first<'a>(out: &'a EvalOutput, end: &str) -> &'a Value {
    out.outputs
        .iter()
        .find(|(e, _)| e == end)
        .unwrap()
        .1
        .iter_items()
        .next()
        .unwrap()
}

/// Ten by ten points on the floor of a box, a corner of it at the origin, and one above.
const FEW: &str = "ply\nformat ascii 1.0\nelement vertex 5\nproperty float x\nproperty float y\nproperty float z\nend_header\n0 0 0\n2 0 0\n2 1 0\n0 1 0\n0 0 3\n";

#[test]
fn a_scan_is_read_scaled_and_cropped() {
    let out = run(
        json!([
            { "id": "s", "op": "import_scan", "inputs": { "file": FEW } },
            { "id": "k", "op": "scan_scale", "inputs": { "from": [[0, 0, 0]], "to": [[2, 0, 0]], "distance": 5000 } },
            { "id": "c", "op": "scan_crop", "inputs": { "corner_a": [5100, 2600, 100], "corner_b": [-100, -100, -100] } },
            { "id": "o", "op": "scan_crop", "inputs": { "corner_a": [5100, 2600, 100], "corner_b": [-100, -100, -100], "outside": true } }
        ]),
        json!([{ "from": "s.cloud", "to": "k.scan" }, { "from": "k.scan", "to": "c.scan" }, { "from": "k.scan", "to": "o.scan" }]),
        json!(["s.report", "k.factor", "k.scan", "c.points", "o.scan"]),
    )
    .unwrap();
    assert!(
        first(&out, "s.report")
            .as_text()
            .unwrap()
            .starts_with("PLY: 5 points\n2 x 1 x 3 across\n")
    );
    assert_eq!(first(&out, "k.factor").as_number().unwrap(), 2500.0);
    assert_eq!(first(&out, "c.points").as_number().unwrap(), 4.0);
    assert_eq!(
        first(&out, "o.scan").as_cloud().unwrap().points(),
        [DVec3::new(0.0, 0.0, 7500.0)]
    );
    let doc: GraphDoc = serde_json::from_value(
        json!({ "version": "0.1", "nodes": [], "wires": [], "outputs": [] }),
    )
    .unwrap();
    let report = serde_json::to_value(out.inspection_report(&doc)).unwrap();
    assert_eq!(
        report["outputs"][2]["cloud_stats"],
        json!([{ "points": 5, "colored": false, "corners": [[0.0, 0.0, 0.0], [5000.0, 2500.0, 7500.0]] }])
    );
    // A cloud is no solid and no mesh.
    assert!(out.collect_merged_mesh().is_err());
}

#[test]
fn what_is_missing_or_wrong_is_said() {
    let import = |file: &str| {
        run(
            json!([{ "id": "s", "op": "import_scan", "inputs": { "file": file } }]),
            json!([]),
            json!(["s.cloud"]),
        )
        .err()
        .unwrap()
    };
    assert!(import("").contains("--file"));
    assert!(import("solid a\nendsolid a\n").contains("neither a PLY nor an E57"));
    let mesh = run(
        json!([{ "id": "m", "op": "import_mesh", "inputs": { "file": FEW } }]),
        json!([]),
        json!(["m.mesh"]),
    );
    assert!(mesh.err().unwrap().contains("use `import_scan`"));
    let section = |op: &str, inputs: Json| {
        run(
            json!([{ "id": "s", "op": "import_scan", "inputs": { "file": FEW } }, { "id": "c", "op": op, "inputs": inputs }]),
            json!([{ "from": "s.cloud", "to": "c.scan" }]),
            json!(["c.scan"]),
        )
        .err()
        .unwrap()
    };
    assert!(
        section(
            "scan_scale",
            json!({ "from": [[0, 0, 0]], "to": [[2, 0, 0], [1, 1, 1]], "distance": 5 })
        )
        .contains("as many items")
    );
    assert!(section("scan_level", json!({})).contains("too small to level"));
    assert!(section("scan_crop", json!({ "corner_a": [0, 0, 0] })).contains("corner"));
}

/// The scan of the example was made from a studio of 6400 x 4200 x 2600 with a door opening from
/// 1000 to 1900 along the front and a window from 2300 to 4700 along the back.
#[test]
fn the_example_measures_as_the_studio_it_was_made_from() {
    let mut doc: GraphDoc =
        serde_json::from_str(include_str!("../../../../examples/scan_room_plan.json")).unwrap();
    let scan = doc
        .nodes
        .iter_mut()
        .find(|n| n.op == "import_scan")
        .unwrap();
    scan.inputs.insert("file".into(), json!(studio()));
    let sheet = doc.outputs[0].clone();
    doc.outputs = vec![
        sheet,
        "size.factor".into(),
        "level.scan".into(),
        "plan_lines.lines".into(),
    ];
    let out = evaluate(&doc, &default_registry()).unwrap();
    let factor = first(&out, "size.factor").as_number().unwrap();
    assert!((factor * 3.17 - 1.0).abs() < 1e-3, "{factor}");
    let bbox = first(&out, "level.scan")
        .as_cloud()
        .unwrap()
        .main_bbox()
        .unwrap();
    let size = DVec3::from_array(bbox.max) - DVec3::from_array(bbox.min);
    assert!(
        (size - DVec3::new(6400.0, 4200.0, 2600.0))
            .abs()
            .max_element()
            < 40.0,
        "{size}"
    );
    let lines: Vec<[DVec3; 2]> = out.outputs[3]
        .1
        .iter_items()
        .map(|v| {
            let curve = v.as_curve().unwrap();
            [curve.points()[0], *curve.points().last().unwrap()]
        })
        .collect();
    // Walls within a centimetre, straight, and open where the door is.
    for (at, x) in [
        (-3200.0, true),
        (3200.0, true),
        (-2100.0, false),
        (2100.0, false),
    ] {
        let off = |p: DVec3| ((if x { p.x } else { p.y }) - at).abs();
        assert!(
            lines
                .iter()
                .filter(|l| off(l[0]) < 10.0 && off(l[1]) < 10.0)
                .count()
                >= 1,
            "{at}: {lines:?}"
        );
    }
    let front = lines
        .iter()
        .filter(|l| l.iter().all(|p| (p.y + 2100.0).abs() < 10.0));
    let mut ends: Vec<f64> = front
        .flat_map(|l| [l[0].x, l[1].x])
        .filter(|x| (-2500.0..-1000.0).contains(x))
        .collect();
    ends.sort_by(f64::total_cmp);
    assert!(
        ends.iter().any(|x| (x + 2200.0).abs() < 60.0)
            && ends.iter().any(|x| (x + 1300.0).abs() < 60.0),
        "{ends:?}"
    );
    let Value::Drawing(drawing) = first(&out, &doc.outputs[0]) else {
        panic!()
    };
    let layers = |d: &Drawing| d.layers.iter().map(|l| l.name.clone()).collect::<Vec<_>>();
    for name in ["SCAN-PICTURE", "SCAN-LINES", "SCAN-POINTS", "NEW-WALLS"] {
        assert!(
            layers(drawing).iter().any(|l| l == name),
            "{:?}",
            layers(drawing)
        );
    }
}

#[test]
fn scan_section_cuts_the_surface_when_cloud_and_mesh_are_merged() {
    // A 2000 x 1000 wall whose only vertices are at z = 0 and z = 2000: at z = 1000 with
    // thickness 20 no vertex falls in the slice, so cutting the merged cloud + mesh only succeeds
    // when the surface is preferred.
    let wall = "\
ply
format ascii 1.0
element vertex 4
property float x
property float y
property float z
element face 1
property list uchar int vertex_indices
end_header
0 0 0
2000 0 0
2000 0 2000
0 0 2000
4 0 1 2 3
";
    let out = run(
        json!([
            { "id": "s", "op": "import_scan", "inputs": { "file": wall } },
            { "id": "m", "op": "merge_lists" },
            { "id": "cut", "op": "scan_section", "inputs": { "origin": [0, 0, 1000], "thickness": 20 } }
        ]),
        json!([
            { "from": "s.cloud", "to": "m.a" },
            { "from": "s.mesh", "to": "m.b" },
            { "from": "m.list", "to": "cut.scan" }
        ]),
        json!(["cut.lines"]),
    )
    .unwrap();
    let len = first(&out, "cut.lines").as_curve().unwrap().length().unwrap();
    assert!((len - 2000.0).abs() < 20.0, "{len}");
}
