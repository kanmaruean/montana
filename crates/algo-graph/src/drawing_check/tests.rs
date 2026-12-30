use algo_core::Value;
use algo_core::drawing::{CheckSpec, Problem, check_drawing, read_dxf, write_dxf};
use serde_json::{Value as Json, json};

use crate::{EvalOutput, GraphDoc, default_registry, evaluate};

fn example() -> Json {
    serde_json::from_str(include_str!("../../../../examples/drawing_check.json")).unwrap()
}

fn run(doc: Json) -> Result<EvalOutput, String> {
    let doc: GraphDoc = serde_json::from_value(doc).unwrap();
    evaluate(&doc, &default_registry()).map_err(|e| e.to_string())
}

/// The inputs of one node of a graph.
fn inputs<'a>(doc: &'a mut Json, id: &str) -> &'a mut Json {
    let node = doc["nodes"].as_array_mut().unwrap().iter_mut().find(|n| n["id"] == id).unwrap();
    if node["inputs"].is_null() {
        node["inputs"] = json!({});
    }
    &mut node["inputs"]
}

fn texts(out: &EvalOutput, end: &str) -> Vec<String> {
    let tree = &out.outputs.iter().find(|o| o.0 == end).unwrap().1;
    tree.iter_items().map(|v| v.as_text().unwrap().to_string()).collect()
}

/// The six mistakes planted in it, and nothing else.
#[test]
fn the_example_has_six_mistakes() {
    let out = run(example()).unwrap();
    let expected = [
        "E-101 at 175, 182 mm: \"KEEP CLEAR\" covers the mark 1/E-201",
        "E-101 at 265, 143 mm: \"DIMMED WITH DAYLIGHT\" runs over LUMINAIRE",
        "E-101 at 249, 216 mm: \"LOUDSPEAKER, 2 OFF ON WALL BRACKET\" runs over \"SEEN FROM THE DOOR\"",
        "E-101 at 130, 93 mm: the mark A/E-301 points to sheet E-301, which isn't there (and 1 more place there)",
        "E-101 at 289, 171 mm: the mark 3/E-201 points to a view that E-201 doesn't have; it has 1, 2",
        "E-101 at 314, 173 mm: SENSOR has no note (also on E-201)",
    ];
    assert_eq!(texts(&out, "check.findings"), expected);
    assert_eq!(texts(&out, "check.not_checked"), [""; 0]);
    assert_eq!(out.collect_table().unwrap().lines().count(), 1 + 8);
    // Drawn round them on both sheets, and the drawing that went in is as it was.
    let marked = out.collect_drawing().unwrap();
    let boxes = |n: usize| marked.layouts[n].sheet.entities.iter().filter(|e| marked.layouts[n].sheet.layers[e.layer].name == "DRAWING-CHECK").count();
    assert_eq!((marked.layouts.len(), boxes(0), boxes(1)), (2, 14, 2));
}

#[test]
fn mended_it_has_none() {
    let mut doc = example();
    inputs(&mut doc, "plan_more")["points"] = json!([[2000.0, 2500.0, 0.0], [8100.0, 2000.0, 0.0], [5000.0, 5000.0, 0.0]]);
    inputs(&mut doc, "plan_marks")["numbers"] = json!(["1", "2", "2"]);
    let check = inputs(&mut doc, "check");
    check["other_sheets"] = json!("E-3*");
    check["ignore"] = json!("SENSOR");
    doc["outputs"] = json!(["check.count", "check.findings", "check.report"]);
    let out = run(doc).unwrap();
    assert_eq!(texts(&out, "check.findings"), [""; 0]);
    assert!(matches!(out.outputs[0].1.iter_items().next(), Some(Value::Int(0))));
    assert!(texts(&out, "check.report").contains(&"`SENSOR` left out 1 finding".to_string()));
}

#[test]
fn what_it_can_not_take_is_said() {
    let with = |key: &str, value: Json| {
        let mut doc = example();
        inputs(&mut doc, "check")[key] = value;
        run(doc).err().unwrap()
    };
    assert!(with("notes_for", json!("often")).contains("notes_for is one of sheet, view, each, set, none, got 'often'"));
    assert!(with("tolerance_mm", json!(-1.0)).contains("tolerance_mm must be 0 or more"));
    assert!(with("ignore", json!("A | B | C")).contains("two names with `|` between them"));
}

/// Blocks and marks read back from a DXF file are known by their names and attributes.
#[test]
fn a_drawing_from_a_dxf_file_can_be_checked() {
    let mut doc = example();
    doc["outputs"] = json!(["model.drawing"]);
    let model = run(doc).unwrap().collect_drawing().unwrap();
    let mut file = Vec::new();
    write_dxf(&model, &mut file).unwrap();
    let read = read_dxf(&file).unwrap().drawing;
    let spec = CheckSpec { equipment: vec!["LUMINAIRE*".into(), "SPEAKER*".into(), "SHOWCASE*".into()], ..CheckSpec::default() };
    let names = |c: &algo_core::drawing::DrawingCheck| c.findings.iter().map(|f| (f.problem, f.what.clone(), f.with.clone())).collect::<Vec<_>>();
    let (before, after) = (check_drawing(&[&model], &spec).unwrap(), check_drawing(&[&read], &spec).unwrap());
    assert_eq!(names(&before), names(&after));
    assert_eq!(before.findings.iter().map(|f| f.problem).collect::<Vec<_>>(), [Problem::TextOverMark, Problem::TextOverEquipment, Problem::TextOverText, Problem::NoView]);
}
