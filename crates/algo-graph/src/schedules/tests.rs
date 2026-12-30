use serde_json::{Value as Json, json};

use crate::{EvalOutput, GraphDoc, default_registry, evaluate};

/// A wall of 4 m with a door and a window, and what `building_schedules` makes of it.
fn run(inputs: Json, outputs: &[&str], more: Json) -> Result<EvalOutput, String> {
    let mut nodes = vec![
        json!({ "id": "l", "op": "line", "inputs": { "start": [0, 0, 0], "end": [4000, 0, 0] } }),
        json!({ "id": "w", "op": "building_walls", "inputs": {
            "height": 3000, "thickness_mm": 100, "model_unit_m": 0.001, "opening_points": [[1000, 0, 0], [3000, 0, 900]],
            "opening_kind": "auto", "opening_width_mm": [900, 1200], "opening_height_mm": [2100, 1000], "opening_names": ["ประตู, 1", ""]
        } }),
        json!({ "id": "s", "op": "building_schedules", "inputs": inputs }),
    ];
    nodes.extend(more["nodes"].as_array().cloned().unwrap_or_default());
    let mut wires = vec![json!({ "from": "l.curve", "to": "w.lines" }), json!({ "from": "w.building", "to": "s.building" })];
    wires.extend(more["wires"].as_array().cloned().unwrap_or_default());
    let graph = json!({ "nodes": nodes, "wires": wires, "outputs": outputs });
    evaluate(&serde_json::from_value::<GraphDoc>(graph).unwrap(), &default_registry()).map_err(|e| e.to_string())
}

fn text(out: &EvalOutput, i: usize) -> String {
    out.outputs[i].1.iter_items().map(|v| v.as_text().unwrap()).collect::<Vec<_>>().join("\n")
}

#[test]
fn a_wall_gives_its_lists_and_a_file_with_all_of_them() {
    let out = run(json!({}), &["s.doors", "s.windows", "s.rooms", "s.wall_types", "s.notes"], json!({})).unwrap();
    assert_eq!(text(&out, 0).lines().nth(1).unwrap(), "\"ประตู, 1\",Level 0,Door hinged left 900 x 2100 mm - Wood,900,2100,left,Wood,1.89,Wall 1,100,no,,");
    assert!(text(&out, 2).lines().count() == 1 && text(&out, 4).contains("1 window, 1 wall"));
    // One file holds the lists that have lines, one after the other.
    let file = out.collect_table().unwrap();
    let firsts: Vec<&str> = file.split("\n\n").map(|t| t.split(',').next().unwrap()).collect();
    assert_eq!(firsts, ["door", "window", "wall_type"]);
    let empty = run(json!({}), &["s.rooms", "s.equipment"], json!({})).unwrap();
    assert!(empty.collect_table().unwrap_err().contains("are empty"));
}

#[test]
fn columns_are_picked_for_all_tables_or_for_one() {
    let pick = |columns: Json| run(json!({ "columns": columns }), &["s.doors", "s.windows", "s.rooms"], json!({}));
    let out = pick(json!(["height_mm: สูง (มม.)", "windows.width_mm: Width: clear", "door: Door"])).unwrap();
    let head = |i: usize| text(&out, i).lines().next().unwrap().to_string();
    assert_eq!([head(0), head(1), head(2)], ["Door,สูง (มม.)", "window,สูง (มม.),Width: clear", "room,สูง (มม.)"]);
    for wrong in ["colour: Colour", "rooms.frame", "attic.width_mm"] {
        let err = pick(json!([wrong])).unwrap_err();
        let name = wrong.split(':').next().unwrap();
        assert!(err.contains(&format!("no table has a column '{name}'; there are door, storey, type")), "{err}");
    }
}

#[test]
fn a_list_goes_on_a_drawing_and_several_buildings_make_one() {
    let more = json!({
        "nodes": [
            { "id": "t", "op": "drawing_table", "inputs": { "separator": ",", "heading_row": true } },
            { "id": "two", "op": "merge_lists" },
            { "id": "s2", "op": "building_schedules" }
        ],
        "wires": [
            { "from": "s.doors", "to": "t.rows" }, { "from": "w.building", "to": "two.a" }, { "from": "w.building", "to": "two.b" },
            { "from": "two.list", "to": "s2.building" }
        ]
    });
    let out = run(json!({ "columns": ["width_mm"] }), &["t.drawing", "s2.doors", "s2.notes"], more).unwrap();
    let said = out.outputs[0].1.iter_items().next().unwrap().as_drawing().unwrap().said();
    assert_eq!(said.iter().map(|s| s.words.as_str()).collect::<Vec<_>>(), ["door", "width_mm", "ประตู, 1", "900"]);
    assert_eq!(text(&out, 1).lines().count(), 3);
    assert!(text(&out, 2).contains("More than one door has the name ประตู, 1 (2 times)"));
}
