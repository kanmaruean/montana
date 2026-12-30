//! `compare_issues`: what changed from one issue of a drawing set to the next, with revision clouds
//! round it. The work is done by `algo_core::drawing`.

use std::collections::BTreeMap;
use std::sync::Arc;

use algo_core::drawing::{Issue, IssueChanges, IssueSpec, SheetChanges, SheetState, compare_issues};
use algo_core::import::file_bytes;
use algo_core::{CoreError, DataPath, DataTree, Value, ValueType};
use glam::DVec2;
use serde_json::json;

use crate::drawing::{bad, number, texts};
use crate::finish::points;
use crate::import::{Cache, file_text};
use crate::nodes::single_item;
use crate::registry::{NodeMeta, NodeOp, ParamAccess, optional_port, out_port, port};

/// What stands for the changes in `revision_row`.
const CHANGES: &str = "<CHANGES>";

type Outputs = BTreeMap<String, DataTree<Value>>;

static FILES: Cache<Issue> = Cache::new();

/// Everything wired to a port as one list; empty when nothing is.
fn all(inputs: &Outputs, name: &str) -> Vec<Value> {
    inputs.get(name).map(|t| t.iter_items().cloned().collect()).unwrap_or_default()
}

fn words(inputs: &Outputs, name: &str) -> Result<Vec<String>, CoreError> {
    Ok(texts(&all(inputs, name))?.iter().flat_map(|t| t.split(',')).map(|t| t.trim().to_string()).filter(|t| !t.is_empty()).collect())
}

/// An issue from the drawing or the file it is given as.
fn issue(inputs: &Outputs, drawing: &str, file: &str, which: &str) -> Result<Arc<Issue>, CoreError> {
    let (drawings, files) = (all(inputs, drawing), all(inputs, file));
    let text = match &files[..] {
        [] => "",
        f => single_item(f, file)?.as_text()?.trim(),
    };
    match (&drawings[..], text) {
        ([], "") => Err(bad(format!("the {which} issue is missing: wire its drawing to `{drawing}`, or give its DXF file with `--file NODE.{file}=set.dxf`"))),
        ([], _) => {
            let text = file_text(single_item(&files, file)?)?;
            FILES.get_or(text, "issue", || Issue::from_dxf(&file_bytes(text)?))
        }
        (d, "") => Ok(Arc::new(Issue::new(single_item(d, drawing)?.as_drawing()?.clone()))),
        _ => Err(bad(format!("the {which} issue is given twice, as `{drawing}` and as `{file}`; keep one of them"))),
    }
}

fn cell(text: &str) -> String {
    if text.contains([',', '"', '\n']) { format!("\"{}\"", text.replace('"', "\"\"")) } else { text.to_string() }
}

/// The changes as CSV, one line each, and one for a sheet that came or went.
fn table(found: &IssueChanges) -> String {
    let mut out = String::from("sheet,sheet_before,change,cloud\n");
    let mut line = |sheet: &str, was: &str, what: &str, cloud: &str| {
        out += &[sheet, was, what, cloud].map(cell).join(",");
        out.push('\n');
    };
    for s in &found.sheets {
        match &s.state {
            SheetState::New => line(&s.name, "", "new sheet", "no"),
            SheetState::Redrawn => line(&s.name, &s.name, "drawn anew", "no"),
            SheetState::Removed => line("", &s.name, "no longer in the set", "no"),
            SheetState::Compared { was } => {
                let before = was.as_ref().unwrap_or(&s.name);
                if was.is_some() && s.changes.is_empty() {
                    line(&s.name, before, "another number, nothing else", "no");
                }
                s.changes.iter().for_each(|c| line(&s.name, before, &c.what, if c.clouded { "yes" } else { "no" }));
            }
        }
    }
    out
}

pub(crate) struct CompareIssuesNode;
impl NodeOp for CompareIssuesNode {
    fn meta(&self) -> NodeMeta {
        let tree = ParamAccess::Tree;
        NodeMeta {
            op: "compare_issues".into(),
            category: "drawing".into(),
            description: "Compare a drawing set with the issue before: what changed on each sheet, as a list, and revision clouds round it on the sheets of the new issue. Each view is compared as it is seen, thing by thing, in mm on paper: parts that moved, came, went or look different, changed words and dimensions. How a file orders or cuts up its lines makes no difference, nor does where a drawing lies in the model. A sheet with another number is found by what is on it, and new sheets are named, not clouded all over. The title block is only listed, as it changes with every issue. Give each issue as a drawing (`drawing`, `before`) or as its DXF file (`file`, `before_file`). Export `drawing` with `--out set.dxf` or `set.pdf` and `table` with `--out changes.csv`; for a revision table wire `revision_rows` into `drawing_table`, and that and `sheet_names` into `drawing_on_sheets`. Read `notes`.".into(),
            inputs: vec![
                optional_port("drawing", ValueType::Drawing, tree, "The new issue, finished, with its sheets from `drawing_layout`; or one framed drawing without sheets"),
                optional_port("file", ValueType::Text, tree, "The new issue as a DXF file instead. `drawing` then has it as `import_dxf` and `dxf_sheet` read it: good to print with its clouds, but keep working in the file itself"),
                optional_port("before", ValueType::Drawing, tree, "The issue before, when it is a drawing of this graph"),
                optional_port("before_file", ValueType::Text, tree, "The issue before as a DXF file, which is the usual way: keep the file of each issue. DWG files can't be read: save a DXF copy from the CAD program"),
                port("revision", ValueType::Text, tree, Some(json!("")), "The new revision, such as `B`, in a triangle beside each cloud; empty for none"),
                port("revision_row", ValueType::Text, tree, Some(json!(CHANGES)), "How a row of the revision table reads, such as `B | 2026-03-09 | <CHANGES> | KM`: `<CHANGES>` is filled in with what changed on the sheet, and `<SHEET>` with its name. More lines are more rows: one without `<CHANGES>` is of an issue before (`A | 2026-02-02 | FIRST ISSUE | KM`), and goes on every sheet that isn't new. With rows of your own the table is taken to come after this, so texts gone from the title block are not told"),
                optional_port("title_area", ValueType::Point, tree, "The part of each sheet with its title block and revision table, as two opposite corners in mm from the paper's lower left corner: its words are only listed. Unwired: what the lines on layer TITLE-BLOCK go round, as in Montana's own title blocks. Give it for the template of an office, or clouds go round every new date"),
                optional_port("skip_layers", ValueType::Text, tree, "Layers that are not compared, on the sheets and in the model; `*` stands for any letters (`PLAN|*`)"),
                optional_port("renumbered", ValueType::Text, tree, "Sheets to compare with one of another number, as `NEW=OLD` (`A-103=A-102`), where that isn't found by itself; `A-104=` is a new sheet"),
                port("id_tags", ValueType::Text, tree, Some(json!(["ID"])), "The attribute with a device's own number, by which it is found again elsewhere"),
                port("layer", ValueType::Text, tree, Some(json!("REVISION-CLOUDS")), "The layer for the clouds. What lies on it already is of an issue before and is not compared"),
                port("tolerance_mm", ValueType::Number, tree, Some(json!(0.1)), "What lies closer together than this on paper is at the same place: 0.1 is 5 mm of the model at 1:50"),
            ],
            outputs: vec![
                out_port("drawing", ValueType::Drawing, "The new issue with its clouds, for `drawing_on_sheets`, or to export"),
                out_port("table", ValueType::Text, "All changes as CSV: sheet, its number before, what changed, and whether it has a cloud"),
                out_port("changes", ValueType::Text, "The same in words, `A-101: SPEAKER SP-03 moved 500 mm to the right`"),
                out_port("sheets", ValueType::Text, "What became of each sheet: `A-102: nothing changed`, `A-103: was A-102, 2 changes`, `A-104: new sheet`"),
                out_port("cloud_count", ValueType::Int, "How many clouds there are"),
                out_port("sheet_names", ValueType::Text, "The sheets that get rows, each in a branch of its own: those that changed or are new, and all others too when `revision_row` has rows of issues before"),
                out_port("revision_rows", ValueType::Text, "The rows of the revision table of each of these, in the same branches, for `rows` of `drawing_table`"),
                out_port("notes", ValueType::Text, "What could not be compared, or was left out"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let text = |name: &str| Ok::<_, CoreError>(single_item(&all(inputs, name), name)?.as_text()?.trim().to_string());
        let area: Vec<DVec2> = points(&all(inputs, "title_area"))?.iter().map(|p| p.truncate()).collect();
        let title_area = match area[..] {
            [] => None,
            [a, b] => Some([a, b]),
            _ => return Err(bad(format!("`title_area` takes two opposite corners of the title block, got {} points", area.len()))),
        };
        let renumbered = words(inputs, "renumbered")?.into_iter().map(|t| {
            let parts = t.split_once('=').filter(|p| !p.0.trim().is_empty());
            parts.map(|(new, old)| (new.trim().to_string(), old.trim().to_string())).ok_or_else(|| {
                bad(format!("`renumbered` needs the new number, `=` and the one before, such as `A-103=A-102`; got '{t}'"))
            })
        });
        let row = text("revision_row")?;
        let spec = IssueSpec {
            revision: text("revision")?,
            layer: text("layer")?,
            skip_layers: words(inputs, "skip_layers")?,
            title_area,
            table_follows: !row.trim().is_empty() && row != CHANGES,
            renumbered: renumbered.collect::<Result<_, _>>()?,
            id_tags: words(inputs, "id_tags")?,
            tolerance: number(&all(inputs, "tolerance_mm"), "tolerance_mm")?,
        };
        let new = issue(inputs, "drawing", "file", "new")?;
        let old = issue(inputs, "before", "before_file", "earlier")?;
        let found = compare_issues(&new, &old, &spec)?;

        let (mut names, mut rows) = (DataTree::new(), DataTree::new());
        for s in found.sheets.iter().filter(|s| s.state != SheetState::Removed) {
            let is_for = |line: &&str| if line.contains(CHANGES) { s.is_changed() } else { s.state != SheetState::New };
            // A row's cells are apart by `|`, which words of a drawing can hold too.
            let filled = |line: &str| line.replace(CHANGES, &s.summary().replace('|', "/")).replace("<SHEET>", &s.name);
            let own: Vec<Value> = row.lines().filter(|l| !l.trim().is_empty()).filter(is_for).map(|l| Value::Text(filled(l))).collect();
            if !own.is_empty() {
                let path = DataPath::new(vec![rows.branch_count()]);
                names.insert_branch(path.clone(), vec![Value::Text(s.name.clone())]);
                rows.insert_branch(path, own);
            }
        }
        let list = |all: Vec<String>| DataTree::from_list(all.into_iter().map(Value::Text).collect());
        let changes = found.sheets.iter().flat_map(|s| s.changes.iter().map(move |c| format!("{}: {}", s.name, c.what)));
        let clouds: usize = found.sheets.iter().map(|s| s.clouds.len()).sum();
        Ok([
            ("table", DataTree::singleton(Value::Text(table(&found)))),
            ("changes", list(changes.collect())),
            ("sheets", list(found.sheets.iter().map(SheetChanges::status).collect())),
            ("cloud_count", DataTree::singleton(Value::Int(clouds as i64))),
            ("sheet_names", names),
            ("revision_rows", rows),
            ("notes", list(found.notes.clone())),
            ("drawing", DataTree::singleton(Value::Drawing(found.drawing))),
        ]
        .map(|(n, t)| (n.to_string(), t))
        .into())
    }
}

#[cfg(test)]
mod tests {
    use algo_core::Drawing;
    use algo_core::drawing::write_dxf;

    use super::*;
    use crate::{GraphDoc, default_registry, evaluate};

    /// Two sheets of a plate with holes, and nodes after them; `holes` are where its holes are.
    fn run(holes: serde_json::Value, more: serde_json::Value, wires: serde_json::Value, outputs: &[&str]) -> Result<Vec<Vec<Value>>, String> {
        let layout = |id: &str, name: &str, scale: f64| {
            json!({ "id": id, "op": "drawing_layout", "inputs": {
                "name": name, "corners": [[20.0, 60.0, 0.0]], "widths_mm": 250.0, "heights_mm": 200.0, "scales": scale, "look_at": [0.0, 0.0, 0.0]
            } })
        };
        let mut nodes = vec![
            json!({ "id": "plate", "op": "rectangle", "inputs": { "width": 400.0, "depth": 300.0 } }),
            json!({ "id": "holes", "op": "polygon", "inputs": { "center": holes, "radius": 20.0, "sides": 48 } }),
            json!({ "id": "both", "op": "merge_lists" }),
            json!({ "id": "lines", "op": "drawing_curves", "inputs": { "layer": "PLATE" } }),
            json!({ "id": "block", "op": "title_block", "inputs": { "title": "PLATE", "number": "<SHEET>" } }),
            layout("a", "S-1", 2.0),
            layout("b", "S-2", 5.0),
        ];
        nodes.extend(more.as_array().unwrap().iter().cloned());
        let mut all: Vec<serde_json::Value> = [
            ("plate.curve", "both.a"), ("holes.curve", "both.b"), ("both.list", "lines.curves"), ("lines.drawing", "a.drawing"),
            ("a.drawing", "b.drawing"), ("block.title_block", "a.title_block"), ("block.title_block", "b.title_block"),
        ]
        .iter()
        .map(|(from, to)| json!({ "from": from, "to": to }))
        .collect();
        all.extend(wires.as_array().unwrap().iter().cloned());
        let doc = json!({ "version": "0.1", "nodes": nodes, "wires": all, "outputs": outputs });
        let doc: GraphDoc = serde_json::from_value(doc).unwrap();
        let out = evaluate(&doc, &default_registry()).map_err(|e| e.to_string())?;
        Ok(out.outputs.iter().map(|o| o.1.iter_items().cloned().collect()).collect())
    }

    const HOLES: [[f64; 3]; 2] = [[-150.0, 100.0, 0.0], [150.0, 100.0, 0.0]];

    /// The issue with holes at the usual places, as a file.
    fn before() -> String {
        let d = run(json!(HOLES), json!([]), json!([]), &["b.drawing"]).unwrap().remove(0).remove(0);
        let mut file = Vec::new();
        write_dxf(d.as_drawing().unwrap(), &mut file).unwrap();
        String::from_utf8(file).unwrap()
    }

    fn words(values: &[Value]) -> Vec<&str> {
        values.iter().map(|v| v.as_text().unwrap()).collect()
    }

    fn wire(from: &str, to: &str) -> serde_json::Value {
        json!({ "from": from, "to": to })
    }

    #[test]
    fn a_set_is_held_against_the_file_of_the_issue_before() {
        let node = json!([{ "id": "c", "op": "compare_issues", "inputs": {
            "before_file": before(), "revision": "B", "revision_row": "A | FIRST ISSUE\nB | <SHEET>: <CHANGES>"
        } }]);
        let outputs = ["c.changes", "c.table", "c.sheets", "c.cloud_count", "c.sheet_names", "c.revision_rows", "c.notes", "c.drawing"];
        let to_c = json!([wire("b.drawing", "c.drawing")]);
        let out = run(json!([[-150.0, 100.0, 0.0], [150.0, 60.0, 0.0]]), node.clone(), to_c.clone(), &outputs).unwrap();
        let what = "lines on layer PLATE moved 40 mm down";
        assert_eq!(words(&out[0]), [format!("S-1: {what}"), format!("S-2: {what}")]);
        assert_eq!(words(&out[1])[0], format!("sheet,sheet_before,change,cloud\nS-1,S-1,{what},yes\nS-2,S-2,{what},yes\n"));
        assert_eq!(words(&out[2]), ["S-1: 1 change", "S-2: 1 change"]);
        assert_eq!((out[3][0].as_int().unwrap(), words(&out[4]), out[6].len()), (2, vec!["S-1", "S-2"], 0));
        let row = "Lines on layer PLATE moved 40 mm down";
        assert_eq!(words(&out[5]), ["A | FIRST ISSUE".to_string(), format!("B | S-1: {row}"), "A | FIRST ISSUE".into(), format!("B | S-2: {row}")]);
        let clouds = |d: &Drawing| d.layouts.iter().map(|l| l.sheet.layers.iter().filter(|l| l.name == "REVISION-CLOUDS").count()).sum::<usize>();
        assert_eq!(clouds(out[7][0].as_drawing().unwrap()), 2);
        // Nothing changed: no clouds, and only the rows of before.
        let out = run(json!(HOLES), node, to_c, &outputs).unwrap();
        assert_eq!((out[0].len(), words(&out[2])), (0, vec!["S-1: nothing changed", "S-2: nothing changed"]));
        assert_eq!((words(&out[5]), clouds(out[7][0].as_drawing().unwrap())), (vec!["A | FIRST ISSUE"; 2], 0));
    }

    #[test]
    fn rows_go_into_the_tables_of_their_sheets() {
        let nodes = json!([
            { "id": "c", "op": "compare_issues", "inputs": { "before_file": before(), "revision_row": "B | <CHANGES>" } },
            { "id": "rows", "op": "drawing_table", "inputs": { "top_left": [280.0, 200.0, 0.0], "width_mm": 120.0 } },
            { "id": "set", "op": "drawing_on_sheets" }
        ]);
        let wires = json!([
            wire("b.drawing", "c.drawing"), wire("c.revision_rows", "rows.rows"), wire("c.drawing", "set.drawing"),
            wire("rows.drawing", "set.put"), wire("c.sheet_names", "set.sheets")
        ]);
        let out = run(json!([[-150.0, 100.0, 0.0]]), nodes, wires, &["set.drawing"]).unwrap();
        let d = out[0][0].as_drawing().unwrap();
        for l in &d.layouts {
            let said: Vec<String> = l.sheet.said().iter().map(|s| s.words.replace('\n', " ")).collect();
            assert!(said.iter().any(|s| s == "Lines on layer PLATE removed"), "{}: {said:?}", l.name);
        }
    }

    #[test]
    fn two_files_or_two_drawings_do_too() {
        let node = json!([{ "id": "c", "op": "compare_issues", "inputs": { "before_file": before(), "file": before() } }]);
        let out = run(json!(HOLES), node, json!([]), &["c.sheets", "c.drawing"]).unwrap();
        assert_eq!(words(&out[0]), ["S-1: nothing changed", "S-2: nothing changed"]);
        assert_eq!(out[1][0].as_drawing().unwrap().layouts.len(), 2);
        let node = json!([{ "id": "c", "op": "compare_issues" }]);
        let out = run(json!(HOLES), node, json!([wire("b.drawing", "c.drawing"), wire("a.drawing", "c.before")]), &["c.sheets"]).unwrap();
        assert_eq!(words(&out[0]), ["S-1: nothing changed", "S-2: new sheet"]);
    }

    #[test]
    fn a_table_that_is_still_to_come_is_not_missing() {
        let first = json!([
            { "id": "rows", "op": "drawing_table", "inputs": { "top_left": [280.0, 40.0, 0.0], "width_mm": 120.0, "rows": ["A | FIRST ISSUE"] } },
            { "id": "set", "op": "drawing_on_sheets" }
        ]);
        let set = [wire("b.drawing", "set.drawing"), wire("rows.drawing", "set.put")];
        let compared = |row: &str| {
            let mut nodes = first.as_array().unwrap().clone();
            nodes.push(json!({ "id": "c", "op": "compare_issues", "inputs": { "revision_row": row, "title_area": [[270.0, 0.0, 0.0], [420.0, 60.0, 0.0]] } }));
            let mut wires = set.to_vec();
            wires.extend([wire("b.drawing", "c.drawing"), wire("set.drawing", "c.before")]);
            run(json!(HOLES), json!(nodes), json!(wires), &["c.sheets", "c.changes"]).unwrap()
        };
        assert_eq!(words(&compared("<CHANGES>")[1])[0], "S-1: title block: 2 texts removed");
        assert_eq!(words(&compared("B | <CHANGES>")[0]), ["S-1: nothing changed", "S-2: nothing changed"]);
    }

    #[test]
    fn the_example_finds_what_its_description_says() {
        let mut doc: serde_json::Value = serde_json::from_str(include_str!("../../../examples/drawing_revision_clouds.json")).unwrap();
        let first = include_str!("../../../examples/files/reading_room_a.dxf");
        let compare = doc["nodes"].as_array_mut().unwrap().iter_mut().find(|n| n["id"] == "compare").unwrap();
        compare["inputs"]["before_file"] = json!(first);
        doc["outputs"] = json!(["compare.sheets", "compare.cloud_count", "compare.sheet_names", "set.drawing"]);
        let out = evaluate(&serde_json::from_value(doc).unwrap(), &default_registry()).unwrap().outputs;
        let items: Vec<Vec<Value>> = out.iter().map(|o| o.1.iter_items().cloned().collect()).collect();
        assert_eq!(words(&items[0]), ["L-101: 6 changes", "L-102: new sheet", "L-103: was L-102, only its title block changed"]);
        assert_eq!((items[1][0].as_int().unwrap(), words(&items[2])), (5, vec!["L-101", "L-102", "L-103"]));
        assert_eq!(items[3][0].as_drawing().unwrap().layouts.len(), 3);
    }

    #[test]
    fn wrong_inputs_say_what_would_be_right() {
        let error = |inputs: serde_json::Value, wires: serde_json::Value| {
            run(json!(HOLES), json!([{ "id": "c", "op": "compare_issues", "inputs": inputs }]), wires, &["c.drawing"]).unwrap_err()
        };
        let new = || wire("b.drawing", "c.drawing");
        let e = error(json!({}), json!([new()]));
        assert!(e.contains("the earlier issue is missing: wire its drawing to `before`, or give its DXF file with `--file NODE.before_file=set.dxf`"), "{e}");
        let e = error(json!({ "before_file": before() }), json!([new(), wire("a.drawing", "c.before")]));
        assert!(e.contains("the earlier issue is given twice"), "{e}");
        let e = error(json!({ "before_file": before(), "renumbered": "S-3" }), json!([new()]));
        assert!(e.contains("such as `A-103=A-102`; got 'S-3'"), "{e}");
        let e = error(json!({ "before_file": before(), "title_area": [[1.0, 2.0, 0.0]] }), json!([new()]));
        assert!(e.contains("two opposite corners of the title block, got 1 points"), "{e}");
    }
}
