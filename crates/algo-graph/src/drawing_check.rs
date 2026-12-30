//! `drawing_check` looks a set of sheets over before it is issued. The work is done by
//! `algo_core::drawing`.

use std::collections::BTreeMap;

use algo_core::drawing::{CheckSpec, Finding, NotesFor, check_drawing};
use algo_core::{CoreError, DataTree, Drawing, Value, ValueType};
use serde_json::json;

use crate::drawing::{bad, number, texts};
use crate::nodes::{require_input, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, PortSpec, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

const NOTES_FOR: [(&str, NotesFor); 5] =
    [("sheet", NotesFor::Sheet), ("view", NotesFor::View), ("each", NotesFor::Each), ("set", NotesFor::Set), ("none", NotesFor::Nothing)];

/// Everything wired to a port as one list; empty when nothing is. One node checks one set.
fn all(inputs: &Outputs, name: &str) -> Vec<Value> {
    inputs.get(name).map(|t| t.iter_items().cloned().collect()).unwrap_or_default()
}

fn words(inputs: &Outputs, name: &str) -> Result<Vec<String>, CoreError> {
    let lines = texts(&all(inputs, name))?;
    Ok(lines.iter().flat_map(|t| t.lines()).map(|t| t.trim().to_string()).filter(|t| !t.is_empty()).collect())
}

fn list(values: impl IntoIterator<Item = Value>) -> DataTree<Value> {
    DataTree::from_list(values.into_iter().collect())
}

fn text(name: &str, what: &str) -> PortSpec {
    optional_port(name, ValueType::Text, ParamAccess::Tree, what)
}

fn tags(name: &str, usual: &str, what: &str) -> PortSpec {
    port(name, ValueType::Text, ParamAccess::Tree, Some(json!([usual])), what)
}

pub(crate) struct DrawingCheckNode;
impl NodeOp for DrawingCheckNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "drawing_check".into(),
            category: "drawing".into(),
            description: "Look a set of sheets over before it is issued: text that runs over equipment, over marks or over other text, marks that point to a sheet or a view that isn't there, and equipment that no note names. Wire the finished drawing in, after `drawing_layout` and `drawing_on_sheets`. Each sheet is looked at as it plots: what its viewports show, at their scales and without their frozen layers, and what is on the paper over it. A finding says on which sheet it is and where, in mm from the paper's lower left corner; one that several sheets show comes once and names them all. Look at `marked`, the same sheets with a numbered red box round each finding, and issue the drawing itself, not that. Read `not_checked` as well as `count`: what could not be told is there. Export the list with `table` and `--out check.csv`.".into(),
            inputs: vec![
                port("drawing", ValueType::Drawing, ParamAccess::Tree, None, "The finished drawing with its sheets; several with sheets are one set. A drawing without sheets, such as one from `drawing_sheet`, is checked as one sheet"),
                text("equipment", "The blocks that are equipment, by the name of the block or of the equipment; `*` stands for any letters (`SPEAKER*`). Unwired: blocks with an ID (`id_tags`) and those of `equipment_blocks`; the report names the others"),
                text("skip_blocks", "Blocks that are neither equipment nor marks, such as `DOOR*`"),
                port("notes_for", ValueType::Text, ParamAccess::Tree, Some(json!("sheet")), "Where each kind of equipment needs a note: `sheet` once on every sheet that shows it, `view` once in every viewport, `each` on every single one, `set` once in the whole set, `none` doesn't check. A leader that points at it, an ID or other text of its own that shows, a text right beside it, a legend with its symbol and, but for `each`, a text with its model number (a block name with digits in it) all count as a note"),
                text("other_sheets", "Sheets that marks may point to though they are not in this drawing, such as those of others in the project; `*` stands for any letters (`A-*`)"),
                port("tolerance_mm", ValueType::Number, ParamAccess::Tree, Some(json!(0.3)), "How far text may run into something on paper before it counts"),
                text("ignore", "Findings that are all right, as `one | other` by the two names in it (`what` and `with` of the table), `*` standing for any letters: `SP-01 | PENDANT*`. One name alone leaves out everything about it. The report says how many each left out"),
                tags("id_tags", "ID", "The attribute with a device's own number"),
                tags("number_tags", "NUMBER", "The attribute of marks and view titles with the number of the view. The second pair of a mark for two views has a 2 after it (`NUMBER2`)"),
                tags("sheet_tags", "SHEET", "The attribute with the sheet that view is on. Left empty or a dash, it is the sheet the mark is on"),
                tags("title_tags", "TITLE", "The attribute that makes such a block the title of a view, and not a mark that points to one"),
            ],
            outputs: vec![
                out_port("count", ValueType::Int, "How many findings there are"),
                out_port("findings", ValueType::Text, "Each finding in words: the sheet, where on it, and what is wrong"),
                out_port("table", ValueType::Text, "The findings as CSV, a line for every place: number, problem (`text over mark`, `text over equipment`, `text over text`, `no such sheet`, `no such view` or `no note`), sheet, x_mm and y_mm on the paper, what, with, finding, and where that is in the model"),
                out_port("marked", ValueType::Drawing, "The sheets with a numbered red box round each finding, on the layer DRAWING-CHECK: to look at, not to issue"),
                out_port("sheets", ValueType::Text, "The sheet each finding is on, the first of several"),
                out_port("points", ValueType::Point, "Where on that sheet it is, in mm from the paper's lower left corner"),
                out_port("not_checked", ValueType::Text, "What could not be told, and why. Look at these yourself"),
                out_port("report", ValueType::Text, "What was looked at and what was left out, a line each"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let given = all(inputs, "notes_for");
        let asked = single_item(&given, "notes_for")?.as_text()?.trim().to_lowercase();
        let notes_for = NOTES_FOR.iter().find(|n| n.0 == asked).map(|n| n.1).ok_or_else(|| {
            bad(format!("notes_for is one of {}, got '{asked}'", NOTES_FOR.map(|n| n.0).join(", ")))
        })?;
        let spec = CheckSpec {
            equipment: words(inputs, "equipment")?,
            skip_blocks: words(inputs, "skip_blocks")?,
            id_tags: words(inputs, "id_tags")?,
            number_tags: words(inputs, "number_tags")?,
            sheet_tags: words(inputs, "sheet_tags")?,
            title_tags: words(inputs, "title_tags")?,
            other_sheets: words(inputs, "other_sheets")?,
            notes_for,
            tolerance: number(&all(inputs, "tolerance_mm"), "tolerance_mm")?,
            ignore: words(inputs, "ignore")?,
        };
        let drawings: Vec<&Drawing> = require_input(inputs, "drawing")?.iter_items().map(Value::as_drawing).collect::<Result<_, _>>()?;
        if drawings.is_empty() {
            return Err(bad("nothing is wired to `drawing`, or its list is empty"));
        }
        let check = check_drawing(&drawings, &spec)?;
        let texts = |lines: Vec<String>| list(lines.into_iter().map(Value::Text));
        let point = |f: &Finding| Value::Point(f.at[0].middle().extend(0.0));
        Ok([
            ("count", DataTree::singleton(Value::Int(check.findings.len() as i64))),
            ("findings", texts(check.findings.iter().map(|f| check.line(f)).collect())),
            ("table", DataTree::singleton(Value::Text(check.table()))),
            ("sheets", texts(check.findings.iter().map(|f| check.sheets[f.at[0].sheet].clone()).collect())),
            ("points", list(check.findings.iter().map(point))),
            ("not_checked", texts(check.not_checked)),
            ("report", texts(check.report)),
            ("marked", DataTree::singleton(Value::Drawing(check.marked))),
        ]
        .map(|(n, t)| (n.to_string(), t))
        .into())
    }
}

#[cfg(test)]
mod tests;
