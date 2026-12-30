//! How the texts of a drawing behave in CAD programs: notes as multileaders, and backgrounds behind
//! texts. The work is done by `algo_core::drawing`.

use std::collections::BTreeMap;

use algo_core::drawing::Ground;
use algo_core::{CoreError, DataTree, Drawing, Value, ValueType};
use serde_json::json;

use crate::drawing::{bad, flag, number, texts};
use crate::finish::per_branch;
use crate::lists::whole;
use crate::nodes::single_item;
use crate::registry::{NodeMeta, NodeOp, ParamAccess, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

/// What to say when none of `layers` has what was looked for.
fn nothing_on(layers: &[String], what: &str, drawing: &Drawing) -> CoreError {
    let there = drawing.text_layers();
    let there = if there.is_empty() {
        "the drawing has no texts outside its blocks".to_string()
    } else {
        format!("its texts lie on: {}", there.join(", "))
    };
    bad(format!("no {what} on the layers {}; {there}. Name one of those in `layers`, with `*` for any letters, and put this node after the ones that write", layers.join(", ")))
}

pub(crate) struct DrawingMultileadersNode;
impl NodeOp for DrawingMultileadersNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "drawing_multileaders".into(),
            category: "drawing".into(),
            description: "Write the notes of a drawing as multileaders in its DXF: each is one object that holds its text and all its leaders, as AutoCAD's own MLEADER command makes them, so they stay together when someone moves or edits it. Put it after the nodes that write the notes, `drawing_notes` first of all. Nothing looks different in PDF, SVG and PNG. The DXF is then in AutoCAD 2010 format instead of AutoCAD 2000: programs from before 2010 can't open it, and some simpler ones (LibreCAD, LibreOffice) open it but leave multileaders out. Notes without a leader stay texts. With `on` off it is the other way round: multileaders that `import_dxf` read become a text beside its leaders, for those programs.".into(),
            inputs: vec![
                port("drawing", ValueType::Drawing, ParamAccess::Item, None, "The drawing with its notes, and with its sheets if it has any"),
                port("layers", ValueType::Text, ParamAccess::List, Some(json!(["NOTES"])), "The layers whose notes are meant, on the drawing and on its sheets; `*` stands for any letters"),
                port("on", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Off writes them as a text beside its leaders instead"),
            ],
            outputs: vec![out_port("drawing", ValueType::Drawing, "The drawing with those notes as multileaders")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["drawing", "layers", "on"], &[], &["drawing"], |b, _| {
            let mut drawing = single_item(b[0], "drawing")?.as_drawing()?.clone();
            let (layers, on) = (texts(b[1])?, flag(b[2], "on")?);
            if drawing.set_multileaders(&layers, on) == 0 {
                return Err(nothing_on(&layers, "notes with leaders", &drawing));
            }
            Ok(vec![vec![Value::Drawing(drawing)]])
        })
    }
}

pub(crate) struct TextBackgroundsNode;
impl NodeOp for TextBackgroundsNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "text_backgrounds".into(),
            category: "drawing".into(),
            description: "Put a background behind the texts of a drawing, so that walls, hatches and equipment don't run through the words of notes and dimensions. In DXF it is the text's own background mask, which moves with it; PDF, SVG, PNG and the preview show the same. A background hides the drawing under it, never a note, dimension or mark (`section_symbol`, `elevation_symbol`) without a background: those are drawn over it. Texts that all have one can still hide each other where they overlap, and texts of an imported plan are part of the drawing: `hidden` says where. Put it after the nodes that write the texts. The DXF is then in AutoCAD 2010 format instead of AutoCAD 2000, which programs from before 2010 can't open. Texts in blocks are left as they are; name the layers of notes, as `*` takes in the frame and tables too, where backgrounds cut lines.".into(),
            inputs: vec![
                port("drawing", ValueType::Drawing, ParamAccess::Item, None, "The drawing with its texts, and with its sheets if it has any"),
                port("layers", ValueType::Text, ParamAccess::List, Some(json!(["NOTES", "DIMENSIONS"])), "The layers whose texts, notes and dimensions get one, on the drawing and on its sheets; `*` stands for any letters"),
                port("margin", ValueType::Number, ParamAccess::Item, Some(json!(Ground::USUAL)), "How far it reaches past the letters on every side, in their heights, 0 to 4. Behind dimensions it ends before their own line"),
                port("color", ValueType::Int, ParamAccess::Item, Some(json!(0)), "Colour index, 1 to 255 (2 yellow); 0 for the paper's own colour, which in CAD is that of the drawing area"),
                port("on", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Off takes backgrounds away, those that `import_dxf` read too"),
            ],
            outputs: vec![
                out_port("drawing", ValueType::Drawing, "The drawing with those backgrounds"),
                out_port("hidden", ValueType::Text, "Where a background hides part of another text, or of its leaders or lines, one line each: move one of the two"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["drawing", "layers", "margin", "color", "on"], &[], &["drawing", "hidden"], |b, _| {
            let mut drawing = single_item(b[0], "drawing")?.as_drawing()?.clone();
            let layers = texts(b[1])?;
            let color = whole(single_item(b[3], "color")?, "color")?;
            let color = match u8::try_from(color) {
                Ok(0) => None,
                Ok(c) => Some(c),
                Err(_) => return Err(bad(format!("color must be a colour index from 1 to 255, or 0 for the paper's own colour; got {color}"))),
            };
            let ground = Ground::new(color, number(b[2], "margin")?)?;
            let on = flag(b[4], "on")?;
            if drawing.set_ground(&layers, on.then_some(ground)) == 0 {
                return Err(nothing_on(&layers, "texts", &drawing));
            }
            let hidden = drawing.hidden_by_grounds().into_iter().map(Value::Text).collect();
            Ok(vec![vec![Value::Drawing(drawing)], hidden])
        })
    }
}

#[cfg(test)]
mod tests;
