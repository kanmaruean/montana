//! `signal_diagram`: devices, their ports and the cables between them, drawn from lists. The work is
//! done by `algo_core::drawing`.

use std::collections::BTreeMap;

use algo_core::drawing::{DiagramSpec, signal_diagram};
use algo_core::{CoreError, DataTree, Value, ValueType};
use glam::DVec3;
use serde_json::json;

use crate::drawing::{bad, flag, number, texts};
use crate::finish::per_branch_with;
use crate::fonts::{font_port, letters};
use crate::lists::whole;
use crate::nodes::single_item;
use crate::registry::{NodeMeta, NodeOp, ParamAccess, optional_port, out_port, port};
use crate::template::{TOP_LEFT, split_rows};

type Outputs = BTreeMap<String, DataTree<Value>>;

pub(crate) struct SignalDiagramNode;
impl NodeOp for SignalDiagramNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "signal_diagram".into(),
            category: "drawing".into(),
            description: "A diagram of how devices are connected, drawn from two lists: a box with named ports for each device, and every cable as a line from port to port, with its label at both ends. For audio, video, network, control and other signal systems. Signals run from left to right: what feeds another device stands left of it, devices of a group stand together in a frame, and cables bend round devices, cross at right angles and never run on top of each other. Mistakes in the lists, such as a port used twice or a cable to a device that isn't there, are all named at once. Move a device by hand with `places`; wire or paste the `places` output back in to keep a whole layout as it is. Sizes are paper millimetres: put it on a sheet with `drawing_layout`, and explain the kinds of cable with `drawing_legend` (`layers_of`). It shows what is connected, not where cables run in a building.".into(),
            inputs: vec![
                port("devices", ValueType::Text, ParamAccess::List, None, "A row per device, its cells apart by `separator`: `ID | name | group | ports on the left | ports on the right`, with commas between ports: `SW-1 | Video switcher | RACK | IN 1..4 | OUT 1, OUT 2, LAN`. Inputs usually go on the left and outputs on the right. Name, group and ports can be empty. `1..4` stands for 1, 2, 3, 4, and `CAM-01..12` in the ID makes twelve devices"),
                optional_port("cables", ValueType::Text, ParamAccess::List, "A row per cable: `from | to | kind | label`, each end as `DEVICE/PORT`: `CAM-1/SDI | SW-1/IN 1 | video | V-01`. Ranges run side by side: `CAM-1..4/SDI | SW-1/IN 1..4 | video | V-01..04`. A device alone gets a port without a name. `> LOBBY RACK, SHEET 4` is an end somewhere else, in words. A fifth cell of `text` draws the cable as two short ends that name each other, `line` always as a line"),
                optional_port("kinds", ValueType::Text, ParamAccess::List, "How the cables of a kind look: `kind | colour | line type | thickness in mm | ports`: `network | 3 | dashed | 0.25 | LAN*, NET*`. Colours are AutoCAD colour indices (1 red, 3 green, 5 blue, 7 black); line types are continuous, dashed, hidden and center. With names of ports in the last cell (`*` for any letters), a cable of this kind in another port is a mistake. Empty cells and unwired: colours by turns. With any kinds given, a cable of a kind that isn't listed is a mistake"),
                optional_port("places", ValueType::Text, ParamAccess::List, "Devices to place by hand: `ID | 120 | 45`, the millimetres from the upper left corner of the diagram to that of the device, right and down (rounded to the grid of half a port's height). The others stay where they are, but give way. The `places` output lists all devices in this form"),
                port("order", ValueType::Text, ParamAccess::Item, Some(json!("listed")), "Devices one under another: `listed` as in the list, so that a device added at the end moves little; or `untangled`, in the order with the fewest crossings, where a new device can move others"),
                port("longest_line_mm", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Cables with a longer way than this on paper are drawn as two short ends that name each other, which keeps a large diagram readable; 0 draws all as lines"),
                port("stop_at_mistakes", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Fail and name every mistake in the lists; false draws the diagram without the cables that can't be drawn, and names the mistakes in `notes`"),
                port("arrows", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Arrowheads where cables arrive"),
                port("text_height_mm", ValueType::Number, ParamAccess::Item, Some(json!(2.0)), "Height of the capitals of the ports' names; everything else goes by it, ports being 2.5 times as far apart"),
                port("gap_mm", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Least space between devices one under another; 0 for the usual one"),
                font_port(),
                port("layer", ValueType::Text, ParamAccess::Item, Some(json!("SIGNAL")), "What the names of its layers begin with: `SIGNAL-DEVICES`, `SIGNAL-PORTS`, `SIGNAL-GROUPS`, and a layer for each kind of cable, such as `SIGNAL-VIDEO`"),
                port("device_color", ValueType::Int, ParamAccess::Item, Some(json!(7)), "Colour index of the devices and their ports, 1 to 255"),
                port("group_color", ValueType::Int, ParamAccess::Item, Some(json!(8)), "Colour index of the frames of groups, 1 to 255"),
                port("separator", ValueType::Text, ParamAccess::Item, Some(json!("|")), "What stands between the cells of all four lists; `,` reads CSV, a row per line, with quotes round a cell that has commas in it, such as ports"),
                port("heading_row", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "The first row of `devices`, `cables`, `kinds` and `places` holds headings, as in a CSV from a spreadsheet"),
                port("top_left", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), TOP_LEFT),
            ],
            outputs: vec![
                out_port("drawing", ValueType::Drawing, "The diagram in paper millimetres"),
                out_port("width_mm", ValueType::Number, "Its width"),
                out_port("height_mm", ValueType::Number, "Its height"),
                out_port("bottom_left", ValueType::Point, "Its lower left corner, to put the next thing under it"),
                out_port("places", ValueType::Text, "Where every device is, in the form of the `places` input"),
                out_port("crossings", ValueType::Int, "How often cables cross: compare `order` or `places` by it"),
                out_port("notes", ValueType::Text, "What to look at: devices without a cable, labels used twice, cables drawn as words for want of room, and with `stop_at_mistakes` off the mistakes"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = [
            "devices", "order", "longest_line_mm", "stop_at_mistakes", "arrows", "text_height_mm", "gap_mm", "font", "layer",
            "device_color", "group_color", "separator", "heading_row", "top_left",
        ];
        let outs = ["drawing", "width_mm", "height_mm", "bottom_left", "places", "crossings", "notes"];
        per_branch_with(inputs, &ports, &["cables", "kinds", "places"], &outs, |b, optional| {
            let separator = single_item(b[11], "separator")?.as_text()?;
            let headed = flag(b[12], "heading_row")?;
            let rows = |values: &[Value], keep_numeric_head: bool| -> Result<Vec<Vec<String>>, CoreError> {
                let mut rows = split_rows(&texts(values)?, separator)?;
                if headed && let Some(first) = rows.first() {
                    let numeric = keep_numeric_head
                        && first.len() >= 3
                        && first[1].trim().parse::<f64>().is_ok_and(f64::is_finite)
                        && first[2].trim().parse::<f64>().is_ok_and(f64::is_finite);
                    if !numeric {
                        rows.remove(0);
                    }
                }
                Ok(rows)
            };
            let color = |slice: &[Value], name: &str| -> Result<u8, CoreError> {
                let color = whole(single_item(slice, name)?, name)?;
                u8::try_from(color).ok().filter(|c| *c > 0).ok_or_else(|| bad(format!("{name} must be from 1 to 255, got {color}")))
            };
            let spec = DiagramSpec {
                devices: rows(b[0], false)?,
                cables: rows(optional[0], false)?,
                kinds: rows(optional[1], false)?,
                places: rows(optional[2], true)?,
                untangle: match single_item(b[1], "order")?.as_text()?.trim().to_ascii_lowercase().as_str() {
                    "listed" => false,
                    "untangled" => true,
                    other => return Err(bad(format!("unknown order '{other}'; use listed or untangled"))),
                },
                longest_line: number(b[2], "longest_line_mm")?,
                strict: flag(b[3], "stop_at_mistakes")?,
                arrows: flag(b[4], "arrows")?,
                text_height: number(b[5], "text_height_mm")?,
                gap: number(b[6], "gap_mm")?,
                letters: letters(b[7], "font")?,
                layer: single_item(b[8], "layer")?.as_text()?.trim().to_string(),
                device_color: color(b[9], "device_color")?,
                group_color: color(b[10], "group_color")?,
            };
            let found = signal_diagram(&spec)?;
            let at = single_item(b[13], "top_left")?.as_point()?;
            let short = |mm: f64| (mm * 1e6).round() / 1e6;
            let place = |(id, x, y): (String, f64, f64)| {
                Value::Text(if separator == "," {
                    let id = if id.contains([',', '"']) { format!("\"{}\"", id.replace('"', "\"\"")) } else { id };
                    format!("{id},{},{}", short(x), short(y))
                } else {
                    format!("{id} {separator} {} {separator} {}", short(x), short(y))
                })
            };
            Ok(vec![
                vec![Value::Drawing(found.drawing.at(at.truncate()))],
                vec![Value::Number(found.size.x)],
                vec![Value::Number(found.size.y)],
                vec![Value::Point(at - DVec3::new(0.0, found.size.y, 0.0))],
                found.places.into_iter().map(place).collect(),
                vec![Value::Int(found.crossings as i64)],
                found.notes.into_iter().map(Value::Text).collect(),
            ])
        })
    }
}

#[cfg(test)]
mod tests;
