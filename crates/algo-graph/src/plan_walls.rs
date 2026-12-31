//! `plan_walls`: the walls, doors and windows of a floor plan, ready for `building_walls`. The work is done
//! by `algo_core::plan_walls`.

use std::collections::BTreeMap;

use algo_core::plan_walls::{DrawnAs, PlainGaps, PlanSpec, plan_walls};
use algo_core::{CoreError, DataTree, Polyline, Value, ValueType};
use glam::DVec2;
use serde_json::json;

use crate::drawing::{bad, number, texts};
use crate::finish::{per_branch_with, points};
use crate::nodes::single_item;
use crate::registry::{NodeMeta, NodeOp, ParamAccess, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

const PORTS: [&str; 11] = [
    "drawn_as",
    "min_thickness_mm",
    "max_thickness_mm",
    "line_thickness_mm",
    "tolerance_mm",
    "plain_gaps",
    "max_opening_mm",
    "door_height_mm",
    "window_sill_mm",
    "window_height_mm",
    "level_mm",
];
const OPTIONAL: [&str; 7] = [
    "drawing",
    "lines",
    "wall_layers",
    "skip_layers",
    "rooms",
    "fixes",
    "area",
];
const OUTS: [&str; 14] = [
    "lines",
    "thickness_mm",
    "names",
    "opening_points",
    "opening_width_mm",
    "opening_height_mm",
    "opening_kind",
    "door_opens_to",
    "opening_names",
    "marks",
    "left_over",
    "unsure",
    "unsure_points",
    "report",
];

pub(crate) struct PlanWallsNode;
impl NodeOp for PlanWallsNode {
    fn meta(&self) -> NodeMeta {
        let size = |name: &str, default: f64, description: &str| {
            port(
                name,
                ValueType::Number,
                ParamAccess::Item,
                Some(json!(default)),
                description,
            )
        };
        let list = |name: &str, value_type: ValueType, description: &str| {
            optional_port(name, value_type, ParamAccess::List, description)
        };
        NodeMeta {
            op: "plan_walls".into(),
            category: "structure".into(),
            description: "Find the walls, doors, windows and passages on a floor plan, from `import_dxf` or from a cut through a scan, and give them as `building_walls` takes them: wire each output into the input of the same name there, with `model_unit_m` 0.001 and a `height`. A wall is two parallel lines (or arcs) with nothing between them, at most `max_thickness_mm` apart, however they are drawn: loose lines, closed outlines, fills, thick lines, blocks. Lines that break off at doors are joined over them. A door is known by its swing, which also gives its hinges and the side it opens to, or by the name of its block or layer; a window by the lines along the wall in its gap. What a plan can't tell is never made up: lines that became no wall come out in `left_over`, and each place that needs a look in `unsure`. Lay `marks` over the plan (`drawing_sheet` with `arrange` `overlay`) to see what was found and its numbers, then correct it in `fixes`. A plan has no heights: `door_height_mm`, `window_sill_mm` and `window_height_mm` give those. All lengths are in mm.".into(),
            inputs: vec![
                optional_port("drawing", ValueType::Drawing, ParamAccess::Item, "The plan: `import_dxf.drawing`. Where a file has several plans side by side, take one with `area`"),
                optional_port("area", ValueType::Curve, ParamAccess::Item, "A closed outline around the plan, when the drawing has more in it than that: other storeys, elevations, a title block. Only lines with their middle inside count"),
                list("lines", ValueType::Curve, "Lines that are all of walls, seen from above: `scan_section.lines` of a level cut through a scan. Instead of `drawing`, or beside it"),
                list("wall_layers", ValueType::Text, "The layers walls are drawn on, `*` for any letters (`A-WALL*`); capitals don't matter. Left out, layers whose names say wall in one of several languages are taken, or all layers when none do; `report` says which"),
                list("skip_layers", ValueType::Text, "Layers to leave out altogether, such as furniture or a ceiling plan"),
                port("drawn_as", ValueType::Text, ParamAccess::Item, Some(json!("faces")), "`faces`: two lines per wall; `middles`: one line along the middle of each wall, `line_thickness_mm` thick"),
                size("min_thickness_mm", 50.0, "Lines closer together than this are no wall"),
                size("max_thickness_mm", 500.0, "Lines farther apart than this are no wall. More finds thicker walls and may take a narrow shaft or cupboard for one; `unsure` names what would be a wall if this were more"),
                size("line_thickness_mm", 0.0, "How thick walls are that only one line shows: with `drawn_as` `middles`, or in a scan, where walls are seen from one side. 0 leaves lines without a second face out, in `left_over`"),
                list("rooms", ValueType::Point, "A place in each room, for walls only one side of which is there: they stand on the far side of the line from these. Without them, a wall stands away from the side with more lines"),
                size("tolerance_mm", 5.0, "How far the lines may be out of place: ends that don't quite meet, faces not quite parallel. About 20 for a scan"),
                port("plain_gaps", ValueType::Text, ParamAccess::Item, Some(json!("opening")), "What a gap in a wall is when nothing is drawn in it: `opening` (a passage, with wall above it), `open` (the wall stops and starts again) or `wall` (no gap at all)"),
                size("max_opening_mm", 2500.0, "Wider plain gaps are open space between two walls"),
                size("door_height_mm", 2100.0, "Height of doors and passages"),
                size("window_sill_mm", 900.0, "Height of the bottom of windows over the floor"),
                size("window_height_mm", 1200.0, "Height of windows"),
                size("level_mm", 0.0, "The height the walls stand at: z of the floor"),
                list("fixes", ValueType::Text, "Corrections by hand, one text each or one per line, by the names `marks` shows or by a place `x, y` on the plan: `Wall 3: remove`, `Wall 3: thickness 150`, `Door 2: other side`, `Door 2: other hinge`, `Window 1: width 900`, `Opening 4: door_left` (or any `opening_kind`), `Opening 4: remove` (closes it), `3400, 1200: add window 900`, `3400, 1200: keep` (what was left out as furniture is a wall). The names of the others stay as they are"),
            ],
            outputs: vec![
                out_port("lines", ValueType::Curve, "The middle of each wall, for `building_walls.lines`. Round walls are lines of short straight pieces"),
                out_port("thickness_mm", ValueType::Number, "The thickness of each wall"),
                out_port("names", ValueType::Text, "Wall 1, Wall 2, ... from the top left of the plan; a wall that others cross is in parts, Wall 1.1, Wall 1.2"),
                out_port("opening_points", ValueType::Point, "The middle of the foot of each door, window and passage"),
                out_port("opening_width_mm", ValueType::Number, "Their clear widths in the wall"),
                out_port("opening_height_mm", ValueType::Number, "Their heights, from `door_height_mm` and `window_height_mm`"),
                out_port("opening_kind", ValueType::Text, "`door_left`, `door_right`, `door_double`, `window`, `window_2_panes`, `window_3_panes` or `opening`"),
                out_port("door_opens_to", ValueType::Text, "The side of the wall's line each opens to"),
                out_port("opening_names", ValueType::Text, "Door 1, Window 1, Opening 1, ..."),
                out_port("marks", ValueType::Drawing, "What was found, to lay over the plan: walls, openings, their names, lines left over and the numbers of `unsure` in circles, each on a layer of its own that starts with FOUND"),
                out_port("left_over", ValueType::Curve, "Lines on wall layers that became no wall"),
                out_port("unsure", ValueType::Text, "What to look at, and why, with its number on `marks`"),
                out_port("unsure_points", ValueType::Point, "Where that is"),
                out_port("report", ValueType::Text, "The layers used, how many walls and openings there are, how thick, and how much of the wall lines they account for"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch_with(inputs, &PORTS, &OPTIONAL, &OUTS, |b, more| {
            let word = |i: usize| -> Result<&str, CoreError> {
                Ok(single_item(b[i], PORTS[i])?.as_text()?.trim())
            };
            let size = |i: usize| number(b[i], PORTS[i]);
            let drawing = match more[0] {
                [] => None,
                d => Some(single_item(d, "drawing")?.as_drawing()?),
            };
            let curves: Vec<Polyline> = more[1]
                .iter()
                .map(|v| v.as_curve().cloned())
                .collect::<Result<_, _>>()?;
            if drawing.is_none() && curves.is_empty() {
                return Err(bad(
                    "give a plan: `import_dxf.drawing` in `drawing`, or `scan_section.lines` in `lines`",
                ));
            }
            let area = match more[6] {
                [] => Vec::new(),
                a => {
                    let outline = single_item(a, "area")?.as_curve()?;
                    if !outline.is_closed() || outline.points().len() < 3 {
                        return Err(bad("`area` must be a closed curve around the plan"));
                    }
                    outline.points().iter().map(|p| p.truncate()).collect()
                }
            };
            let spec = PlanSpec {
                area,
                wall_layers: texts(more[2])?,
                skip_layers: texts(more[3])?,
                drawn_as: match word(0)? {
                    "faces" => DrawnAs::Faces,
                    "middles" => DrawnAs::Middles,
                    other => {
                        return Err(bad(format!(
                            "unknown drawn_as '{other}'; use faces or middles"
                        )));
                    }
                },
                min_thickness: size(1)?,
                max_thickness: size(2)?,
                line_thickness: size(3)?,
                rooms: points(more[4])?
                    .into_iter()
                    .map(|p| DVec2::new(p.x, p.y))
                    .collect(),
                tolerance: size(4)?,
                plain_gaps: match word(5)? {
                    "opening" => PlainGaps::Opening,
                    "open" => PlainGaps::Open,
                    "wall" => PlainGaps::Wall,
                    other => {
                        return Err(bad(format!(
                            "unknown plain_gaps '{other}'; use opening, open or wall"
                        )));
                    }
                },
                max_opening: size(6)?,
                fixes: texts(more[5])?,
            };
            let (door, sill, window, level) = (size(7)?, size(8)?, size(9)?, size(10)?);
            for (name, v) in [("door_height_mm", door), ("window_height_mm", window)] {
                if !(v.is_finite() && v >= 1.0) {
                    return Err(bad(format!("{name} must be more than 0, got {v}")));
                }
            }
            if !(sill.is_finite() && sill >= 0.0 && level.is_finite()) {
                return Err(bad(format!(
                    "window_sill_mm must be 0 or more and level_mm a number, got {sill} and {level}"
                )));
            }
            let found = plan_walls(drawing, &curves, &spec)?;

            let is_window = |kind: &str| kind.starts_with("window");
            let texts = |list: Vec<String>| list.into_iter().map(Value::Text).collect::<Vec<_>>();
            let numbers = |list: Vec<f64>| list.into_iter().map(Value::Number).collect::<Vec<_>>();
            let curve = |line: &[DVec2]| {
                Ok(Value::Curve(Polyline::new(
                    line.iter().map(|p| p.extend(level)).collect(),
                    false,
                )?))
            };
            let lines = found
                .walls
                .iter()
                .map(|w| curve(&w.line))
                .collect::<Result<Vec<_>, CoreError>>()?;
            let left = found
                .left
                .iter()
                .map(|l| curve(l))
                .collect::<Result<Vec<_>, CoreError>>()?;
            let holes = &found.openings;
            Ok(vec![
                lines,
                numbers(found.walls.iter().map(|w| w.thickness).collect()),
                texts(found.walls.iter().map(|w| w.name.clone()).collect()),
                holes
                    .iter()
                    .map(|h| {
                        Value::Point(
                            h.at.extend(level + if is_window(h.kind) { sill } else { 0.0 }),
                        )
                    })
                    .collect(),
                numbers(holes.iter().map(|h| h.width).collect()),
                numbers(
                    holes
                        .iter()
                        .map(|h| if is_window(h.kind) { window } else { door })
                        .collect(),
                ),
                texts(holes.iter().map(|h| h.kind.to_string()).collect()),
                texts(
                    holes
                        .iter()
                        .map(|h| if h.opens_left { "left" } else { "right" }.to_string())
                        .collect(),
                ),
                texts(holes.iter().map(|h| h.name.clone()).collect()),
                vec![Value::Drawing(found.marks)],
                left,
                found
                    .doubts
                    .iter()
                    .enumerate()
                    .map(|(i, d)| Value::Text(format!("{}. {}", i + 1, d.text)))
                    .collect(),
                found
                    .doubts
                    .iter()
                    .map(|d| Value::Point(d.at.extend(level)))
                    .collect(),
                texts(found.report),
            ])
        })
    }
}

#[cfg(test)]
mod tests;
