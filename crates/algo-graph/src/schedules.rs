//! `building_schedules`: the doors, windows, rooms, walls, slabs and equipment of a building as
//! tables. The work is done by `algo_core::building`.

use algo_core::building::{Schedule, Schedules};
use algo_core::{Building, CoreError, DataTree, Value, ValueType};

use crate::building::{bad, texts};
use crate::nodes::require_input;
use crate::registry::{NodeMeta, NodeOp, ParamAccess, optional_port, out_port, port};
use crate::walls_slabs::Outputs;

/// Column names given in an error before the rest are left out.
const NAMED: usize = 60;

pub(crate) struct BuildingSchedulesNode;
impl NodeOp for BuildingSchedulesNode {
    fn meta(&self) -> NodeMeta {
        let table = |name: &str, what: &str| out_port(name, ValueType::Text, &format!("{what}. CSV"));
        NodeMeta {
            op: "building_schedules".into(),
            category: "structure".into(),
            description: "Schedules of a building: its doors, windows, rooms, walls, slabs and equipment as tables that follow the model. Each is there twice: one line per part (`doors`), and alike ones counted together (`door_types`). Output the ones you need and export with `--out schedules.csv` for a spreadsheet; several follow each other in the file. For a drawing sheet, wire one into `drawing_table.rows` with `separator` `,` and `heading_row` true. Wire in the building that you export as `.ifc`: names, types, areas, volumes and weights are then the same as in that file. Types go by what a part is (`Window 900 x 1300 mm - Wood`), so they stay the same when something is added; parts without a name of their own are numbered in order, as in the file, and can move on. Lengths are in mm, areas in m², volumes in m³, weights in kg. `columns` picks the columns, puts them in order and gives them other headings. Beams, columns and braces are in `parts_list`. Read `notes`: it says what is not listed and what to look at.".into(),
            inputs: vec![
                port("building", ValueType::Building, ParamAccess::Tree, None, "The building, from `building_join` or any node that makes a part of one; several are taken together"),
                optional_port("columns", ValueType::Text, ParamAccess::Tree, "Columns to keep, in this order, by their names in the tables; a heading of your own can follow after a colon: `width_mm: Width (mm)`. They count for every table that has them, or for one with its name in front: `rooms.area_m2`. The first column of a table always stays in front, and a table with none of them stays whole. Left out: all columns"),
            ],
            outputs: vec![
                table("doors", "One line per door: door, storey, type, width_mm, height_mm, hinges (`left`, `right`, or `double` for two leaves), frame, area_m2 (of the opening), wall, wall_thickness_mm, external, from_room and to_room (the one it opens into)"),
                table("windows", "One line per window: window, storey, type, width_mm, height_mm, panes, frame, sill_mm (above the wall's foot), area_m2 (of the opening), wall, wall_thickness_mm, external, room"),
                table("rooms", "One line per room: room (its number), name, storey, area_m2, perimeter_mm, height_mm (empty under a slope), volume_m3, external"),
                table("walls", "One line per wall: wall, storey, type, length_mm (along its middle), thickness_mm, height_mm (empty under a slope), gross_area_m2 and net_area_m2 (one side, before and after the openings), volume_m3 and weight_kg (openings taken off), material, openings, load_bearing, external"),
                table("slabs", "One line per slab: slab, storey, type, kind, thickness_mm, slope_deg, perimeter_mm, gross_area_m2, net_area_m2, volume_m3 and weight_kg (openings taken off), material, openings, load_bearing, external"),
                table("equipment", "One line per piece: equipment, storey, room (the one its middle is in), type, kind, product, material, size_mm (along its own axes), above_storey_mm (its underside), and a column for each of its properties"),
                table("door_types", "Doors that are alike, counted: door_type, width_mm, height_mm, hinges, frame, quantity, total_area_m2, by_storey, doors (their names)"),
                table("window_types", "Windows that are alike, counted: window_type, width_mm, height_mm, panes, frame, quantity, total_area_m2, by_storey, windows"),
                table("wall_types", "Walls of one thickness and material: wall_type, thickness_mm, material, quantity, then length_mm, gross_area_m2, net_area_m2, volume_m3 and weight_kg of all of them, by_storey, walls"),
                table("slab_types", "Slabs of one kind, thickness and material: slab_type, kind, thickness_mm, material, quantity, then gross_area_m2, net_area_m2, volume_m3 and weight_kg of all of them, by_storey, slabs"),
                table("equipment_types", "Pieces of one product, or of one kind and shape where they have none: equipment_type, kind, product, material, size_mm, a column for each property, quantity, by_storey, equipment. `varies` stands where they differ"),
                table("storeys", "What each storey holds, and a last line `Total`: storey, level_mm, rooms, room_area_m2, room_volume_m3, doors, windows, window_area_m2, wall_net_area_m2, slab_net_area_m2, equipment"),
                out_port("notes", ValueType::Text, "What is not listed, names that come more than once, and what else to look at, a line each"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let parts: Vec<Building> =
            require_input(inputs, "building")?.iter_items().map(|v| v.as_building().cloned()).collect::<Result<_, _>>()?;
        let unit_m = parts.first().ok_or_else(|| bad("nothing is wired to `building`, or its list is empty"))?.unit_m;
        let schedules = match <[Building; 1]>::try_from(parts) {
            Ok([one]) => one.schedules()?,
            Err(several) => Building::merge(several, unit_m)?.schedules()?,
        };
        let columns: Vec<Value> = inputs.get("columns").map(|t| t.iter_items().cloned().collect()).unwrap_or_default();
        let columns = wanted(&texts(&columns)?, &schedules)?;
        let table = |(name, list): (&str, &Schedule)| {
            let own = columns.iter().filter(|c| c.table.as_deref().is_none_or(|t| t == name));
            let own: Vec<(&str, &str)> = own.map(|c| (c.name.as_str(), c.heading.as_str())).collect();
            (name.to_string(), DataTree::singleton(Value::Text(list.pick(&own).to_csv())))
        };
        let mut out: Outputs = schedules.all().into_iter().map(table).collect();
        out.insert("notes".into(), DataTree::from_list(schedules.notes.into_iter().map(Value::Text).collect()));
        Ok(out)
    }
}

/// A column to keep.
struct Wanted {
    /// The only table it counts for.
    table: Option<String>,
    name: String,
    heading: String,
}

/// `name`, `table.name` or either with `: heading` behind it, for each column to keep.
fn wanted(columns: &[String], schedules: &Schedules) -> Result<Vec<Wanted>, CoreError> {
    let tables = schedules.all();
    let mut known: Vec<&str> = Vec::new();
    for name in tables.iter().flat_map(|(_, list)| &list.columns) {
        if !known.contains(&name.as_str()) {
            known.push(name);
        }
    }
    // A property's name can have a point or a colon in it, so whole names are looked for first.
    let find = |text: &str| {
        if known.contains(&text) {
            return Some((None, text.to_string()));
        }
        let (table, name) = text.split_once('.').map(|(t, n)| (t.trim(), n.trim()))?;
        let list = tables.iter().find(|(t, _)| *t == table)?.1;
        list.columns.iter().any(|c| c == name).then(|| (Some(table.to_string()), name.to_string()))
    };
    let read = |text: &String| {
        let split = text.split_once(':').map(|(name, heading)| (name.trim(), heading.trim()));
        let (found, heading) = match (find(text), split) {
            (Some(found), _) => (Some(found), ""),
            (None, Some((name, heading))) => (find(name), heading),
            (None, None) => (None, ""),
        };
        let Some((table, name)) = found else {
            let more = if known.len() > NAMED { ", ..." } else { "" };
            let name = split.map_or(text.as_str(), |s| s.0);
            return Err(bad(format!("no table has a column '{name}'; there are {}{more}", known[..known.len().min(NAMED)].join(", "))));
        };
        let heading = if heading.is_empty() { name.clone() } else { heading.to_string() };
        Ok(Wanted { table, name, heading })
    };
    columns.iter().filter(|c| !c.is_empty()).map(read).collect()
}

#[cfg(test)]
mod tests;
