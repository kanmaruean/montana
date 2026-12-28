//! `building_stairs` and `building_rooms`: stairs from floor to floor, and the rooms between
//! walls, for BIM programs. The model is `algo_core::building`.

use algo_core::{Building, CoreError, Polyline, Room, SlabKind, Stair, StairShape, Value, ValueType};
use serde_json::json;

use crate::building::{bad, material, names_for, sizes, texts, unit_of};
use crate::nodes::one_or_each;
use crate::registry::{NodeMeta, NodeOp, ParamAccess, PortSpec, optional_port, out_port, port};
use crate::walls_slabs::{Outputs, at_item, flags, material_ports, per_branch, unit_port};

const STAIR_PORTS: [&str; 19] = [
    "starts", "direction", "height", "shape", "width_mm", "max_riser_mm", "going_mm", "risers", "first_risers",
    "landing_mm", "gap_mm", "thickness_mm", "floor_thickness_mm", "material", "material_kind", "density_kg_m3",
    "load_bearing", "external", "model_unit_m",
];
const STAIR_OUTS: [&str; 7] = ["building", "mesh", "openings", "arrivals", "risers", "riser_mm", "mass_kg"];

pub(crate) struct BuildingStairsNode;
impl NodeOp for BuildingStairsNode {
    fn meta(&self) -> NodeMeta {
        let each = "; one for all stairs or one per start";
        let list = |name: &str, kind: ValueType, default: serde_json::Value, text: &str| -> PortSpec {
            port(name, kind, ParamAccess::List, Some(default), &format!("{text}{each}"))
        };
        let [material, material_kind, density, load_bearing, external] = material_ports("concrete", each);
        NodeMeta {
            op: "building_stairs".into(),
            category: "structure".into(),
            description: "Stairs from one floor to the next for BIM programs, with equal steps worked out from the height between the floors: output `building` and export with `--out house.ifc` (IFC4), where each is an `IfcStair` made of its flights and landing. A stair is one straight flight, or two with a landing between them: in line, at a quarter turn or at a half turn. Flights are solid, with a sloping underside. Wire `openings` into `building_slabs.openings` to cut the hole each stair needs in the floor above. The steps follow the sizes given here and no building code: check riser, going, width, landing and headroom against the rules that apply. Railings are not made. Each branch is one building part.".into(),
            inputs: vec![
                port("starts", ValueType::Point, ParamAccess::List, None, "Middle of each stair's first riser, at the finished level of the lower floor"),
                list("direction", ValueType::Vector, json!([1.0, 0.0, 0.0]), "The way the first flight climbs, seen from above"),
                port("height", ValueType::Number, ParamAccess::List, None, &format!("From the finished level of the lower floor to that of the upper one, in model units{each}")),
                list("shape", ValueType::Text, json!("straight"), "`straight`, `straight_landing` (two flights in line), `quarter_left`, `quarter_right`, `half_left` or `half_right`: the way it turns for someone walking up"),
                list("width_mm", ValueType::Number, json!(1000.0), "Width of the flights in mm"),
                list("max_riser_mm", ValueType::Number, json!(180.0), "Highest step wanted in mm: the stair gets the fewest equal steps that are no higher"),
                list("going_mm", ValueType::Number, json!(270.0), "Depth of a step from riser to riser in mm"),
                list("risers", ValueType::Int, json!(0), "Steps up from floor to floor, the ones onto the landing and the upper floor included; 0 works them out from `max_riser_mm`"),
                list("first_risers", ValueType::Int, json!(0), "How many of them come before the landing, the one onto it included; 0 = half"),
                list("landing_mm", ValueType::Number, json!(0.0), "Length of the landing in mm along the first flight; 0 = as long as the stair is wide. A quarter turn's landing is always square"),
                list("gap_mm", ValueType::Number, json!(100.0), "Room between the two flights of a half turn in mm"),
                list("thickness_mm", ValueType::Number, json!(150.0), "Thickness in mm of the landing, and of the flights under their steps, square to the slope"),
                list("floor_thickness_mm", ValueType::Number, json!(200.0), "Thickness in mm of the slab the stair leads up to: the last flight reaches under it"),
                optional_port("names", ValueType::Text, ParamAccess::List, "A name per stair, shown in the BIM program; unnamed ones are numbered (Stair 1, ...)"),
                material, material_kind, density, load_bearing, external,
                unit_port(),
            ],
            outputs: vec![
                out_port("building", ValueType::Building, "The stairs, for `.ifc` export or `building_join`; previews and renders show them"),
                out_port("mesh", ValueType::Mesh, "The stairs as a mesh in model units, for `.glb` and other mesh exports, drawings and other nodes"),
                out_port("openings", ValueType::Curve, "Outline of each stair seen from above, at the level of the floor it leads to: the hole it needs there, for `building_slabs.openings`"),
                out_port("arrivals", ValueType::Point, "Middle of each stair's last riser, on the upper floor"),
                out_port("risers", ValueType::Int, "Number of risers of each stair"),
                out_port("riser_mm", ValueType::Number, "Height of its steps in mm"),
                out_port("mass_kg", ValueType::Number, "Total mass of the stairs in kg"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &STAIR_PORTS, &["names"], &STAIR_OUTS, |s| {
            let building = stairs(s)?;
            building.check()?;
            let unit_m = building.unit_m;
            let (mut openings, mut arrivals, mut risers, mut rises) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
            for (stair, body) in building.stairs.iter().zip(building.stair_bodies()?) {
                let hole = body.plan.iter().map(|p| stair.place(p.extend(body.arrival.z), unit_m)).collect();
                openings.push(Value::Curve(Polyline::new(hole, true)?));
                arrivals.push(Value::Point(stair.place(body.arrival, unit_m)));
                risers.push(Value::Int(stair.risers as i64));
                rises.push(Value::Number(body.flights[0].step[0] * 1e3));
            }
            let (mesh, mass) = (building.to_mesh()?, building.mass_kg()?);
            Ok(vec![
                vec![Value::Building(building)],
                vec![Value::Mesh(mesh)],
                openings,
                arrivals,
                risers,
                rises,
                vec![Value::Number(mass)],
            ])
        })
    }
}

/// Whole numbers of 0 or more, one for all or one each.
fn counts(slice: &[Value], n: usize, port: &str) -> Result<Vec<usize>, CoreError> {
    let values = one_or_each(slice.iter().map(Value::as_int).collect::<Result<Vec<_>, _>>()?, n, port)?;
    values.into_iter().map(|v| usize::try_from(v).map_err(|_| bad(format!("{port} must be 0 or more, got {v}")))).collect()
}

fn stairs(s: &[&[Value]]) -> Result<Building, CoreError> {
    let unit_m = unit_of(s[18])?;
    let n = s[0].len();
    let directions = one_or_each(s[1].iter().map(Value::as_vector).collect::<Result<Vec<_>, _>>()?, n, "direction")?;
    let heights = sizes(s[2], n, "height")?;
    let shapes = one_or_each(texts(s[3])?, n, "shape")?;
    let size = |i: usize| sizes(s[i], n, STAIR_PORTS[i]);
    let (widths, most, goings) = (size(4)?, size(5)?, size(6)?);
    let (risers, first) = (counts(s[7], n, "risers")?, counts(s[8], n, "first_risers")?);
    let (landings, gaps, thicknesses, floors) = (size(9)?, size(10)?, size(11)?, size(12)?);
    let materials = one_or_each(texts(s[13])?, n, "material")?;
    let kinds = one_or_each(texts(s[14])?, n, "material_kind")?;
    let densities = size(15)?;
    let (load_bearing, external) = (flags(s[16], n, "load_bearing")?, flags(s[17], n, "external")?);
    let names = names_for(s[19], n, "names", "start")?;

    let mut out = Building { unit_m, ..Default::default() };
    for (i, name) in names.into_iter().enumerate() {
        let shape = StairShape::from_name(&shapes[i]).ok_or_else(|| {
            let words: Vec<&str> = StairShape::ALL.iter().map(|k| k.as_str()).collect();
            bad(format!("shape must be one of {}, got '{}'", words.join(", "), shapes[i]))
        })?;
        let risers = match risers[i] {
            0 if most[i] <= 0.0 => return Err(bad("max_riser_mm must be more than 0")),
            0 => Stair::risers_for(heights[i] * unit_m * 1e3, most[i]),
            given => given,
        };
        out.stairs.push(Stair {
            foot: s[0][i].as_point()?,
            direction: directions[i],
            height: heights[i],
            shape,
            risers,
            first_risers: if first[i] == 0 { risers.div_ceil(2) } else { first[i] },
            width_mm: widths[i],
            going_mm: goings[i],
            landing_mm: if landings[i] == 0.0 { widths[i] } else { landings[i] },
            gap_mm: gaps[i],
            thickness_mm: thicknesses[i],
            floor_thickness_mm: floors[i],
            material: material(&materials[i], &kinds[i], densities[i])?,
            load_bearing: load_bearing[i],
            external: external[i],
            name,
            key: format!("{i}"),
        });
    }
    Ok(out)
}

const ROOM_PORTS: [&str; 3] = ["height", "external", "model_unit_m"];
const ROOM_OPTIONAL: [&str; 5] = ["points", "outlines", "building", "names", "numbers"];
const ROOM_OUTS: [&str; 5] = ["building", "mesh", "outlines", "areas_m2", "volumes_m3"];

pub(crate) struct BuildingRoomsNode;
impl NodeOp for BuildingRoomsNode {
    fn meta(&self) -> NodeMeta {
        let each = "; one for all rooms or one per room";
        NodeMeta {
            op: "building_rooms".into(),
            category: "structure".into(),
            description: "The rooms of a building for BIM programs, with name, number, floor area and volume: output `building` next to the house's and export with `--out house.ifc` (IFC4), where each is an `IfcSpace` on its storey. Give a point on the floor of each room and wire the walls into `building`: the room is what the faces of the walls around the point leave open. Or draw the rooms as closed `outlines`. With `height` 0 a room goes up to the slabs above it in `building`, a pitched roof included; a given height stops under them too. Doors and other openings don't join rooms, and columns are not taken off. Each branch is one building part.".into(),
            inputs: vec![
                optional_port("points", ValueType::Point, ParamAccess::List, "A point in each room, on its floor. The walls in `building` that stand 1 m above it must close the room in"),
                optional_port("outlines", ValueType::Curve, ParamAccess::List, "Closed level outlines on the floor, one per room, in place of `points`"),
                optional_port("building", ValueType::Building, ParamAccess::List, "The walls around the rooms and the slabs above them: `building_join.building`, or the outputs of `building_walls` and `building_slabs` put together with `merge_lists`"),
                port("height", ValueType::Number, ParamAccess::List, Some(json!(0.0)), &format!("Height of the room in model units; 0 goes up to the slabs above{each}")),
                optional_port("names", ValueType::Text, ParamAccess::List, "A name per room, e.g. \"Kitchen\""),
                optional_port("numbers", ValueType::Text, ParamAccess::List, "A number per room as text, e.g. \"0.03\"; rooms without one are numbered 1, 2, ..."),
                port("external", ValueType::Bool, ParamAccess::List, Some(json!(false)), &format!("Whether it is outdoors, such as a terrace{each}")),
                unit_port(),
            ],
            outputs: vec![
                out_port("building", ValueType::Building, "The rooms alone, for `.ifc` export or `building_join`. A building with walls or other parts is drawn without its rooms, which would hide them"),
                out_port("mesh", ValueType::Mesh, "The rooms as solids in model units, to look at them"),
                out_port("outlines", ValueType::Curve, "The outline of each room's floor"),
                out_port("areas_m2", ValueType::Number, "Floor area of each room in m², between the walls' faces and as far as it has any height"),
                out_port("volumes_m3", ValueType::Number, "Volume of each room in m³"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &ROOM_PORTS, &ROOM_OPTIONAL, &ROOM_OUTS, |s| {
            let building = rooms(s)?;
            building.check()?;
            let bodies = building.room_bodies()?;
            let list = |v: Vec<f64>| v.into_iter().map(Value::Number).collect();
            let areas = list(bodies.iter().map(|b| b.area()).collect());
            let volumes = list(bodies.iter().map(|b| b.volume()).collect());
            let outlines = building.rooms.iter().map(|r| Polyline::new(r.outline.clone(), true).map(Value::Curve));
            let outlines = outlines.collect::<Result<Vec<_>, _>>()?;
            let mesh = building.to_mesh()?;
            Ok(vec![vec![Value::Building(building)], vec![Value::Mesh(mesh)], outlines, areas, volumes])
        })
    }
}

fn rooms(s: &[&[Value]]) -> Result<Building, CoreError> {
    let unit_m = unit_of(s[2])?;
    let (points, outlines) = (s[3], s[4]);
    let parts = s[5].iter().map(|v| v.as_building().cloned()).collect::<Result<Vec<_>, _>>()?;
    // Only what the rooms need: names of projects and buildings may differ here.
    let mut around = Building { unit_m, ..Default::default() };
    for part in parts {
        let part = part.in_unit(unit_m);
        around.walls.extend(part.walls);
        around.slabs.extend(part.slabs);
    }
    let floors = match (points, outlines) {
        ([], []) => return Err(bad("wire in `points` (one in each room, with the walls in `building`) or `outlines`")),
        ([_, ..], [_, ..]) => return Err(bad("give either `points` or `outlines`, not both")),
        (points, []) => {
            if around.walls.is_empty() {
                return Err(bad("the rooms around `points` are found from walls; wire them into `building`, or give `outlines`"));
            }
            let points = points.iter().map(Value::as_point).collect::<Result<Vec<_>, _>>()?;
            around.rooms_around(&points).map_err(|(i, e)| at_item("points", i, e))?
        }
        (_, outlines) => {
            let ring = |(i, v): (usize, &Value)| {
                let curve = v.as_curve()?;
                if curve.is_closed() {
                    Ok(vec![curve.points().to_vec()])
                } else {
                    Err(bad(format!("outlines {i} is an open curve; close it")))
                }
            };
            outlines.iter().enumerate().map(ring).collect::<Result<Vec<_>, _>>()?
        }
    };
    let n = floors.len();
    let (heights, external) = (sizes(s[0], n, "height")?, flags(s[1], n, "external")?);
    let (names, numbers) = (names_for(s[6], n, "names", "room")?, names_for(s[7], n, "numbers", "room")?);
    let slabs = around.slabs.iter().filter(|s| s.kind != SlabKind::Landing);
    let covers = slabs.map(|s| s.cover(unit_m)).collect::<Result<Vec<_>, _>>()?;
    let mut out = Building { unit_m, ..Default::default() };
    for (i, (mut rings, (name, number))) in floors.into_iter().zip(names.into_iter().zip(numbers)).enumerate() {
        out.rooms.push(Room {
            outline: rings.remove(0),
            holes: rings,
            height: (heights[i] > 0.0).then_some(heights[i]),
            under: covers.clone(),
            name,
            number,
            external: external[i],
            key: format!("{i}"),
        });
    }
    Ok(out)
}

#[cfg(test)]
mod tests;
