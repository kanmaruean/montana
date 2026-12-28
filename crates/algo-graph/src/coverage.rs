//! Coverage nodes: spacing devices over a room from their mounting height and angle, and what
//! devices cover of it. The work is done by `algo_core::coverage`.

use std::collections::BTreeMap;

use algo_core::coverage::{BeamShape, Device, Overlap, Pattern, Room, coverage, layout, spot_radius};
use algo_core::{CoreError, DataTree, Polyline, Value, ValueType};
use glam::DVec3;
use serde_json::json;

use crate::drawing::{bad, number, texts};
use crate::finish::{per_branch_with, points};
use crate::nodes::{numbers, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, PortSpec, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

const OBSTACLES: &str = "What nothing passes, from the floor to above the devices, seen from above: closed curves are solid (columns, shafts) and take floor away, open ones are screens and partitions without thickness";
const TARGET: &str = "Height above the floor of the level to cover: 0 for the floor itself, a table top (0.75 m or so) for lights, ears (1.2 m seated, 1.5 m or more standing) for loudspeakers. The floor is where `area` lies, or z = 0 without one";

fn room(area: &[Value], obstacles: &[Value]) -> Result<Room, CoreError> {
    let area = match area {
        [] => None,
        a => Some(single_item(a, "area")?.as_curve()?),
    };
    let obstacles: Vec<&Polyline> = obstacles.iter().map(Value::as_curve).collect::<Result<_, _>>()?;
    Room::new(area, &obstacles)
}

/// A distance port on which 0 means there is none.
fn limit(d: f64, name: &str) -> Result<Option<f64>, CoreError> {
    if !(d.is_finite() && d >= 0.0) {
        return Err(bad(format!("{name} must be 0 (for none) or more, got {d}")));
    }
    Ok(Some(d).filter(|d| *d > 0.0))
}

pub(crate) struct DeviceLayoutNode;
impl NodeOp for DeviceLayoutNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "device_layout".into(),
            category: "coverage".into(),
            description: "Space devices that look straight down (ceiling loudspeakers, downlights, sensors, sprinklers) over a room of any shape, so that what each covers fits together: a circle of radius (`mounting_height` - `target_height`) x tan(`angle_deg` / 2). A regular grid with the fewest devices is fitted from wall to wall; where walls or `obstacles` cut it, floor that no device sees gets one of its own. Wire `points` and `angle_deg` into `device_coverage` to draw and check the result, and `points` into `insert_blocks` to put blocks there. Geometry only: it works out no sound levels or light levels. All lengths are in the model's unit.".into(),
            inputs: vec![
                port("area", ValueType::Curve, ParamAccess::Item, None, "Outline of the floor to cover: a closed level curve of any shape, at the height of the floor. Several rooms go in a branch each (`graft`)"),
                port("mounting_height", ValueType::Number, ParamAccess::Item, None, "Height of the devices above the floor"),
                port("target_height", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), TARGET),
                port("angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(90.0)), "The full angle a device covers, from edge to edge (under 180), as data sheets give it: the coverage angle of a loudspeaker (to -6 dB), the beam angle of a light (to half the intensity). Twice the angle from the axis to the edge"),
                optional_port("radius", ValueType::Number, ParamAccess::Item, "The radius one device covers at the target height, for makers and standards that give it instead of an angle; `angle_deg` and `max_distance` then don't count"),
                port("max_distance", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "How far a device reaches, measured from the device itself; 0 for no limit"),
                port("pattern", ValueType::Text, ParamAccess::Item, Some(json!("square")), "`square` (rows and columns in line) or `staggered` (every other row shifted by half a step, also called triangular or hexagonal), which takes fewer devices in large rooms"),
                port("overlap", ValueType::Text, ParamAccess::Item, Some(json!("minimum")), "`none`: neighbouring circles touch at most, which leaves gaps between them; `minimum`: as far apart as leaves no gap; `full`: each circle reaches the middle of the next, about twice as many devices as `minimum` for even cover"),
                port("spacing", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "The largest distance between neighbours, along rows and between them, instead of the one `overlap` gives, as for a rule of a standard; staggered rows stand 0.87 of it apart. 0 goes by `overlap`"),
                port("ignore_gaps_percent", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Floor that walls or `obstacles` hide gets a device of its own only when it is larger than this share of the area one device covers; `notes` counts what is left open. 0 covers every last corner; 5 or so leaves the shadow behind a column open instead of adding a device for it"),
                optional_port("row_angle_deg", ValueType::Number, ParamAccess::Item, "Which way the rows run, counterclockwise from x; along the longest side of `area` when left out"),
                optional_port("obstacles", ValueType::Curve, ParamAccess::List, OBSTACLES),
            ],
            outputs: vec![
                out_port("points", ValueType::Point, "Where the devices go, at the mounting height, row by row from the top left of the plan"),
                out_port("count", ValueType::Int, "How many there are"),
                out_port("radius", ValueType::Number, "The radius each covers at the target height"),
                out_port("angle_deg", ValueType::Number, "The full angle that gives that radius, for `device_coverage`"),
                out_port("column_spacing", ValueType::Number, "Distance between neighbours along a row of the grid"),
                out_port("row_spacing", ValueType::Number, "Distance between rows"),
                out_port("notes", ValueType::Text, "What to know: devices put off the grid, places left open"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = ["area", "mounting_height", "target_height", "angle_deg", "max_distance", "pattern", "overlap", "spacing", "ignore_gaps_percent"];
        let outs = ["points", "count", "radius", "angle_deg", "column_spacing", "row_spacing", "notes"];
        per_branch_with(inputs, &ports, &["radius", "row_angle_deg", "obstacles"], &outs, |b, optional| {
            let room = room(b[0], optional[2])?;
            let (height, target) = (number(b[1], "mounting_height")?, number(b[2], "target_height")?);
            let drop = height - target;
            if !(drop.is_finite() && drop > 0.0) {
                return Err(bad(format!("mounting_height {height} must be more than target_height {target}")));
            }
            let radius = match optional[0] {
                [] => spot_radius(drop, number(b[3], "angle_deg")?, limit(number(b[4], "max_distance")?, "max_distance")?)?,
                r => number(r, "radius")?,
            };
            let pattern = match single_item(b[5], "pattern")?.as_text()?.trim() {
                "square" => Pattern::Square,
                "staggered" | "triangular" | "hexagonal" => Pattern::Staggered,
                other => return Err(bad(format!("unknown pattern '{other}'; use square or staggered"))),
            };
            let spacing = number(b[7], "spacing")?;
            let overlap = match (limit(spacing, "spacing")?, single_item(b[6], "overlap")?.as_text()?.trim()) {
                (Some(s), _) => Overlap::Spacing(s),
                (_, "none") => Overlap::Touching,
                (_, "minimum") => Overlap::NoGaps,
                (_, "full") => Overlap::ToCenter,
                (_, other) => return Err(bad(format!("unknown overlap '{other}'; use none, minimum or full, or give a `spacing`"))),
            };
            let angle = match optional[1] {
                [] => None,
                a => Some(number(a, "row_angle_deg")?.to_radians()),
            };
            let found = layout(&room, radius, pattern, overlap, angle, number(b[8], "ignore_gaps_percent")? / 100.0)?;
            let z = room.level() + height;
            let mut notes = Vec::new();
            if found.moved > 0 {
                notes.push(format!("{} of {} devices stand off the grid, where walls or obstacles cut it", found.moved, found.points.len()));
            }
            if found.ignored > 0 {
                notes.push(format!("{} small gaps are left open, as `ignore_gaps_percent` allows", found.ignored));
            }
            if found.left > 0 {
                notes.push(format!("{} places are left open: look at `gaps` of `device_coverage`, and put devices there by hand", found.left));
            }
            Ok(vec![
                found.points.iter().map(|p| Value::Point(p.extend(z))).collect(),
                vec![Value::Int(found.points.len() as i64)],
                vec![Value::Number(radius)],
                vec![Value::Number(2.0 * (radius / drop).atan().to_degrees())],
                vec![Value::Number(found.steps.0)],
                vec![Value::Number(found.steps.1)],
                notes.into_iter().map(Value::Text).collect(),
            ])
        })
    }
}

pub(crate) struct DeviceCoverageNode;
impl NodeOp for DeviceCoverageNode {
    fn meta(&self) -> NodeMeta {
        let each = |name: &str, value_type: ValueType, default: serde_json::Value, description: &str| -> PortSpec {
            port(name, value_type, ParamAccess::List, Some(default), &format!("{description}. One per device; the last repeats"))
        };
        let maybe = |name: &str, value_type: ValueType, description: &str| -> PortSpec {
            optional_port(name, value_type, ParamAccess::List, &format!("{description}. One per device; the last repeats"))
        };
        NodeMeta {
            op: "device_coverage".into(),
            category: "coverage".into(),
            description: "What devices cover of a level plane, and the gaps between them: loudspeakers, lights, sensors and cameras, looking straight down or aimed, and the band of good viewing distances in front of a screen. Each beam is cut by the plane at `target_height`, by its nearest and farthest distance and by walls: the sides of `area` and `obstacles` stop it, so nothing is covered round a corner. Draw `outlines` and `gaps` with `drawing_curves` over the plan. Geometry only: it works out no sound levels, light levels or picture detail. All lengths are in the model's unit.".into(),
            inputs: vec![
                port("points", ValueType::Point, ParamAccess::List, None, "Where the devices are, z included. One on a wall's face looks into the room"),
                each("angle_deg", ValueType::Number, json!(90.0), "The full angle from edge to edge, up to 180, or 360 for all round; for an aimed device the level angle across, such as a camera's horizontal field of view"),
                maybe("vertical_angle_deg", ValueType::Number, "The full angle square to that, such as a camera's vertical field of view; the same as `angle_deg` when left out"),
                each("shape", ValueType::Text, json!("round"), "`round` for a cone (oval when its two angles differ) or `rectangular` for a pyramid, as a camera's picture"),
                maybe("directions", ValueType::Vector, "Where they look: `[1, 0, 0]` level along x, `[1, 0, -1]` 45 degrees down. Straight down when both this and `aim_at` are left out"),
                maybe("aim_at", ValueType::Point, "Points they are aimed at, instead of `directions`"),
                each("roll_deg", ValueType::Number, json!(0.0), "Turned about their own axis. Without it the width of a picture is level, and that of a device looking straight down runs along x"),
                each("min_distance", ValueType::Number, json!(0.0), "Nothing nearer to the device than this counts, measured from the device itself"),
                each("max_distance", ValueType::Number, json!(0.0), "Nothing farther from the device than this counts; 0 for no limit"),
                port("target_height", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), TARGET),
                optional_port("area", ValueType::Curve, ParamAccess::Item, "Outline of the floor to cover, a closed level curve at the height of the floor. Its sides are walls, and gaps and `covered_percent` are worked out inside it"),
                optional_port("obstacles", ValueType::Curve, ParamAccess::List, OBSTACLES),
            ],
            outputs: vec![
                out_port("outlines", ValueType::Curve, "The outlines of what each device covers, at the target height, device by device. One can have several, or a hole where `min_distance` leaves a ring. Curves stray less than 1/4000 of the reach from the true ones; walls and straight edges are exact"),
                out_port("gaps", ValueType::Curve, "The outlines of what no device covers of `area`, holes in them too: fill them with `drawing_curves` and `holes`. Slits thinner than 1/1000 of a device's reach are left out"),
                out_port("covered_percent", ValueType::Number, "The share of `area` that is covered, without what `obstacles` take; empty without an `area`"),
                out_port("areas", ValueType::Number, "The area each device covers, in square units of the model"),
                out_port("notes", ValueType::Text, "Devices that cover nothing, and why"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = ["points", "angle_deg", "shape", "roll_deg", "min_distance", "max_distance", "target_height"];
        let optional = ["vertical_angle_deg", "directions", "aim_at", "area", "obstacles"];
        let outs = ["outlines", "gaps", "covered_percent", "areas", "notes"];
        per_branch_with(inputs, &ports, &optional, &outs, |b, more| {
            let at = points(b[0])?;
            let lists = [("angle_deg", b[1]), ("shape", b[2]), ("roll_deg", b[3]), ("min_distance", b[4]), ("max_distance", b[5]), ("vertical_angle_deg", more[0]), ("directions", more[1]), ("aim_at", more[2])];
            for (i, (name, values)) in lists.into_iter().enumerate() {
                if values.len() > at.len() && values.len() > 1 {
                    return Err(bad(format!("{} values in `{name}` for {} device(s); give one per device at most", values.len(), at.len())));
                }
                if i < 5 && values.is_empty() {
                    return Err(bad(format!("`{name}` is empty; give one value, or one per device")));
                }
            }
            if !more[1].is_empty() && !more[2].is_empty() {
                return Err(bad("give either `directions` or `aim_at`, not both"));
            }
            let shapes = texts(b[2])?
                .iter()
                .map(|s| match s.trim() {
                    "round" => Ok(BeamShape::Round),
                    "rectangular" => Ok(BeamShape::Rectangular),
                    other => Err(bad(format!("unknown shape '{other}'; use round or rectangular"))),
                })
                .collect::<Result<Vec<_>, _>>()?;
            let (angles, rolls, near, far, up) = (numbers(b[1])?, numbers(b[3])?, numbers(b[4])?, numbers(b[5])?, numbers(more[0])?);
            let directions: Vec<DVec3> = more[1].iter().map(Value::as_vector).collect::<Result<_, _>>()?;
            let targets = points(more[2])?;
            fn of<T: Copy>(list: &[T], i: usize) -> Option<T> {
                list.get(i).or(list.last()).copied()
            }
            let devices = at
                .iter()
                .enumerate()
                .map(|(i, &at)| {
                    Ok(Device {
                        at,
                        aim: of(&directions, i).or(of(&targets, i).map(|t| t - at)).unwrap_or(DVec3::NEG_Z),
                        shape: shapes[i.min(shapes.len() - 1)],
                        angle_deg: angles[i.min(angles.len() - 1)],
                        vertical_angle_deg: of(&up, i),
                        roll_deg: rolls[i.min(rolls.len() - 1)],
                        min_distance: near[i.min(near.len() - 1)],
                        max_distance: limit(far[i.min(far.len() - 1)], "max_distance")?,
                    })
                })
                .collect::<Result<Vec<_>, CoreError>>()?;
            let found = coverage(&room(more[3], more[4])?, &devices, number(b[6], "target_height")?)?;
            Ok(vec![
                found.outlines.into_iter().flatten().map(Value::Curve).collect(),
                found.gaps.into_iter().map(Value::Curve).collect(),
                found.covered_percent.map(Value::Number).into_iter().collect(),
                found.areas.into_iter().map(Value::Number).collect(),
                found.notes.into_iter().map(Value::Text).collect(),
            ])
        })
    }
}

#[cfg(test)]
mod tests {
    use serde_json::{Value as Json, json};

    use crate::{EvalOutput, GraphDoc, default_registry, evaluate};

    /// The outputs of a graph, a room 12 x 8 with its floor at z = 100 in it.
    fn eval(nodes: Json, wires: &[(&str, &str)], outputs: &[&str]) -> Result<EvalOutput, String> {
        let mut all = vec![json!({ "id": "room", "op": "rectangle", "inputs": { "center": [6.0, 4.0, 100.0], "width": 12.0, "depth": 8.0 } })];
        all.extend(nodes.as_array().unwrap().iter().cloned());
        let wires: Vec<Json> = wires.iter().map(|(from, to)| json!({ "from": from, "to": to })).collect();
        let doc = json!({ "version": "0.1", "nodes": all, "wires": wires, "outputs": outputs });
        let doc: GraphDoc = serde_json::from_value(doc).unwrap();
        evaluate(&doc, &default_registry()).map_err(|e| e.to_string())
    }

    fn numbers(out: &EvalOutput, i: usize) -> Vec<f64> {
        out.outputs[i].1.iter_items().map(|v| v.as_number().unwrap()).collect()
    }

    #[test]
    fn a_layout_feeds_its_own_check() {
        let run = |inputs: Json| {
            let nodes = json!([{ "id": "l", "op": "device_layout", "inputs": inputs }, { "id": "c", "op": "device_coverage", "inputs": { "target_height": 1.2 } }]);
            let wires = [("room.curve", "l.area"), ("room.curve", "c.area"), ("l.points", "c.points"), ("l.angle_deg", "c.angle_deg")];
            eval(nodes, &wires, &["l.points", "l.count", "l.radius", "l.column_spacing", "l.row_spacing", "c.covered_percent", "c.outlines", "c.gaps"])
        };
        // 3.2 up, ears at 1.2, 90 degrees: circles of radius 2, 2.83 apart at most.
        let out = run(json!({ "mounting_height": 3.2, "target_height": 1.2 })).unwrap();
        let points: Vec<_> = out.outputs[0].1.iter_items().map(|v| v.as_point().unwrap()).collect();
        assert_eq!((numbers(&out, 1)[0], points.len()), (15.0, 15));
        assert!((points[0].x - 1.2).abs() < 1e-9 && (points[0].y - (8.0 - 4.0 / 3.0)).abs() < 1e-9 && (points[0].z - 103.2).abs() < 1e-9);
        assert!((numbers(&out, 2)[0] - 2.0).abs() < 1e-9 && (numbers(&out, 3)[0] - 2.4).abs() < 1e-9 && (numbers(&out, 4)[0] - 8.0 / 3.0).abs() < 1e-9);
        assert_eq!((numbers(&out, 5)[0], out.outputs[6].1.iter_items().count(), out.outputs[7].1.iter_items().count()), (100.0, 15, 0));
        // A radius gives the angle: 2 again.
        let out = run(json!({ "mounting_height": 3.2, "target_height": 1.2, "radius": 2.0, "angle_deg": 10.0, "overlap": "none" })).unwrap();
        assert_eq!(numbers(&out, 1)[0], 6.0);
        assert!((numbers(&out, 5)[0] - 25.0 * std::f64::consts::PI).abs() < 0.05);
        for (inputs, says) in [
            (json!({ "mounting_height": 1.0, "target_height": 1.2 }), "must be more than target_height"),
            (json!({ "mounting_height": 3.0, "angle_deg": 180.0 }), "full angle"),
            (json!({ "mounting_height": 3.0, "pattern": "round" }), "square or staggered"),
            (json!({ "mounting_height": 3.0, "overlap": "some" }), "none, minimum or full"),
            (json!({ "mounting_height": 3.0, "spacing": -1.0 }), "0 (for none) or more"),
            (json!({ "mounting_height": 3.0, "max_distance": 2.0 }), "doesn't reach"),
            (json!({ "mounting_height": 0.003 }), "same unit"),
        ] {
            let err = run(inputs).map(|_| ()).unwrap_err();
            assert!(err.contains(says), "{err}");
        }
    }

    #[test]
    fn aimed_devices_take_directions_or_points() {
        let run = |inputs: Json| {
            let nodes = json!([{ "id": "c", "op": "device_coverage", "inputs": inputs }]);
            eval(nodes, &[("room.curve", "c.area")], &["c.areas", "c.covered_percent", "c.outlines", "c.notes"])
        };
        // Two looks from the middle of the left wall at the height of the target: a wedge of 90
        // degrees 4 long, once by direction and once by point.
        let wedge = |key: &str, value: Json| {
            let mut inputs = json!({ "points": [[0.0, 4.0, 101.0]], "target_height": 1.0, "max_distance": 4.0 });
            inputs[key] = value;
            numbers(&run(inputs).unwrap(), 0)[0]
        };
        let (a, b) = (wedge("directions", json!([3.0, 0.0, 0.0])), wedge("aim_at", json!([5.0, 4.0, 101.0])));
        assert!((a - 4.0 * std::f64::consts::PI).abs() < 0.01 && a == b, "{a} {b}");
        // The last value repeats; more values than devices are a mistake.
        let out = run(json!({ "points": [[2.0, 4.0, 103.0], [6.0, 4.0, 103.0], [10.0, 4.0, 99.0]], "angle_deg": [60.0, 40.0] })).unwrap();
        let areas = numbers(&out, 0);
        assert!(areas[0] > areas[1] && areas[2] == 0.0);
        assert!(out.outputs[3].1.iter_items().next().unwrap().as_text().unwrap().contains("device 3"));
        for (inputs, says) in [
            (json!({ "points": [[2.0, 4.0, 103.0]], "angle_deg": [60.0, 40.0] }), "2 values in `angle_deg` for 1 device"),
            (json!({ "points": [[2.0, 4.0, 103.0]], "directions": [1.0, 0.0, 0.0], "aim_at": [1.0, 0.0, 0.0] }), "not both"),
            (json!({ "points": [[2.0, 4.0, 103.0]], "shape": "square" }), "round or rectangular"),
            (json!({ "points": [[-2.0, 4.0, 103.0]] }), "stands outside"),
        ] {
            let err = run(inputs).map(|_| ()).unwrap_err();
            assert!(err.contains(says), "{err}");
        }
    }

    #[test]
    fn gaps_with_holes_are_filled_around_them() {
        let graph = |holes: bool| {
            let nodes = json!([
                { "id": "c", "op": "device_coverage", "inputs": { "points": [[6.0, 4.0, 102.0]] } },
                { "id": "d", "op": "drawing_curves", "inputs": { "fill": "solid", "holes": holes } }
            ]);
            eval(nodes, &[("room.curve", "c.area"), ("c.gaps", "d.curves")], &["d.drawing"]).unwrap().collect_drawing().unwrap()
        };
        let fills = |d: &algo_core::Drawing| d.entities.iter().filter(|e| matches!(e.shape, algo_core::drawing::Shape::Fill(_))).count();
        assert_eq!((fills(&graph(false)), fills(&graph(true))), (2, 1));
    }
}
