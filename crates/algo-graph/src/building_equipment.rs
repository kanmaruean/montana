//! `building_equipment`: solids and meshes of any shape as named objects of a building, for BIM
//! programs. The model is `algo_core::building`, the file `algo_core::ifc`.

use std::collections::BTreeMap;
use std::sync::Arc;

use algo_core::building::{Equipment, EquipmentKind, EquipmentShape};
use algo_core::plane::RigidMove;
use algo_core::{Brep, Building, CoreError, Mesh, Plane, Value, ValueType};
use glam::DVec3;
use serde_json::json;

use crate::building::{bad, texts, unit_of};
use crate::nodes::{numbers, one_or_each, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, PortSpec, optional_port, out_port, port};
use crate::walls_slabs::{Outputs, at_item, per_branch, unit_port};

const PORTS: [&str; 5] = ["parts", "kinds", "angles_deg", "tolerance_mm", "model_unit_m"];
const OPTIONAL: [&str; 8] =
    ["points", "planes", "base_planes", "names", "products", "materials", "properties", "parts_unit_m"];
const OUTS: [&str; 3] = ["building", "mesh", "report"];

/// Parts larger or smaller than this, in mm, were probably drawn in another unit.
const USUAL_MM: [f64; 2] = [1.0, 50_000.0];
/// Names given in one line of the report before the rest are only counted.
const NAMED: usize = 8;

pub(crate) struct BuildingEquipmentNode;
impl NodeOp for BuildingEquipmentNode {
    fn meta(&self) -> NodeMeta {
        let each = "; one for all or one per object";
        let text = |name: &str, what: &str| -> PortSpec {
            optional_port(name, ValueType::Text, ParamAccess::List, &format!("{what}{each}"))
        };
        NodeMeta {
            op: "building_equipment".into(),
            category: "structure".into(),
            description: "Equipment for BIM programs: solids and meshes of any shape, such as loudspeakers, lights, ducts, pipes and furniture, as objects with a name and a kind on the storeys of a building. Output `building` next to the house's and export with `--out house.ifc` (IFC4); each object then has its own class, such as `IfcDuctSegment`, so that programs can list and select it. Leave `points` and `planes` out for parts that stand where they belong, or give one part and many places: its shape is then in the file once, however many copies there are. Parts from an import node are in mm: set `parts_unit_m` to 0.001 when the building is in metres. From `import_ifc`, wire `meshes`, `names`, `kinds`, `types` (to `products`), `materials` and `planes` (to `base_planes`). Read `report`: it says what was changed and which parts look too big or too small. Each branch is one building part.".into(),
            inputs: vec![
                port("parts", ValueType::Any, ParamAccess::List, None, "Exact solids or meshes, one per object, or one for all places. Several solids that make one product become one part with `brep_to_mesh` and `merge_mesh`. Colours of meshes are kept"),
                port("kinds", ValueType::Text, ParamAccess::List, Some(json!("other")), &format!("What each object is: a word ({}) or an IFC4 class, alone or with its predefined type (`IfcValve`, `IfcSensor.CO2SENSOR`){each}", EquipmentKind::words().join(", "))),
                optional_port("points", ValueType::Point, ParamAccess::List, "Where to put the parts, upright, such as `device_layout.points`: the origin of the part goes there. One per object"),
                port("angles_deg", ValueType::Number, ParamAccess::List, Some(json!(0.0)), &format!("How far each is turned at its point, counterclockwise seen from above{each}")),
                optional_port("planes", ValueType::Plane, ParamAccess::List, "In place of `points`, where to put parts that are tilted too: the part's own x, y and z go along the plane's x, y and normal. One per object, or one that carries all parts there together"),
                optional_port("base_planes", ValueType::Plane, ParamAccess::List, &format!("Each part's own axes where it is drawn, in the unit of the parts, such as `planes` of `import_ifc`: this plane is what goes to the point or plane. Left out it is the origin with world axes, or for parts that stay where they are the middle of their underside{each}")),
                optional_port("names", ValueType::Text, ParamAccess::List, "A name per object, or one for all, which are then numbered; unnamed ones go by their kind (Duct 1, ...)"),
                text("products", "The product each is one of, such as a maker's model. Objects of one product share a type in the file"),
                text("materials", "What each is made of"),
                text("properties", "What else to say of each, as `ID=SP-01; Manufacturer=Example`. A set can go in front, as in `Pset_ManufacturerTypeInformation.ModelReference=WS-6`; without one they go into `Montana_Equipment`"),
                optional_port("parts_unit_m", ValueType::Number, ParamAccess::Item, "Length of one unit of `parts` and `base_planes` in metres: 0.001 for the import nodes, which give mm. Left out, they are in `model_unit_m`"),
                port("tolerance_mm", ValueType::Number, ParamAccess::Item, Some(json!(0.5)), "How far, in mm, the flat pieces of an exact solid's mesh may be from its curved faces; smaller makes larger files"),
                unit_port(),
            ],
            outputs: vec![
                out_port("building", ValueType::Building, "The equipment, for `.ifc` export or `building_join`; `clash_check` takes it too, with its names and kinds"),
                out_port("mesh", ValueType::Mesh, "The equipment as a mesh in model units, for renders, `.glb` and drawings"),
                out_port("report", ValueType::Text, "How many objects of each kind there are, the largest one's size, and what to look at"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &PORTS, &OPTIONAL, &OUTS, |s| {
            let building = equipment(s)?;
            building.check()?;
            let report = report(&building);
            let mesh = building.to_mesh()?;
            Ok(vec![
                vec![Value::Building(building)],
                vec![Value::Mesh(mesh)],
                report.into_iter().map(Value::Text).collect(),
            ])
        })
    }
}

/// Texts that may be left out: none, one for all or one each. Empty ones count as none.
fn each_text(slice: &[Value], n: usize, port: &str) -> Result<Vec<Option<String>>, CoreError> {
    if slice.is_empty() {
        return Ok(vec![None; n]);
    }
    let some = texts(slice)?.into_iter().map(|t| Some(t).filter(|t| !t.is_empty())).collect();
    one_or_each(some, n, port)
}

/// `ID=SP-01; Set.Name=value` as set, name and value. A piece without `=` belongs to the value
/// before it, and a name that comes twice counts once.
fn properties(text: &str) -> Result<Vec<[String; 3]>, CoreError> {
    let mut out: Vec<[String; 3]> = Vec::new();
    for piece in text.split([';', '\n']) {
        let Some((name, value)) = piece.split_once('=') else {
            match out.last_mut() {
                _ if piece.trim().is_empty() => {}
                Some(last) => last[2] += &format!("; {}", piece.trim()),
                None => return Err(bad(format!("'{}' has no name; write properties as `Name=value; Name=value`", piece.trim()))),
            }
            continue;
        };
        let (set, name) = name.split_once('.').unwrap_or(("", name));
        let [set, name, value] = [set, name, value].map(|t| t.trim().to_string());
        if name.is_empty() {
            return Err(bad(format!("'{}' has no name before the `=`", piece.trim())));
        }
        out.retain(|p| p[0] != set || p[1] != name);
        out.push([set, name, value]);
    }
    Ok(out)
}

/// A part as a mesh, in its own unit.
fn mesh_of(part: &Value, tolerance: f64) -> Result<Mesh, CoreError> {
    let mesh = match part {
        Value::Mesh(m) => m.clone(),
        Value::Brep(b) => b.to_mesh(tolerance.max(Brep::MIN_TESSELLATION_TOL))?,
        Value::Building(_) => return Err(bad("is a building already; put buildings together with `building_join`")),
        other => return Err(bad(format!("is a {}; equipment takes solids and meshes", other.value_type()))),
    };
    if mesh.faces().is_empty() { Err(bad("has no faces")) } else { Ok(mesh) }
}

/// The middle of the underside of a mesh, with world axes.
fn under(mesh: &Mesh) -> Result<Plane, CoreError> {
    let used = mesh.faces().iter().flatten().map(|&i| mesh.vertices()[i as usize]);
    let far = DVec3::splat(f64::INFINITY);
    let (low, high) = used.fold((far, -far), |(a, b), p| (a.min(p), b.max(p)));
    Plane::new(low.midpoint(high).with_z(low.z), DVec3::Z, None)
}

fn equipment(s: &[&[Value]]) -> Result<Building, CoreError> {
    let [parts, kinds, angles, tolerance, unit, points, planes, base, names, products, materials, props, parts_unit] = s else {
        unreachable!("one slice for each port")
    };
    let unit_m = unit_of(unit)?;
    let part_m = match parts_unit {
        [] => unit_m,
        given => match single_item(given, "parts_unit_m")?.as_number()? {
            v if v.is_finite() && v > 0.0 => v,
            v => return Err(bad(format!("parts_unit_m must be > 0, got {v}"))),
        },
    };
    let tolerance = match single_item(tolerance, "tolerance_mm")?.as_number()? {
        v if v.is_finite() && v > 0.0 => v * 1e-3 / part_m,
        v => return Err(bad(format!("tolerance_mm must be > 0, got {v}"))),
    };
    if parts.is_empty() {
        return Err(bad("nothing is wired to `parts`, or its list is empty"));
    }
    if !points.is_empty() && !planes.is_empty() {
        return Err(bad("give either `points` or `planes`, not both"));
    }
    let n = parts.len().max(points.len()).max(planes.len());
    if parts.len() > 1 && parts.len() < n {
        return Err(bad(format!("{} parts for {n} places; give one part for all places, or one per place", parts.len())));
    }
    if points.len() == 1 && n > 1 {
        return Err(bad(format!("one point for {n} parts would put them all in one place; give a point per part, or one plane in `planes` that carries them there together")));
    }
    if points.len() > 1 && points.len() < n {
        return Err(bad(format!("{} points for {n} parts; give one point per part", points.len())));
    }

    let angles = one_or_each(numbers(angles)?, n, "angles_deg")?;
    let places: Vec<Option<Plane>> = if !points.is_empty() {
        let at = |(p, deg): (&Value, &f64)| {
            let (sin, cos) = deg.to_radians().sin_cos();
            Plane::new(p.as_point()?, DVec3::Z, Some(DVec3::new(cos, sin, 0.0))).map(Some)
        };
        points.iter().zip(&angles).map(at).collect::<Result<_, _>>()?
    } else if angles.iter().any(|a| *a != 0.0) {
        return Err(bad("`angles_deg` turns parts at their `points`, and none are given; turn the planes, or the parts themselves"));
    } else if !planes.is_empty() {
        one_or_each(planes.iter().map(|p| p.as_plane().copied().map(Some)).collect::<Result<_, _>>()?, n, "planes")?
    } else {
        vec![None; n]
    };
    let base: Vec<Option<Plane>> = match base {
        [] => vec![None; n],
        given => one_or_each(given.iter().map(|p| p.as_plane().copied().map(Some)).collect::<Result<_, _>>()?, n, "base_planes")?,
    };

    let kinds = if kinds.is_empty() { vec!["other".into()] } else { texts(kinds)? };
    let kinds: Vec<EquipmentKind> =
        kinds.iter().enumerate().map(|(i, k)| EquipmentKind::parse(k).map_err(|e| at_item("kinds", i, e))).collect::<Result<_, _>>()?;
    let kinds = one_or_each(kinds, n, "kinds")?;
    let mut called = each_text(names, n, "names")?;
    if names.len() == 1 && n > 1 {
        called.iter_mut().enumerate().for_each(|(i, name)| *name = name.take().map(|name| format!("{name} {}", i + 1)));
    }
    let products = each_text(products, n, "products")?;
    let materials = each_text(materials, n, "materials")?;
    let props = each_text(props, n, "properties")?;

    let k = part_m / unit_m;
    let meshes: Vec<Mesh> =
        parts.iter().enumerate().map(|(i, p)| mesh_of(p, tolerance).map_err(|e| at_item("parts", i, e))).collect::<Result<_, _>>()?;
    // One shape for all objects that have the same part, axes and colour.
    type Made = Vec<(Plane, Arc<EquipmentShape>)>;
    let mut made: BTreeMap<(usize, [u8; 3]), Made> = BTreeMap::new();
    let mut out = Building { unit_m, ..Default::default() };
    for i in 0..n {
        let part = if meshes.len() == 1 { 0 } else { i };
        let mesh = &meshes[part];
        let own = match (base[i], places[i]) {
            (Some(base), _) => base,
            (None, Some(_)) => Plane::XY,
            (None, None) => under(mesh)?,
        };
        let color = kinds[i].color();
        let known = made.entry((part, color)).or_default();
        let shape = match known.iter().find(|(p, _)| *p == own) {
            Some((_, shape)) => Arc::clone(shape),
            None => {
                let mut mesh = RigidMove::between(&own, &Plane::XY).mesh(mesh)?;
                if mesh.face_colors().is_none() {
                    let colors = vec![color; mesh.faces().len()];
                    mesh = mesh.with_face_colors(colors)?;
                }
                let shape = Arc::new(EquipmentShape { mesh, unit_m: part_m });
                known.push((own, Arc::clone(&shape)));
                shape
            }
        };
        let place = match places[i] {
            Some(place) => place,
            None => Plane::new(own.origin() * k, own.normal(), Some(own.x_axis()))?,
        };
        out.equipment.push(Equipment {
            shape,
            place,
            kind: kinds[i].clone(),
            name: called[i].take(),
            product: products[i].clone(),
            material: materials[i].clone(),
            properties: props[i].as_deref().map(properties).transpose().map_err(|e| at_item("properties", i, e))?.unwrap_or_default(),
            key: format!("{i}"),
        });
    }
    Ok(out)
}

/// The first few of a list, and how many more there are.
fn some(mut names: Vec<String>) -> String {
    let more = names.len().saturating_sub(NAMED);
    names.truncate(NAMED);
    let names = names.join(", ");
    if more > 0 { format!("{names} and {more} more") } else { names }
}

fn report(b: &Building) -> Vec<String> {
    let names: Vec<String> = b.equipment_names().into_iter().map(|n| n.0).collect();
    let mut kinds: BTreeMap<&str, usize> = BTreeMap::new();
    let mut stand_ins: BTreeMap<&str, usize> = BTreeMap::new();
    let mut shapes: Vec<(&Arc<EquipmentShape>, usize)> = Vec::new();
    let mut places: BTreeMap<*const EquipmentShape, ()> = BTreeMap::new();
    for (i, e) in b.equipment.iter().enumerate() {
        *kinds.entry(e.kind.label()).or_default() += 1;
        if let Some(class) = &e.kind.stands_for {
            *stand_ins.entry(class).or_default() += 1;
        }
        if places.insert(Arc::as_ptr(&e.shape), ()).is_none() {
            shapes.push((&e.shape, i));
        }
    }
    let count = |n: usize, what: &str| format!("{n} {what}{}", if n == 1 { "" } else { "s" });
    let triangles = shapes.iter().map(|(s, _)| s.mesh.faces().len()).sum();
    let by_kind: Vec<String> = kinds.iter().map(|(k, n)| format!("{n} {k}")).collect();
    let mut out = vec![format!(
        "{} ({}) of {} with {}",
        count(b.equipment.len(), "object"),
        by_kind.join(", "),
        count(shapes.len(), "shape"),
        count(triangles, "triangle")
    )];
    let size = |s: &EquipmentShape| s.size_mm().into_iter().fold(0.0, f64::max);
    if let Some((largest, i)) = shapes.iter().max_by(|a, b| size(a.0).total_cmp(&size(b.0)).then(b.1.cmp(&a.1))) {
        let [w, d, h] = largest.size_mm();
        out.push(format!("Largest: {}, {w:.0} x {d:.0} x {h:.0} mm", names[*i]));
    }
    let unusual: Vec<String> =
        shapes.iter().filter(|(s, _)| size(s) > USUAL_MM[1] || size(s) < USUAL_MM[0]).map(|(_, i)| names[*i].clone()).collect();
    if !unusual.is_empty() {
        out.push(format!(
            "Look at the size of {}: parts from import nodes are in mm and need `parts_unit_m` 0.001 unless the model is in mm too",
            some(unusual)
        ));
    }
    let open: Vec<String> = shapes.iter().filter(|(s, _)| !s.mesh.stats().is_watertight).map(|(_, i)| names[*i].clone()).collect();
    if !open.is_empty() {
        out.push(format!("With gaps between faces, as many makers' files have them: {}. They show, but programs may find no volume for them", some(open)));
    }
    for (class, n) in stand_ins {
        out.push(format!("IFC4 has no {class}: {} written as IfcBuildingElementProxy, with {class} as the type", count(n, "object")));
    }
    out
}

#[cfg(test)]
mod tests;
