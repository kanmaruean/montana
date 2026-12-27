//! Faces whose numbers can't be right, taken out of a file before its shapes are built.
//!
//! The CAD kernel takes a file at its word: it writes out every knot as often as the file says,
//! and divides curves and surfaces until the pieces are straight, which those with no size never
//! are. The faces taken out count as ones that could not be read. They go whole, as truck's reader
//! gives all edges after one that it can't read to the wrong faces.

use super::*;
use crate::brep::MAX_BREP_COORD;

/// Takes out the faces that need an entity with impossible numbers, and says what was wrong with
/// it. Lengths in the file are `mm` each.
pub(super) fn take_out(entities: &mut Vec<EntityInstance>, mm: f64) -> Vec<String> {
    let ents = Entities::new(entities);
    let faults: BTreeMap<u64, String> = entities
        .iter()
        .filter_map(|entity| {
            let (id, records) = parts(entity);
            let fault = fault(records, mm).or_else(|| ents.frame_fault(records))?;
            Some((id, fault))
        })
        .collect();
    if faults.is_empty() {
        return Vec::new();
    }

    // From the faulty entities up to the faces, through all that is made with them.
    let mut users: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut faces = BTreeSet::new();
    for entity in entities.iter() {
        let (id, records) = parts(entity);
        for record in records {
            for_each_ref(&record.parameter, &mut |of| {
                users.entry(of).or_default().push(id)
            });
            if matches!(record.name.as_str(), "ADVANCED_FACE" | "FACE_SURFACE") {
                faces.insert(id);
            }
        }
    }
    let mut broken = BTreeSet::new();
    let mut notes = Vec::new();
    for (&faulty, why) in &faults {
        let (mut seen, mut next) = (BTreeSet::from([faulty]), vec![faulty]);
        let mut lost = 0;
        while let Some(id) = next.pop() {
            if faces.contains(&id) {
                lost += 1;
                broken.insert(id);
                continue;
            }
            let users = users.get(&id).into_iter().flatten();
            next.extend(users.filter(|&&user| seen.insert(user)));
        }
        if lost > 0 {
            let faces = if lost == 1 { "face" } else { "faces" };
            notes.push(format!("#{faulty} is {why}: {lost} {faces} left out"));
        }
    }
    entities.retain(|entity| !broken.contains(&parts(entity).0));
    let more = notes.len().saturating_sub(MAX_NOTES);
    if more > 0 {
        notes.truncate(MAX_NOTES);
        notes.push(format!("{more} more entities like these are in the file"));
    }
    notes
}

/// An entity's number and its one record, or the parts of it.
fn parts(entity: &EntityInstance) -> (u64, &[Record]) {
    match entity {
        EntityInstance::Simple { id, record } => (*id, std::slice::from_ref(record)),
        EntityInstance::Complex { id, subsuper } => (*id, subsuper.0.as_slice()),
    }
}

fn for_each_ref(p: &Parameter, visit: &mut impl FnMut(u64)) {
    match p {
        Parameter::Ref(Name::Entity(id)) => visit(*id),
        Parameter::List(items) => items.iter().for_each(|p| for_each_ref(p, visit)),
        Parameter::Typed { parameter, .. } => for_each_ref(parameter, visit),
        _ => {}
    }
}

impl Entities<'_> {
    /// Of a placement: its axis and the direction to measure angles from can't be the same.
    fn frame_fault(&self, records: &[Record]) -> Option<String> {
        let [frame] = records else { return None };
        if frame.name != "AXIS2_PLACEMENT_3D" {
            return None;
        }
        let direction = |k: usize| {
            let of = self.simple(as_ref(params(frame).get(k)?)?);
            let ratios = reals(params(of.filter(|r| r.name == "DIRECTION")?).get(1));
            let v = DVec3::new(*ratios.first()?, *ratios.get(1)?, *ratios.get(2)?);
            (v / v.abs().max_element()).try_normalize()
        };
        let same = direction(2)?.cross(direction(3)?).length() < 1e-12;
        same.then(|| "a placement whose two directions are the same".into())
    }
}

/// Gives directions that are far from 1 long that length: only the ratios of their numbers count,
/// but truck reads them as they are, and a surface or curve placed by such numbers is as far off.
pub(super) fn unit_directions(entities: &mut [EntityInstance]) {
    for entity in entities {
        let EntityInstance::Simple { record, .. } = entity else {
            continue;
        };
        if record.name != "DIRECTION" {
            continue;
        }
        let ratios = reals(params(record).get(1));
        let largest = ratios
            .iter()
            .fold(0.0f64, |largest, x| largest.max(x.abs()));
        let part = ratios
            .iter()
            .map(|x| (x / largest).powi(2))
            .sum::<f64>()
            .sqrt();
        if ((largest * part - 1.0).abs() < 1e-3) || !(largest > 0.0 && largest.is_finite()) {
            continue;
        }
        if let Parameter::List(p) = &mut record.parameter {
            let unit = ratios.iter().map(|x| Parameter::Real(x / largest / part));
            p[1] = Parameter::List(unit.collect());
        }
    }
}

fn reals(p: Option<&Parameter>) -> Vec<f64> {
    p.map(as_list)
        .unwrap_or_default()
        .iter()
        .filter_map(as_real)
        .collect()
}

/// Most entities named one by one.
const MAX_NOTES: usize = 5;

/// What an entity with impossible numbers is, given its one record or the parts of it.
fn fault(records: &[Record], mm: f64) -> Option<String> {
    let part = |name: &str| records.iter().find(|r| r.name == name).map(params);
    let [record] = records else {
        // A rational spline: its points, knots and weights are parts of their own.
        let weights = |name: &str| {
            let list = part(name)
                .and_then(|p| p.first())
                .map(as_list)
                .unwrap_or_default();
            list.iter()
                .flat_map(|p| match p {
                    Parameter::List(row) => row.as_slice(),
                    one => std::slice::from_ref(one),
                })
                .filter_map(as_real)
                .all(|w| w > 0.0 && w.is_finite())
        };
        if !(weights("RATIONAL_B_SPLINE_CURVE") && weights("RATIONAL_B_SPLINE_SURFACE")) {
            return Some("a spline whose weights are not all more than zero".into());
        }
        if let (Some(of), Some(knots)) = (part("B_SPLINE_CURVE"), part("B_SPLINE_CURVE_WITH_KNOTS"))
        {
            return curve_fault(of, knots);
        }
        if let (Some(of), Some(knots)) = (
            part("B_SPLINE_SURFACE"),
            part("B_SPLINE_SURFACE_WITH_KNOTS"),
        ) {
            return surface_fault(of, knots);
        }
        return None;
    };
    let p = params(record);
    match record.name.as_str() {
        "CARTESIAN_POINT" => reals(p.get(1))
            .iter()
            .find(|x| {
                (**x * mm).abs().partial_cmp(&MAX_BREP_COORD) != Some(std::cmp::Ordering::Less)
            })
            .map(|x| format!("a point at {x:e}, too far away for its place to be known")),
        "DIRECTION" => {
            let ratios = reals(p.get(1));
            let points = ratios.iter().all(|x| x.is_finite()) && ratios.iter().any(|x| *x != 0.0);
            (!points).then(|| "a direction that points nowhere".into())
        }
        "B_SPLINE_CURVE_WITH_KNOTS" => curve_fault(p.get(1..)?, p.get(6..)?),
        "B_SPLINE_SURFACE_WITH_KNOTS" => surface_fault(p.get(1..)?, p.get(8..)?),
        _ => None,
    }
}

/// Of a spline curve, given its degree and points, and its knots from their multiplicities on.
fn curve_fault(of: &[Parameter], knots: &[Parameter]) -> Option<String> {
    knots_fault(
        of.first()?,
        as_list(of.get(1)?).len(),
        knots.first()?,
        knots.get(1)?,
    )
}

/// Of a spline surface, given its degrees and points, and its knots from their multiplicities on.
fn surface_fault(of: &[Parameter], knots: &[Parameter]) -> Option<String> {
    let rows = as_list(of.get(2)?);
    let columns = rows.first().map_or(0, |row| as_list(row).len());
    if rows.iter().any(|row| as_list(row).len() != columns) {
        return Some("a spline whose rows of points are not equally long".into());
    }
    knots_fault(of.first()?, rows.len(), knots.first()?, knots.get(2)?)
        .or_else(|| knots_fault(of.get(1)?, columns, knots.get(1)?, knots.get(3)?))
}

/// A spline has as many knots as it has points, and one more than its degree besides.
fn knots_fault(
    degree: &Parameter,
    points: usize,
    times: &Parameter,
    knots: &Parameter,
) -> Option<String> {
    let degree = as_real(degree)?;
    let times: Vec<f64> = as_list(times).iter().filter_map(as_real).collect();
    let knots: Vec<f64> = as_list(knots).iter().filter_map(as_real).collect();
    let (has, needs) = (times.iter().sum::<f64>(), points as f64 + degree + 1.0);
    if degree < 1.0 || has != needs || times.iter().any(|&n| n < 1.0) || times.len() != knots.len()
    {
        return Some(format!(
            "a spline of degree {degree} with {points} points and {has} knots, where it needs {needs}"
        ));
    }
    let rising = knots.windows(2).all(|w| w[0] < w[1]) && knots.iter().all(|k| k.is_finite());
    (!rising).then(|| "a spline whose knots don't rise".into())
}
