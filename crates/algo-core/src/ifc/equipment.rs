//! Equipment in an IFC file.
//!
//! Each piece is an object of its own class (`IfcDuctSegment`, `IfcAudioVisualAppliance`, ...) on
//! its storey, with a triangle mesh for a body. A shape that several pieces have is written once
//! (`IfcRepresentationMap`) and put in place for each, so a hundred loudspeakers take little more
//! room than one. Pieces of one product share a type, and so do unnamed copies.

use std::collections::{BTreeMap, HashMap};
use std::fmt::Write as _;
use std::sync::Arc;

use glam::DVec3;

use super::{File, Id, Level, MAX_LABEL, Materials, Seen, Shared, real, refs, rounded, text};
use crate::building::{Building, Equipment, EquipmentKind, EquipmentShape, MaterialKind};
use crate::error::Result;
use crate::geometry::Mesh;
use crate::import::weld_exact;

/// Points of a shape are written to this part of a millimetre: near enough for any product, and
/// copies that were moved about still come out the same.
const POINT_STEPS: f64 = 1e4;
/// The set of properties that were given none.
pub(crate) const OWN_SET: &str = "Montana_Equipment";

/// Faces of one colour, or with a colour each, as the file has them.
#[derive(Clone, PartialEq, Eq, Hash)]
struct FaceSet {
    points: String,
    triangles: String,
    closed: bool,
    /// The colour of all faces, or of most.
    color: [u8; 3],
    /// The colours there are and the one of each face, counted from 1.
    each: Option<(Vec<[u8; 3]>, String)>,
}

/// What is before and after the predefined type in an object and in its type, for the classes that
/// have more to say than others.
fn around(class: &str) -> [[&'static str; 2]; 2] {
    match class {
        "IfcDoor" | "IfcWindow" => [["$,$,", ",$,$"], ["", ",.NOTDEFINED.,$,$"]],
        "IfcMechanicalFastener" => [["$,$,", ""], ["", ",$,$"]],
        "IfcElementAssembly" => [["$,", ""], ["", ""]],
        "IfcStairFlight" => [["$,$,$,$,", ""], ["", ""]],
        "IfcPile" => [["", ",$"], ["", ""]],
        "IfcFurniture" => [["", ""], [".NOTDEFINED.,", ""]],
        _ => [["", ""], ["", ""]],
    }
}

/// The last arguments of an object of this kind, and of its type.
fn predefined(kind: &EquipmentKind) -> [String; 2] {
    if !kind.has_predefined() {
        return [String::new(), String::new()];
    }
    let word = kind.predefined.unwrap_or("NOTDEFINED");
    around(kind.class).map(|[before, after]| format!(",{before}.{word}.{after}"))
}

/// The bodies of a mesh that hang together, by the first of their faces.
fn bodies(mesh: &Mesh) -> Vec<usize> {
    let mut parent: Vec<u32> = (0..mesh.vertices().len() as u32).collect();
    fn root(parent: &mut [u32], mut i: u32) -> u32 {
        while parent[i as usize] != i {
            parent[i as usize] = parent[parent[i as usize] as usize];
            i = parent[i as usize];
        }
        i
    }
    for &[a, b, c] in mesh.faces() {
        for other in [b, c] {
            let (x, y) = (root(&mut parent, a), root(&mut parent, other));
            parent[x as usize] = y;
        }
    }
    mesh.faces().iter().map(|f| root(&mut parent, f[0]) as usize).collect()
}

/// The faces of `mesh` that `keep` takes, with the points they need, in millimetres.
fn face_set(mesh: &Mesh, colors: &[[u8; 3]], keep: impl Fn(usize) -> bool, k: f64) -> Result<FaceSet> {
    let mut number: HashMap<u32, u32> = HashMap::new();
    let (mut points, mut triangles) = (Vec::new(), Vec::new());
    let mut used = Vec::new();
    for (i, face) in mesh.faces().iter().enumerate().filter(|(i, _)| keep(*i)) {
        triangles.push(face.map(|p| {
            *number.entry(p).or_insert_with(|| {
                points.push(mesh.vertices()[p as usize]);
                points.len() as u32 - 1
            })
        }));
        used.push(colors[i]);
    }
    // Faces of a closed body look out; files from elsewhere can have them all the other way.
    let part = Mesh::new(points, triangles)?;
    let closed = part.stats().is_watertight;
    let from = part.vertices().first().copied().unwrap_or_default();
    let volume = |t: &[u32; 3]| {
        let [a, b, c] = t.map(|i| part.vertices()[i as usize] - from);
        a.dot(b.cross(c))
    };
    let inside_out = closed && part.faces().iter().map(volume).sum::<f64>() < 0.0;

    let list = |items: &mut dyn Iterator<Item = [String; 3]>| {
        let mut out = String::new();
        for [a, b, c] in items {
            let comma = if out.is_empty() { "" } else { "," };
            write!(out, "{comma}({a},{b},{c})").expect("writing to a string");
        }
        out
    };
    let points = list(&mut part.vertices().iter().map(|p| p.to_array().map(|v| real(rounded(v * k, POINT_STEPS)))));
    let triangles = list(&mut part.faces().iter().map(|&[a, b, c]| if inside_out { [a, c, b] } else { [a, b, c] }.map(|i| (i + 1).to_string())));
    let mut times: BTreeMap<[u8; 3], usize> = BTreeMap::new();
    used.iter().for_each(|c| *times.entry(*c).or_default() += 1);
    let color = times.iter().max_by_key(|(_, n)| **n).map_or([0; 3], |(c, _)| *c);
    let each = (times.len() > 1).then(|| {
        let palette: Vec<[u8; 3]> = times.into_keys().collect();
        let place = |c: &[u8; 3]| (palette.binary_search(c).expect("every colour is in it") + 1).to_string();
        let index = used.iter().map(place).collect::<Vec<_>>().join(",");
        (palette, index)
    });
    Ok(FaceSet { points, triangles, closed, color, each })
}

/// A shape as the file has it: a set of faces for each colour, or, where one body has several, a
/// single set.
fn face_sets(shape: &EquipmentShape) -> Result<Vec<FaceSet>> {
    let given = &shape.mesh;
    let colors = given.face_colors().map_or_else(|| vec![MaterialKind::Other.color(); given.faces().len()], <[_]>::to_vec);
    // Meshes whose faces share no points close once these are joined. A mesh that would lose faces
    // by it stays as it is, as the colours go by the faces.
    let welded = (!given.stats().is_watertight).then(|| weld_exact(given)).filter(|m| m.faces().len() == given.faces().len());
    let mesh = welded.as_ref().unwrap_or(given);
    let k = shape.unit_m * 1e3;
    let body = bodies(mesh);
    let mut color_of: HashMap<usize, [u8; 3]> = HashMap::new();
    if body.iter().zip(&colors).all(|(b, c)| color_of.entry(*b).or_insert(*c) == c) {
        let mut all = colors.clone();
        all.sort_unstable();
        all.dedup();
        all.iter().map(|one| face_set(mesh, &colors, |i| colors[i] == *one, k)).collect()
    } else {
        Ok(vec![face_set(mesh, &colors, |_| true, k)?])
    }
}

/// The shapes of a building's equipment, each once.
struct Shapes {
    sets: Vec<Vec<FaceSet>>,
    /// The shape of each piece.
    of: Vec<usize>,
}

impl Shapes {
    fn of(equipment: &[Equipment]) -> Result<Self> {
        let mut known: HashMap<*const EquipmentShape, usize> = HashMap::new();
        let mut written: HashMap<Vec<FaceSet>, usize> = HashMap::new();
        let mut out = Self { sets: Vec::new(), of: Vec::with_capacity(equipment.len()) };
        for e in equipment {
            let at = Arc::as_ptr(&e.shape);
            let i = match known.get(&at) {
                Some(&i) => i,
                None => {
                    let sets = face_sets(&e.shape)?;
                    let next = out.sets.len();
                    let i = *written.entry(sets.clone()).or_insert(next);
                    if i == next {
                        out.sets.push(sets);
                    }
                    known.insert(at, i);
                    i
                }
            };
            out.of.push(i);
        }
        Ok(out)
    }

    /// How many pieces have each shape.
    fn uses(&self) -> Vec<usize> {
        let mut uses = vec![0; self.sets.len()];
        self.of.iter().for_each(|&s| uses[s] += 1);
        uses
    }
}

/// Pieces that share a type.
struct Alike<'a> {
    kind: &'a EquipmentKind,
    name: String,
    shape: usize,
    /// All of them have that shape.
    one_shape: bool,
    parts: Vec<Id>,
}

/// What a type goes by: its product, or the shape of unnamed copies.
#[derive(PartialEq, Eq, PartialOrd, Ord)]
enum Of<'a> {
    Product(&'a str),
    Shape(usize),
}

/// The name of the type of a piece: its product, or its kind and size, with a number where
/// another shape has the same.
fn type_name(e: &Equipment, names: &mut BTreeMap<String, usize>) -> String {
    e.product.clone().unwrap_or_else(|| {
        let [w, d, h] = e.shape.size_mm().map(|v| rounded(v, 1.0) + 0.0);
        let name = format!("{} {w} x {d} x {h} mm", e.kind.title());
        let n = names.entry(name.clone()).or_insert(0);
        *n += 1;
        if *n == 1 { name } else { format!("{name} ({n})") }
    })
}

/// The pieces that share a type in the file, by their places in the list, with its name. Single
/// pieces without a product have none there, and are named the same way here.
pub(crate) fn equipment_types(equipment: &[Equipment]) -> Result<Vec<(String, Vec<usize>)>> {
    let shapes = Shapes::of(equipment)?;
    let uses = shapes.uses();
    let mut names = BTreeMap::new();
    let mut types: BTreeMap<(&EquipmentKind, Of), (String, Vec<usize>)> = BTreeMap::new();
    // Those in the file first, as their names count without the others.
    for in_file in [true, false] {
        for (i, (e, &shape)) in equipment.iter().zip(&shapes.of).enumerate() {
            if (e.product.is_some() || uses[shape] > 1) == in_file {
                let of = e.product.as_deref().map_or(Of::Shape(shape), Of::Product);
                types.entry((&e.kind, of)).or_insert_with(|| (type_name(e, &mut names), Vec::new())).1.push(i);
            }
        }
    }
    Ok(types.into_values().collect())
}

impl File {
    pub(super) fn equipment(
        &mut self,
        b: &Building,
        shared: &Shared,
        materials: &Materials,
        storeys: &mut [Level],
        on_storey: &[usize],
    ) -> Result<()> {
        if b.equipment.is_empty() {
            return Ok(());
        }
        let shapes = Shapes::of(&b.equipment)?;
        let uses = shapes.uses();
        let mut types: BTreeMap<(&EquipmentKind, Of), Alike> = BTreeMap::new();
        let mut names: BTreeMap<String, usize> = BTreeMap::new();
        for (e, &shape) in b.equipment.iter().zip(&shapes.of) {
            let of = match &e.product {
                Some(product) => Of::Product(product),
                None if uses[shape] > 1 => Of::Shape(shape),
                None => continue,
            };
            let new = || Alike { kind: &e.kind, name: type_name(e, &mut names), shape, one_shape: true, parts: Vec::new() };
            let t = types.entry((&e.kind, of)).or_insert_with(new);
            t.one_shape &= t.shape == shape;
        }

        // Shapes that are used more than once, or belong to a type, are kept apart.
        let zero = self.point(DVec3::ZERO);
        let in_place = self.add("IFCCARTESIANTRANSFORMATIONOPERATOR3D", format_args!("$,$,#{zero},1.,$"));
        let mut maps: Vec<Option<Id>> = vec![None; shapes.sets.len()];
        let mut styles: BTreeMap<[u8; 3], Id> = BTreeMap::new();
        let owned: Vec<usize> = types.values().filter(|t| t.one_shape && t.kind.has_type()).map(|t| t.shape).collect();
        for (i, sets) in shapes.sets.iter().enumerate() {
            if uses[i] > 1 || owned.contains(&i) {
                let body = self.faces(shared, sets, &mut styles);
                maps[i] = Some(self.add("IFCREPRESENTATIONMAP", format_args!("#{},#{body}", shared.origin)));
            }
        }

        let mut seen = Seen::default();
        let mut made_of: BTreeMap<&str, Vec<Id>> = BTreeMap::new();
        for (i, (e, (name, tag))) in b.equipment.iter().zip(b.equipment_names()).enumerate() {
            let key = seen.key(&e.key);
            let shape = shapes.of[i];
            let body = match maps[shape] {
                Some(map) => {
                    let item = self.add("IFCMAPPEDITEM", format_args!("#{map},#{in_place}"));
                    self.add("IFCSHAPEREPRESENTATION", format_args!("#{},'Body','MappedRepresentation',(#{item})", shared.body_context))
                }
                None => self.faces(shared, &shapes.sets[shape], &mut styles),
            };
            let body = self.add("IFCPRODUCTDEFINITIONSHAPE", format_args!("$,$,(#{body})"));
            let storey = &mut storeys[on_storey[i]];
            let place = self.placed(storey.place, e.place.origin() - DVec3::Z * storey.elevation, e.place.normal(), e.place.x_axis());
            let of = e.product.as_deref().map_or(Of::Shape(shape), Of::Product);
            let alike = types.get_mut(&(&e.kind, of));
            let object_type = alike.as_ref().map(|t| t.name.as_str()).or(e.kind.stands_for.as_deref());
            let object_type = object_type.map_or("$".to_string(), text);
            let id = self.guid("equipment", &key);
            let element = self.add(
                &e.kind.class.to_ascii_uppercase(),
                format_args!("'{id}',$,{},$,{object_type},#{place},#{body},{}{}", text(&name), text(&tag), predefined(&e.kind)[0]),
            );
            storey.parts.push(element);
            if let Some(t) = alike {
                t.parts.push(element);
            }
            if let Some(material) = &e.material {
                made_of.entry(material).or_default().push(element);
            }
            self.equipment_properties(e, element, &key);
        }

        // Pieces of a class that has no types still name their product themselves.
        for ((kind, of), t) in types.iter().filter(|((kind, _), _)| kind.has_type()) {
            // The shape's number can change with the graph; its size and class say as much.
            let what = match of {
                Of::Product(product) => format!("product\u{1f}{product}"),
                Of::Shape(_) => format!("copies\u{1f}{}", t.name),
            };
            let key = format!("{}\u{1f}{}\u{1f}{}\u{1f}{what}", kind.class, kind.predefined.unwrap_or_default(), kind.stands_for.as_deref().unwrap_or_default());
            let map = maps[t.shape].filter(|_| t.one_shape).map_or("$".to_string(), |m| format!("(#{m})"));
            let id = self.guid("equipment type", &key);
            let element_type = t.kind.stands_for.as_deref().map_or("$".to_string(), text);
            let entity = self.add(
                &format!("{}TYPE", kind.class.to_ascii_uppercase()),
                format_args!("'{id}',$,{},$,$,$,{map},$,{element_type}{}", text(&t.name), predefined(kind)[1]),
            );
            let id = self.guid("equipment type parts", &key);
            self.add("IFCRELDEFINESBYTYPE", format_args!("'{id}',$,$,$,({}),#{entity}", refs(&t.parts)));
        }
        for (material, parts) in &made_of {
            let known = materials.list.iter().find(|(m, ..)| m.name == *material).map(|m| m.1);
            let material_id = known.unwrap_or_else(|| self.add("IFCMATERIAL", format_args!("{},$,$", text(material))));
            let id = self.guid("equipment material", material);
            self.add("IFCRELASSOCIATESMATERIAL", format_args!("'{id}',$,$,$,({}),#{material_id}", refs(parts)));
        }
        Ok(())
    }

    /// Sets of faces as one body.
    fn faces(&mut self, shared: &Shared, sets: &[FaceSet], styles: &mut BTreeMap<[u8; 3], Id>) -> Id {
        let mut items = Vec::with_capacity(sets.len());
        for set in sets {
            let points = self.add("IFCCARTESIANPOINTLIST3D", format_args!("({})", set.points));
            let closed = if set.closed { ".T." } else { ".F." };
            let item = self.add("IFCTRIANGULATEDFACESET", format_args!("#{points},$,{closed},({}),$", set.triangles));
            let style = match styles.get(&set.color) {
                Some(&style) => style,
                None => {
                    let [r, g, b] = set.color;
                    let style = self.style(&format!("RGB {r} {g} {b}"), set.color, 0.0);
                    styles.insert(set.color, style);
                    style
                }
            };
            self.add("IFCSTYLEDITEM", format_args!("#{item},(#{style}),$"));
            if let Some((palette, each)) = &set.each {
                let parts = |c: &[u8; 3]| c.map(|v| real(rounded(f64::from(v) / 255.0, 1e4))).join(",");
                let palette: Vec<String> = palette.iter().map(|c| format!("({})", parts(c))).collect();
                let colors = self.add("IFCCOLOURRGBLIST", format_args!("({})", palette.join(",")));
                self.add("IFCINDEXEDCOLOURMAP", format_args!("#{item},$,#{colors},({each})"));
            }
            items.push(item);
        }
        self.add("IFCSHAPEREPRESENTATION", format_args!("#{},'Body','Tessellation',({})", shared.body_context, refs(&items)))
    }

    fn equipment_properties(&mut self, e: &Equipment, element: Id, key: &str) {
        let mut sets: BTreeMap<&str, Vec<Id>> = BTreeMap::new();
        for [set, name, value] in &e.properties {
            let measure = if value.chars().count() > MAX_LABEL { "IFCTEXT" } else { "IFCLABEL" };
            let id = self.add("IFCPROPERTYSINGLEVALUE", format_args!("{},$,{measure}({}),$", text(name), text(value)));
            sets.entry(if set.is_empty() { OWN_SET } else { set }).or_default().push(id);
        }
        for (name, props) in sets {
            let key = format!("{key}\u{1f}{name}");
            let id = self.guid("equipment properties", &key);
            let set = self.add("IFCPROPERTYSET", format_args!("'{id}',$,{},$,({})", text(name), refs(&props)));
            self.attach(set, element, "equipment has properties", &key);
        }
    }
}

#[cfg(test)]
mod tests;
