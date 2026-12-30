//! A building taken apart: a closed mesh for each member, wall, slab, stair, door and window, and
//! the mesh of each piece of equipment, with the name an IFC file gives it.

use std::collections::BTreeMap;

use glam::DVec3;

use super::{Building, MemberKind, SlabKind, slab, wall};
use crate::error::Result;
use crate::geometry::Mesh;

/// One member, wall, slab, stair, door, window or piece of equipment of a [`Building`].
#[derive(Debug, Clone, PartialEq)]
pub struct BuildingPart {
    /// Its own name, or its kind and number (`Beam 3`) as in an IFC file.
    pub name: String,
    /// `column`, `beam`, `brace`, `wall`, `door`, `window`, `floor`, `roof`, `base`, `landing`,
    /// `stair`, or the word for a kind of equipment (`duct`).
    pub kind: &'static str,
    /// In the building's units, coloured by material. A door or window is a frame and its panels,
    /// and a stair its flights and landing, each closed; equipment is as it was given.
    pub mesh: Mesh,
    /// The line a member or wall is drawn on, and how far its body reaches from it at most.
    pub line: Option<([DVec3; 2], f64)>,
    /// For a door or window, the place in the list of the wall it is in.
    pub in_wall: Option<usize>,
}

impl BuildingPart {
    /// Whether two parts are drawn to meet, so that their bodies may overlap where they are
    /// joined: a door in its wall, and members or walls of which one ends on the other's line or
    /// inside its body. Lines that only cross are not joined.
    pub fn is_joined_to(&self, other: &Self, places: [usize; 2]) -> bool {
        if self.in_wall == Some(places[1]) || other.in_wall == Some(places[0]) {
            return true;
        }
        let (Some((a, reach_a)), Some((b, reach_b))) = (self.line, other.line) else {
            return false;
        };
        if (self.kind == "wall") != (other.kind == "wall") {
            return false;
        }
        let ends_on = |ends: [DVec3; 2], line: [DVec3; 2], reach: f64| {
            let along = line[1] - line[0];
            ends.iter().any(|&p| {
                let t = ((p - line[0]).dot(along) / along.length_squared()).clamp(0.0, 1.0);
                p.distance(line[0] + along * t) <= reach
            })
        };
        ends_on(a, b, reach_b) || ends_on(b, a, reach_a)
    }
}

impl Building {
    /// Every part with a body of its own: members, then walls, doors and windows, then slabs, then
    /// stairs, then equipment. Rooms are the space between them, and no parts.
    pub fn parts(&self) -> Result<Vec<BuildingPart>> {
        self.check()?;
        let mut counts: BTreeMap<&str, usize> = BTreeMap::new();
        let mut called = |name: &Option<String>, title: &'static str| {
            let n = counts.entry(title).or_insert(0);
            *n += 1;
            name.clone().unwrap_or_else(|| format!("{title} {n}"))
        };
        let mm = 1e-3 / self.unit_m;
        let mut out = Vec::with_capacity(self.part_count());
        for m in &self.members {
            let title = match m.kind {
                MemberKind::Column => "Column",
                MemberKind::Beam => "Beam",
                MemberKind::Brace => "Brace",
            };
            let alone = Building {
                unit_m: self.unit_m,
                members: vec![m.clone()],
                ..Default::default()
            };
            let mesh = alone.to_mesh()?;
            let axis = (m.ends[1] - m.ends[0]).normalize_or_zero();
            let from_line = |p: &DVec3| (*p - m.ends[0]).cross(axis).length();
            let reach = mesh.vertices().iter().map(from_line).fold(0.0, f64::max);
            out.push(BuildingPart {
                name: called(&m.name, title),
                kind: m.kind.as_str(),
                mesh,
                line: Some((m.ends, reach)),
                in_wall: None,
            });
        }
        let placed =
            |w: &wall::Wall, (mut points, faces): (Vec<DVec3>, Vec<[u32; 3]>), color: [u8; 3]| {
                wall::place(w, &mut points, self.unit_m);
                let colors = vec![color; faces.len()];
                Mesh::new(points, faces)?.with_face_colors(colors)
            };
        for (body, w) in self.wall_bodies()?.0.iter().zip(&self.walls) {
            let at = out.len();
            let reach = w.faces_m().iter().fold(0.0, |r: f64, f| r.max(f.abs())) / self.unit_m;
            out.push(BuildingPart {
                name: called(&w.name, "Wall"),
                kind: "wall",
                mesh: placed(w, body.mesh(), w.material.kind.color())?,
                line: Some((w.ends, reach.max(mm))),
                in_wall: None,
            });
            for (o, &hole) in w.openings.iter().zip(&body.holes) {
                let Some(f) = &o.filling else { continue };
                let meshes = f.body(hole, body.faces).meshes(f);
                let meshes = meshes
                    .into_iter()
                    .map(|(m, k)| placed(w, m, k.color()))
                    .collect::<Result<Vec<_>>>()?;
                let (title, kind) = if f.is_door() {
                    ("Door", "door")
                } else {
                    ("Window", "window")
                };
                out.push(BuildingPart {
                    name: called(&o.name, title),
                    kind,
                    mesh: Mesh::merge(&meshes.iter().collect::<Vec<_>>())?,
                    line: None,
                    in_wall: Some(at),
                });
            }
        }
        for (body, s) in self.slab_bodies()?.iter().zip(&self.slabs) {
            let title = match s.kind {
                SlabKind::Floor => "Floor",
                SlabKind::Roof => "Roof",
                SlabKind::Base => "Base slab",
                SlabKind::Landing => "Landing",
            };
            let (points, faces) = slab::placed_mesh(body, self.unit_m)?;
            let colors = vec![s.material.kind.color(); faces.len()];
            out.push(BuildingPart {
                name: called(&s.name, title),
                kind: s.kind.as_str(),
                mesh: Mesh::new(points, faces)?.with_face_colors(colors)?,
                line: None,
                in_wall: None,
            });
        }
        for (body, s) in self.stair_bodies()?.into_iter().zip(&self.stairs) {
            let pieces = body.meshes()?.into_iter().map(|(mut points, faces)| {
                points
                    .iter_mut()
                    .for_each(|p| *p = s.place(*p, self.unit_m));
                let colors = vec![s.material.kind.color(); faces.len()];
                Mesh::new(points, faces)?.with_face_colors(colors)
            });
            let pieces = pieces.collect::<Result<Vec<_>>>()?;
            out.push(BuildingPart {
                name: called(&s.name, "Stair"),
                kind: "stair",
                mesh: Mesh::merge(&pieces.iter().collect::<Vec<_>>())?,
                line: None,
                in_wall: None,
            });
        }
        for (e, (name, _)) in self.equipment.iter().zip(self.equipment_names()) {
            out.push(BuildingPart {
                name,
                kind: e.kind.label(),
                mesh: e.placed_mesh(self.unit_m)?,
                line: None,
                in_wall: None,
            });
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::building::{
        BuildingMember, Material, MaterialKind, Slab, SlabFace, StairShape, Wall, WallSide,
        stair_for_tests,
    };

    fn material(kind: MaterialKind) -> Material {
        Material {
            name: kind.title(),
            kind,
            density_kg_m3: 1000.0,
            e_modulus_pa: None,
            yield_pa: None,
        }
    }

    fn member(a: [f64; 3], b: [f64; 3], kind: MemberKind, name: Option<&str>) -> BuildingMember {
        BuildingMember {
            ends: [a.into(), b.into()],
            up: DVec3::Z,
            shape: "box 100x200x8".parse().unwrap(),
            material: material(MaterialKind::Steel),
            kind,
            name: name.map(str::to_string),
            key: String::new(),
        }
    }

    fn wall(a: [f64; 3], b: [f64; 3]) -> Wall {
        Wall {
            ends: [a.into(), b.into()],
            height: 3.0,
            thickness_mm: 200.0,
            side: WallSide::Center,
            openings: Vec::new(),
            under: Vec::new(),
            material: material(MaterialKind::Brick),
            load_bearing: true,
            external: false,
            name: None,
            key: String::new(),
        }
    }

    #[test]
    fn the_parts_together_are_the_whole_mesh() {
        let b = Building {
            unit_m: 1.0,
            members: vec![
                member([0.0, 0.0, 0.0], [0.0, 0.0, 3.0], MemberKind::Column, None),
                member(
                    [0.0, 0.0, 3.0],
                    [4.0, 0.0, 3.0],
                    MemberKind::Beam,
                    Some("Main beam"),
                ),
                member([4.0, 0.0, 0.0], [4.0, 0.0, 3.0], MemberKind::Column, None),
            ],
            walls: vec![
                wall([0.0, 2.0, 0.0], [4.0, 2.0, 0.0]),
                wall([4.0, 2.0, 0.0], [4.0, 5.0, 0.0]),
            ],
            slabs: vec![Slab {
                outline: [[0.0, 0.0], [4.0, 0.0], [4.0, 5.0], [0.0, 5.0]]
                    .map(|[x, y]| DVec3::new(x, y, 0.0))
                    .into(),
                openings: Vec::new(),
                thickness_mm: 150.0,
                face: SlabFace::Top,
                kind: SlabKind::Base,
                material: material(MaterialKind::Concrete),
                load_bearing: true,
                external: false,
                name: None,
                key: String::new(),
            }],
            stairs: vec![stair_for_tests(StairShape::HalfLeft, 18, 9)],
            ..Default::default()
        };
        let parts = b.parts().unwrap();
        let named: Vec<_> = parts.iter().map(|p| (p.name.as_str(), p.kind)).collect();
        assert_eq!(
            named,
            [
                ("Column 1", "column"),
                ("Main beam", "beam"),
                ("Column 2", "column"),
                ("Wall 1", "wall"),
                ("Wall 2", "wall"),
                ("Base slab 1", "base"),
                ("Stair 1", "stair"),
            ]
        );
        assert!(parts.iter().all(|p| p.mesh.stats().is_watertight));
        let area = |m: &Mesh| m.stats().surface_area;
        let apart: f64 = parts.iter().map(|p| area(&p.mesh)).sum();
        assert!((apart - area(&b.to_mesh().unwrap())).abs() < 1e-9);

        let joined = |i: usize, j: usize| parts[i].is_joined_to(&parts[j], [i, j]);
        assert!(joined(0, 1) && joined(1, 2) && joined(3, 4));
        assert!(!joined(0, 2) && !joined(0, 3) && !joined(0, 5) && !joined(1, 4));
    }

    #[test]
    fn lines_that_cross_are_not_joined() {
        let b = Building {
            unit_m: 1.0,
            members: vec![
                member([0.0, 0.0, 0.0], [4.0, 0.0, 3.0], MemberKind::Brace, None),
                member([0.0, 0.0, 3.0], [4.0, 0.0, 0.0], MemberKind::Brace, None),
            ],
            ..Default::default()
        };
        let parts = b.parts().unwrap();
        assert!(!parts[0].is_joined_to(&parts[1], [0, 1]));
    }
}
