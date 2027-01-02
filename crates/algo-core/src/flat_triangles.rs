//! Triangles without area in the closed mesh of a solid: three points on one line, as where a
//! straight edge has a point that the edges beside it, drawn as one line with it, do not have.
//! Such a mesh has no gaps, but it does not count as watertight, and programs that read it drop
//! the triangle or stop at it. The long side is turned over towards the triangle behind it, so
//! that both have an area. No point moves, and there are as many triangles as before.

use std::collections::HashMap;

use glam::DVec3;

/// The area below which [`crate::Mesh::stats`] calls a triangle degenerate.
pub(crate) const NO_AREA: f64 = 1e-12;

/// Turns over the long sides of triangles without area where that gives two good triangles.
pub(crate) fn turn_over(vertices: &[DVec3], faces: &mut [[u32; 3]]) {
    let corners = |t: [u32; 3]| t.map(|i| vertices[i as usize]);
    let normal = |t: [u32; 3]| {
        let [a, b, c] = corners(t);
        0.5 * (b - a).cross(c - a)
    };
    let is_flat = |t: [u32; 3]| normal(t).length() <= NO_AREA;
    let mut flat: Vec<usize> = (0..faces.len()).filter(|&k| is_flat(faces[k])).collect();
    if flat.is_empty() {
        return;
    }
    let sides = |[a, b, c]: [u32; 3]| [(a, b), (b, c), (c, a)];
    let mut behind: HashMap<(u32, u32), usize> = HashMap::with_capacity(3 * faces.len());
    for (k, &t) in faces.iter().enumerate() {
        behind.extend(sides(t).map(|side| (side, k)));
    }
    // One that lies on another flat one can be turned over once that one has been.
    loop {
        let before = flat.len();
        flat.retain(|&k| {
            let [a, b, c] = faces[k];
            let length =
                |(a, b): (u32, u32)| vertices[a as usize].distance_squared(vertices[b as usize]);
            let turned = [[a, b, c], [b, c, a], [c, a, b]];
            let Some([a, b, middle]) = turned
                .into_iter()
                .max_by(|s, t| length((s[0], s[1])).total_cmp(&length((t[0], t[1]))))
            else {
                return true;
            };
            let Some(&other) = behind.get(&(b, a)) else {
                return true;
            };
            let Some(far) = faces[other].into_iter().find(|&v| v != a && v != b) else {
                return true;
            };
            let new = [[b, middle, far], [middle, a, far]];
            let up = normal(faces[other]);
            let crossed =
                behind.contains_key(&(middle, far)) || behind.contains_key(&(far, middle));
            if other == k || far == middle || crossed {
                return true;
            }
            if new.iter().any(|&t| is_flat(t) || normal(t).dot(up) <= 0.0) {
                return true;
            }
            behind.remove(&(a, b));
            behind.remove(&(b, a));
            for (place, t) in [k, other].into_iter().zip(new) {
                faces[place] = t;
                behind.extend(sides(t).map(|side| (side, place)));
            }
            false
        });
        if flat.is_empty() || flat.len() == before {
            return;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Brep, Mesh};

    fn mesh(points: &[[f64; 3]], faces: &[[u32; 3]]) -> (Vec<DVec3>, Vec<[u32; 3]>) {
        (
            points.iter().map(|&p| DVec3::from(p)).collect(),
            faces.to_vec(),
        )
    }

    /// A pyramid on a square, whose front edge has two points more, joined to it by triangles
    /// without area, the second one lying on the first.
    fn with_flat_ones() -> (Vec<DVec3>, Vec<[u32; 3]>) {
        let points = [
            [0.0, 0.0, 0.0],
            [3.0, 0.0, 0.0],
            [3.0, 3.0, 0.0],
            [0.0, 3.0, 0.0],
            [1.5, 1.5, 2.0],
            [1.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
        ];
        let faces = [
            [0, 3, 2],
            [0, 2, 1],
            [1, 2, 4],
            [2, 3, 4],
            [3, 0, 4],
            // The front, with all its points, and what lies between it and the bottom.
            [0, 5, 4],
            [5, 6, 4],
            [6, 1, 4],
            [0, 1, 5],
            [5, 1, 6],
        ];
        mesh(&points, &faces)
    }

    #[test]
    fn triangles_without_area_are_turned_over() {
        let (points, mut faces) = with_flat_ones();
        let before = Mesh::new(points.clone(), faces.clone()).unwrap().stats();
        assert_eq!(
            (before.open_boundary_edges, before.degenerate_faces),
            (0, 2)
        );
        turn_over(&points, &mut faces);
        let after = Mesh::new(points, faces).unwrap().stats();
        assert!(after.is_watertight, "{after:?}");
        assert_eq!(after.face_count, before.face_count);
        assert!((after.surface_area - before.surface_area).abs() < 1e-12);
    }

    #[test]
    fn cut_solids_have_no_triangles_without_area() {
        let at = DVec3::new;
        let turned = |solid: Brep, axis: DVec3, degrees: f64, to: DVec3| {
            let solid = solid.rotate_axis(DVec3::ZERO, axis, degrees).unwrap();
            solid.translate(to).unwrap()
        };
        let block = |size: DVec3| Brep::box_centered(DVec3::ZERO, size).unwrap();

        // A box and a thin cone whose axis lies in one of its sides.
        let side = [at(0.0, 0.0, -1.5), at(0.25, 0.0, -1.5), at(0.0, 0.0, 1.5)];
        let side = crate::Polyline::new(side.to_vec(), true).unwrap();
        let cone = Brep::revolve_curve(&side, DVec3::ZERO, DVec3::Z, 360.0).unwrap();
        let tilted = turned(
            block(at(1.0, 1.5, 2.0)),
            DVec3::X,
            45.0,
            at(-0.5, -0.5, 1.0),
        );
        let first = tilted
            .union(&cone.translate(at(-1.0, -0.5, 1.0)).unwrap(), 0.01)
            .unwrap();

        // A roof-shaped piece of a box with a round cut along it.
        let flat = turned(block(at(2.0, 1.5, 0.5)), DVec3::X, 90.0, at(0.0, 0.5, 0.5));
        let tilted = turned(block(at(3.0, 1.5, 2.0)), DVec3::Y, 45.0, at(0.0, 0.5, -0.5));
        let rod = Brep::cylinder(at(0.5, 0.5, -0.75), 1.5, 1.5).unwrap();
        let second = flat
            .intersection(&tilted, 0.01)
            .unwrap()
            .difference(&rod, 0.01)
            .unwrap();

        for (solid, most) in [(first, [42, 90, 90]), (second, [24, 28, 36])] {
            for (tolerance, most) in [0.05, 0.02, 0.01].into_iter().zip(most) {
                let stats = solid.to_mesh(tolerance).unwrap().stats();
                assert!(stats.is_watertight, "{tolerance}: {stats:?}");
                assert!(stats.face_count <= most, "{tolerance}: {stats:?}");
            }
        }
    }
}
