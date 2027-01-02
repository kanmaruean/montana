//! Whether the mesh of a solid closes, without going through all of it.
//!
//! After every cut and join the result is meshed twice and has to close, which is how solids with
//! gaps are found. The faces' meshes have to be welded into one for that, and a part with a few
//! dozen holes takes half a million triangles, most of them in faces that the last step has looked
//! at already.
//!
//! What a face has inside it can be looked at once: each side between two of its points has a
//! triangle on either side, no triangle there is without area, and no point is so near another
//! that the two would be welded. That is its [`Seal`]. With all faces sealed, the solid's mesh
//! closes if the sides at the faces' rims do, with the points there welded as in the whole mesh.
//!
//! [`surely_closes`] never says yes where [`crate::brep::weld_meshed_shells`] would give a mesh
//! that isn't watertight, or one that it had to mend. It can say no for one that closes, and then
//! the whole mesh has to be looked at.

use std::mem::size_of;
use std::sync::Arc;

use glam::DVec3;
use truck_modeling::{Shell, Solid};

use crate::brep::{Brep, mesh_shell_by, vertex_bounds, weld_tolerance};
use crate::brep_bool::{MeshedFace, face_mesh_within_bounds};
use crate::flat_triangles::NO_AREA;
use crate::geometry::{EdgeUse, edge_uses, sides_of};
use crate::meshed_before::{Latest, Like, Weigh, outlines};
use crate::parallel::{map, threads_for};
use crate::stop;
use crate::surface_search::comes_to_a_point;
use crate::welding::{Welding, close_together};

/// Points inside faces that are worth a thread to look at.
const POINTS_EACH: usize = 20_000;

/// What is left to look at of a face's mesh when its inside is in order.
pub(crate) struct Seal {
    /// Points on the rim, in their order, and those of no triangle or near another point.
    outer: Vec<DVec3>,
    /// Which of them lie inside the face all the same.
    is_inside: Vec<bool>,
    /// The other points, first those that share a triangle with an outer one.
    inner: Vec<DVec3>,
    /// The triangles with an outer corner. Inner points are numbered after the outer ones.
    beside: Vec<[u32; 3]>,
    /// How many of the inner points these have.
    inner_beside: usize,
    /// Whether the mesh stays near the face's own boundary.
    within_bounds: bool,
}

/// `None` for a face that the whole mesh has to be made for.
type Sealed = Option<Arc<Seal>>;

impl Weigh for Sealed {
    fn bytes(&self) -> usize {
        self.as_ref().map_or(0, |seal| {
            size_of::<DVec3>() * (seal.outer.len() + seal.inner.len())
                + size_of::<[u32; 3]>() * seal.beside.len()
        })
    }
}

static SEALS: Latest<Sealed> = Latest::new();

/// Whether a triangle has an area, whichever corner it is worked out from.
fn has_area([a, b, c]: [DVec3; 3]) -> bool {
    let area = |a: DVec3, b: DVec3, c: DVec3| 0.5 * (b - a).cross(c - a).length();
    area(a, b, c) > NO_AREA && area(c, b, a) > NO_AREA
}

impl Seal {
    fn of(face: &MeshedFace, tolerance: f64, weld_tol: f64) -> Option<Self> {
        let mesh = face.surface()?;
        if !mesh.quad_faces().is_empty() || !mesh.other_faces().is_empty() {
            return None;
        }
        let points: Vec<DVec3> = mesh
            .positions()
            .iter()
            .map(|p| DVec3::new(p.x, p.y, p.z))
            .collect();
        if !points.iter().all(|p| p.is_finite()) {
            return None;
        }
        let triangles: Vec<[u32; 3]> = mesh
            .tri_faces()
            .iter()
            .map(|t| t.map(|v| v.pos as u32))
            .collect();
        let edges = edge_uses(points.len(), || sides_of(&triangles));
        if edges.iter().any(|e| e.a == e.b) {
            return None;
        }
        let inside = inside(points.len(), &edges);
        let close = close_together(&points, weld_tol);
        let is_inner = |i: u32| inside[i as usize] && !close[i as usize];
        if edges
            .iter()
            .any(|e| is_inner(e.a) && is_inner(e.b) && !e.is_paired())
        {
            return None;
        }

        let is_beside = |t: &[u32; 3]| !t.iter().all(|&i| is_inner(i));
        let flat = |t: &[u32; 3]| !is_beside(t) && !has_area(t.map(|i| points[i as usize]));
        if triangles.iter().any(flat) {
            return None;
        }
        let mut beside: Vec<[u32; 3]> = triangles.iter().copied().filter(is_beside).collect();
        let mut shares = vec![false; points.len()];
        beside
            .iter()
            .flatten()
            .for_each(|&i| shares[i as usize] = true);
        // The outer points, then the inner ones beside them, then the rest.
        let rank = |i: u32| {
            if is_inner(i) {
                2 - u32::from(shares[i as usize])
            } else {
                0
            }
        };
        let mut order: Vec<u32> = (0..points.len() as u32).collect();
        order.sort_by_key(|&i| rank(i));
        let mut number = vec![0; points.len()];
        for (new, &old) in order.iter().enumerate() {
            number[old as usize] = new as u32;
        }
        beside
            .iter_mut()
            .flatten()
            .for_each(|i| *i = number[*i as usize]);
        let count = |r: u32| order.iter().filter(|&&i| rank(i) == r).count();
        let (outer, inner) = order.split_at(count(0));
        let at = |&i: &u32| points[i as usize];
        Some(Self {
            outer: outer.iter().map(at).collect(),
            is_inside: outer.iter().map(|&i| inside[i as usize]).collect(),
            inner: inner.iter().map(at).collect(),
            beside,
            inner_beside: count(1),
            within_bounds: face_mesh_within_bounds(face, tolerance),
        })
    }
}

/// Which of `n` vertices lie inside a mesh with these edges: every edge around them has faces both
/// ways round.
pub(crate) fn inside(n: usize, edges: &[EdgeUse]) -> Vec<bool> {
    let mut inside = vec![false; n];
    for e in edges {
        inside[e.a as usize] = true;
        inside[e.b as usize] = true;
    }
    for e in edges
        .iter()
        .filter(|e| e.a != e.b && (e.forward == 0 || e.back == 0))
    {
        inside[e.a as usize] = false;
        inside[e.b as usize] = false;
    }
    inside
}

/// Whether the faces of a solid, meshed at a tolerance by [`crate::brep::mesh_faces`], make one
/// mesh without gaps, and each stays near its own boundary.
pub(crate) fn surely_closes(solid: &Solid, tolerance: f64) -> bool {
    stop::check();
    let (lo, hi) = vertex_bounds(solid);
    let weld_tol = weld_tolerance((hi - lo).length());
    let mut seals: Vec<(Arc<Seal>, bool)> = Vec::new();
    for shell in solid.boundaries() {
        let Some(sealed) = seals_of(shell, tolerance, weld_tol) else {
            return false;
        };
        let ways = shell.face_iter().map(|face| face.orientation());
        seals.extend(sealed.into_iter().zip(ways));
    }
    seals.iter().all(|(seal, _)| seal.within_bounds) && rims_meet(&seals, weld_tol)
}

/// The seals of a shell's faces, when they all have one.
fn seals_of(shell: &Shell, tolerance: f64, weld_tol: f64) -> Option<Vec<Arc<Seal>>> {
    let searched = comes_to_a_point(shell);
    let outlines = outlines(shell, tolerance.max(Brep::MIN_TESSELLATION_TOL));
    let likes: Option<Vec<Arc<Like>>> = shell
        .face_iter()
        .zip(&outlines)
        .map(|(face, outline)| Like::new(&face.surface(), outline, tolerance, searched, weld_tol))
        .collect();
    let likes = likes?;
    let mut seals: Vec<Option<Sealed>> = likes.iter().map(|like| SEALS.find(like)).collect();
    if seals.iter().any(|seal| matches!(seal, Some(None))) {
        return None;
    }
    let missing: Vec<usize> = (0..seals.len()).filter(|&k| seals[k].is_none()).collect();
    if !missing.is_empty() {
        let faces: Shell = missing.iter().map(|&k| shell[k].clone()).collect();
        let (meshed, by_points) = mesh_shell_by(&faces, tolerance, searched);
        let meshed: Vec<_> = meshed.face_iter().collect();
        let made = map(&meshed, threads_for(meshed.len(), 1), |face| {
            Seal::of(face, tolerance, weld_tol).map(Arc::new)
        });
        for (&k, seal) in missing.iter().zip(made) {
            if by_points {
                SEALS.keep(likes[k].clone(), seal.clone());
            }
            seals[k] = Some(seal);
        }
    }
    seals.into_iter().map(Option::flatten).collect()
}

/// Whether the rims of sealed faces close with each other. With each seal comes the way round of
/// its face.
fn rims_meet(seals: &[(Arc<Seal>, bool)], weld_tol: f64) -> bool {
    let outer = seals.iter().map(|(seal, _)| seal.outer.len()).sum();
    let mut welding = Welding::new(weld_tol, outer);
    let mut welded: Vec<Vec<u32>> = Vec::with_capacity(seals.len());
    for (k, (seal, _)) in seals.iter().enumerate() {
        let points = seal.outer.iter().zip(&seal.is_inside);
        let vertices = points.map(|(&p, &inside)| welding.add(p, inside.then_some(k)).ok());
        let Some(vertices) = vertices.collect() else {
            return false;
        };
        welded.push(vertices);
    }

    // None of the points inside is welded to another face's.
    let inner: usize = seals.iter().map(|(seal, _)| seal.inner.len()).sum();
    let alone = map(seals, threads_for(inner, POINTS_EACH), |(seal, _)| {
        !seal.inner.iter().any(|&p| {
            stop::check();
            welding.has_near(p)
        })
    });
    if !alone.into_iter().all(|alone| alone) {
        return false;
    }

    let mut next = welding.vertices().len();
    let mut sides: Vec<(u32, u32)> = Vec::new();
    for ((seal, forward), vertices) in seals.iter().zip(&welded) {
        stop::check();
        let first_inner = vertices.len();
        for t in &seal.beside {
            let t = if *forward { *t } else { [t[2], t[1], t[0]] };
            let number = |i: u32| match vertices.get(i as usize) {
                Some(&vertex) => vertex,
                None => (next + i as usize - first_inner) as u32,
            };
            let [a, b, c] = t.map(number);
            if a == b || b == c || c == a {
                continue;
            }
            let at = |i: u32| match vertices.get(i as usize) {
                Some(&vertex) => welding.vertices()[vertex as usize],
                None => seal.inner[i as usize - first_inner],
            };
            if !has_area(t.map(at)) {
                return false;
            }
            let is_outer = t.map(|i| (i as usize) < first_inner);
            for (i, side) in [(a, b), (b, c), (c, a)].into_iter().enumerate() {
                // The others have been looked at.
                if is_outer[i] || is_outer[(i + 1) % 3] {
                    sides.push(side);
                }
            }
        }
        next += seal.inner_beside;
    }
    !sides.is_empty()
        && edge_uses(next, || sides.iter().copied())
            .iter()
            .all(EdgeUse::is_paired)
}

#[cfg(test)]
mod tests {
    use truck_modeling::{Face, builder};

    use super::*;
    use crate::brep::{mesh_faces, weld_and_patch};
    use crate::geometry::Mesh;
    use crate::trimmed_mesh::tests::{random_solids, solids_of_files};

    /// The whole mesh: whether it closes without being mended and each face stays within bounds.
    fn closes(solid: &Solid, tolerance: f64) -> bool {
        let meshed = mesh_faces(solid, tolerance);
        meshed
            .iter()
            .flat_map(|shell| shell.face_iter())
            .all(|f| face_mesh_within_bounds(f, tolerance))
            && weld_and_patch(solid, &meshed).is_ok_and(|(vertices, faces, laid_over)| {
                !laid_over && Mesh::new(vertices, faces).unwrap().stats().is_watertight
            })
    }

    fn faces_of(solid: &Solid) -> Vec<Face> {
        solid
            .boundaries()
            .iter()
            .flat_map(|shell| shell.face_iter().cloned())
            .collect()
    }

    fn of_faces(faces: Vec<Face>) -> Solid {
        Solid::new_unchecked(vec![faces.into()])
    }

    /// Solids with one thing wrong each, some of them by little.
    fn spoilt(solid: &Solid, k: usize) -> Vec<Solid> {
        let faces = faces_of(solid);
        let k = k % faces.len();
        let with = |face: Option<Face>| {
            let mut faces = faces.clone();
            faces.splice(k..=k, face);
            of_faces(faces)
        };
        let moved = |by: f64| {
            builder::translated(
                &faces[k],
                truck_modeling::Vector3::new(0.3 * by, 0.7 * by, by),
            )
        };
        let mut twice = faces.clone();
        twice.push(faces[k].clone());
        vec![
            with(None),
            with(Some(faces[k].inverse())),
            with(Some(moved(1e-5))),
            with(Some(moved(2e-6))),
            with(Some(moved(1e-3))),
            of_faces(twice),
        ]
    }

    /// A yes has to mean that the whole mesh closes, also for solids that don't.
    #[test]
    fn nothing_open_is_taken_for_closed() {
        let mut solids = random_solids(2, 12);
        solids.extend(solids_of_files());
        let (mut yes, mut closed, mut open) = (0, 0, 0);
        for (k, (solid, tol)) in solids.iter().enumerate() {
            let solid = solid.solid();
            for tol in [*tol, 0.2 * tol] {
                let (fast, whole) = (surely_closes(solid, tol), closes(solid, tol));
                assert!(whole || !fast, "solid {k} at {tol}");
                yes += usize::from(fast);
                closed += usize::from(whole);
            }
            for (way, bad) in spoilt(solid, k).iter().enumerate() {
                let (fast, whole) = (surely_closes(bad, *tol), closes(bad, *tol));
                assert!(whole || !fast, "solid {k} spoilt {way}");
                open += usize::from(!whole);
            }
        }
        // Most that close are seen to without the whole mesh.
        assert!(
            10 * yes >= 8 * closed && open > solids.len(),
            "{yes} of {closed}, {open} open"
        );
    }
}
