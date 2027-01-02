//! Faces that were meshed before.
//!
//! A part is mostly made by one cut or join after the other, and each of them meshes its solids to
//! find where they cross, and then the result to see that it closes. Most faces of the result are
//! faces that the step before had meshed already. What the mesher makes of a face depends on
//! nothing but its surface, the points along its outline and the tolerance, so a face that has all
//! of these the same as one before gets the mesh of that one.
//!
//! Faces are told apart by all of it, to the last bit, so results are the same with and without
//! this. The latest ones are kept, as many as fit in a fixed size ([`Latest`]).

use std::collections::HashMap;
use std::mem::size_of;
use std::sync::{Arc, Mutex, PoisonError};

use truck_meshalgo::prelude::{
    Faces, MeshableSurface, PolygonMesh, PolylineCurve, PolylineableCurve, StandardAttributes,
    StandardVertex,
};
use truck_modeling::{Point3, Surface, Vector2, Vector3};
use truck_topology::{Edge, EdgeID, Face, Shell, VertexID, Wire};

use crate::brep::MeshedShell;
use crate::parallel::{map, threads_for};
use crate::trimmed_mesh::trimmed_mesh;

/// Points along the outlines of faces that are worth a thread to mesh.
const POINTS_EACH: usize = 200;

/// The lines that stand for a face's edges, wire by wire.
pub(crate) type FaceOutline = Vec<Wire<Point3, PolylineCurve<Point3>>>;

/// All that the mesh of a face depends on, in numbers.
#[derive(PartialEq, Eq, Hash)]
pub(crate) struct Like(Vec<u64>);

impl Like {
    /// `also` is whatever else the thing kept depends on. `None` for a surface that can't be put
    /// in numbers.
    pub fn new(
        surface: &Surface,
        outline: &FaceOutline,
        tol: f64,
        searched: bool,
        also: f64,
    ) -> Option<Arc<Self>> {
        let text = serde_json::to_vec(surface).ok()?;
        // That is how infinities and the like are written, all the same.
        if text.windows(4).any(|part| part == b"null") {
            return None;
        }
        let points: usize = outline
            .iter()
            .flat_map(|wire| wire.edge_iter())
            .map(|e| e.curve().len())
            .sum();
        let mut all = Vec::with_capacity(4 + text.len() / 8 + 3 * points + 16);
        all.extend([
            u64::from(searched),
            tol.to_bits(),
            also.to_bits(),
            text.len() as u64,
        ]);
        all.extend(text.chunks(8).map(|part| {
            let mut bytes = [0; 8];
            bytes[..part.len()].copy_from_slice(part);
            u64::from_le_bytes(bytes)
        }));
        for wire in outline {
            all.push(wire.len() as u64);
            for edge in wire.edge_iter() {
                let line = edge.oriented_curve();
                all.push((line.len() as u64) << 1 | u64::from(edge.orientation()));
                all.extend(line.iter().flat_map(|p| [p.x, p.y, p.z]).map(f64::to_bits));
            }
        }
        Some(Arc::new(Self(all)))
    }
}

/// The bytes that something takes up.
pub(crate) trait Weigh {
    fn bytes(&self) -> usize;
}

/// What was made of the latest faces. When the newer half is full, the older one is dropped and it
/// takes its place, so what is used again stays.
pub(crate) struct Latest<T>(Mutex<Option<[Half<T>; 2]>>);

struct Half<T> {
    made: HashMap<Arc<Like>, T>,
    bytes: usize,
}

impl<T> Default for Half<T> {
    fn default() -> Self {
        Self {
            made: HashMap::new(),
            bytes: 0,
        }
    }
}

impl<T: Clone + Weigh> Latest<T> {
    /// The most bytes that one of them takes up, about.
    const MOST: usize = 96 << 20;

    pub const fn new() -> Self {
        Self(Mutex::new(None))
    }

    pub fn find(&self, like: &Like) -> Option<T> {
        let mut halves = self.0.lock().unwrap_or_else(PoisonError::into_inner);
        let halves = halves.get_or_insert_default();
        if let Some(made) = halves[0].made.get(like) {
            return Some(made.clone());
        }
        let (like, made) = halves[1].made.remove_entry(like)?;
        Self::put(halves, like, made.clone());
        Some(made)
    }

    pub fn keep(&self, like: Arc<Like>, made: T) {
        let mut halves = self.0.lock().unwrap_or_else(PoisonError::into_inner);
        Self::put(halves.get_or_insert_default(), like, made);
    }

    fn put(halves: &mut [Half<T>; 2], like: Arc<Like>, made: T) {
        let bytes = made.bytes() + 8 * like.0.len();
        if bytes > Self::MOST / 2 {
            return;
        }
        if halves[0].bytes + bytes > Self::MOST / 2 {
            halves[1] = std::mem::take(&mut halves[0]);
        }
        if halves[0].made.insert(like, made).is_none() {
            halves[0].bytes += bytes;
        }
    }
}

/// A mesh by [`trimmed_mesh`], where each vertex has one normal and one place in the parameters,
/// in a fifth of the room.
struct Packed {
    positions: Vec<Point3>,
    uv_coords: Vec<Vector2>,
    normals: Vec<Vector3>,
    triangles: Vec<[u32; 3]>,
}

impl Packed {
    fn new(mesh: &PolygonMesh) -> Self {
        Self {
            positions: mesh.positions().clone(),
            uv_coords: mesh.uv_coords().clone(),
            normals: mesh.normals().clone(),
            triangles: mesh
                .tri_faces()
                .iter()
                .map(|t| t.map(|v| v.pos as u32))
                .collect(),
        }
    }

    fn mesh(&self) -> PolygonMesh {
        let corner = |i: u32| StandardVertex::from([i as usize; 3]);
        let triangles = self.triangles.iter().map(|t| t.map(corner)).collect();
        PolygonMesh::debug_new(
            StandardAttributes {
                positions: self.positions.clone(),
                uv_coords: self.uv_coords.clone(),
                normals: self.normals.clone(),
            },
            Faces::from_tri_and_quad_faces(triangles, Vec::new()),
        )
    }
}

/// `None` for a face that can't be meshed.
impl Weigh for Option<Arc<Packed>> {
    fn bytes(&self) -> usize {
        self.as_ref().map_or(0, |mesh| {
            (size_of::<Point3>() + size_of::<Vector2>() + size_of::<Vector3>())
                * mesh.positions.len()
                + size_of::<[u32; 3]>() * mesh.triangles.len()
        })
    }
}

static MESHES: Latest<Option<Arc<Packed>>> = Latest::new();

/// The outlines of a shell's faces, each edge as the same line for both its faces.
pub(crate) fn outlines<C: PolylineableCurve>(
    shell: &Shell<Point3, C, Surface>,
    tol: f64,
) -> Vec<FaceOutline> {
    let vertices: HashMap<VertexID<Point3>, _> = shell
        .vertex_iter()
        .map(|v| (v.id(), v.mapped(|p| *p)))
        .collect();
    let mut edges: HashMap<EdgeID<C>, Edge<Point3, PolylineCurve<Point3>>> = HashMap::new();
    for edge in shell.edge_iter() {
        edges.entry(edge.id()).or_insert_with(|| {
            let curve = edge.curve();
            let line = PolylineCurve::from_curve(&curve, curve.range_tuple(), tol);
            let ends = [edge.absolute_front(), edge.absolute_back()].map(|v| &vertices[&v.id()]);
            Edge::debug_new(ends[0], ends[1], line)
        });
    }
    let meshed_edge = |edge: &Edge<Point3, C>| {
        let meshed = &edges[&edge.id()];
        if edge.orientation() {
            meshed.clone()
        } else {
            meshed.inverse()
        }
    };
    let wire = |wire: &Wire<Point3, C>| wire.edge_iter().map(meshed_edge).collect();
    shell
        .face_iter()
        .map(|face| face.absolute_boundaries().iter().map(wire).collect())
        .collect()
}

/// The mesh of a shell as truck's `triangulation` gives it. `searched` says that `surface` gives
/// [`crate::surface_search::Searched`], which finds other parameters.
pub(crate) fn triangulation<C, S>(
    shell: &Shell<Point3, C, Surface>,
    tol: f64,
    searched: bool,
    surface: impl Fn(&Surface) -> S + Sync,
) -> MeshedShell
where
    C: PolylineableCurve,
    S: MeshableSurface,
{
    let outlines = outlines(shell, tol);
    let faces: Vec<(Surface, &FaceOutline)> = shell
        .face_iter()
        .map(|face| face.surface())
        .zip(&outlines)
        .collect();
    let points = |(_, outline): &(Surface, &FaceOutline)| -> usize {
        outline
            .iter()
            .flat_map(|wire| wire.edge_iter())
            .map(|edge| edge.curve().len())
            .sum()
    };
    let threads = threads_for(faces.iter().map(points).sum(), POINTS_EACH);
    let meshes = map(&faces, threads, |(on, outline)| {
        let like = Like::new(on, outline, tol, searched, 0.0);
        if let Some(before) = like.as_ref().and_then(|like| MESHES.find(like)) {
            return before.map(|mesh| mesh.mesh());
        }
        let lines =
            |wire: &Wire<_, _>| wire.edge_iter().map(|edge| edge.oriented_curve()).collect();
        let wires: Vec<Vec<_>> = outline.iter().map(lines).collect();
        let mesh = trimmed_mesh(&surface(on), &wires, tol);
        if let Some(like) = like {
            MESHES.keep(like, mesh.as_ref().map(|mesh| Arc::new(Packed::new(mesh))));
        }
        mesh
    });
    drop(faces);
    let faces = shell.face_iter().zip(outlines).zip(meshes);
    faces
        .map(|((face, outline), mesh)| {
            let mut meshed = Face::debug_new(outline, mesh);
            if !face.orientation() {
                meshed.invert();
            }
            meshed
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brep::Brep;
    use glam::DVec3;

    #[derive(Clone, Debug, PartialEq)]
    struct Big(u64);

    impl Weigh for Big {
        fn bytes(&self) -> usize {
            10 << 20
        }
    }

    fn like(number: u64) -> Arc<Like> {
        Arc::new(Like(vec![number]))
    }

    #[test]
    fn what_is_used_stays_and_the_rest_goes() {
        let latest = Latest::new();
        for k in 0..100 {
            latest.keep(like(k), Big(k));
            assert_eq!(latest.find(&like(0)), Some(Big(0)), "after {k}");
            assert_eq!(latest.find(&like(k)), Some(Big(k)));
        }
        let kept = (0..100)
            .filter(|&k| latest.find(&like(k)).is_some())
            .count();
        assert!(kept <= Latest::<Big>::MOST / (10 << 20), "{kept}");
    }

    /// Whatever the mesh of a face depends on tells it from others, and nothing else does.
    #[test]
    fn faces_are_told_apart_by_all_that_their_meshes_depend_on() {
        let likes = |solid: &Brep, tol: f64, searched: bool| -> Vec<Like> {
            let shell = &solid.solid().boundaries()[0];
            let likes = shell
                .face_iter()
                .zip(outlines(shell, tol))
                .map(|(face, outline)| {
                    Arc::into_inner(
                        Like::new(&face.surface(), &outline, tol, searched, 0.0).unwrap(),
                    )
                    .unwrap()
                });
            likes.collect()
        };
        let rod = Brep::cylinder(DVec3::ZERO, 1.0, 2.0).unwrap();
        let first = likes(&rod, 0.01, false);
        assert!(first == likes(&Brep::cylinder(DVec3::ZERO, 1.0, 2.0).unwrap(), 0.01, false));
        let wider = Brep::cylinder(DVec3::ZERO, 1.0 + 1e-15, 2.0).unwrap();
        let moved = rod.translate(DVec3::X * 1e-15).unwrap();
        let others = [
            likes(&rod, 0.02, false),
            likes(&rod, 0.01, true),
            likes(&wider, 0.01, false),
            likes(&moved, 0.01, false),
        ];
        for other in others {
            assert!(first.iter().zip(&other).any(|(a, b)| a != b));
        }
    }
}
