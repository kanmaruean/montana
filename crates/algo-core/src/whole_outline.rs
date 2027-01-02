//! Meshing faces whose mesh does not end in their outline.
//!
//! Truck draws a face's outline in the parameters of its surface and joins the points by
//! triangles. Where a point lies on the line between two others, to within rounding, it leaves
//! something out and doesn't say so:
//!
//! - Triangles without area, as between a corner of the outline and the side of a grid square that
//!   runs right through it. The gap has no width, but a step that takes it for a part of the
//!   outline, such as joining the outline's points again, tears the face open.
//! - Sides of the outline that seem to cross another, as where a hole touches the outline around
//!   it. The mesh then runs on over the hole.
//!
//! A grid point right on a corner of the outline is no better: the mesh has two vertices there, and
//! by their numbers the triangles beside them are apart.
//!
//! [`mesh_whole_outlines`] makes such vertices one and finds the faces that miss something by the
//! sides that the triangles leave open. Gaps without width get their triangles back. The other
//! faces are meshed again from the outline, or where it crosses itself, as the lines along the two
//! sides of a narrow tail can, have their gaps closed too if those are within the tolerance.

use std::collections::{BTreeMap, HashMap};

use glam::DVec3;
use truck_meshalgo::prelude::{
    Faces, PolygonMesh, PolylineCurve, StandardAttributes, StandardVertex,
};
use truck_modeling::{InnerSpace, MetricSpace, Point3, Shell};

use crate::brep::MeshedShell;
use crate::ruled_face::mesh_in_outline;
use crate::stop;

/// Points this near each other are one point once the faces are welded.
const SAME_POINT: f64 = 3e-6;

/// The size of the cells that find points in the same place.
const CELL: f64 = 1e-4;

/// Vertices of a face in the same place have the same parameters, up to this, unless they are on
/// the two sides of a seam or at a tip.
const SAME_PARAMETER: f64 = 1e-4;

/// Gaps with all their points this near one line, in the surface's parameters, have no width.
/// Truck tells whether a triangle is inside the outline by its middle, 1e-6 from it at the least.
pub(crate) const NO_WIDTH: f64 = 1e-5;

/// Gaps without width have a few sides. Any more would mean something else is wrong.
const MOST_SIDES: usize = 12;

type MeshedFace = truck_topology::Face<Point3, PolylineCurve<Point3>, Option<PolygonMesh>>;

/// Meshes again the faces of `shell` whose mesh in `meshed` leaves other sides open than those of
/// the face's outline.
///
/// For meshes that don't close by themselves. Two faces can miss the same thing, such as a tail
/// without width that a boolean left between them, and are better off without it.
pub(crate) fn mesh_whole_outlines(shell: &Shell, meshed: &MeshedShell, tol: f64) {
    for (face, meshed_face) in shell.face_iter().zip(meshed.face_iter()) {
        stop::check();
        let Some(mut mesh) = meshed_face.surface() else {
            continue;
        };
        let outline = Outline::new(meshed_face);
        if let Some(joined) = outline.with_one_vertex_each(&mesh) {
            mesh = joined;
            meshed_face.set_surface(Some(mesh.clone()));
        }
        let Some(ends) = Ends::new(&outline, &mesh) else {
            continue;
        };
        if ends.uncovered.is_empty() {
            continue;
        }
        let surface = face.surface();
        let in_params = |vertex: usize| {
            let uv = mesh.uv_coords()[vertex];
            DVec3::new(uv.x, uv.y, 0.0)
        };
        let in_space = |vertex: usize| {
            let p = mesh.positions()[vertex];
            DVec3::new(p.x, p.y, p.z)
        };
        let from_outline = || {
            let sides = ends.outline_in_mesh(&outline)?;
            let again = mesh_in_outline(&surface, &mesh, &sides, tol)?;
            let whole = Ends::new(&outline, &again)?.uncovered.is_empty();
            whole.then_some(again)
        };
        // The lines along both sides of a tail can each be off by the tolerance.
        let again = ends
            .with_gaps_closed(&mesh, in_params, NO_WIDTH)
            .or_else(from_outline)
            .or_else(|| ends.with_gaps_closed(&mesh, in_space, 2.0 * tol));
        if again.is_some() {
            meshed_face.set_surface(again);
        }
    }
}

/// The points of a face's outline, and the sides between them, with the face on their left.
struct Outline {
    points: Vec<Point3>,
    cells: HashMap<[i64; 3], Vec<usize>>,
    sides: Vec<(usize, usize)>,
}

impl Outline {
    fn new(face: &MeshedFace) -> Self {
        let mut outline = Self {
            points: Vec::new(),
            cells: HashMap::new(),
            sides: Vec::new(),
        };
        for wire in face.absolute_boundaries() {
            for edge in wire.edge_iter() {
                let numbers: Vec<usize> = edge
                    .oriented_curve()
                    .iter()
                    .map(|&p| outline.number(p))
                    .collect();
                let sides = numbers.windows(2).map(|side| (side[0], side[1]));
                outline.sides.extend(sides.filter(|(a, b)| a != b));
            }
        }
        outline
    }

    fn number(&mut self, p: Point3) -> usize {
        if let Some(number) = self.find(p) {
            return number;
        }
        let number = self.points.len();
        self.points.push(p);
        self.cells.entry(cell(p, 0.0)).or_default().push(number);
        number
    }

    /// `mesh` with one vertex at each point of the outline, where it has more with the same
    /// parameters; `None` where it hasn't.
    fn with_one_vertex_each(&self, mesh: &PolygonMesh) -> Option<PolygonMesh> {
        let (positions, params) = (mesh.positions(), mesh.uv_coords());
        if !is_plain(mesh) {
            return None;
        }
        let mut first: Vec<Option<usize>> = vec![None; self.points.len()];
        let mut kept: Vec<usize> = Vec::with_capacity(positions.len());
        let mut number = Vec::with_capacity(positions.len());
        for (vertex, &p) in positions.iter().enumerate() {
            let at = self.find(p).map(|point| &mut first[point]);
            let same = at.as_ref().and_then(|at| **at);
            // A seam or a tip has other parameters on each side.
            let same =
                same.filter(|&k| (params[kept[k]] - params[vertex]).magnitude() < SAME_PARAMETER);
            number.push(same.unwrap_or(kept.len()));
            if same.is_none() {
                if let Some(at) = at {
                    at.get_or_insert(kept.len());
                }
                kept.push(vertex);
            }
        }
        if kept.len() == positions.len() {
            return None;
        }
        let triangles = mesh.tri_faces().iter().map(|t| t.map(|v| number[v.pos]));
        let triangles = triangles.filter(|&[a, b, c]| a != b && b != c && c != a);
        let attributes = StandardAttributes {
            positions: kept.iter().map(|&i| positions[i]).collect(),
            uv_coords: kept.iter().map(|&i| params[i]).collect(),
            normals: kept.iter().map(|&i| mesh.normals()[i]).collect(),
        };
        let faces =
            Faces::from_tri_and_quad_faces(triangles.map(|t| t.map(vertex)).collect(), Vec::new());
        Some(PolygonMesh::new(attributes, faces))
    }

    /// The point of the outline in the same place as `p`.
    fn find(&self, p: Point3) -> Option<usize> {
        let (low, high) = (cell(p, -SAME_POINT), cell(p, SAME_POINT));
        let mut nearest: Option<(f64, usize)> = None;
        for x in low[0]..=high[0] {
            for y in low[1]..=high[1] {
                for z in low[2]..=high[2] {
                    for &number in self.cells.get(&[x, y, z]).into_iter().flatten() {
                        let off = self.points[number].distance2(p);
                        if off <= SAME_POINT * SAME_POINT && nearest.is_none_or(|(o, _)| off < o) {
                            nearest = Some((off, number));
                        }
                    }
                }
            }
        }
        nearest.map(|(_, number)| number)
    }
}

/// Whether a mesh is plain triangles with a parameter and a normal for every position.
fn is_plain(mesh: &PolygonMesh) -> bool {
    let count = mesh.positions().len();
    mesh.tri_faces().len() == mesh.faces().len()
        && mesh.uv_coords().len() == count
        && mesh.normals().len() == count
        && mesh
            .tri_faces()
            .iter()
            .flatten()
            .all(|v| v.uv == Some(v.pos) && v.nor == Some(v.pos))
}

fn vertex(i: usize) -> StandardVertex {
    (i, Some(i), Some(i)).into()
}

fn cell(p: Point3, aside: f64) -> [i64; 3] {
    [p.x, p.y, p.z].map(|x| ((x + aside) / CELL).floor() as i64)
}

/// How often sides are used one way more than the other, by their ends in order.
#[derive(Default)]
struct Uses(BTreeMap<(usize, usize), i32>);

impl Uses {
    fn add(&mut self, (a, b): (usize, usize), times: i32) {
        if a != b {
            let times = if a < b { times } else { -times };
            *self.0.entry((a.min(b), a.max(b))).or_default() += times;
        }
    }

    /// The sides used more one way than the other, that way round; `None` where one is twice.
    fn left(self) -> Option<Vec<(usize, usize)>> {
        let used = self.0.into_iter().filter(|&(_, times)| times != 0);
        used.map(|((a, b), times)| match times {
            1 => Some((a, b)),
            -1 => Some((b, a)),
            _ => None,
        })
        .collect()
    }
}

/// Where a face's mesh ends, against its outline.
struct Ends {
    /// The sides around what the triangles leave of the inside of the outline, or cover outside
    /// it. The outline's points have their numbers there, and those inside the mesh come after.
    uncovered: Vec<(usize, usize)>,
    /// The mesh's vertex at each of these points.
    vertex_at: Vec<Option<usize>>,
    /// Whether the mesh's triangles go clockwise in the surface's parameters.
    clockwise: bool,
}

impl Ends {
    /// `None` for a mesh that isn't plain triangles, and one that is off by more than whole ones.
    fn new(outline: &Outline, mesh: &PolygonMesh) -> Option<Self> {
        let (positions, params) = (mesh.positions(), mesh.uv_coords());
        if !is_plain(mesh) {
            return None;
        }
        let first_inside = outline.points.len();
        let mut vertex_at = vec![None; first_inside];
        vertex_at.extend((0..positions.len()).map(Some));
        let mut numbers = Vec::with_capacity(positions.len());
        for (vertex, &p) in positions.iter().enumerate() {
            let number = outline.find(p);
            if let Some(number) = number {
                vertex_at[number].get_or_insert(vertex);
            }
            numbers.push(number.unwrap_or(first_inside + vertex));
        }

        // As the triangles are wound: one without area has no other way round.
        let corners: Vec<[usize; 3]> = mesh.tri_faces().iter().map(|t| t.map(|v| v.pos)).collect();
        let is_clockwise = |t: &[usize; 3]| {
            let [a, b, c] = t.map(|i| params[i]);
            (b - a).perp_dot(c - a) < 0.0
        };
        let turned: Vec<bool> = corners.iter().map(is_clockwise).collect();
        let clockwise = 2 * turned.iter().filter(|&&turned| turned).count() > corners.len();
        let left = |is_turned: &dyn Fn(usize) -> bool| {
            let mut uses = Uses::default();
            for &side in &outline.sides {
                uses.add(side, 1);
            }
            for (k, triangle) in corners.iter().enumerate() {
                let times = if is_turned(k) { 1 } else { -1 };
                let [a, b, c] = triangle.map(|i| numbers[i]);
                for side in [(a, b), (b, c), (c, a)] {
                    uses.add(side, times);
                }
            }
            uses.left()
        };
        let uncovered = match left(&|_| clockwise) {
            Some(uncovered) if uncovered.is_empty() => uncovered,
            // Truck winds each triangle by its normal in space, which a folded one has wrong.
            _ => left(&|k| turned[k])?,
        };
        Some(Self {
            uncovered,
            vertex_at,
            clockwise,
        })
    }

    /// The sides of the outline between the mesh's vertices; `None` where one of its points has no
    /// vertex, or where it runs along itself, as at a seam.
    fn outline_in_mesh(&self, outline: &Outline) -> Option<Vec<(usize, usize)>> {
        let mut uses = Uses::default();
        for &side in &outline.sides {
            uses.add(side, 1);
        }
        if uses.left()?.len() != outline.sides.len() {
            return None;
        }
        let vertex = |number: usize| self.vertex_at[number];
        let sides = outline.sides.iter();
        sides
            .map(|&(a, b)| Some((vertex(a)?, vertex(b)?)))
            .collect()
    }

    /// `mesh` with triangles in its gaps; `None` where one is wider than `width`, with its vertices
    /// where `place` puts them.
    fn with_gaps_closed(
        &self,
        mesh: &PolygonMesh,
        place: impl Fn(usize) -> DVec3,
        width: f64,
    ) -> Option<PolygonMesh> {
        let mut triangles = mesh.tri_faces().clone();
        for gap in loops(&self.uncovered)? {
            let at = gap.iter().map(|&number| self.vertex_at[number].map(&place));
            for corners in close(&at.collect::<Option<Vec<_>>>()?, width)? {
                let mut corners = corners.map(|k| self.vertex_at[gap[k]]);
                if self.clockwise {
                    corners.swap(1, 2);
                }
                let [a, b, c] = corners;
                triangles.push([a?, b?, c?].map(vertex));
            }
        }
        let attributes = StandardAttributes {
            positions: mesh.positions().clone(),
            uv_coords: mesh.uv_coords().clone(),
            normals: mesh.normals().clone(),
        };
        let faces = Faces::from_tri_and_quad_faces(triangles, Vec::new());
        Some(PolygonMesh::new(attributes, faces))
    }
}

/// The closed loops that `sides` make, none of which passes a point twice.
fn loops(sides: &[(usize, usize)]) -> Option<Vec<Vec<usize>>> {
    let mut next: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for &(a, b) in sides {
        next.entry(a).or_default().push(b);
    }
    let mut loops = Vec::new();
    while let Some((&start, _)) = next.iter().find(|(_, to)| !to.is_empty()) {
        let mut path = vec![start];
        while let Some(&last) = path.last() {
            let Some(to) = next.get_mut(&last).and_then(Vec::pop) else {
                // Back at the start with nothing left to follow, or a loop that never closes.
                if path.len() == 1 {
                    break;
                }
                return None;
            };
            match path.iter().position(|&passed| passed == to) {
                Some(k) => {
                    loops.push(path.split_off(k));
                    path.push(to);
                }
                None => path.push(to),
            }
        }
    }
    Some(loops)
}

/// How far the points around a gap lie from the line through the two furthest apart.
pub(crate) fn width(at: &[DVec3]) -> f64 {
    let pairs = (0..at.len()).flat_map(|i| (0..i).map(move |j| (at[j], at[i] - at[j])));
    let longest = pairs.max_by(|p, q| p.1.length_squared().total_cmp(&q.1.length_squared()));
    let Some((start, along)) = longest else {
        return 0.0;
    };
    let along = along.normalize_or_zero();
    let off = at.iter().map(|&p| along.cross(p - start).length());
    off.fold(0.0, f64::max)
}

/// The triangles in a gap between these points, by their places in it; `None` where it is wider
/// than `widest`.
fn close(at: &[DVec3], widest: f64) -> Option<Vec<[usize; 3]>> {
    let count = at.len();
    if !(3..=MOST_SIDES).contains(&count) || width(at) > widest {
        return None;
    }
    // Off with the corner that lies between its neighbours, or nearest to it.
    let mut left: Vec<usize> = (0..count).collect();
    let mut triangles = Vec::with_capacity(count - 2);
    while left.len() > 3 {
        let corner = |k: usize| {
            let n = left.len();
            [left[(k + n - 1) % n], left[k], left[(k + 1) % n]]
        };
        let turn = |k: usize| {
            let [before, here, after] = corner(k).map(|i| at[i]);
            let (p, q) = (before - here, after - here);
            p.dot(q) / (p.length() * q.length()).max(f64::MIN_POSITIVE)
        };
        let k = (0..left.len()).min_by(|&j, &k| turn(j).total_cmp(&turn(k)))?;
        triangles.push(corner(k));
        left.remove(k);
    }
    triangles.push([left[0], left[1], left[2]]);
    Some(triangles)
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use glam::DVec3;

    use super::{NO_WIDTH, close, loops, width};
    use crate::brep::Brep;
    use crate::finish::{face_list, measure};
    use crate::geometry::{Mesh, Polyline};

    const X: DVec3 = DVec3::X;
    const Y: DVec3 = DVec3::Y;
    const Z: DVec3 = DVec3::Z;

    fn at(x: f64, y: f64, z: f64) -> DVec3 {
        DVec3::new(x, y, z)
    }

    fn block(size: DVec3) -> Brep {
        Brep::box_centered(DVec3::ZERO, size).unwrap()
    }

    fn rod(radius: f64, height: f64) -> Brep {
        Brep::cylinder(Z * (-0.5 * height), radius, height).unwrap()
    }

    /// A cone standing on z, its middle at the origin.
    fn cone(below: f64, above: f64, height: f64) -> Brep {
        let (low, high) = (-0.5 * height, 0.5 * height);
        let mut profile = vec![at(0.0, 0.0, low), at(below, 0.0, low), at(above, 0.0, high)];
        if above > 0.0 {
            profile.push(at(0.0, 0.0, high));
        }
        let profile = Polyline::new(profile, true).unwrap();
        Brep::revolve_curve(&profile, DVec3::ZERO, Z, 360.0).unwrap()
    }

    fn placed(solid: &Brep, axis: DVec3, angle_deg: f64, to: DVec3) -> Brep {
        let turned = solid.rotate_axis(DVec3::ZERO, axis, angle_deg).unwrap();
        turned.translate(to).unwrap()
    }

    /// Sides whose two triangles lie back to back.
    fn folds(mesh: &Mesh) -> usize {
        let mut normals = BTreeMap::new();
        for triangle in mesh.faces() {
            let [a, b, c] = triangle.map(|i| mesh.vertices()[i as usize]);
            let normal = (b - a).cross(c - a).normalize_or_zero();
            for k in 0..3 {
                normals.insert((triangle[k], triangle[(k + 1) % 3]), normal);
            }
        }
        let across = |&(a, b): &(u32, u32)| normals.get(&(b, a));
        let back =
            |(side, n): &(&(u32, u32), &DVec3)| across(side).is_some_and(|m| m.dot(**n) < -0.99);
        normals.iter().filter(back).count() / 2
    }

    /// `solid` has meshes without gaps or folds, as big as itself but for the tolerance.
    fn assert_meshes(what: &str, solid: &Brep, tolerances: &[f64]) {
        let props = measure(solid, None).unwrap();
        for &tol in tolerances {
            let mesh = solid.to_mesh(tol).unwrap();
            let stats = mesh.stats();
            assert!(stats.is_watertight, "{what} at {tol}: {stats:?}");
            assert_eq!(folds(&mesh), 0, "{what} at {tol}");
            let corners = |f: &[u32; 3]| f.map(|i| mesh.vertices()[i as usize]);
            let parts = mesh.faces().iter().map(corners);
            let volume: f64 = parts.map(|[a, b, c]| a.dot(b.cross(c)) / 6.0).sum();
            let off = (volume - props.volume).abs();
            assert!(
                off < tol * props.area,
                "{what} at {tol}: {volume} for {}",
                props.volume
            );
        }
    }

    #[test]
    fn grid_sides_through_a_corner_leave_no_gap() {
        // The rod's edge goes through the cone at a quarter turn, where truck's grid has a side.
        let wide = placed(&cone(1.0, 0.0, 0.5), Z, 90.0, at(0.0, -1.0, 1.0));
        let post = rod(0.5, 1.5).translate(at(0.5, 0.0, 1.0)).unwrap();
        let solid = wide.union(&post, 0.01).unwrap();
        assert_meshes(
            "cone on a rod",
            &solid,
            &[0.1, 0.05, 0.03, 0.02, 0.01, 0.005],
        );

        let ball = placed(
            &Brep::sphere(DVec3::ZERO, 0.5).unwrap(),
            Y,
            45.0,
            at(0.5, 1.0, -1.0),
        );
        let block = block(at(1.5, 1.5, 2.0))
            .translate(at(0.25, 0.75, 0.0))
            .unwrap();
        let solid = block.union(&ball, 0.01).unwrap();
        assert_meshes("ball under a block", &solid, &[0.1, 0.07, 0.03]);
    }

    #[test]
    fn grid_points_on_a_corner_are_one_with_it() {
        let rod = rod(1.0, 2.0).translate(at(1.0, 0.75, 0.25)).unwrap();
        let cone = placed(&cone(0.75, 0.375, 0.5), Z, 90.0, at(0.0, 0.0, -0.25));
        let solid = rod.difference(&cone, 0.01).unwrap();
        assert_meshes("rod with a cone cut out", &solid, &[0.05, 0.03, 0.02]);
    }

    #[test]
    fn holes_that_touch_the_outline_stay_holes() {
        // The cone stands on the block's side and touches two edges of it.
        let taper = placed(&cone(0.75, 0.375, 1.5), X, 90.0, at(-1.0, -0.5, 0.5));
        let block = block(at(2.0, 0.5, 2.0))
            .translate(at(-0.5, -1.0, 1.0))
            .unwrap();
        let tolerances = [0.1, 0.05, 0.03, 0.02, 0.01, 0.005];
        assert_meshes(
            "cone through a block",
            &taper.union(&block, 0.01).unwrap(),
            &tolerances,
        );
        assert_meshes(
            "block with a cone cut out",
            &block.difference(&taper, 0.01).unwrap(),
            &tolerances,
        );
    }

    #[test]
    fn faces_that_would_share_a_side_inside_them_are_parted() {
        // The rod touches a wall of the second block along a line.
        let wall = block(at(0.5, 1.5, 2.0))
            .translate(at(-0.25, -0.75, -0.25))
            .unwrap();
        let rod_through = placed(&rod(1.0, 1.0), X, 90.0, at(-1.0, -1.0, -0.25));
        let slab = placed(&block(at(1.5, 2.0, 1.5)), Z, 90.0, at(0.75, 0.0, -0.25));
        let cut = wall.difference(&rod_through, 0.01).unwrap();
        let solid = cut.difference(&slab, 0.01).unwrap();
        assert_meshes(
            "rod along a wall",
            &solid,
            &[0.1, 0.07, 0.05, 0.03, 0.015, 0.007],
        );
    }

    #[test]
    fn a_side_past_both_ends_of_an_edge_is_parted() {
        let rod = placed(
            &rod(0.174, 1.8549),
            at(-0.5549, 0.6022, -0.5743),
            57.7432,
            at(0.2786, -0.2879, 0.3679),
        );
        let slab = placed(
            &block(at(2.7684, 1.2909, 0.5343)),
            at(0.0764, 0.8184, 0.5693),
            105.2272,
            at(-0.8301, 0.5404, -0.9504),
        );
        let cone = placed(
            &cone(1.2357, 0.536, 0.5093),
            at(0.0958, 0.6387, -0.7633),
            14.381,
            at(0.8133, -0.8024, -0.0329),
        );
        let solid = rod
            .union(&slab, 0.01)
            .unwrap()
            .difference(&cone, 0.01)
            .unwrap();
        assert_meshes(
            "rod and slab with a cone cut out",
            &solid,
            &[0.1, 0.05, 0.03, 0.01],
        );
    }

    #[test]
    fn meshes_that_miss_a_part_do_not_fail_a_boolean() {
        // Taken for unsound with every meshing before, until a later attempt cut two of the faces
        // in two.
        let post = block(at(1.0, 0.5, 1.5))
            .translate(at(0.5, 0.0, -0.5))
            .unwrap();
        let foot = placed(&cone(1.25, 0.625, 0.5), Z, 45.0, at(1.0, -1.0, 0.0));
        let both = post.union(&foot, 0.01).unwrap();
        assert_eq!(face_list(&both).unwrap().len(), 15);
        let volume = |solid: &Brep| measure(solid, None).unwrap().volume;
        let shared = volume(&post.intersection(&foot, 0.01).unwrap());
        let off = volume(&both) + shared - volume(&post) - volume(&foot);
        assert!(off.abs() < 1e-5, "{off}");
        assert_meshes("post on a cone", &both, &[0.1, 0.03, 0.01]);
    }

    #[test]
    fn gaps_without_width_get_triangles_between_all_their_points() {
        let gap = [0.0, 1.0, 3.0, 2.0].map(|x| at(x, 0.0, 0.0));
        let triangles = close(&gap, NO_WIDTH).unwrap();
        assert_eq!(triangles.len(), 2);
        // Each side of the gap is used once and the one between the triangles once each way.
        let sides = triangles
            .iter()
            .flat_map(|&[a, b, c]| [(a, b), (b, c), (c, a)]);
        let mut sides: Vec<_> = sides.collect();
        sides.retain(|&(a, b)| (a + 1) % 4 == b);
        sides.sort_unstable();
        assert_eq!(sides, [(0, 1), (1, 2), (2, 3), (3, 0)]);

        let bent = [at(0.0, 0.0, 0.0), at(1.0, 1e-3, 0.0), at(2.0, 0.0, 0.0)];
        assert!((width(&bent) - 1e-3).abs() < 1e-12);
        assert!(close(&bent, NO_WIDTH).is_none());
        assert!(close(&bent, 2e-3).is_some());
    }

    #[test]
    fn sides_that_pass_a_point_twice_make_two_loops() {
        let eight = [(0, 1), (1, 2), (2, 0), (0, 3), (3, 4), (4, 0)];
        let mut found = loops(&eight).unwrap();
        found.iter_mut().for_each(|path| path.sort_unstable());
        found.sort_unstable();
        assert_eq!(found, [vec![0, 1, 2], vec![0, 3, 4]]);
        assert!(loops(&eight[..5]).is_none());
    }
}
