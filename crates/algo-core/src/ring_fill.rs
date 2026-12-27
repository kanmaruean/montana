//! Flat shapes with holes cut into triangles between the points of their outlines.

use glam::DVec2;
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation, mitigate_underflow};

/// Counter-clockwise triangles between closed outlines, by place in all their points taken
/// together, where `within` says that a point is inside the shape. None when outlines touch or
/// cross, or a point comes twice.
pub(crate) fn fill<R: AsRef<[DVec2]>>(rings: &[R], within: impl Fn(DVec2) -> bool) -> Option<Vec<[u32; 3]>> {
    Some(
        constrained(rings)?
            .inner_faces()
            .filter(|f| {
                let c = f.center();
                within(DVec2::new(c.x, c.y))
            })
            .map(|f| f.vertices().map(|v| v.fix().index() as u32))
            .collect(),
    )
}

/// Counter-clockwise triangles inside one closed outline, by place in it, with each side of the
/// outline on exactly one of them. None when the outline touches or crosses itself.
///
/// Inside is told by the sides between a triangle and the outside, not by a point: along sides
/// in one line, up to rounding, there are triangles too thin to tell where their middle is.
pub(crate) fn fill_ring(ring: &[DVec2]) -> Option<Vec<[u32; 3]>> {
    let mesh = constrained(&[ring])?;
    let mut beside = vec![Vec::new(); mesh.num_all_faces()];
    for side in mesh.undirected_edges() {
        let [a, b] = [side.as_directed(), side.as_directed().rev()].map(|e| e.face().fix().index());
        beside[a].push((b, side.is_constraint_edge()));
        beside[b].push((a, side.is_constraint_edge()));
    }
    let outside = mesh.outer_face().fix().index();
    let mut inside = vec![None; beside.len()];
    inside[outside] = Some(false);
    let mut next = vec![outside];
    while let Some(face) = next.pop() {
        for &(other, crossed) in &beside[face] {
            if inside[other].is_none() {
                inside[other] = inside[face].map(|within| within != crossed);
                next.push(other);
            }
        }
    }
    let triangles: Vec<[u32; 3]> = mesh
        .inner_faces()
        .filter(|f| inside[f.fix().index()] == Some(true))
        .map(|f| f.vertices().map(|v| v.fix().index() as u32))
        .collect();
    // Any simple outline takes two triangles less than it has points.
    (triangles.len() + 2 == ring.len()).then_some(triangles)
}

/// The points of closed outlines triangulated with their sides kept. None when outlines cross,
/// or a point comes twice.
fn constrained<R: AsRef<[DVec2]>>(rings: &[R]) -> Option<ConstrainedDelaunayTriangulation<Point2<f64>>> {
    let mut mesh = ConstrainedDelaunayTriangulation::<Point2<f64>>::new();
    let mut handles = Vec::new();
    for p in rings.iter().flat_map(AsRef::as_ref) {
        // Rounding can leave a corner a hair off an axis, closer than the triangulation takes.
        handles.push(mesh.insert(mitigate_underflow(Point2::new(p.x, p.y))).ok()?);
    }
    if mesh.num_vertices() != handles.len() {
        return None;
    }
    let mut start = 0;
    for ring in rings.iter().map(AsRef::as_ref) {
        for i in 0..ring.len() {
            let (a, b) = (handles[start + i], handles[start + (i + 1) % ring.len()]);
            if !mesh.can_add_constraint(a, b) {
                return None;
            }
            mesh.add_constraint(a, b);
        }
        start += ring.len();
    }
    Some(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn area(ring: &[DVec2], triangles: &[[u32; 3]]) -> f64 {
        triangles
            .iter()
            .map(|t| t.map(|i| ring[i as usize]))
            .map(|[a, b, c]| 0.5 * (b - a).perp_dot(c - a))
            .inspect(|a| assert!(*a >= 0.0))
            .sum()
    }

    #[test]
    fn a_ring_with_points_along_its_sides_is_filled_once() {
        // The points along the sides lie a rounding error off them once the outline is turned.
        let ell = [[0.0, 0.0], [10.0, 0.0], [10.0, 2.0], [2.0, 2.0], [2.0, 10.0], [0.0, 10.0]].map(DVec2::from);
        for k in 0..60 {
            let turn = DVec2::from_angle(0.1 * k as f64);
            let ring: Vec<DVec2> = (0..ell.len())
                .flat_map(|i| (0..7).map(move |j| ell[i].lerp(ell[(i + 1) % ell.len()], j as f64 / 7.0)))
                .map(|p| turn.rotate(p) + DVec2::new(300.0, -70.0))
                .collect();
            let triangles = fill_ring(&ring).unwrap();
            assert_eq!(triangles.len(), ring.len() - 2);
            assert!((area(&ring, &triangles) - 36.0).abs() < 1e-9);
        }
    }

    #[test]
    fn a_ring_that_touches_or_crosses_itself_is_refused() {
        let bow_tie = [[0.0, 0.0], [2.0, 2.0], [2.0, 0.0], [0.0, 2.0]].map(DVec2::from);
        assert!(fill_ring(&bow_tie).is_none());
        // The last corner but one lies on the first side.
        let touching = [[0.0, 0.0], [4.0, 0.0], [4.0, 3.0], [2.0, 0.0], [0.0, 3.0]].map(DVec2::from);
        assert!(fill_ring(&touching).is_none());
    }
}
