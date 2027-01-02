//! Solid obstacles for form-finding: closed triangle meshes that particles are kept outside of.
//!
//! An obstacle is welded, checked to be closed and consistently oriented, turned outward, and
//! put in a bounding-volume tree. A query finds the closest point on the surface and decides
//! inside or outside with angle-weighted pseudonormals (Baerentzen and Aanaes, 2005), which is
//! exact for a closed, consistently oriented mesh.

use std::collections::{BTreeMap, HashMap};

use glam::DVec3;

use crate::error::{CoreError, Result};
use crate::fea::NodeIndex;

/// Triangles per leaf of the tree.
const LEAF_SIZE: usize = 4;
/// Nodes waiting while the tree is searched: one for each level, and the tree halves its triangles
/// at each.
const MOST_WAITING: usize = 64;
/// Generous bound on the rounding of a distance, as a share of the largest coordinate.
const ROUNDING: f64 = 1e-14;

#[derive(Debug, Clone, Copy, PartialEq)]
enum Feature {
    Vertex(usize),
    /// Edge from corner `k` to corner `k + 1`.
    Edge(usize),
    Face,
}

#[derive(Debug, Clone, Copy)]
struct Node {
    min: DVec3,
    max: DVec3,
    /// Inner node: index of the first child (the second is `first + 1`). Leaf: first triangle
    /// in `order`.
    first: usize,
    /// Leaf: triangle count; inner node: 0.
    count: usize,
}

/// A point of the surface: squared distance, place, triangle and what it lies on there.
type Nearest = (f64, DVec3, usize, Feature);

/// What a particle found of an obstacle when it last looked.
#[derive(Debug, Clone, Default)]
pub(crate) struct Seen {
    /// Where it was then, and the nearest triangle.
    last: DVec3,
    nearest: usize,
    /// All triangles that can be the nearest within [`Obstacle::stay`] of `from`, or none yet.
    around: Vec<usize>,
    from: DVec3,
}

/// A closed mesh that particles stay outside of.
#[derive(Debug, Clone)]
pub(crate) struct Obstacle {
    verts: Vec<DVec3>,
    tris: Vec<[usize; 3]>,
    face_normal: Vec<DVec3>,
    /// For each triangle, of its edges from corner `k` to corner `k + 1`.
    edge_normals: Vec<[DVec3; 3]>,
    vertex_normal: Vec<DVec3>,
    order: Vec<usize>,
    nodes: Vec<Node>,
    min: DVec3,
    max: DVec3,
    /// How far a particle can move before it looks for the triangles around it again.
    stay: f64,
    /// How far off a distance worked out from the corners' coordinates can be.
    rounding: f64,
}

fn invalid(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

fn box_distance_sq(p: DVec3, min: DVec3, max: DVec3) -> f64 {
    let d = (min - p).max(DVec3::ZERO).max(p - max);
    d.length_squared()
}

/// How far `p` is from triangle `abc`.
pub(crate) fn distance_to_triangle(p: DVec3, [a, b, c]: [DVec3; 3]) -> f64 {
    closest_on_triangle(p, a, b, c).0.distance(p)
}

/// Closest point on triangle `abc` to `p`, and which feature it lies on (Ericson, Real-Time
/// Collision Detection, 5.1.5). Handing its result over in memory takes as long as finding it, so
/// it has to be inlined.
#[inline(always)]
fn closest_on_triangle(p: DVec3, a: DVec3, b: DVec3, c: DVec3) -> (DVec3, Feature) {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a, Feature::Vertex(0));
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return (b, Feature::Vertex(1));
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (a + ab * v, Feature::Edge(0));
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return (c, Feature::Vertex(2));
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (a + ac * w, Feature::Edge(2));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (b + (c - b) * w, Feature::Edge(1));
    }
    let denom = va + vb + vc;
    if denom.abs() <= 0.0 || denom.is_nan() {
        // Degenerate (zero-area) triangle: fall back to its first corner.
        return (a, Feature::Vertex(0));
    }
    let v = vb / denom;
    let w = vc / denom;
    (a + ab * v + ac * w, Feature::Face)
}

impl Obstacle {
    /// Build an obstacle from a triangle mesh, welding vertices closer than `weld`.
    pub(crate) fn new(vertices: &[DVec3], faces: &[[u32; 3]], weld: f64, what: &str) -> Result<Self> {
        let mut index = NodeIndex::new(weld);
        let ids: Vec<usize> = vertices.iter().map(|&p| index.insert(p)).collect();
        let verts = index.nodes;
        let mut tris = Vec::with_capacity(faces.len());
        for f in faces {
            let t = [ids[f[0] as usize], ids[f[1] as usize], ids[f[2] as usize]];
            if t[0] != t[1] && t[1] != t[2] && t[2] != t[0] {
                tris.push(t);
            }
        }
        if tris.is_empty() {
            return Err(invalid(format!("{what} has no faces")));
        }
        // Closed and consistently oriented: every directed edge once, and its reverse once.
        let mut directed: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        for t in &tris {
            for k in 0..3 {
                *directed.entry((t[k], t[(k + 1) % 3])).or_default() += 1;
            }
        }
        for (&(a, b), &n) in &directed {
            if n != 1 || directed.get(&(b, a)) != Some(&1) {
                return Err(invalid(format!(
                    "{what} must be a closed mesh with consistently oriented faces (every edge shared by exactly two faces, in opposite directions); edge at ({:.4}, {:.4}, {:.4}) is not",
                    verts[a].x, verts[a].y, verts[a].z
                )));
            }
        }
        let volume: f64 = tris.iter().map(|t| verts[t[0]].dot(verts[t[1]].cross(verts[t[2]]))).sum::<f64>() / 6.0;
        if volume.abs() <= 0.0 || volume.is_nan() {
            return Err(invalid(format!("{what} encloses no volume")));
        }
        if volume < 0.0 {
            for t in &mut tris {
                t.swap(1, 2);
            }
        }
        let face_normal: Vec<DVec3> = tris
            .iter()
            .map(|t| (verts[t[1]] - verts[t[0]]).cross(verts[t[2]] - verts[t[0]]).normalize_or_zero())
            .collect();
        let mut edge_normal: HashMap<(usize, usize), DVec3> = HashMap::new();
        let mut vertex_normal = vec![DVec3::ZERO; verts.len()];
        for (t, &n) in tris.iter().zip(&face_normal) {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *edge_normal.entry((a.min(b), a.max(b))).or_default() += n;
                let (prev, next) = (verts[t[(k + 2) % 3]], verts[t[(k + 1) % 3]]);
                let angle = (prev - verts[a]).angle_between(next - verts[a]);
                if angle.is_finite() {
                    vertex_normal[a] += n * angle;
                }
            }
        }
        let edge_normals = tris
            .iter()
            .map(|t| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])].map(|(a, b)| edge_normal[&(a.min(b), a.max(b))]))
            .collect();
        let min = verts.iter().copied().fold(DVec3::INFINITY, DVec3::min);
        let max = verts.iter().copied().fold(DVec3::NEG_INFINITY, DVec3::max);
        // A tenth of a middling edge.
        let area: f64 = tris.iter().map(|t| (verts[t[1]] - verts[t[0]]).cross(verts[t[2]] - verts[t[0]]).length()).sum();
        let mut obstacle = Self {
            stay: 0.1 * (area / tris.len() as f64).sqrt(),
            min,
            max,
            rounding: ROUNDING * min.abs().max(max.abs()).max_element(),
            verts,
            face_normal,
            edge_normals,
            vertex_normal,
            order: (0..tris.len()).collect(),
            tris,
            nodes: Vec::new(),
        };
        obstacle.build();
        Ok(obstacle)
    }

    fn tri_bounds(&self, t: usize) -> (DVec3, DVec3) {
        let [a, b, c] = self.tris[t].map(|i| self.verts[i]);
        (a.min(b).min(c), a.max(b).max(c))
    }

    fn build(&mut self) {
        self.nodes.push(Node { min: self.min, max: self.max, first: 0, count: self.order.len() });
        let mut stack = vec![0usize];
        while let Some(ni) = stack.pop() {
            let Node { first, count, .. } = self.nodes[ni];
            if count <= LEAF_SIZE {
                continue;
            }
            // Split at the median centroid along the longest axis of the centroids' box.
            let slice = &mut self.order[first..first + count];
            let centroid = |t: usize, tris: &[[usize; 3]], verts: &[DVec3]| {
                (verts[tris[t][0]] + verts[tris[t][1]] + verts[tris[t][2]]) / 3.0
            };
            let (mut cmin, mut cmax) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
            for &t in slice.iter() {
                let c = centroid(t, &self.tris, &self.verts);
                cmin = cmin.min(c);
                cmax = cmax.max(c);
            }
            let ext = cmax - cmin;
            let axis = if ext.x >= ext.y && ext.x >= ext.z { 0 } else if ext.y >= ext.z { 1 } else { 2 };
            let mid = count / 2;
            let (tris, verts) = (&self.tris, &self.verts);
            slice.select_nth_unstable_by(mid, |&p, &q| {
                centroid(p, tris, verts)[axis].total_cmp(&centroid(q, tris, verts)[axis])
            });
            let child = self.nodes.len();
            for (start, n) in [(first, mid), (first + mid, count - mid)] {
                let (mut min, mut max) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
                for &t in &self.order[start..start + n] {
                    let (a, b) = self.tri_bounds(t);
                    min = min.min(a);
                    max = max.max(b);
                }
                self.nodes.push(Node { min, max, first: start, count: n });
            }
            self.nodes[ni].first = child;
            self.nodes[ni].count = 0;
            stack.push(child);
            stack.push(child + 1);
        }
    }

    /// Number of triangles after welding.
    #[cfg(test)]
    pub(crate) fn triangle_count(&self) -> usize {
        self.tris.len()
    }

    /// Angle-weighted pseudonormal of a feature of triangle `t`.
    fn normal(&self, t: usize, feature: Feature) -> DVec3 {
        match feature {
            Feature::Face => self.face_normal[t],
            Feature::Edge(k) => self.edge_normals[t][k],
            Feature::Vertex(k) => self.vertex_normal[self.tris[t][k]],
        }
    }

    #[inline(always)]
    fn closest_on(&self, t: usize, p: DVec3) -> (DVec3, Feature) {
        let [a, b, c] = self.tris[t].map(|i| self.verts[i]);
        closest_on_triangle(p, a, b, c)
    }

    /// The point of the surface closest to `p`: its squared distance, itself, its triangle and
    /// what it lies on there.
    fn nearest(&self, p: DVec3, seen: &mut Seen, work: &mut u64) -> Nearest {
        let rounding = 2.0 * (self.rounding + ROUNDING * p.abs().max_element());
        if !seen.around.is_empty() && p.distance(seen.from) < self.stay {
            *work += seen.around.len() as u64;
            if let Some(found) = self.nearest_of(&seen.around, p, rounding) {
                return found;
            }
        } else {
            seen.around.clear();
        }
        // Nothing further away than the last one can be the nearest. It isn't taken for the best
        // so far, as of several at the same distance the first in the tree counts.
        let limit = (self.closest_on(seen.nearest, p).0.distance(p) + rounding).powi(2);
        let mut best = (f64::INFINITY, DVec3::ZERO, 0usize, Feature::Face);
        self.search(p, limit, work, |t, best_yet| {
            let (q, f) = self.closest_on(t, p);
            let d = p.distance_squared(q);
            if d < best.0 {
                best = (d, q, t, f);
                *best_yet = d;
            }
        });
        // A particle that hardly moves stays near the same few triangles.
        if seen.around.is_empty() && p.distance(seen.last) < 0.1 * self.stay {
            let limit = (best.0.sqrt() + 2.0 * self.stay + 4.0 * rounding).powi(2);
            self.search(p, limit, work, |t, _| {
                if self.closest_on(t, p).0.distance_squared(p) <= limit {
                    seen.around.push(t);
                }
            });
            seen.from = p;
        }
        seen.last = p;
        seen.nearest = best.2;
        best
    }

    /// The same from a few triangles that hold the nearest one, or `None` if it is so close to
    /// call between two that the order of the tree decides.
    fn nearest_of(&self, tris: &[usize], p: DVec3, rounding: f64) -> Option<Nearest> {
        let mut best = (f64::INFINITY, DVec3::ZERO, 0usize, Feature::Face);
        let mut rival = f64::INFINITY;
        for &t in tris {
            let (q, f) = self.closest_on(t, p);
            let d = p.distance_squared(q);
            let (near, far) = if d < best.0 { (d, best.0) } else { (best.0, d) };
            if far < rival && far <= (near.sqrt() + rounding).powi(2) && (q != best.1 || self.normal(t, f) != self.normal(best.2, best.3)) {
                rival = far;
            }
            if d < best.0 {
                best = (d, q, t, f);
            }
        }
        (rival > (best.0.sqrt() + rounding).powi(2)).then_some(best)
    }

    /// Goes through the triangles in boxes no further from `p` than the root of `limit`, nearer
    /// ones first, skipping boxes that aren't nearer than the best yet, which `visit` lowers.
    fn search(&self, p: DVec3, limit: f64, work: &mut u64, mut visit: impl FnMut(usize, &mut f64)) {
        let mut best = f64::INFINITY;
        let mut waiting = [(0.0, 0usize); MOST_WAITING];
        let mut count = 1;
        while count > 0 {
            count -= 1;
            let (distance, ni) = waiting[count];
            if distance >= best {
                continue;
            }
            *work += 1;
            let node = &self.nodes[ni];
            if node.count > 0 {
                for &t in &self.order[node.first..node.first + node.count] {
                    *work += 1;
                    visit(t, &mut best);
                }
                continue;
            }
            // Visit the nearer child first so the far one is more often pruned.
            let child = |i: usize| (box_distance_sq(p, self.nodes[i].min, self.nodes[i].max), i);
            let (l, r) = (child(node.first), child(node.first + 1));
            let (near, far) = if l.0 <= r.0 { (l, r) } else { (r, l) };
            for next in [far, near] {
                if next.0 < best && next.0 <= limit {
                    waiting[count] = next;
                    count += 1;
                }
            }
        }
    }

    /// Where a particle at `p` should go to sit outside the obstacle with at least `clearance`
    /// to its surface, or `None` if it already does. Also returns the work done (tree nodes and
    /// triangles visited) and how far the particle can move before it could need pushing (0
    /// when it is pushed).
    ///
    /// `seen` is what was found for this particle before, or nothing yet. It saves work, and never
    /// changes what comes out.
    pub(crate) fn push_out(&self, p: DVec3, clearance: f64, seen: &mut Seen) -> (Option<DVec3>, u64, f64) {
        let to_box = box_distance_sq(p, self.min, self.max).sqrt();
        if to_box > clearance {
            return (None, 1, to_box - clearance);
        }
        let mut work = 0u64;
        let (d2, q, t, feature) = self.nearest(p, seen, &mut work);
        let pseudo = self.normal(t, feature);
        let to_p = p - q;
        let inside = to_p.dot(pseudo) < 0.0;
        let dist = d2.sqrt();
        let fallback = pseudo.normalize_or_zero();
        let outward = if dist > 0.0 {
            if inside { -to_p / dist } else { to_p / dist }
        } else {
            fallback
        };
        if outward == DVec3::ZERO {
            return (None, work, 0.0);
        }
        if inside || dist < clearance {
            (Some(q + outward * clearance), work, 0.0)
        } else {
            (None, work, dist - clearance)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube(flip: bool) -> (Vec<DVec3>, Vec<[u32; 3]>) {
        // Unit cube [0, 1]^3, outward faces.
        let v: Vec<DVec3> = (0..8)
            .map(|i| DVec3::new((i & 1) as f64, ((i >> 1) & 1) as f64, ((i >> 2) & 1) as f64))
            .collect();
        let quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
        let mut f = Vec::new();
        for q in quads {
            f.push([q[0], q[1], q[2]]);
            f.push([q[0], q[2], q[3]]);
        }
        if flip {
            for t in &mut f {
                t.swap(1, 2);
            }
        }
        (v, f)
    }

    #[test]
    fn points_inside_a_cube_are_pushed_to_the_nearest_face_plus_clearance() {
        for flip in [false, true] {
            let (v, f) = cube(flip);
            let o = Obstacle::new(&v, &f, 1e-9, "obstacle 0").unwrap();
            assert_eq!(o.triangle_count(), 12);
            let (t, _, _) = o.push_out(DVec3::new(0.5, 0.5, 0.9), 0.1, &mut Seen::default());
            assert!((t.unwrap() - DVec3::new(0.5, 0.5, 1.1)).length() < 1e-12, "{t:?}");
            let (t, _, _) = o.push_out(DVec3::new(0.1, 0.5, 0.5), 0.0, &mut Seen::default());
            assert!((t.unwrap() - DVec3::new(0.0, 0.5, 0.5)).length() < 1e-12);
            // Outside but within clearance of an edge: pushed out along the diagonal.
            let (t, _, _) = o.push_out(DVec3::new(1.05, 0.5, 1.05), 0.2, &mut Seen::default());
            let t = t.unwrap();
            assert!(((t - DVec3::new(1.0, 0.5, 1.0)).length() - 0.2).abs() < 1e-12);
            // Far outside: untouched; also outside near a corner beyond clearance.
            assert!(o.push_out(DVec3::new(3.0, 0.5, 0.5), 0.1, &mut Seen::default()).0.is_none());
            assert!(o.push_out(DVec3::new(1.2, 1.2, 1.2), 0.1, &mut Seen::default()).0.is_none());
        }
    }

    #[test]
    fn open_or_inconsistent_meshes_are_refused() {
        let (v, mut f) = cube(false);
        f.pop();
        assert!(Obstacle::new(&v, &f, 1e-9, "obstacle 0").unwrap_err().to_string().contains("closed mesh"));
        let (v, mut f) = cube(false);
        f[0].swap(1, 2);
        assert!(Obstacle::new(&v, &f, 1e-9, "obstacle 0").is_err());
    }

    #[test]
    fn a_fine_sphere_keeps_points_at_its_radius_plus_clearance() {
        let m = crate::geometry::Mesh::sphere(DVec3::ZERO, 1.0, 32, 16).unwrap();
        let o = Obstacle::new(m.vertices(), m.faces(), 1e-9, "obstacle 0").unwrap();
        for p in [DVec3::new(0.3, 0.2, 0.1), DVec3::new(0.0, 0.0, 0.95), DVec3::new(-0.7, 0.1, -0.5)] {
            let t = o.push_out(p, 0.05, &mut Seen::default()).0.unwrap();
            assert!((t.length() - 1.05).abs() < 0.02, "{t:?}");
        }
        assert!(o.push_out(DVec3::new(0.0, 0.0, 1.2), 0.05, &mut Seen::default()).0.is_none());
    }

    #[test]
    fn what_a_particle_has_seen_never_changes_what_it_finds() {
        use crate::geometry::Mesh;
        let ball = |centre, rings| Mesh::sphere(centre, 1.0, 2 * rings, rings).unwrap();
        // Far from the origin too, where triangles beside each other are hard to tell apart.
        for m in [
            ball(DVec3::ZERO, 12),
            ball(DVec3::new(1e5, -3e5, 2e4), 12),
            ball(DVec3::ZERO, 4),
            Mesh::box_centered(DVec3::ONE, DVec3::splat(2.0)).unwrap(),
        ] {
            let o = Obstacle::new(m.vertices(), m.faces(), 1e-9, "obstacle 0").unwrap();
            let (mut with, mut without) = (0, 0);
            for walk in 0..600 {
                // Places all over the sphere of directions, one after the other.
                let direction = |k: usize| {
                    let z = ((walk * 100 + k) as f64 * 0.7548776662).fract() * 2.0 - 1.0;
                    let (s, c) = ((walk * 100 + k) as f64 * 2.399963).sin_cos();
                    DVec3::new(s, c, 0.0) * (1.0 - z * z).sqrt() + DVec3::Z * z
                };
                // On an edge and above it, or about the middle, as far from one side as another.
                let edge = m.faces()[walk % m.faces().len()].map(|i| m.vertices()[i as usize]);
                let from = edge[0].lerp(edge[1], direction(0).z.abs()) + direction(1) * (walk % 3) as f64 * 0.02;
                let from = if walk % 4 == 3 { (o.min + o.max) * 0.5 + DVec3::X * 0.75 * o.stay } else { from };
                let mut seen = Seen::default();
                for k in 0..40 {
                    // First it stays, then it goes as far as what it has seen holds, and at last on.
                    let by = o.stay * match k { 0..4 => 0.0, 4..12 => 0.3, 12..30 => 0.999, _ => 2.5 };
                    let p = from + direction(k) * by;
                    let found = o.push_out(p, 0.05, &mut seen);
                    let fresh = o.push_out(p, 0.05, &mut Seen::default());
                    assert_eq!((found.0, found.2), (fresh.0, fresh.2), "walk {walk}, step {k}");
                    with += found.1;
                    without += fresh.1;
                }
            }
            assert!(with < without, "{with} {without}");
        }
    }
}
