//! One part made ready for checking: its triangles with the points at one place joined, a search
//! tree over them, and whether they close into a solid.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use glam::DVec3;

use super::triangles::Flat;
use crate::geometry::Mesh;
use crate::lattice::{Solid, Welder, closest_point_on_triangle, open_edges_are_seams};

pub(super) type Triangle = [DVec3; 3];

/// Points of a mesh this part of the tolerance apart are one point, so that the hairline gaps
/// many files have don't leave a part open.
const WELD: f64 = 0.01;
/// A closed surface with less room inside than this part of the tolerance (its volume over its
/// area) is a sheet, with nothing inside to reach into.
const SHEET: f64 = 1e-3;

/// A piece of a part that hangs together.
pub(super) struct Body {
    pub(super) low: DVec3,
    pub(super) high: DVec3,
    /// A corner of it.
    pub(super) corner: DVec3,
    /// Its largest triangle, by its place in [`Shape::solid`].
    pub(super) largest: usize,
}

pub(super) struct Shape {
    pub(super) solid: Solid,
    /// Whether the surface encloses a volume, so that points can be inside it.
    pub(super) closed: bool,
    /// About how thick its walls are: twice the volume over the surface, for a closed one.
    pub(super) thickness: f64,
    /// The triangles' corners, each once.
    pub(super) corners: Vec<DVec3>,
    pub(super) bodies: Vec<Body>,
}

/// The place on a shape's surface nearest to a point.
#[derive(Clone, Copy)]
pub(super) struct Nearest {
    pub(super) distance: f64,
    pub(super) triangle: usize,
}

/// A number to order a heap by; never NaN.
#[derive(Clone, Copy, PartialEq)]
pub(super) struct Key(pub(super) f64);

impl Eq for Key {}

impl PartialOrd for Key {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Key {
    fn cmp(&self, other: &Self) -> Ordering {
        self.0.total_cmp(&other.0)
    }
}

pub(super) fn box_gap((low_a, high_a): (DVec3, DVec3), (low_b, high_b): (DVec3, DVec3)) -> f64 {
    (low_a - high_b)
        .max(low_b - high_a)
        .max(DVec3::ZERO)
        .length()
}

pub(super) fn bounds(points: &[DVec3]) -> (DVec3, DVec3) {
    points
        .iter()
        .fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(l, h), &p| {
            (l.min(p), h.max(p))
        })
}

/// The group each of `n` things is in, by the first thing of the group.
struct Groups(Vec<u32>);

impl Groups {
    fn of(&mut self, mut i: u32) -> u32 {
        while self.0[i as usize] != i {
            self.0[i as usize] = self.0[self.0[i as usize] as usize];
            i = self.0[i as usize];
        }
        i
    }

    fn join(&mut self, a: u32, b: u32) {
        let (a, b) = (self.of(a), self.of(b));
        self.0[a.max(b) as usize] = a.min(b);
    }
}

/// How often each edge is run along, from its lower to its higher point and back.
fn edge_uses(faces: &[[u32; 3]]) -> HashMap<(u32, u32), [u32; 2]> {
    let mut uses = HashMap::with_capacity(faces.len() * 3 / 2);
    for f in faces {
        for (a, b) in [(f[0], f[1]), (f[1], f[2]), (f[2], f[0])] {
            uses.entry((a.min(b), a.max(b))).or_insert([0; 2])[usize::from(a > b)] += 1;
        }
    }
    uses
}

/// Turn faces over until neighbours agree which side is out, going from face to face over the
/// edges that just two of them share.
fn agree(faces: &mut [[u32; 3]]) {
    let mut beside: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    let edges = |f: [u32; 3]| [(f[0], f[1]), (f[1], f[2]), (f[2], f[0])];
    for (i, &f) in faces.iter().enumerate() {
        for (a, b) in edges(f) {
            beside.entry((a.min(b), a.max(b))).or_default().push(i);
        }
    }
    let mut seen = vec![false; faces.len()];
    for first in 0..faces.len() {
        let mut next = vec![first];
        if std::mem::replace(&mut seen[first], true) {
            continue;
        }
        while let Some(i) = next.pop() {
            for (a, b) in edges(faces[i]) {
                let [p, q] = beside[&(a.min(b), a.max(b))][..] else {
                    continue;
                };
                let j = if p == i { q } else { p };
                if std::mem::replace(&mut seen[j], true) {
                    continue;
                }
                if edges(faces[j]).contains(&(a, b)) {
                    faces[j].swap(1, 2);
                }
                next.push(j);
            }
        }
    }
}

/// Whether the faces close: every edge run along as often one way as the other, but for edges
/// that lie along each other where two faces are divided differently.
fn closes(points: &[DVec3], faces: &mut [[u32; 3]]) -> bool {
    let balanced = |faces: &[[u32; 3]]| edge_uses(faces).values().all(|[a, b]| a == b);
    if balanced(faces) {
        return true;
    }
    agree(faces);
    let uses = edge_uses(faces);
    let uneven = uses.values().filter(|[a, b]| a != b);
    uneven.clone().next().is_none()
        || uneven.clone().all(|[a, b]| a + b == 1)
            && Mesh::new(points.to_vec(), faces.to_vec()).is_ok_and(|m| open_edges_are_seams(&m))
}

impl Shape {
    /// `None` for a mesh without any face.
    pub(super) fn new(mesh: &Mesh, tolerance: f64) -> Option<Self> {
        let (low, high) = bounds(mesh.vertices());
        let mut welder = Welder::new((WELD * tolerance).min(1e-4 * low.distance(high)));
        let ids: Vec<u32> = mesh.vertices().iter().map(|&p| welder.insert(p)).collect();
        let points = welder.points;
        let mut faces: Vec<[u32; 3]> = mesh
            .faces()
            .iter()
            .map(|f| f.map(|i| ids[i as usize]))
            .filter(|f| f[0] != f[1] && f[1] != f[2] && f[2] != f[0])
            .collect();
        if faces.is_empty() {
            return None;
        }
        let mut closed = closes(&points, &mut faces);
        // Faces without area close a mesh as others do, but have no nearest point.
        let corners_of = |f: &[u32; 3]| f.map(|i| points[i as usize]);
        faces.retain(|f| Flat::of(&corners_of(f)).is_some());
        if faces.is_empty() {
            return None;
        }

        let mut groups = Groups((0..points.len() as u32).collect());
        for f in &faces {
            groups.join(f[0], f[1]);
            groups.join(f[1], f[2]);
        }
        let triangles: Vec<Triangle> = faces
            .iter()
            .map(|f| f.map(|i| points[i as usize]))
            .collect();
        let area = |t: &Triangle| 0.5 * (t[1] - t[0]).cross(t[2] - t[0]).length();
        let mut bodies: Vec<Body> = Vec::new();
        let mut body_of: HashMap<u32, usize> = HashMap::new();
        for (i, (f, t)) in faces.iter().zip(&triangles).enumerate() {
            let (low, high) = bounds(t);
            let k = *body_of.entry(groups.of(f[0])).or_insert_with(|| {
                bodies.push(Body {
                    low,
                    high,
                    corner: t[0],
                    largest: i,
                });
                bodies.len() - 1
            });
            let body = &mut bodies[k];
            (body.low, body.high) = (body.low.min(low), body.high.max(high));
            if area(t) > area(&triangles[body.largest]) {
                body.largest = i;
            }
        }
        let mut used = vec![false; points.len()];
        faces
            .iter()
            .flatten()
            .for_each(|&i| used[i as usize] = true);
        let corners = points
            .iter()
            .zip(used)
            .filter(|(_, used)| *used)
            .map(|(p, _)| *p)
            .collect();
        let whole: f64 = triangles.iter().map(area).sum();
        let solid = Solid::of_triangles(triangles);
        // Measured from a corner, as far from the origin the sum would lose its digits.
        let o = solid.tris[0][0];
        let volume = solid
            .tris
            .iter()
            .map(|t| (t[0] - o).dot((t[1] - o).cross(t[2] - o)))
            .sum::<f64>()
            / 6.0;
        closed &= volume.abs() > SHEET * tolerance * whole;
        let thickness = if closed {
            2.0 * volume.abs() / whole
        } else {
            f64::INFINITY
        };
        Some(Self {
            solid,
            closed,
            thickness,
            corners,
            bodies,
        })
    }

    pub(super) fn bounds(&self) -> (DVec3, DVec3) {
        (self.solid.bbox_min(), self.solid.bbox_max())
    }

    pub(super) fn nearest(&self, p: DVec3) -> Nearest {
        let s = &self.solid;
        let gap = |n: usize| {
            (s.nodes[n].min - p)
                .max(p - s.nodes[n].max)
                .max(DVec3::ZERO)
                .length_squared()
        };
        let mut best = (f64::INFINITY, 0);
        let mut stack = vec![(gap(0), 0)];
        while let Some((far, n)) = stack.pop() {
            if far >= best.0 {
                continue;
            }
            let node = s.nodes[n];
            let first = node.start as usize;
            if node.count > 0 {
                for &t in &s.order[first..first + node.count as usize] {
                    let [a, b, c] = s.tris[t as usize];
                    let d = closest_point_on_triangle(p, a, b, c).distance_squared(p);
                    if d < best.0 {
                        best = (d, t as usize);
                    }
                }
            } else {
                let (l, r) = ((gap(first), first), (gap(first + 1), first + 1));
                stack.extend(if l.0 <= r.0 { [r, l] } else { [l, r] });
            }
        }
        Nearest {
            distance: best.0.sqrt(),
            triangle: best.1,
        }
    }

    pub(super) fn nearest_point(&self, p: DVec3) -> DVec3 {
        let [a, b, c] = self.solid.tris[self.nearest(p).triangle];
        closest_point_on_triangle(p, a, b, c)
    }

    /// How much of the shape's surface is around a point: 1 inside a closed one, 0 outside, and
    /// something between where a part of the surface is missing (its solid angle over a full one).
    pub(super) fn wound_around(&self, p: DVec3) -> f64 {
        let angle = |t: &Triangle| {
            let [a, b, c] = t.map(|q| q - p);
            let (la, lb, lc) = (a.length(), b.length(), c.length());
            let below = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb;
            2.0 * a.dot(b.cross(c)).atan2(below)
        };
        self.solid.tris.iter().map(angle).sum::<f64>() / (4.0 * std::f64::consts::PI)
    }

    /// How far the shape reaches along `direction` from `from`, looked at only as closely as it takes
    /// to tell that it is no more than `little` or at least `much`.
    pub(super) fn reach(&self, from: DVec3, direction: DVec3, little: f64, much: f64) -> f64 {
        let s = &self.solid;
        let most = |n: usize| {
            let (low, high) = (s.nodes[n].min - from, s.nodes[n].max - from);
            (low * direction).max(high * direction).element_sum()
        };
        let mut best = little;
        let mut heap = BinaryHeap::from([(Key(most(0)), 0)]);
        while let Some((Key(bound), n)) = heap.pop() {
            if bound <= best || best >= much {
                break;
            }
            let node = s.nodes[n];
            let first = node.start as usize;
            if node.count > 0 {
                for &t in &s.order[first..first + node.count as usize] {
                    best = s.tris[t as usize]
                        .iter()
                        .fold(best, |b, &p| b.max((p - from).dot(direction)));
                }
            } else {
                heap.extend([first, first + 1].map(|c| (Key(most(c)), c)));
            }
        }
        best
    }
}
