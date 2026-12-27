//! Keeping apart edges that would mesh as one line.
//!
//! Where a hole only just cuts into a cavity, it opens a window between two short edges that join
//! the same two corners. When both bend by less than the chord tolerance, truck divides neither,
//! and each becomes the straight line between the corners. The window is then a slit with no
//! width: the faces on both sides of it meet along one line, four triangles to it, and the mesh
//! of a sound solid doesn't close until the tolerance is finer than the window.
//!
//! [`parted`] gives such edges a point in their middle, which opens the window at any tolerance.
//!
//! The two sides of a face narrower than the chord tolerance, such as the step where a rod gets a
//! hair thicker, are divided each in its own places. The lines of one side then cut through those
//! of the other, the outline of the face crosses itself, and truck's mesh of it has gaps. Where
//! two edges of a face run that close together, [`parted`] gives each the points of the other.

use std::collections::{HashMap, HashSet};

use truck_modeling::{
    BoundedCurve, Curve, InnerSpace, MetricSpace, ParameterDivision1D, ParameterRange,
    ParametricCurve, Point3, Shell, Surface, Vector3,
};
use truck_topology::EdgeID;

/// Points of an edge closer than this would be welded into one.
const APART: f64 = 1e-5;

/// `shell` with more points on the edges that would mesh as one line at `tol`, and on those whose
/// lines would cross another edge of the same face, or `None` when it has none.
pub(crate) fn parted(
    shell: &Shell,
    tol: f64,
) -> Option<truck_topology::Shell<Point3, Parted, Surface>> {
    let mut seen = HashSet::new();
    let mut divided = HashMap::new();
    let mut between: HashMap<_, Vec<_>> = HashMap::new();
    for edge in shell.edge_iter().filter(|edge| seen.insert(edge.id())) {
        divided.insert(edge.id(), Divided::new(edge.curve(), tol));
        let ends = [edge.absolute_front().id(), edge.absolute_back().id()];
        if ends[0] != ends[1] {
            let turned = between.contains_key(&[ends[1], ends[0]]);
            let ends = if turned { [ends[1], ends[0]] } else { ends };
            between.entry(ends).or_default().push(edge.id());
        }
    }
    let mut more = across_from_others(shell, &divided, tol);
    for mut edges in between.into_values() {
        edges.retain(|edge| divided[edge].places.len() == 2);
        if edges.len() > 1 {
            for edge in edges {
                let Divided { curve, places, .. } = &divided[&edge];
                // A straight edge stays the line that the others now leave.
                if !matches!(curve, Curve::Line(_)) {
                    let middle = 0.5 * (places[0] + places[1]);
                    more.entry(edge).or_default().push(middle);
                }
            }
        }
    }
    if more.is_empty() {
        return None;
    }
    let whole = |curve: &Curve| Parted {
        curve: curve.clone(),
        more: Vec::new(),
    };
    let parted = shell.mapped(|p| *p, whole, Surface::clone);
    for (edge, copy) in shell.edge_iter().zip(parted.edge_iter()) {
        if let Some(more) = more.get(&edge.id()) {
            copy.set_curve(Parted {
                curve: edge.curve(),
                more: more.clone(),
            });
        }
    }
    Some(parted)
}

/// An edge's curve as truck divides it.
struct Divided {
    curve: Curve,
    places: Vec<f64>,
    points: Vec<Point3>,
    /// The corners of a box around the points.
    lo: Point3,
    hi: Point3,
}

impl Divided {
    fn new(curve: Curve, tol: f64) -> Self {
        let (places, points) = curve.parameter_division(curve.range_tuple(), tol);
        let corner = |pick: fn(f64, f64) -> f64| {
            let all = |axis: usize| points.iter().map(|p| p[axis]).reduce(pick).unwrap_or(0.0);
            Point3::new(all(0), all(1), all(2))
        };
        let (lo, hi) = (corner(f64::min), corner(f64::max));
        Self {
            curve,
            places,
            points,
            lo,
            hi,
        }
    }

    /// Whether a point is within `reach` of the box around the points.
    fn is_near(&self, p: Point3, reach: f64) -> bool {
        (0..3).all(|axis| p[axis] > self.lo[axis] - reach && p[axis] < self.hi[axis] + reach)
    }

    /// The place on the curve across from `p`, if the line that stands for the curve there is so
    /// far off it that it may run past `p` on the wrong side.
    fn across(&self, p: Point3, tol: f64) -> Option<f64> {
        // Lines are at most the tolerance off, so points further than twice that are clear.
        let reach = 3.0 * tol;
        if matches!(self.curve, Curve::Line(_)) || !self.is_near(p, reach) {
            return None;
        }
        let lines = self.points.windows(2).enumerate();
        let near = lines.map(|(k, line)| (from_line(p, line), k));
        let ((_, part), k) = near.min_by(|a, b| a.0.0.total_cmp(&b.0.0))?;
        let ends = [self.places[k], self.places[k + 1]];
        let mut t = ends[0] + (ends[1] - ends[0]) * part;
        for _ in 0..8 {
            let (off, along) = (self.curve.subs(t) - p, self.curve.der(t));
            let slope = along.magnitude2() + off.dot(self.curve.der2(t));
            if slope <= 0.0 {
                break;
            }
            t = (t - off.dot(along) / slope).clamp(ends[0], ends[1]);
        }
        let on_curve = self.curve.subs(t);
        let line = &self.points[k..k + 2];
        let welded = line.iter().any(|end| end.distance(on_curve) < APART);
        let clear = 2.0 * from_line(on_curve, line).0 < on_curve.distance(p);
        (!welded && !clear).then_some(t)
    }
}

/// How far a point is from a line between two others, and how far along the nearest place is.
fn from_line(p: Point3, line: &[Point3]) -> (f64, f64) {
    let (along, to) = (line[1] - line[0], p - line[0]);
    let part = to.dot(along) / along.magnitude2().max(f64::MIN_POSITIVE);
    let part = part.clamp(0.0, 1.0);
    ((to - along * part).magnitude(), part)
}

/// For the edges that run closer to another edge of the same face than their lines are off them,
/// the places across from the other's points.
fn across_from_others(
    shell: &Shell,
    divided: &HashMap<EdgeID<Curve>, Divided>,
    tol: f64,
) -> HashMap<EdgeID<Curve>, Vec<f64>> {
    let mut more: HashMap<_, Vec<f64>> = HashMap::new();
    for face in shell.face_iter() {
        let edges: Vec<_> = face.edge_iter().map(|edge| edge.id()).collect();
        for edge in &edges {
            for other in edges.iter().filter(|other| *other != edge) {
                let points = divided[other].points.iter();
                let places: Vec<f64> = points
                    .filter_map(|p| divided[edge].across(*p, tol))
                    .collect();
                if !places.is_empty() {
                    more.entry(*edge).or_default().extend(places);
                }
            }
        }
    }
    more
}

/// A curve that truck divides in some places more than it would.
#[derive(Clone)]
pub(crate) struct Parted {
    curve: Curve,
    more: Vec<f64>,
}

impl ParametricCurve for Parted {
    type Point = Point3;
    type Vector = Vector3;

    fn subs(&self, t: f64) -> Point3 {
        self.curve.subs(t)
    }

    fn der(&self, t: f64) -> Vector3 {
        self.curve.der(t)
    }

    fn der2(&self, t: f64) -> Vector3 {
        self.curve.der2(t)
    }

    fn parameter_range(&self) -> ParameterRange {
        self.curve.parameter_range()
    }

    fn period(&self) -> Option<f64> {
        self.curve.period()
    }
}

impl BoundedCurve for Parted {}

impl ParameterDivision1D for Parted {
    type Point = Point3;

    fn parameter_division(&self, range: (f64, f64), tol: f64) -> (Vec<f64>, Vec<Point3>) {
        let (mut params, mut points) = self.curve.parameter_division(range, tol);
        for &t in &self.more {
            let k = params.partition_point(|&place| place < t);
            let point = self.curve.subs(t);
            let beside = &points[k.saturating_sub(1)..points.len().min(k + 1)];
            if beside.iter().all(|p| p.distance(point) > APART) {
                params.insert(k, t);
                points.insert(k, point);
            }
        }
        (params, points)
    }
}

#[cfg(test)]
mod tests {
    use glam::DVec3;

    use crate::brep::Brep;
    use crate::finish::measure;

    /// A rod with a collar on its middle, `step` thicker and `aside` off its axis.
    fn collar(radius: f64, step: f64, aside: f64) -> Brep {
        let rod = Brep::cylinder(DVec3::ZERO, radius, 4.0 * radius).unwrap();
        let base = DVec3::new(aside, 0.0, radius);
        let collar = Brep::cylinder(base, radius + step, 2.0 * radius).unwrap();
        rod.union(&collar, 0.01).unwrap()
    }

    #[test]
    fn steps_thinner_than_the_tolerance_mesh_without_gaps() {
        let steps = [(10.0, 0.01, 0.0), (1.0, 0.001, 0.0)];
        for (radius, step, aside) in steps {
            let solid = collar(radius, step, aside);
            let props = measure(&solid, None).unwrap();
            for tol in [0.05, 0.02] {
                let mesh = solid.to_mesh(tol).unwrap();
                let stats = mesh.stats();
                let what = format!("{step} on {radius}, {aside} aside, at {tol}");
                assert!(stats.is_watertight, "{what}: {stats:?}");
                let corners = |f: &[u32; 3]| f.map(|i| mesh.vertices()[i as usize]);
                let parts = mesh.faces().iter().map(corners);
                let volume: f64 = parts.map(|[a, b, c]| a.dot(b.cross(c)) / 6.0).sum();
                let off = props.volume - volume;
                assert!(off > 0.0 && off < tol * props.area, "{what}: {off} missing");
            }
        }
    }

    #[test]
    fn edges_far_apart_keep_their_points() {
        let solid = collar(10.0, 0.5, 0.0);
        for shell in solid.solid().boundaries() {
            assert!(super::parted(shell, 0.05).is_none());
        }
    }
}
