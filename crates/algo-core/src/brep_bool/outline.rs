//! Finding faces whose outline crosses itself.
//!
//! A boolean finds where faces cross on meshes. Where a cut passes a corner by less than the
//! meshes are off, they can show it on the wrong side: the cut then ends on an edge it never
//! reaches, and the outline of the face crosses itself there by a hair. Such a solid still
//! meshes without gaps, but the next boolean through that place can't be solved.
//! [`crosses_itself`] tells, so that the boolean can be solved again on finer meshes.
//!
//! An outline can also run along itself, where a cut and an edge that lie on each other were taken
//! for two: out and back in a tail without width, or through a neck without width between two
//! parts of the face. [`runs_along_itself`] finds those.

use std::collections::HashMap;

use truck_modeling::{
    BoundedCurve, Curve, InnerSpace, MetricSpace, ParameterDivision1D, Point3, Solid, Vector3,
};
use truck_topology::EdgeID;

type Box3 = [Point3; 2];

fn around(points: &[Point3], reach: f64) -> Box3 {
    let pick = |f: fn(f64, f64) -> f64, by: f64| {
        let axis = |k: usize| points.iter().map(|p| p[k]).reduce(f).unwrap_or(0.0) + by;
        Point3::new(axis(0), axis(1), axis(2))
    };
    [pick(f64::min, -reach), pick(f64::max, reach)]
}

fn meet(a: &Box3, b: &Box3) -> bool {
    (0..3).all(|k| a[0][k] <= b[1][k] && b[0][k] <= a[1][k])
}

/// How many pieces of a line share a box. The edges of large solids have tens of thousands of
/// pieces, too many to try each with each.
const RUN: usize = 32;

/// An edge as a line through points, with a box around each of its pieces, each run of [`RUN`]
/// pieces, and all of it.
struct Line {
    points: Vec<Point3>,
    pieces: Vec<Box3>,
    runs: Vec<Box3>,
    whole: Box3,
}

impl Line {
    fn new(curve: &Curve, off: f64) -> Self {
        let points = match curve {
            Curve::Line(line) => vec![line.0, line.1],
            _ => curve.parameter_division(curve.range_tuple(), off).1,
        };
        Self::through(points, off)
    }

    fn through(points: Vec<Point3>, off: f64) -> Self {
        let pieces: Vec<_> = points.windows(2).map(|piece| around(piece, off)).collect();
        let corners = |run: &[Box3]| around(run.as_flattened(), 0.0);
        let runs = pieces.chunks(RUN).map(corners).collect();
        let whole = around(&points, off);
        Self {
            points,
            pieces,
            runs,
            whole,
        }
    }

    /// The pieces of the line whose boxes meet a box.
    fn pieces_in<'a>(&'a self, place: &'a Box3) -> impl Iterator<Item = usize> + 'a {
        let runs = self
            .runs
            .iter()
            .enumerate()
            .filter(|(_, run)| meet(run, place));
        let within = |r: usize| r * RUN..self.pieces.len().min((r + 1) * RUN);
        runs.flat_map(move |(r, _)| within(r))
            .filter(|k| meet(&self.pieces[*k], place))
    }

    /// The way from the nearest place on the line to a point, and the line's direction there.
    fn nearest(&self, p: Point3) -> (Vector3, Vector3) {
        let to = |piece: &[Point3]| {
            let (along, to) = (piece[1] - piece[0], p - piece[0]);
            let part = to.dot(along) / along.magnitude2().max(f64::MIN_POSITIVE);
            (to - along * part.clamp(0.0, 1.0), along)
        };
        let ways = self.points.windows(2).map(to);
        let near = ways.min_by(|a, b| a.0.magnitude2().total_cmp(&b.0.magnitude2()));
        near.unwrap_or((Vector3::new(f64::INFINITY, 0.0, 0.0), Vector3::unit_x()))
    }

    /// The side of `other` a walk from `start` over `points` comes to: where it is first further
    /// than `clear` from it, the normal of the way there and the other's direction.
    fn side(
        start: Point3,
        points: impl Iterator<Item = Point3>,
        other: &Line,
        clear: f64,
    ) -> Option<Vector3> {
        let (mut at, mut step) = (start, clear);
        for next in points {
            loop {
                let left = at.distance(next);
                at = if left > step {
                    at + (next - at) * (step / left)
                } else {
                    next
                };
                let (way, along) = other.nearest(at);
                if way.magnitude() > clear {
                    return Some(way.cross(along));
                }
                if left <= step {
                    break;
                }
                step *= 1.5;
            }
        }
        None
    }

    /// Whether all of the line is within `clear` of `other`.
    fn runs_along(&self, other: &Line, clear: f64) -> bool {
        let middles = self.points.windows(2).map(|p| p[0] + (p[1] - p[0]) * 0.5);
        let mut points = self.points.iter().copied().chain(middles);
        points.all(|p| other.nearest(p).0.magnitude() <= clear)
    }

    /// Whether the line runs from one side of `other` to the other side at `place` on piece `k`.
    fn runs_past(&self, k: usize, place: Point3, other: &Line, clear: f64) -> bool {
        let back = self.points[..=k].iter().rev().copied();
        let on = self.points[k + 1..].iter().copied();
        let sides = [
            Self::side(place, back, other, clear),
            Self::side(place, on, other, clear),
        ];
        matches!(sides, [Some(a), Some(b)] if a.dot(b) < 0.0)
    }
}

/// Where two pieces of lines meet, seen along the normal they span.
fn meeting(a: &[Point3], b: &[Point3], gap: f64) -> Option<Point3> {
    let (u, v, w) = (a[1] - a[0], b[1] - b[0], b[0] - a[0]);
    let normal = u.cross(v);
    let square = normal.magnitude2();
    // Pieces side by side meet nowhere in particular.
    if square <= 1e-12 * u.magnitude2() * v.magnitude2()
        || w.dot(normal).abs() > gap * square.sqrt()
    {
        return None;
    }
    let (s, t) = (
        w.cross(v).dot(normal) / square,
        w.cross(u).dot(normal) / square,
    );
    let within = (0.0..=1.0).contains(&s) && (0.0..=1.0).contains(&t);
    within.then(|| a[0] + u * s)
}

/// Whether the outline of one of the faces runs past itself by more than `clear`. Edges that only
/// touch, as a cut does the rim of a rod it just reaches, don't count.
pub(crate) fn crosses_itself(solid: &Solid, clear: f64) -> bool {
    // The points of a curve are joined by lines this far off it at most.
    let off = clear / 3.0;
    any_pair(solid, off, |a, b| cross(a, b, clear, off))
}

/// Whether `found` is true for two edges of the same face, as lines that keep within `off` of them.
fn any_pair(solid: &Solid, off: f64, found: impl Fn(&Line, &Line) -> bool) -> bool {
    let mut lines: HashMap<EdgeID<Curve>, Line> = HashMap::new();
    solid.face_iter().any(|face| {
        let edges: Vec<_> = face.edge_iter().collect();
        for edge in &edges {
            lines
                .entry(edge.id())
                .or_insert_with(|| Line::new(&edge.curve(), off));
        }
        let pairs = edges
            .iter()
            .enumerate()
            .flat_map(|(i, a)| edges[..i].iter().map(move |b| (a.id(), b.id())));
        pairs
            .filter(|(a, b)| a != b)
            .any(|(a, b)| found(&lines[&a], &lines[&b]))
    })
}

/// Whether the outline of one of the faces runs along itself: all of an edge is within `clear` of
/// another.
pub(crate) fn runs_along_itself(solid: &Solid, clear: f64) -> bool {
    any_pair(solid, clear / 3.0, |a, b| {
        meet(&a.whole, &b.whole) && (a.runs_along(b, clear) || b.runs_along(a, clear))
    })
}

/// Whether two edges of a face run past each other by more than `clear`.
fn cross(a: &Line, b: &Line, clear: f64, off: f64) -> bool {
    if !meet(&a.whole, &b.whole) {
        return false;
    }
    a.pieces_in(&b.whole).any(|j| {
        b.pieces_in(&a.pieces[j]).any(|k| {
            meeting(&a.points[j..j + 2], &b.points[k..k + 2], 2.0 * off).is_some_and(|place| {
                a.runs_past(j, place, b, clear) && b.runs_past(k, place, a, clear)
            })
        })
    })
}

#[cfg(test)]
mod tests {
    use glam::DVec3;

    use truck_modeling::Point3;

    use super::{Line, cross, crosses_itself};
    use crate::brep::Brep;
    use crate::geometry::Polyline;

    /// A cone cut off at the top, or not, with its middle at the origin.
    fn cone(bottom: f64, top: f64, height: f64) -> Brep {
        let at = |r: f64, z: f64| DVec3::new(r, 0.0, z * height);
        let mut side = vec![at(0.0, -0.5), at(bottom, -0.5)];
        if top > 0.0 {
            side.push(at(top, 0.5));
        }
        side.push(at(0.0, 0.5));
        let side = Polyline::new(side, true).unwrap();
        Brep::revolve_curve(&side, DVec3::ZERO, DVec3::Z, 360.0).unwrap()
    }

    fn lying(cone: Brep, at: DVec3) -> Brep {
        let lying = cone.rotate_axis(DVec3::ZERO, DVec3::X, 90.0).unwrap();
        lying.translate(at).unwrap()
    }

    /// The drill leaves the cone a hair beside the edge of its flat top, on the other side of it
    /// than the meshes showed. Nearly every flat cut through the result then failed with
    /// "unclosed slit".
    #[test]
    fn a_cut_that_passes_close_to_an_edge_leaves_a_solid_that_can_be_cut_again() {
        let body = cone(0.75, 0.375, 0.5)
            .translate(DVec3::new(0.0, -0.5, 1.0))
            .unwrap();
        let drill = lying(cone(0.75, 0.0, 2.0), DVec3::new(0.0, -1.0, 0.5));
        let left = body.difference(&drill, 0.01).unwrap();
        assert!(!crosses_itself(left.solid(), 3e-4));

        let volume = |solid: &Brep| crate::finish::measure(solid, None).unwrap().volume;
        let whole = volume(&left);
        for (axis, at) in [(DVec3::Z, 1.0), (DVec3::Y, -0.8), (DVec3::X, -0.2)] {
            let side = |way: f64| {
                let block = Brep::box_centered(axis * (at + 2.0 * way), DVec3::splat(4.0)).unwrap();
                volume(&left.difference(&block, 0.01).unwrap())
            };
            let parts = side(1.0) + side(-1.0);
            assert!(
                (parts - whole).abs() < 1e-4,
                "{axis} at {at}: {parts} for {whole}"
            );
        }
    }

    /// Edges that part from each other, however slowly, or carry on from each other, don't.
    #[test]
    fn an_edge_that_lies_on_another_runs_along_it() {
        let line = |points: &[[f64; 3]]| {
            let points = points.iter().map(|p| Point3::from(*p)).collect();
            Line::through(points, 1e-4)
        };
        let long = line(&[[-1.0, 0.0, 0.0], [1.0, 0.0, 0.0]]);
        let inside = line(&[[0.5, 0.0, 0.0], [-0.5, 0.0, 0.0]]);
        let at_the_end = line(&[[0.5, 0.0, 0.0], [1.0, 1e-5, 0.0]]);
        assert!(inside.runs_along(&long, 3e-4) && !long.runs_along(&inside, 3e-4));
        assert!(at_the_end.runs_along(&long, 3e-4));

        let further = line(&[[1.0, 0.0, 0.0], [2.0, 0.0, 0.0]]);
        let parting = line(&[[1.0, 0.0, 0.0], [0.5, 1e-3, 0.0]]);
        let bowed = line(&[[1.0, 0.0, 0.0], [0.0, 1e-3, 0.0], [-1.0, 0.0, 0.0]]);
        for other in [further, parting, bowed] {
            assert!(!other.runs_along(&long, 3e-4) && !long.runs_along(&other, 3e-4));
        }
    }

    /// An edge with a corner in it that pokes past a straight one, or only as far as rounding or
    /// the lines that stand for its curve take it, which is no fault.
    #[test]
    fn edges_that_touch_do_not_cross() {
        let line = |points: &[[f64; 3]]| {
            let points = points.iter().map(|p| Point3::from(*p)).collect();
            Line::through(points, 1e-4)
        };
        let straight = line(&[[-1.0, 0.0, 0.0], [1.0, 0.0, 0.0]]);
        for (past, crosses) in [(1e-3, true), (1e-4, false), (0.0, false), (-1e-3, false)] {
            let bent = line(&[[-1.0, 1.0, 0.0], [0.1, -past, 0.0], [1.0, 1.0, 0.0]]);
            assert_eq!(cross(&straight, &bent, 3e-4, 1e-4), crosses, "{past}");
            assert_eq!(cross(&bent, &straight, 3e-4, 1e-4), crosses, "{past}");
        }
    }
}
