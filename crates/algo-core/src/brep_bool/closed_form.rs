//! Cuts between two faces from the closed form of the curves their surfaces meet in.
//!
//! The meshes of two solids show where they cross well as long as the surfaces cross at a clear
//! angle and nothing meets in one point. Where a rod, a ball and another rod of one radius meet
//! at a corner, all of them touch in the same two points, and the meshes there cross in crumbs
//! that no exact curve belongs to, or miss cuts that end there. The curves themselves are lines
//! and conics though, and a cut can only begin or end where a boundary edge of one face meets
//! the other surface, or where two of the curves cross. So the curves are parted at those points,
//! and every part lies in both faces or outside one of them as a whole.

use std::f64::consts::TAU;

use glam::DVec3;
use truck_modeling::{
    BoundedCurve, Curve, MetricSpace, ParametricCurve, Point3, PolylineCurve,
    SearchNearestParameter, Surface, TOLERANCE,
};
use truck_topology::Face;

use super::analytic::{AnalyticCurve, AnalyticSurface, analytic_ssi_candidates};
use super::divide::FaceDomain;

/// A part of the crossing of two faces.
pub(crate) struct Piece {
    pub(crate) points: PolylineCurve<Point3>,
    /// Whether it runs along a boundary edge of the first and of the second face.
    pub(crate) along: [bool; 2],
}

/// A face with what is asked about it for every face of the other solid.
pub(crate) struct ExactFace {
    surface: AnalyticSurface,
    domain: FaceDomain,
    edges: Vec<Curve>,
}

/// Points nearer to each other than this are one, and a curve no farther from a surface lies on it.
const SAME: f64 = TOLERANCE * 10.0;
/// A curve that comes this close to a surface without crossing it touches it.
const TOUCHING: f64 = TOLERANCE * 0.1;

impl ExactFace {
    pub(crate) fn new(
        face: &Face<Point3, Curve, Surface>,
        surface: AnalyticSurface,
        tol: f64,
    ) -> Option<Self> {
        Some(Self {
            surface,
            // Finer than the meshes: a part beside a round edge has to be told from one beyond it.
            domain: FaceDomain::new(face, tol * 0.01)?,
            edges: face
                .boundaries()
                .iter()
                .flatten()
                .map(|edge| edge.curve())
                .collect(),
        })
    }
}

/// The curves the two surfaces meet in and the points where those cross each other, or `None`
/// where they are not all lines and conics.
fn crossing(a: AnalyticSurface, b: AnalyticSurface) -> Option<(Vec<AnalyticCurve>, Vec<DVec3>)> {
    use AnalyticSurface::{Cone, Cylinder, Plane, Sphere};
    let curves = analytic_ssi_candidates(a, b);
    match (a, b) {
        (Plane { .. }, Plane { .. } | Sphere { .. } | Cylinder { .. })
        | (Sphere { .. } | Cylinder { .. }, Plane { .. })
        | (Sphere { .. }, Sphere { .. }) => Some((curves, Vec::new())),
        // Two cylinders of one radius whose axes cross meet in two ellipses, which cross where
        // the cylinders touch.
        (
            Cylinder {
                axis: a0, radius, ..
            },
            Cylinder { axis: a1, .. },
        ) => {
            let &AnalyticCurve::Conic { center, .. } = curves.first()? else {
                return None;
            };
            let up = a0.cross(a1).try_normalize()? * radius;
            Some((curves, vec![center + up, center - up]))
        }
        (Cone { apex, .. }, _) | (_, Cone { apex, .. }) if curves.len() == 2 => {
            let lines = matches!(curves[0], AnalyticCurve::Line { .. });
            Some((curves, if lines { vec![apex] } else { Vec::new() }))
        }
        _ => (!curves.is_empty()).then_some((curves, Vec::new())),
    }
}

/// Where a curve meets a surface.
enum Meeting {
    /// It lies on it from end to end.
    Lies,
    At(Vec<f64>),
}

/// Where `curve` crosses or touches `surface`.
fn meeting(curve: &Curve, surface: AnalyticSurface) -> Meeting {
    const STEPS: usize = 64;
    let (t0, t1) = curve.range_tuple();
    let at = |i: usize| t0 + (t1 - t0) * i as f64 / STEPS as f64;
    let off = |t: f64| surface.signed_distance(curve.subs(t));
    let offs: Vec<f64> = (0..=STEPS).map(|i| off(at(i))).collect();
    if offs.iter().all(|d| d.abs() <= SAME) {
        return Meeting::Lies;
    }
    let crossed = |mut lo: f64, mut hi: f64| {
        let below = off(lo) < 0.0;
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if (off(mid) < 0.0) == below {
                lo = mid
            } else {
                hi = mid
            }
        }
        0.5 * (lo + hi)
    };
    let mut found = Vec::new();
    found.extend(
        [(t0, offs[0]), (t1, offs[STEPS])]
            .iter()
            .filter(|(_, d)| d.abs() <= TOUCHING)
            .map(|(t, _)| *t),
    );
    for i in 0..STEPS {
        if (offs[i] < 0.0) != (offs[i + 1] < 0.0) {
            found.push(crossed(at(i), at(i + 1)));
        }
    }
    for i in 1..STEPS {
        // Nearest here, without having crossed: it may touch, or cross twice in between.
        let side = if offs[i] < 0.0 { -1.0 } else { 1.0 };
        let [before, here, after] = [offs[i - 1], offs[i], offs[i + 1]].map(|d| d * side);
        if before < here || after < here || before < 0.0 || after < 0.0 {
            continue;
        }
        let (mut lo, mut hi) = (at(i - 1), at(i + 1));
        let golden = 0.5 * (5f64.sqrt() - 1.0);
        for _ in 0..60 {
            let (a, b) = (hi - golden * (hi - lo), lo + golden * (hi - lo));
            if off(a) * side < off(b) * side {
                hi = b
            } else {
                lo = a
            }
        }
        let nearest = 0.5 * (lo + hi);
        let least = off(nearest) * side;
        if least.abs() <= TOUCHING {
            found.push(nearest);
        } else if least < 0.0 {
            found.extend([crossed(at(i - 1), nearest), crossed(nearest, at(i + 1))]);
        }
    }
    found.sort_by(f64::total_cmp);
    // Rounding makes several of one place where the curve touches: between them it doesn't leave
    // the surface. An end of the curve is the exact one of them.
    let mut places: Vec<Vec<f64>> = Vec::new();
    for t in found {
        let one =
            |last: &f64| (0..=8).all(|k| off(last + (t - last) * k as f64 / 8.0).abs() <= TOUCHING);
        match places
            .last_mut()
            .filter(|place| place.last().is_some_and(one))
        {
            Some(place) => place.push(t),
            None => places.push(vec![t]),
        }
    }
    let exact = |place: Vec<f64>| {
        let end = place.iter().find(|&&t| t == t0 || t == t1);
        end.copied()
            .unwrap_or(0.5 * (place[0] + place[place.len() - 1]))
    };
    Meeting::At(places.into_iter().map(exact).collect())
}

/// The parts of the crossing of two faces that lie in both of them, or `None` if the closed form
/// doesn't tell.
pub(crate) fn pieces(faces: [&ExactFace; 2]) -> Option<Vec<Piece>> {
    let (curves, crossings) = crossing(faces[0].surface, faces[1].surface)?;
    if curves.is_empty() {
        return Some(Vec::new());
    }
    let mut ends = crossings;
    // The edges of each face that lie on the other surface.
    let mut lying: [Vec<&Curve>; 2] = [Vec::new(), Vec::new()];
    for side in 0..2 {
        for edge in &faces[side].edges {
            let (t0, t1) = edge.range_tuple();
            let places = match meeting(edge, faces[1 - side].surface) {
                Meeting::Lies => {
                    lying[side].push(edge);
                    vec![t0, t1]
                }
                Meeting::At(places) => places,
            };
            ends.extend(places.into_iter().map(|t| to_dvec3(edge.subs(t))));
        }
    }
    let mut parts = Vec::new();
    for curve in curves {
        let on_curve = ends.iter().filter(|p| curve.distance_to_point(**p) <= SAME);
        let mut at: Vec<f64> = on_curve.map(|p| curve.closest_param(*p)).collect();
        let closed = matches!(curve, AnalyticCurve::Conic { .. });
        if closed {
            at.iter_mut().for_each(|t| *t = t.rem_euclid(TAU));
        }
        at.sort_by(f64::total_cmp);
        let same = |s: f64, t: f64| curve.point_at(s).distance(curve.point_at(t)) <= SAME;
        at.dedup_by(|t, s| same(*s, *t));
        if closed && at.len() > 1 && same(at[0], at[at.len() - 1]) {
            at.pop();
        }
        if closed {
            match at[..] {
                [] => at = vec![0.0, TAU],
                // Its two ends would be one point.
                [t] => at = vec![t, t + 0.5 * TAU, t + TAU],
                [t, ..] => at.push(t + TAU),
            }
        }
        parts.extend(at.windows(2).map(|w| (curve, w[0], w[1])));
    }
    let mut pieces = Vec::new();
    for (curve, from, to) in parts {
        const POINTS: usize = 32;
        let at = |k: usize| to_pt3(curve.point_at(from + (to - from) * k as f64 / POINTS as f64));
        let mid = at(POINTS / 2);
        let along = [0, 1].map(|side| lying[side].iter().any(|edge| distance(edge, mid) <= SAME));
        if (0..2).all(|side| along[side] || faces[side].domain.contains(mid)) {
            pieces.push(Piece {
                points: PolylineCurve((0..=POINTS).map(at).collect()),
                along,
            });
        }
    }
    Some(pieces)
}

fn distance(curve: &Curve, p: Point3) -> f64 {
    let (t0, t1) = curve.range_tuple();
    let nearest = curve.search_nearest_parameter(p, None, 100);
    nearest.map_or(f64::INFINITY, |t| curve.subs(t.clamp(t0, t1)).distance(p))
}

fn to_dvec3(p: Point3) -> DVec3 {
    DVec3::new(p.x, p.y, p.z)
}

fn to_pt3(p: DVec3) -> Point3 {
    Point3::new(p.x, p.y, p.z)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brep::Brep;
    use crate::brep_bool::analytic::{recognize_surface, surface_contact};

    fn faces(solid: &Brep) -> Vec<ExactFace> {
        let solid = solid.solid();
        let faces = solid.face_iter();
        faces
            .map(|face| {
                ExactFace::new(face, recognize_surface(&face.surface()).unwrap(), 0.01).unwrap()
            })
            .collect()
    }

    /// The pieces between all faces of two solids, as their lengths, and which of them run along
    /// an edge of the first solid only.
    fn cuts(a: &Brep, b: &Brep) -> Vec<(f64, bool)> {
        let (a, b) = (faces(a), faces(b));
        let pairs = a.iter().flat_map(|a| b.iter().map(move |b| [a, b]));
        let crossing = pairs.filter(|[a, b]| surface_contact(a.surface, b.surface).is_none());
        let found = crossing.flat_map(|pair| pieces(pair).unwrap());
        found
            .map(|piece| {
                let length = piece.points.windows(2).map(|w| w[0].distance(w[1])).sum();
                (length, piece.along == [true, false])
            })
            .collect()
    }

    #[test]
    fn a_disc_is_cut_where_it_really_is() {
        let rod = Brep::cylinder(DVec3::ZERO, 1.0, 2.0).unwrap();
        // The flat side touches the rod, and the meshes of the two would cross there.
        let beside =
            Brep::box_centered(DVec3::new(2.0, 0.0, 1.0), DVec3::new(2.0, 4.0, 1.0)).unwrap();
        let through = cuts(&rod, &beside);
        assert!(through.is_empty(), "{through:?}");
        // Halfway into it, a side cuts the rod in two lines, and the ends in two half circles.
        let into =
            Brep::box_centered(DVec3::new(1.0, 0.0, 1.0), DVec3::new(2.0, 4.0, 1.0)).unwrap();
        let into = cuts(&rod, &into);
        let total: f64 = into.iter().map(|(length, _)| length).sum();
        assert!((total - 2.0 - TAU).abs() < 1e-2, "{into:?}");
        assert!(into.iter().all(|(_, along)| !along), "{into:?}");
    }

    #[test]
    fn an_edge_on_the_other_face_is_the_cut_itself() {
        let rod = Brep::cylinder(DVec3::ZERO, 0.5, 3.0).unwrap();
        let ball = Brep::sphere(DVec3::ZERO, 0.5).unwrap();
        // The rim of the rod lies on the ball all round. The side only touches the ball there.
        let rim = cuts(&rod, &ball);
        let total: f64 = rim.iter().map(|(length, _)| length).sum();
        assert!((total - 0.5 * TAU).abs() < 1e-2, "{rim:?}");
        assert!(rim.iter().all(|(_, along)| *along), "{rim:?}");
    }
}
