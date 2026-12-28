//! Turning round solids so that their seams lie elsewhere.
//!
//! A cylinder, a ball or any other solid turned about an axis has seams, where its faces meet,
//! and a ball has a tiny flat cap at each pole. They are no part of the shape, but a boolean can
//! fail where one falls exactly on an edge of the other solid: the end of a rod with a ball of
//! its radius on it runs right over the ball's poles. Turned about its own axis such a solid is
//! the same shape, and its seams line up with nothing.

use glam::DVec3;
use truck_modeling::{Point3, Rad, Solid, Surface, Vector3, Vector4, builder};

use super::analytic::{AnalyticSurface, recognize_surface};
use crate::brep::vertex_bounds;

/// About what a solid can be turned and stay the same shape.
#[derive(Clone, Copy, Debug)]
pub(super) enum Round {
    /// The line through a point along a direction.
    Axis(DVec3, DVec3),
    /// Any line through a point.
    Ball(DVec3),
}

/// How the two solids of a boolean are turned, in degrees: along no seam of the other, as seams
/// are often 90 or 120 degrees apart.
pub(super) const TURNS: [[f64; 2]; 5] = [
    [0.0, 17.3],
    [41.9, 0.0],
    [-29.3, 53.1],
    [0.0, 77.7],
    [101.3, 0.0],
];

/// A line along no axis or face, to turn balls about.
const BALL_AXIS: DVec3 = DVec3::new(0.48, 0.64, 0.6);

/// The solid turned by `degrees` about what it is `round` about, which leaves its shape as it is.
pub(super) fn turned(solid: &Solid, round: Round, degrees: f64) -> Solid {
    let (origin, axis) = match round {
        Round::Axis(origin, axis) => (origin, axis),
        Round::Ball(center) => (center, BALL_AXIS),
    };
    let origin = Point3::new(origin.x, origin.y, origin.z);
    let axis = Vector3::new(axis.x, axis.y, axis.z);
    builder::rotated(solid, origin, axis, Rad(degrees.to_radians()))
}

/// What the solid is round about: every one of its faces lies on a surface that is. Two such
/// surfaces that meet along anything but a circle about the axis are one surface, so an edge
/// between them is a seam.
pub(super) fn round(solid: &Solid) -> Option<Round> {
    let (lo, hi) = vertex_bounds(solid);
    let near = 1e-6_f64.max((hi - lo).length() * 1e-9);
    let mut planes = Vec::new();
    let mut centers: Vec<(DVec3, f64)> = Vec::new();
    let mut axes: Vec<(DVec3, DVec3)> = Vec::new();
    for face in solid.face_iter() {
        let surface = face.surface();
        match recognize_surface(&surface) {
            Some(AnalyticSurface::Plane { origin, normal }) => planes.push((origin, normal)),
            Some(AnalyticSurface::Sphere { center, radius, .. }) => centers.push((center, radius)),
            Some(AnalyticSurface::Cylinder { origin, axis, .. }) => axes.push((origin, axis)),
            Some(AnalyticSurface::Cone { apex, axis, .. }) => axes.push((apex, axis)),
            None => {
                let Surface::RevolutedCurve(turned) = &surface else {
                    return None;
                };
                let matrix = turned.transform();
                let place = |v: DVec3, w: f64| {
                    let v = *matrix * Vector4::new(v.x, v.y, v.z, w);
                    DVec3::new(v.x, v.y, v.z)
                };
                let (o, d) = (turned.entity().origin(), turned.entity().axis());
                let axis = DVec3::new(d.x, d.y, d.z).try_normalize()?;
                // Stretched across its axis, a surface is round no more.
                let (u, v) = axis.any_orthonormal_pair();
                let [axis, u, v] = [axis, u, v].map(|d| place(d, 0.0));
                let square = |a: DVec3, b: DVec3| a.dot(b).abs() <= 1e-9 * a.length() * b.length();
                let even = (u.length() - v.length()).abs() <= 1e-9 * u.length();
                if !(even && square(u, v) && square(u, axis) && square(v, axis)) {
                    return None;
                }
                axes.push((place(DVec3::new(o.x, o.y, o.z), 1.0), axis.try_normalize()?));
            }
        }
    }
    let (center, radius) = *centers.first().unwrap_or(&(DVec3::ZERO, 0.0));
    let cap =
        |&(origin, normal): &(DVec3, DVec3)| (origin - center).dot(normal).abs() >= radius * 0.9997;
    let same_ball =
        |&(c, r): &(DVec3, f64)| c.distance(center) <= near && (r - radius).abs() <= near;
    if axes.is_empty()
        && !centers.is_empty()
        && centers.iter().all(same_ball)
        && planes.iter().all(cap)
    {
        return Some(Round::Ball(center));
    }
    // A ball cut flat is round about the line through its middle, square to the cut.
    let cut_ball = || centers.first().zip(planes.first()).map(|(c, p)| (c.0, p.1));
    let (origin, axis) = axes.first().copied().or_else(cut_ball)?;
    let on_axis = |p: DVec3| (p - origin).cross(axis).length() <= near;
    let along = |d: DVec3| d.cross(axis).length() <= 1e-9_f64.max(near / (hi - lo).length());
    let round = axes.iter().all(|&(o, d)| on_axis(o) && along(d))
        && centers.iter().all(|&(c, _)| on_axis(c))
        && planes.iter().all(|&(_, normal)| along(normal));
    round.then_some(Round::Axis(origin, axis))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brep::Brep;
    use crate::geometry::Polyline;

    fn lathe(profile: &[(f64, f64)], closed: bool) -> Brep {
        let points = profile
            .iter()
            .map(|&(r, z)| DVec3::new(r, 0.0, z))
            .collect();
        let outline = Polyline::new(points, closed).unwrap();
        Brep::revolve_curve(&outline, DVec3::ZERO, DVec3::Z, 360.0).unwrap()
    }

    #[test]
    fn round_solids_are_told_from_others() {
        let rod = Brep::cylinder(DVec3::ZERO, 1.0, 3.0).unwrap();
        let ball = Brep::sphere(DVec3::new(1.0, 2.0, 3.0), 2.0).unwrap();
        let cube = |at: DVec3| Brep::box_centered(at, DVec3::splat(4.0)).unwrap();
        let hole = |at: f64| Brep::cylinder(DVec3::new(at, 0.0, -1.0), 0.3, 5.0).unwrap();
        let stretched = |solid: &Brep, x: f64, z: f64| {
            solid
                .scale_about(DVec3::ZERO, DVec3::new(x, 1.0, z))
                .unwrap()
        };
        let cut = |solid: &Brep, tool: &Brep| solid.difference(tool, 0.01).unwrap();
        for (name, solid, is_round) in [
            ("rod", rod.clone(), true),
            ("tube", cut(&rod, &hole(0.0)), true),
            (
                "cone",
                lathe(&[(0.0, 0.0), (1.0, 0.0), (0.0, 2.0)], true),
                true,
            ),
            (
                "ball cut flat",
                cut(&ball, &cube(DVec3::new(1.0, 2.0, 5.5))),
                true,
            ),
            (
                "rod with a hole beside its axis",
                cut(&rod, &hole(0.4)),
                false,
            ),
            (
                "ball stretched into an egg",
                stretched(&ball, 1.0, 1.5),
                true,
            ),
            ("ball stretched across", stretched(&ball, 1.5, 1.0), false),
            ("rod stretched across", stretched(&rod, 1.5, 1.0), false),
            (
                "half a rod",
                cut(&rod, &cube(DVec3::new(2.0, 0.0, 1.0))),
                false,
            ),
            (
                "ball cut twice",
                {
                    let once = cut(&ball, &cube(DVec3::new(1.0, 2.0, 5.5)));
                    cut(&once, &cube(DVec3::new(4.0, 2.0, 3.0)))
                },
                false,
            ),
            ("cube", cube(DVec3::ZERO), false),
        ] {
            let found = round(solid.solid());
            assert_eq!(
                matches!(found, Some(Round::Axis(..))),
                is_round,
                "{name}: {found:?}"
            );
        }
        let found = round(ball.solid());
        let Some(Round::Ball(center)) = found else {
            panic!("{found:?}")
        };
        assert!(center.distance(DVec3::new(1.0, 2.0, 3.0)) < 1e-9);
    }

    #[test]
    fn a_ball_rounds_the_end_of_a_rod_whichever_way_its_poles_point() {
        // Along x the end of the rod runs over both poles of the ball; along z the ball lies on
        // its side, with a seam along the end.
        for (name, rod_turn, end, ball_turn) in [
            ("along x", 90.0, DVec3::X, 0.0),
            ("along z", 0.0, DVec3::Z, 90.0),
        ] {
            let rod = Brep::cylinder(DVec3::ZERO, 1.0, 1.0).unwrap();
            let rod = rod.rotate_axis(DVec3::ZERO, DVec3::Y, rod_turn).unwrap();
            let ball = Brep::sphere(DVec3::ZERO, 1.0).unwrap();
            let ball = ball.rotate_axis(DVec3::ZERO, DVec3::X, ball_turn).unwrap();
            let joined = rod.union(&ball.translate(end).unwrap(), 0.05);
            let joined = joined.unwrap_or_else(|e| panic!("{name}: {e}"));
            let volume = crate::finish::measure(&joined, None).unwrap().volume;
            let exact = 5.0 / 3.0 * std::f64::consts::PI;
            assert!(
                (volume - exact).abs() < 1e-6,
                "{name}: {volume} for {exact}"
            );
        }
    }

    /// Curves that touch in one plane met twice, a few millionths apart, and the piece between
    /// was too short for truck, which panicked.
    #[test]
    fn rims_that_touch_from_inside_are_no_crossing() {
        let rod = Brep::cylinder(DVec3::ZERO, 1.5, 1.0).unwrap();
        let cone = lathe(&[(0.0, -1.0), (1.0, -1.0), (0.5, 1.0), (0.0, 1.0)], true);
        let cone = cone.rotate_axis(DVec3::ZERO, DVec3::Z, 90.0).unwrap();
        let cone = cone.translate(DVec3::new(0.0, -1.0, 0.0)).unwrap();
        let shared = rod.intersection(&cone, 0.05).unwrap();
        assert!(shared.to_mesh(0.05).unwrap().stats().is_watertight);
    }
}
