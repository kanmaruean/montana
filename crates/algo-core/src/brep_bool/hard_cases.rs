//! Pairs of solids that booleans refused or cut slightly wrong, most of them found by trying
//! thousands of random pairs. The volumes were measured along millions of rays through the exact
//! shapes, without any of this code.

use glam::DVec3;

use crate::brep::Brep;
use crate::error::Result;
use crate::finish::measure;

const TOLERANCE: f64 = 0.01;

/// A cone, frustum or rod along Z from `z.0` to `z.1`, with the radii `r.0` and `r.1` there.
fn turned(r: (f64, f64), z: (f64, f64)) -> Brep {
    if r.0 == r.1 {
        return Brep::cylinder(DVec3::Z * z.0, r.0, z.1 - z.0).unwrap();
    }
    let mut side = vec![DVec3::new(0.0, 0.0, z.0), DVec3::new(r.0, 0.0, z.0)];
    side.extend((r.1 > 0.0).then_some(DVec3::new(r.1, 0.0, z.1)));
    side.push(DVec3::new(0.0, 0.0, z.1));
    let side = crate::geometry::Polyline::new(side, true).unwrap();
    Brep::revolve_curve(&side, DVec3::ZERO, DVec3::Z, 360.0).unwrap()
}

/// `solid` turned about an axis through the origin, then moved.
fn placed(solid: Brep, axis: [f64; 3], angle_deg: f64, by: [f64; 3]) -> Brep {
    let solid = solid
        .rotate_axis(DVec3::ZERO, axis.into(), angle_deg)
        .unwrap();
    solid.translate(by.into()).unwrap()
}

fn volume(solid: &Brep) -> f64 {
    measure(solid, None).unwrap().volume
}

/// Checks all four booleans of `a` and `b`, given what they share; `near` is how close the
/// volumes have to come. Results have to be exact ones, found without moving a solid.
fn check(case: &str, a: &Brep, b: &Brep, shared: f64, near: f64) {
    let (va, vb) = (volume(a), volume(b));
    let results: [(&str, Result<Brep>, f64); 4] = [
        ("a + b", a.union(b, TOLERANCE), va + vb - shared),
        ("a in b", a.intersection(b, TOLERANCE), shared),
        ("a - b", a.difference(b, TOLERANCE), va - shared),
        ("b - a", b.difference(a, TOLERANCE), vb - shared),
    ];
    for (what, result, exact) in results {
        if exact < near {
            let error = result.err().map(|e| e.to_string()).unwrap_or_default();
            assert!(
                error.ends_with("(empty result)"),
                "{case}, {what}: nothing is left, got '{error}'"
            );
            continue;
        }
        let solid = result.unwrap_or_else(|e| panic!("{case}, {what}: {e}"));
        let got = volume(&solid);
        assert!(
            (got - exact).abs() < near,
            "{case}, {what}: {got} for {exact}"
        );
        assert!(
            solid.to_mesh_auto().unwrap().stats().is_watertight,
            "{case}, {what}"
        );
    }
}

/// The same ball twice, one of them tilted, alone and as the joint of rods.
#[test]
fn a_ball_and_itself_turned() {
    let ball = Brep::sphere(DVec3::ZERO, 1.0).unwrap();
    let whole = volume(&ball);
    let tilt = [1.0, 2.0, 0.5];
    for (axis, angle) in [
        ([0.0, 1.0, 0.0], 45.0),
        ([1.0, 0.0, 0.0], 90.0),
        (tilt, 37.0),
    ] {
        let other = placed(ball.clone(), axis, angle, [0.0; 3]);
        // The flat caps at the poles hold less than 1e-6 of the ball.
        check(
            &format!("a ball turned by {angle} degrees"),
            &ball,
            &other,
            whole,
            2e-6,
        );
    }

    let joint = ball
        .union(&turned((0.4, 0.4), (0.0, 3.0)), TOLERANCE)
        .unwrap();
    let rod = volume(&joint) - whole;
    let other = placed(joint.clone(), tilt, 110.0, [0.0; 3]);
    check("two rods on the same ball", &joint, &other, whole, 1e-5);
    let other = placed(ball.clone(), tilt, 70.0, [0.0; 3]);
    check("a rod on a ball, and the ball", &joint, &other, whole, 1e-5);
    assert!((rod - volume(&joint.difference(&other, TOLERANCE).unwrap())).abs() < 1e-5);
}

/// Solved rightly before too, but measured 0.02% too small: an edge of the result runs a little past
/// the rim of the surface it is on.
#[test]
fn an_edge_that_runs_past_the_rim_of_its_surface() {
    let (x, z) = ([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
    let cone = placed(
        turned((0.5, 0.25), (-1.5, 1.5)),
        z,
        45.0,
        [-1.0, -0.5, -0.5],
    );
    let rod = placed(
        turned((0.5, 0.5), (-0.75, 0.75)),
        x,
        90.0,
        [-1.0, -1.0, 0.5],
    );
    check("a cone across a rod", &cone, &rod, 0.2463820, 1e-6);
}

/// Faces and edges that touch without crossing, and cuts that leave a strip narrower than the
/// tolerance.
#[test]
fn touching_faces_and_narrow_strips() {
    let block =
        |center: [f64; 3], size: [f64; 3]| Brep::box_centered(center.into(), size.into()).unwrap();
    let (x, y, z) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
    let pi = std::f64::consts::PI;

    let rod = placed(turned((0.25, 0.25), (-0.75, 0.75)), z, 0.0, [0.0, 1.0, 1.0]);
    let around = block([0.5, 0.0, 0.5], [1.5, 2.5, 2.5]);
    let shared = pi * 0.0625 * 1.5;
    check(
        "a rod in a box that touches three of its faces",
        &rod,
        &around,
        shared,
        1e-6,
    );

    let around = placed(block([0.0; 3], [2.0, 2.0, 2.5]), y, 90.0, [0.0, 0.0, 0.5]);
    let cone = placed(
        turned((0.5, 0.0), (-0.25, 0.25)),
        z,
        45.0,
        [-0.75, 0.25, -0.25],
    );
    check(
        "a cone in a box, its rim touching an edge",
        &around,
        &cone,
        pi / 24.0,
        1e-6,
    );

    let rod = placed(turned((1.25, 1.25), (-1.0, 1.0)), y, 45.0, [-0.5, 1.0, 1.0]);
    let cone = placed(
        turned((1.25, 0.625), (-0.5, 0.5)),
        z,
        90.0,
        [-1.0, 1.0, 1.0],
    );
    check(
        "the rim of a cone that touches a rod",
        &rod,
        &cone,
        2.5703948,
        1e-6,
    );

    let around = block([0.0; 3], [1.5, 1.25, 1.75])
        .rotate_axis(DVec3::ZERO, DVec3::Y, 30.0)
        .unwrap();
    let around = placed(around, x, 30.0, [0.25, 0.0, 0.5]);
    let cone = placed(turned((0.5, 0.0), (-1.5, 1.5)), z, 135.0, [0.0, -0.5, 0.25]);
    check(
        "a strip narrower than the tolerance",
        &around,
        &cone,
        0.1435755,
        1e-6,
    );
}

/// A rod and a box that touch along a line on the side of a plate: the plate has to be moved for
/// that, and whatever is made of the result says how far it is off.
#[test]
fn a_result_with_a_solid_moved_says_so() {
    let block =
        |center: [f64; 3], size: [f64; 3]| Brep::box_centered(center.into(), size.into()).unwrap();
    let rod = placed(
        turned((0.5, 0.5), (-1.0, 1.0)),
        [1.0, 0.0, 0.0],
        90.0,
        [1.0, 0.5, -1.0],
    );
    let beside = rod
        .union(&block([1.0, 1.0, 0.5], [1.0, 1.0, 2.0]), TOLERANCE)
        .unwrap();
    assert_eq!(beside.moved_by(), 0.0);
    let plate = block([-0.5, 0.0, 0.0], [3.0, 1.5, 1.5]);
    let both = beside.union(&plate, TOLERANCE).unwrap();
    let moved_by = both.moved_by();
    assert!(moved_by > 0.0 && moved_by <= 0.1 * TOLERANCE, "{moved_by}");
    assert_eq!(both.stats().moved_by, moved_by);

    let far = both.translate(DVec3::new(5e4, 0.0, 0.0)).unwrap();
    assert_eq!(far.moved_by(), moved_by);
    let bigger = both
        .scale_about(DVec3::ONE, DVec3::new(2.0, 10.0, 1.0))
        .unwrap();
    assert!((bigger.moved_by() - 10.0 * moved_by).abs() < 1e-12);
    let hole = turned((0.1, 0.1), (-2.0, 2.0))
        .translate(DVec3::X * -1.0)
        .unwrap();
    let drilled = both.difference(&hole, TOLERANCE).unwrap();
    assert_eq!(drilled.moved_by(), moved_by);
    let apart = block([9.0, 0.0, 0.0], [1.0; 3]);
    let all = Brep::union_all(&[&apart, &both, &hole], TOLERANCE).unwrap();
    let off: Vec<f64> = all.iter().map(Brep::moved_by).collect();
    assert_eq!(off, [0.0, moved_by]);
}
