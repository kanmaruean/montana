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

/// The tip of the cone lies exactly on the other solid, and the cuts run through it or pass it
/// by less than the tolerance.
#[test]
fn the_tip_of_a_cone_on_another_surface() {
    let rod = |radius: f64, length: f64| turned((radius, radius), (0.0, length));
    let cone = |radius: f64, height: f64| turned((radius, 0.0), (-height, 0.0));
    let cases = [
        (
            "a cut around the tip",
            placed(
                rod(0.6844645315753338, 1.145071163099973),
                [
                    0.48145601093072016,
                    -0.8763691344324939,
                    -0.013313517668887791,
                ],
                282.18969811554376,
                [
                    -0.3877205522532322,
                    -0.6260909950689391,
                    -0.7380955299876591,
                ],
            ),
            cone(1.7007901521353708, 1.1577366103345905),
            1.0981677,
        ),
        (
            "a sliver from the tip",
            placed(
                rod(1.1697618315245615, 2.730445891731378),
                [-0.1002895717009849, -0.7635385361189997, 0.6379270378885723],
                38.91971539134649,
                [1.883792626534631, -0.5466207545228183, -1.3320186964257288],
            ),
            cone(0.9562712095422001, 1.9935152355533377),
            0.0010973,
        ),
        (
            "a wide cone",
            placed(
                rod(0.5273003643119151, 1.194806712950682),
                [0.9205573097571563, 0.2866942323740565, 0.26529352908828624],
                118.67410492489581,
                [-0.8770958759976365, 0.536716026990115, -0.0674030593377628],
            ),
            cone(1.5760609109650856, 1.398292909286126),
            0.2888227,
        ),
        (
            "on the side of another cone",
            placed(
                turned((1.3718060375617416, 0.0), (0.0, 1.2307283191025928)),
                [0.12493478902430064, -0.8429514129859018, 0.5232821550908506],
                28.28825731924706,
                [0.4432698238257603, 0.4997866798752145, -0.6716349047545803],
            ),
            cone(1.4207713366587709, 2.6017247928145704),
            0.2671612,
        ),
        (
            "an outline that comes back to the tip",
            placed(
                rod(0.7338696624375216, 0.866517501978991),
                [0.8077655508565755, 0.49670250059598525, 0.3174924262893025],
                31.6868385182519,
                [
                    -0.8357618681441926,
                    0.38979664169357386,
                    -0.2270477918871474,
                ],
            ),
            cone(1.3653450671377274, 2.799599530615498),
            0.0001632,
        ),
        (
            "an outline narrower than the tolerance",
            placed(
                rod(1.1622726221351412, 0.8326809729224819),
                [-0.7322189916520851, 0.075912527799495, -0.6768254105654536],
                76.47004039128404,
                [0.6597277328317638, 0.09583885323869193, -0.9741387666998775],
            ),
            cone(1.3611781558206413, 1.2625046969668738),
            0.5876684,
        ),
        (
            "a narrow tongue the meshes overshoot",
            placed(
                rod(0.5049169114714472, 1.4657992182469595),
                [
                    -0.6370301649102121,
                    -0.5912498108667029,
                    0.49458692880479155,
                ],
                203.49109508284022,
                [
                    -0.06792283969727919,
                    1.0225760374106525,
                    0.28932938671669806,
                ],
            ),
            cone(0.4034447018542494, 1.961583284701075),
            0.0021602,
        ),
        (
            "on a ball, with a cut across the pole of the ball",
            placed(
                Brep::sphere(DVec3::ZERO, 0.8517398741554663).unwrap(),
                [0.540709382583363, -0.7983818427249398, -0.26499018244728934],
                351.7228336026636,
                [0.5438992292996386, 0.47278113888238865, -0.4539960752150838],
            ),
            cone(0.8437681946053852, 1.7799561934615808),
            0.1805150,
        ),
    ];
    std::thread::scope(|scope| {
        for (case, a, b, shared) in &cases {
            scope.spawn(move || check(case, a, b, *shared, 1e-6));
        }
    });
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

/// The outline of a face of the first two rods crosses itself by a hair, which used to go unseen
/// in unions of many solids: the third left a gap, and the next cut through that place failed.
#[test]
fn a_flaw_in_a_union_of_many_is_solved_again() {
    let rod = |radius: f64, length: f64| turned((radius, radius), (0.0, length));
    let rods = [
        placed(
            rod(0.9289269352779679, 2.246452305438231),
            [-0.31116694741900597, 0.15177211618115916, -0.9689177119643508],
            239.92408074605606,
            [0.10530729472270783, -0.49593477540562114, -0.9787915694579856],
        ),
        placed(
            rod(0.743060013286841, 1.0464043526733127),
            [-0.8411988684479097, 0.19296858865364408, 0.05602678994712229],
            78.45060328195075,
            [-0.9455951921736501, -0.68307590950994, 1.1240235971735537],
        ),
        placed(
            rod(0.7087131327512242, 2.845450509422081),
            [0.9139699864329816, -0.8609773845397783, 0.6318028055473601],
            53.035305843458,
            [1.2823799631168888, 0.12266137292625778, 0.43473905766245324],
        ),
    ];
    let all = Brep::union_all(&rods.iter().collect::<Vec<_>>(), 0.05).unwrap();
    assert_eq!(all.len(), 1);
    assert!((volume(&all[0]) - 11.870149).abs() < 1e-5, "{}", volume(&all[0]));
    for tolerance in [0.05, 0.02, 0.01, 0.005, 0.002, 0.001] {
        let mesh = all[0].to_mesh(tolerance).unwrap();
        assert!(mesh.stats().is_watertight, "at {tolerance}");
    }
}
