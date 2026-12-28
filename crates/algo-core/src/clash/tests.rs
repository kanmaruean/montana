use super::*;
use crate::brep::Brep;
use crate::plane::RigidMove;
use crate::random::Rng;

fn cuboid(center: [f64; 3], size: [f64; 3]) -> Mesh {
    Mesh::box_centered(center.into(), size.into()).unwrap()
}

fn part(name: &str, mesh: Mesh) -> ClashPart {
    ClashPart {
        name: name.into(),
        label: name.into(),
        kind: String::new(),
        mesh,
        against: false,
        clearance: 0.0,
        of_building: None,
    }
}

fn spec() -> ClashSpec {
    ClashSpec {
        tolerance: 1.0,
        each_other: true,
        ignore: Vec::new(),
    }
}

fn check(meshes: Vec<Mesh>) -> ClashCheck {
    let parts: Vec<ClashPart> = meshes
        .into_iter()
        .enumerate()
        .map(|(i, m)| part(&i.to_string(), m))
        .collect();
    check_clashes(&parts, &spec()).unwrap()
}

/// The depth of the only clash there is.
fn depth(meshes: Vec<Mesh>) -> f64 {
    let found = check(meshes);
    assert!(
        found.touching.is_empty() && found.unsettled.is_empty(),
        "{found:?}"
    );
    let [
        Clash {
            kind:
                ClashKind::Overlap {
                    depth,
                    at_least: false,
                },
            ..
        },
    ] = found.clashes[..]
    else {
        panic!("{found:?}")
    };
    depth
}

fn turned(mesh: &Mesh, axis: [f64; 3], angle_deg: f64) -> Mesh {
    mesh.rotate_axis(DVec3::ZERO, axis.into(), angle_deg)
        .unwrap()
}

fn without_face(mesh: &Mesh, triangles: usize) -> Mesh {
    Mesh::new(mesh.vertices().to_vec(), mesh.faces()[triangles..].to_vec()).unwrap()
}

#[test]
fn a_box_sunk_into_a_wall_is_as_deep_as_it_reaches() {
    // A 5 m wall, 200 thick, and a box 300 deep on its face, 45 of it inside.
    let wall = cuboid([0.0, 0.0, 1500.0], [5000.0, 200.0, 3000.0]);
    let sunk = |by: f64| cuboid([700.0, 100.0 + 150.0 - by, 1200.0], [200.0, 300.0, 250.0]);
    let found = check(vec![wall.clone(), sunk(45.0)]);
    let [c] = &found.clashes[..] else {
        panic!("{found:?}")
    };
    let ClashKind::Overlap {
        depth,
        at_least: false,
    } = c.kind
    else {
        panic!("{c:?}")
    };
    assert!((depth - 45.0).abs() < 1e-6, "{depth}");
    assert!(
        c.zone[0].abs_diff_eq(DVec3::new(600.0, 55.0, 1075.0), 1e-9),
        "{:?}",
        c.zone
    );
    assert!(
        c.zone[1].abs_diff_eq(DVec3::new(800.0, 100.0, 1325.0), 1e-9),
        "{:?}",
        c.zone
    );
    assert!(
        c.at.abs_diff_eq(DVec3::new(700.0, 77.5, 1200.0), 1e-9),
        "{}",
        c.at
    );

    // Flush on it, a hair into it and a hair off it are all a box on a wall.
    for by in [0.0, 0.9, -0.9] {
        let found = check(vec![wall.clone(), sunk(by)]);
        assert!(
            found.clashes.is_empty() && found.unsettled.is_empty(),
            "{by}: {found:?}"
        );
        assert_eq!(found.touching, [[0, 1]], "{by}");
    }
    let off = check(vec![wall, sunk(-1.5)]);
    assert_eq!(
        (off.clashes.len(), off.touching.len(), off.unsettled.len()),
        (0, 0, 0)
    );
}

#[test]
fn a_pipe_through_a_beam_a_thing_inside_and_a_thing_twice() {
    let beam = cuboid([0.0; 3], [4000.0, 100.0, 300.0]);
    let pipe = turned(
        &Mesh::cylinder(DVec3::new(0.0, 0.0, -500.0), 30.0, 1000.0, 48).unwrap(),
        [1.0, 0.0, 0.0],
        90.0,
    );
    // The pipe's skin runs 50 from both faces of the beam in its middle.
    assert!((depth(vec![beam.clone(), pipe]) - 50.0).abs() < 0.5);
    // Wholly inside, without its surface coming near: its far side counts.
    let inside = depth(vec![
        beam.clone(),
        cuboid([0.0, 10.0, 0.0], [20.0, 20.0, 20.0]),
    ]);
    assert!((inside - 50.0).abs() < 0.5, "{inside}");
    // The same beam again, exactly and almost: nothing reaches into anything.
    for by in [0.0, 0.4] {
        let found = check(vec![
            beam.clone(),
            beam.translate(DVec3::splat(by)).unwrap(),
        ]);
        let [
            Clash {
                kind: ClashKind::SamePlace { depth },
                zone,
                ..
            },
        ] = found.clashes[..]
        else {
            panic!("{found:?}")
        };
        assert!(
            (depth - (50.0 - by)).abs() < 1e-6 && (zone[1].x - zone[0].x - 4000.0).abs() < 1.0,
            "{found:?}"
        );
    }
    // Sheets thinner than the tolerance: twice in one place, and one on the other.
    let sheet = |z: f64| cuboid([0.0, 0.0, z], [500.0, 500.0, 0.5]);
    assert_eq!(check(vec![sheet(0.0), sheet(0.0)]).clashes.len(), 1);
    let stacked = check(vec![sheet(0.0), sheet(0.5)]);
    assert_eq!(
        (
            stacked.clashes.len(),
            stacked.touching.len(),
            stacked.thin.len()
        ),
        (0, 1, 2)
    );
}

#[test]
fn a_thin_sheet_through_a_block_is_not_lost_in_the_tolerance() {
    let block = cuboid([0.0; 3], [200.0, 200.0, 200.0]);
    let sheet = turned(
        &cuboid([0.0; 3], [600.0, 600.0, 0.5]),
        [1.0, 1.0, 0.0],
        30.0,
    );
    assert!(depth(vec![block, sheet]) > 99.0);
}

/// A duct along x with walls `wall` thick, open at both ends.
fn duct(length: f64, [w, h]: [f64; 2], wall: f64) -> Mesh {
    let outline =
        |w: f64, h: f64| [[-w, -h], [w, -h], [w, h], [-w, h]].map(|[y, z]| [y / 2.0, z / 2.0]);
    let (outer, inner) = (outline(w, h), outline(w - 2.0 * wall, h - 2.0 * wall));
    let points = [-length / 2.0, length / 2.0]
        .iter()
        .flat_map(|&x| {
            outer
                .iter()
                .chain(&inner)
                .map(move |&[y, z]| DVec3::new(x, y, z))
        })
        .collect();
    let mut faces = Vec::new();
    for i in 0..4u32 {
        let j = (i + 1) % 4;
        for q in [
            [i, j, j + 8, i + 8],
            [j + 4, i + 4, i + 12, j + 12],
            [j, i, i + 4, j + 4],
            [i + 8, j + 8, j + 12, i + 12],
        ] {
            faces.extend([[q[0], q[1], q[2]], [q[0], q[2], q[3]]]);
        }
    }
    Mesh::new(points, faces).unwrap()
}

#[test]
fn ducts_of_thin_metal_that_cross_are_not_touching() {
    let main = duct(4000.0, [600.0, 300.0], 0.8);
    assert!(main.stats().is_watertight);
    let across = |z: f64| {
        turned(&duct(3000.0, [400.0, 200.0], 0.8), [0.0, 0.0, 1.0], 90.0)
            .translate(DVec3::new(0.0, 0.0, z))
            .unwrap()
    };
    // Through each other, half into each other, and one inside the other's end.
    for z in [0.0, 200.0, 248.0] {
        let found = check(vec![main.clone(), across(z)]);
        assert!(
            matches!(
                found.clashes[..],
                [Clash {
                    kind: ClashKind::Through,
                    ..
                }]
            ),
            "{z}: {found:?}"
        );
        assert_eq!(found.thin, [0, 1]);
    }
    // Lying on it, exactly and a little off either way.
    for z in [249.1, 250.0, 250.9] {
        let found = check(vec![main.clone(), across(z)]);
        assert_eq!(
            (
                found.clashes.len(),
                found.touching.len(),
                found.unsettled.len()
            ),
            (0, 1, 0),
            "{z}: {found:?}"
        );
    }
    // A thin duct through a thin wall, and a cable tray that runs inside a duct without touching it.
    let sheet = cuboid([0.0; 3], [0.6, 2000.0, 2000.0]);
    assert!(matches!(
        check(vec![main.clone(), sheet]).clashes[..],
        [Clash {
            kind: ClashKind::Through,
            ..
        }]
    ));
    let inside = check(vec![main, duct(5000.0, [300.0, 60.0], 1.0)]);
    assert_eq!(
        (
            inside.clashes.len(),
            inside.touching.len(),
            inside.unsettled.len()
        ),
        (0, 0, 0),
        "{inside:?}"
    );
}

/// Boxes in any position, against the depth of many points on both of them.
#[test]
fn depths_of_random_boxes_match_a_search_over_points() {
    let mut rng = Rng::seeded(11, "clash");
    let (mut deep, mut clear) = (0, 0);
    for case in 0..150 {
        let mut random = |scale: f64| rng.in_unit_ball() * scale;
        let boxes: Vec<(DVec3, DVec3, RigidMove)> = (0..2)
            .map(|_| {
                let half = random(60.0).abs() + 15.0;
                let turn = RigidMove::rotation(DVec3::ZERO, random(1.0), random(180.0).x).unwrap();
                (random(110.0), half, turn)
            })
            .collect();
        let world = |k: usize, p: DVec3| boxes[k].2.point(p) + boxes[k].0;
        let meshes: Vec<Mesh> = (0..2)
            .map(|k| {
                let m = Mesh::box_centered(DVec3::ZERO, boxes[k].1 * 2.0).unwrap();
                let moved = m.vertices().iter().map(|&p| world(k, p)).collect();
                m.with_vertices(moved).unwrap()
            })
            .collect();
        // How deep a point is in a box: by the planes of its faces.
        let axes: Vec<[DVec3; 3]> = (0..2)
            .map(|k| DVec3::AXES.map(|a| boxes[k].2.point(a)))
            .collect();
        let in_box = |k: usize, p: DVec3| {
            let q = p - boxes[k].0;
            (0..3)
                .map(|a| boxes[k].1[a] - q.dot(axes[k][a]).abs())
                .fold(f64::INFINITY, f64::min)
        };
        let n = 40;
        let mut most = f64::NEG_INFINITY;
        for (k, (_, half, _)) in boxes.iter().enumerate() {
            for axis in 0..3 {
                for side in [-1.0, 1.0] {
                    for i in 0..=n {
                        for j in 0..=n {
                            let mut p = DVec3::ZERO;
                            p[axis] = side;
                            p[(axis + 1) % 3] = 2.0 * i as f64 / n as f64 - 1.0;
                            p[(axis + 2) % 3] = 2.0 * j as f64 / n as f64 - 1.0;
                            most = most.max(in_box(1 - k, world(k, p * *half)));
                        }
                    }
                }
            }
        }
        let found = check(meshes);
        assert!(found.unsettled.is_empty(), "{case}: {found:?}");
        // The grid's steps are up to 3.75 apart, so its best point can miss 2.7 of the depth.
        match found.clashes[..] {
            [
                Clash {
                    kind: ClashKind::Overlap { depth, .. },
                    ..
                },
            ] => {
                deep += 1;
                assert!(
                    depth > 1.0 && depth >= most * 0.99 - 0.1 && depth < most + 2.7,
                    "{case}: {depth} against {most}"
                );
            }
            _ => {
                clear += 1;
                assert!(most <= 1.0, "{case}: nothing found, but {most} deep");
            }
        }
    }
    assert!(deep > 40 && clear > 40, "{deep} and {clear}");
}

#[test]
fn free_space_is_kept_around_what_needs_it() {
    let mut parts = vec![
        part("Unit", cuboid([0.0; 3], [400.0, 400.0, 400.0])),
        part("Duct", cuboid([0.0, 0.0, 500.0], [2000.0, 300.0, 300.0])),
        part("Shelf", cuboid([0.0, 0.0, -210.0], [500.0, 500.0, 20.0])),
        part("Pipe", cuboid([900.0, 0.0, 0.0], [50.0, 2000.0, 50.0])),
    ];
    parts[0].clearance = 200.0;
    let found = check_clashes(&parts, &spec()).unwrap();
    // The shelf it stands on touches; the pipe is 675 away.
    assert_eq!(found.touching, [[0, 2]]);
    let [
        Clash {
            parts: [0, 1],
            kind: ClashKind::TooClose { gap, needed: 200.0 },
            at,
            zone,
        },
    ] = found.clashes[..]
    else {
        panic!("{found:?}")
    };
    assert!(
        (gap - 150.0).abs() < 1e-9
            && (at.z - 275.0).abs() < 1e-9
            && (zone[1].z - zone[0].z - 150.0).abs() < 1e-9
    );
    let table = found.table(&parts, 1.0);
    assert_eq!(
        table
            .lines()
            .nth(1)
            .unwrap()
            .split(',')
            .take(9)
            .collect::<Vec<_>>(),
        [
            "1",
            "too close",
            "Unit",
            "",
            "Duct",
            "",
            "",
            "150.0",
            "200.0"
        ]
    );
}

#[test]
fn what_is_checked_against_is_not_checked_with_itself() {
    let mut parts: Vec<ClashPart> = (0..4)
        .map(|i| {
            part(
                &format!("P{i}"),
                cuboid([30.0 * i as f64, 0.0, 0.0], [100.0; 3]),
            )
        })
        .collect();
    parts[2].against = true;
    parts[3].against = true;
    let pairs = |spec: &ClashSpec| -> Vec<[usize; 2]> {
        check_clashes(&parts, spec)
            .unwrap()
            .clashes
            .iter()
            .map(|c| c.parts)
            .collect()
    };
    assert_eq!(pairs(&spec()), [[0, 1], [0, 2], [0, 3], [1, 2], [1, 3]]);
    assert_eq!(
        pairs(&ClashSpec {
            each_other: false,
            ..spec()
        }),
        [[0, 2], [0, 3], [1, 2], [1, 3]]
    );
    let ignore = ["p0 | P2", "P3", "Q* | P1"]
        .map(|t| t.parse().unwrap())
        .to_vec();
    let found = check_clashes(&parts, &ClashSpec { ignore, ..spec() }).unwrap();
    assert_eq!(
        found.clashes.iter().map(|c| c.parts).collect::<Vec<_>>(),
        [[0, 1], [1, 2]]
    );
    assert_eq!((found.ignored, found.idle), (vec![1, 1, 0], vec![2]));
    assert!(
        "a | b | c".parse::<Ignore>().is_err()
            && " | b".parse::<Ignore>().is_err()
            && "".parse::<Ignore>().is_err()
    );
}

#[test]
fn open_surfaces_are_checked_as_far_as_they_go() {
    let block = cuboid([0.0; 3], [200.0; 3]);
    let open = without_face(&block, 2);
    // Something closed in the way of an open surface is found.
    let bar = cuboid([0.0, 0.0, 0.0], [600.0, 40.0, 40.0]);
    let found = check(vec![open.clone(), bar.clone()]);
    assert_eq!(
        (found.clashes.len(), &found.open[..]),
        (1, &[0][..]),
        "{found:?}"
    );
    // Two open surfaces through each other.
    let found = check(vec![open.clone(), without_face(&bar, 2)]);
    assert!(
        matches!(
            found.clashes[..],
            [Clash {
                kind: ClashKind::Through,
                ..
            }]
        ),
        "{found:?}"
    );
    // Something in an open box may be inside of it: that has to be said. Outside of it is clear.
    let small = |x: f64| cuboid([x, 0.0, 0.0], [20.0; 3]);
    let found = check(vec![open.clone(), small(0.0)]);
    assert_eq!(
        (found.clashes.len(), found.unsettled.len()),
        (0, 1),
        "{found:?}"
    );
    let found = check(vec![open, small(150.0)]);
    assert_eq!(
        (
            found.clashes.len(),
            found.unsettled.len(),
            found.touching.len()
        ),
        (0, 0, 0),
        "{found:?}"
    );
    // A room made of open walls has things in the box around it, but not inside its walls.
    let walls = [[-1000.0, 0.0], [1000.0, 0.0]]
        .map(|[x, y]| without_face(&cuboid([x, y, 0.0], [100.0, 3000.0, 2500.0]), 2));
    let room = Mesh::merge(&walls.iter().collect::<Vec<_>>()).unwrap();
    let found = check(vec![room, small(0.0)]);
    assert_eq!(
        (found.clashes.len(), found.unsettled.len()),
        (0, 0),
        "{found:?}"
    );
}

#[test]
fn meshes_from_files_may_be_untidy() {
    let block = cuboid([0.0; 3], [200.0; 3]);
    let bar = cuboid([0.0, 0.0, 90.0], [600.0, 40.0, 40.0]);
    let right = depth(vec![block.clone(), bar.clone()]);
    // Faces that share no corners, a third of them turned over, and a face with no area.
    let mut points: Vec<DVec3> = block
        .faces()
        .iter()
        .flatten()
        .map(|&i| block.vertices()[i as usize])
        .collect();
    let mut faces: Vec<[u32; 3]> = (0..12).map(|i| [3 * i, 3 * i + 1, 3 * i + 2]).collect();
    faces.iter_mut().step_by(3).for_each(|f| f.swap(0, 1));
    points.push(points[0]);
    faces.push([0, 1, 36]);
    let soup = Mesh::new(points, faces).unwrap();
    let found = check(vec![soup.clone(), bar.clone()]);
    assert!(found.open.is_empty(), "{found:?}");
    assert_eq!(depth(vec![soup, bar.clone()]), right);
    // Inside out.
    let flipped = Mesh::new(
        block.vertices().to_vec(),
        block.faces().iter().map(|f| [f[0], f[2], f[1]]).collect(),
    )
    .unwrap();
    assert_eq!(depth(vec![flipped, bar.clone()]), right);
    // Nothing at all is said to be nothing.
    let line = Mesh::new(
        vec![DVec3::ZERO, DVec3::X * 300.0, DVec3::X * 100.0],
        vec![[0, 1, 2]],
    )
    .unwrap();
    let found = check(vec![Mesh::empty(), bar, line]);
    assert_eq!((&found.empty[..], found.clashes.len()), (&[0, 2][..], 0));
}

#[test]
fn a_hollow_thing_is_hollow() {
    let shell = |inner: f64| {
        let hole = cuboid([0.0; 3], [inner; 3]);
        let hole = Mesh::new(
            hole.vertices().to_vec(),
            hole.faces().iter().map(|f| [f[0], f[2], f[1]]).collect(),
        )
        .unwrap();
        Mesh::merge(&[&cuboid([0.0; 3], [400.0; 3]), &hole]).unwrap()
    };
    let inside = cuboid([0.0; 3], [100.0; 3]);
    let found = check(vec![shell(300.0), inside.clone()]);
    assert_eq!(
        (
            found.clashes.len(),
            found.touching.len(),
            found.unsettled.len()
        ),
        (0, 0, 0),
        "{found:?}"
    );
    // The corners are deepest: 10 past the hole's in all three directions.
    assert!((depth(vec![shell(80.0), inside]) - 300f64.sqrt()).abs() < 0.2);
}

#[test]
fn round_things_that_fit_only_touch() {
    // A pin in its hole and a ball on a plate, meshed from exact solids.
    let mesh = |b: Brep| b.to_mesh(0.1).unwrap();
    let plate = Brep::difference(
        &Brep::box_centered(DVec3::ZERO, DVec3::new(200.0, 200.0, 30.0)).unwrap(),
        &Brep::cylinder(DVec3::new(0.0, 0.0, -50.0), 20.0, 100.0).unwrap(),
        0.01,
    )
    .unwrap();
    let pin = |r: f64| mesh(Brep::cylinder(DVec3::new(0.0, 0.0, -40.0), r, 80.0).unwrap());
    let found = check(vec![mesh(plate.clone()), pin(20.0)]);
    assert_eq!(
        (
            found.clashes.len(),
            found.touching.len(),
            found.unsettled.len()
        ),
        (0, 1, 0),
        "{found:?}"
    );
    assert_eq!(check(vec![mesh(plate.clone()), pin(23.0)]).clashes.len(), 1);
    let ball = |z: f64| mesh(Brep::sphere(DVec3::new(60.0, 60.0, 15.0 + z), 25.0).unwrap());
    let found = check(vec![mesh(plate.clone()), ball(25.0)]);
    assert_eq!(
        (found.clashes.len(), found.touching.len()),
        (0, 1),
        "{found:?}"
    );
    let sunk = depth(vec![mesh(plate), ball(20.0)]);
    assert!((sunk - 5.0).abs() < 0.2, "{sunk}");
}

#[test]
fn nothing_changes_far_from_the_origin_or_from_run_to_run() {
    let at = DVec3::new(6.65e8, 1.52e9, 2.0e4);
    let shapes = |by: DVec3| {
        let wall = turned(
            &cuboid([0.0, 0.0, 0.0], [5000.0, 200.0, 3000.0]),
            [0.0, 0.0, 1.0],
            33.0,
        );
        let ball = Mesh::sphere(DVec3::new(0.0, 0.0, 400.0), 150.0, 48, 24).unwrap();
        vec![
            wall.translate(by).unwrap(),
            ball.translate(by).unwrap(),
            cuboid([0.0, 0.0, 1550.0], [100.0; 3])
                .translate(by)
                .unwrap(),
        ]
    };
    let (near, far) = (check(shapes(DVec3::ZERO)), check(shapes(at)));
    assert_eq!(near, check(shapes(DVec3::ZERO)));
    assert_eq!(
        (near.clashes.len(), far.clashes.len()),
        (1, 1),
        "{near:?} {far:?}"
    );
    assert_eq!(near.touching, far.touching);
    assert!((near.clashes[0].at + at).distance(far.clashes[0].at) < 2.0);
}
