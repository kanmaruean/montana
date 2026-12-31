use std::io::Cursor;

use ::e57::{E57Writer, Quaternion, Record, RecordValue, Transform, Translation};
use glam::{DQuat, DVec2};

use super::*;
use crate::drawing::ViewFrame;
use crate::random::Rng;

const PLAIN_READ: ReadSpec = ReadSpec {
    scale: 1.0,
    thin: 0.0,
};

fn read(bytes: &[u8]) -> ScanFile {
    read_scan(bytes, PLAIN_READ).unwrap()
}

fn fails(bytes: &[u8]) -> String {
    read_scan(bytes, PLAIN_READ).unwrap_err().to_string()
}

// ------------------------------------------------------------------------------------------------
// Files
// ------------------------------------------------------------------------------------------------

const CORNERS: [[f64; 3]; 4] = [
    [0.0, 0.0, 0.0],
    [2.0, 0.0, 0.5],
    [2.0, 1.0, 0.0],
    [0.0, 1.0, -1.25],
];

/// A coloured square of four corners, as one face, in each of the three formats.
fn square_ply(format: &str) -> Vec<u8> {
    let mut out = format!(
        "ply\nformat {format} 1.0\ncomment made for a test\nobj_info none\nelement vertex 4\nproperty float x\nproperty double y\nproperty float z\nproperty float nx\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nelement extra 1\nproperty list uchar short things\nelement face 1\nproperty uchar flag\nproperty list uchar int vertex_indices\nend_header\n"
    )
    .into_bytes();
    let color = |i: usize| [10 * i as u8, 100, 250];
    if format == "ascii" {
        for (i, [x, y, z]) in CORNERS.iter().enumerate() {
            let [r, g, b] = color(i);
            out.extend(format!("{x} {y} {z} 0.5 {r} {g} {b}\n").bytes());
        }
        out.extend(b"2 7 -8\n9 4 0 1 2 3\n");
        return out;
    }
    let big = format == "binary_big_endian";
    let mut put = |bytes: &[u8]| {
        if big {
            out.extend(bytes.iter().rev())
        } else {
            out.extend(bytes)
        }
    };
    for (i, [x, y, z]) in CORNERS.iter().enumerate() {
        put(&(*x as f32).to_le_bytes());
        put(&y.to_le_bytes());
        put(&(*z as f32).to_le_bytes());
        put(&0.5f32.to_le_bytes());
        color(i).iter().for_each(|&c| put(&[c]));
    }
    put(&[2]);
    put(&7i16.to_le_bytes());
    put(&(-8i16).to_le_bytes());
    put(&[9]);
    put(&[4]);
    (0..4i32).for_each(|i| put(&i.to_le_bytes()));
    out
}

#[test]
fn every_kind_of_ply_reads_the_same() {
    for format in ["ascii", "binary_little_endian", "binary_big_endian"] {
        let file = read(&square_ply(format));
        assert_eq!(
            file.cloud.points(),
            CORNERS.map(DVec3::from_array),
            "{format}"
        );
        assert_eq!(file.cloud.colors().unwrap()[3], [30, 100, 250]);
        let mesh = file.mesh.unwrap();
        assert_eq!((mesh.vertices().len(), mesh.faces().len()), (4, 2));
        // A triangle has the mean colour of its corners.
        assert_eq!(mesh.face_colors().unwrap()[0], [10, 100, 250]);
        assert_eq!(file.notes, ["not read: 1 'extra'"]);
    }
}

#[test]
fn ply_headers_and_numbers_come_in_many_ways() {
    // Windows line ends, 16-bit colours, points without a place, a scale.
    let text = "ply\r\nformat ascii 1.0\r\ncomment TextureFile texture.png\r\nelement vertex 3\r\nproperty float32 x\r\nproperty float32 y\r\nproperty float32 z\r\nproperty uint16 red\r\nproperty uint16 green\r\nproperty uint16 blue\r\nend_header\r\n1 2 3 65535 0 32896\r\nnan 0 0 1 1 1\r\n4 5 6 0 0 0\r\n";
    let file = read_scan(
        text.as_bytes(),
        ReadSpec {
            scale: 1000.0,
            thin: 0.0,
        },
    )
    .unwrap();
    assert_eq!(
        file.cloud.points(),
        [
            DVec3::new(1000.0, 2000.0, 3000.0),
            DVec3::new(4000.0, 5000.0, 6000.0)
        ]
    );
    assert_eq!(file.cloud.colors().unwrap()[0], [255, 0, 128]);
    assert_eq!(file.measured, 2);
    assert!(
        file.notes[0].starts_with("1 points without a place")
            && file.notes[1].contains("picture file"),
        "{:?}",
        file.notes
    );

    // Only how strongly the light came back: greys, the weakest darkest.
    let text = "ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nproperty float scalar_Intensity\nend_header\n0 0 0 10\n1 0 0 30\n2 0 0 20\n";
    let greys: Vec<u8> = read(text.as_bytes())
        .cloud
        .colors()
        .unwrap()
        .iter()
        .map(|c| c[0])
        .collect();
    assert!(greys[0] < greys[2] && greys[2] < greys[1], "{greys:?}");

    // Colours as parts of 1.
    let text = "ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\nproperty float r\nproperty float g\nproperty float b\nend_header\n0 0 0 1 0.5 0\n";
    assert_eq!(
        read(text.as_bytes()).cloud.colors().unwrap(),
        [[255, 128, 0]]
    );
}

#[test]
fn damaged_ply_files_say_what_is_wrong() {
    let whole = square_ply("binary_little_endian");
    assert!(fails(&whole[..whole.len() - 3]).contains("cut off"));
    assert!(fails(&whole[..60]).contains("header"));
    let text = String::from_utf8(square_ply("ascii")).unwrap();
    assert!(fails(text.replace("4 0 1 2 3", "4 0 1 2 9").as_bytes()).contains("uses point 9"));
    assert!(
        fails(
            text.replace("property float z", "property float q")
                .as_bytes()
        )
        .contains("no x, y and z")
    );
    assert!(
        fails(
            text.replace("element vertex 4", "element vertex 99999999999")
                .as_bytes()
        )
        .contains("cut off")
    );
    assert!(fails(b"v 0 0 0\n").contains("neither a PLY nor an E57"));
    let none = "ply\nformat ascii 1.0\nelement vertex 0\nproperty float x\nproperty float y\nproperty float z\nend_header\n";
    assert!(fails(none.as_bytes()).contains("no points"));
    // Whatever a file is damaged to, it is read or refused, and nothing else.
    let mut rng = Rng::new(3);
    for source in [whole, square_ply("ascii"), square_ply("binary_big_endian")] {
        for _ in 0..3000 {
            let mut bytes = source.clone();
            for _ in 0..1 + rng.below(4) {
                let at = rng.below(bytes.len() as u64) as usize;
                bytes[at] = rng.below(256) as u8;
            }
            let _ = read_scan(&bytes, PLAIN_READ);
        }
    }
}

/// An E57 file with two scans: one with colours and no position, one with intensities, moved.
fn two_scans() -> Vec<u8> {
    let mut file = Cursor::new(Vec::new());
    let mut writer = E57Writer::new(&mut file, "file").unwrap();
    let xyz = [
        Record::CARTESIAN_X_F64,
        Record::CARTESIAN_Y_F64,
        Record::CARTESIAN_Z_F64,
    ];
    let mut first = xyz.to_vec();
    first.extend([
        Record::COLOR_RED_U8,
        Record::COLOR_GREEN_U8,
        Record::COLOR_BLUE_U8,
    ]);
    let mut points = writer.add_pointcloud("one", first).unwrap();
    points.set_name(Some("Hall".into()));
    let double = RecordValue::Double;
    points
        .add_point(vec![
            double(1.0),
            double(2.0),
            double(0.5),
            RecordValue::Integer(255),
            RecordValue::Integer(51),
            RecordValue::Integer(0),
        ])
        .unwrap();
    points.finalize().unwrap();
    let mut second = xyz.to_vec();
    second.push(Record::INTENSITY_UNIT_F32);
    let mut points = writer.add_pointcloud("two", second).unwrap();
    // A quarter turn to the left, then away.
    let q = DQuat::from_rotation_z(std::f64::consts::FRAC_PI_2);
    points.set_transform(Some(Transform {
        rotation: Quaternion {
            w: q.w,
            x: q.x,
            y: q.y,
            z: q.z,
        },
        translation: Translation {
            x: 10.0,
            y: 20.0,
            z: 1.5,
        },
    }));
    for (x, light) in [(1.0, 0.1), (3.0, 0.4)] {
        points
            .add_point(vec![
                double(x),
                double(0.0),
                double(0.0),
                RecordValue::Single(light),
            ])
            .unwrap();
    }
    points.finalize().unwrap();
    writer.finalize().unwrap();
    drop(writer);
    file.into_inner()
}

#[test]
fn e57_scans_are_put_where_their_scanner_stood_in_millimetres() {
    let bytes = two_scans();
    let file = read(&bytes);
    let expected = [
        DVec3::new(1000.0, 2000.0, 500.0),
        DVec3::new(10_000.0, 21_000.0, 1500.0),
        DVec3::new(10_000.0, 23_000.0, 1500.0),
    ];
    for (p, e) in file.cloud.points().iter().zip(expected) {
        assert!(p.distance(e) < 1e-9, "{p} is not {e}");
    }
    assert_eq!(file.cloud.colors().unwrap()[0], [255, 51, 0]);
    assert!(file.cloud.colors().unwrap()[1][0] < file.cloud.colors().unwrap()[2][0]);
    assert_eq!(file.stations, [DVec3::new(10_000.0, 20_000.0, 1500.0)]);
    assert_eq!(file.notes, ["scan 1 'Hall': 1 points", "scan 2: 2 points"]);

    assert!(fails(&bytes[..bytes.len() - 1024]).contains("cut off"));
    assert!(fails(&bytes[..20]).contains("cut off"));
    let mut rng = Rng::new(5);
    for _ in 0..1500 {
        let mut bad = bytes.clone();
        for _ in 0..1 + rng.below(3) {
            let at = rng.below(bad.len() as u64) as usize;
            bad[at] = rng.below(256) as u8;
        }
        let _ = read_scan(&bad, PLAIN_READ);
    }
}

#[test]
fn thinning_keeps_measured_points_and_their_colours() {
    let mut rng = Rng::new(1);
    let points: Vec<DVec3> = (0..20_000)
        .map(|_| rng.in_box(DVec3::splat(-5.0), DVec3::splat(5.0)))
        .collect();
    let colors = (0..points.len()).map(|i| [(i % 256) as u8; 3]).collect();
    let cloud = PointCloud::new(points.clone(), Some(colors)).unwrap();
    let thin = cloud.thinned(1.0);
    assert_eq!(thin.len(), 1000);
    for (p, c) in thin.points().iter().zip(thin.colors().unwrap()) {
        let i = points.iter().position(|q| q == p).unwrap();
        assert_eq!(c[0], (i % 256) as u8);
    }
    assert_eq!(
        (cloud.at_most(5000).len(), cloud.at_most(30_000).len()),
        (5000, 20_000)
    );
    let both =
        PointCloud::merged(&[&thin, &PointCloud::new(vec![DVec3::ZERO], None).unwrap()]).unwrap();
    assert_eq!((both.len(), both.colors().unwrap()[1000]), (1001, PLAIN));
    assert!(PointCloud::new(vec![DVec3::NAN], None).is_err());
}

// ------------------------------------------------------------------------------------------------
// A room with known sizes
// ------------------------------------------------------------------------------------------------

/// Points on the inside of a room of 5000 x 3600 x 2600 with a door opening 900 wide in the wall at
/// y = 0, from x = 1000, and a table; `noise` off the surfaces.
fn room(noise: f64) -> Vec<DVec3> {
    let mut rng = Rng::new(7);
    let mut points = Vec::new();
    let mut sheet = |at: DVec3, u: DVec3, v: DVec3, points: &mut Vec<DVec3>| {
        let n = u.cross(v).normalize();
        for _ in 0..(u.length() * v.length() / 900.0) as usize {
            // Three uniform draws are close to a normal one.
            let off = (0..3).map(|_| rng.next_f64() - 0.5).sum::<f64>() * 2.0 * noise;
            points.push(at + u * rng.next_f64() + v * rng.next_f64() + n * off);
        }
    };
    let (x, y, z) = (DVec3::X * 5000.0, DVec3::Y * 3600.0, DVec3::Z * 2600.0);
    for (at, u, v) in [
        (DVec3::ZERO, y, z),
        (x, y, z),
        (DVec3::ZERO, x, z),
        (y, x, z),
        (DVec3::ZERO, x, y),
        (z, x, y),
    ] {
        sheet(at, u, v, &mut points);
    }
    sheet(
        DVec3::new(3000.0, 2000.0, 740.0),
        DVec3::X * 1400.0,
        DVec3::Y * 800.0,
        &mut points,
    );
    points.retain(|p| !(p.y.abs() < 100.0 && p.x > 1000.0 && p.x < 1900.0 && p.z < 2100.0));
    points
}

#[test]
fn a_known_width_gives_the_size() {
    let points: Vec<DVec3> = room(8.0)
        .iter()
        .map(|p| p * 0.0037 + DVec3::new(5.0, -2.0, 9.0))
        .collect();
    let at = |p: [f64; 3]| DVec3::from_array(p) * 0.0037 + DVec3::new(5.0, -2.0, 9.0);
    // The places are 60 and 40 mm off the walls and not opposite each other.
    let (a, b) = (at([60.0, 1500.0, 1200.0]), at([4960.0, 1800.0, 1500.0]));
    let square = measure(&points, a, b, 400.0 * 0.0037).unwrap();
    assert!(square.square);
    let scale = true_scale(&[square.distance], &[5000.0]).unwrap();
    assert!((scale * 0.0037 - 1.0).abs() < 2e-4, "{scale}");
    // From place to place it is as far as it looks.
    assert_eq!(measure(&points, a, b, 0.0).unwrap().distance, a.distance(b));
    let err = |r: Result<Measured>| r.unwrap_err().to_string();
    assert!(
        err(measure(
            &points,
            a,
            at([2500.0, 0.0, 2300.0]),
            200.0 * 0.0037
        ))
        .contains("out of parallel")
    );
    assert!(
        err(measure(&points, a, at([2500.0, 1000.0, 1300.0]), 0.5))
            .contains("points of the scan lie within")
    );
    // Two distances that don't agree: the best fit lies between, nearer the longer one.
    let scale = true_scale(&[1.0, 3.0], &[1100.0, 3000.0]).unwrap();
    assert!((scale - 1010.0).abs() < 1e-9);
    assert!(true_scale(&[0.0], &[5.0]).is_err() && true_scale(&[1.0], &[-5.0]).is_err());
}

#[test]
fn furniture_against_a_wall_does_not_move_it() {
    let mut rng = Rng::new(2);
    let mut points: Vec<DVec3> = (0..1000)
        .map(|_| DVec3::new(rng.next_f64() * 4.0 - 2.0, rng.next_f64(), rng.next_f64()))
        .collect();
    // As many points again up to half a metre in front of it.
    points.extend((0..1000).map(|_| {
        DVec3::new(
            20.0 + 500.0 * rng.next_f64(),
            1000.0 * rng.next_f64(),
            1000.0 * rng.next_f64(),
        )
    }));
    points
        .iter_mut()
        .take(1000)
        .for_each(|p| *p = DVec3::new(p.x, p.y * 1000.0, p.z * 1000.0));
    let fit = fit::plane_of_most(&points).unwrap();
    assert!(
        fit.normal.x.abs() > 0.9999 && fit.center.x.abs() < 1.0,
        "{fit:?}"
    );
}

#[test]
fn a_scan_lying_any_way_round_is_stood_upright() {
    let points = room(8.0);
    for (i, tip) in [(0, 0.0), (1, 0.3), (2, -0.4)] {
        let turn = DQuat::from_rotation_x(-std::f64::consts::FRAC_PI_2)
            * DQuat::from_rotation_x(tip)
            * DQuat::from_rotation_z(0.35 * i as f64);
        let away = DVec3::new(3e6, -5e6, 100.0);
        let moved: Vec<DVec3> = points.iter().map(|&p| turn * p + away).collect();
        // Up is roughly known: as it was before the scan was tipped.
        let up = DQuat::from_rotation_x(-std::f64::consts::FRAC_PI_2) * DVec3::Z;
        let spec = LevelSpec {
            up,
            floor: Vec::new(),
            tilt: true,
            turn: true,
            add_turn_deg: 0.0,
        };
        let level = find_level(&moved, &spec).unwrap();
        let normal = turn * DVec3::Z;
        assert!(
            level.plane.normal().dot(normal) > 0.05f64.to_radians().cos(),
            "{:?}",
            level.plane
        );
        let wall = level
            .plane
            .x_axis()
            .dot(turn * DVec3::X)
            .abs()
            .max(level.plane.x_axis().dot(turn * DVec3::Y).abs());
        assert!(wall > 0.04f64.to_radians().cos(), "{wall}");
        // On the floor, below the middle of the room.
        let origin = turn.inverse() * (level.plane.origin() - away);
        assert!(
            origin.distance(DVec3::new(2500.0, 1800.0, 0.0)) < 10.0,
            "{origin}"
        );
        assert!(
            (level.tilt_deg - f64::abs(tip).to_degrees()).abs() < 0.1 && level.notes.is_empty(),
            "{level:?}"
        );

        // The same from three places on the floor, with the wrong side taken for up.
        let floor = [
            [500.0, 500.0, 0.0],
            [4500.0, 500.0, 0.0],
            [500.0, 3000.0, 0.0],
        ]
        .map(|p| turn * DVec3::from_array(p) + away);
        let level = find_level(
            &moved,
            &LevelSpec {
                floor: floor.to_vec(),
                ..spec
            },
        )
        .unwrap();
        assert!(level.plane.normal().dot(normal) > 0.05f64.to_radians().cos());
    }
    let level = |floor: Vec<DVec3>, tilt: bool| {
        find_level(
            &points,
            &LevelSpec {
                up: DVec3::new(0.0, 0.02, 1.0),
                floor,
                tilt,
                turn: true,
                add_turn_deg: 90.0,
            },
        )
    };
    // An exact up is kept as it is, and a turn asked for is added.
    let kept = level(Vec::new(), false).unwrap();
    assert!(
        kept.plane
            .normal()
            .distance(DVec3::new(0.0, 0.02, 1.0).normalize())
            < 1e-12
            && kept.tilt_deg < 1e-6
    );
    assert!(
        kept.plane.x_axis().y < -0.99,
        "turned a quarter to the left, what lay along -y lies along x"
    );
    assert!(
        level(vec![DVec3::ZERO, DVec3::X, DVec3::X * 2.0], true)
            .unwrap_err()
            .to_string()
            .contains("one line")
    );
    assert!(
        find_level(
            &points[..20],
            &LevelSpec {
                up: DVec3::Z,
                floor: Vec::new(),
                tilt: true,
                turn: true,
                add_turn_deg: 0.0
            }
        )
        .is_err()
    );
}

#[test]
fn a_thing_without_flat_surfaces_is_levelled_by_three_places() {
    // Points anywhere in a ball that stands on the plane x = 0.
    let mut rng = Rng::new(4);
    let points: Vec<DVec3> = std::iter::repeat_with(|| rng.in_box(DVec3::splat(-1.0), DVec3::ONE))
        .filter(|p| p.length() < 1.0)
        .take(3000)
        .map(|p| 500.0 * (p + DVec3::X))
        .collect();
    let mut spec = LevelSpec {
        up: DVec3::new(1.0, 0.2, 0.0),
        floor: Vec::new(),
        tilt: true,
        turn: true,
        add_turn_deg: 0.0,
    };
    assert!(find_level(&points, &spec).is_err());
    spec.floor = vec![DVec3::ZERO, DVec3::Y * 300.0, DVec3::Z * 300.0];
    let level = find_level(&points, &spec).unwrap();
    assert!(
        level.plane.normal().distance(DVec3::X) < 1e-9 && level.plane.origin().x.abs() < 1e-9,
        "{level:?}"
    );
}

#[test]
fn what_stands_on_the_floor_does_not_lift_it() {
    let mut points = room(4.0);
    let floor = points.iter().filter(|p| p.z.abs() < 20.0).count();
    let mut rng = Rng::new(9);
    points.extend(
        (0..floor * 6 / 10).map(|_| rng.in_box(DVec3::ZERO, DVec3::new(5000.0, 3600.0, 60.0))),
    );
    let spec = LevelSpec {
        up: DVec3::Z,
        floor: Vec::new(),
        tilt: true,
        turn: false,
        add_turn_deg: 0.0,
    };
    for tilt in [true, false] {
        let level = find_level(
            &points,
            &LevelSpec {
                tilt,
                ..spec.clone()
            },
        )
        .unwrap();
        assert!(
            level.plane.origin().z.abs() < 2.0 && level.tilt_deg < 0.05 && level.floor_off < 10.0,
            "{level:?}"
        );
    }
}

fn plan(tolerance: f64) -> SliceSpec {
    SliceSpec {
        origin: DVec3::Z * 1200.0,
        frame: ViewFrame::looking(DVec3::NEG_Z).unwrap(),
        thickness: 100.0,
        tolerance,
        gap: 150.0,
        min_length: 200.0,
        dot: 5.0,
    }
}

#[test]
fn a_plan_has_the_walls_and_the_door_opening() {
    let cloud = PointCloud::new(room(8.0), None).unwrap();
    let cut = slice(&[&cloud], &[], &plan(20.0)).unwrap();
    assert!(
        cut.on_lines > 0.97 && cut.off < 8.0,
        "{} {}",
        cut.on_lines,
        cut.off
    );
    // Three whole walls and two pieces, which end in shared corners and at the opening.
    assert_eq!(cut.lines.len(), 5, "{:?}", cut.lines);
    let near = |p: DVec2, x: f64, y: f64, within: f64| p.distance(DVec2::new(x, y)) < within;
    for (x, y) in [(0.0, 0.0), (5000.0, 0.0), (5000.0, 3600.0), (0.0, 3600.0)] {
        let ends: Vec<DVec2> = cut
            .lines
            .iter()
            .flatten()
            .copied()
            .filter(|&p| near(p, x, y, 5.0))
            .collect();
        assert_eq!(ends.len(), 2, "at {x}, {y}: {:?}", cut.lines);
        assert!(ends[0].distance(ends[1]) < 1e-9);
    }
    for x in [1000.0, 1900.0] {
        assert_eq!(
            cut.lines
                .iter()
                .flatten()
                .filter(|&&p| near(p, x, 0.0, 60.0))
                .count(),
            1,
            "{:?}",
            cut.lines
        );
    }
    // Every point is under a mark.
    let area: f64 = cut
        .marks
        .iter()
        .flatten()
        .map(|l| {
            crate::drawing::Path {
                vertices: l.iter().map(|&p| (p, 0.0)).collect(),
                closed: true,
            }
            .area()
        })
        .sum();
    let squares: CellSet<[i64; 2]> = cut
        .cloud
        .points()
        .iter()
        .map(|p| (p.truncate() / 5.0).floor().to_array().map(|v| v as i64))
        .collect();
    assert!(
        (area.abs() - 25.0 * squares.len() as f64).abs() < 1e-6,
        "{area} {}",
        squares.len()
    );
}

#[test]
fn a_surface_is_cut_where_it_is() {
    let mesh = Mesh::box_centered(
        DVec3::new(0.0, 0.0, 1000.0),
        DVec3::new(4000.0, 3000.0, 2500.0),
    )
    .unwrap();
    let cut = slice(&[], &[&mesh], &plan(5.0)).unwrap();
    assert_eq!(cut.lines.len(), 4);
    for p in cut.lines.iter().flatten() {
        assert!(
            (p.abs() - DVec2::new(2000.0, 1500.0)).length() < 0.05,
            "{p}"
        );
    }
    assert!(cut.off < 0.5);
    let above = SliceSpec {
        origin: DVec3::Z * 9000.0,
        ..plan(5.0)
    };
    let none = slice(&[], &[&mesh], &above).unwrap();
    assert!(none.cloud.is_empty() && none.lines.is_empty() && none.marks.is_empty());
}

#[test]
fn a_mark_with_a_hole_keeps_it() {
    // A ring of squares, and one that touches it at a corner only.
    let ring = [
        [0, 0],
        [1, 0],
        [2, 0],
        [2, 1],
        [2, 2],
        [1, 2],
        [0, 2],
        [0, 1],
        [3, 3],
    ];
    let points: Vec<DVec3> = ring
        .iter()
        .map(|&[x, y]| DVec3::new(f64::from(x) + 0.5, f64::from(y) + 0.5, 0.0))
        .collect();
    let cloud = PointCloud::new(points, None).unwrap();
    let cut = slice(
        &[&cloud],
        &[],
        &SliceSpec {
            origin: DVec3::ZERO,
            dot: 1.0,
            ..plan(1.0)
        },
    )
    .unwrap();
    let corners: Vec<Vec<usize>> = cut
        .marks
        .iter()
        .map(|r| r.iter().map(Vec::len).collect())
        .collect();
    assert_eq!(corners, [vec![4, 4], vec![4]]);
}

#[test]
fn a_picture_shows_the_nearest_points_at_their_place() {
    // A red floor of 1000 x 500, a blue table over a part of it, and a green ceiling.
    let mut points = Vec::new();
    let mut colors = Vec::new();
    let mut add = |[x0, x1, y0, y1]: [i32; 4], z: f64, color: [u8; 3]| {
        for x in (x0..x1).step_by(5) {
            for y in (y0..y1).step_by(5) {
                points.push(DVec3::new(f64::from(x) + 2.5, f64::from(y) + 2.5, z));
                colors.push(color);
            }
        }
    };
    add([0, 1000, 0, 500], 0.0, [200, 0, 0]);
    add([100, 300, 100, 200], 700.0, [0, 0, 200]);
    add([0, 1000, 0, 500], 2400.0, [0, 200, 0]);
    let cloud = PointCloud::new(points, Some(colors)).unwrap();
    let spec = PictureSpec {
        frame: ViewFrame::looking(DVec3::NEG_Z).unwrap(),
        origin: Some(DVec3::Z * 1000.0),
        depth: 0.0,
        pixel: 10.0,
    };
    let shown = picture(&cloud, &spec).unwrap();
    assert_eq!(
        (shown.at, shown.size, shown.pixels),
        (DVec2::ZERO, DVec2::new(1000.0, 500.0), [100, 50])
    );
    let image = crate::drawing::Image::read("a.png", shown.png).unwrap();
    // Rows run from the top.
    let color = |x: usize, y: usize| &image.rgba[4 * ((49 - y) * 100 + x)..][..4];
    assert_eq!(
        (color(50, 40), color(15, 15), color(35, 15)),
        (
            &[200, 0, 0, 255][..],
            &[0, 0, 200, 255][..],
            &[200, 0, 0, 255][..]
        )
    );
    // The right size of pixel for points 5 apart.
    let auto = picture(
        &cloud,
        &PictureSpec {
            pixel: 0.0,
            origin: None,
            ..spec.clone()
        },
    )
    .unwrap();
    assert!((1.0..=5.0).contains(&auto.pixel), "{}", auto.pixel);
    let below = PictureSpec {
        origin: Some(DVec3::Z * -5.0),
        ..spec.clone()
    };
    assert!(
        picture(&cloud, &below)
            .unwrap_err()
            .to_string()
            .contains("no points")
    );
    let shallow = picture(
        &cloud,
        &PictureSpec {
            depth: 500.0,
            ..spec
        },
    )
    .unwrap();
    assert_eq!(shallow.points, 40 * 20);
}

#[test]
fn a_surface_is_covered_with_points_for_its_picture() {
    let mesh = Mesh::plane(DVec3::ZERO, 1000.0, 600.0, 1, 1).unwrap();
    let points = surface_points(&[&mesh], 10.0).unwrap();
    let spec = PictureSpec {
        frame: ViewFrame::looking(DVec3::NEG_Z).unwrap(),
        origin: None,
        depth: 0.0,
        pixel: 10.0,
    };
    let shown = picture(&points, &spec).unwrap();
    let image = crate::drawing::Image::read("a.png", shown.png).unwrap();
    assert!(!image.is_transparent());
}

#[test]
fn multiple_vertex_sections_and_unusual_colours_stay_safe() {
    // Two vertex elements (only the second has colours) and two face elements (only the second has
    // face colours): neither indexing nor face-colour counts may go out of step.
    let ply = "\
ply
format ascii 1.0
element vertex 3
property float x
property float y
property float z
element vertex 1
property float x
property float y
property float z
property int red
property int green
property int blue
element face 1
property list uchar int vertex_indices
element face 1
property list uchar int vertex_indices
property uchar red
property uchar green
property uchar blue
end_header
0 0 0
1 0 0
0 1 0
1 1 0 200 100 50
3 0 1 2
3 1 3 2 10 20 30
";
    let file = read(ply.as_bytes());
    assert_eq!(file.cloud.len(), 4);
    assert_eq!(file.cloud.colors().unwrap()[3], [200, 100, 50]);
    let mesh = file.mesh.unwrap();
    assert_eq!(mesh.faces().len(), 2);
    assert_eq!(mesh.face_colors().unwrap()[1], [10, 20, 30]);

    // All-NaN intensity is not turned into grey colours.
    let nan_intensity = "\
ply
format ascii 1.0
element vertex 2
property float x
property float y
property float z
property float intensity
end_header
0 0 0 nan
1 0 0 nan
";
    let file = read(nan_intensity.as_bytes());
    assert!(file.cloud.colors().is_none());
    assert!(file.notes.is_empty());

    // Extreme finite intensities must not overflow f32 when stretching to greys.
    let wide = super::greys(&[-1e38f32, 0.0, 1e38f32]);
    assert!(wide[0][0] < wide[1][0] && wide[1][0] < wide[2][0], "{wide:?}");
}

#[test]
fn extreme_coordinates_nan_thinning_and_zero_cap_stay_safe() {
    let far = PointCloud::new(
        vec![DVec3::new(1e12, 0.0, 0.0), DVec3::new(1e12 + 1.0, 0.0, 0.0)],
        None,
    )
    .unwrap();
    assert_eq!(far.thinned(f64::NAN).len(), 2);
    assert_eq!(far.at_most(0).len(), 0);
    let cut = slice(
        &[&far],
        &[],
        &SliceSpec {
            origin: DVec3::new(1e12, 0.0, 0.0),
            dot: 1e-7,
            ..plan(1.0)
        },
    )
    .unwrap();
    assert_eq!(cut.cloud.len(), 2);
    assert!(
        slice(
            &[&far],
            &[],
            &SliceSpec {
                origin: DVec3::NAN,
                ..plan(1.0)
            }
        )
        .is_err()
    );
    assert!(measure(far.points(), DVec3::NAN, DVec3::ZERO, 0.0).is_err());

    // Rendering a point cloud alone works across views.
    let mut png = Vec::new();
    crate::render::render_scene_png(
        &Mesh::empty(),
        &[&far],
        crate::render::RenderOptions {
            width: 64,
            height: 64,
            ..Default::default()
        },
        &mut png,
    )
    .unwrap();
    assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"));
}
