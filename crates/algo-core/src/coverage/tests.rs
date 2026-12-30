use std::f64::consts::PI;

use glam::{DVec2, DVec3};

use super::*;
use crate::random::Rng;

fn flat(points: &[(f64, f64)], closed: bool) -> Polyline {
    Polyline::new(points.iter().map(|&(x, y)| DVec3::new(x, y, 0.0)).collect(), closed).unwrap()
}

fn rectangle(w: f64, h: f64) -> Polyline {
    flat(&[(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)], true)
}

fn down(x: f64, y: f64, z: f64, angle_deg: f64) -> Device {
    Device {
        at: DVec3::new(x, y, z),
        aim: DVec3::NEG_Z,
        shape: BeamShape::Round,
        angle_deg,
        vertical_angle_deg: None,
        roll_deg: 0.0,
        min_distance: 0.0,
        max_distance: None,
    }
}

fn cover(area: Option<&Polyline>, obstacles: &[&Polyline], devices: &[Device], height: f64) -> Coverage {
    coverage(&Room::new(area, obstacles).unwrap(), devices, height).unwrap()
}

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} is not {b} within {tol}");
}

fn holds(shape: &[Polyline], p: DVec2) -> bool {
    shape.iter().fold(false, |odd, c| odd != overlay::inside(&c.points().iter().map(|p| p.truncate()).collect::<Vec<_>>(), p))
}

#[test]
fn spots_have_the_radius_of_the_full_angle() {
    // Ears 1.2 m up under a 3.2 m ceiling: 90 degrees from edge to edge reach as far as it is down.
    close(spot_radius(2000.0, 90.0, None).unwrap(), 2000.0, 1e-9);
    close(spot_radius(2000.0, 120.0, None).unwrap(), 2000.0 * 3f64.sqrt(), 1e-9);
    // 3-4-5: a range of 5 from 4 up.
    close(spot_radius(4.0, 170.0, Some(5.0)).unwrap(), 3.0, 1e-12);
    for (drop, angle, far) in [(0.0, 90.0, None), (-1.0, 90.0, None), (2.0, 180.0, None), (2.0, 0.0, None), (2.0, 90.0, Some(2.0))] {
        assert!(spot_radius(drop, angle, far).is_err());
    }
    let c = cover(None, &[], &[down(5.0, 7.0, 3.2, 90.0)], 1.2);
    let points = c.outlines[0][0].points();
    assert!(points.iter().all(|p| (p.truncate().distance(DVec2::new(5.0, 7.0)) - 2.0).abs() < 1e-12 && p.z == 1.2));
    close(c.areas[0], 4.0 * PI, 4.0 * PI * 4e-4);
    assert!(c.covered_percent.is_none() && c.gaps.is_empty());
}

#[test]
fn tilted_cones_make_ellipses() {
    // 60 degrees round, aimed 30 degrees off straight down from 3 up: the edges come down at 0
    // and 60 degrees, so the ellipse runs from 0 to 3 tan 60. Its half axes are
    // a = h sin 60 / (2 (cos² 30 - sin² 30)) = 2.598 and b = h sin 30 / sqrt(cos² 30 - sin² 30) = 2.1213.
    let mut d = down(0.0, 0.0, 3.0, 60.0);
    d.aim = DVec3::new(0.5, 0.0, -0.75f64.sqrt());
    let c = cover(None, &[], &[d.clone()], 0.0);
    let xs: Vec<f64> = c.outlines[0][0].points().iter().map(|p| p.x).collect();
    let ys: Vec<f64> = c.outlines[0][0].points().iter().map(|p| p.y).collect();
    let most = |v: &[f64]| v.iter().copied().fold(f64::MIN, f64::max);
    close(most(&xs), 3.0 * 3f64.sqrt(), 1e-3);
    close(-most(&xs.iter().map(|x| -x).collect::<Vec<_>>()), 0.0, 1e-3);
    close(most(&ys), 4.5f64.sqrt(), 1e-3);
    let area = PI * (1.5 * 3f64.sqrt()) * 4.5f64.sqrt();
    close(c.areas[0], area, area * 1e-3);
    // Aimed 60 degrees off, its upper edge is level: no end without a range or walls.
    d.aim = DVec3::new(0.75f64.sqrt(), 0.0, -0.5);
    let room = Room::new(None, &[]).unwrap();
    let err = coverage(&room, &[d.clone()], 0.0).unwrap_err().to_string();
    assert!(err.contains("device 1") && err.contains("max_distance"), "{err}");
    d.max_distance = Some(10.0);
    let c = cover(None, &[], &[d], 0.0);
    // The range ends on the floor sqrt(100 - 9) away.
    close(most(&c.outlines[0][0].points().iter().map(|p| p.truncate().length()).collect::<Vec<_>>()), 91f64.sqrt(), 1e-9);
}

#[test]
fn a_camera_sees_a_trapezium() {
    // 3 up, 90 degrees wide and 40 high, looking 45 degrees down along x: the picture's lower
    // edge lands at 3 tan 25 and its upper one at 3 tan 65. Points at the edge of the picture
    // lie as far aside as they are ahead along the axis: (x + 3) / sqrt 2.
    let mut d = down(0.0, 0.0, 3.0, 90.0);
    d.shape = BeamShape::Rectangular;
    d.vertical_angle_deg = Some(40.0);
    d.aim = DVec3::new(1.0, 0.0, -1.0);
    let c = cover(None, &[], &[d.clone()], 0.0);
    let points = c.outlines[0][0].points();
    assert_eq!(points.len(), 4, "{points:?}");
    let (near, far) = (3.0 * 25f64.to_radians().tan(), 3.0 * 65f64.to_radians().tan());
    for (x, y) in [(near, 1.0), (near, -1.0), (far, 1.0), (far, -1.0)] {
        let corner = DVec2::new(x, y * (x + 3.0) / 2f64.sqrt());
        assert!(points.iter().any(|p| p.truncate().distance(corner) < 1e-9), "{corner} is missing in {points:?}");
    }
    // Straight down it is a rectangle, 90 degrees along x and 40 along y; rolled, it turns.
    d.aim = DVec3::NEG_Z;
    let low = 3.0 * 20f64.to_radians().tan();
    let c = cover(None, &[], &[d.clone()], 0.0);
    assert!(c.outlines[0][0].points().iter().all(|p| (p.x.abs() - 3.0).abs() < 1e-9 && (p.y.abs() - low).abs() < 1e-9));
    d.roll_deg = 90.0;
    let c = cover(None, &[], &[d], 0.0);
    assert!(c.outlines[0][0].points().iter().all(|p| (p.y.abs() - 3.0).abs() < 1e-9 && (p.x.abs() - low).abs() < 1e-9));
}

#[test]
fn viewing_distances_are_bands_in_front_of_a_screen() {
    // At eye level the band between 2 and 6 over 120 degrees is a third of a ring.
    let mut d = down(0.0, 0.0, 1.2, 120.0);
    (d.aim, d.min_distance, d.max_distance) = (DVec3::Y, 2.0, Some(6.0));
    for shape in [BeamShape::Round, BeamShape::Rectangular] {
        let c = cover(None, &[], &[Device { shape, ..d.clone() }], 1.2);
        let third = PI * (36.0 - 4.0) / 3.0;
        close(c.areas[0], third, third * 1e-3);
        assert!(!holds(&c.outlines[0], DVec2::new(0.0, 1.9)) && holds(&c.outlines[0], DVec2::new(0.0, 2.1)));
    }
    // All round it is a ring: an outline with a hole.
    let ring = Device { angle_deg: 360.0, ..d.clone() };
    let c = cover(None, &[], &[ring], 1.2);
    assert_eq!(c.outlines[0].len(), 2);
    close(c.areas[0], 32.0 * PI, 0.1);
    // Half a turn is everything in front.
    let c = cover(None, &[], &[Device { angle_deg: 180.0, ..d }], 1.2);
    close(c.areas[0], 16.0 * PI, 0.05);
}

#[test]
fn walls_stop_what_a_device_covers() {
    // An L: the device in the lower arm can't see round the inside corner at (4, 4).
    let l = flat(&[(0.0, 0.0), (10.0, 0.0), (10.0, 4.0), (4.0, 4.0), (4.0, 10.0), (0.0, 10.0)], true);
    let all = Device { angle_deg: 360.0, ..down(8.0, 2.0, 3.0, 360.0) };
    let c = cover(Some(&l), &[], std::slice::from_ref(&all), 0.0);
    // The line from (8, 2) past (4, 4) meets the left wall at y = 6: what is hidden is the
    // trapezium above it, (4 + 6) / 2 * 4 = 20 less, of 64.
    close(c.areas[0], 64.0 - 20.0, 1e-9);
    close(c.covered_percent.unwrap(), 100.0 * 44.0 / 64.0, 1e-9);
    assert_eq!(c.gaps.len(), 1);
    // A column 1 x 1 in a 10 x 10 room, seen from the middle of the lower wall: its shadow runs from
    // its near corners (4.5, 4) and (5.5, 4) to the far wall at 5 -+ 1.25.
    let room = rectangle(10.0, 10.0);
    let column = flat(&[(4.5, 4.0), (5.5, 4.0), (5.5, 5.0), (4.5, 5.0)], true);
    let on_wall = Device { at: DVec3::new(5.0, 0.0, 2.0), ..all.clone() };
    let c = cover(Some(&room), &[&column], std::slice::from_ref(&on_wall), 0.0);
    let shadow = (1.0 + 2.5) / 2.0 * 6.0;
    close(c.areas[0], 100.0 - shadow, 1e-9);
    close(c.covered_percent.unwrap(), 100.0 * (100.0 - shadow) / 99.0, 1e-9);
    // A screen hides the same and takes no floor.
    let screen = flat(&[(4.5, 4.0), (5.5, 4.0)], false);
    let c = cover(Some(&room), &[&screen], &[on_wall], 0.0);
    close(c.covered_percent.unwrap(), 100.0 - shadow, 1e-9);
}

/// A wall hides what is behind it whichever way it runs, also when its corners are out of range.
#[test]
fn devices_on_walls_cover_nothing_behind_them() {
    // Halfway along a wall, in a corner, on a column's side and on its corner, reaching 5.
    let places = [((50.0, 0.0), 0.5), ((0.0, 0.0), 0.25), ((40.0, 15.0), 0.5), ((30.0, 15.0), 0.75)];
    for deg in [0.0, 0.2, 0.39, 9.7, 33.25, 89.8, 180.3] {
        let turn = DVec2::from_angle(f64::to_radians(deg));
        let turned = |points: [(f64, f64); 4]| flat(&points.map(|p| turn.rotate(p.into()).into()), true);
        let area = turned([(0.0, 0.0), (100.0, 0.0), (100.0, 40.0), (0.0, 40.0)]);
        let column = turned([(30.0, 15.0), (50.0, 15.0), (50.0, 25.0), (30.0, 25.0)]);
        let room = Room::new(Some(&area), &[&column]).unwrap();
        for (at, share) in places {
            let p = turn.rotate(at.into());
            let c = coverage(&room, &[Device { max_distance: Some(5.0), ..down(p.x, p.y, 0.0, 360.0) }], 0.0).unwrap();
            for p in c.outlines[0].iter().flat_map(|o| o.points()).map(|p| p.truncate() - room.middle) {
                assert!(room.holds(p) || room.clearance(p) < 1e-9, "{deg} degrees, {at:?}: {} behind a wall", room.clearance(p));
            }
            let whole = share * 25.0 * PI;
            close(c.areas[0], whole, whole * 4e-4);
            close(c.covered_percent.unwrap(), 100.0 * c.areas[0] / (4000.0 - 200.0), 1e-9);
        }
    }
}

#[test]
fn devices_that_cannot_be_are_refused_or_noted() {
    let area = rectangle(10.0, 10.0);
    let column = flat(&[(4.0, 4.0), (6.0, 4.0), (6.0, 6.0), (4.0, 6.0)], true);
    let screen = flat(&[(1.0, 1.0), (1.0, 3.0)], false);
    let room = Room::new(Some(&area), &[&column, &screen]).unwrap();
    let says = |d: Device| coverage(&room, &[down(8.0, 8.0, 3.0, 90.0), d], 0.0).unwrap_err().to_string();
    assert!(says(down(11.0, 5.0, 3.0, 90.0)).contains("device 2 (counted from 1) stands outside"));
    assert!(says(down(5.0, 5.0, 3.0, 90.0)).contains("inside an obstacle"));
    assert!(says(down(1.0, 2.0, 3.0, 90.0)).contains("open curve"));
    assert!(says(down(8.0, 5.0, 3.0, 200.0)).contains("full angle"));
    assert!(says(Device { aim: DVec3::ZERO, ..down(8.0, 5.0, 3.0, 90.0) }).contains("no direction"));
    assert!(says(Device { min_distance: 5.0, max_distance: Some(4.0), ..down(8.0, 5.0, 3.0, 90.0) }).contains("no range"));
    let notes = |d: Device| coverage(&room, &[d], 1.0).unwrap().notes.join("");
    assert!(notes(down(8.0, 5.0, 0.5, 90.0)).contains("looks away"));
    assert!(notes(Device { max_distance: Some(1.5), ..down(8.0, 5.0, 3.0, 90.0) }).contains("ends before"));
    assert!(Room::new(Some(&flat(&[(0.0, 0.0), (4.0, 4.0), (4.0, 0.0), (0.0, 4.0)], true)), &[]).is_err());
    assert!(Room::new(Some(&flat(&[(0.0, 0.0), (4.0, 0.0), (4.0, 4.0)], false)), &[]).is_err());
    assert!(Room::new(Some(&column), &[&area]).is_err());
}

fn placed(area: &Polyline, obstacles: &[&Polyline], radius: f64, pattern: Pattern, overlap: Overlap) -> (Layout, Coverage) {
    let room = Room::new(Some(area), obstacles).unwrap();
    let l = layout(&room, radius, pattern, overlap, None, 0.0).unwrap();
    // A cone of 90 degrees covers as far aside as it is high.
    let devices: Vec<Device> = l.points.iter().map(|p| down(p.x, p.y, room.level() + radius, 90.0)).collect();
    let c = coverage(&room, &devices, 0.0).unwrap();
    (l, c)
}

#[test]
fn grids_fit_the_room_from_wall_to_wall() {
    // Four spots meet in one point when they stand radius x sqrt 2 apart.
    let side = 2.0 * 2f64.sqrt() * 3.0;
    let (l, c) = placed(&rectangle(side, side), &[], 2.0, Pattern::Square, Overlap::NoGaps);
    assert_eq!(l.points.len(), 9);
    close(l.steps.0, 2.0 * 2f64.sqrt(), 1e-9);
    assert_eq!(c.covered_percent, Some(100.0));
    // The first from the top left, half a step from the walls.
    assert!(l.points[0].distance(DVec2::new(side / 6.0, side * 5.0 / 6.0)) < 1e-9, "{}", l.points[0]);
    // Spots that only touch leave 1 - pi / 4 open.
    let (l, c) = placed(&rectangle(12.0, 8.0), &[], 2.0, Pattern::Square, Overlap::Touching);
    assert_eq!((l.points.len(), l.steps), (6, (4.0, 4.0)));
    close(c.covered_percent.unwrap(), 25.0 * PI, 0.05);
    // To the middle of the next: half as far apart.
    let (l, c) = placed(&rectangle(12.0, 8.0), &[], 2.0, Pattern::Square, Overlap::ToCenter);
    assert_eq!((l.points.len(), l.steps, c.covered_percent), (24, (2.0, 2.0), Some(100.0)));
    // A corridor 3 wide: one row, as far apart as spots still meet at its walls.
    let (l, c) = placed(&rectangle(20.0, 3.0), &[], 2.5, Pattern::Square, Overlap::NoGaps);
    assert_eq!((l.points.len(), l.steps.0, c.covered_percent), (5, 4.0, Some(100.0)));
    // A spacing of one's own is kept at most, gaps or not.
    let (l, _) = placed(&rectangle(20.0, 10.0), &[], 1.0, Pattern::Square, Overlap::Spacing(4.5));
    assert_eq!((l.points.len(), l.steps, l.moved), (15, (4.0, 10.0 / 3.0), 0));
}

#[test]
fn staggered_rows_need_fewer_devices_in_large_rooms() {
    let room = rectangle(60.0, 40.0);
    let (square, a) = placed(&room, &[], 3.0, Pattern::Square, Overlap::NoGaps);
    let (staggered, b) = placed(&room, &[], 3.0, Pattern::Staggered, Overlap::NoGaps);
    assert_eq!((a.covered_percent, b.covered_percent), (Some(100.0), Some(100.0)));
    assert!(staggered.points.len() < square.points.len(), "{} and {}", staggered.points.len(), square.points.len());
}

#[test]
fn walls_get_devices_where_the_grid_misses() {
    let l = flat(&[(0.0, 0.0), (17.0, 0.0), (17.0, 6.3), (7.1, 6.3), (7.1, 13.0), (0.0, 13.0)], true);
    let slanted = flat(&[(0.0, 0.0), (15.0, 2.0), (19.0, 11.0), (6.0, 14.0), (-3.0, 7.0)], true);
    let column = flat(&[(5.0, 5.0), (6.0, 5.0), (6.0, 6.0), (5.0, 6.0)], true);
    let screen = flat(&[(9.0, 0.0), (9.0, 4.0)], false);
    for area in [&l, &slanted] {
        for pattern in [Pattern::Square, Pattern::Staggered] {
            let screen = if area == &l { screen.clone() } else { flat(&[(9.0, 3.0), (9.0, 7.0)], false) };
            let (found, c) = placed(area, &[&column, &screen], 2.2, pattern, Overlap::NoGaps);
            assert_eq!((c.covered_percent, found.left), (Some(100.0), 0), "{pattern:?}");
        }
    }
}

#[test]
fn small_shadows_can_be_ignored() {
    // Two rows of two; a post beside the first hides a little floor that the others don't reach.
    let (area, column) = (rectangle(6.0, 6.0), flat(&[(1.85, 4.4), (2.05, 4.4), (2.05, 4.6), (1.85, 4.6)], true));
    let room = Room::new(Some(&area), &[&column]).unwrap();
    let with = |ignore: f64| layout(&room, 2.2, Pattern::Square, Overlap::NoGaps, None, ignore).unwrap();
    let (all, some) = (with(0.0), with(0.05));
    assert!(all.points.len() > 4 && all.moved == all.points.len() - 4 && all.ignored == 0);
    assert_eq!((some.points.len(), some.moved, some.left), (4, 0, 0));
    assert!(some.ignored > 0);
    assert!(layout(&room, 2.2, Pattern::Square, Overlap::NoGaps, None, 1.0).is_err());
}

/// Rooms of any shape and size, far from the origin and turned, are covered whole.
#[test]
fn random_rooms_are_covered_whole() {
    let mut rng = Rng::seeded(3, "layouts");
    for case in 0..12 {
        let mut between = |a: f64, b: f64| a + (b - a) * rng.next_f64();
        let size = [1.0, 1000.0][case % 2];
        let (off, turn) = (DVec2::new(between(-1e3, 1e3), between(-1e3, 1e3)) * size, DVec2::from_angle(between(-PI, PI)));
        let room = |points: &[DVec2], closed| {
            Polyline::new(points.iter().map(|p| (turn.rotate(*p) * size + off).extend(5.0)).collect(), closed).unwrap()
        };
        let (w, h) = (between(6.0, 20.0), between(6.0, 20.0));
        let (x, y) = (between(0.3, 0.7) * w, between(0.3, 0.7) * h);
        let l = [(0.0, 0.0), (w, 0.0), (w, y), (x, y), (x, h), (0.0, h)].map(DVec2::from);
        let screen = [DVec2::new(0.4 * x, 0.3 * y), DVec2::new(0.4 * x, 0.9 * y)];
        let radius = between(1.5, 4.0) * size;
        let pattern = [Pattern::Square, Pattern::Staggered][case / 2 % 2];
        let (area, screen) = (room(&l, true), room(&screen, false));
        let (found, c) = placed(&area, &[&screen], radius, pattern, Overlap::NoGaps);
        assert!(found.left == 0 && c.covered_percent.unwrap() > 99.999, "case {case}: {:?}", c.covered_percent);
    }
}

/// The definition of being covered, for one point of the floor.
fn reaches(d: &Device, walls: &[(DVec2, DVec2)], p: DVec2) -> bool {
    let w = p.extend(0.0) - d.at;
    if w.length() < d.min_distance || d.max_distance.is_some_and(|m| w.length() > m) {
        return false;
    }
    let n = d.aim.normalize();
    if d.angle_deg < 360.0 {
        let across = n.cross(DVec3::Z).try_normalize().unwrap_or(DVec3::X);
        let up = across.cross(n);
        let up = if n.cross(DVec3::Z).length() < 1e-9 { n.cross(DVec3::X) } else { up };
        let (s, c) = d.roll_deg.to_radians().sin_cos();
        let (u, v) = (across * c + up * s, up * c - across * s);
        let tan = |a: f64| (0.5 * a).to_radians().tan();
        let (x, y) = (w.dot(u) / tan(d.angle_deg), w.dot(v) / tan(d.vertical_angle_deg.unwrap_or(d.angle_deg)));
        let z = w.dot(n);
        let within = match d.shape {
            BeamShape::Round => x.hypot(y) <= z,
            BeamShape::Rectangular => x.abs() <= z && y.abs() <= z,
        };
        if !within {
            return false;
        }
    }
    let o = d.at.truncate();
    let side = |a: DVec2, b: DVec2, c: DVec2| crate::curve_offset::cross(b - a, c - a) > 0.0;
    !walls.iter().any(|&(a, b)| side(o, p, a) != side(o, p, b) && side(a, b, o) != side(a, b, p))
}

/// Every corner of an aimed beam's outline lies in the beam and between its two distances, also
/// where the beam's edge meets the circle of either, or only touches it.
#[test]
fn aimed_beams_keep_to_their_range() {
    let open = Room::new(None, &[]).unwrap();
    let aimed = |z: f64, turn_deg: f64, tilt_deg: f64, angle_deg: f64, range: (f64, f64)| {
        let ((s, c), (y, x)) = (tilt_deg.to_radians().sin_cos(), turn_deg.to_radians().sin_cos());
        let aim = DVec3::new(x * s, y * s, -c);
        Device { aim, min_distance: range.0, max_distance: Some(range.1), ..down(0.0, 0.0, z, angle_deg) }
    };
    let check = |d: &Device| {
        // A hair more all round, for rounding.
        let wider = Device {
            angle_deg: d.angle_deg + 1e-6,
            vertical_angle_deg: d.vertical_angle_deg.map(|a| a + 1e-6),
            min_distance: d.min_distance - 1e-6,
            max_distance: d.max_distance.map(|m| m + 1e-6),
            ..d.clone()
        };
        let c = coverage(&open, std::slice::from_ref(d), 0.0).unwrap();
        for p in c.outlines[0].iter().flat_map(|o| o.points()) {
            assert!(reaches(&wider, &[], p.truncate()), "{p} is {} away, out of the beam of {d:?}", p.distance(d.at));
        }
        c.areas[0]
    };
    let counted = |d: &Device| {
        let (rays, steps, far) = (720, 250, d.max_distance.unwrap());
        let within = (0..rays * steps).map(|i| {
            let (turn, r) = (((i % rays) as f64 + 0.5) / rays as f64 * 2.0 * PI, ((i / rays) as f64 + 0.5) / steps as f64 * far);
            if reaches(d, &[], DVec2::from_angle(turn) * r) { r } else { 0.0 }
        });
        within.sum::<f64>() * 2.0 * PI / rays as f64 * far / steps as f64
    };
    for turn in [0.0, 10.0, 30.0] {
        // Level, where the edge runs off without end; then with an edge that comes straight down.
        for (z, tilt, angle, range) in [(1.0, 90.0, 100.0, (0.0, 8.0)), (0.5, 90.0, 80.0, (0.0, 5.0)), (2.0, 80.0, 160.0, (0.0, 6.0))] {
            let d = aimed(z, turn, tilt, angle, range);
            let (area, count) = (check(&d), counted(&d));
            close(area, count, 0.01 * count);
        }
        // Half a turn, a hair off level: half a disc.
        for off in [0.0, 1e-13, 1e-9] {
            let mut d = aimed(1.0, turn, 90.0, 180.0, (0.0, 4.0));
            d.aim.z = off;
            let c = coverage(&open, std::slice::from_ref(&d), 0.0).unwrap();
            assert!(c.outlines[0].iter().flat_map(|o| o.points()).all(|p| p.distance(d.at) < 4.0 + 1e-9), "{d:?}");
            close(c.areas[0], 7.5 * PI, 0.01);
        }
    }
    let mut rng = Rng::seeded(13, "beams");
    for case in 0..600 {
        let mut between = |a: f64, b: f64| a + (b - a) * rng.next_f64();
        let (z, turn) = (between(0.1, 4.0), between(-180.0, 180.0));
        if case % 2 == 0 {
            let mut d = aimed(z, turn, between(20.0, 110.0), between(5.0, 175.0), (between(0.0, 3.4), between(4.1, 12.0)));
            (d.vertical_angle_deg, d.roll_deg) = (Some(between(5.0, 175.0)), between(-90.0, 90.0));
            check(&d);
        } else {
            // The near or the far end of the beam just touches a circle, give or take a little.
            let half = between(3.0, 40.0);
            let tilt = between(half, 85.0 - half);
            let end = |deg: f64| z / deg.to_radians().cos();
            let (near, far) = (end(tilt - half), end(tilt + half));
            let little = 1.0 + [0.0, 1e-13, -1e-13, 1e-8, -1e-8, 1e-3, -1e-3][case / 2 % 7];
            let range = [(0.0, far * little), (near * little, 2.0 * far), (0.0, near * little.max(1.0 + 1e-13)), (far * little, 2.0 * far)][case / 14 % 4];
            check(&aimed(z, turn, tilt, 2.0 * half, range));
        }
    }
}

/// Random rooms, obstacles and devices: outlines and gaps against the definition, point by point.
#[test]
fn outlines_match_the_definition_point_by_point() {
    let mut rng = Rng::seeded(7, "coverage");
    let (mut tried, mut off) = (0, 0);
    for case in 0..200 {
        let mut between = |a: f64, b: f64| a + (b - a) * rng.next_f64();
        // A star-shaped room, a turned column and a screen.
        let sides = 3 + case % 9;
        let room: Vec<(f64, f64)> = (0..sides)
            .map(|i| {
                let (r, a) = (between(6.0, 14.0), (i as f64 + between(-0.3, 0.3)) / sides as f64 * 2.0 * PI);
                (r * a.cos(), r * a.sin())
            })
            .collect();
        let area = flat(&room, true);
        let turn = between(0.0, PI);
        let column: Vec<(f64, f64)> =
            (0..4).map(|i| (1.5 + 0.8 * (turn + i as f64 * PI / 2.0).cos(), 1.0 + 0.5 * (turn + i as f64 * PI / 2.0).sin())).collect();
        let column = flat(&column, true);
        let screen = flat(&[(between(-3.0, 0.0), -2.0), (between(-1.0, 3.0), between(-3.0, -1.0))], false);
        let Ok(whole) = Room::new(Some(&area), &[&column, &screen]) else { continue };
        let walls: Vec<(DVec2, DVec2)> =
            [&area, &column, &screen].iter().flat_map(|c| c.segments().map(|(a, b)| (a.truncate(), b.truncate())).collect::<Vec<_>>()).collect();
        let devices: Vec<Device> = (0..4)
            .map(|i| {
                let mut d = down(between(-3.0, 3.0), between(-3.0, 3.0), between(-1.0, 4.0), between(10.0, 175.0));
                if i > 0 {
                    d.aim = DVec3::new(between(-1.0, 1.0), between(-1.0, 1.0), between(-1.0, 0.4));
                    d.roll_deg = between(-90.0, 90.0);
                    d.vertical_angle_deg = Some(between(10.0, 175.0));
                }
                if i > 1 {
                    d.shape = BeamShape::Rectangular;
                    d.min_distance = between(0.0, 3.0);
                    d.max_distance = Some(between(3.5, 12.0));
                }
                d
            })
            // One within a hair of a wall counts as on its face, whichever side it is.
            .filter(|d| whole.clearance(d.at.truncate() - whole.middle) > 1e-4 && whole.holds(d.at.truncate() - whole.middle))
            .collect();
        let c = coverage(&whole, &devices, 0.0).unwrap_or_else(|e| panic!("case {case}: {e}"));
        let mut seen = 0;
        let mut floor = 0;
        for _ in 0..500 {
            let p = DVec2::new(between(-14.0, 14.0), between(-14.0, 14.0));
            if !whole.holds(p - whole.middle) {
                assert!(!holds(&c.gaps, p), "case {case}: a gap at {p} outside the room");
                continue;
            }
            floor += 1;
            let truth: Vec<bool> = devices.iter().map(|d| reaches(d, &walls, p)).collect();
            // Points nearer to an outline than its chords are true don't count.
            let near = |c: &Polyline| c.closest_point(p.extend(0.0)).unwrap().2 < 0.012;
            for ((d, shape), truth) in devices.iter().zip(&c.outlines).zip(&truth) {
                tried += 1;
                if holds(shape, p) != *truth && !shape.iter().any(near) {
                    off += 1;
                    println!("case {case}: {p} should be {truth} for {d:?}");
                }
            }
            let covered = truth.contains(&true);
            seen += usize::from(covered);
            if holds(&c.gaps, p) == covered && !c.gaps.iter().chain(c.outlines.iter().flatten()).any(near) {
                off += 1;
                println!("case {case}: gap at {p} should be {}", !covered);
            }
        }
        let share = 100.0 * seen as f64 / floor.max(1) as f64;
        // Five standard deviations of the count.
        let spread = 5.0 * 50.0 / (floor.max(1) as f64).sqrt();
        let said = c.covered_percent.unwrap();
        assert!((said - share).abs() <= spread, "case {case}: {said} % and {share} %");
        let by_areas: f64 = c.gaps.iter().map(|g| overlay::total(&[g.points().iter().map(|p| p.truncate()).collect()])).sum();
        close(100.0 * (1.0 - by_areas / total(&whole.floor().unwrap())), said, 1e-6);
    }
    assert!(tried > 50_000 && off == 0, "{off} of {tried} are wrong");
}
