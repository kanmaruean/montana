//! Standing a scan upright: the floor level at height 0, the walls along x and y.
//!
//! Up is the direction that most surfaces agree on: floors, tables and ceilings that face along it,
//! and walls square to it. Heights along it then show the floor as the lowest level with many
//! points, and its plane is laid through all points near it.

use std::f64::consts::{FRAC_PI_2, PI};

use glam::DVec3;

use super::{Thinner, bad, fit};
use crate::error::Result;
use crate::fea::symmetric_eigen3;
use crate::plane::Plane;
use crate::random::Rng;
use crate::stop;

/// How a scan is levelled.
#[derive(Debug, Clone)]
pub struct LevelSpec {
    /// Roughly up, in the scan's own coordinates: 30 degrees off is fine.
    pub up: DVec3,
    /// Three or more places on the floor; empty to look for it.
    pub floor: Vec<DVec3>,
    /// Turn the floor level. Without, `up` is taken as exact and the floor gives only the height.
    pub tilt: bool,
    /// Turn walls along x and y.
    pub turn: bool,
    /// Turn it by this as well, about the vertical, counterclockwise seen from above.
    pub add_turn_deg: f64,
}

/// Where a scan's floor is.
#[derive(Debug, Clone)]
pub struct Level {
    /// On the floor under the middle of the scan, its normal up and its x axis along the walls.
    pub plane: Plane,
    /// How far the floor was from level, seen from `up`.
    pub tilt_deg: f64,
    /// How far the walls were turned; none when no walls were found or asked for.
    pub turn_deg: Option<f64>,
    /// How far the points taken for the floor lie from its plane, as the root of the mean square.
    pub floor_off: f64,
    /// How many points were taken for the floor.
    pub floor_points: usize,
    pub notes: Vec<String>,
}

/// Most points looked at for the directions of surfaces, and for the plane of the floor.
const MOST_SAMPLES: usize = 150_000;
const MOST_FLOOR: usize = 2_000_000;

/// The box that holds all but a small share of the points at each side, along `axes`: stray points
/// don't count.
pub(super) fn main_box(points: &[DVec3], axes: [DVec3; 3], stray: f64) -> [[f64; 2]; 3] {
    let step = points.len().div_ceil(200_000).max(1);
    axes.map(|axis| {
        stop::check();
        let mut along: Vec<f64> = points.iter().step_by(step).map(|p| p.dot(axis)).collect();
        let at =
            |i: usize, along: &mut Vec<f64>| *along.select_nth_unstable_by(i, f64::total_cmp).1;
        let last = along.len() - 1;
        let cut = (last as f64 * stray) as usize;
        [at(cut, &mut along), at(last - cut, &mut along)]
    })
}

/// Some points spread evenly over the surfaces, with the way each faces. Also the distance they
/// were spread by.
fn faces(points: &[DVec3]) -> Result<(Vec<(DVec3, DVec3)>, f64)> {
    let size = main_box(points, [DVec3::X, DVec3::Y, DVec3::Z], 0.01).map(|[lo, hi]| hi - lo);
    let across = DVec3::from_array(size).length();
    if across <= 0.0 {
        return Err(bad("all points of the scan are in one place"));
    }
    let mut spread = across / 400.0;
    let sample = loop {
        let mut thinner = Thinner::new(spread);
        let sample: Vec<DVec3> = points
            .iter()
            .copied()
            .filter(|&p| thinner.keep(p))
            .collect();
        if sample.len() <= MOST_SAMPLES {
            break sample;
        }
        spread *= 1.4;
    };
    // Where points are far apart, as between the lines of a spinning scanner, look further around.
    let mut best = Vec::new();
    for wide in [3.0, 6.0, 12.0] {
        let normals = fit::normals(&sample, spread * wide);
        let found: Vec<(DVec3, DVec3)> = sample
            .iter()
            .zip(&normals)
            .filter_map(|(&p, n)| Some((p, (*n)?)))
            .collect();
        let enough = found.len() * 3 >= sample.len();
        if found.len() > best.len() {
            best = found;
        }
        if enough {
            break;
        }
    }
    Ok((best, spread))
}

/// The direction, within `reach` degrees of `hint`, that most surfaces agree is up: floors, tables
/// and ceilings that face along it, and walls that stand square to it. A room or house has both, and
/// where a scan shows hardly any floor, as in photos of a front, the walls do.
fn upright(surfaces: &[(DVec3, DVec3)], hint: DVec3, reach: f64) -> Option<DVec3> {
    let normals: Vec<DVec3> = surfaces.iter().map(|s| s.1).collect();
    let deg = |d: f64| d.to_radians();
    let agree = |n: DVec3, up: DVec3, within: f64| {
        let along = n.dot(up).abs();
        (along >= deg(within).cos(), along <= deg(within).sin())
    };
    // Directions to try: those of flat surfaces, and those square to two walls.
    let mut tries: Vec<DVec3> = vec![hint];
    let level: Vec<DVec3> = normals
        .iter()
        .copied()
        .filter(|n| n.dot(hint).abs() >= deg(reach).cos())
        .collect();
    tries.extend(level.iter().step_by(level.len().div_ceil(200).max(1)));
    let walls: Vec<DVec3> = normals
        .iter()
        .copied()
        .filter(|n| n.dot(hint).abs() <= deg(reach).sin())
        .collect();
    let mut rng = Rng::seeded(0, "scan level");
    for _ in 0..if walls.len() > 20 { 300 } else { 0 } {
        let [a, b] = [0; 2].map(|_| walls[rng.below(walls.len() as u64) as usize]);
        let across = a.cross(b);
        tries.extend(
            Some(across)
                .filter(|c| c.length() > 0.5)
                .and_then(|c| c.try_normalize()),
        );
    }
    let some: Vec<DVec3> = normals
        .iter()
        .step_by(normals.len().div_ceil(20_000).max(1))
        .copied()
        .collect();
    let limit = deg(reach).cos();
    let score = |up: DVec3| {
        // One in twenty of any directions is this close to square, and one in 700 this close to it.
        some.iter()
            .map(|&n| agree(n, up, 3.0))
            .map(|(flat, wall)| usize::from(flat || wall))
            .sum::<usize>()
    };
    let turned = tries
        .into_iter()
        .map(|t| t * t.dot(hint).signum())
        .filter(|t| t.dot(hint) >= limit);
    let (_, mut up) = turned
        .map(|t| (score(t), t))
        .reduce(|a, b| if b.0 > a.0 { b } else { a })?;
    // The direction that is closest to square to the walls and to along the others.
    for within in [4.0, 3.0, 3.0, 2.0, 2.0, 2.0, 2.0] {
        let mut m = [[0.0; 3]; 3];
        for &n in &normals {
            let (flat, wall) = agree(n, up, within);
            let sign = f64::from(i8::from(wall) - i8::from(flat));
            if sign != 0.0 {
                let n = n.to_array();
                (0..3).for_each(|r| (0..3).for_each(|c| m[r][c] += sign * n[r] * n[c]));
            }
        }
        let (values, vectors) = symmetric_eigen3(m);
        let least = (0..3)
            .min_by(|&a, &b| values[a].total_cmp(&values[b]))
            .unwrap_or(2);
        let next = DVec3::from_array(vectors[least]).try_normalize()?;
        // With walls of one direction and nothing else, up could turn about them.
        if next.dot(up).abs() < deg(within).cos() {
            break;
        }
        up = next * next.dot(up).signum();
    }
    Some(up)
}

/// The height of the lowest level that many of `heights` are at.
fn lowest_level(heights: &[f64], bin: f64) -> Option<f64> {
    let lowest = heights.iter().copied().reduce(f64::min)?;
    let place = |h: f64| ((h - lowest) / bin) as usize;
    let most = heights.iter().map(|&h| place(h)).max()?;
    if most > 10_000_000 {
        return None;
    }
    let mut counts = vec![0usize; most + 3];
    for &h in heights {
        counts[place(h)] += 1;
    }
    // A level can lie across the line between two bins.
    let two = |i: usize| counts[i] + counts[i + 1];
    let highest = (0..=most).map(two).max()?;
    let first = (0..=most).find(|&i| two(i) * 4 >= highest)?;
    // It may only have begun there: go on to its top.
    let mut at = first;
    while two(at + 1) > two(at) {
        at += 1;
    }
    let (a, b) = (counts[at] as f64, counts[at + 1] as f64);
    Some(lowest + bin * (at as f64 + 0.5 + b / (a + b).max(1.0)))
}

pub fn find_level(points: &[DVec3], spec: &LevelSpec) -> Result<Level> {
    let hint = spec
        .up
        .try_normalize()
        .ok_or_else(|| bad("up can't be a zero vector"))?;
    if points.len() < 100 {
        return Err(bad(format!(
            "a scan of {} points is too small to level",
            points.len()
        )));
    }
    if !spec.floor.is_empty() && spec.floor.len() < 3 {
        return Err(bad(format!(
            "floor_points needs three places or more, not on one line, got {}",
            spec.floor.len()
        )));
    }
    let mut notes = Vec::new();
    let (surfaces, spread) = faces(points)?;
    if surfaces.len() < 50 && spec.floor.is_empty() {
        return Err(bad(
            "too few points of the scan lie on surfaces to tell a floor from; give three or more places on it in `floor_points`",
        ));
    }

    // Roughly where the floor is.
    let mut seen = true;
    let mut floor = if spec.floor.is_empty() {
        let up = if spec.tilt {
            upright(&surfaces, hint, 35.0)
        } else {
            Some(hint)
        };
        let up = up.ok_or_else(|| {
            bad("no way up could be told; set `up` to roughly the scan's up (photo reconstructions often have it along [0, -1, 0]), or give three places on the floor in `floor_points`")
        })?;
        let flat = 8f64.to_radians().cos();
        let heights: Vec<f64> = surfaces
            .iter()
            .filter(|s| s.1.dot(up).abs() >= flat)
            .map(|s| s.0.dot(up))
            .collect();
        seen = heights.len() >= 30.max(surfaces.len() / 200);
        let height = lowest_level(&heights, 1.5 * spread).filter(|_| seen).unwrap_or_else(|| {
            notes.push("no floor is seen in the scan: height 0 is at its lowest points, and it was levelled by its walls".into());
            main_box(points, [DVec3::X, DVec3::Y, up], 0.01)[2][0]
        });
        fit::PlaneFit {
            center: up * height,
            normal: up,
            off: spread,
            reach: [0.0; 2],
        }
    } else {
        let mut fit = fit::plane(spec.floor.iter().copied()).ok_or_else(|| {
            bad("the places in floor_points lie on one line; add one to the side")
        })?;
        fit.normal *= fit.normal.dot(hint).signum();
        if !spec.tilt {
            fit.normal = hint;
        }
        fit
    };

    // Then exactly, from the points near it: fewer and fewer that stick out or stand on it.
    let rough = floor;
    let step = points.len().div_ceil(MOST_FLOOR).max(1);
    let mut floor_points = 0;
    let mut band = 3.0 * spread;
    for _ in 0..if seen { 12 } else { 0 } {
        let near: Vec<DVec3> = points
            .iter()
            .step_by(step)
            .copied()
            .filter(|&p| floor.distance(p).abs() <= band)
            .collect();
        let some = near.iter().step_by(near.len().div_ceil(200_000).max(1));
        let (middle, reach) = fit::bulk(&mut some.map(|&p| floor.distance(p)).collect::<Vec<_>>());
        let reach = reach.max(0.02 * spread).min(band);
        let on = || {
            near.iter()
                .copied()
                .filter(|&p| (floor.distance(p) - middle).abs() <= reach)
        };
        let count = on().count();
        if count < 30 {
            break;
        }
        let mut next = floor;
        if spec.tilt {
            let Some(fit) = fit::plane(on()) else { break };
            next = fit::PlaneFit {
                normal: fit.normal * fit.normal.dot(hint).signum(),
                ..fit
            };
        } else {
            next.center += floor.normal * middle;
            next.off = (on().map(|p| next.distance(p).powi(2)).sum::<f64>() / count as f64).sqrt();
        }
        // A plane that turned away has caught on something else.
        if next.normal.dot(floor.normal) < 5f64.to_radians().cos() {
            break;
        }
        floor = next;
        floor_points = count * step;
        if reach >= 0.98 * band {
            break;
        }
        band = reach;
    }
    // What is taken for the floor has to be nearly square to the walls, or it is something else.
    let apart = floor
        .normal
        .dot(rough.normal)
        .clamp(-1.0, 1.0)
        .acos()
        .to_degrees();
    if spec.floor.is_empty() && apart > 2.0 {
        notes.push(format!("too little of the floor is seen to level the scan by: its walls and other level surfaces were taken instead, {apart:.1} degrees off what is seen of the floor"));
        floor.normal = rough.normal;
    }
    if floor_points == 0 && !spec.floor.is_empty() {
        notes.push("the scan has too few points around `floor_points` to tell the floor more exactly, so it goes through those places".into());
    }
    let up = floor.normal;
    let below = points
        .iter()
        .step_by(step)
        .filter(|&&p| floor.distance(p) < -4.0 * spread)
        .count();
    let share = 100.0 * below as f64 / points.len().div_ceil(step) as f64;
    if share > 3.0 {
        notes.push(format!("{share:.0}% of the points lie below the level taken for the floor; if it is a table or an upper floor, give places on the right one in `floor_points`"));
    }

    // x stays as near as it can to where it was.
    let level = |v: DVec3| (v - up * v.dot(up)).try_normalize();
    let ahead = level(DVec3::X)
        .filter(|_| up.x.abs() < 0.99)
        .or_else(|| level(DVec3::Y))
        .unwrap_or(DVec3::Y);
    let turn = spec
        .turn
        .then(|| wall_direction(&surfaces, spread, up, ahead))
        .flatten();
    if spec.turn && turn.is_none() {
        notes.push("no walls at right angles were found, so the scan was not turned; `add_turn_deg` turns it by hand".into());
    }
    if !spec.add_turn_deg.is_finite() {
        return Err(bad("add_turn_deg must be a finite number"));
    }
    let angle = turn.unwrap_or(0.0) - spec.add_turn_deg.to_radians();
    let x = ahead * angle.cos() + up.cross(ahead) * angle.sin();
    let y = up.cross(x);
    let [[x0, x1], [y0, y1], _] = main_box(points, [x, y, up], 0.01);
    let origin = x * (0.5 * (x0 + x1)) + y * (0.5 * (y0 + y1)) + up * floor.center.dot(up);
    Ok(Level {
        plane: Plane::new(origin, up, Some(x))?,
        tilt_deg: up.dot(hint).clamp(-1.0, 1.0).acos().to_degrees(),
        turn_deg: turn.map(f64::to_degrees),
        floor_off: floor.off,
        floor_points,
        notes,
    })
}

/// How far to turn `ahead` around `up`, at most an eighth of a turn, to run along the walls. Walls
/// at right angles count together.
fn wall_direction(
    surfaces: &[(DVec3, DVec3)],
    spread: f64,
    up: DVec3,
    ahead: DVec3,
) -> Option<f64> {
    let side = up.cross(ahead);
    let upright = 12f64.to_radians().sin();
    let angles: Vec<f64> = surfaces
        .iter()
        .filter(|s| s.1.dot(up).abs() <= upright)
        .map(|s| s.1.dot(side).atan2(s.1.dot(ahead)).rem_euclid(FRAC_PI_2))
        .collect();
    if angles.len() < 40 {
        return None;
    }
    const BINS: usize = 180;
    let mut counts = [0usize; BINS];
    for a in &angles {
        counts[((a / FRAC_PI_2 * BINS as f64) as usize).min(BINS - 1)] += 1;
    }
    let around = |i: usize| {
        (0..5)
            .map(|k| counts[(i + BINS + k - 2) % BINS])
            .sum::<usize>()
    };
    let top = (0..BINS).max_by_key(|&i| (around(i), BINS - i))?;
    let mut best = (top as f64 + 0.5) / BINS as f64 * FRAC_PI_2;
    let off = |a: f64, from: f64| (a - from + PI / 4.0).rem_euclid(FRAC_PI_2) - PI / 4.0;
    let mut found = 0;
    for deg in [4.0f64, 3.0, 2.0, 2.0, 2.0, 2.0] {
        let near: Vec<f64> = angles
            .iter()
            .map(|&a| off(a, best))
            .filter(|d| d.abs() <= deg.to_radians())
            .collect();
        if near.is_empty() {
            return None;
        }
        best += near.iter().sum::<f64>() / near.len() as f64;
        found = near.len();
    }
    // Directions spread evenly, as on trees or a round room, put 4 in 90 within two degrees.
    if (found as f64) < 0.13 * angles.len() as f64 {
        return None;
    }
    // The way each spot faces is rough. Where the spots of a wall lie, over its whole length, tells
    // far more closely how it runs.
    for _ in 0..2 {
        let (x, y) = (
            ahead * best.cos() + side * best.sin(),
            side * best.cos() - ahead * best.sin(),
        );
        let (mut top, mut bottom) = (0.0, 0.0);
        for (across, along, sign) in [(x, y, -1.0), (y, x, 1.0)] {
            for (slope, weight) in runs(surfaces, across, along, spread) {
                top += sign * slope * weight;
                bottom += weight;
            }
        }
        if bottom > 0.0 {
            best += (top / bottom).atan();
        }
    }
    Some(off(best, 0.0))
}

/// The longest walls that face about along `across`: how far each runs off `along`, as a slope, and
/// how much that is worth, by its length and the spots on it.
fn runs(surfaces: &[(DVec3, DVec3)], across: DVec3, along: DVec3, spread: f64) -> Vec<(f64, f64)> {
    let flat = 10f64.to_radians().cos();
    let mut spots: Vec<[f64; 2]> = surfaces
        .iter()
        .filter(|s| s.1.dot(across).abs() >= flat)
        .map(|s| [s.0.dot(across), s.0.dot(along)])
        .collect();
    spots.sort_unstable_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    let within = |lo: f64, hi: f64| {
        spots.partition_point(|s| s[0] < lo)..spots.partition_point(|s| s[0] <= hi)
    };
    let mut found: Vec<(f64, f64)> = Vec::new();
    let mut taken: Vec<f64> = Vec::new();
    let mut most = 0;
    // The place with the most spots, then the next one away from it, and so on.
    let near: Vec<usize> = spots
        .iter()
        .map(|s| within(s[0] - spread, s[0] + spread).len())
        .collect();
    let mut order: Vec<usize> = (0..spots.len()).collect();
    order.sort_unstable_by_key(|&i| (std::cmp::Reverse(near[i]), i));
    for i in order {
        if taken.len() == 8 || near[i] * 5 < most || near[i] < 20 {
            break;
        }
        let at = spots[i][0];
        if taken.iter().any(|t| (t - at).abs() < 6.0 * spread) {
            continue;
        }
        taken.push(at);
        most = most.max(near[i]);
        let around = &spots[within(at - 6.0 * spread, at + 6.0 * spread)];
        let (mut level, mut slope, mut middle) = (at, 0.0, 0.0);
        let (mut band, mut weight) = (3.0 * spread, 0.0);
        for _ in 0..10 {
            let away = |s: &[f64; 2]| s[0] - level - slope * (s[1] - middle);
            let near: Vec<[f64; 2]> = around
                .iter()
                .copied()
                .filter(|s| away(s).abs() <= band)
                .collect();
            let (at, reach) = fit::bulk(&mut near.iter().map(away).collect::<Vec<_>>());
            let reach = reach.max(0.02 * spread).min(band);
            let on: Vec<[f64; 2]> = near
                .into_iter()
                .filter(|s| (away(s) - at).abs() <= reach)
                .collect();
            if on.len() < 20 {
                weight = 0.0;
                break;
            }
            let mean = |k: usize| on.iter().map(|s| s[k]).sum::<f64>() / on.len() as f64;
            let (m0, m1) = (mean(0), mean(1));
            weight = on.iter().map(|s| (s[1] - m1) * (s[1] - m1)).sum();
            if weight <= 0.0 {
                break;
            }
            let both: f64 = on.iter().map(|s| (s[0] - m0) * (s[1] - m1)).sum();
            (level, slope, middle) = (m0, both / weight, m1);
            if reach >= 0.98 * band {
                break;
            }
            band = reach;
        }
        if weight > 0.0 && slope.abs() < 0.05 {
            found.push((slope, weight));
        }
    }
    found
}
