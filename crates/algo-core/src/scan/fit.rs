//! Planes through noisy points, and the way the surface faces at each point of a scan.

use glam::DVec3;

use super::{Cell, CellMap, cell};
use crate::fea::symmetric_eigen3;
use crate::random::Rng;
use crate::stop;

/// The plane that lies closest to some points.
#[derive(Debug, Clone, Copy)]
pub(super) struct PlaneFit {
    pub center: DVec3,
    /// Of length 1; either way round.
    pub normal: DVec3,
    /// How far the points lie from it, as the root of the mean square.
    pub off: f64,
    /// How far they reach along it: the root of the mean square along its narrower side, and along
    /// its longer one.
    pub reach: [f64; 2],
}

impl PlaneFit {
    pub fn distance(&self, p: DVec3) -> f64 {
        (p - self.center).dot(self.normal)
    }
}

/// The least-squares plane through `points`; none for fewer than three or points on one line.
pub(super) fn plane(points: impl Iterator<Item = DVec3> + Clone) -> Option<PlaneFit> {
    // From the first point, so that survey coordinates of millions keep their digits.
    let first = points.clone().next()?;
    let (n, sum) = points
        .clone()
        .fold((0usize, DVec3::ZERO), |(n, s), p| (n + 1, s + (p - first)));
    if n < 3 {
        return None;
    }
    let middle = sum / n as f64;
    let mut m = [[0.0; 3]; 3];
    for p in points {
        stop::check();
        let d = (p - first - middle).to_array();
        for (r, row) in m.iter_mut().enumerate() {
            for (c, v) in row.iter_mut().enumerate() {
                *v += d[r] * d[c];
            }
        }
    }
    let (values, vectors) = symmetric_eigen3(m.map(|row| row.map(|v| v / n as f64)));
    let mut order = [0, 1, 2];
    order.sort_by(|&a, &b| values[a].total_cmp(&values[b]));
    let size = order.map(|i| values[i].max(0.0).sqrt());
    if size[1] <= 1e-9 * size[2] || size[2] == 0.0 {
        return None;
    }
    let normal = DVec3::from_array(vectors[order[0]]).try_normalize()?;
    Some(PlaneFit {
        center: first + middle,
        normal,
        off: size[0],
        reach: [size[1], size[2]],
    })
}

/// Where most of some values are, and how far about them all that belong to them reach (three and a
/// half times the spread of a normal scatter): the middle and the length of the shortest stretch
/// that holds half of them. What the others are, as long as they are fewer, changes neither.
pub(super) fn bulk(values: &mut [f64]) -> (f64, f64) {
    if values.is_empty() {
        return (0.0, 0.0);
    }
    values.sort_unstable_by(f64::total_cmp);
    let half = values.len() / 2;
    let length = |i: &usize| values[i + half] - values[*i];
    let first = (0..values.len() - half)
        .min_by(|a, b| length(a).total_cmp(&length(b)))
        .unwrap_or(0);
    (
        0.5 * (values[first] + values[first + half]),
        3.5 / 1.349 * length(&first),
    )
}

/// The plane that the biggest part of `points` lies on, without what sticks out of it or stands in
/// front: a skirting board, a picture on the wall, a chair, stray points. It holds when four in ten
/// lie on it.
pub(super) fn plane_of_most(points: &[DVec3]) -> Option<PlaneFit> {
    if points.len() < 3 {
        return None;
    }
    // Planes through three points picked at random, always the same ones: the best has the points
    // that lie on it closest.
    let step = points.len().div_ceil(1500).max(1);
    let some: Vec<DVec3> = points.iter().step_by(step).copied().collect();
    let mut rng = Rng::seeded(0, "scan plane");
    let mut off = Vec::with_capacity(some.len());
    let on = some.len() * 4 / 10;
    let mut best: Option<(f64, PlaneFit)> = None;
    for _ in 0..400 {
        stop::check();
        let three = [0; 3].map(|_| some[rng.below(some.len() as u64) as usize]);
        let Some(normal) = (three[1] - three[0])
            .cross(three[2] - three[0])
            .try_normalize()
        else {
            continue;
        };
        let fit = PlaneFit {
            center: three[0],
            normal,
            off: 0.0,
            reach: [0.0; 2],
        };
        off.clear();
        off.extend(some.iter().map(|&p| fit.distance(p).abs()));
        let far = *off.select_nth_unstable_by(on, f64::total_cmp).1;
        if best.as_ref().is_none_or(|b| far < b.0) {
            best = Some((far, fit));
        }
    }
    // Then the closest plane to the points near it. What is near doesn't grow, or what stands
    // around the plane would be taken in bit by bit.
    let (far, mut fit) = best?;
    let limit = (3.5 * far).max(1e-9);
    let mut count = 0;
    for _ in 0..20 {
        let near = points
            .iter()
            .copied()
            .filter(|&p| fit.distance(p).abs() <= limit);
        let (found, now) = (plane(near.clone())?, near.count());
        fit = found;
        if now == count {
            break;
        }
        count = now;
    }
    Some(fit)
}

/// Points sorted into cubes, to find those near a place.
pub(super) struct Near<'a> {
    points: &'a [DVec3],
    origin: DVec3,
    size: f64,
    cells: CellMap<Cell, Vec<u32>>,
}

impl<'a> Near<'a> {
    /// For looking `size` around a place.
    pub fn new(points: &'a [DVec3], size: f64) -> Self {
        let first = points.first().copied().unwrap_or(DVec3::ZERO);
        let origin = if (first / size).abs().max_element() <= 1e14 {
            DVec3::ZERO
        } else {
            first
        };
        let mut cells: CellMap<Cell, Vec<u32>> = CellMap::default();
        for (i, &p) in points.iter().enumerate() {
            stop::check();
            if let Some(c) = cell(p, origin, size) {
                cells.entry(c).or_default().push(i as u32);
            }
        }
        Self {
            points,
            origin,
            size,
            cells,
        }
    }

    /// The points within `size` of `p`, in a fixed order.
    pub fn around(&self, p: DVec3, found: &mut Vec<DVec3>) {
        found.clear();
        let Some([x, y, z]) = cell(p, self.origin, self.size) else {
            return;
        };
        for i in x - 1..=x + 1 {
            for j in y - 1..=y + 1 {
                for k in z - 1..=z + 1 {
                    let ids = self.cells.get(&[i, j, k]).into_iter().flatten();
                    let near = ids
                        .map(|&i| self.points[i as usize])
                        .filter(|q| q.distance_squared(p) <= self.size * self.size);
                    found.extend(near);
                }
            }
        }
    }
}

/// Which way the surface faces at each of `points`, from the points within `radius`; none where
/// they show no surface.
pub(super) fn normals(points: &[DVec3], radius: f64) -> Vec<Option<DVec3>> {
    let near = Near::new(points, radius);
    let threads = std::thread::available_parallelism()
        .map_or(1, |n| n.get())
        .min(16);
    let part = points.len().div_ceil(threads).max(1);
    let of = |some: &[DVec3]| -> Vec<Option<DVec3>> {
        let mut around = Vec::new();
        some.iter()
            .map(|&p| {
                stop::check();
                near.around(p, &mut around);
                let fit = plane(around.iter().copied()).filter(|_| around.len() >= 6)?;
                // Thin like a sheet, and not a single line of points.
                (fit.off < 0.35 * fit.reach[0] && fit.reach[0] > 0.2 * fit.reach[1])
                    .then_some(fit.normal)
            })
            .collect()
    };
    // Each part gives the same whatever the number of threads, and they are put together in order.
    std::thread::scope(|s| {
        let parts: Vec<_> = points
            .chunks(part)
            .map(|some| {
                let (sign, of) = (stop::current(), &of);
                s.spawn(move || stop::with(sign, || of(some)))
            })
            .collect();
        parts
            .into_iter()
            .flat_map(|t| stop::joined(t.join()))
            .collect()
    })
}
