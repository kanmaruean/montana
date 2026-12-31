//! Cutting a scan: the points in a thin slice, as an underlay, and the straight lines they lie on.
//!
//! Lines are found one after another from the places where the points lie most clearly in a row. A
//! line starts as short as what can be seen around its first point and grows in both directions as
//! long as points go on along it, fitted anew at every step. Lines that end near each other are
//! then joined at their corner. A line is only drawn where points are: walls behind furniture stay
//! open.

use std::collections::BTreeMap;

use glam::{DVec2, DVec3};

use super::{CellMap, CellSet, PointCloud, bad};
use crate::drawing::ViewFrame;
use crate::error::Result;
use crate::geometry::Mesh;

/// How a scan is cut. Lengths are in the scan's units, millimetres once it has its size.
#[derive(Debug, Clone)]
pub struct SliceSpec {
    /// A point on the plane, in the middle of the slice.
    pub origin: DVec3,
    pub frame: ViewFrame,
    /// How thick the slice is.
    pub thickness: f64,
    /// How far points may lie from a line drawn through them.
    pub tolerance: f64,
    /// The longest stretch without points that a line goes on across, and how far lines are drawn
    /// out to meet in a corner.
    pub gap: f64,
    /// Shorter lines are left out.
    pub min_length: f64,
    /// The size of the marks that show where points are.
    pub dot: f64,
}

/// What a cut shows, in the coordinates of its view.
#[derive(Debug, Clone)]
pub struct Slice {
    /// The points in the slice, where the scan has them; along the cut for a surface.
    pub cloud: PointCloud,
    /// Regions with points in them, each as its outline and then its holes.
    pub marks: Vec<Vec<Vec<DVec2>>>,
    /// The size the marks were made with: `dot`, or bigger when there were too many.
    pub dot: f64,
    pub lines: Vec<[DVec2; 2]>,
    /// How far the points lie from their lines, as the root of the mean square.
    pub off: f64,
    /// How much of the slice, measured in marks, lies along lines.
    pub on_lines: f64,
}

/// Most marks on a drawing.
const MOST_MARKS: usize = 150_000;
/// Most places lines are looked for between.
const MOST_PLACES: usize = 400_000;

type Square = [i64; 2];

fn square(p: DVec2, origin: DVec2, size: f64) -> Option<Square> {
    let q = ((p - origin) / size).floor();
    (q.is_finite() && q.abs().max_element() <= super::MAX_CELL)
        .then(|| q.to_array().map(|v| v as i64))
}

fn grid_origin(first: DVec2, size: f64) -> DVec2 {
    if (first / size).abs().max_element() <= 1e14 {
        DVec2::ZERO
    } else {
        first - DVec2::splat(0.5 * size)
    }
}

fn span_2d(points: &[DVec2]) -> f64 {
    let Some(&first) = points.first() else {
        return 0.0;
    };
    let (lo, hi) = points
        .iter()
        .fold((first, first), |(a, b), &p| (a.min(p), b.max(p)));
    (hi - lo).max_element()
}

pub fn slice(clouds: &[&PointCloud], meshes: &[&Mesh], spec: &SliceSpec) -> Result<Slice> {
    if !spec.origin.is_finite() {
        return Err(bad("origin must have finite coordinates"));
    }
    for (v, name) in [
        (spec.thickness, "thickness"),
        (spec.tolerance, "tolerance"),
        (spec.gap, "gap"),
        (spec.dot, "dot"),
    ] {
        if !v.is_finite() || v <= 0.0 {
            return Err(bad(format!("{name} must be more than 0, got {v}")));
        }
    }
    if !spec.min_length.is_finite() || spec.min_length < 0.0 {
        return Err(bad(format!(
            "min_length must be 0 or more, got {}",
            spec.min_length
        )));
    }
    let eye = spec.frame.eye;
    let half = 0.5 * spec.thickness;
    let mut parts: Vec<PointCloud> = clouds
        .iter()
        .map(|c| c.filter(|p| (p - spec.origin).dot(eye).abs() <= half))
        .filter(|c| !c.is_empty())
        .collect();
    for mesh in meshes {
        let cut = mesh_cut(mesh, spec, 0.5 * spec.tolerance.min(spec.dot))?;
        parts.extend(Some(cut).filter(|c| !c.is_empty()));
    }
    let cloud = PointCloud::merged(&parts.iter().collect::<Vec<_>>())?;
    let flat: Vec<DVec2> = cloud.points().iter().map(|&p| spec.frame.flat(p)).collect();
    if flat.is_empty() {
        return Ok(Slice {
            cloud,
            marks: Vec::new(),
            dot: spec.dot,
            lines: Vec::new(),
            off: 0.0,
            on_lines: 0.0,
        });
    }

    let span = span_2d(&flat);
    let mut dot = spec.dot.max(span / 1e14);
    let (origin, squares) = loop {
        let origin = grid_origin(flat[0], dot);
        let squares: CellSet<Square> = flat
            .iter()
            .filter_map(|&p| square(p, origin, dot))
            .collect();
        if squares.len() <= MOST_MARKS {
            break (origin, squares);
        }
        dot *= 1.5;
    };
    let marks = outlines(&squares, origin, dot);
    let found = lines(&flat, spec);
    Ok(Slice {
        cloud,
        marks,
        dot,
        lines: found.lines,
        off: found.off,
        on_lines: found.share,
    })
}

/// Points along the cut through a surface, `step` apart.
fn mesh_cut(mesh: &Mesh, spec: &SliceSpec, step: f64) -> Result<PointCloud> {
    let height: Vec<f64> = mesh
        .vertices()
        .iter()
        .map(|v| (v - spec.origin).dot(spec.frame.eye))
        .collect();
    let mut points = Vec::new();
    for f in mesh.faces() {
        let f = f.map(|i| i as usize);
        if f.iter().all(|&i| height[i] >= 0.0) || f.iter().all(|&i| height[i] < 0.0) {
            continue;
        }
        let mut ends = [(0, 1), (1, 2), (2, 0)].into_iter().filter_map(|(a, b)| {
            let (a, b) = (f[a], f[b]);
            let (ha, hb) = (height[a], height[b]);
            let (va, vb) = (mesh.vertices()[a], mesh.vertices()[b]);
            ((ha >= 0.0) != (hb >= 0.0)).then(|| va.lerp(vb, ha / (ha - hb)))
        });
        let (Some(a), Some(b)) = (ends.next(), ends.next()) else {
            continue;
        };
        let n = (a.distance(b) / step).ceil().clamp(1.0, 1e6) as usize;
        points.extend((0..=n).map(|k| a.lerp(b, k as f64 / n as f64)));
        if points.len() > super::MAX_POINTS {
            return Err(bad(
                "the cut through the surface is too long for its tolerance; is the scan in millimetres yet?",
            ));
        }
    }
    PointCloud::new(points, None)
}

// ------------------------------------------------------------------------------------------------
// Marks
// ------------------------------------------------------------------------------------------------

/// The outlines of squares that hang together, each region with its holes.
fn outlines(squares: &CellSet<Square>, origin: DVec2, size: f64) -> Vec<Vec<Vec<DVec2>>> {
    let mut order: Vec<Square> = squares.iter().copied().collect();
    order.sort_unstable();
    let mut left = squares.clone();
    let mut regions = Vec::new();
    for start in order {
        if !left.remove(&start) {
            continue;
        }
        let mut region = vec![start];
        let mut k = 0;
        while k < region.len() {
            let [x, y] = region[k];
            k += 1;
            region.extend(
                [[x + 1, y], [x - 1, y], [x, y + 1], [x, y - 1]]
                    .into_iter()
                    .filter(|s| left.remove(s)),
            );
        }
        regions.push(outline(&region, squares, origin, size));
    }
    regions
}

/// The outline of one region, with it on the left, and those of its holes.
fn outline(
    region: &[Square],
    squares: &CellSet<Square>,
    origin: DVec2,
    size: f64,
) -> Vec<Vec<DVec2>> {
    // Sides without a neighbour, by the corner they start from.
    let mut sides: BTreeMap<Square, Vec<Square>> = BTreeMap::new();
    for &[x, y] in region {
        let around = [
            ([x, y - 1], [x, y], [x + 1, y]),
            ([x + 1, y], [x + 1, y], [x + 1, y + 1]),
            ([x, y + 1], [x + 1, y + 1], [x, y + 1]),
            ([x - 1, y], [x, y + 1], [x, y]),
        ];
        for (neighbour, from, to) in around {
            if !squares.contains(&neighbour) {
                sides.entry(from).or_default().push(to);
            }
        }
    }
    let mut loops = Vec::new();
    while let Some((&start, _)) = sides.first_key_value() {
        let mut corners = vec![start];
        let mut heading = [0, 0];
        let mut at = start;
        while let Some(next) = sides.get_mut(&at) {
            // Where two squares touch at a corner, keep to the one this side belongs to.
            let turn = |to: &Square| heading[0] * (to[1] - at[1]) - heading[1] * (to[0] - at[0]);
            let pick = (0..next.len()).max_by_key(|&i| turn(&next[i])).unwrap_or(0);
            let to = next.swap_remove(pick);
            if next.is_empty() {
                sides.remove(&at);
            }
            let new = [to[0] - at[0], to[1] - at[1]];
            if new == heading {
                corners.pop();
            }
            heading = new;
            at = to;
            if at == start {
                break;
            }
            corners.push(at);
        }
        loops.push(
            corners
                .into_iter()
                .map(|[x, y]| origin + DVec2::new(x as f64, y as f64) * size)
                .collect(),
        );
    }
    // The outline goes round everything else, so it is the one that reaches furthest.
    let reach = |l: &Vec<DVec2>| {
        let (lo, hi) = l
            .iter()
            .fold((l[0], l[0]), |(a, b), &p| (a.min(p), b.max(p)));
        (hi - lo).element_sum()
    };
    loops.sort_by(|a, b| reach(b).total_cmp(&reach(a)));
    loops
}

// ------------------------------------------------------------------------------------------------
// Lines
// ------------------------------------------------------------------------------------------------

/// Points in squares, for finding those near a place or along a line.
struct Field {
    places: Vec<DVec2>,
    origin: DVec2,
    size: f64,
    squares: CellMap<Square, Vec<u32>>,
}

impl Field {
    fn new(places: Vec<DVec2>, size: f64) -> Self {
        let origin = places
            .first()
            .copied()
            .map_or(DVec2::ZERO, |p| grid_origin(p, size));
        let mut squares: CellMap<Square, Vec<u32>> = CellMap::default();
        for (i, &p) in places.iter().enumerate() {
            if let Some(s) = square(p, origin, size) {
                squares.entry(s).or_default().push(i as u32);
            }
        }
        Self {
            places,
            origin,
            size,
            squares,
        }
    }

    fn in_square(&self, s: Square) -> impl Iterator<Item = u32> + '_ {
        self.squares.get(&s).into_iter().flatten().copied()
    }

    /// The places within `size` of `p`.
    fn around(&self, p: DVec2) -> impl Iterator<Item = u32> + Clone + '_ {
        let Some([x, y]) = square(p, self.origin, self.size) else {
            return Vec::new().into_iter();
        };
        let ids: Vec<u32> = (-1..=1)
            .flat_map(|i| (-1..=1).map(move |j| [x + i, y + j]))
            .flat_map(|s| self.in_square(s))
            .filter(|&i| self.places[i as usize].distance_squared(p) <= self.size * self.size)
            .collect();
        ids.into_iter()
    }

    /// The places no further than `wide` from the line through `at` along `dir`, between `lo` and
    /// `hi` from there, with how far along it they are, in order.
    fn along(&self, at: DVec2, dir: DVec2, [lo, hi]: [f64; 2], wide: f64) -> Vec<(f64, u32)> {
        let mut squares: Vec<Square> = Vec::new();
        let steps = (2.0 * (hi - lo) / self.size).ceil().clamp(0.0, 1e6) as usize;
        let rim = (wide / self.size).ceil().clamp(0.0, 1e4) as i64;
        for k in 0..=steps {
            let Some([x, y]) = square(
                at + dir * (lo + (hi - lo) * k as f64 / steps.max(1) as f64),
                self.origin,
                self.size,
            ) else {
                continue;
            };
            squares.extend((-rim..=rim).flat_map(|i| (-rim..=rim).map(move |j| [x + i, y + j])));
        }
        squares.sort_unstable();
        squares.dedup();
        let mut found: Vec<(f64, u32)> = squares
            .into_iter()
            .flat_map(|s| self.in_square(s))
            .filter_map(|i| {
                let d = self.places[i as usize] - at;
                let t = d.dot(dir);
                (t >= lo && t <= hi && d.perp_dot(dir).abs() <= wide).then_some((t, i))
            })
            .collect();
        found.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        found
    }
}

/// The line closest to some places: a point on it, its direction, and how far they lie from it and
/// reach along it, as the roots of the mean squares.
fn fit(places: impl Iterator<Item = DVec2> + Clone) -> Option<(DVec2, DVec2, f64, f64)> {
    let first = places.clone().next()?;
    let (n, sum) = places
        .clone()
        .fold((0.0, DVec2::ZERO), |(n, s), p| (n + 1.0, s + (p - first)));
    let mid = sum / n;
    let (mut xx, mut xy, mut yy) = (0.0, 0.0, 0.0);
    for p in places {
        let d = p - first - mid;
        (xx, xy, yy) = (xx + d.x * d.x, xy + d.x * d.y, yy + d.y * d.y);
    }
    let (xx, xy, yy) = (xx / n, xy / n, yy / n);
    let half = 0.5 * (xx - yy);
    let root = half.hypot(xy);
    let mean = 0.5 * (xx + yy);
    if n < 2.0 || mean + root <= 0.0 {
        return None;
    }
    let dir = DVec2::from_angle(0.5 * xy.atan2(half));
    Some((
        first + mid,
        dir,
        (mean - root).max(0.0).sqrt(),
        (mean + root).sqrt(),
    ))
}

struct Found {
    lines: Vec<[DVec2; 2]>,
    off: f64,
    share: f64,
}

/// A line that was found: a point on it, its direction, and where it begins and ends from there.
struct Line {
    at: DVec2,
    dir: DVec2,
    ends: [f64; 2],
}

fn lines(points: &[DVec2], spec: &SliceSpec) -> Found {
    if points.is_empty() {
        return Found {
            lines: Vec::new(),
            off: 0.0,
            share: 0.0,
        };
    }
    let span = span_2d(points);
    // One place for each small square, in the middle of its points, so that a wall near the scanner
    // counts no more than one far away.
    let mut small = (0.5 * spec.tolerance).max(span / 1e14);
    let places = loop {
        let origin = grid_origin(points[0], small);
        let mut sums: CellMap<Square, (DVec2, f64)> = CellMap::default();
        for &p in points {
            let Some(k) = square(p, origin, small) else {
                continue;
            };
            let s = sums.entry(k).or_insert((DVec2::ZERO, 0.0));
            // From the first point, so that coordinates of millions keep their digits.
            *s = (s.0 + (p - points[0]), s.1 + 1.0);
        }
        if sums.len() <= MOST_PLACES {
            let mut all: Vec<(Square, DVec2)> = sums
                .into_iter()
                .map(|(k, (s, n))| (k, points[0] + s / n))
                .collect();
            all.sort_unstable_by_key(|a| a.0);
            break all.into_iter().map(|a| a.1).collect::<Vec<_>>();
        }
        small *= 1.5;
    };
    let count = places.len();
    // What is seen around a point has to be longer than the noise is wide.
    let field = Field::new(
        places,
        (6.0 * spec.tolerance).max(0.6 * spec.gap).max(span / 1e14),
    );
    let places = &field.places;
    let seen: Vec<Option<(DVec2, f64)>> = places
        .iter()
        .map(|&p| {
            let around = field.around(p).map(|i| places[i as usize]);
            let (_, dir, off, reach) = fit(around)?;
            (off < 0.3 * reach).then_some((dir, off / reach))
        })
        .collect();
    let mut seeds: Vec<u32> = (0..count as u32)
        .filter(|&i| seen[i as usize].is_some())
        .collect();
    let clear = |i: u32| seen[i as usize].map_or(1.0, |s| s.1);
    seeds.sort_by(|&a, &b| clear(a).total_cmp(&clear(b)).then(a.cmp(&b)));

    let mut used = vec![false; count];
    let mut found: Vec<Line> = Vec::new();
    let (mut squares, mut counted) = (0.0, 0.0);
    let runs_with = |i: u32, dir: DVec2| seen[i as usize].is_none_or(|s| s.0.dot(dir).abs() > 0.8);
    for seed in seeds {
        if used[seed as usize] {
            continue;
        }
        let mut at = places[seed as usize];
        let mut dir = seen[seed as usize].map_or(DVec2::X, |s| s.0);
        let mut ends = [-0.5 * field.size, 0.5 * field.size];
        let mut last: Vec<(f64, u32)> = Vec::new();
        let mut off = 0.0;
        for _ in 0..60 {
            // Look as far ahead as the line is long: that far its direction is known.
            let ahead = (ends[1] - ends[0]).max(spec.gap);
            let mut near = field.along(at, dir, [ends[0] - ahead, ends[1] + ahead], spec.tolerance);
            near.retain(|&(_, i)| !used[i as usize] && runs_with(i, dir));
            // Only what goes on from the line without a gap.
            let middle = 0.5 * (ends[0] + ends[1]);
            let Some(start) = (0..near.len()).min_by(|&a, &b| {
                (near[a].0 - middle)
                    .abs()
                    .total_cmp(&(near[b].0 - middle).abs())
            }) else {
                near.clear();
                last = near;
                break;
            };
            let (mut a, mut b) = (start, start);
            while a > 0 && near[a].0 - near[a - 1].0 <= spec.gap {
                a -= 1;
            }
            while b + 1 < near.len() && near[b + 1].0 - near[b].0 <= spec.gap {
                b += 1;
            }
            near.truncate(b + 1);
            near.drain(..a);
            let same = near.len() == last.len()
                && near.first().map(|n| n.1) == last.first().map(|n| n.1)
                && near.last().map(|n| n.1) == last.last().map(|n| n.1);
            last = near;
            let Some((mid, new, o, _)) = fit(last.iter().map(|&(_, i)| places[i as usize])) else {
                break;
            };
            let new = if new.dot(dir) < 0.0 { -new } else { new };
            at = mid;
            dir = new;
            off = o;
            let along = |i: u32| (places[i as usize] - at).dot(dir);
            ends = last
                .iter()
                .fold([f64::INFINITY, f64::NEG_INFINITY], |[lo, hi], &(_, i)| {
                    [lo.min(along(i)), hi.max(along(i))]
                });
            if same {
                break;
            }
        }
        let length = ends[1] - ends[0];
        if last.len() < 5 || length < spec.min_length || length < 4.0 * spec.tolerance {
            used[seed as usize] = true;
            continue;
        }
        // What lies beside the line is its noise, and gives no line of its own.
        for (_, i) in field.along(at, dir, ends, 2.0 * spec.tolerance) {
            if runs_with(i, dir) {
                used[i as usize] = true;
            }
        }
        squares += off * off * last.len() as f64;
        counted += last.len() as f64;
        found.push(Line { at, dir, ends });
    }
    let on = used_by_lines(&field, &found, spec.tolerance);
    Found {
        lines: joined(&found, spec.gap),
        off: if counted > 0.0 {
            (squares / counted).sqrt()
        } else {
            0.0
        },
        share: if count > 0 {
            on as f64 / count as f64
        } else {
            0.0
        },
    }
}

/// How many places lie along the lines.
fn used_by_lines(field: &Field, lines: &[Line], tolerance: f64) -> usize {
    let mut on: Vec<u32> = lines
        .iter()
        .flat_map(|l| field.along(l.at, l.dir, l.ends, 2.0 * tolerance))
        .map(|a| a.1)
        .collect();
    on.sort_unstable();
    on.dedup();
    on.len()
}

/// The lines with ends that come near another line brought to where the two cross.
fn joined(lines: &[Line], gap: f64) -> Vec<[DVec2; 2]> {
    let end_of = |i: usize, side: usize| {
        let line = &lines[i];
        let t = line.ends[side];
        let mut best = (gap, t);
        for (j, other) in lines.iter().enumerate() {
            let turn = line.dir.perp_dot(other.dir);
            // Lines within 10 degrees of each other cross too far away to tell where.
            if i == j || turn.abs() < 0.17 {
                continue;
            }
            let here = (other.at - line.at).perp_dot(other.dir) / turn;
            let there = (other.at - line.at).perp_dot(line.dir) / turn;
            let off = (here - t).abs();
            if off < best.0 && there >= other.ends[0] - gap && there <= other.ends[1] + gap {
                best = (off, here);
            }
        }
        best.1
    };
    (0..lines.len())
        .map(|i| {
            let line = &lines[i];
            let (a, b) = (end_of(i, 0), end_of(i, 1));
            let [a, b] = if a < b { [a, b] } else { line.ends };
            [line.at + line.dir * a, line.at + line.dir * b]
        })
        .collect()
}
