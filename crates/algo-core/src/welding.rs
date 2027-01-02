//! Points closer than a tolerance made one.
//!
//! A vertex is welded to one in its own or a neighbouring cell of a grid whose cells are as wide as
//! the tolerance, so no seam is split by where the cells happen to lie. The vertices are looked up
//! by blocks of cells, and most need no block but their own.

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

use glam::DVec3;

use crate::error::{CoreError, Result};
use crate::stop;

/// How many cells lie side by side in a block, as a power of two.
const BLOCK_BITS: u32 = 4;

const NONE: u32 = u32::MAX;

/// Hashes the place of a block of cells. The standard one guards against chosen keys, which takes
/// it several times as long.
#[derive(Default)]
struct BlockHasher(u64);

impl Hasher for BlockHasher {
    fn finish(&self) -> u64 {
        self.0 ^ (self.0 >> 32)
    }

    fn write(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            self.write_u64(u64::from(byte));
        }
    }

    fn write_u64(&mut self, x: u64) {
        self.0 = (self.0.rotate_left(23) ^ x).wrapping_mul(0x9e37_79b9_7f4a_7c15);
    }

    fn write_i64(&mut self, x: i64) {
        self.write_u64(x as u64);
    }
}

/// Vertices made of the points of several faces' meshes, in the order they come in.
pub(crate) struct Welding {
    tol: f64,
    vertices: Vec<DVec3>,
    cells: Vec<[i64; 3]>,
    /// For each vertex: the face it came from if all its points so far lie inside that face's
    /// mesh. Two such vertices from different faces are never welded: a face's grid point that
    /// happens to land exactly on a seam would otherwise fold the faces together.
    inside_face: Vec<Option<usize>>,
    /// The last vertex in each block, and for each vertex the one before it in its block.
    last_in: HashMap<[i64; 3], u32, BuildHasherDefault<BlockHasher>>,
    before: Vec<u32>,
}

impl Welding {
    /// `points` is how many there may be.
    pub fn new(tol: f64, points: usize) -> Self {
        Self {
            tol,
            vertices: Vec::with_capacity(points),
            cells: Vec::with_capacity(points),
            inside_face: Vec::with_capacity(points),
            last_in: HashMap::with_capacity_and_hasher(points, Default::default()),
            before: Vec::with_capacity(points),
        }
    }

    pub fn vertices(&self) -> &[DVec3] {
        &self.vertices
    }

    pub fn into_vertices(self) -> Vec<DVec3> {
        self.vertices
    }

    fn cell(&self, p: DVec3) -> [i64; 3] {
        p.to_array().map(|x| {
            let scaled = (x / self.tol).floor();
            if scaled.is_finite() {
                scaled.clamp(i64::MIN as f64 + 4.0, i64::MAX as f64 - 4.0) as i64
            } else {
                0
            }
        })
    }

    /// The vertices up to `reach` cells from a cell along each axis.
    fn around(&self, cell: [i64; 3], reach: i64) -> impl Iterator<Item = u32> + '_ {
        let blocks = cell.map(|c| (c - reach) >> BLOCK_BITS..=(c + reach) >> BLOCK_BITS);
        let [xs, ys, zs] = blocks;
        let all = xs.flat_map(move |x| {
            let zs = zs.clone();
            ys.clone()
                .flat_map(move |y| zs.clone().map(move |z| [x, y, z]))
        });
        let first = |block| self.last_in.get(&block).copied();
        let next = |&v: &u32| Some(self.before[v as usize]).filter(|&v| v != NONE);
        let chain = move |block| std::iter::successors(first(block), next);
        let near = move |&v: &u32| {
            (0..3).all(|k| self.cells[v as usize][k].abs_diff(cell[k]) <= reach as u64)
        };
        all.flat_map(chain).filter(near)
    }

    /// The vertex for a point: the nearest one within the tolerance, or a new one. `own_inside` is
    /// the face that the point is from when it lies inside that face's mesh.
    pub fn add(&mut self, p: DVec3, own_inside: Option<usize>) -> Result<u32> {
        stop::check();
        let cell = self.cell(p);
        // Of several as near, the one in the first cell, and there the first.
        let mut found: Option<(f64, [i64; 3], u32)> = None;
        for v in self.around(cell, 1) {
            if let (Some(a), Some(b)) = (own_inside, self.inside_face[v as usize])
                && a != b
            {
                continue;
            }
            let d2 = p.distance_squared(self.vertices[v as usize]);
            let at = self.cells[v as usize];
            let nearer = |(best, cell, first)| d2 < best || d2 == best && (at, v) < (cell, first);
            if d2 <= self.tol * self.tol && found.is_none_or(nearer) {
                found = Some((d2, at, v));
            }
        }
        if let Some((_, _, v)) = found {
            if self.inside_face[v as usize] != own_inside {
                self.inside_face[v as usize] = None;
            }
            return Ok(v);
        }
        self.push(p, cell, own_inside)
    }

    /// A new vertex for a point, whatever is near.
    fn push(&mut self, p: DVec3, cell: [i64; 3], own_inside: Option<usize>) -> Result<u32> {
        let new = u32::try_from(self.vertices.len())
            .ok()
            .filter(|&v| v != NONE);
        let new = new.ok_or(CoreError::VertexOverflow)?;
        self.vertices.push(p);
        self.cells.push(cell);
        self.inside_face.push(own_inside);
        let block = cell.map(|c| c >> BLOCK_BITS);
        self.before
            .push(self.last_in.insert(block, new).unwrap_or(NONE));
        Ok(new)
    }

    /// Whether a point that was welded to one of the vertices could be within the tolerance of `p`.
    pub fn has_near(&self, p: DVec3) -> bool {
        let reach = 2.0 * self.tol;
        let near = |v| p.distance_squared(self.vertices[v as usize]) <= reach * reach;
        self.around(self.cell(p), 2).any(near)
    }
}

/// Which of some points have another one within a tolerance.
pub(crate) fn close_together(points: &[DVec3], tol: f64) -> Vec<bool> {
    let mut all = Welding::new(tol, points.len());
    let mut close = vec![false; points.len()];
    for (i, &p) in points.iter().enumerate() {
        stop::check();
        let cell = all.cell(p);
        let mut here = false;
        for v in all.around(cell, 2) {
            if p.distance_squared(points[v as usize]) <= tol * tol {
                close[v as usize] = true;
                here = true;
            }
        }
        close[i] = here;
        // There are never too many: each point has a number.
        let _ = all.push(p, cell, None);
    }
    close
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::random::Rng;

    /// The rule that [`Welding::add`] goes by, with every vertex looked at.
    fn by_all(points: &[(DVec3, Option<usize>)], tol: f64) -> (Vec<DVec3>, Vec<u32>) {
        let cell = |p: DVec3| p.to_array().map(|x| (x / tol).floor() as i64);
        let mut vertices: Vec<(DVec3, Option<usize>)> = Vec::new();
        let mut numbers = Vec::new();
        for &(p, own) in points {
            let may = |&(_, &(at, inside)): &(usize, &(DVec3, Option<usize>))| {
                p.distance(at) <= tol && !matches!((own, inside), (Some(a), Some(b)) if a != b)
            };
            let by = |(v, (at, _)): &(usize, &(DVec3, Option<usize>))| {
                (p.distance_squared(*at), cell(*at), *v)
            };
            let near = vertices
                .iter()
                .enumerate()
                .filter(may)
                .map(|found| by(&found));
            match near.min_by(|a, b| a.0.total_cmp(&b.0).then((a.1, a.2).cmp(&(b.1, b.2)))) {
                Some((_, _, v)) => {
                    if vertices[v].1 != own {
                        vertices[v].1 = None;
                    }
                    numbers.push(v as u32);
                }
                None => {
                    numbers.push(vertices.len() as u32);
                    vertices.push((p, own));
                }
            }
        }
        (vertices.into_iter().map(|(p, _)| p).collect(), numbers)
    }

    /// Points in bunches, many of them just about a tolerance apart and some on the sides of cells.
    fn bunches(rng: &mut Rng, tol: f64) -> Vec<(DVec3, Option<usize>)> {
        let mut points = Vec::new();
        for _ in 0..40 {
            let middle = rng.in_box(DVec3::splat(-30.0), DVec3::splat(30.0)) * tol;
            for _ in 0..rng.below(12) {
                let step = rng.in_box(DVec3::splat(-1.2), DVec3::splat(1.2));
                let step = if rng.below(3) == 0 {
                    step.round()
                } else {
                    step
                };
                let own = (rng.below(2) == 0).then(|| rng.below(3) as usize);
                points.push((middle + step * tol, own));
            }
        }
        rng.shuffle(&mut points);
        points
    }

    #[test]
    fn points_are_welded_as_if_all_were_looked_at() {
        let mut rng = Rng::new(7);
        for round in 0..60 {
            let tol = [1.0, 3e-6, 0.25][round % 3];
            let points = bunches(&mut rng, tol);
            let mut welding = Welding::new(tol, points.len());
            let numbers: Vec<u32> = points
                .iter()
                .map(|&(p, own)| welding.add(p, own).unwrap())
                .collect();
            let (vertices, expected) = by_all(&points, tol);
            assert_eq!(numbers, expected);
            assert_eq!(welding.vertices(), vertices);
            // Whatever could still be welded to one of the points is near.
            for _ in 0..100 {
                let p = rng.in_box(DVec3::splat(-31.0), DVec3::splat(31.0)) * tol;
                let could = points.iter().any(|(q, _)| q.distance(p) <= tol);
                assert!(!could || welding.has_near(p));
            }
        }
    }

    #[test]
    fn points_close_together_are_found() {
        let mut rng = Rng::new(8);
        for _ in 0..30 {
            let points: Vec<DVec3> = bunches(&mut rng, 0.5).into_iter().map(|(p, _)| p).collect();
            let close = |(i, p): (usize, &DVec3)| {
                let near = |(j, q): (usize, &DVec3)| i != j && p.distance_squared(*q) <= 0.25;
                points.iter().enumerate().any(near)
            };
            let expected: Vec<bool> = points.iter().enumerate().map(close).collect();
            assert_eq!(close_together(&points, 0.5), expected);
        }
    }
}
