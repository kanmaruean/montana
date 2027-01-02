//! Which particles are close enough to touch.

use std::collections::HashSet;
use std::hash::{BuildHasher, BuildHasherDefault, Hasher};
use std::sync::{RwLock, RwLockReadGuard};

use glam::DVec3;

use super::Model;
use super::turns::Place;

/// Particles that may touch each other. Each part lists those near its own particles, with a
/// margin: until any could have moved further than that, the lists hold.
pub(super) struct Near {
    /// Twice the radius.
    pub reach: f64,
    /// Pairs that a spring joins: they never collide.
    joined: HashSet<(usize, usize), BuildHasherDefault<CellHasher>>,
    grid: RwLock<Grid>,
}

/// Particles by cells of a grid, for looking up which are near.
#[derive(Default)]
pub(super) struct Grid {
    /// How much further than they reach particles are listed.
    margin: f64,
    /// How far any particle can have moved since, and what rounding adds to each move.
    moved: f64,
    rounding: f64,
    /// Counts up each time the lists have to be made again.
    pub version: usize,
    cells: Vec<[i64; 3]>,
    /// Particles by the bucket their cell falls in, in order, and where each bucket starts.
    sorted: Vec<usize>,
    starts: Vec<usize>,
}

/// Fast hash for integer grid cells (FxHash's multiply-rotate); cells come from particle
/// positions, not from untrusted keys, so a fast hash is fine.
#[derive(Default)]
struct CellHasher(u64);

impl Hasher for CellHasher {
    fn write(&mut self, bytes: &[u8]) {
        for chunk in bytes.chunks(8) {
            let mut word = [0u8; 8];
            word[..chunk.len()].copy_from_slice(chunk);
            self.write_u64(u64::from_le_bytes(word));
        }
    }

    fn write_u64(&mut self, i: u64) {
        self.0 = (self.0.rotate_left(5) ^ i).wrapping_mul(0x51_7c_c1_b7_27_22_0a_95);
    }

    fn write_usize(&mut self, i: usize) {
        self.write_u64(i as u64);
    }

    fn finish(&self) -> u64 {
        self.0
    }
}

/// The cell of a grid with cells of `size` that `p` is in.
pub(super) fn cell_of(p: DVec3, size: f64) -> [i64; 3] {
    let s = p / size;
    [s.x.floor() as i64, s.y.floor() as i64, s.z.floor() as i64]
}

impl Near {
    pub fn new(model: &Model, places: &[Place]) -> Self {
        let reach = 2.0 * model.input.collision_radius;
        let mut grid = Grid::default();
        // How fast they move isn't known yet.
        grid.sort(places, reach, f64::INFINITY);
        Self {
            reach,
            joined: model.edges.iter().map(|e| (e[0], e[1])).collect(),
            grid: RwLock::new(grid),
        }
    }

    pub fn grid(&self) -> RwLockReadGuard<'_, Grid> {
        self.grid.read().expect("nothing panics while it is held")
    }

    /// Adds the particles that may touch `i` until `grid` is sorted again to `list`, in their order.
    /// Returns how many pairs that looked at.
    pub fn list(&self, grid: &Grid, i: usize, places: &[Place], list: &mut Vec<usize>) -> u64 {
        let far = self.reach + grid.margin;
        let far = far * far * (1.0 + 1e-9);
        let (first, p) = (list.len(), places[i].get());
        let [x, y, z] = grid.cells[i];
        let mut pairs = 0;
        for dx in -1..=1i64 {
            for dy in -1..=1i64 {
                for dz in -1..=1i64 {
                    let cell = [
                        x.saturating_add(dx),
                        y.saturating_add(dy),
                        z.saturating_add(dz),
                    ];
                    for &j in grid.bucket(&cell) {
                        if grid.cells[j] != cell || j == i {
                            continue;
                        }
                        // Each pair comes up for both of its particles and counts once.
                        pairs += (j > i) as u64;
                        if places[j].get().distance_squared(p) < far
                            && !self.joined.contains(&(i.min(j), i.max(j)))
                        {
                            list.push(j);
                        }
                    }
                }
            }
        }
        list[first..].sort_unstable();
        pairs
    }

    /// Notes that no particle moved further than `by` to get to `places`.
    pub fn moved(&self, by: f64, places: &[Place]) {
        let grid = &mut *self.grid.write().expect("nothing panics while it is held");
        grid.moved += by + grid.rounding;
        // A little sooner than need be, for the rounding of cells.
        if 2.0 * grid.moved >= 0.999 * grid.margin {
            grid.sort(places, self.reach, by);
        }
    }
}

impl Grid {
    /// Sorts the particles into cells again. `by` is how far they move in an iteration: when
    /// that is so much that the lists wouldn't last, they get no margin.
    fn sort(&mut self, places: &[Place], reach: f64, by: f64) {
        let most = 0.5 * reach;
        self.margin = if 8.0 * by > most {
            0.0
        } else {
            (16.0 * by).clamp(0.2 * reach, most)
        };
        self.moved = 0.0;
        self.version += 1;
        let size = reach + self.margin;
        let mut largest = 0.0f64;
        self.cells.clear();
        self.cells.extend(places.iter().map(|place| {
            let p = place.get();
            largest = largest.max(p.abs().max_element());
            cell_of(p, size)
        }));
        self.rounding = 4.0 * f64::EPSILON * largest;
        // How many there are in each bucket, then where each ends, then where each starts.
        let buckets = (2 * places.len()).next_power_of_two();
        self.starts.clear();
        self.starts.resize(buckets + 1, 0);
        for c in &self.cells {
            self.starts[bucket(c, buckets)] += 1;
        }
        let mut end = 0;
        for start in &mut self.starts {
            end += *start;
            *start = end;
        }
        self.sorted.resize(places.len(), 0);
        for (i, c) in self.cells.iter().enumerate().rev() {
            let start = &mut self.starts[bucket(c, buckets)];
            *start -= 1;
            self.sorted[*start] = i;
        }
    }

    fn bucket(&self, cell: &[i64; 3]) -> &[usize] {
        let b = bucket(cell, self.starts.len() - 1);
        &self.sorted[self.starts[b]..self.starts[b + 1]]
    }

    /// What counts as work of `listed` pairs looked at to list particles again: about those that
    /// a grid without margin would have had. So a run takes hardly more of its budget than it
    /// would with such a grid in each iteration, and mostly less.
    pub fn work_of(&self, listed: u64, reach: f64) -> u64 {
        (listed as f64 * (reach / (reach + self.margin)).powi(3)) as u64
    }
}

fn bucket(cell: &[i64; 3], buckets: usize) -> usize {
    let hash = BuildHasherDefault::<CellHasher>::default().hash_one(cell);
    (hash >> 32) as usize & (buckets - 1)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lists_hold_all_that_touch_until_they_are_made_again() {
        let reach = 0.1;
        let direction = |i: usize| {
            let (s, c) = (i as f64 * 2.399963).sin_cos();
            let z = (i as f64 * 0.7548776662).fract() * 2.0 - 1.0;
            DVec3::new(s, c, 0.0) * (1.0 - z * z).sqrt() + DVec3::Z * z
        };
        // A cloud in which each goes its own way, at a steady pace, until walls turn it back.
        let mut at: Vec<DVec3> = (0..300).map(|i| direction(7 * i) * 0.3).collect();
        let mut going: Vec<DVec3> = (0..300).map(direction).collect();
        let places: Vec<Place> = at.iter().map(|_| Place::default()).collect();
        let joined = [(3, 4), (10, 200)];
        for speed in [0.0, 1e-4, 1e-3, 4e-3, 0.03] {
            places.iter().zip(&at).for_each(|(place, &p)| place.set(p));
            let mut grid = Grid::default();
            grid.sort(&places, reach, f64::INFINITY);
            let near = Near {
                reach,
                joined: joined.into_iter().collect(),
                grid: RwLock::new(grid),
            };
            let (mut version, mut lists, mut made) = (0, Vec::new(), 0);
            for _ in 0..120 {
                let grid = near.grid();
                if grid.version != version {
                    version = grid.version;
                    made += 1;
                    lists = (0..at.len())
                        .map(|i| {
                            let mut list = Vec::new();
                            near.list(&grid, i, &places, &mut list);
                            list
                        })
                        .collect();
                }
                drop(grid);
                for (i, list) in lists.iter().enumerate() {
                    let touching = |&j: &usize| {
                        j != i
                            && at[i].distance(at[j]) < reach
                            && !joined.contains(&(i.min(j), i.max(j)))
                    };
                    let all: Vec<usize> = (0..at.len()).filter(touching).collect();
                    assert_eq!(
                        list.iter().copied().filter(touching).collect::<Vec<_>>(),
                        all,
                        "{i} at {speed}"
                    );
                }
                for ((p, v), place) in at.iter_mut().zip(&mut going).zip(&places) {
                    for a in 0..3 {
                        if p[a].abs() > 0.3 {
                            v[a] = -v[a].abs() * p[a].signum();
                        }
                    }
                    *p += *v * speed;
                    place.set(*p);
                }
                near.moved(speed, &places);
            }
            assert!(
                if speed < 0.03 { made < 40 } else { made == 120 },
                "{made} at {speed}"
            );
        }
    }
}
