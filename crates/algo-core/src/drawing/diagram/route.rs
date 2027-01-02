//! Ways for the cables: along the lines of a grid, round devices and words, and never two along the
//! same line. Where two cross, both run straight on, so that each can be followed.
//!
//! Each point of the grid has room for one cable that runs level and one that runs upright; a bend
//! takes both. All cables first take their cheapest ways, and those that want the same room then
//! look again and again, the room they fight over costing more each time, until each has its own
//! (negotiated congestion, as circuit boards are routed). Costs are whole numbers and ties go by
//! the order of things, so the same lists give the same ways everywhere.

use std::collections::{BTreeSet, HashMap, HashSet};

use crate::stop;

/// What one step, a bend and a crossing cost.
const STEP: u32 = 2;
const BEND: u32 = 12;
const CROSS: u32 = 4;
/// What room costs that another cable has, in the first round, and how much more after each round:
/// for the room itself, and for as long as it was fought over.
const SHARED: u32 = 10;
const DEARER: u32 = 6;
const FOUGHT: u16 = 3;
/// Rounds of looking for room, and of looking for something better once all have some.
const ROUNDS: u32 = 40;
const BETTER: usize = 4;
/// How much more than alone a cable may cost before the others have to make room for it.
const FAR: u32 = 60;
/// Points looked at before pairs that cross are left as they are.
const PATIENCE: u64 = 6_000_000;

/// Points of the grid are `(right, down)`.
pub(super) type At = (i32, i32);

/// A cable to find a way for: from a point in a direction to a point, arriving in a direction, both
/// right (`true`) or left.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Trip {
    pub from: At,
    pub out: bool,
    pub to: At,
    pub into: bool,
}

/// The ways of several cables.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Found {
    pub ways: Vec<Option<Vec<At>>>,
    /// How often they cross.
    pub crossings: usize,
    /// How many go a long way round.
    pub far: usize,
}

/// What a point holds: cables that run level and upright through it, and how dear its room for each
/// has become.
#[derive(Debug, Clone, Copy, Default)]
struct Cell {
    wall: bool,
    runs: [u16; 2],
    dear: [u16; 2],
    /// What running level and upright costs here more than elsewhere.
    beside: [u8; 2],
}

#[derive(Debug, Clone, Copy)]
struct Queued {
    key: u32,
    cost: u32,
    x: u16,
    y: u16,
    way: u8,
}

/// Monotone priority queue for whole-number keys: 33 buckets by the highest bit in which a key
/// differs from the last one popped. Equal keys come out last-in, first-out, and the number of
/// buckets never grows with the keys.
#[derive(Debug, Clone)]
struct Open {
    buckets: [Vec<Queued>; 33],
    last: u32,
    len: usize,
}

impl Default for Open {
    fn default() -> Self {
        Self { buckets: std::array::from_fn(|_| Vec::new()), last: 0, len: 0 }
    }
}

impl Open {
    fn clear(&mut self) {
        self.buckets.iter_mut().for_each(Vec::clear);
        self.last = 0;
        self.len = 0;
    }

    fn bucket(key: u32, last: u32) -> usize {
        (32 - (key ^ last).leading_zeros()) as usize
    }

    fn push(&mut self, key: u32, cost: u32, x: u16, y: u16, way: u8) {
        let key = key.max(self.last);
        self.buckets[Self::bucket(key, self.last)].push(Queued { key, cost, x, y, way });
        self.len += 1;
    }

    fn pop(&mut self) -> Option<(u32, u16, u16, u8)> {
        if self.len == 0 {
            return None;
        }
        if self.buckets[0].is_empty() {
            let b = (1..33).find(|&b| !self.buckets[b].is_empty()).expect("non-empty open queue");
            let next = self.buckets[b].iter().map(|e| e.key).min().expect("non-empty bucket");
            self.last = next;
            let mut moved = std::mem::take(&mut self.buckets[b]);
            for item in moved.drain(..) {
                let dest = Self::bucket(item.key, self.last);
                self.buckets[dest].push(item);
            }
            self.buckets[b] = moved;
        }
        self.len -= 1;
        let q = self.buckets[0].pop().expect("bucket 0 filled");
        Some((q.cost, q.x, q.y, q.way))
    }
}

#[derive(Debug, Clone)]
pub(super) struct Grid {
    width: i32,
    height: i32,
    cells: Vec<Cell>,
    /// The search that last came to a point by each of the four directions, and its cost then.
    cost: Vec<(u32, u32)>,
    /// The direction in which the point before was entered, by the same index.
    before: Vec<u8>,
    search: u32,
    /// Points looked at.
    looked: u64,
    /// Points to look at in a search, kept so that their room is used again.
    open: Open,
}

/// Right, down, left, up.
const WAYS: [At; 4] = [(1, 0), (0, 1), (-1, 0), (0, -1)];

impl Grid {
    pub fn new(width: i32, height: i32) -> Self {
        let n = (width * height) as usize;
        Self { width, height, cells: vec![Cell::default(); n], cost: vec![(0, 0); 4 * n], before: vec![0; 4 * n], search: 0, looked: 0, open: Open::default() }
    }

    fn index(&self, (x, y): At) -> Option<usize> {
        ((0..self.width).contains(&x) && (0..self.height).contains(&y)).then(|| (y * self.width + x) as usize)
    }

    /// Keep cables off a rectangle, its edges included.
    pub fn wall(&mut self, (x0, y0): At, (x1, y1): At) {
        for y in y0.max(0)..=y1.min(self.height - 1) {
            for x in x0.max(0)..=x1.min(self.width - 1) {
                self.cells[(y * self.width + x) as usize].wall = true;
            }
        }
    }

    /// Make running along the sides of a frame, which lies half a step inside these points, a little
    /// dearer than running clear of it.
    pub fn shun(&mut self, (x0, y0): At, (x1, y1): At) {
        for x in [x0, x0 + 1, x1 - 1, x1] {
            (y0..=y1).filter_map(|y| self.index((x, y))).collect::<Vec<_>>().into_iter().for_each(|i| self.cells[i].beside[1] = 1);
        }
        for y in [y0, y0 + 1, y1 - 1, y1] {
            (x0..=x1).filter_map(|x| self.index((x, y))).collect::<Vec<_>>().into_iter().for_each(|i| self.cells[i].beside[0] = 1);
        }
    }

    /// Whether nothing is on a level line.
    pub fn is_free(&self, y: i32, x0: i32, x1: i32) -> bool {
        (x0.min(x1)..=x0.max(x1)).all(|x| self.index((x, y)).is_some_and(|i| !self.cells[i].wall))
    }

    /// Keep a level line for one cable, which nothing else may run along or cross.
    pub fn keep(&mut self, y: i32, x0: i32, x1: i32) {
        self.wall((x0.min(x1), y), (x0.max(x1), y));
    }

    /// The room a way takes: point by point, level and upright.
    fn room<'a>(&'a self, way: &'a [At]) -> impl Iterator<Item = (usize, [bool; 2])> + 'a {
        way.iter().enumerate().map(|(k, &p)| {
            // Ends go on level into the short piece at the port.
            let mut runs = [k == 0 || k + 1 == way.len(), false];
            for q in [k.checked_sub(1).map(|j| way[j]), way.get(k + 1).copied()].into_iter().flatten() {
                runs[usize::from(q.1 != p.1)] = true;
            }
            (self.index(p).expect("ways lie on the grid"), runs)
        })
    }

    fn mark(&mut self, way: &[At], on: bool) {
        for (i, runs) in self.room(way).collect::<Vec<_>>() {
            for r in (0..2).filter(|&r| runs[r]) {
                let n = &mut self.cells[i].runs[r];
                *n = if on { n.saturating_add(1) } else { n.saturating_sub(1) };
            }
        }
    }

    /// Whether another cable has some of the room a way takes.
    fn is_shared(&self, way: &[At]) -> bool {
        self.room(way).any(|(i, runs)| (0..2).any(|r| runs[r] && self.cells[i].runs[r] > 1))
    }

    /// Ways for all trips, none for those that have none.
    pub fn ways(&mut self, trips: &[Trip]) -> Found {
        // What each would cost if it were alone.
        let alone: Vec<u32> = trips.iter().map(|t| self.way(t, None).map_or(0, |w| self.cost_of(&w))).collect();
        let mut ways: Vec<Option<Vec<At>>> = Vec::with_capacity(trips.len());
        for t in trips {
            let way = self.way(t, Some(SHARED));
            way.iter().for_each(|w| self.mark(w, true));
            ways.push(way);
        }
        self.settle(trips, &mut ways, None);
        // Whoever still has no room of its own gives way to the others.
        for way in ways.iter_mut().rev() {
            if way.as_ref().is_some_and(|w| self.is_shared(w)) {
                self.mark(&way.take().unwrap_or_default(), false);
            }
        }
        self.improve(trips, &mut ways);
        // One that was driven far off its way gets what it wants, if the others can make room for it
        // at less than that costs.
        self.looked = 0;
        for i in 0..ways.len() {
            if self.looked > PATIENCE {
                break;
            }
            let Some(way) = &ways[i] else { continue };
            if self.cost_of(way) <= alone[i] + FAR {
                continue;
            }
            let (old, before) = (ways.clone(), self.total(&ways));
            self.again(&trips[i], &mut ways[i], Some(1));
            self.settle(trips, &mut ways, Some(i));
            if ways.iter().flatten().any(|w| self.is_shared(w)) || self.total(&ways) >= before {
                ways.iter().flatten().for_each(|w| self.mark(w, false));
                ways = old;
                ways.iter().flatten().for_each(|w| self.mark(w, true));
            }
        }
        self.improve(trips, &mut ways);
        self.untie(trips, &mut ways);
        let far = ways.iter().zip(&alone).filter(|(w, alone)| w.as_ref().is_some_and(|w| self.cost_of(w) > *alone + FAR)).count();
        Found { crossings: self.crossings(&ways), far, ways }
    }

    /// Let cables that want the same room look again until each has its own. `first` keeps its way
    /// for half the rounds.
    fn settle(&mut self, trips: &[Trip], ways: &mut [Option<Vec<At>>], first: Option<usize>) {
        for round in 1..=ROUNDS {
            let mut fighting: Vec<usize> = (0..ways.len()).filter(|&i| ways[i].as_ref().is_some_and(|w| self.is_shared(w))).collect();
            if fighting.is_empty() {
                break;
            }
            for c in &mut self.cells {
                for r in 0..2 {
                    c.dear[r] = c.dear[r].saturating_add(FOUGHT.saturating_mul(c.runs[r].saturating_sub(1)));
                }
            }
            fighting.retain(|i| first != Some(*i) || round > ROUNDS / 2);
            for i in fighting {
                self.again(&trips[i], &mut ways[i], Some(SHARED + DEARER * round));
            }
        }
        self.cells.iter_mut().for_each(|c| c.dear = [0; 2]);
    }

    /// Let each look for something cheaper with all others in place.
    fn improve(&mut self, trips: &[Trip], ways: &mut [Option<Vec<At>>]) {
        for _ in 0..BETTER {
            let mut better = false;
            for (t, way) in trips.iter().zip(ways.iter_mut()) {
                better |= self.again(t, way, None);
            }
            if !better {
                break;
            }
        }
    }

    /// Let pairs that cross choose anew, one first and then the other: two that turn one after the
    /// other can only change places together.
    fn untie(&mut self, trips: &[Trip], ways: &mut [Option<Vec<At>>]) {
        self.looked = 0;
        loop {
            let mut better = false;
            for (i, j) in self.pairs(ways) {
                // Large diagrams are left as they are at some point: this only makes them nicer.
                if self.looked > PATIENCE {
                    return;
                }
                let (Some(a), Some(b)) = (ways[i].clone(), ways[j].clone()) else { continue };
                self.mark(&a, false);
                self.mark(&b, false);
                let alone = self.priced(&a) + self.priced(&b) + CROSS * self.meets(&a, &b);
                let mut best = (alone, a, b);
                for turned in [false, true] {
                    let (first, second) = if turned { (j, i) } else { (i, j) };
                    let Some(p) = self.way(&trips[first], None) else { continue };
                    self.mark(&p, true);
                    let q = self.way(&trips[second], None);
                    self.mark(&p, false);
                    let Some(q) = q else { continue };
                    let cost = self.priced(&p) + self.priced(&q) + CROSS * self.meets(&p, &q);
                    if cost < best.0 {
                        best = if turned { (cost, q, p) } else { (cost, p, q) };
                        better = true;
                    }
                }
                self.mark(&best.1, true);
                self.mark(&best.2, true);
                (ways[i], ways[j]) = (Some(best.1), Some(best.2));
            }
            if !better {
                return;
            }
        }
    }

    /// Pairs of cables that cross, each once, in the order of the list.
    fn pairs(&self, ways: &[Option<Vec<At>>]) -> BTreeSet<(usize, usize)> {
        let mut here: HashMap<usize, usize> = HashMap::new();
        let mut out = BTreeSet::new();
        for (i, way) in ways.iter().enumerate() {
            for (cell, _) in way.iter().flat_map(|w| self.room(w)).filter(|(c, _)| self.cells[*c].runs == [1, 1]) {
                if let Some(other) = here.insert(cell, i).filter(|o| *o != i) {
                    out.insert((other, i));
                }
            }
        }
        out
    }

    /// How often two ways cross.
    fn meets(&self, a: &[At], b: &[At]) -> u32 {
        let of: HashSet<usize> = self.room(a).map(|r| r.0).collect();
        self.room(b).filter(|r| of.contains(&r.0)).count() as u32
    }

    /// What a way costs with the cables it crosses, itself not marked.
    fn priced(&self, way: &[At]) -> u32 {
        let crossed: u32 = self.room(way).map(|(i, runs)| if runs == [true, true] { 0 } else { u32::from(self.cells[i].runs[usize::from(runs[0])]) }).sum();
        self.cost_of(way) + CROSS * crossed
    }

    /// What a way costs without the cables it crosses.
    fn cost_of(&self, way: &[At]) -> u32 {
        let start_bend = usize::from(way.len() >= 2 && way[0].1 != way[1].1);
        let bends = start_bend + way.windows(3).filter(|w| (w[0].0 == w[1].0) != (w[1].0 == w[2].0)).count();
        let beside: u32 = way.windows(2).map(|w| u32::from(self.cells[self.index(w[1]).expect("on the grid")].beside[usize::from(w[0].1 != w[1].1)])).sum();
        STEP * way.len() as u32 + BEND * bends as u32 + beside
    }

    fn total(&self, ways: &[Option<Vec<At>>]) -> u32 {
        ways.iter().flatten().map(|w| self.cost_of(w)).sum::<u32>() + CROSS * self.crossings(ways) as u32
    }

    fn crossings(&self, ways: &[Option<Vec<At>>]) -> usize {
        let both = self.cells.iter().filter(|c| c.runs[0] > 0 && c.runs[1] > 0).count();
        let bends = ways.iter().flatten().flat_map(|w| self.room(w)).filter(|(_, runs)| *runs == [true, true]).count();
        both.saturating_sub(bends)
    }

    /// Look again for a way, now that the others are there. Says whether it is another one.
    fn again(&mut self, trip: &Trip, way: &mut Option<Vec<At>>, shared: Option<u32>) -> bool {
        way.iter().for_each(|w| self.mark(w, false));
        let now = self.way(trip, shared);
        let other = now.is_some() && now != *way;
        if other {
            *way = now;
        }
        way.iter().for_each(|w| self.mark(w, true));
        other
    }

    /// The cheapest way. Room that other cables have costs `shared`, or can't be had.
    fn way(&mut self, trip: &Trip, shared: Option<u32>) -> Option<Vec<At>> {
        let (a, b) = (trip.from, trip.to);
        let (out, into) = (if trip.out { 0 } else { 2 }, if trip.into { 0 } else { 2 });
        let (start, goal) = (self.index(a)?, self.index(b)?);
        self.search += 1;
        let search = self.search;
        // What is left to go at least.
        let left = |x: i32, y: i32, way: usize| {
            let (dx, dy) = (b.0 - x, b.1 - y);
            let bends = if way != into {
                1 + u32::from(way == (into + 2) % 4)
            } else if dy != 0 || dx * WAYS[into].0 < 0 {
                2
            } else {
                0
            };
            STEP * (dx.unsigned_abs() + dy.unsigned_abs()) + BEND * bends
        };
        // Points to look at, by what a way through them costs at least. Of several alike the last
        // one found comes first: it is the farthest on.
        let mut open = std::mem::take(&mut self.open);
        open.clear();
        let base = left(a.0, a.1, out);
        self.cost[4 * start + out] = (search, 0);
        open.push(0, 0, a.0 as u16, a.1 as u16, out as u8);
        let mut found = None;
        while let Some((cost, x, y, way)) = open.pop() {
            stop::check();
            let (x, y, way) = (i32::from(x), i32::from(y), usize::from(way));
            let i = (y * self.width + x) as usize;
            if self.cost[4 * i + way] != (search, cost) {
                continue;
            }
            self.looked += 1;
            if i == goal && way == into {
                found = Some(());
                break;
            }
            // Room in a cell for a cable that runs level or upright.
            let room = |c: &Cell, run: usize| match (c.runs[run], shared) {
                (0, _) => Some(u32::from(c.dear[run])),
                (n, Some(s)) => Some(s.saturating_mul(u32::from(n)).saturating_add(u32::from(c.dear[run]))),
                (_, None) => None,
            };
            for (next, step) in WAYS.iter().enumerate() {
                if (next + 2) % 4 == way {
                    continue;
                }
                let mut total = cost.saturating_add(STEP);
                if next != way {
                    // A bend takes the room both ways.
                    let Some(dear) = room(&self.cells[i], next % 2) else { continue };
                    total = total.saturating_add(BEND).saturating_add(dear);
                }
                let q = (x + step.0, y + step.1);
                let Some(j) = self.index(q) else { continue };
                let there = &self.cells[j];
                // The ends themselves lie on the pieces kept for this very cable.
                if there.wall && (j != goal || next != into) {
                    continue;
                }
                let Some(dear) = room(there, next % 2) else { continue };
                total = total
                    .saturating_add(dear)
                    .saturating_add(u32::from(there.beside[next % 2]))
                    .saturating_add(CROSS.saturating_mul(u32::from(there.runs[1 - next % 2])));
                let slot = &mut self.cost[4 * j + next];
                if slot.0 != search || total < slot.1 {
                    *slot = (search, total);
                    self.before[4 * j + next] = way as u8;
                    let at = total.saturating_add(left(q.0, q.1, next)).saturating_sub(base);
                    open.push(at, total, q.0 as u16, q.1 as u16, next as u8);
                }
            }
        }
        self.open = open;
        found.map(|()| self.trace(a, b, into, out))
    }

    fn trace(&self, a: At, b: At, mut way: usize, out: usize) -> Vec<At> {
        let (mut p, mut found) = (b, vec![b]);
        while p != a || way != out {
            let before = self.before[4 * self.index(p).expect("on the grid") + way] as usize;
            p = (p.0 - WAYS[way].0, p.1 - WAYS[way].1);
            found.push(p);
            way = before;
        }
        found.reverse();
        found
    }
}

#[cfg(test)]
mod tests {
    use std::cmp::Reverse;
    use std::collections::BinaryHeap;

    use super::*;
    use crate::random::Rng;

    #[test]
    fn open_matches_heap_lifo_order_up_to_u32_max() {
        let mut rng = Rng::new(7);
        let mut open = Open::default();
        let mut heap: BinaryHeap<(Reverse<u32>, u32, u32, u16, u16, u8)> = BinaryHeap::new();
        let mut seq = 0u32;
        let mut base = 0u32;
        for step in 0..4_000 {
            if step % 3 == 0 && open.len > 0 {
                let got = open.pop();
                let want = heap.pop().map(|(_, _, cost, x, y, way)| (cost, x, y, way));
                assert_eq!(got, want, "step {step}");
                if let Some((cost, _, _, _)) = got {
                    base = base.max(cost);
                }
            }
            let delta = match rng.next_u64() % 6 {
                0 => 0,
                1 => (rng.next_u64() % 5) as u32,
                2 => (rng.next_u64() % 1_000) as u32,
                3 => (rng.next_u64() % 1_000_000) as u32,
                4 => u32::MAX,
                _ => (rng.next_u64() % 64) as u32,
            };
            let key = base.saturating_add(delta);
            let x = (step % 500) as u16;
            let y = (step / 500) as u16;
            let way = (step % 4) as u8;
            open.push(key, key, x, y, way);
            seq += 1;
            heap.push((Reverse(key), seq, key, x, y, way));
        }
        while let Some((_, _, cost, x, y, way)) = heap.pop() {
            assert_eq!(open.pop(), Some((cost, x, y, way)));
        }
        assert_eq!(open.pop(), None);
    }

    #[test]
    fn high_congestion_keeps_open_memory_bounded() {
        let mut g = Grid::new(40, 80);
        g.wall((10, 0), (30, 38));
        g.wall((10, 41), (30, 79));
        // Round-40 shared cost (250) with heavy congestion produces keys > 300M (and even u32::MAX).
        for x in 10..=30 {
            for y in 39..=40 {
                let i = (y * g.width + x) as usize;
                g.cells[i].runs = [u16::MAX, u16::MAX];
                g.cells[i].dear = [u16::MAX, u16::MAX];
            }
        }
        let trip = Trip { from: (5, 40), out: true, to: (35, 40), into: true };
        let way = g.way(&trip, Some(250)).expect("corridor is passable");
        assert_eq!(way.first(), Some(&trip.from));
        assert_eq!(way.last(), Some(&trip.to));
        let cap: usize = g.open.buckets.iter().map(Vec::capacity).sum();
        assert!(cap < 4 * (g.width * g.height) as usize, "unexpectedly large open queue: {cap}");
    }
}
