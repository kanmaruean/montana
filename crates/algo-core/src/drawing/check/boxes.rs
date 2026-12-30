//! Boxes round lines of text, whichever way they are turned, and what is near or in them.

use std::collections::HashMap;

use glam::DVec2;

/// A rectangle that runs along a direction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Box2 {
    pub middle: DVec2,
    /// Half its size along and across.
    pub half: DVec2,
    pub along: DVec2,
}

/// A text on something: the line of text, that of the other when it is a text too, and the corners
/// around where they meet.
pub(super) struct Hit {
    pub word: usize,
    pub with: Option<usize>,
    pub zone: [DVec2; 2],
}

impl Box2 {
    /// A point as it lies from the middle, along and across.
    fn inside(&self, p: DVec2) -> DVec2 {
        let d = p - self.middle;
        DVec2::new(d.dot(self.along), d.dot(self.along.perp()))
    }

    /// How far it reaches from its middle in a direction.
    fn reach(&self, way: DVec2) -> f64 {
        self.half.x * way.dot(self.along).abs() + self.half.y * way.dot(self.along.perp()).abs()
    }

    pub(super) fn corners(&self) -> [DVec2; 2] {
        let reach = DVec2::new(self.reach(DVec2::X), self.reach(DVec2::Y));
        [self.middle - reach, self.middle + reach]
    }

    /// The least way one of the two has to move for them to be apart; zero or less when they are.
    pub(super) fn depth_in(&self, other: &Self) -> f64 {
        let by = other.middle - self.middle;
        let ways = [self.along, self.along.perp(), other.along, other.along.perp()];
        ways.map(|w| self.reach(w) + other.reach(w) - by.dot(w).abs()).into_iter().fold(f64::INFINITY, f64::min)
    }

    /// Whether the two lie on one another, but for `near`.
    pub(super) fn is_like(&self, other: &Self, near: f64) -> bool {
        self.middle.distance(other.middle) <= near && (self.half - other.half).abs().max_element() <= near && self.along.dot(other.along) > 0.999
    }

    /// The corners around what is in both.
    pub(super) fn shared(&self, other: &Self) -> [DVec2; 2] {
        let ([a, b], [c, d]) = (self.corners(), other.corners());
        [a.max(c), b.min(d)]
    }

    /// The box with `by` taken off on all sides; none when nothing is left.
    pub(super) fn shrunk(&self, by: f64) -> Option<Self> {
        let half = self.half - by;
        (half.min_element() > 0.0).then_some(Self { half, ..*self })
    }

    /// Whether lines through `points` pass through the box, or it lies in the area they enclose.
    pub(super) fn meets(&self, points: &[DVec2], closed: bool, area: bool) -> bool {
        let last = if closed { points.last().copied() } else { None };
        let ends = last.into_iter().chain(points.iter().copied()).map(|p| self.inside(p));
        let ends: Vec<DVec2> = ends.collect();
        if ends.windows(2).any(|w| self.is_crossed(w[0], w[1])) {
            return true;
        }
        area && ends.windows(2).filter(|w| (w[0].y > 0.0) != (w[1].y > 0.0) && w[0].x - w[0].y * (w[1].x - w[0].x) / (w[1].y - w[0].y) > 0.0).count() % 2 == 1
    }

    /// Whether a line between two points, given as they lie from the middle, passes through.
    fn is_crossed(&self, a: DVec2, b: DVec2) -> bool {
        let (mut from, mut to) = (0.0f64, 1.0f64);
        for k in 0..2 {
            let (p, d, h) = (a[k], b[k] - a[k], self.half[k]);
            if d.abs() < 1e-12 {
                if p.abs() >= h {
                    return false;
                }
                continue;
            }
            let (s, t) = ((-h - p) / d, (h - p) / d);
            from = from.max(s.min(t));
            to = to.min(s.max(t));
        }
        from < to
    }
}

/// Boxes by the squares of the paper they lie in, to find those near something quickly.
pub(super) struct Grid {
    corners: Vec<[DVec2; 2]>,
    cells: HashMap<(i64, i64), Vec<usize>>,
    /// Boxes covering too many cells to list in every one.
    big: Vec<usize>,
}

/// The side of a square in millimetres.
const CELL: f64 = 10.0;
/// More squares than this and a box is checked directly instead of stored in every cell.
const BIG_CELLS: u64 = 64;

fn cells([lo, hi]: [DVec2; 2]) -> (std::ops::RangeInclusive<i64>, std::ops::RangeInclusive<i64>) {
    let at = |x: f64| (x / CELL).floor() as i64;
    (at(lo.x)..=at(hi.x), at(lo.y)..=at(hi.y))
}

fn cell_count(across: &std::ops::RangeInclusive<i64>, up: &std::ops::RangeInclusive<i64>) -> u64 {
    if across.is_empty() || up.is_empty() {
        return 0;
    }
    let w = across.end().abs_diff(*across.start()).saturating_add(1);
    let h = up.end().abs_diff(*up.start()).saturating_add(1);
    w.saturating_mul(h)
}

impl Grid {
    pub(super) fn new(corners: impl Iterator<Item = [DVec2; 2]>) -> Self {
        let corners: Vec<_> = corners.collect();
        let mut by_cell: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        let mut big = Vec::new();
        for (n, c) in corners.iter().enumerate() {
            let (across, up) = cells(*c);
            let many = cell_count(&across, &up);
            if many == 0 {
                continue;
            }
            if many > BIG_CELLS {
                big.push(n);
                continue;
            }
            for x in across {
                for y in up.clone() {
                    by_cell.entry((x, y)).or_default().push(n);
                }
            }
        }
        Self { corners, cells: by_cell, big }
    }

    /// The boxes whose corners reach into these, in order.
    pub(super) fn near(&self, around: [DVec2; 2]) -> Vec<usize> {
        let meets = |n: &usize| {
            let [lo, hi] = self.corners[*n];
            lo.cmple(around[1]).all() && hi.cmpge(around[0]).all()
        };
        let (across, up) = cells(around);
        let many = cell_count(&across, &up);
        if many == 0 {
            return Vec::new();
        }
        if many > self.corners.len() as u64 {
            return (0..self.corners.len()).filter(meets).collect();
        }
        let mut out: Vec<usize> = self.big.iter().copied().filter(meets).collect();
        for x in across {
            for y in up.clone() {
                out.extend(self.cells.get(&(x, y)).into_iter().flatten().filter(|n| meets(n)));
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }
}
