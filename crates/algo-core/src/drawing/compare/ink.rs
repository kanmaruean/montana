//! Where on paper there are lines: whether what one drawing shows at a point, the other shows too.

use std::collections::HashMap;

use glam::DVec2;

use super::things::{Rect, Stroke, Thing};

/// Side of the squares lines are looked up by, in millimetres on paper.
const CELL: f64 = 2.0;
/// From one point that is looked at to the next along a line.
const STEP: f64 = 0.25;

#[derive(Default)]
pub(super) struct Lines {
    strokes: Vec<Stroke>,
    cells: HashMap<(i32, i32), Vec<u32>>,
    near: f64,
}

/// What of a thing the other drawing doesn't show.
#[derive(Debug, Clone, Default)]
pub(super) struct Bare {
    pub points: Vec<DVec2>,
    /// How many points were looked at.
    pub of: usize,
    /// How many of the bare ones lie on a line of another look.
    pub other_look: usize,
}

impl Bare {
    /// Whether that is more than a point where two lines end a hair apart.
    pub fn is_some(&self) -> bool {
        self.points.len() >= 2
    }

    pub fn part(&self) -> f64 {
        self.points.len() as f64 / self.of.max(1) as f64
    }

    pub fn is_look_only(&self) -> bool {
        self.other_look * 10 >= self.points.len() * 9
    }
}

fn cell(p: DVec2) -> (i32, i32) {
    let c = (p / CELL).floor();
    (c.x as i32, c.y as i32)
}

impl Lines {
    /// The lines of `things` in and near `window`; what lies closer together than `near` is the same.
    pub fn new<'a>(things: impl IntoIterator<Item = &'a Thing>, window: &Rect, near: f64) -> Self {
        let mut out = Self { near, ..Self::default() };
        let wide = window.grown(near.max(1.0));
        for s in things.into_iter().flat_map(|t| &t.strokes) {
            // Only the part inside, so that a line out to the horizon costs no more.
            let Some((a, b)) = inside(s.a, s.b, &wide) else { continue };
            let n = out.strokes.len() as u32;
            out.strokes.push(*s);
            let (lo, hi) = (cell(a.min(b) - near), cell(a.max(b) + near));
            let d = b - a;
            for x in lo.0..=hi.0 {
                // Where the line is in this column.
                let (from, to) = (f64::from(x) * CELL - near, f64::from(x + 1) * CELL + near);
                let (y0, y1) = if d.x.abs() < 1e-9 {
                    (a.y, b.y)
                } else {
                    let y = |at: f64| a.y + d.y * ((at - a.x) / d.x).clamp(0.0, 1.0);
                    (y(from), y(to))
                };
                let first = cell(DVec2::new(0.0, y0.min(y1) - near)).1.max(lo.1);
                let last = cell(DVec2::new(0.0, y0.max(y1) + near)).1.min(hi.1);
                (first..=last).for_each(|y| out.cells.entry((x, y)).or_default().push(n));
            }
        }
        out
    }

    fn at(&self, p: DVec2) -> impl Iterator<Item = &Stroke> {
        let near = move |s: &&Stroke| {
            let d = s.b - s.a;
            let t = ((p - s.a).dot(d) / d.length_squared().max(1e-18)).clamp(0.0, 1.0);
            (s.a + d * t).distance_squared(p) <= self.near * self.near
        };
        self.cells.get(&cell(p)).into_iter().flatten().map(|n| &self.strokes[*n as usize]).filter(near)
    }

    /// Whether there is any line in a box.
    pub fn any_in(&self, r: &Rect) -> bool {
        if !r.lo.cmple(r.hi).all() {
            return false;
        }
        let (lo, hi) = (cell(r.lo), cell(r.hi));
        let w = hi.0.abs_diff(lo.0).saturating_add(1) as u64;
        let h = hi.1.abs_diff(lo.1).saturating_add(1) as u64;
        if w.saturating_mul(h) > self.strokes.len() as u64 {
            return self.strokes.iter().any(|s| inside(s.a, s.b, r).is_some());
        }
        let there = |x: i32, y: i32| self.cells.get(&(x, y)).into_iter().flatten().any(|n| {
            let s = &self.strokes[*n as usize];
            inside(s.a, s.b, r).is_some()
        });
        (lo.0..=hi.0).any(|x| (lo.1..=hi.1).any(|y| there(x, y)))
    }

    /// The points of a thing in `window`, but not in `but`, that lie on no line here that looks the
    /// same. Lines on layers `any_look` names may look different.
    pub fn bare(&self, t: &Thing, window: &Rect, but: Option<&Rect>, any_look: &dyn Fn(usize) -> bool) -> Bare {
        let mut out = Bare::default();
        for s in &t.strokes {
            let Some((a, b)) = inside(s.a, s.b, window) else { continue };
            let n = (a.distance(b) / STEP).ceil().clamp(1.0, 1e5) as usize;
            for k in 0..=n {
                let p = a.lerp(b, k as f64 / n as f64);
                if but.is_some_and(|r| r.holds(p)) {
                    continue;
                }
                out.of += 1;
                let (mut same, mut other) = (false, false);
                for o in self.at(p) {
                    same |= o.look == s.look || any_look(s.layer);
                    other = true;
                }
                if !same {
                    out.points.push(p);
                    out.other_look += usize::from(other);
                }
            }
        }
        out
    }
}

/// The part of a line inside a box.
fn inside(a: DVec2, b: DVec2, r: &Rect) -> Option<(DVec2, DVec2)> {
    let d = b - a;
    let (mut from, mut to) = (0.0f64, 1.0f64);
    for (p, d, lo, hi) in [(a.x, d.x, r.lo.x, r.hi.x), (a.y, d.y, r.lo.y, r.hi.y)] {
        if d == 0.0 {
            if p < lo || p > hi {
                return None;
            }
            continue;
        }
        let (s, t) = ((lo - p) / d, (hi - p) / d);
        from = from.max(s.min(t));
        to = to.min(s.max(t));
    }
    (from <= to).then(|| (if from > 0.0 { a + d * from } else { a }, if to < 1.0 { a + d * to } else { b }))
}

/// Boxes round points that lie together, no two nearer to each other than `apart`.
pub(super) fn spots(points: &[DVec2], apart: f64) -> Vec<Rect> {
    let of = |p: &DVec2| ((p.x / apart).floor() as i32, (p.y / apart).floor() as i32);
    let mut cells: std::collections::BTreeMap<(i32, i32), Rect> = std::collections::BTreeMap::new();
    for p in points {
        let own = Rect::new(*p, *p);
        cells.entry(of(p)).and_modify(|r| *r = r.with(&own)).or_insert(own);
    }
    let mut out = Vec::new();
    while let Some((first, r)) = cells.pop_first() {
        let (mut open, mut whole) = (vec![first], r);
        while let Some((x, y)) = open.pop() {
            for (dx, dy) in (-1..=1).flat_map(|dx| (-1..=1).map(move |dy| (dx, dy))) {
                if let Some(r) = cells.remove(&(x + dx, y + dy)) {
                    whole = whole.with(&r);
                    open.push((x + dx, y + dy));
                }
            }
        }
        out.push(whole);
    }
    out
}
