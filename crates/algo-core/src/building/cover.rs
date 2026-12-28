//! What stands under a sloping roof: solids with upright sides over any flat shape, cut off by
//! the undersides of the slabs above them. Gable walls and rooms under a roof are made this way.
//!
//! A [`Top`] divides the shape, seen from above, into convex cells that each lie under one slab
//! (or reach the full height). The cuts go right across the shape, so neighbouring cells share
//! their corners, and areas, volumes and the closed mesh all come from the same cells.

use std::collections::BTreeMap;

use glam::{DVec2, DVec3};

use super::slab::inside;

/// Lengths closer than this, in metres, are the same: a slab's edge this near a wall's face runs
/// along it.
const SAME_M: f64 = 1e-3;
/// Heights closer than this, in metres, are one corner of the mesh.
const SAME_LEVEL_M: f64 = 1e-6;
/// How far beside a cut to look when asking what lies there, in metres.
const BESIDE_M: f64 = 1e-4;

/// The underside of a slab, as something below it meets it. In the building's units.
#[derive(Debug, Clone, PartialEq)]
pub struct Cover {
    /// The slab's outline as drawn: seen from above, what it covers.
    pub outline: Vec<DVec3>,
    /// A point on the underside, and the upward direction square to it.
    pub on: DVec3,
    pub normal: DVec3,
    /// From the underside straight up to the top face.
    pub rise: f64,
}

impl Cover {
    pub(super) fn scale(&mut self, k: f64) {
        self.outline.iter_mut().for_each(|p| *p *= k);
        self.on *= k;
        self.rise *= k;
    }

    /// The same in metres, seen from `origin` with the level axes x and y.
    pub(super) fn seen_from(&self, origin: DVec3, [x, y]: [DVec3; 2], unit_m: f64) -> Under {
        let flat = |p: DVec3| DVec2::new((p - origin).dot(x), (p - origin).dot(y)) * unit_m;
        let slope = -DVec2::new(self.normal.dot(x), self.normal.dot(y)) / self.normal.z;
        let mut outline: Vec<DVec2> = self.outline.iter().map(|&p| flat(p)).collect();
        outline.dedup_by(|a, b| a.distance(*b) < SAME_M);
        if outline.len() > 1 && outline[0].distance(outline[outline.len() - 1]) < SAME_M {
            outline.pop();
        }
        if super::slab::area(&outline) < 0.0 {
            outline.reverse();
        }
        Under {
            outline,
            at: (self.on.z - origin.z) * unit_m - slope.dot(flat(self.on)),
            slope,
            rise: self.rise * unit_m,
        }
    }
}

/// A [`Cover`] in metres in the axes of what stands below it.
#[derive(Debug, Clone, PartialEq)]
pub struct Under {
    pub outline: Vec<DVec2>,
    /// Height of the underside's plane at the origin, and how it climbs along x and y.
    pub at: f64,
    pub slope: DVec2,
    rise: f64,
}

impl Under {
    pub fn height(&self, p: DVec2) -> f64 {
        self.at + self.slope.dot(p)
    }

    fn level(&self) -> bool {
        self.slope.length() < 1e-9
    }

    fn same_plane(&self, o: &Self) -> bool {
        (self.at - o.at).abs() < 1e-9 && self.slope.distance(o.slope) < 1e-9
    }
}

/// What ends the solid at a place seen from above.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum End {
    /// The full height.
    Height,
    /// A slab's underside, by its place in [`Top::unders`].
    Under(usize),
    /// A slab reaches down to the foot there: nothing is left.
    Nothing(usize),
}

/// A convex part of the shape with one flat top.
#[derive(Debug, Clone, PartialEq)]
pub struct Cell {
    /// Counter-clockwise.
    pub ring: Vec<DVec2>,
    pub end: End,
}

/// A solid's top: what cuts it off where. In metres in the solid's own axes, with its foot at 0.
#[derive(Debug, Clone, PartialEq)]
pub struct Top {
    /// The full height; none when only slabs end the solid.
    pub height: Option<f64>,
    /// The slabs that cut something off.
    pub unders: Vec<Under>,
    pub cells: Vec<Cell>,
}

/// A line across the shape: the points where `normal · p` is `at`.
#[derive(Debug, Clone, Copy)]
struct Line {
    normal: DVec2,
    at: f64,
    /// Points this close to the line are on it.
    close: f64,
}

impl Line {
    fn through(a: DVec2, b: DVec2) -> Option<Self> {
        let along = (b - a).try_normalize()?;
        let normal = DVec2::new(-along.y, along.x);
        Some(Self { normal, at: normal.dot(a), close: SAME_M })
    }

    /// Where two sloping planes, given as heights over the shape, are equally high.
    fn level(at: f64, slope: DVec2) -> Option<Self> {
        let steep = slope.length();
        (steep > 1e-9).then(|| Self { normal: slope / steep, at: -at / steep, close: SAME_M })
    }

    /// The line at `x`, across the x axis: the side of a hole, which may be as narrow as 1 mm.
    fn across(x: f64) -> Self {
        Self { normal: DVec2::X, at: x, close: SAME_LEVEL_M }
    }

    /// Distance to a point, 0 when it is on the line.
    fn off(&self, p: DVec2) -> f64 {
        let d = self.normal.dot(p) - self.at;
        if d.abs() <= self.close { 0.0 } else { d }
    }

    fn same(&self, o: &Self) -> bool {
        let turned = self.normal.dot(o.normal).signum();
        self.normal.distance(o.normal * turned) < 1e-9 && (self.at - o.at * turned).abs() < 1e-6
    }

    /// Cut a convex outline in two along the line; one that lies on one side stays whole. Sides
    /// are cut where only their own ends decide, so outlines that share one stay matched.
    fn split(&self, ring: Vec<DVec2>) -> Vec<Vec<DVec2>> {
        let off: Vec<f64> = ring.iter().map(|&p| self.off(p)).collect();
        if off.iter().all(|&d| d >= 0.0) || off.iter().all(|&d| d <= 0.0) {
            return vec![ring];
        }
        let mut parts = [Vec::new(), Vec::new()];
        for i in 0..ring.len() {
            let j = (i + 1) % ring.len();
            let (p, d, e) = (ring[i], off[i], off[j]);
            for (part, side) in parts.iter_mut().zip([d, -d]) {
                if side >= 0.0 {
                    part.push(p);
                }
            }
            if d * e < 0.0 {
                let cut = self.crossing(p, ring[j]);
                parts.iter_mut().for_each(|part| part.push(cut));
            }
        }
        parts.into_iter().filter(|p| p.len() > 2).collect()
    }

    /// Where the side between two points crosses the line: the same to the last digit whichever
    /// way the side is given.
    fn crossing(&self, a: DVec2, b: DVec2) -> DVec2 {
        let (a, b) = if (a.x, a.y) < (b.x, b.y) { (a, b) } else { (b, a) };
        let (d, e) = (self.normal.dot(a) - self.at, self.normal.dot(b) - self.at);
        a + (b - a) * (d / (d - e))
    }
}

fn cut_all(mut rings: Vec<Vec<DVec2>>, lines: &[Line]) -> Vec<Vec<DVec2>> {
    for line in lines {
        rings = rings.into_iter().flat_map(|r| line.split(r)).collect();
    }
    rings
}

fn middle(ring: &[DVec2]) -> DVec2 {
    let o = ring[0];
    let (mut sum, mut area) = (DVec2::ZERO, 0.0);
    for w in ring[1..].windows(2) {
        let (a, b) = (w[0] - o, w[1] - o);
        let twice = a.perp_dot(b);
        sum += (a + b) * twice / 3.0;
        area += twice;
    }
    if area.abs() > 0.0 { o + sum / area } else { ring.iter().copied().sum::<DVec2>() / ring.len() as f64 }
}

fn area(ring: &[DVec2]) -> f64 {
    let o = ring[0];
    ring[1..].windows(2).map(|w| 0.5 * (w[0] - o).perp_dot(w[1] - o)).sum()
}

fn edges(ring: &[DVec2]) -> impl Iterator<Item = (DVec2, DVec2)> + '_ {
    (0..ring.len()).map(|i| (ring[i], ring[(i + 1) % ring.len()]))
}

fn bounds<'a>(points: impl Iterator<Item = &'a DVec2>) -> [DVec2; 2] {
    points.fold([DVec2::INFINITY, DVec2::NEG_INFINITY], |[lo, hi], &p| [lo.min(p), hi.max(p)])
}

/// Which slab, if any, ends the solid at a place, among `unders`.
fn end_at(unders: &[Under], height: Option<f64>, p: DVec2) -> End {
    let over = unders.iter().enumerate().filter(|(_, u)| inside(&u.outline, p)).map(|(i, u)| (u.height(p), i));
    match over.min_by(|a, b| a.0.total_cmp(&b.0)) {
        Some((z, i)) if z <= 0.0 => End::Nothing(i),
        Some((z, i)) if height.is_none_or(|h| z < h) => End::Under(i),
        _ => End::Height,
    }
}

impl Top {
    /// The top of a solid over `shape`, convex counter-clockwise pieces that share whole sides,
    /// under `unders`. `columns` are places along x to cut at as well. None when no slab cuts it.
    ///
    /// A slab that lies wholly below the foot is not above the solid and leaves it alone.
    pub fn new(shape: &[Vec<DVec2>], height: Option<f64>, unders: Vec<Under>, columns: &[f64]) -> Option<Self> {
        let [lo, hi] = bounds(shape.iter().flatten());
        let near = |u: &Under| {
            let [a, b] = bounds(u.outline.iter());
            a.cmplt(hi).all() && b.cmpgt(lo).all()
        };
        let mut unders: Vec<Under> = unders.into_iter().filter(near).collect();
        // The edges of the slabs that pass over the shape.
        let mut lines: Vec<Line> = Vec::new();
        let add = |line: Option<Line>, lines: &mut Vec<Line>| {
            if let Some(line) = line
                && !lines.iter().any(|l| l.same(&line))
            {
                lines.push(line);
            }
        };
        for (a, b) in unders.iter().flat_map(|u| edges(&u.outline)) {
            if shape.iter().any(|piece| passes_over(a, b, piece)) {
                add(Line::through(a, b), &mut lines);
            }
        }
        let rings = cut_all(shape.to_vec(), &lines);
        // What each slab covers of the shape, and whether that is over it at all.
        let covers = |u: &Under| rings.iter().filter(|r| inside(&u.outline, middle(r))).cloned().collect::<Vec<_>>();
        let highest = |u: &Under, rings: &[Vec<DVec2>]| rings.iter().flatten().map(|&p| u.height(p)).fold(f64::NEG_INFINITY, f64::max);
        unders.retain(|u| highest(u, &covers(u)) + if u.level() { 0.0 } else { u.rise } > SAME_M);
        if unders.is_empty() {
            return None;
        }
        // Where a slab reaches the full height or the foot, and where two slabs meet.
        for (i, u) in unders.iter().enumerate() {
            for z in height.into_iter().chain([0.0]) {
                add(Line::level(u.at - z, u.slope), &mut lines);
            }
            for o in &unders[..i] {
                if rings.iter().map(|r| middle(r)).any(|m| inside(&u.outline, m) && inside(&o.outline, m)) {
                    add(Line::level(u.at - o.at, u.slope - o.slope), &mut lines);
                }
            }
        }
        // Keep the lines with something else on their other side.
        let plane = |end: End| match end {
            End::Under(i) => unders.iter().position(|o| o.same_plane(&unders[i])).unwrap_or(i),
            End::Height => usize::MAX,
            End::Nothing(_) => usize::MAX - 1,
        };
        let rings = cut_all(shape.to_vec(), &lines);
        lines.retain(|line| {
            rings.iter().flat_map(|r| edges(r)).filter(|&(a, b)| line.off(a) == 0.0 && line.off(b) == 0.0).any(|(a, b)| {
                let beside = |side: f64| {
                    let p = 0.5 * (a + b) + line.normal * (side * (BESIDE_M + SAME_M));
                    shape.iter().any(|piece| inside(piece, p)).then(|| plane(end_at(&unders, height, p)))
                };
                matches!((beside(-1.0), beside(1.0)), (Some(p), Some(q)) if p != q)
            })
        });
        lines.extend(columns.iter().map(|&x| Line::across(x)));
        let mut cells: Vec<Cell> = Vec::new();
        let make = |lines: &[Line]| -> Vec<Cell> {
            let rings = cut_all(shape.to_vec(), lines).into_iter();
            rings.map(|ring| Cell { end: end_at(&unders, height, middle(&ring)), ring }).collect()
        };
        // Slabs side by side can cross in height along the edge between them: a corner goes there.
        for _ in 0..2 {
            cells = make(&lines);
            let mut more = Vec::new();
            let sides = sides_of(&cells);
            for (&(a, b), &(i, _)) in &sides {
                let Some(&(j, _)) = sides.get(&(b, a)) else { continue };
                if let (End::Under(u), End::Under(o)) = (cells[i].end, cells[j].end)
                    && i < j
                {
                    let (u, o) = (&unders[u], &unders[o]);
                    let [p, q] = [a, b].map(|p| u.height(point(p)) - o.height(point(p)));
                    if p * q < 0.0 && p.abs().min(q.abs()) > SAME_LEVEL_M {
                        add(Line::level(u.at - o.at, u.slope - o.slope), &mut more);
                    }
                }
            }
            if more.is_empty() {
                break;
            }
            lines.extend(more);
        }
        // Only the slabs that cut something off matter from here on.
        let mut used: Vec<usize> = cells.iter().filter_map(|c| c.end.slab()).collect();
        used.sort_unstable();
        used.dedup();
        if used.is_empty() {
            return None;
        }
        let place = |i: usize| used.binary_search(&i).expect("a used slab");
        for c in &mut cells {
            c.end = match c.end {
                End::Under(i) => End::Under(place(i)),
                End::Nothing(i) => End::Nothing(place(i)),
                End::Height => End::Height,
            };
        }
        let unders = used.iter().map(|&i| unders[i].clone()).collect();
        Some(Self { height, unders, cells })
    }

    /// Height of a cell's top at a place in it.
    pub fn at(&self, cell: &Cell, p: DVec2) -> f64 {
        match cell.end {
            End::Height => self.height.unwrap_or(f64::INFINITY),
            End::Under(i) => self.unders[i].height(p).max(0.0),
            End::Nothing(_) => 0.0,
        }
    }

    /// The cells with something in them.
    pub fn solid(&self) -> impl Iterator<Item = &Cell> {
        self.cells.iter().filter(|c| !matches!(c.end, End::Nothing(_)))
    }

    /// The height where it is the same all over.
    pub fn level(&self) -> Option<f64> {
        let corners = || self.cells.iter().flat_map(|c| c.ring.iter().map(|&p| self.at(c, p)));
        let first = corners().next()?;
        (self.solid().count() == self.cells.len() && corners().all(|z| (z - first).abs() < SAME_LEVEL_M)).then_some(first)
    }

    /// The highest point.
    pub fn highest(&self) -> f64 {
        self.solid().flat_map(|c| c.ring.iter().map(|&p| self.at(c, p))).fold(0.0, f64::max)
    }

    /// Area of the shape that has something on it.
    pub fn area(&self) -> f64 {
        self.solid().map(|c| area(&c.ring)).sum()
    }

    /// Length of the outline of the part that has something on it.
    pub fn perimeter(&self) -> f64 {
        let solid: Vec<Cell> = self.solid().cloned().collect();
        let sides = sides_of(&solid);
        sides.keys().filter(|(a, b)| !sides.contains_key(&(*b, *a))).map(|&(a, b)| point(a).distance(point(b))).sum()
    }

    pub fn volume(&self) -> f64 {
        self.solid().map(|c| area(&c.ring) * self.at(c, middle(&c.ring))).sum()
    }

    /// Area of the upright cut through the solid at `y`.
    pub fn section(&self, y: f64) -> f64 {
        let mut sum = 0.0;
        for c in self.solid() {
            let on: Vec<f64> = edges(&c.ring)
                .filter(|(a, b)| (a.y > y) != (b.y > y))
                .map(|(a, b)| a.x + (b.x - a.x) * (y - a.y) / (b.y - a.y))
                .collect();
            if let [a, b] = on[..] {
                sum += (a - b).abs() * 0.5 * (self.at(c, DVec2::new(a, y)) + self.at(c, DVec2::new(b, y)));
            }
        }
        sum
    }

    /// The lowest the top comes between two places along x.
    pub fn lowest_between(&self, [from, to]: [f64; 2]) -> f64 {
        let within = |c: &&Cell| (from..to).contains(&middle(&c.ring).x);
        self.cells.iter().filter(within).flat_map(|c| c.ring.iter().map(|&p| self.at(c, p))).fold(f64::INFINITY, f64::min)
    }

    /// Whether the undersides cut the solid the same way when each goes on for ever, which holds
    /// for gables, hips and single slopes, but not beside a valley or past a roof's edge.
    pub fn planes_do(&self) -> bool {
        self.cells.iter().all(|c| {
            c.ring.iter().all(|&p| {
                let lowest = self.unders.iter().map(|u| u.height(p)).fold(f64::INFINITY, f64::min);
                lowest.max(0.0) >= self.at(c, p) - SAME_LEVEL_M
            })
        })
    }

    /// The different planes among the undersides.
    pub fn planes(&self) -> Vec<&Under> {
        let mut out: Vec<&Under> = Vec::new();
        for u in &self.unders {
            if !out.iter().any(|o| o.same_plane(u)) {
                out.push(u);
            }
        }
        out
    }

    /// The closed mesh of the solid with `holes` through it along y, given as x and z from and to.
    /// The cells must be cut at the holes' sides, and the holes stay below the top.
    pub(super) fn mesh(&self, holes: &[[[f64; 2]; 2]]) -> (Vec<DVec3>, Vec<[u32; 3]>) {
        // What a cell is made of from the bottom up: each piece ends at a level or at the top.
        #[derive(Clone, Copy, PartialEq)]
        enum Z {
            Level(f64),
            Top,
        }
        let pieces: Vec<Vec<[Z; 2]>> = self
            .cells
            .iter()
            .map(|c| {
                if matches!(c.end, End::Nothing(_)) {
                    return Vec::new();
                }
                let x = middle(&c.ring).x;
                let mut cut: Vec<[f64; 2]> = holes.iter().filter(|h| h[0][0] < x && x < h[0][1]).map(|h| h[1]).collect();
                cut.sort_by(|a, b| a[0].total_cmp(&b[0]));
                let mut out = Vec::new();
                let mut from = 0.0;
                for [lo, hi] in cut {
                    if lo - from > SAME_LEVEL_M {
                        out.push([Z::Level(from), Z::Level(lo)]);
                    }
                    from = hi;
                }
                if !(c.end == End::Height && self.height.is_some_and(|h| h - from <= SAME_LEVEL_M)) {
                    out.push([Z::Level(from), Z::Top]);
                }
                out
            })
            .collect();
        let z = |cell: usize, z: Z, p: DVec2| match z {
            Z::Level(z) => z,
            Z::Top => self.at(&self.cells[cell], p),
        };

        // The heights with a corner at each place seen from above, so that upright sides that
        // meet along a line have the same corners on it.
        let mut corners: BTreeMap<Key, Vec<f64>> = BTreeMap::new();
        for (i, c) in self.cells.iter().enumerate() {
            for &p in &c.ring {
                let at = corners.entry(key(p)).or_default();
                at.extend(pieces[i].iter().flatten().map(|&e| z(i, e, p)));
            }
        }
        let mut vertices = Vec::new();
        let mut index: BTreeMap<Key, Vec<(f64, u32)>> = BTreeMap::new();
        for (k, mut levels) in corners {
            levels.sort_by(f64::total_cmp);
            levels.dedup_by(|a, b| (*a - *b).abs() <= SAME_LEVEL_M);
            let at = index.entry(k).or_default();
            for z in levels {
                at.push((z, vertices.len() as u32));
                vertices.push(point(k).extend(z));
            }
        }
        // The corner at a height, by its place in the list of that point's corners.
        let find = |k: Key, z: f64| {
            let list = &index[&k];
            (0..list.len()).min_by(|&a, &b| (list[a].0 - z).abs().total_cmp(&(list[b].0 - z).abs())).expect("a corner there")
        };
        let corner = |p: DVec2, z: f64| index[&key(p)][find(key(p), z)].1;

        let mut faces: Vec<[u32; 3]> = Vec::new();
        let mut face = |t: [u32; 3]| {
            if t[0] != t[1] && t[1] != t[2] && t[2] != t[0] {
                faces.push(t);
            }
        };
        let sides = sides_of(&self.cells);
        for (i, c) in self.cells.iter().enumerate() {
            for &[lo, hi] in &pieces[i] {
                for w in c.ring[1..].windows(2) {
                    let [a, b, d] = [c.ring[0], w[0], w[1]];
                    face([a, d, b].map(|p| corner(p, z(i, lo, p))));
                    face([a, b, d].map(|p| corner(p, z(i, hi, p))));
                }
            }
            // Upright sides, where this cell has something and the one beside it nothing. Seen
            // from outside, the side runs from a to b with the cell behind it.
            for (a, b) in edges(&c.ring) {
                let beside = sides.get(&(key(b), key(a))).map(|&(j, _)| j);
                let spans = |j: usize| -> Vec<[[f64; 2]; 2]> {
                    pieces[j].iter().map(|&[lo, hi]| [[z(j, lo, a), z(j, lo, b)], [z(j, hi, a), z(j, hi, b)]]).collect()
                };
                let mut open = spans(i);
                for [lo, hi] in beside.map(spans).unwrap_or_default() {
                    open = open.into_iter().flat_map(|s| without(s, [lo, hi])).collect();
                }
                for [lo, hi] in open {
                    let chain = |p: DVec2, lo: f64, hi: f64| -> Vec<u32> {
                        let k = key(p);
                        index[&k][find(k, lo)..=find(k, hi)].iter().map(|c| c.1).collect()
                    };
                    if hi[0] - lo[0] <= SAME_LEVEL_M && hi[1] - lo[1] <= SAME_LEVEL_M {
                        continue;
                    }
                    let (left, right) = (chain(a, lo[0], hi[0]), chain(b, lo[1], hi[1]));
                    let (mut l, mut r) = (0, 0);
                    while l + 1 < left.len() || r + 1 < right.len() {
                        // Step up on the side that is behind, by its share of the way.
                        let share = |at: usize, n: usize| if n > 1 { (at + 1) as f64 / (n - 1) as f64 } else { f64::INFINITY };
                        if r + 1 < right.len() && (l + 1 >= left.len() || share(r, right.len()) <= share(l, left.len())) {
                            face([left[l], right[r], right[r + 1]]);
                            r += 1;
                        } else {
                            face([left[l], right[r], left[l + 1]]);
                            l += 1;
                        }
                    }
                }
            }
        }
        // Corners nothing uses any more, such as those at the foot of an empty cell.
        let mut place = vec![u32::MAX; vertices.len()];
        let mut kept = Vec::new();
        for i in faces.iter_mut().flatten() {
            let to = &mut place[*i as usize];
            if *to == u32::MAX {
                *to = kept.len() as u32;
                kept.push(vertices[*i as usize]);
            }
            *i = *to;
        }
        (kept, faces)
    }
}

impl End {
    fn slab(self) -> Option<usize> {
        match self {
            Self::Under(i) | Self::Nothing(i) => Some(i),
            Self::Height => None,
        }
    }
}

/// What is left of an upright piece of a side once another is taken off, each given by the
/// heights of its lower and its upper edge at the side's two ends.
fn without([lo, hi]: [[f64; 2]; 2], [from, to]: [[f64; 2]; 2]) -> Vec<[[f64; 2]; 2]> {
    let low = |a: [f64; 2], b: [f64; 2]| if a[0] + a[1] < b[0] + b[1] { a } else { b };
    let high = |a: [f64; 2], b: [f64; 2]| if a[0] + a[1] < b[0] + b[1] { b } else { a };
    let some = |[lo, hi]: &[[f64; 2]; 2]| hi[0] + hi[1] - lo[0] - lo[1] > SAME_LEVEL_M;
    [[lo, low(hi, from)], [high(lo, to), hi]].into_iter().filter(some).collect()
}

/// A point by its bits: cells share their corners to the last digit.
type Key = [u64; 2];

fn key(p: DVec2) -> Key {
    // -0 and 0 are one place.
    [p.x + 0.0, p.y + 0.0].map(f64::to_bits)
}

fn point(k: Key) -> DVec2 {
    DVec2::from(k.map(f64::from_bits))
}

/// Which cell has a side from one point to another, and which of its sides that is.
fn sides_of(cells: &[Cell]) -> BTreeMap<(Key, Key), (usize, usize)> {
    let list = cells.iter().enumerate();
    list.flat_map(|(i, c)| edges(&c.ring).enumerate().map(move |(e, (a, b))| ((key(a), key(b)), (i, e)))).collect()
}

/// Whether the line from `a` to `b` passes over the inside of a convex counter-clockwise outline.
fn passes_over(a: DVec2, b: DVec2, ring: &[DVec2]) -> bool {
    let (mut from, mut to) = (0.0f64, 1.0f64);
    for (p, q) in edges(ring) {
        let Some(along) = (q - p).try_normalize() else { continue };
        // How far inside this side each end is.
        let (s, t) = (along.perp_dot(a - p) - SAME_M, along.perp_dot(b - p) - SAME_M);
        if s <= 0.0 && t <= 0.0 {
            return false;
        }
        if s < 0.0 {
            from = from.max(s / (s - t));
        } else if t < 0.0 {
            to = to.min(s / (s - t));
        }
    }
    from < to
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rect([x, w]: [f64; 2], [y, h]: [f64; 2]) -> Vec<DVec2> {
        [[x, y], [w, y], [w, h], [x, h]].map(DVec2::from).to_vec()
    }

    /// A slab over a rectangle whose underside is at `at` over the origin.
    fn under(x: [f64; 2], y: [f64; 2], at: f64, slope: [f64; 2]) -> Under {
        Under { outline: rect(x, y), at, slope: slope.into(), rise: 0.2 }
    }

    fn check(top: &Top, holes: &[[[f64; 2]; 2]], volume: f64) {
        let (vertices, faces) = top.mesh(holes);
        let got: f64 = faces
            .iter()
            .map(|t| t.map(|i| vertices[i as usize]))
            .map(|[a, b, c]| a.dot(b.cross(c)) / 6.0)
            .sum();
        assert!((got - volume).abs() < 1e-9, "{got} for {volume}");
        assert!(crate::geometry::Mesh::new(vertices, faces).unwrap().stats().is_watertight);
    }

    #[test]
    fn a_gable_is_two_planes_with_a_ridge() {
        let roof = vec![under([-1.0, 4.0], [-1.0, 1.0], 1.0, [0.5, 0.0]), under([4.0, 9.0], [-1.0, 1.0], 5.0, [-0.5, 0.0])];
        let top = Top::new(&[rect([0.0, 8.0], [-0.1, 0.1])], Some(10.0), roof, &[]).unwrap();
        assert_eq!(top.cells.len(), 2);
        assert!(top.planes_do());
        assert!((top.section(0.0) - 16.0).abs() < 1e-12 && (top.volume() - 3.2).abs() < 1e-12);
        assert_eq!((top.highest(), top.level()), (3.0, None));
        check(&top, &[], 3.2);
    }

    #[test]
    fn a_roof_down_to_the_floor_leaves_a_triangle() {
        let roof = vec![under([-1.0, 4.0], [-1.0, 1.0], -0.5, [0.5, 0.0]), under([4.0, 9.0], [-1.0, 1.0], 3.5, [-0.5, 0.0])];
        let top = Top::new(&[rect([0.0, 8.0], [0.0, 0.2])], Some(3.0), roof, &[]).unwrap();
        assert!((top.section(0.1) - 0.5 * 6.0 * 1.5).abs() < 1e-12);
        assert!((top.area() - 1.2).abs() < 1e-12 && (top.perimeter() - 12.4).abs() < 1e-12);
        assert!(top.planes_do());
        check(&top, &[], 0.9);
    }

    #[test]
    fn valleys_steps_and_open_ends_are_kept() {
        // Down to a valley, up again, a step down to a flat roof, then no roof at all.
        let roof = vec![
            under([-1.0, 2.0], [-1.0, 1.0], 3.0, [-0.5, 0.0]),
            under([2.0, 4.0], [-1.0, 1.0], 1.0, [0.5, 0.0]),
            under([4.0, 6.0], [-1.0, 1.0], 2.5, [0.0, 0.0]),
        ];
        let top = Top::new(&[rect([0.0, 8.0], [0.0, 0.5])], Some(4.0), roof, &[]).unwrap();
        assert!(!top.planes_do());
        let side = 5.0 + 5.0 + 5.0 + 8.0;
        assert!((top.section(0.25) - side).abs() < 1e-12, "{}", top.section(0.25));
        check(&top, &[], side / 2.0);
    }

    #[test]
    fn slabs_that_cross_in_height_along_their_edge_close() {
        // Side by side, one climbs along y and the other falls.
        let roof = vec![under([-1.0, 1.0], [-1.0, 3.0], 1.0, [0.0, 0.5]), under([1.0, 3.0], [-1.0, 3.0], 2.0, [0.0, -0.5])];
        let top = Top::new(&[rect([0.0, 2.0], [0.0, 2.0])], None, roof, &[]).unwrap();
        check(&top, &[], 3.0 + 3.0);
        // Laid over each other they make a valley or a ridge themselves.
        let roof = vec![under([-1.0, 3.0], [-1.0, 3.0], 1.0, [0.3, 0.5]), under([-1.0, 3.0], [-1.0, 3.0], 2.0, [-0.2, -0.5])];
        let top = Top::new(&[rect([0.0, 2.0], [0.0, 2.0])], None, roof, &[]).unwrap();
        assert!(top.planes_do());
        check(&top, &[], top.volume());
    }

    #[test]
    fn slabs_below_beside_or_above_leave_it_alone() {
        let shape = [rect([0.0, 4.0], [0.0, 0.2])];
        for u in [
            under([-1.0, 5.0], [-1.0, 1.0], 0.0, [0.0, 0.0]),
            under([-1.0, 5.0], [-1.0, 1.0], -1.0, [0.1, 0.0]),
            under([-1.0, 5.0], [0.2, 3.0], 1.0, [0.1, 0.0]),
            under([-1.0, 5.0], [-1.0, 1.0], 3.0, [0.1, 0.0]),
        ] {
            assert_eq!(Top::new(&shape, Some(3.0), vec![u], &[]), None);
        }
        // An edge less than a millimetre inside a face leaves no fin standing.
        let top = Top::new(&shape, Some(3.0), vec![under([-1.0, 5.0], [0.0005, 0.1995], 2.0, [0.0, 0.0])], &[]).unwrap();
        assert_eq!(top.level(), Some(2.0));
    }

    #[test]
    fn holes_go_through_below_the_top() {
        let roof = vec![under([-1.0, 4.0], [-1.0, 1.0], 1.0, [0.5, 0.1]), under([4.0, 9.0], [-1.0, 1.0], 5.0, [-0.5, 0.1])];
        let holes = [[[0.5, 1.0], [0.0, 1.0]], [[3.5, 4.5], [1.0, 2.0]], [[3.5, 4.0], [0.2, 1.0]], [[7.0, 7.5], [0.0, 1.2]]];
        let columns: Vec<f64> = holes.iter().flat_map(|h| h[0]).collect();
        let top = Top::new(&[rect([0.0, 8.0], [0.0, 0.2])], Some(10.0), roof, &columns).unwrap();
        assert!((top.lowest_between([0.5, 1.0]) - 1.25).abs() < 1e-12);
        check(&top, &holes, top.volume() - 0.2 * (0.5 + 1.0 + 0.4 + 0.6));
    }
}
