//! Packing flat parts on sheets.
//!
//! Parts are packed by their true outline as long as it is convex, and otherwise by the convex
//! outline around it (nothing goes into a hollow or a hole). A part may touch another's outline
//! grown by the spacing exactly where its corner lies on the edge of their no-fit polygon, which
//! for convex parts is a Minkowski sum. So every place worth trying is a corner of a no-fit
//! polygon, or where two of them, or one and the sheet's edge, cross. Each part, large ones
//! first, takes the place furthest to the left, so what is left over is one strip on the right.
//! Most of a sheet is soon full, so coarse maps of where discs of a few sizes still fit
//! ([`Open`]) say where corners need not be worked out at all. They never change the result.
//! A few orders and ways to measure "furthest left" are tried, and the one that needs the fewest
//! sheets is kept.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BinaryHeap};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use glam::DVec2;

use crate::stop;

/// Which ways a part may be turned on the sheet. Parts are never turned over.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Turning {
    /// Any way that puts a side along the sheet's sides.
    #[default]
    Free,
    /// By quarter turns: the part's up direction stays square to the sheet.
    Quarter,
    /// The part's up direction stays along the sheet's width, for material with a grain.
    Grain,
}

impl Turning {
    pub const NAMES: [&str; 3] = ["free", "quarter", "grain"];

    pub fn from_name(name: &str) -> Option<Self> {
        match name.trim().to_ascii_lowercase().as_str() {
            "free" => Some(Self::Free),
            "quarter" => Some(Self::Quarter),
            "grain" => Some(Self::Grain),
            _ => None,
        }
    }
}

/// The room on a sheet and between parts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Stock {
    /// The part of the sheet that can be used, from its lower left corner.
    pub size: DVec2,
    pub spacing: f64,
}

/// Where a part goes: turned by `angle` about its own origin, then moved by `by`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Place {
    pub sheet: usize,
    pub angle: f64,
    pub by: DVec2,
}

impl Place {
    pub fn put(&self, p: DVec2) -> DVec2 {
        DVec2::from_angle(self.angle).rotate(p) + self.by
    }
}

/// Lengths closer than this, in mm, are equal.
const EPS: f64 = 1e-6;
/// Corners of the outline a part with a round edge is packed by.
const ROUND_CORNERS: usize = 24;
/// Up to this many parts, no effort is spared.
const FEW_PARTS: usize = 100;

/// How hard to look for a good packing.
struct Effort {
    /// Orders to try, the best being kept.
    orders: usize,
    /// What each part goes as far left with: 0 its middle, 1 its right end, or a point between.
    /// The middle lets triangles lie head to tail.
    aims: &'static [f64],
    /// Longest sides of a part that are tried along the sheet's sides.
    sides: usize,
    /// Corners of the outline that stands for the circle of the spacing.
    round: usize,
    /// A sheet that had no room for a part isn't tried again until parts are smaller by this share.
    smaller: f64,
}

impl Effort {
    fn of(parts: usize) -> Self {
        if parts <= FEW_PARTS {
            Self { orders: 3, aims: &[0.0, 0.25], sides: 4, round: 16, smaller: 0.0 }
        } else {
            Self { orders: 1, aims: &[0.0], sides: 2, round: 8, smaller: 0.1 }
        }
    }
}

pub(super) fn corners(points: &[DVec2]) -> (DVec2, DVec2) {
    points
        .iter()
        .fold((DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)), |(lo, hi), &p| (lo.min(p), hi.max(p)))
}

/// Twice the signed area, positive counterclockwise.
pub(super) fn twice_area(points: &[DVec2]) -> f64 {
    let o = points[0];
    (1..points.len()).map(|i| (points[i - 1] - o).perp_dot(points[i] - o)).sum()
}

/// The middle of the area inside a closed outline.
pub(super) fn centroid(points: &[DVec2]) -> DVec2 {
    let o = points[0];
    let (sum, area) = (1..points.len()).fold((DVec2::ZERO, 0.0), |(sum, area), i| {
        let (a, b) = (points[i - 1] - o, points[i] - o);
        let twice = a.perp_dot(b);
        (sum + (a + b) * twice, area + twice)
    });
    if area == 0.0 { o } else { o + sum / (3.0 * area) }
}

/// The convex outline around `points`, counterclockwise, without points along its sides.
pub(super) fn convex_hull(points: &[DVec2]) -> Vec<DVec2> {
    let mut pts = points.to_vec();
    pts.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    pts.dedup();
    if pts.len() < 3 {
        return pts;
    }
    let mut hull: Vec<DVec2> = Vec::new();
    let mut half = |pts: &mut dyn Iterator<Item = &DVec2>| {
        let start = hull.len();
        for &p in pts {
            while hull.len() >= start + 2 && (hull[hull.len() - 1] - hull[hull.len() - 2]).perp_dot(p - hull[hull.len() - 1]) <= 0.0 {
                hull.pop();
            }
            hull.push(p);
        }
        hull.pop();
    };
    half(&mut pts.iter());
    half(&mut pts.iter().rev());
    hull
}

/// A convex outline without sides shorter than [`EPS`]. Rounding decides which way such a side
/// points, and one that points the wrong way hides the whole part from [`NoFit::holds`].
fn without_tiny_sides(mut hull: Vec<DVec2>) -> Vec<DVec2> {
    hull.dedup_by(|b, a| a.distance(*b) < EPS);
    while hull.len() > 1 && hull[0].distance(hull[hull.len() - 1]) < EPS {
        hull.pop();
    }
    hull
}

/// A convex outline of a few corners around a hull: the hull itself, or, round ones, straight
/// lines touching it all round.
fn few_corners(hull: Vec<DVec2>) -> Vec<DVec2> {
    if hull.len() <= ROUND_CORNERS {
        return hull;
    }
    let lines: Vec<(DVec2, f64)> = (0..ROUND_CORNERS)
        .map(|k| DVec2::from_angle(TAU * k as f64 / ROUND_CORNERS as f64))
        .map(|n| (n, hull.iter().map(|p| p.dot(n)).fold(f64::NEG_INFINITY, f64::max)))
        .collect();
    let meet = |(n, d): (DVec2, f64), (m, e): (DVec2, f64)| DVec2::new(d * m.y - e * n.y, e * n.x - d * m.x) / n.perp_dot(m);
    let around: Vec<DVec2> = (0..ROUND_CORNERS).map(|k| meet(lines[k], lines[(k + 1) % ROUND_CORNERS])).collect();
    // Lines that touch the hull at the same corner meet there, give or take the rounding.
    without_tiny_sides(convex_hull(&around))
}

/// The smallest rectangle around a convex outline, one side along a side of the outline: its
/// longer and shorter side.
pub(super) fn smallest_box(hull: &[DVec2]) -> DVec2 {
    (0..hull.len())
        .map(|i| {
            let back = (hull[(i + 1) % hull.len()] - hull[i]).normalize_or(DVec2::X) * DVec2::new(1.0, -1.0);
            let turned: Vec<DVec2> = hull.iter().map(|&p| back.rotate(p)).collect();
            let (lo, hi) = corners(&turned);
            hi - lo
        })
        .min_by(|a, b| (a.x * a.y).total_cmp(&(b.x * b.y)))
        .map_or(DVec2::ZERO, |s| DVec2::new(s.max_element(), s.min_element()))
}

/// All sums of a point of one convex outline and a point of the other, both counterclockwise.
fn minkowski(a: &[DVec2], b: &[DVec2]) -> Vec<DVec2> {
    let lowest = |p: &[DVec2]| {
        (0..p.len()).min_by(|&i, &j| p[i].y.total_cmp(&p[j].y).then(p[i].x.total_cmp(&p[j].x))).unwrap_or(0)
    };
    let (ia, ib) = (lowest(a), lowest(b));
    let (n, m) = (a.len(), b.len());
    let mut out = Vec::with_capacity(n + m);
    let (mut i, mut j) = (0, 0);
    while i < n || j < m {
        let (pa, pb) = (a[(ia + i) % n], b[(ib + j) % m]);
        out.push(pa + pb);
        let turn = (a[(ia + i + 1) % n] - pa).perp_dot(b[(ib + j + 1) % m] - pb);
        if j == m || (i < n && turn > 0.0) {
            i += 1;
        } else if i == n || turn < 0.0 {
            j += 1;
        } else {
            i += 1;
            j += 1;
        }
    }
    out
}

/// A part turned one way, its lower left corner at the origin.
struct Turned {
    angle: f64,
    /// What was taken off the turned part to bring its corner to the origin.
    corner: DVec2,
    size: DVec2,
    /// The middle of its area.
    middle: DVec2,
    /// The number of the largest of [`Discs`] in it.
    disc: usize,
    /// Discs inside it: the middle of each and which of [`Maps`] it takes.
    probes: Vec<(DVec2, usize)>,
    outline: Vec<DVec2>,
    /// The outline through the origin.
    mirrored: Vec<DVec2>,
}

fn turned_ways(hull: &[DVec2], (disc, probes): &(usize, Vec<(DVec2, usize)>), turning: Turning, sides_tried: usize) -> Vec<Turned> {
    let angles: Vec<f64> = match turning {
        Turning::Grain => vec![-FRAC_PI_2, FRAC_PI_2],
        Turning::Quarter => vec![0.0, FRAC_PI_2, PI, -FRAC_PI_2],
        Turning::Free => {
            let mut sides: Vec<DVec2> = (0..hull.len()).map(|i| hull[(i + 1) % hull.len()] - hull[i]).collect();
            sides.sort_by(|a, b| b.length_squared().total_cmp(&a.length_squared()));
            sides
                .iter()
                .take(sides_tried)
                .flat_map(|s| [0.0, FRAC_PI_2, PI, -FRAC_PI_2].map(|q| q - s.to_angle()))
                .collect()
        }
    };
    let mut out: Vec<Turned> = Vec::new();
    for angle in angles {
        let turn = DVec2::from_angle(angle);
        let mut outline: Vec<DVec2> = hull.iter().map(|&p| turn.rotate(p)).collect();
        let (corner, hi) = corners(&outline);
        for p in &mut outline {
            *p -= corner;
        }
        // Half and quarter turns of a rectangle are the same shape again.
        let same = |t: &Turned| {
            outline.iter().all(|p| t.outline.iter().any(|q| p.distance_squared(*q) < 1e-6))
        };
        if !out.iter().any(same) {
            let mirrored = outline.iter().map(|p| -*p).collect();
            let probes = probes.iter().map(|&(p, map)| (turn.rotate(p) - corner, map)).collect();
            out.push(Turned { angle, corner, size: hi - corner, middle: centroid(&outline), disc: *disc, probes, outline, mirrored });
        }
    }
    out
}

/// How far a point is inside a convex outline.
fn depth(hull: &[DVec2], p: DVec2) -> f64 {
    let side = |i: usize| (hull[(i + 1) % hull.len()] - hull[i]).normalize_or_zero().perp_dot(p - hull[i]);
    (0..hull.len()).map(side).fold(f64::INFINITY, f64::min)
}

/// The middle and radius of a disc inside a convex outline, about as large as fits.
fn disc_inside(hull: &[DVec2]) -> (DVec2, f64) {
    let (lo, hi) = corners(hull);
    let mut best = (centroid(hull), depth(hull, centroid(hull)));
    let mut step = 0.25 * (hi - lo).max_element();
    while step > 0.01 * best.1.max(EPS) {
        let around = (0..8).map(|k| best.0 + DVec2::from_angle(k as f64 * TAU / 8.0) * step);
        match around.map(|p| (p, depth(hull, p))).max_by(|a, b| a.1.total_cmp(&b.1)) {
            Some(better) if better.1 > best.1 => best = better,
            _ => step *= 0.5,
        }
    }
    best
}

/// Discs that tell together where a part has no room, and the number of the large ones: one in the
/// middle, one as far towards each side as it goes, and a small one towards each corner.
fn probes(hull: &[DVec2], (middle, radius): (DVec2, f64), discs: &Discs) -> (usize, Vec<(DVec2, usize)>) {
    let disc = discs.within(radius);
    let large = discs.radius(disc) + 1e3 * EPS;
    let towards = |goal: DVec2, map: usize| {
        let radius = [large, Maps::SMALL * large][map];
        let (mut near, mut far) = (0.0, 1.0);
        for _ in 0..12 {
            let t = 0.5 * (near + far);
            if depth(hull, middle.lerp(goal, t)) > radius { near = t } else { far = t }
        }
        (middle.lerp(goal, near), map)
    };
    let few = hull.len().div_ceil(8);
    let sides = (0..hull.len()).step_by(few).map(|i| towards(hull[i].midpoint(hull[(i + 1) % hull.len()]), 0));
    let corners = hull.iter().step_by(few).map(|&p| towards(p, 1));
    // A part too thin for any disc goes without.
    let fits = depth(hull, middle) > large;
    (disc, if fits { [(middle, 0)].into_iter().chain(sides).chain(corners).collect() } else { Vec::new() })
}

/// Where a part may not go: a no-fit polygon with its corners.
struct NoFit {
    /// Its place among the outlines on the sheet.
    rank: usize,
    outline: Vec<DVec2>,
    lo: DVec2,
    hi: DVec2,
}

impl NoFit {
    fn holds(&self, p: DVec2) -> bool {
        if p.x <= self.lo.x + EPS || p.y <= self.lo.y + EPS || p.x >= self.hi.x - EPS || p.y >= self.hi.y - EPS {
            return false;
        }
        let n = self.outline.len();
        (0..n).all(|i| {
            let (a, b) = (self.outline[i], self.outline[(i + 1) % n]);
            (b - a).perp_dot(p - a) > EPS * a.distance(b)
        })
    }
}

/// Where a segment enters and leaves a convex outline, as a share of its length.
fn crossings(a: DVec2, b: DVec2, outline: &[DVec2]) -> Option<[f64; 2]> {
    let (mut from, mut to) = (0.0, 1.0);
    let d = b - a;
    for (i, &p) in outline.iter().enumerate() {
        let side = outline[(i + 1) % outline.len()] - p;
        // Inside is where side x (point - p) is positive.
        let (at, slope) = (side.perp_dot(a - p), side.perp_dot(d));
        if slope == 0.0 {
            if at < 0.0 {
                return None;
            }
        } else if slope > 0.0 {
            from = f64::max(from, -at / slope);
        } else {
            to = f64::min(to, -at / slope);
        }
    }
    (from <= to).then_some([from, to])
}

#[derive(Clone, Copy)]
struct Size {
    /// Sides of the smallest box around the part.
    sides: DVec2,
    area: f64,
}

impl Size {
    /// Whether this is more than a `share` of another size in every way.
    fn is_over(&self, share: f64, other: Size) -> bool {
        self.sides.x > share * other.sides.x && self.sides.y > share * other.sides.y && self.area > share * other.area
    }
}

/// A place for a part's lower left corner that has yet to be tried, the leftmost first and the
/// lowest of those.
#[derive(PartialEq)]
struct Corner(DVec2);

impl Eq for Corner {}

impl Ord for Corner {
    fn cmp(&self, other: &Self) -> Ordering {
        other.0.x.total_cmp(&self.0.x).then(other.0.y.total_cmp(&self.0.y))
    }
}

impl PartialOrd for Corner {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// An outline on a sheet, grown by the spacing.
struct Grown {
    outline: Vec<DVec2>,
    lo: DVec2,
    hi: DVec2,
}

/// Discs of falling sizes, each a [`Self::STEP`] of the one before.
#[derive(Clone, Copy)]
struct Discs {
    largest: f64,
}

impl Discs {
    const STEP: f64 = 0.8;

    fn radius(&self, k: usize) -> f64 {
        self.largest * Self::STEP.powi(k as i32)
    }

    /// The largest disc that fits in one of this radius with some room to spare, down to 1 µm.
    fn within(&self, radius: f64) -> usize {
        let steps = ((radius - 1e3 * EPS).max(1e3 * EPS) / self.largest).ln() / Self::STEP.ln();
        steps.max(0.0).ceil() as usize
    }
}

/// Where on a sheet the middle of a disc could still be: a map of squares, a bit each, column by
/// column. A bit goes out once the disc reaches into one of the parts from everywhere in its
/// square and in the ones above, right of it and between those. So a point whose square is out
/// has no room for the disc, and where a disc in a part has no room, the part has none.
struct Open {
    radius: f64,
    side: f64,
    /// Numbers of 64 bits a column takes.
    words: usize,
    /// Columns that aren't there yet are all open, as is all above the last row.
    bits: Vec<u64>,
}

impl Open {
    fn new(radius: f64, side: f64, height: f64) -> Self {
        Self { radius, side, words: (height / side) as usize / 64 + 1, bits: Vec::new() }
    }

    fn cell(&self, v: f64) -> usize {
        (v / self.side).max(0.0) as usize
    }

    /// 64 bits of a column, `word` times 64 rows up from `row`.
    fn rows(&self, column: usize, row: usize, word: usize) -> u64 {
        let at = |w: usize| if w < self.words { self.bits.get(column * self.words + w).map_or(u64::MAX, |b| *b) } else { u64::MAX };
        let (w, shift) = (word + row / 64, row % 64);
        if shift == 0 { at(w) } else { at(w) >> shift | at(w + 1) << (64 - shift) }
    }

    /// Take out the squares from which the disc reaches into a part.
    fn close(&mut self, outline: &[DVec2]) {
        let disc: Vec<DVec2> = (0..16).map(|k| DVec2::from_angle(TAU * k as f64 / 16.0) * self.radius).collect();
        let taken = minkowski(outline, &disc);
        let (lo, hi) = corners(&taken);
        let span = |x: f64| {
            let ends = crossings(DVec2::new(x, lo.y), DVec2::new(x, hi.y), &taken)?;
            Some(ends.map(|t| lo.y + (hi.y - lo.y) * t))
        };
        for column in self.cell(lo.x)..self.cell(hi.x) {
            let x = column as f64 * self.side;
            let (Some(a), Some(b)) = (span(x), span(x + 2.0 * self.side)) else {
                continue;
            };
            let from = (a[0].max(b[0]) / self.side).ceil().max(0.0) as usize;
            let to = ((a[1].min(b[1]) / self.side).floor() - 1.0).max(0.0) as usize;
            let start = column * self.words;
            if self.bits.len() < start + self.words {
                self.bits.resize(start + self.words, u64::MAX);
            }
            for row in from..to.min(64 * self.words) {
                self.bits[start + row / 64] &= !(1 << (row % 64));
            }
        }
    }
}

/// The maps for parts of about one size: for the large discs in them and for the small ones.
struct Maps {
    open: [Open; 2],
    /// How many of the sheet's parts are in the maps, and how many there were when they were made.
    parts: usize,
    first: usize,
}

impl Maps {
    /// The small discs, as a share of the large ones.
    const SMALL: f64 = 0.5;
    /// Squares for each part, at most.
    const SQUARES: f64 = 4096.0;

    /// Maps for the parts on a sheet of this height.
    fn new(radius: f64, height: f64, grown: &[Grown]) -> Self {
        let filled = grown.iter().map(|g| g.hi.x).fold(0.0, f64::max) * height;
        let side = (0.25 * radius).max((filled / (Self::SQUARES * grown.len() as f64)).sqrt());
        Self { open: [1.0, Self::SMALL].map(|share| Open::new(share * radius, side, height)), parts: 0, first: grown.len() }
    }
}

/// Where on a sheet the lower left corner of a part could still be, as far as the maps tell: the
/// discs in the part all need room at once.
struct Chance<'a> {
    maps: &'a Maps,
    /// The map of each disc, and the square its middle is in while the corner is in the first one.
    discs: Vec<(usize, [usize; 2])>,
    /// The columns worked out so far.
    columns: Vec<u64>,
}

impl<'a> Chance<'a> {
    fn new(maps: &'a Maps, discs: &[(DVec2, usize)]) -> Self {
        let cell = |v: f64| maps.open[0].cell(v);
        Self { maps, discs: discs.iter().map(|&(p, map)| (map, [cell(p.x), cell(p.y)])).collect(), columns: Vec::new() }
    }

    /// Whether the corner could be in a rectangle.
    fn any(&mut self, lo: DVec2, hi: DVec2) -> bool {
        let map = &self.maps.open[0];
        let ([x0, y0], [x1, y1]) = ([lo.x, lo.y].map(|v| map.cell(v)), [hi.x, hi.y].map(|v| map.cell(v)));
        // Past the last part on the sheet everything is open.
        if x1 >= self.maps.open.iter().map(|open| open.bits.len() / open.words).fold(0, usize::max) {
            return true;
        }
        for column in self.columns.len() / map.words..=x1 {
            for word in 0..map.words {
                let mut open = u64::MAX;
                for &(map, [x, y]) in &self.discs {
                    open &= self.maps.open[map].rows(column + x, y, word);
                    if open == 0 {
                        break;
                    }
                }
                self.columns.push(open);
            }
        }
        (y0 / 64..=(y1 / 64).min(map.words - 1)).any(|word| {
            let from = if word == y0 / 64 { u64::MAX << (y0 % 64) } else { u64::MAX };
            let to = if word == y1 / 64 { u64::MAX >> (63 - y1 % 64) } else { u64::MAX };
            (x0..=x1).any(|column| self.columns[column * map.words + word] & from & to != 0)
        })
    }
}

/// A sheet and the outlines on it.
#[derive(Default)]
struct Filled {
    grown: Vec<Grown>,
    /// The outlines by their left ends.
    order: Vec<usize>,
    /// By the number of the large disc.
    maps: BTreeMap<usize, Maps>,
    /// The last part there was no room for.
    refused: Option<Size>,
}

impl Filled {
    fn add(&mut self, outline: Vec<DVec2>) {
        let (lo, hi) = corners(&outline);
        let at = self.order.partition_point(|&k| self.grown[k].lo.x <= lo.x);
        self.order.insert(at, self.grown.len());
        self.grown.push(Grown { outline, lo, hi });
    }

    /// Bring the maps for parts with a disc of this number up to date.
    fn map(&mut self, disc: usize, discs: &Discs, stock: &Stock) {
        let new = || Maps::new(discs.radius(disc), stock.size.y, &self.grown);
        let maps = self.maps.entry(disc).or_insert_with(new);
        if self.grown.len() > 2 * maps.first {
            *maps = new();
        }
        for g in &self.grown[maps.parts..] {
            maps.open.iter_mut().for_each(|open| open.close(&g.outline));
        }
        maps.parts = self.grown.len();
    }

    /// The best place for a part: the way it is turned and its lower left corner. See
    /// [`Effort::aims`] for `aim`.
    fn find(&mut self, ways: &[Turned], discs: &Discs, stock: &Stock, aim: f64) -> Option<(usize, DVec2)> {
        self.map(ways[0].disc, discs, stock);
        let mut best: Option<(f64, f64, usize, DVec2)> = None;
        for (k, way) in ways.iter().enumerate() {
            let far = way.middle.lerp(way.size, aim);
            let room = stock.size - way.size;
            if room.x < -EPS || room.y < -EPS {
                continue;
            }
            let room = room.max(DVec2::ZERO);
            // Places further right than the best so far can't win.
            let limit = best.map_or(room.x, |b| room.x.min(b.0 - far.x)) + EPS;
            if let Some(p) = self.leftmost(way, room, limit) {
                let (x, y) = (p.x + far.x, p.y + far.y);
                if best.is_none_or(|(bx, by, ..)| x < bx - EPS || (x < bx + EPS && y < by - EPS)) {
                    best = Some((x, y, k, p));
                }
            }
        }
        best.map(|(_, _, k, p)| (k, p))
    }

    /// The leftmost place for a part's lower left corner, and the lowest of those, no further
    /// right than `limit`. A line goes over the sheet from left to right. A corner of the no-fit
    /// polygons is tried once the line has met every polygon that begins left of it, and the first
    /// free one is the answer. Polygons and corners are left out where one of the discs in the part
    /// has no room.
    fn leftmost(&self, way: &Turned, room: DVec2, limit: f64) -> Option<DVec2> {
        let mut chance = Chance::new(&self.maps[&way.disc], &way.probes);
        let mut places: BinaryHeap<Corner> = BinaryHeap::new();
        let add = |chance: &mut Chance, places: &mut BinaryHeap<Corner>, p: DVec2| {
            if p.x > -EPS && p.y > -EPS && p.x < limit && p.y < room.y + EPS {
                let p = p.clamp(DVec2::ZERO, room);
                if chance.any(p, p) {
                    places.push(Corner(p));
                }
            }
        };
        let frame = [DVec2::ZERO, DVec2::new(room.x, 0.0), room, DVec2::new(0.0, room.y)];
        for p in frame {
            add(&mut chance, &mut places, p);
        }
        // The polygons the line has met and not yet left behind.
        let mut near: Vec<NoFit> = Vec::new();
        for next in self.order.iter().map(Some).chain([None]) {
            let left = next.map_or(f64::INFINITY, |&rank| self.grown[rank].lo.x - way.size.x);
            // Corners this far left can't be in the next polygon or any after it.
            while places.peek().is_some_and(|c| c.0.x < left - 2.0 * EPS) {
                let p = places.pop()?.0;
                if !near.iter().any(|f| f.holds(p)) {
                    return Some(p);
                }
            }
            let &rank = next.filter(|_| left < limit + 2.0 * EPS)?;
            let grown = &self.grown[rank];
            let mut meets = |lo: DVec2, hi: DVec2| {
                let (lo, hi) = ((lo - 2.0 * EPS).max(DVec2::ZERO), (hi + 2.0 * EPS).min(room));
                lo.x <= hi.x && lo.y <= hi.y && chance.any(lo, hi)
            };
            if !meets(grown.lo - way.size, grown.hi) {
                continue;
            }
            let outline = minkowski(&grown.outline, &way.mirrored);
            let (lo, hi) = corners(&outline);
            let new = NoFit { rank, outline, lo, hi };
            near.retain(|g| g.hi.x > left - 2.0 * EPS);
            let mut crossed: Vec<DVec2> = new.outline.clone();
            for s in 0..4 {
                let (a, b) = (frame[s], frame[(s + 1) % 4]);
                crossed.extend(crossings(a, b, &new.outline).into_iter().flatten().map(|t| a + (b - a) * t));
            }
            for other in near.iter().filter(|g| new.lo.y <= g.hi.y && g.lo.y <= new.hi.y && meets(new.lo.max(g.lo), new.hi.min(g.hi))) {
                let (f, g) = if new.rank < other.rank { (&new, other) } else { (other, &new) };
                let n = f.outline.len();
                for e in 0..n {
                    let (a, b) = (f.outline[e], f.outline[(e + 1) % n]);
                    let (lo, hi) = (a.min(b), a.max(b));
                    if lo.x > g.hi.x || hi.x < g.lo.x || lo.y > g.hi.y || hi.y < g.lo.y {
                        continue;
                    }
                    let inside = crossings(a, b, &g.outline).into_iter().flatten().filter(|t| *t > 0.0 && *t < 1.0);
                    crossed.extend(inside.map(|t| a + (b - a) * t));
                }
            }
            for p in crossed {
                add(&mut chance, &mut places, p);
            }
            near.push(new);
        }
        None
    }
}

/// A many-sided outline that holds a circle of radius `r`.
fn round(r: f64, sides: usize) -> Vec<DVec2> {
    if r <= 0.0 {
        return vec![DVec2::ZERO];
    }
    // Sides square to x and y, so straight-sided parts end up exactly the spacing apart.
    let reach = r / (PI / sides as f64).cos();
    (0..sides).map(|k| DVec2::from_angle(TAU * (k as f64 + 0.5) / sides as f64) * reach).collect()
}

/// Pack parts, given by their outlines, on as few sheets as it finds. A part that fits no empty
/// sheet gets no place.
pub(super) fn pack(outlines: &[&[DVec2]], stock: &Stock, turning: Turning) -> Vec<Option<Place>> {
    let hulls: Vec<Vec<DVec2>> = outlines.iter().map(|o| few_corners(without_tiny_sides(convex_hull(o)))).collect();
    let effort = Effort::of(hulls.len());
    let inside: Vec<(DVec2, f64)> = hulls.iter().map(|h| disc_inside(h)).collect();
    let discs = Discs { largest: inside.iter().map(|d| d.1).fold(EPS, f64::max) };
    let ways: Vec<Vec<Turned>> =
        hulls.iter().zip(&inside).map(|(h, &d)| turned_ways(h, &probes(h, d, &discs), turning, effort.sides)).collect();
    let fits = |w: &Turned| w.size.x <= stock.size.x + EPS && w.size.y <= stock.size.y + EPS;
    let fitting: Vec<usize> = (0..hulls.len()).filter(|&i| ways[i].iter().any(fits)).collect();
    let grow = round(stock.spacing, effort.round);
    let sizes: Vec<Size> = hulls.iter().map(|h| Size { sides: smallest_box(h), area: 0.5 * twice_area(h) }).collect();
    // What the orders go by.
    let keys: [fn(&Size) -> f64; 3] = [|s| s.area, |s| s.sides.x, |s| s.sides.y];

    let mut best: Option<(usize, f64, Vec<Option<Place>>)> = None;
    for (key, &aim) in keys[..effort.orders].iter().flat_map(|k| effort.aims.iter().map(move |a| (k, a))) {
        let mut order = fitting.clone();
        order.sort_by(|&a, &b| key(&sizes[b]).total_cmp(&key(&sizes[a])).then(a.cmp(&b)));
        let mut sheets: Vec<Filled> = Vec::new();
        let mut places = vec![None; hulls.len()];
        // How far the last sheet is filled.
        let mut reach = 0.0;
        for i in order {
            stop::check();
            let size = sizes[i];
            let mut found = None;
            for (s, filled) in sheets.iter_mut().enumerate() {
                if effort.smaller > 0.0 && filled.refused.is_some_and(|r| size.is_over(1.0 - effort.smaller, r)) {
                    continue;
                }
                if let Some(at) = filled.find(&ways[i], &discs, stock, aim) {
                    found = Some((s, at));
                    break;
                }
                filled.refused = Some(size);
            }
            let (sheet, (k, at)) = found.unwrap_or_else(|| {
                sheets.push(Filled::default());
                reach = 0.0;
                (sheets.len() - 1, Filled::default().find(&ways[i], &discs, stock, aim).expect("the part fits an empty sheet"))
            });
            let way = &ways[i][k];
            let outline: Vec<DVec2> = way.outline.iter().map(|&p| p + at).collect();
            sheets[sheet].add(minkowski(&outline, &grow));
            if sheet + 1 == sheets.len() {
                reach = f64::max(reach, at.x + way.size.x);
            }
            places[i] = Some(Place { sheet, angle: way.angle, by: at - way.corner });
        }
        if best.as_ref().is_none_or(|(n, r, _)| (sheets.len(), reach) < (*n, *r - EPS)) {
            best = Some((sheets.len(), reach, places));
        }
    }
    best.map(|b| b.2).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::random::Rng;

    /// The leftmost free place among all corners of the no-fit polygons, each worked out.
    fn from_every_corner(sheet: &Filled, way: &Turned, room: DVec2) -> Option<DVec2> {
        let no_fit = |(rank, g): (usize, &Grown)| {
            let outline = minkowski(&g.outline, &way.mirrored);
            let (lo, hi) = corners(&outline);
            NoFit { rank, outline, lo, hi }
        };
        let no_fits: Vec<NoFit> = sheet.grown.iter().enumerate().map(no_fit).collect();
        let sides = |p: &[DVec2]| (0..p.len()).map(|i| (p[i], p[(i + 1) % p.len()])).collect::<Vec<_>>();
        let frame = [DVec2::ZERO, DVec2::new(room.x, 0.0), room, DVec2::new(0.0, room.y)];
        let mut places = frame.to_vec();
        for (i, f) in no_fits.iter().enumerate() {
            places.extend(&f.outline);
            let others = no_fits[i + 1..].iter().flat_map(|g| sides(&f.outline).into_iter().map(move |s| (s, g)));
            let edges = sides(&frame).into_iter().map(|s| (s, f));
            for ((a, b), g) in others.chain(edges) {
                places.extend(crossings(a, b, &g.outline).into_iter().flatten().map(|t| a + (b - a) * t));
            }
        }
        places.retain(|p| p.cmpgt(DVec2::splat(-EPS)).all() && p.cmplt(room + EPS).all());
        places.iter_mut().for_each(|p| *p = p.clamp(DVec2::ZERO, room));
        places.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
        places.into_iter().find(|&p| !no_fits.iter().any(|f| f.holds(p)))
    }

    #[test]
    fn the_maps_leave_out_no_place() {
        let stock = Stock { size: DVec2::new(480.0, 360.0), spacing: 3.0 };
        let mut random = Rng::new(7);
        let mut next = |from: f64, to: f64| from + (to - from) * random.next_f64();
        let mut parts: Vec<Vec<DVec2>> = (0..90)
            .map(|k| {
                let (w, h) = match k % 3 {
                    0 => (next(60.0, 120.0), next(40.0, 90.0)),
                    1 => (next(100.0, 200.0), next(8.0, 15.0)),
                    _ => (next(4.0, 30.0), next(4.0, 30.0)),
                };
                let top = if k % 2 == 0 { vec![DVec2::new(w, h), DVec2::new(0.0, h)] } else { vec![DVec2::new(next(0.0, w), h)] };
                let turn = DVec2::from_angle(next(0.0, TAU));
                [DVec2::ZERO, DVec2::new(w, 0.0)].into_iter().chain(top).map(|p| turn.rotate(p)).collect()
            })
            .collect();
        parts.sort_by(|a, b| twice_area(b).total_cmp(&twice_area(a)));
        let inside: Vec<(DVec2, f64)> = parts.iter().map(|p| disc_inside(p)).collect();
        let discs = Discs { largest: inside.iter().map(|d| d.1).fold(0.0, f64::max) };
        let (mut sheet, mut placed) = (Filled::default(), 0);
        for (part, &disc) in parts.iter().zip(&inside) {
            let ways = turned_ways(part, &probes(part, disc, &discs), Turning::Free, 2);
            sheet.map(ways[0].disc, &discs, &stock);
            for way in &ways {
                let room = stock.size - way.size;
                let (found, plain) = (sheet.leftmost(way, room, room.x + EPS), from_every_corner(&sheet, way, room));
                let same = found.zip(plain).map_or(found == plain, |(a, b)| a.distance(b) < 1e-9);
                assert!(same, "{found:?} for {plain:?} with {} parts on the sheet", sheet.grown.len());
            }
            if let Some((k, at)) = sheet.find(&ways, &discs, &stock, 0.0) {
                let outline: Vec<DVec2> = ways[k].outline.iter().map(|&p| p + at).collect();
                sheet.add(minkowski(&outline, &round(stock.spacing, 8)));
                placed += 1;
            }
        }
        assert!((50..90).contains(&placed), "{placed} of 90 parts fit: the sheet should get full, and only then");
    }
}
