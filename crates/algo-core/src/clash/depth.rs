//! How deep one part reaches into another: the point of its surface that lies inside the other,
//! the farthest from the other's surface.
//!
//! Points alone could miss it, so whole pieces of surface are looked at, the most promising
//! first. A point `r` away from one at depth `d` is at most `d + r` deep, which rules out most
//! of a surface at once; what lies over a flat face is cut off in one piece, however large it is.
//! The search ends when nothing left could be deeper by more than a hundredth.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use glam::DVec3;

use super::shape::{Key, Nearest, Shape, bounds, box_gap};
use super::triangles::{Flat, crossing};

/// Most points one search asks for their depth.
const MOST_ASKED: usize = 400_000;
/// The depth is found to this part of itself.
const PRECISION: f64 = 0.01;
/// Slivers narrower than this part of the tolerance are as deep as the surface beside them.
const SLIVER: f64 = 0.01;
/// This part of the tolerance is nothing: how far faces reach through each other by rounding.
pub(super) const ROUNDING: f64 = 1e-3;
/// Triangles through a piece for it to be divided along one of them rather than in halves.
const FEW: usize = 12;
/// Bodies of a part that are held against the other to find the same thing twice in one place.
const MOST_BODIES: usize = 256;

#[derive(Debug, Clone, Copy)]
pub(super) struct Depth {
    pub(super) depth: f64,
    /// A point that deep.
    pub(super) at: DVec3,
    /// Whether nothing deeper can have been missed.
    pub(super) settled: bool,
}

impl Depth {
    pub(super) const NONE: Self = Self {
        depth: 0.0,
        at: DVec3::ZERO,
        settled: true,
    };
}

/// A flat piece of the surface, convex.
struct Piece {
    outline: Vec<DVec3>,
    flat: Flat,
    /// No point of the whole triangle is deeper than this.
    limit: f64,
    /// The surface nearest to its middle.
    nearest: Nearest,
    /// Whether its middle is inside.
    inside: bool,
}

enum Item {
    Node(usize),
    Piece(Box<Piece>),
}

struct Search<'a> {
    solid: &'a Shape,
    tolerance: f64,
    best: Depth,
    asked: usize,
    /// Upper bounds of the items, in the order to look at them; the first found first when even.
    order: BinaryHeap<(Key, Reverse<usize>)>,
    items: Vec<Option<Item>>,
}

/// The deepest point of `skin`'s surface inside `solid`, which has to be closed, or `known` when
/// that is deeper.
pub(super) fn reach_inside(skin: &Shape, solid: &Shape, known: Depth, tolerance: f64) -> Depth {
    let mut s = Search {
        solid,
        tolerance,
        best: known,
        asked: 0,
        order: BinaryHeap::new(),
        items: Vec::new(),
    };
    s.add(f64::INFINITY, Item::Node(0));
    while let Some((Key(bound), Reverse(i))) = s.order.pop() {
        if bound <= s.enough() {
            break;
        }
        if s.asked > MOST_ASKED {
            s.best.settled = false;
            break;
        }
        match s.items[i].take() {
            Some(Item::Node(n)) => s.open_node(skin, n),
            Some(Item::Piece(p)) => s.divide(*p),
            None => {}
        }
    }
    s.best
}

fn middle(points: &[DVec3]) -> DVec3 {
    points.iter().copied().sum::<DVec3>() / points.len() as f64
}

fn area(outline: &[DVec3]) -> f64 {
    let sum: DVec3 = outline
        .windows(2)
        .skip(1)
        .map(|w| (w[0] - outline[0]).cross(w[1] - outline[0]))
        .sum();
    0.5 * sum.length()
}

/// The two corners farthest apart.
fn longest(outline: &[DVec3]) -> [DVec3; 2] {
    let mut best = [outline[0], outline[1]];
    for (i, &p) in outline.iter().enumerate() {
        for &q in &outline[i + 1..] {
            if p.distance_squared(q) > best[0].distance_squared(best[1]) {
                best = [p, q];
            }
        }
    }
    best
}

impl Search<'_> {
    /// Surface no deeper than this is of no interest any more.
    fn enough(&self) -> f64 {
        (self.best.depth + (PRECISION * self.best.depth).max(0.1 * self.tolerance))
            .max(self.tolerance)
    }

    fn add(&mut self, bound: f64, item: Item) {
        if bound > self.enough() {
            self.order.push((Key(bound), Reverse(self.items.len())));
            self.items.push(Some(item));
        }
    }

    /// The surface nearest to `middle`, unless it shows that none of these points, nor any
    /// between them, is deep enough: they are all near it, or all near the same face.
    fn ask(&mut self, middle: DVec3, points: &[DVec3]) -> Option<(Nearest, f64)> {
        self.asked += 1;
        let enough = self.enough();
        let radius = points
            .iter()
            .map(|p| p.distance(middle))
            .fold(0.0, f64::max);
        let nearest = self.solid.nearest(middle);
        let [a, b, c] = self.solid.solid.tris[nearest.triangle];
        let near = |p: &DVec3| {
            crate::lattice::closest_point_on_triangle(*p, a, b, c).distance(*p) <= enough
        };
        (nearest.distance + radius > enough && !points.iter().all(near))
            .then_some((nearest, radius))
    }

    fn open_node(&mut self, skin: &Shape, n: usize) {
        let node = skin.solid.nodes[n];
        let first = node.start as usize;
        if node.count == 0 {
            for child in [first, first + 1] {
                let c = skin.solid.nodes[child];
                if box_gap((c.min, c.max), self.solid.bounds()) > 0.0 {
                    continue;
                }
                let corners: [DVec3; 8] = std::array::from_fn(|k| {
                    let pick = |axis: usize| {
                        if k >> axis & 1 == 0 {
                            c.min[axis]
                        } else {
                            c.max[axis]
                        }
                    };
                    DVec3::new(pick(0), pick(1), pick(2))
                });
                let middle = c.min.midpoint(c.max);
                let Some((nearest, radius)) = self.ask(middle, &corners) else {
                    continue;
                };
                let inside = nearest.distance < radius || self.solid.solid.contains(middle);
                if inside {
                    self.add(nearest.distance + radius, Item::Node(child));
                }
            }
            return;
        }
        let (low, high) = self.solid.bounds();
        for &t in &skin.solid.order[first..first + node.count as usize] {
            let triangle = skin.solid.tris[t as usize];
            let (l, h) = bounds(&triangle);
            let Some(flat) = Flat::of(&triangle) else {
                continue;
            };
            if box_gap((l, h), (low, high)) > 0.0 {
                continue;
            }
            let mut outline = triangle.to_vec();
            for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
                for (at, normal) in [(low, -axis), (high, axis)] {
                    if outline.len() >= 3 {
                        [outline, _] = Flat { at, normal }.split(&outline);
                    }
                }
            }
            self.piece(outline, flat, None);
        }
    }

    /// `limit`: how deep any of the triangle can be, once that is known.
    fn piece(&mut self, outline: Vec<DVec3>, flat: Flat, limit: Option<f64>) {
        if outline.len() < 3 {
            return;
        }
        let [p, q] = longest(&outline);
        if 2.0 * area(&outline) <= SLIVER * self.tolerance * p.distance(q) {
            return;
        }
        let middle = middle(&outline);
        let Some((nearest, radius)) = self.ask(middle, &outline) else {
            return;
        };
        let inside = self.solid.solid.contains(middle);
        if inside && nearest.distance > self.best.depth {
            (self.best.depth, self.best.at) = (nearest.distance, middle);
        }
        let deepest = radius
            + if inside {
                nearest.distance
            } else {
                -nearest.distance
            };
        if deepest <= self.enough() {
            return;
        }
        // A solid that lies against the triangle's plane has no point of it deep inside.
        let limit = limit.unwrap_or_else(|| {
            let reach = |way| {
                self.solid
                    .reach(flat.at, way, self.enough(), radius + nearest.distance)
            };
            reach(flat.normal).min(reach(-flat.normal))
        });
        self.add(
            deepest.min(limit),
            Item::Piece(Box::new(Piece {
                outline,
                flat,
                limit,
                nearest,
                inside,
            })),
        );
    }

    fn divide(&mut self, p: Piece) {
        let pieces = if p.inside {
            self.beside_the_face(&p)
        } else {
            self.along_the_surface(&p)
        };
        for outline in pieces.unwrap_or_else(|| halves(&p.outline)) {
            self.piece(outline, p.flat, Some(p.limit));
        }
    }

    /// The piece without what lies over the face nearest to its middle and close enough to it;
    /// `None` when that is nothing.
    fn beside_the_face(&self, p: &Piece) -> Option<Vec<Vec<DVec3>>> {
        let face = self.solid.solid.tris[p.nearest.triangle];
        let flat = Flat::of(&face)?;
        let enough = self.enough();
        let mut planes = vec![
            Flat {
                at: flat.at + flat.normal * enough,
                normal: flat.normal,
            },
            Flat {
                at: flat.at - flat.normal * enough,
                normal: -flat.normal,
            },
        ];
        for i in 0..3 {
            let outward = (face[(i + 1) % 3] - face[i])
                .cross(flat.normal)
                .try_normalize()?;
            planes.push(Flat {
                at: face[i],
                normal: outward,
            });
        }
        let (mut rest, mut pieces) = (p.outline.clone(), Vec::new());
        for plane in planes {
            let [behind, front] = plane.split(&rest);
            pieces.push(front);
            rest = behind;
            if rest.is_empty() {
                return None;
            }
        }
        (area(&rest) > 1e-3 * area(&p.outline)).then_some(pieces)
    }

    /// A piece whose middle is outside, divided where the surface passes through it; no pieces
    /// when it doesn't, as all of it is outside then. `None` to halve it.
    fn along_the_surface(&self, p: &Piece) -> Option<Vec<Vec<DVec3>>> {
        let (low, high) = bounds(&p.outline);
        let slack = ROUNDING * self.tolerance;
        let (mut count, mut longest) = (0, (0.0, None));
        self.solid.solid.visit(
            |l, h| box_gap((l, h), (low, high)) <= 0.0,
            |t| {
                if let Some([a, b]) = crossing(&p.outline, &p.flat, t, slack) {
                    count += 1;
                    if a.distance(b) > longest.0 {
                        longest = (a.distance(b), Flat::of(t));
                    }
                }
            },
        );
        match longest.1 {
            None => Some(Vec::new()),
            Some(plane) if count <= FEW => Some(plane.split(&p.outline).into()),
            Some(_) => None,
        }
    }
}

fn halves(outline: &[DVec3]) -> Vec<Vec<DVec3>> {
    let [p, q] = longest(outline);
    Flat {
        at: p.midpoint(q),
        normal: (q - p).normalize_or_zero(),
    }
    .split(outline)
    .into()
}

/// A point in the middle of a body of the shape, behind its largest face, and how far it is from
/// the surface.
fn heart(shape: &Shape, largest: usize) -> Option<(DVec3, f64)> {
    let triangle = shape.solid.tris[largest];
    let flat = Flat::of(&triangle)?;
    let from = middle(&triangle);
    let far = 1.01 * shape.solid.diagonal();
    [-flat.normal, flat.normal].into_iter().find_map(|way| {
        let to = from + way * far;
        let hit = shape
            .solid
            .segment_crossings(from, to)
            .into_iter()
            .find(|t| *t > 1e-9)?;
        let p = from.lerp(to, 0.5 * hit);
        shape
            .solid
            .contains(p)
            .then(|| (p, shape.nearest(p).distance))
    })
}

/// The middle of a body, how deep it is in there and how deep in the other shape.
type Heart = (DVec3, f64, f64);

/// The hearts of the bodies of `of` that lie in `other`, with the bodies' places.
fn hearts(of: &Shape, other: &Shape) -> Vec<(usize, Heart)> {
    let near = of
        .bodies
        .iter()
        .enumerate()
        .filter(|(_, b)| box_gap((b.low, b.high), other.bounds()) <= 0.0);
    near.take(MOST_BODIES)
        .filter_map(|(i, body)| Some((i, heart(of, body.largest)?)))
        .filter(|(_, (p, _))| other.solid.contains(*p))
        .map(|(i, (p, own))| (i, (p, own, other.nearest(p).distance)))
        .collect()
}

fn as_depth(&(at, own, other): &Heart) -> Depth {
    Depth {
        depth: own.min(other),
        at,
        settled: true,
    }
}

/// Whether a body of `a` is in `b` once more: bodies in the same box, each with its middle in the
/// other.
pub(super) fn twins(a: &Shape, b: &Shape, tolerance: f64) -> Option<Depth> {
    let same = |i: usize, j: usize| {
        let (p, q) = (&a.bodies[i], &b.bodies[j]);
        let off = (p.low - q.low).abs().max((p.high - q.high).abs());
        off.max_element() <= tolerance && off.max_element() < 0.25 * (p.high - p.low).min_element()
    };
    let near = |i: &usize| (0..b.bodies.len()).any(|j| same(*i, j));
    // Asked first, as it is quick and most parts have no twin.
    if a.bodies.len() * b.bodies.len() > MOST_BODIES * MOST_BODIES
        || !(0..a.bodies.len()).any(|i| near(&i))
    {
        return None;
    }
    let half = |h: &Heart| h.2 >= 0.5 * h.1;
    let in_a = hearts(b, a);
    let (_, heart) = hearts(a, b)
        .into_iter()
        .find(|(i, h)| half(h) && in_a.iter().any(|(j, k)| half(k) && same(*i, *j)))?;
    Some(as_depth(&heart))
}

/// A body of one part whose middle is deep inside the other, for parts whose surfaces lie on each
/// other all over, so that neither surface reaches into the other.
pub(super) fn heart_inside(a: &Shape, b: &Shape, tolerance: f64) -> Option<Depth> {
    let found = hearts(a, b)
        .into_iter()
        .chain(hearts(b, a))
        .map(|(_, h)| as_depth(&h));
    found
        .filter(|d| d.depth > tolerance)
        .max_by(|x, y| x.depth.total_cmp(&y.depth))
}

/// Whether `solid` agrees with itself that a point is so deep inside: everything nearer than its
/// surface has to be inside too. A mesh with faces turned the wrong way or missing doesn't.
pub(super) fn is_sure(solid: &Shape, found: &Depth) -> bool {
    let r = 0.5 * found.depth;
    [DVec3::Y, DVec3::NEG_Y, DVec3::Z, DVec3::NEG_Z]
        .iter()
        .all(|d| solid.solid.contains(found.at + *d * r))
}
