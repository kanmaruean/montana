//! Two parts against each other.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use glam::DVec3;

use super::depth::{Depth, ROUNDING, heart_inside, is_sure, reach_inside, twins};
use super::shape::{Key, Shape, Triangle, bounds, box_gap};
use super::triangles::{Flat, apart, crossing, passes_through};

#[derive(Debug, Clone, PartialEq)]
pub(super) enum Found {
    /// Farther apart than asked about.
    Clear,
    /// Their surfaces meet, and neither reaches into the other by more than the tolerance.
    Touching,
    Near {
        gap: f64,
        /// The nearest point of each.
        between: [DVec3; 2],
    },
    Overlap {
        depth: f64,
        at: DVec3,
        /// Corners of the box around what they share.
        shared: [DVec3; 2],
        /// Whether they could reach deeper into each other than `depth`.
        at_least: bool,
    },
    /// Their surfaces pass through each other by more than the tolerance, though no point of one is
    /// as deep as that in the other: walls of thin metal, or surfaces that enclose nothing.
    Through { at: DVec3, shared: [DVec3; 2] },
    /// Bodies of both fill the same place.
    Same {
        depth: f64,
        at: DVec3,
        shared: [DVec3; 2],
    },
    /// What kept them from being checked.
    Unsettled(&'static str),
}

/// A point with this part of a full surface around it could be inside of what was meant as a solid;
/// outside of one it would be next to nothing.
const ENCLOSED: f64 = 0.1;

const COULD_BE_INSIDE: &str =
    "could be inside the other, whose surface is open, so that it has no inside to look into";
const TOO_SHALLOW: &str =
    "both have open surfaces, which pass through each other by too little to measure";
const TOO_MUCH_WORK: &str = "touch or overlap along too many faces to tell how deep";
const NOT_SURE: &str = "seem to overlap, but the faces of one don't agree which side is inside";

/// Every pair of triangles whose boxes come within `gap` of each other, until `f` says stop.
fn close_triangles(
    a: &Shape,
    b: &Shape,
    gap: f64,
    mut f: impl FnMut(&Triangle, &Triangle) -> bool,
) {
    let mut stack = vec![(0, 0)];
    while let Some((i, j)) = stack.pop() {
        let (m, n) = (a.solid.nodes[i], b.solid.nodes[j]);
        if box_gap((m.min, m.max), (n.min, n.max)) > gap {
            continue;
        }
        let (first_m, first_n) = (m.start as usize, n.start as usize);
        if m.count > 0 && n.count > 0 {
            for &s in &a.solid.order[first_m..first_m + m.count as usize] {
                for &t in &b.solid.order[first_n..first_n + n.count as usize] {
                    let (s, t) = (&a.solid.tris[s as usize], &b.solid.tris[t as usize]);
                    if box_gap(bounds(s), bounds(t)) <= gap && !f(s, t) {
                        return;
                    }
                }
            }
        } else if n.count > 0 || m.count == 0 && m.min.distance(m.max) >= n.min.distance(n.max) {
            stack.extend([(first_m + 1, j), (first_m, j)]);
        } else {
            stack.extend([(i, first_n + 1), (i, first_n)]);
        }
    }
}

/// How far apart the surfaces are and where, when that is less than `limit`. Anything up to
/// `near` is as good as the least.
fn surfaces_apart(a: &Shape, b: &Shape, limit: f64, near: f64) -> Option<(f64, [DVec3; 2])> {
    let gap = |i: usize, j: usize| {
        let (m, n) = (a.solid.nodes[i], b.solid.nodes[j]);
        box_gap((m.min, m.max), (n.min, n.max))
    };
    let mut best: Option<(f64, [DVec3; 2])> = None;
    let mut heap = BinaryHeap::from([Reverse((Key(gap(0, 0)), 0, 0))]);
    while let Some(Reverse((Key(least), i, j))) = heap.pop() {
        let so_far = best.map_or(limit, |b| b.0);
        if least > so_far || so_far <= near && best.is_some() {
            break;
        }
        let (m, n) = (a.solid.nodes[i], b.solid.nodes[j]);
        let (first_m, first_n) = (m.start as usize, n.start as usize);
        if m.count > 0 && n.count > 0 {
            for &s in &a.solid.order[first_m..first_m + m.count as usize] {
                for &t in &b.solid.order[first_n..first_n + n.count as usize] {
                    let found = apart(&a.solid.tris[s as usize], &b.solid.tris[t as usize]);
                    if found.0 <= best.map_or(limit, |b| b.0) {
                        best = Some(found);
                    }
                }
            }
            continue;
        }
        let next = if n.count > 0 || m.count == 0 && m.min.distance(m.max) >= n.min.distance(n.max)
        {
            [(first_m, j), (first_m + 1, j)]
        } else {
            [(i, first_n), (i, first_n + 1)]
        };
        heap.extend(next.map(|(i, j)| Reverse((Key(gap(i, j)), i, j))));
    }
    best
}

/// The box around what two parts share: its corners are corners of one inside the other, or lie
/// where their surfaces pass through each other.
fn shared_box(a: &Shape, b: &Shape, at: DVec3, tolerance: f64) -> [DVec3; 2] {
    let slack = ROUNDING * tolerance;
    let (mut low, mut high) = (at, at);
    close_triangles(a, b, 0.0, |s, t| {
        if let Some(line) = Flat::of(s).and_then(|flat| crossing(s, &flat, t, slack)) {
            (low, high) = line
                .iter()
                .fold((low, high), |(l, h), &p| (l.min(p), h.max(p)));
        }
        true
    });
    for (one, other) in [(a, b), (b, a)] {
        if !other.closed {
            continue;
        }
        let within = other.bounds();
        for &p in &one.corners {
            // Most corners are in the box already, which is quicker to see than whether they are inside.
            let farther = p.cmplt(low).any() || p.cmpgt(high).any();
            if farther
                && box_gap((p, p), within) <= 0.0
                && other.solid.contains(p)
                && !other.solid.is_on_surface(p, slack)
            {
                (low, high) = (low.min(p), high.max(p));
            }
        }
    }
    if (high - low).max_element() <= slack {
        // The same thing twice: its surfaces lie on each other, so nothing passes through.
        let (one, other) = (a.bounds(), b.bounds());
        return [one.0.max(other.0), one.1.min(other.1)];
    }
    [low, high]
}

/// Two flat faces along each other are as near in one place as in another: the points in the middle
/// of where their boxes face each other, if they are among the nearest.
fn middle_of_gap(a: &Shape, b: &Shape, gap: f64) -> Option<[DVec3; 2]> {
    let ((low_a, high_a), (low_b, high_b)) = (a.bounds(), b.bounds());
    let middle = low_a.max(low_b).midpoint(high_a.min(high_b));
    let points = [a, b].map(|s| s.nearest_point(middle));
    (points[0].distance(points[1]) <= gap * (1.0 + 1e-6)).then_some(points)
}

/// Whether `inner` could be inside of `outer`, whose surface is open: it fits in the box around it
/// and has a fair part of its surface around it.
fn could_be_inside(inner: &Shape, outer: &Shape, slack: f64) -> bool {
    let ((low, high), (l, h)) = (inner.bounds(), outer.bounds());
    low.cmpge(l - slack).all()
        && high.cmple(h + slack).all()
        && inner
            .bodies
            .iter()
            .any(|body| outer.wound_around(body.corner).abs() > ENCLOSED)
}

/// `tolerance`: overlaps no deeper than this are touching. `clearance`: the free space to keep.
pub(super) fn check(a: &Shape, b: &Shape, tolerance: f64, clearance: f64) -> Found {
    let limit = tolerance.max(clearance);
    let space = surfaces_apart(a, b, limit, tolerance);
    let meet = space.is_some_and(|(gap, _)| gap <= tolerance);
    let reaches_in = |one: &Shape, other: &Shape| {
        other.closed
            && (meet
                || one
                    .bodies
                    .iter()
                    .any(|body| other.solid.contains(body.corner)))
    };
    // The middle of what they share says more than the deepest point, where it is in both.
    let place = |deepest: DVec3| {
        let shared = shared_box(a, b, deepest, tolerance);
        let middle = shared[0].midpoint(shared[1]);
        let in_both = [a, b].iter().all(|s| s.closed && s.solid.contains(middle));
        (if in_both { middle } else { deepest }, shared)
    };
    let same = |twice: Depth| {
        let (at, shared) = place(twice.at);
        Found::Same {
            depth: twice.depth,
            at,
            shared,
        }
    };
    if meet
        && a.closed
        && b.closed
        && let Some(twice) = twins(a, b, tolerance)
    {
        return same(twice);
    }
    let mut found = Depth::NONE;
    for (one, other) in [(a, b), (b, a)] {
        if reaches_in(one, other) {
            let before = found.depth;
            found = reach_inside(one, other, found, tolerance);
            if found.depth > before.max(tolerance) && !is_sure(other, &found) {
                return Found::Unsettled(NOT_SURE);
            }
        }
    }
    if found.depth > tolerance {
        let (at, shared) = place(found.at);
        return Found::Overlap {
            depth: found.depth,
            at,
            shared,
            at_least: !found.settled,
        };
    }
    let mut through: Option<(f64, DVec3)> = None;
    if meet {
        close_triangles(a, b, 0.0, |s, t| {
            if let Some(by) = passes_through(s, t, ROUNDING * tolerance)
                && through.is_none_or(|most| by.0 > most.0)
            {
                through = Some(by);
            }
            through.is_none_or(|most| most.0 <= tolerance)
        });
    }
    if let Some((_, at)) = through.filter(|t| t.0 > tolerance) {
        return Found::Through {
            at,
            shared: shared_box(a, b, at, tolerance),
        };
    }
    if meet
        && a.closed
        && b.closed
        && let Some(twice) = heart_inside(a, b, tolerance)
    {
        return same(twice);
    }
    if !found.settled {
        return Found::Unsettled(TOO_MUCH_WORK);
    }
    if through.is_some() && !a.closed && !b.closed {
        return Found::Unsettled(TOO_SHALLOW);
    }
    if !a.closed && could_be_inside(b, a, tolerance)
        || !b.closed && could_be_inside(a, b, tolerance)
    {
        return Found::Unsettled(COULD_BE_INSIDE);
    }
    match space {
        Some(_) if meet => Found::Touching,
        Some((gap, between)) => Found::Near {
            gap,
            between: middle_of_gap(a, b, gap).unwrap_or(between),
        },
        None => Found::Clear,
    }
}
