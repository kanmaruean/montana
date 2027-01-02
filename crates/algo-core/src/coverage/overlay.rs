//! What is left of flat shapes laid over each other, by counting how many lie on each spot.

use std::collections::BTreeSet;

use glam::DVec2;

use crate::curve_offset::{Bands, Nodes, area, chain, cross, drop_loose_ends, meetings, without_flat_cuts};
use crate::error::{CoreError, Result};
use crate::stop;

/// A closed outline, counter-clockwise; a hole in a shape runs clockwise.
pub(crate) type Loop = Vec<DVec2>;

/// Shapes laid over each other. Each spot counts one up for every shape added and one down for
/// every shape taken away.
#[derive(Default)]
pub(crate) struct Overlay {
    edges: Vec<(DVec2, DVec2)>,
}

impl Overlay {
    pub(crate) fn add(&mut self, shape: &[Loop]) {
        for l in shape {
            self.edges.extend((0..l.len()).map(|i| (l[i], l[(i + 1) % l.len()])).filter(|(a, b)| a != b));
        }
    }

    pub(crate) fn take(&mut self, shape: &[Loop]) {
        for l in shape {
            self.edges.extend((0..l.len()).map(|i| (l[(i + 1) % l.len()], l[i])).filter(|(a, b)| a != b));
        }
    }

    /// The outlines of where the count is `level` or more, leaving out what is thinner than
    /// `thin`. Outlines are counter-clockwise, holes in them clockwise.
    ///
    /// Sides that run along each other a hair apart can lose a piece to rounding at one
    /// tolerance, which leaves an outline open; another tolerance closes it.
    pub(crate) fn at_least(&self, level: i32, thin: f64) -> Result<Vec<Loop>> {
        for share in [1e-10, 1e-9, 1e-8, 1e-7, 1e-11, 1e-6] {
            if let Some(found) = self.outlined(level, thin, share) {
                return Ok(found);
            }
        }
        Err(CoreError::InvalidParameter(
            "walls and the edges of what devices cover run so close along each other that the gaps between them can't be told; move a device a little".into(),
        ))
    }

    /// The outlines at one tolerance, a share of the size; None when one of them stays open.
    fn outlined(&self, level: i32, thin: f64, share: f64) -> Option<Vec<Loop>> {
        let Some(first) = self.edges.first() else { return Some(Vec::new()) };
        let (low, high) = self.edges.iter().fold((first.0, first.0), |(lo, hi), (a, b)| (lo.min(*a).min(*b), hi.max(*a).max(*b)));
        let scale = low.distance(high) + low.abs().max(high.abs()).max_element() * 1e-3;
        let tol = share * scale;
        let bands = Bands::new(&self.edges, tol);
        let mut cuts: Vec<Vec<f64>> = vec![vec![0.0, 1.0]; self.edges.len()];
        bands.pairs(tol, |i, j| {
            for (s, t) in meetings(self.edges[i], self.edges[j], tol) {
                cuts[i].push(s);
                cuts[j].push(t);
            }
        });
        let mut nodes = Nodes::within(4.0 * tol);
        let corners: BTreeSet<usize> = self.edges.iter().map(|e| nodes.id(e.0)).collect();
        let mut kept = Vec::new();
        let mut seen = BTreeSet::new();
        for (&(a, b), cuts) in self.edges.iter().zip(&mut cuts) {
            let len = a.distance(b);
            let across = DVec2::new(b.y - a.y, a.x - b.x) / len;
            let at = |t: f64| if t >= 1.0 { b } else { a + (b - a) * t };
            cuts.sort_by(f64::total_cmp);
            for w in cuts.windows(2) {
                stop::check();
                if (w[1] - w[0]) * len <= tol {
                    continue;
                }
                let mid = at(0.5 * (w[0] + w[1]));
                // Nearer than any other side that isn't the same as this one.
                let aside = across * (0.3 * tol);
                // Which way the edge runs doesn't matter: the shape goes on its left.
                let (left, right) = (bands.winding(mid - aside) >= level, bands.winding(mid + aside) >= level);
                if left == right {
                    continue;
                }
                let (p, q) = (nodes.id(at(w[0])), nodes.id(at(w[1])));
                let piece = if left { (p, q) } else { (q, p) };
                if p != q && seen.insert(piece) {
                    kept.push(piece);
                }
            }
        }
        if drop_loose_ends(&mut kept, &nodes.points) > 0.0 {
            return None;
        }
        let found = chain(&kept, &nodes.points)
            .into_iter()
            .map(|(line, _)| without_flat_cuts(&line, true, &nodes.points, &corners, tol))
            .filter(|l| l.len() > 2 && area(l).abs() > 0.5 * thin.max(20.0 * tol) * around(l))
            .collect();
        Some(found)
    }
}

fn around(l: &[DVec2]) -> f64 {
    (0..l.len()).map(|i| l[i].distance(l[(i + 1) % l.len()])).sum()
}

/// Area of outlines less that of the holes in them.
pub(crate) fn total(shape: &[Loop]) -> f64 {
    shape.iter().map(|l| area(l)).sum()
}

/// Whether `p` is inside a closed outline.
pub(crate) fn inside(l: &[DVec2], p: DVec2) -> bool {
    (0..l.len()).fold(false, |odd, i| {
        let (a, b) = (l[i], l[(i + 1) % l.len()]);
        let crosses = (a.y > p.y) != (b.y > p.y) && (cross(b - a, p - a) > 0.0) == (b.y > a.y);
        odd != crosses
    })
}

/// The point nearest to `p` on the line between `a` and `b`.
pub(crate) fn nearest(p: DVec2, (a, b): (DVec2, DVec2)) -> DVec2 {
    let v = b - a;
    if v == DVec2::ZERO { a } else { a + v * ((p - a).dot(v) / v.length_squared()).clamp(0.0, 1.0) }
}

/// Distance from `p` to the line between `a` and `b`.
pub(crate) fn distance(p: DVec2, side: (DVec2, DVec2)) -> f64 {
    p.distance(nearest(p, side))
}
