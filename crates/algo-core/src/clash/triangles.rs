//! Triangles and flat pieces of them against each other: where they cross, how far apart they
//! are, and cutting them by planes.

use glam::DVec3;

use super::shape::Triangle;
use crate::lattice::closest_point_on_triangle;

/// An outline that reaches past a plane by no more than this part of its size ends there.
const SAME: f64 = 1e-9;

/// A plane by a point on it and its unit normal.
#[derive(Clone, Copy)]
pub(super) struct Flat {
    pub(super) at: DVec3,
    pub(super) normal: DVec3,
}

impl Flat {
    /// `None` for a triangle without area.
    pub(super) fn of([a, b, c]: &Triangle) -> Option<Self> {
        Some(Self {
            at: *a,
            normal: (*b - *a).cross(*c - *a).try_normalize()?,
        })
    }

    pub(super) fn height(&self, p: DVec3) -> f64 {
        (p - self.at).dot(self.normal)
    }

    /// The parts of a convex flat outline behind and in front of the plane; empty where there
    /// is none. What lies in the plane is behind it.
    pub(super) fn split(&self, outline: &[DVec3]) -> [Vec<DVec3>; 2] {
        let heights: Vec<f64> = outline.iter().map(|&p| self.height(p)).collect();
        let size = outline
            .iter()
            .map(|p| p.distance(outline[0]))
            .fold(0.0, f64::max);
        if heights.iter().all(|h| *h <= SAME * size) {
            return [outline.to_vec(), Vec::new()];
        }
        if heights.iter().all(|h| *h >= -SAME * size) {
            return [Vec::new(), outline.to_vec()];
        }
        let mut out = [
            Vec::with_capacity(outline.len() + 1),
            Vec::with_capacity(outline.len() + 1),
        ];
        for i in 0..outline.len() {
            let j = (i + 1) % outline.len();
            let (p, h, next) = (outline[i], heights[i], heights[j]);
            if h <= 0.0 {
                out[0].push(p);
            }
            if h >= 0.0 {
                out[1].push(p);
            }
            if h * next < 0.0 {
                let q = p.lerp(outline[j], h / (h - next));
                out[0].push(q);
                out[1].push(q);
            }
        }
        out.map(|o| if o.len() < 3 { Vec::new() } else { o })
    }
}

/// The line along which a convex flat outline lying in `flat` and a triangle pass through each
/// other. Both have to reach past the other's plane by more than `slack` on both sides, so
/// touching is not crossing.
pub(super) fn crossing(
    outline: &[DVec3],
    flat: &Flat,
    other: &Triangle,
    slack: f64,
) -> Option<[DVec3; 2]> {
    let other_flat = Flat::of(other)?;
    let through = |points: &[DVec3], plane: &Flat| {
        let (low, high) = points.iter().fold((0.0f64, 0.0f64), |(l, h), &p| {
            let d = plane.height(p);
            (l.min(d), h.max(d))
        });
        low < -slack && high > slack
    };
    if !through(outline, &other_flat) || !through(other, flat) {
        return None;
    }
    let along = flat.normal.cross(other_flat.normal).try_normalize()?;
    // Where the edges of one go through the plane of the other, first and last along the line.
    let span = |points: &[DVec3], plane: &Flat| {
        let mut ends: Option<[(f64, DVec3); 2]> = None;
        for i in 0..points.len() {
            let (p, q) = (points[i], points[(i + 1) % points.len()]);
            let (h, k) = (plane.height(p), plane.height(q));
            if (h > 0.0) == (k > 0.0) {
                continue;
            }
            let x = p.lerp(q, h / (h - k));
            let at = ((x - flat.at).dot(along), x);
            ends = Some(match ends {
                None => [at, at],
                Some([l, r]) => [
                    if at.0 < l.0 { at } else { l },
                    if at.0 > r.0 { at } else { r },
                ],
            });
        }
        ends
    };
    let ([a, b], [c, d]) = (span(outline, &other_flat)?, span(other, flat)?);
    let from = if a.0 > c.0 { a } else { c };
    let to = if b.0 < d.0 { b } else { d };
    (to.0 - from.0 > slack).then_some([from.1, to.1])
}

/// Edges that graze each other at a slant cross along a line many times as long as they are deep:
/// only this part of a line counts.
const GRAZING: f64 = 0.05;

/// How far two triangles pass through each other, at the least of the four sides and of a part of
/// the line along which they do. Things that are pressed together by a hair have large faces that
/// pass through each other, but none by more than that hair.
pub(super) fn passes_through(a: &Triangle, b: &Triangle, slack: f64) -> Option<(f64, DVec3)> {
    let (fa, fb) = (Flat::of(a)?, Flat::of(b)?);
    let [p, q] = crossing(a, &fa, b, slack)?;
    let least = |t: &Triangle, f: &Flat| {
        let (low, high) = t.iter().fold((0.0f64, 0.0f64), |(l, h), &p| {
            (l.min(f.height(p)), h.max(f.height(p)))
        });
        high.min(-low)
    };
    Some((
        least(a, &fb)
            .min(least(b, &fa))
            .min(GRAZING * p.distance(q)),
        p.midpoint(q),
    ))
}

/// Nearest points of two segments (Ericson, Real-Time Collision Detection, 5.1.9).
fn between_segments([p1, q1]: [DVec3; 2], [p2, q2]: [DVec3; 2]) -> [DVec3; 2] {
    let (d1, d2, r) = (q1 - p1, q2 - p2, p1 - p2);
    let (a, e, f) = (d1.length_squared(), d2.length_squared(), d2.dot(r));
    let (c, b) = (d1.dot(r), d1.dot(d2));
    if a <= 0.0 || e <= 0.0 {
        let s = if a > 0.0 {
            (-c / a).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let t = if e > 0.0 {
            (f / e).clamp(0.0, 1.0)
        } else {
            0.0
        };
        return [p1 + d1 * s, p2 + d2 * t];
    }
    let denom = a * e - b * b;
    let s = if denom > 1e-12 * a * e {
        ((b * f - c * e) / denom).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let t = (b * s + f) / e;
    let (s, t) = if t < 0.0 {
        ((-c / a).clamp(0.0, 1.0), 0.0)
    } else if t > 1.0 {
        (((b - c) / a).clamp(0.0, 1.0), 1.0)
    } else {
        (s, t)
    };
    [p1 + d1 * s, p2 + d2 * t]
}

/// How far apart two triangles are, and the points where they are nearest.
pub(super) fn apart(a: &Triangle, b: &Triangle) -> (f64, [DVec3; 2]) {
    if let Some(flat) = Flat::of(a)
        && let Some([p, q]) = crossing(a, &flat, b, 0.0)
    {
        return (0.0, [p.midpoint(q); 2]);
    }
    let mut best = (f64::INFINITY, [a[0], b[0]]);
    let mut take = |[p, q]: [DVec3; 2]| {
        let d = p.distance(q);
        if d < best.0 {
            best = (d, [p, q]);
        }
    };
    for i in 0..3 {
        take([a[i], closest_point_on_triangle(a[i], b[0], b[1], b[2])]);
        take([closest_point_on_triangle(b[i], a[0], a[1], a[2]), b[i]]);
        for j in 0..3 {
            take(between_segments(
                [a[i], a[(i + 1) % 3]],
                [b[j], b[(j + 1) % 3]],
            ));
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::random::Rng;

    #[test]
    fn a_split_outline_keeps_its_area() {
        let square =
            [[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]].map(|[x, y]| DVec3::new(x, y, 1.0));
        let area = |o: &[DVec3]| -> f64 {
            (1..o.len().max(1) - 1)
                .map(|i| 0.5 * (o[i] - o[0]).cross(o[i + 1] - o[0]).length())
                .sum()
        };
        let plane = Flat {
            at: DVec3::new(0.5, 0.0, 0.0),
            normal: DVec3::X,
        };
        let [behind, front] = plane.split(&square);
        assert!((area(&behind) - 1.0).abs() < 1e-12 && (area(&front) - 3.0).abs() < 1e-12);
        let [behind, front] = Flat {
            at: DVec3::ZERO,
            normal: DVec3::X,
        }
        .split(&square);
        assert!(behind.is_empty() && area(&front) == 4.0);
        // In the plane it is on one side, not on both.
        let [behind, front] = Flat {
            at: DVec3::Z,
            normal: DVec3::Z,
        }
        .split(&square);
        assert!(front.is_empty() && area(&behind) == 4.0);
    }

    #[test]
    fn triangles_that_touch_do_not_cross() {
        let floor = [DVec3::ZERO, DVec3::X * 4.0, DVec3::Y * 4.0];
        let flat = Flat::of(&floor).unwrap();
        let post = |low: f64| {
            [
                DVec3::new(1.0, 1.0, low),
                DVec3::new(1.5, 1.0, low),
                DVec3::new(1.0, 1.0, 2.0),
            ]
        };
        assert!(crossing(&floor, &flat, &post(0.0), 1e-9).is_none());
        let [p, q] = crossing(&floor, &flat, &post(-1.0), 1e-9).unwrap();
        assert!(
            p.z.abs() < 1e-12 && q.z.abs() < 1e-12 && (p.distance(q) - 1.0 / 3.0).abs() < 1e-12
        );
        assert_eq!(apart(&floor, &post(-1.0)).0, 0.0);
        assert!((apart(&floor, &post(0.25)).0 - 0.25).abs() < 1e-15);
    }

    /// Against the smallest distance of many points on both.
    #[test]
    fn distances_match_a_search_over_points() {
        let mut rng = Rng::seeded(7, "triangles");
        let mut triangle =
            |at: f64| -> Triangle { std::array::from_fn(|_| rng.in_unit_ball() + DVec3::X * at) };
        for k in 0..60 {
            let (a, b) = (triangle(0.0), triangle(0.05 * k as f64));
            let (d, [p, q]) = apart(&a, &b);
            assert!((p.distance(q) - d).abs() < 1e-12);
            let n = 60;
            let points = |t: &Triangle| -> Vec<DVec3> {
                let (u, v) = (t[1] - t[0], t[2] - t[0]);
                (0..=n)
                    .flat_map(|i| (0..=n - i).map(move |j| (i, j)))
                    .map(|(i, j)| t[0] + u * (i as f64 / n as f64) + v * (j as f64 / n as f64))
                    .collect()
            };
            let searched = points(&a)
                .iter()
                .map(|&p| closest_point_on_triangle(p, b[0], b[1], b[2]).distance(p))
                .fold(f64::INFINITY, f64::min);
            assert!(
                d <= searched + 1e-12 && searched - d < 0.06,
                "{k}: {d} against {searched}"
            );
        }
    }
}
