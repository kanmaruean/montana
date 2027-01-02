//! Where walls meet: each end is led to the middle of the wall it stops at or makes a corner with, so
//! that `building_walls` cuts both to each other as drawn.

use std::f64::consts::TAU;

use glam::DVec2;

use super::runs::Hole;
use super::strips::Frame;

/// Walls that meet at less than about 10 degrees run alongside each other.
const MIN_SIN: f64 = 0.17;

/// The middle of a wall. Places on it are lengths `s` from its start.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Axis {
    Line {
        start: DVec2,
        along: DVec2,
    },
    /// Counterclockwise, from the angle `from`.
    Arc {
        center: DVec2,
        radius: f64,
        from: f64,
    },
}

impl Axis {
    pub fn at(&self, s: f64) -> DVec2 {
        match *self {
            Self::Line { start, along } => start + along * s,
            Self::Arc {
                center,
                radius,
                from,
            } => center + DVec2::from_angle(from + s / radius) * radius,
        }
    }

    /// The direction it runs in at `s`.
    pub fn along(&self, s: f64) -> DVec2 {
        match *self {
            Self::Line { along, .. } => along,
            Self::Arc { radius, from, .. } => DVec2::from_angle(from + s / radius).perp(),
        }
    }

    /// Where a point is: along it, and to its left.
    pub fn place(&self, p: DVec2) -> DVec2 {
        match *self {
            Self::Line { start, along } => {
                DVec2::new((p - start).dot(along), along.perp_dot(p - start))
            }
            Self::Arc {
                center,
                radius,
                from,
            } => {
                let d = p - center;
                let turned = (d.to_angle() - from).rem_euclid(TAU);
                // Before the start rather than a whole turn after it.
                let turned = if turned > 1.75 * std::f64::consts::PI {
                    turned - TAU
                } else {
                    turned
                };
                DVec2::new(turned * radius, radius - d.length())
            }
        }
    }

    pub fn is_round(&self) -> bool {
        matches!(self, Self::Arc { .. })
    }

    /// Places along the axis over `s`, with round walls cut into chords within 5 mm of the arc.
    pub fn places(&self, s: [f64; 2]) -> Vec<f64> {
        const MAX_CHORDS: usize = 2048;
        match *self {
            Self::Line { .. } => s.to_vec(),
            Self::Arc { radius, .. } => {
                let length = (s[1] - s[0]).max(0.0);
                let step = 4.0 * (2.5 / radius).min(0.25).sqrt().asin() * radius;
                let n = if step > 0.0 && length.is_finite() {
                    (length / step).ceil().clamp(1.0, MAX_CHORDS as f64) as usize
                } else {
                    1
                };
                (0..=n)
                    .map(|i| s[0] + length * i as f64 / n as f64)
                    .collect()
            }
        }
    }

    /// Where two cross, as places on both.
    fn meets(&self, other: &Self) -> Vec<(f64, f64)> {
        match (*self, *other) {
            (Self::Line { start: p, along: d }, Self::Line { start: q, along: e }) => {
                let across = d.perp_dot(e);
                if across.abs() < MIN_SIN {
                    return Vec::new();
                }
                vec![((q - p).perp_dot(e) / across, (q - p).perp_dot(d) / across)]
            }
            (Self::Line { start, along }, Self::Arc { center, radius, .. }) => {
                let (foot, off) = ((center - start).dot(along), along.perp_dot(center - start));
                let half = radius * radius - off * off;
                if half <= 0.0 {
                    return Vec::new();
                }
                [-half.sqrt(), half.sqrt()]
                    .map(|h| (foot + h, other.place(self.at(foot + h)).x))
                    .to_vec()
            }
            (Self::Arc { .. }, Self::Line { .. }) => {
                other.meets(self).into_iter().map(|(a, b)| (b, a)).collect()
            }
            _ => Vec::new(),
        }
    }
}

/// A wall on its way to the result.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Wall {
    /// The run it comes from.
    pub run: usize,
    /// Which piece of it, when a crossing wall parts it.
    pub part: usize,
    pub axis: Axis,
    pub thickness: f64,
    /// Where it starts and ends.
    pub s: [f64; 2],
    /// How far its faces are drawn at both ends, the further of the two.
    pub drawn: [f64; 2],
    pub holes: Vec<Hole>,
}

impl Wall {
    pub fn length(&self) -> f64 {
        self.s[1] - self.s[0]
    }

    pub fn middle(&self) -> DVec2 {
        self.axis.at(0.5 * (self.s[0] + self.s[1]))
    }

    /// Where `p` lies along and across this wall, wrapping round arcs wider than 315 degrees.
    pub fn place(&self, p: DVec2) -> DVec2 {
        let mut q = self.axis.place(p);
        if let Axis::Arc { radius, .. } = self.axis
            && q.x < self.s[0]
            && q.x + TAU * radius <= self.s[1] + 1e-6
        {
            q.x += TAU * radius;
        }
        q
    }

    fn sign(end: usize) -> f64 {
        if end == 1 { 1.0 } else { -1.0 }
    }
}

/// How an end of a wall lies to another wall.
#[derive(Debug, Clone, Copy)]
pub(super) struct Meeting {
    /// The other wall, and the places where their middles cross, on this one and on it.
    pub other: usize,
    pub s: f64,
    pub on_other: f64,
    /// From the end to the other wall's near face; below zero when it reaches into it.
    pub gap: f64,
    /// The end of the other wall that has to come to the same place, when it stops short of it.
    pub corner: Option<usize>,
}

/// The walls an end comes to within `reach`, the nearest first.
pub(super) fn meetings(walls: &[Wall], i: usize, end: usize, tol: f64, reach: f64) -> Vec<Meeting> {
    let (w, sign) = (&walls[i], Wall::sign(end));
    let near = tol.max(5.0) + tol;
    let mut out = Vec::new();
    for (j, o) in walls.iter().enumerate() {
        if j == i || w.run == o.run {
            continue;
        }
        for (s, mut on_other) in w.axis.meets(&o.axis) {
            if let Axis::Arc { radius, .. } = o.axis
                && on_other < o.s[0]
                && on_other + TAU * radius <= o.s[1] + 1e-6
            {
                on_other += TAU * radius;
            }
            let (d, e) = (w.axis.along(s), o.axis.along(on_other));
            let (sin, cos) = (d.perp_dot(e).abs(), d.dot(e).abs());
            if sin < MIN_SIN {
                continue;
            }
            // Half of the other's thickness, seen along this wall, for both of its faces.
            let half = |own: f64, other: f64| 0.5 * other / sin + 0.5 * own * cos / sin;
            let (to, body) = (sign * (s - w.s[end]), half(w.thickness, o.thickness));
            if to < -body - near || to - body > reach {
                continue;
            }
            let drawn = sign * (s - w.drawn[end]) - body;
            let gap = if drawn <= near && to - body <= 1.5 * w.thickness.max(o.thickness) {
                (to - body).min(0.0)
            } else {
                to - body
            };
            let corner = if on_other >= o.s[0] - 1e-6 && on_other <= o.s[1] + 1e-6 {
                None
            } else {
                let k = usize::from(on_other > o.s[1]);
                let short = (on_other - o.s[k]).abs() - half(o.thickness, w.thickness);
                let drawn =
                    Wall::sign(k) * (on_other - o.drawn[k]) - half(o.thickness, w.thickness);
                if short > near && (drawn > near || short > 1.5 * w.thickness.max(o.thickness)) {
                    continue;
                }
                Some(k)
            };
            out.push(Meeting {
                other: j,
                s,
                on_other,
                gap,
                corner,
            });
        }
    }
    out.sort_by(|a, b| {
        a.gap
            .max(0.0)
            .total_cmp(&b.gap.max(0.0))
            .then(a.corner.is_some().cmp(&b.corner.is_some()))
            .then(a.other.cmp(&b.other))
    });
    out
}

/// Lead the ends of all walls to the walls they meet. Gives back which walls touch.
pub(super) fn join(walls: &mut [Wall], tol: f64) -> Vec<[usize; 2]> {
    let near = tol.max(5.0) + tol;
    let mut wanted: Vec<[Option<f64>; 2]> = vec![[None; 2]; walls.len()];
    let mut links = Vec::new();
    // The further out of what an end is wanted at, so that nothing falls short.
    let ask = |wanted: &mut Vec<[Option<f64>; 2]>, i: usize, end: usize, s: f64| {
        let w = &mut wanted[i][end];
        *w = Some(match *w {
            Some(old) if (old - s) * Wall::sign(end) > 0.0 => old,
            _ => s,
        });
    };
    for i in 0..walls.len() {
        for end in 0..2 {
            let Some(m) = meetings(walls, i, end, tol, near)
                .into_iter()
                .find(|m| m.gap <= near)
            else {
                continue;
            };
            ask(&mut wanted, i, end, m.s);
            links.push([i, m.other]);
            if let Some(k) = m.corner {
                ask(&mut wanted, m.other, k, m.on_other);
            }
        }
    }
    for (w, wanted) in walls.iter_mut().zip(wanted) {
        let ends = [0, 1].map(|e| wanted[e].unwrap_or(w.s[e]));
        if ends[1] - ends[0] > 1.0 {
            w.s = ends;
        }
    }
    // Walls that go on in one line with another thickness.
    for i in 0..walls.len() {
        for j in 0..walls.len() {
            if i != j && follows(&walls[i], &walls[j], near) {
                links.push([i, j]);
            }
        }
    }
    links
}

/// Whether `b` begins or ends where `a` ends, side by side with it.
fn follows(a: &Wall, b: &Wall, near: f64) -> bool {
    let (Axis::Line { along, .. }, Axis::Line { along: other, .. }) = (a.axis, b.axis) else {
        return false;
    };
    if along.perp_dot(other).abs() > 0.05 {
        return false;
    }
    let end = a.axis.at(a.s[1]);
    b.s.iter().any(|&s| {
        let d = b.axis.at(s) - end;
        d.dot(along).abs() <= near && along.perp_dot(d).abs() < 0.5 * (a.thickness + b.thickness)
    })
}

/// Part walls that run right through each other: the thinner of the two, or the shorter, becomes two
/// that stop at the other.
pub(super) fn part_crossings(walls: &mut Vec<Wall>) {
    let mut i = 0;
    while i < walls.len() {
        let mut j = 0;
        while j < walls.len() {
            if i != j && !walls[i].axis.is_round() && !walls[j].axis.is_round() {
                let (w, o) = (&walls[i], &walls[j]);
                let through = |w: &Wall, s: f64, other: f64| {
                    let margin = (0.6 * other).max(1.1);
                    s > w.s[0] + margin && s < w.s[1] - margin
                };
                let crossing = w
                    .axis
                    .meets(&o.axis)
                    .into_iter()
                    .find(|&(s, t)| through(w, s, o.thickness) && through(o, t, w.thickness));
                if let Some((s, _)) = crossing {
                    let first = (w.thickness, w.length()) < (o.thickness, o.length())
                        || (w.thickness, w.length()) == (o.thickness, o.length()) && i < j;
                    if first {
                        let mut rest = w.clone();
                        rest.s[0] = s;
                        rest.part += 1;
                        rest.holes.retain(|h| 0.5 * (h.u[0] + h.u[1]) > s);
                        let w = &mut walls[i];
                        w.s[1] = s;
                        w.holes.retain(|h| 0.5 * (h.u[0] + h.u[1]) <= s);
                        for later in walls
                            .iter_mut()
                            .filter(|x| x.run == rest.run && x.part >= rest.part)
                        {
                            later.part += 1;
                        }
                        walls.push(rest);
                        continue;
                    }
                }
            }
            j += 1;
        }
        i += 1;
    }
}

/// The frame a wall's holes were found in, for looking at the drawing around it.
pub(super) fn frame_of(axis: &Axis) -> Option<(Frame, DVec2)> {
    match *axis {
        Axis::Line { start, along } => {
            let frame = Frame::Straight(along);
            Some((frame, frame.place(start)))
        }
        Axis::Arc { .. } => None,
    }
}
