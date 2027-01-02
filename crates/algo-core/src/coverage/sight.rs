//! What one device reaches on a level plane: every direction on the plan holds one stretch, from
//! where its beam comes down (or its nearest distance) to where it ends, its range ends, or a
//! wall stands. The stretches of neighbouring directions make the outline.
//!
//! Between the directions where something changes (corners of walls, the beam's edge meeting a
//! wall, ...), which are worked out first, the ends of the stretches follow one line or curve,
//! so walls and shadows come out exact and curves have their points on the true curve.

use std::f64::consts::{PI, TAU};

use glam::{DVec2, DVec3};

use super::overlay::{Loop, distance};
use super::room::Room;
use crate::curve_offset::cross;
use crate::stop;

/// Directions are looked at this far apart at least.
const STEP: f64 = PI / 18.0;
/// Curves are drawn with chords that stray less than this share of the farthest reach.
pub(super) const CHORD: f64 = 2.5e-4;

/// What a device reaches: a cone or pyramid from its place, between two distances.
#[derive(Debug, Clone)]
pub(super) struct Beam {
    /// Under (or over) the device on the plan.
    pub foot: DVec2,
    /// Height of the device above the plane.
    drop: f64,
    /// The beam lies on the side each of these points to.
    planes: Vec<DVec3>,
    /// A round or oval beam: its axis, and across it both ways divided by the tangent of half
    /// the angle.
    cone: Option<[DVec3; 3]>,
    /// The nearest and farthest distance, measured on the plane.
    near: f64,
    far: f64,
}

/// How a beam opens.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Opening {
    AllRound,
    /// Full angles across and up, 180 degrees at most.
    Round(f64, f64),
    Rectangular(f64, f64),
}

/// What ends a stretch, near or far.
#[derive(Debug, Clone, Copy, PartialEq)]
enum End {
    Foot,
    Near,
    Far,
    /// A flat side of the beam, by number.
    Side(usize),
    /// A round beam's edge: the first or second solution, with the sign that tells them apart.
    Rim(bool, f64),
    Wall(usize),
}

type Stretch = (End, End);

/// The directions from one to another over which stretches begin and end the same way.
struct Strip {
    from: f64,
    to: f64,
    ends: Stretch,
}

/// The beam goes on without end.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Endless;

impl Beam {
    /// Everything within `radius` on the plane.
    pub(super) fn spot(foot: DVec2, radius: f64) -> Self {
        Self { foot, drop: 0.0, planes: Vec::new(), cone: None, near: 0.0, far: radius }
    }

    /// From `drop` above the plane along `aim`, turned about it by `roll`. Distances are those
    /// from the device itself. None when the plane is out of its range.
    pub(super) fn new(foot: DVec2, drop: f64, aim: DVec3, roll: f64, opening: Opening, distances: (f64, f64)) -> Option<Self> {
        let on_plane = |d: f64| if d.is_finite() { (d * d - drop * drop).max(0.0).sqrt() } else { d };
        if distances.1 <= drop.abs() {
            return None;
        }
        let aim = aim.normalize();
        // Across is level; a beam straight down or up has it along x.
        let level = aim.cross(DVec3::Z);
        let (across, up) = if level.length() < 1e-9 { (DVec3::X, aim.cross(DVec3::X)) } else { (level.normalize(), level.normalize().cross(aim)) };
        let (sin, cos) = roll.sin_cos();
        let (across, up) = (across * cos + up * sin, up * cos - across * sin);
        // The cotangent of half the full angle, exactly 0 at 180 degrees.
        let cot = |deg: f64| if deg >= 180.0 { 0.0 } else { 1.0 / (0.5 * deg).to_radians().tan() };
        let (mut planes, mut cone) = (Vec::new(), None);
        match opening {
            Opening::AllRound => {}
            Opening::Round(a, b) if a < 180.0 && b < 180.0 => cone = Some([aim, across * cot(a), up * cot(b)]),
            // An oval as wide as half a turn is a wedge.
            Opening::Round(a, b) | Opening::Rectangular(a, b) => {
                let sides = [aim + across * cot(a), aim - across * cot(a), aim + up * cot(b), aim - up * cot(b)];
                sides.into_iter().for_each(|s| if !planes.contains(&s) { planes.push(s) });
            }
        }
        Some(Self { foot, drop, planes, cone, near: on_plane(distances.0), far: on_plane(distances.1) })
    }

    /// From the device to the point of the plane at `p`.
    fn to(&self, p: DVec2) -> DVec3 {
        p.extend(-self.drop)
    }

    /// `a r² + 2 h r + c`, which is 0 on the edge of a round beam, along the direction `e`.
    fn rim(&self, [n, u, v]: [DVec3; 3], e: DVec2) -> (f64, f64, f64) {
        let (e, o) = (e.extend(0.0), DVec3::new(0.0, 0.0, -self.drop));
        let of = |p: DVec3, q: DVec3| p.dot(u) * q.dot(u) + p.dot(v) * q.dot(v) - p.dot(n) * q.dot(n);
        (of(e, e), of(e, o), of(o, o))
    }

    fn at(&self, end: End, walls: &[(DVec2, DVec2)], angle: f64) -> f64 {
        let e = DVec2::from_angle(angle);
        match end {
            End::Foot => 0.0,
            End::Near => self.near,
            End::Far => self.far,
            End::Side(k) => self.planes[k].z * self.drop / self.planes[k].truncate().dot(e),
            End::Rim(first, sign) => {
                let (a, h, c) = self.rim(self.cone.expect("only cones have a rim"), e);
                let root = h * h - a * c;
                if root < 0.0 {
                    // The beam's edge is only touched, at the middle of both solutions, which are
                    // nothing but rounding when it comes straight down under the device.
                    return -h / a;
                }
                let q = -(h + sign * root.sqrt());
                if first { q / a } else { c / q }
            }
            End::Wall(i) => {
                let (a, b) = walls[i];
                cross(a, b - a) / cross(e, b - a)
            }
        }
    }

    /// The stretch along one direction, if there is any. `seen` tells whether what lies that way
    /// is in front of the wall the device is on, given how far no other wall stands.
    fn stretch(&self, walls: &[(DVec2, DVec2)], seen: &impl Fn(DVec2, f64) -> bool, angle: f64) -> Option<Stretch> {
        let e = DVec2::from_angle(angle);
        let mut lo = (0.0, End::Foot);
        let mut hi = (self.far, End::Far);
        let from = |lo: &mut (f64, End), r: f64, end: End| if r > lo.0 { *lo = (r, end) };
        let until = |hi: &mut (f64, End), r: f64, end: End| if r < hi.0 { *hi = (r, end) };
        from(&mut lo, self.near, End::Near);
        for (k, g) in self.planes.iter().enumerate() {
            let (rate, start) = (g.truncate().dot(e), -g.z * self.drop);
            if rate == 0.0 {
                if start < 0.0 {
                    return None;
                }
            } else if rate > 0.0 {
                from(&mut lo, -start / rate, End::Side(k));
            } else {
                until(&mut hi, -start / rate, End::Side(k));
            }
        }
        if let Some(cone) = self.cone {
            let (a, h, c) = self.rim(cone, e);
            let sign = if h < 0.0 { -1.0 } else { 1.0 };
            let within = |r: f64| {
                let ahead = self.to(e * r).dot(cone[0]);
                ahead >= 0.0 && (a * r + 2.0 * h) * r + c <= 0.0
            };
            let mut ends = vec![(0.0, End::Foot)];
            if h * h >= a * c {
                ends.extend([true, false].map(|first| (self.at(End::Rim(first, sign), walls, angle), End::Rim(first, sign))));
                ends.retain(|p| p.0.is_finite() && p.0 >= 0.0);
                ends.sort_by(|p, q| p.0.total_cmp(&q.0));
            }
            let past = |i: usize| ends.get(i + 1).map_or(2.0 * ends[i].0 + self.drop.abs() + 1.0, |n| 0.5 * (ends[i].0 + n.0));
            let i = (0..ends.len()).find(|&i| ends.get(i + 1).is_none_or(|n| n.0 > ends[i].0) && within(past(i)))?;
            from(&mut lo, ends[i].0, ends[i].1);
            if let Some(&(r, end)) = ends.get(i + 1) {
                until(&mut hi, r, end);
            }
        }
        let mut first = f64::INFINITY;
        for (i, &(a, b)) in walls.iter().enumerate() {
            // The wall goes from one side of the line of sight to the other, ahead.
            let (p, q) = (cross(e, a), cross(e, b));
            if (p > 0.0) == (q > 0.0) {
                continue;
            }
            let r = cross(a, b - a) / cross(e, b - a);
            if r > 0.0 {
                first = first.min(r);
                until(&mut hi, r, End::Wall(i));
            }
        }
        (hi.0 > lo.0 && seen(e, first.min(self.far))).then_some((lo.1, hi.1))
    }

    /// The directions in which something can change, in order through one turn. The walls the
    /// device is `mounted` on hide everything from their own direction on.
    fn turns(&self, walls: &[(DVec2, DVec2)], mounted: &[(DVec2, DVec2)]) -> Vec<f64> {
        let mut out: Vec<f64> = (0..(TAU / STEP).round() as usize).map(|i| i as f64 * STEP).collect();
        let mut add = |p: DVec2| {
            if p.is_finite() && p != DVec2::ZERO {
                out.push(p.to_angle().rem_euclid(TAU));
            }
        };
        for &(a, b) in mounted {
            add(b - a);
            add(a - b);
        }
        let sides: Vec<(DVec2, f64)> = self.planes.iter().map(|g| (g.truncate(), g.z * self.drop)).collect();
        let circles = [self.near, self.far].into_iter().filter(|r| *r > 0.0 && r.is_finite());
        for (i, &(g, k)) in sides.iter().enumerate() {
            add(g.perp());
            add(-g.perp());
            for &(o, m) in &sides[i + 1..] {
                let den = cross(g, o);
                add(DVec2::new(k * o.y - m * g.y, m * g.x - k * o.x) / den);
            }
            let foot = g * (k / g.length_squared());
            for r in circles.clone() {
                let along = g.perp().normalize_or_zero() * (r * r - foot.length_squared()).sqrt();
                add(foot + along);
                add(foot - along);
            }
        }
        if let Some(cone) = self.cone {
            let [n, u, v] = cone;
            // Forms in the direction e = (cos, sin): where the beam's edge is only touched, and
            // where it runs off without end.
            let part = |w: DVec3, s: f64| {
                let p = w.truncate();
                [s * p.x * p.x, s * p.x * p.y, s * p.y * p.y]
            };
            let sum = |a: [f64; 3], b: [f64; 3]| [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
            let square = sum(sum(part(u, 1.0), part(v, 1.0)), part(n, -1.0));
            let c = self.rim(cone, DVec2::X).2;
            let middle = (u.truncate() * u.z + v.truncate() * v.z - n.truncate() * n.z) * -self.drop;
            let touch = sum(part(middle.extend(0.0), 1.0), square.map(|x| -c * x));
            for m in [square, touch] {
                for angle in zeros(m) {
                    add(DVec2::from_angle(angle));
                }
            }
            add(middle.perp());
            add(-middle.perp());
            // Where the beam's edge meets the nearest and the farthest distance.
            for r in circles.clone() {
                for e in on_circle(square.map(|x| x * r * r), middle * r, c) {
                    add(e);
                }
            }
        }
        for &(a, b) in walls {
            add(a);
            add(b);
            let d = b - a;
            let mut meets = |x: f64, y: f64, z: f64| {
                for t in roots(x, y, z).into_iter().filter(|t| (0.0..=1.0).contains(t)) {
                    add(a + d * t);
                }
            };
            for &(g, k) in &sides {
                meets(0.0, 0.5 * g.dot(d), g.dot(a) - k);
            }
            for r in circles.clone() {
                meets(d.length_squared(), a.dot(d), a.length_squared() - r * r);
            }
            if let Some([n, u, v]) = self.cone {
                let of = |p: DVec3, q: DVec3| p.dot(u) * q.dot(u) + p.dot(v) * q.dot(v) - p.dot(n) * q.dot(n);
                let (s, d) = (self.to(a), d.extend(0.0));
                meets(of(d, d), of(s, d), of(s, s));
            }
        }
        out.sort_by(f64::total_cmp);
        out.dedup_by(|b, a| *b - *a < 1e-12);
        out.push(TAU);
        out
    }

    /// What the device covers of the plane, seen in `room` around its middle: outlines
    /// counter-clockwise, holes clockwise.
    pub(super) fn region(&self, room: &Room) -> Result<Vec<Loop>, Endless> {
        let walls: Vec<(DVec2, DVec2)> = room
            .walls
            .iter()
            .map(|&(a, b)| (a - self.foot, b - self.foot))
            .filter(|w| distance(DVec2::ZERO, *w) <= self.far)
            .collect();
        // Walls the device is mounted on hide what is behind them, however near the first hit.
        let touch = room.reach_of_wall();
        let (mounted, walls): (Vec<_>, Vec<_>) = walls.into_iter().partition(|w| on_foot(*w, touch));
        let seen = |e: DVec2, clear: f64| {
            mounted.is_empty() || room.holds(self.foot + e * (0.5 * clear.min(room.size)))
        };
        let mut strips: Vec<Strip> = Vec::new();
        for w in self.turns(&walls, &mounted).windows(2) {
            stop::check();
            self.strips(&walls, &seen, (w[0], w[1]), 0, &mut strips);
        }
        let bound = |s: &Strip| [s.from, s.to].map(|a| [s.ends.0, s.ends.1].map(|e| self.bounded(e, &walls, a, s)));
        if strips.iter().any(|s| matches!(s.ends.1, End::Far) && !self.far.is_finite()) {
            return Err(Endless);
        }
        let reach = strips.iter().flat_map(bound).map(|b| b[1]).fold(0.0, f64::max);
        if strips.is_empty() || !reach.is_finite() || reach <= 0.0 {
            return if reach.is_finite() { Ok(Vec::new()) } else { Err(Endless) };
        }
        // A beam whose edge runs level only just goes on for ever.
        if !self.far.is_finite() && reach > 1e6 * room.size.max(self.drop.abs()) {
            return Err(Endless);
        }
        let (tol, tiny) = (CHORD * reach, 1e-10 * reach);
        // Runs of strips that go on into each other.
        let joined = |a: &Strip, b: &Strip| {
            let gap = (b.from - a.to).rem_euclid(TAU);
            let (p, q) = (bound(a)[1], bound(b)[0]);
            gap.min(TAU - gap) < 1e-11 && p[0].max(q[0]) < p[1].min(q[1]) + tiny && p[1].min(q[1]) > tiny
        };
        let n = strips.len();
        let start = (0..n).find(|&i| !joined(&strips[(i + n - 1) % n], &strips[i]));
        strips.rotate_left(start.unwrap_or(0));
        let mut out = Vec::new();
        let mut from = 0;
        for i in 0..n {
            if i + 1 < n && joined(&strips[i], &strips[i + 1]) {
                continue;
            }
            let run = &strips[from..=i];
            from = i + 1;
            let line = |of: fn(&Strip) -> End| -> Loop {
                run.iter().flat_map(|s| self.line(of(s), &walls, s, tol)).map(|p| p + self.foot).collect()
            };
            let (mut outer, mut inner) = (line(|s| s.ends.1), line(|s| s.ends.0));
            inner.reverse();
            if start.is_some() {
                outer.extend(inner);
                out.push(outer);
            } else {
                out.push(outer);
                if run.iter().any(|s| s.ends.0 != End::Foot) {
                    out.push(inner);
                }
            }
        }
        Ok(out.into_iter().map(|l| tidy(l, tiny)).filter(|l| l.len() > 2).collect())
    }

    /// Cuts a range of directions until stretches begin and end the same way all over each part.
    fn strips(
        &self,
        walls: &[(DVec2, DVec2)],
        seen: &impl Fn(DVec2, f64) -> bool,
        (from, to): (f64, f64),
        depth: usize,
        out: &mut Vec<Strip>,
    ) {
        let at = |t: f64| self.stretch(walls, seen, from + (to - from) * t);
        let looks = [0.04, 0.5, 0.96];
        let found = looks.map(at);
        if to - from < 1e-11 || depth > 12 || (found[0] == found[1] && found[1] == found[2]) {
            if let Some(ends) = found[1] {
                out.push(Strip { from, to, ends });
            }
            return;
        }
        let i = usize::from(found[0] == found[1]);
        let (mut a, mut b) = (looks[i], looks[i + 1]);
        for _ in 0..50 {
            let mid = 0.5 * (a + b);
            if at(mid) == found[i] { a = mid } else { b = mid }
        }
        let cut = from + (to - from) * 0.5 * (a + b);
        self.strips(walls, seen, (from, cut), depth + 1, out);
        self.strips(walls, seen, (cut, to), depth + 1, out);
    }

    /// Where a stretch of `strip` ends in the direction `angle`, also right at the strip's sides.
    fn bounded(&self, end: End, walls: &[(DVec2, DVec2)], angle: f64, strip: &Strip) -> f64 {
        let r = self.at(end, walls, angle);
        let middle = 0.5 * (strip.from + strip.to);
        let r = if r.is_finite() && r >= 0.0 { r } else { self.at(end, walls, angle + (middle - angle) * 1e-9).max(0.0) };
        // A line that nearly runs along the strip's side can meet it anywhere.
        r.clamp(self.near, self.far)
    }

    /// The line on which the stretches of `strip` begin or end.
    fn line(&self, end: End, walls: &[(DVec2, DVec2)], strip: &Strip, tol: f64) -> Loop {
        let (a, b) = (strip.from, strip.to);
        let point = |t: f64| {
            // A round beam's edge turns back at the side of its shape: more points near the sides.
            let t = if matches!(end, End::Rim(..)) { 0.5 - 0.5 * (PI * t).cos() } else { t };
            let angle = a + (b - a) * t;
            let p = DVec2::from_angle(angle) * self.bounded(end, walls, angle, strip);
            // The very corner of a wall rather than one worked out.
            match end {
                End::Wall(i) => [walls[i].0, walls[i].1].into_iter().find(|c| c.distance(p) < 1e-3 * tol).unwrap_or(p),
                _ => p,
            }
        };
        let mut out = vec![point(0.0)];
        if matches!(end, End::Near | End::Far | End::Rim(..)) {
            halve(&point, (0.0, out[0]), (1.0, point(1.0)), tol, 0, &mut out);
        }
        out.push(point(1.0));
        out
    }
}

/// Puts the points between two points of a curve that keep its chords within `tol`.
fn halve(point: &impl Fn(f64) -> DVec2, (s, p): (f64, DVec2), (t, q): (f64, DVec2), tol: f64, depth: usize, out: &mut Loop) {
    let m = 0.5 * (s + t);
    let mid = point(m);
    if depth > 12 || (depth > 0 && distance(mid, (p, q)) <= tol) {
        return;
    }
    halve(point, (s, p), (m, mid), tol, depth + 1, out);
    out.push(mid);
    halve(point, (m, mid), (t, q), tol, depth + 1, out);
}

fn on_foot(wall: (DVec2, DVec2), touch: f64) -> bool {
    distance(DVec2::ZERO, wall) <= touch
}

/// An outline without points twice and points on straight sides.
fn tidy(l: Loop, tiny: f64) -> Loop {
    let mut out: Loop = Vec::with_capacity(l.len());
    for p in l {
        while out.len() > 1 && straight(out[out.len() - 2], out[out.len() - 1], p, tiny) {
            out.pop();
        }
        if out.last().is_none_or(|q| q.distance(p) > tiny) {
            out.push(p);
        }
    }
    while out.len() > 2 && (out[0].distance(out[out.len() - 1]) <= tiny || straight(out[out.len() - 2], out[out.len() - 1], out[0], tiny)) {
        out.pop();
    }
    while out.len() > 2 && straight(out[out.len() - 1], out[0], out[1], tiny) {
        out.remove(0);
    }
    out
}

/// Whether `p` lies on the way from `a` to `b`.
fn straight(a: DVec2, p: DVec2, b: DVec2, tiny: f64) -> bool {
    distance(p, (a, b)) <= tiny
}

/// Angles at which `m0 cos² + 2 m1 cos sin + m2 sin²` is 0.
fn zeros([m0, m1, m2]: [f64; 3]) -> Vec<f64> {
    let (mean, half) = (0.5 * (m0 + m2), 0.5 * (m0 - m2));
    let size = half.hypot(m1);
    if size == 0.0 || mean.abs() > size {
        return Vec::new();
    }
    let (middle, off) = (m1.atan2(half), (-mean / size).acos());
    [middle + off, middle - off].iter().flat_map(|a| [0.5 * a, 0.5 * a + PI]).collect()
}

/// Directions `e = (x, y)` in which `m0 x² + 2 m1 x y + m2 y² + 2 b·e + c` changes sign: four at most.
fn on_circle([m0, m1, m2]: [f64; 3], b: DVec2, c: f64) -> Vec<DVec2> {
    let mut out = Vec::new();
    // Half a turn each: s (1 - t², 2 t) / (1 + t²) for t from -1 to 1 makes it a polynomial.
    for s in [1.0, -1.0] {
        let (x, y) = (2.0 * s * b.x, 4.0 * s * b.y);
        let p = [m0 + c + x, 4.0 * m1 + y, 2.0 * (2.0 * m2 - m0 + c), y - 4.0 * m1, m0 + c - x];
        out.extend(sign_changes(&p).into_iter().map(|t| DVec2::new(1.0 - t * t, 2.0 * t) * s));
    }
    out
}

/// Where the polynomial with these coefficients, lowest first, changes sign between -1 and 1:
/// once at most between two places where its slope does.
fn sign_changes(p: &[f64]) -> Vec<f64> {
    if p.len() < 2 {
        return Vec::new();
    }
    let slope: Vec<f64> = p.iter().enumerate().skip(1).map(|(i, k)| i as f64 * k).collect();
    let above = |t: f64| p.iter().rev().fold(0.0, |sum, k| sum * t + k) > 0.0;
    let mut stops = vec![-1.0];
    stops.extend(sign_changes(&slope));
    stops.push(1.0);
    let crossed = stops.windows(2).filter(|w| above(w[0]) != above(w[1]));
    crossed
        .map(|w| {
            let (mut a, mut b) = (w[0], w[1]);
            for _ in 0..60 {
                let mid = 0.5 * (a + b);
                if above(mid) == above(w[0]) { a = mid } else { b = mid }
            }
            0.5 * (a + b)
        })
        .collect()
}

/// Solutions of `a t² + 2 h t + c = 0`.
fn roots(a: f64, h: f64, c: f64) -> Vec<f64> {
    let disc = h * h - a * c;
    if disc < 0.0 {
        return Vec::new();
    }
    let q = -(h + if h < 0.0 { -disc.sqrt() } else { disc.sqrt() });
    [q / a, c / q].into_iter().filter(|t| t.is_finite()).collect()
}
