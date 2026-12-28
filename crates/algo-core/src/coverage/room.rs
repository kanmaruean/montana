//! The floor to cover, and the walls nothing passes.

use glam::DVec2;

use super::overlay::{Loop, Overlay, distance, inside, nearest, total};
use crate::curve_offset::{Bands, area, meetings, self_crossing};
use crate::error::{CoreError, Result};
use crate::geometry::Polyline;

fn bad(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

/// An area on one level with what stands in it, seen from above around its own middle. Walls
/// reach from the floor to above every device.
#[derive(Debug, Clone, Default)]
pub struct Room {
    /// The point of the plan that lies at zero here.
    pub(super) middle: DVec2,
    pub(super) level: f64,
    pub(super) size: f64,
    /// Counter-clockwise.
    pub(super) outline: Option<Loop>,
    /// Columns, shafts and the like, counter-clockwise.
    pub(super) solids: Vec<Loop>,
    /// Every side of all of them and of open curves, cut where they cross.
    pub(super) walls: Vec<(DVec2, DVec2)>,
    /// The sides of the open curves among them.
    screens: Vec<(DVec2, DVec2)>,
}

/// Where a device stands that covers nothing there.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Misplaced {
    Outside,
    InSolid,
    OnScreen,
}

impl Room {
    /// `area` is a closed level curve. `obstacles` are seen from above: closed ones are solid,
    /// open ones are screens without thickness.
    pub fn new(area: Option<&Polyline>, obstacles: &[&Polyline]) -> Result<Self> {
        let all: Vec<_> = area.iter().copied().chain(obstacles.iter().copied()).flat_map(|c| c.points()).copied().collect();
        let Some(&first) = all.first() else { return Ok(Self::default()) };
        let (low, high) = all.iter().fold((first, first), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
        let middle = (0.5 * (low + high)).truncate();
        let size = low.truncate().distance(high.truncate());
        if !size.is_finite() || size <= 0.0 {
            return Err(bad("`area` and `obstacles` have no size seen from above"));
        }
        let tol = 1e-9 * size;
        let flat = |c: &Polyline| -> Loop {
            let mut pts: Loop = Vec::with_capacity(c.points().len());
            for p in c.points().iter().map(|p| p.truncate() - middle) {
                if pts.last().is_none_or(|l| l.distance(p) > tol) {
                    pts.push(p);
                }
            }
            while c.is_closed() && pts.len() > 1 && pts[0].distance(pts[pts.len() - 1]) <= tol {
                pts.pop();
            }
            pts
        };
        let closed = |c: &Polyline, name: &str| -> Result<Loop> {
            let mut pts = flat(c);
            if pts.len() < 3 || self::area(&pts).abs() <= tol * size {
                return Err(bad(format!("{name} encloses nothing seen from above")));
            }
            if self_crossing(&pts, tol).is_some() {
                return Err(bad(format!("{name} crosses itself, so it has no clear inside")));
            }
            if self::area(&pts) < 0.0 {
                pts.reverse();
            }
            Ok(pts)
        };
        let mut room = Self { middle, level: 0.0, size, ..Self::default() };
        if let Some(c) = area {
            if !c.is_closed() {
                return Err(bad("`area` is open: close its outline"));
            }
            let level = c.points()[0].z;
            if c.points().iter().any(|p| (p.z - level).abs() > 1e-6 * size) {
                return Err(bad("`area` must be level: all its points at the height of the floor"));
            }
            room.level = level;
            room.outline = Some(closed(c, "`area`")?);
        }
        let mut sides: Vec<(DVec2, DVec2)> = Vec::new();
        for (i, c) in obstacles.iter().enumerate() {
            if c.is_closed() {
                room.solids.push(closed(c, &format!("obstacle {} (counted from 1)", i + 1))?);
            } else {
                room.screens.extend(flat(c).windows(2).map(|w| (w[0], w[1])));
            }
        }
        for l in room.outline.iter().chain(&room.solids) {
            sides.extend((0..l.len()).map(|i| (l[i], l[(i + 1) % l.len()])));
        }
        sides.extend(&room.screens);
        room.walls = parted(&sides, tol * 0.1);
        if room.outline.is_some() && total(&room.floor()?) <= tol * size {
            return Err(bad("`obstacles` fill all of `area`, which leaves no floor to cover"));
        }
        Ok(room)
    }

    /// Height of the floor: that of `area`, or 0.
    pub fn level(&self) -> f64 {
        self.level
    }

    /// The same room turned about its middle.
    pub(super) fn turned(&self, angle: f64) -> Self {
        let by = DVec2::from_angle(angle);
        let turn = |l: &Loop| l.iter().map(|p| by.rotate(*p)).collect();
        let sides = |s: &[(DVec2, DVec2)]| s.iter().map(|(a, b)| (by.rotate(*a), by.rotate(*b))).collect();
        Self {
            outline: self.outline.as_ref().map(turn),
            solids: self.solids.iter().map(turn).collect(),
            walls: sides(&self.walls),
            screens: sides(&self.screens),
            ..*self
        }
    }

    /// The outlines of the floor without what stands on it.
    pub(super) fn floor(&self) -> Result<Vec<Loop>> {
        self.floor_within(None, &[], 0.0)
    }

    /// The part of the floor in `cell` that `covered` leaves.
    pub(super) fn floor_within(&self, cell: Option<&Loop>, covered: &[&[Loop]], thin: f64) -> Result<Vec<Loop>> {
        let mut on = Overlay::default();
        on.add(self.outline.as_slice());
        on.add(cell.map(std::slice::from_ref).unwrap_or_default());
        on.take(&self.solids);
        covered.iter().for_each(|c| on.take(c));
        on.at_least(1 + i32::from(cell.is_some()), thin)
    }

    /// Whether `p` is on the floor, beside every obstacle.
    pub(super) fn holds(&self, p: DVec2) -> bool {
        self.outline.as_ref().is_none_or(|l| inside(l, p)) && !self.solids.iter().any(|l| inside(l, p))
    }

    /// How far `p` is from the nearest wall.
    pub(super) fn clearance(&self, p: DVec2) -> f64 {
        self.walls.iter().map(|w| distance(p, *w)).fold(f64::INFINITY, f64::min)
    }

    /// `p` moved straight away from the nearest wall until it is `gap` from it, if there is room.
    pub(super) fn away(&self, p: DVec2, gap: f64) -> Option<DVec2> {
        let from = self.walls.iter().map(|w| nearest(p, *w)).min_by(|a, b| a.distance(p).total_cmp(&b.distance(p)))?;
        let moved = from + (p - from).try_normalize()? * gap;
        (self.holds(moved) && self.clearance(moved) >= gap * (1.0 - 1e-9)).then_some(moved)
    }

    /// What is wrong with a device at `p`. One on the face of a wall is all right.
    pub(super) fn misplaced(&self, p: DVec2) -> Option<Misplaced> {
        let near = |l: &Loop| (0..l.len()).any(|i| distance(p, (l[i], l[(i + 1) % l.len()])) <= self.reach_of_wall());
        if self.outline.as_ref().is_some_and(|l| !inside(l, p) && !near(l)) {
            return Some(Misplaced::Outside);
        }
        if self.solids.iter().any(|l| inside(l, p) && !near(l)) {
            return Some(Misplaced::InSolid);
        }
        let on = |ends: &(DVec2, DVec2)| distance(p, *ends) <= self.reach_of_wall();
        self.screens.iter().any(on).then_some(Misplaced::OnScreen)
    }

    /// Within this a point counts as on a wall.
    pub(super) fn reach_of_wall(&self) -> f64 {
        1e-7 * self.size
    }
}

/// Sides cut where they meet each other.
fn parted(sides: &[(DVec2, DVec2)], tol: f64) -> Vec<(DVec2, DVec2)> {
    if sides.is_empty() {
        return Vec::new();
    }
    let mut cuts: Vec<Vec<f64>> = vec![vec![0.0, 1.0]; sides.len()];
    Bands::new(sides, tol).pairs(tol, |i, j| {
        for (s, t) in meetings(sides[i], sides[j], tol) {
            cuts[i].push(s);
            cuts[j].push(t);
        }
    });
    let mut out = Vec::with_capacity(sides.len());
    for (&(a, b), cuts) in sides.iter().zip(&mut cuts) {
        let at = |t: f64| if t >= 1.0 { b } else { a + (b - a) * t };
        cuts.sort_by(f64::total_cmp);
        cuts.dedup_by(|s, t| (*s - *t) * a.distance(b) <= tol);
        // A cut a hair before the end is the end.
        if cuts.last().is_some_and(|l| *l < 1.0) {
            *cuts.last_mut().expect("two at least") = 1.0;
        }
        out.extend(cuts.windows(2).map(|w| (at(w[0]), at(w[1]))));
    }
    out
}
