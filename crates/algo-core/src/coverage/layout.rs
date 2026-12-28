//! Where to put devices that look straight down, so that their round spots cover a floor.

use glam::DVec2;

use super::overlay::{Loop, Overlay, inside, total};
use super::room::Room;
use super::sight::Beam;
use crate::curve_offset::cross;
use crate::error::{CoreError, Result};

/// The most devices a layout may take: more are a mistake in the units.
const MOST: f64 = 10_000.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pattern {
    /// Rows and columns in line.
    Square,
    /// Every other row shifted by half a step.
    Staggered,
}

/// How far apart neighbours stand.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Overlap {
    /// The spots of neighbours touch, which leaves gaps between them.
    Touching,
    /// As far apart as leaves no gap.
    NoGaps,
    /// The spot of each reaches the middle of the next.
    ToCenter,
    /// This far apart at most, along rows and between them.
    Spacing(f64),
}

/// Places in a room.
#[derive(Debug, Clone, PartialEq)]
pub struct Layout {
    /// Row by row from the top of the plan, each from left to right.
    pub points: Vec<DVec2>,
    /// Steps along a row and from row to row.
    pub steps: (f64, f64),
    /// Which way the rows run, in radians from x.
    pub angle: f64,
    /// Devices put off the grid, where walls cut it.
    pub moved: usize,
    /// Places the layout should cover and doesn't.
    pub left: usize,
    /// Places left open because they are as small as was asked for.
    pub ignored: usize,
}

/// The grid over the box around a room.
struct Grid {
    pattern: Pattern,
    /// Along and across the rows.
    steps: DVec2,
    /// The first device of the first row.
    first: DVec2,
    columns: i64,
    rows: i64,
}

impl Grid {
    /// The grid with the fewest devices over a box from `low` to `high`.
    fn fit(low: DVec2, high: DVec2, radius: f64, pattern: Pattern, overlap: Overlap) -> Result<Self> {
        let size = high - low;
        // The longest steps allowed, and whether spots must meet at the corners between them.
        let (along, across, closed) = match (overlap, pattern) {
            (Overlap::Touching, _) => (2.0 * radius, 2.0 * radius, false),
            (Overlap::NoGaps, _) => (2.0 * radius, 2.0 * radius, true),
            (Overlap::ToCenter, _) => (radius, radius, true),
            (Overlap::Spacing(s), _) => (s, s, false),
        };
        let across = if pattern == Pattern::Staggered && !closed { across * 0.75f64.sqrt() } else { across };
        let whole = |x: f64| (x - 1e-9).ceil().max(1.0);
        let least = whole(size.x / along);
        if least * whole(size.y / across) > MOST {
            return Err(CoreError::InvalidParameter(format!(
                "covering an area {:.0} x {:.0} with spots of radius {radius:.4} takes more than {MOST} devices: check that `area`, the heights and distances are in the same unit",
                size.x, size.y
            )));
        }
        let mut best: Option<(f64, f64, Self)> = None;
        for n in 0..(least as i64 * 2 + 2) {
            let columns = least + n as f64;
            let a = size.x / columns;
            let half = radius * radius - 0.25 * a * a;
            if closed && half <= 1e-9 * radius * radius {
                continue;
            }
            let half = half.max(0.0).sqrt();
            let (rows, b, edge) = match pattern {
                Pattern::Square => {
                    let rows = whole(size.y / if closed { across.min(2.0 * half) } else { across });
                    (rows, size.y / rows, 0.5 * size.y / rows)
                }
                Pattern::Staggered if closed => {
                    // Rows as far apart as leaves the spots of three neighbours one point in
                    // common, and as far from the wall as two neighbours meet.
                    let b = across.min(radius + half);
                    let edge = half.min(0.5 * across);
                    let rows = whole((size.y - 2.0 * edge) / b) + 1.0;
                    let rows = if size.y <= 2.0 * edge * (1.0 + 1e-9) { 1.0 } else { rows };
                    let shrink = size.y / ((rows - 1.0) * b + 2.0 * edge);
                    (rows, b * shrink, edge * shrink)
                }
                Pattern::Staggered => {
                    let rows = whole(size.y / across);
                    (rows, size.y / rows, 0.5 * size.y / rows)
                }
            };
            // Shifted rows have one more, with half a step at each end.
            let count = rows * columns + if pattern == Pattern::Staggered { (0.5 * rows).floor() } else { 0.0 };
            let uneven = (a / b).max(b / a);
            if best.as_ref().is_none_or(|(c, u, _)| count < *c || count == *c && uneven < *u - 1e-9) {
                let first = low + DVec2::new(0.5 * a, edge);
                let grid = Self { pattern, steps: DVec2::new(a, b), first, columns: columns as i64, rows: rows as i64 };
                best = Some((count, uneven, grid));
            }
        }
        Ok(best.expect("small steps always fit").2)
    }

    fn place(&self, row: i64, column: i64) -> DVec2 {
        let shift = if self.pattern == Pattern::Staggered && row.rem_euclid(2) == 1 { -0.5 } else { 0.0 };
        self.first + self.steps * DVec2::new(column as f64 + shift, row as f64)
    }

    /// What is nearer to one device of an endless grid than to any other, around it.
    fn cell(&self) -> Loop {
        let (a, b) = (self.steps.x, self.steps.y);
        let others: &[(f64, f64)] = match self.pattern {
            Pattern::Square => &[(1.0, 0.0), (0.0, 1.0)],
            Pattern::Staggered => &[(1.0, 0.0), (0.5, 1.0), (0.5, -1.0), (0.0, 2.0)],
        };
        let far = 2.0 * (a + b);
        let mut cell = vec![DVec2::new(-far, -far), DVec2::new(far, -far), DVec2::new(far, far), DVec2::new(-far, far)];
        for &(x, y) in others {
            for to in [DVec2::new(x * a, y * b), DVec2::new(-x * a, -y * b)] {
                cell = nearer(&cell, to);
            }
        }
        cell
    }
}

/// The part of an outline around zero that is nearer to zero than to `other`.
fn nearer(cell: &Loop, other: DVec2) -> Loop {
    let past = |p: DVec2| p.dot(other) - 0.5 * other.length_squared();
    let mut out = Vec::with_capacity(cell.len() + 1);
    for (i, &p) in cell.iter().enumerate() {
        let q = cell[(i + 1) % cell.len()];
        let (s, t) = (past(p), past(q));
        if s <= 0.0 {
            out.push(p);
        }
        if (s < 0.0 && t > 0.0) || (s > 0.0 && t < 0.0) {
            out.push(p + (q - p) * (s / (s - t)));
        }
    }
    out
}

struct Device {
    at: DVec2,
    /// The row it belongs to, and whether it stands off the grid.
    row: i64,
    moved: bool,
    spot: Vec<Loop>,
}

/// A cell of the grid that walls come near.
struct Cell {
    row: i64,
    outline: Loop,
    middle: DVec2,
    area: f64,
}

/// Places for devices whose spot has the radius `radius`. A regular grid is fitted to the box
/// around the room, then every part of the floor its devices don't see gets one of its own,
/// unless it is smaller than the share `ignore` of a whole spot.
pub fn layout(room: &Room, radius: f64, pattern: Pattern, overlap: Overlap, angle: Option<f64>, ignore: f64) -> Result<Layout> {
    let bad = |m: String| CoreError::InvalidParameter(m);
    let Some(outline) = &room.outline else { return Err(bad("a layout needs an `area`".into())) };
    if !(radius.is_finite() && radius > 0.0) {
        return Err(bad(format!("the radius a device covers must be more than 0, got {radius}")));
    }
    if let Overlap::Spacing(s) = overlap
        && !(s.is_finite() && s > 0.0)
    {
        return Err(bad(format!("spacing must be more than 0, got {s}")));
    }
    if !(0.0..1.0).contains(&ignore) {
        return Err(bad(format!("only gaps from 0 to less than 100 percent of a spot can be ignored, got {}", ignore * 100.0)));
    }
    let angle = angle.unwrap_or_else(|| along_longest(outline));
    let room = room.turned(-angle);
    let outline = room.outline.as_ref().expect("still there");
    let (low, high) = outline.iter().fold((outline[0], outline[0]), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
    let grid = Grid::fit(low, high, radius, pattern, overlap)?;

    let cell = grid.cell();
    let reach = cell.iter().map(|p| p.length()).fold(0.0, f64::max);
    let thin = 4.0 * super::sight::CHORD * radius;
    // The share of a cell the pattern itself leaves open, as between spots that only touch.
    let open = {
        let mut around = Vec::new();
        for row in -2..=2 {
            for column in -2..=2 {
                around.push(Beam::spot(grid.place(row, column) - grid.first, radius).region(&Room::default()).unwrap_or_default());
            }
        }
        let mut left = Overlay::default();
        left.add(std::slice::from_ref(&cell));
        around.iter().for_each(|s| left.take(s));
        total(&left.at_least(1, thin)?) / total(std::slice::from_ref(&cell))
    };

    let spot = |at: DVec2| Beam::spot(at, radius).region(&room).unwrap_or_default();
    let clear = 0.1 * grid.steps.min_element();
    let (mut devices, mut cells) = (Vec::new(), Vec::new());
    for row in -1..=grid.rows {
        for column in -1..=grid.columns + 1 {
            let at = grid.place(row, column);
            let gap = room.clearance(at);
            let holds = room.holds(at);
            if holds && gap >= clear {
                devices.push(Device { at, row, moved: false, spot: spot(at) });
            } else if holds && let Some(aside) = room.away(at, clear) {
                // Too near a wall or a post: a little aside.
                devices.push(Device { at: aside, row, moved: true, spot: spot(aside) });
            }
            // Where no wall comes near, the cell is as open as the pattern is.
            if gap < reach.max(radius) || !holds {
                let outline: Loop = cell.iter().map(|p| *p + at).collect();
                let area = total(&room.floor_within(Some(&outline), &[], 0.0)?);
                if area > 1e-9 * total(std::slice::from_ref(&cell)) {
                    cells.push(Cell { row, outline, middle: at, area });
                }
            }
        }
    }

    let as_drawn = (open * 1.001 + 1e-6) * total(std::slice::from_ref(&cell));
    let allowed = as_drawn + ignore * std::f64::consts::PI * radius * radius;
    let left_in = |c: &Cell, devices: &[Device], without: Option<usize>, more: Option<&[Loop]>| {
        let near = devices.iter().enumerate().filter(|(i, d)| Some(*i) != without && d.at.distance(c.middle) <= reach + radius);
        let spots: Vec<&[Loop]> = near.map(|(_, d)| &d.spot[..]).chain(more).collect();
        room.floor_within(Some(&c.outline), &spots, thin)
    };
    let mut work: Vec<(f64, usize)> =
        cells.iter().enumerate().map(|(i, c)| Ok((total(&left_in(c, &devices, None, None)?), i))).collect::<Result<_>>()?;
    work.retain(|w| w.0 > allowed);
    // The biggest gaps first; equal ones in the order of the grid.
    work.sort_by(|a, b| ((b.0 / allowed.max(1e-300)).round()).total_cmp(&(a.0 / allowed.max(1e-300)).round()).then(a.1.cmp(&b.1)));
    let mut left = 0;
    for (_, i) in work {
        let c = &cells[i];
        for attempt in 0.. {
            let gaps = left_in(c, &devices, None, None)?;
            let before = total(&gaps);
            if before <= allowed {
                break;
            }
            let Some(gap) = gaps.iter().max_by(|a, b| total(std::slice::from_ref(a)).total_cmp(&total(std::slice::from_ref(b)))) else { break };
            let parts = room.floor_within(Some(&c.outline), &[], 0.0)?;
            let part = parts.iter().filter(|p| total(std::slice::from_ref(p)) > 0.0).find(|p| inner_point(gap).is_some_and(|g| inside(p, g)));
            let mut best: Option<(f64, DVec2, Vec<Loop>)> = None;
            for at in part.map(around).into_iter().chain([around(gap)]).chain(deepest(&room, gap)) {
                if !room.holds(at) || room.clearance(at) <= room.reach_of_wall() {
                    continue;
                }
                let spot = spot(at);
                let after = total(&left_in(c, &devices, None, Some(&spot))?);
                if best.as_ref().is_none_or(|b| after < b.0 - allowed * 0.01) {
                    best = Some((after, at, spot));
                }
                if after <= allowed {
                    break;
                }
            }
            match best {
                Some((after, at, spot)) if attempt < 12 && after < before * 0.999 => {
                    devices.push(Device { at, row: c.row, moved: true, spot });
                }
                _ => {
                    left += 1;
                    break;
                }
            }
        }
    }

    // What later ones made needless, the last first.
    for i in (0..devices.len()).rev() {
        if !devices[i].moved {
            continue;
        }
        let mut needed = false;
        for c in cells.iter().filter(|c| c.middle.distance(devices[i].at) <= reach + radius) {
            let without = total(&left_in(c, &devices, Some(i), None)?);
            needed = without > allowed && without > total(&left_in(c, &devices, None, None)?) + 1e-9 * c.area;
            if needed {
                break;
            }
        }
        if !needed {
            devices.remove(i);
        }
    }

    let mut ignored = 0;
    if ignore > 0.0 {
        for c in &cells {
            let gap = total(&left_in(c, &devices, None, None)?);
            ignored += usize::from(gap > as_drawn && gap <= allowed);
        }
    }

    devices.sort_by(|a, b| b.row.cmp(&a.row).then(a.at.x.total_cmp(&b.at.x)));
    let back = DVec2::from_angle(angle);
    Ok(Layout {
        points: devices.iter().map(|d| back.rotate(d.at) + room.middle).collect(),
        steps: (grid.steps.x, grid.steps.y),
        angle,
        moved: devices.iter().filter(|d| d.moved).count(),
        left,
        ignored,
    })
}

/// The way the longest side of an outline runs, from -90 to 90 degrees.
fn along_longest(l: &Loop) -> f64 {
    let sides = (0..l.len()).map(|i| l[(i + 1) % l.len()] - l[i]);
    let longest = sides.fold(DVec2::ZERO, |best, s| if s.length() > best.length() * (1.0 + 1e-9) { s } else { best });
    let angle = longest.to_angle();
    let angle = if angle > std::f64::consts::FRAC_PI_2 + 1e-12 {
        angle - std::f64::consts::PI
    } else if angle <= -std::f64::consts::FRAC_PI_2 + 1e-12 {
        angle + std::f64::consts::PI
    } else {
        angle
    };
    // No rounding on rooms that are square to the plan.
    let quarter = angle / std::f64::consts::FRAC_PI_2;
    if (quarter - quarter.round()).abs() < 1e-12 { quarter.round() * std::f64::consts::FRAC_PI_2 } else { angle }
}

/// The middle of the smallest circle around all points: from there everything is nearest.
fn around(points: &Loop) -> DVec2 {
    let holds = |c: (DVec2, f64), p: DVec2| c.0.distance(p) <= c.1 * (1.0 + 1e-12);
    let two = |a: DVec2, b: DVec2| (0.5 * (a + b), 0.5 * a.distance(b));
    let three = |a: DVec2, b: DVec2, c: DVec2| {
        let (u, v) = (b - a, c - a);
        let to = DVec2::new(v.y * u.length_squared() - u.y * v.length_squared(), u.x * v.length_squared() - v.x * u.length_squared())
            / (2.0 * cross(u, v));
        if to.is_finite() { (a + to, to.length()) } else { [two(a, b), two(a, c), two(b, c)].into_iter().fold(two(a, b), |x, y| if y.1 > x.1 { y } else { x }) }
    };
    let mut c = (points[0], 0.0);
    for i in 1..points.len() {
        if holds(c, points[i]) {
            continue;
        }
        c = (points[i], 0.0);
        for j in 0..i {
            if holds(c, points[j]) {
                continue;
            }
            c = two(points[i], points[j]);
            for k in 0..j {
                if !holds(c, points[k]) {
                    c = three(points[i], points[j], points[k]);
                }
            }
        }
    }
    c.0
}

/// A point just inside an outline.
fn inner_point(l: &Loop) -> Option<DVec2> {
    let size = l.iter().map(|p| p.distance(l[0])).fold(0.0, f64::max);
    (0..l.len()).flat_map(|i| [1e-3, 1e-5, 1e-7].map(|s| (i, s))).find_map(|(i, s)| {
        let (a, b) = (l[i], l[(i + 1) % l.len()]);
        let p = 0.5 * (a + b) + (b - a).normalize().perp() * (s * size);
        (a.distance(b) > 1e-3 * size && inside(l, p)).then_some(p)
    })
}

/// The point of a gap farthest from the walls, of a grid of them.
fn deepest(room: &Room, gap: &Loop) -> Option<DVec2> {
    let (low, high) = gap.iter().fold((gap[0], gap[0]), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
    let points = (0..256).map(|i| low + (high - low) * DVec2::new((i % 16) as f64 + 0.5, (i / 16) as f64 + 0.5) / 16.0);
    points
        .filter(|p| inside(gap, *p))
        .chain(inner_point(gap))
        .map(|p| (room.clearance(p), p))
        .fold(None, |best: Option<(f64, DVec2)>, x| if best.is_none_or(|b| x.0 > b.0) { Some(x) } else { best })
        .map(|b| b.1)
}
