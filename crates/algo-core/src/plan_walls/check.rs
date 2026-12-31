//! The walls held against the drawing: made with their corners as `building_walls` makes them, does every
//! line of the plan lie on or in one? What doesn't is left over, and said.

use glam::DVec2;

use super::gather::{Chosen, Near, Plan};
use super::joints::{Axis, Wall};
use super::runs::What;
use super::{PlanSpec, length_text};
use crate::building::{self, Building, Material, MaterialKind, WallSide};
use crate::error::Result;

pub(super) struct Checked {
    /// Each wall from above, with its corners cut to its neighbours'.
    pub outlines: Vec<Vec<DVec2>>,
    pub left: Vec<[DVec2; 2]>,
    pub left_length: f64,
    /// Length of all lines on the layers of walls.
    pub wall_lines: f64,
    pub doubts: Vec<(DVec2, String)>,
}

/// Most places looked at along the lines.
const MOST_SPOTS: f64 = 400_000.0;
/// How far the lines of a window may lie off its wall, as sills do.
const OFF_WINDOW: f64 = 150.0;
/// Most groups of left-over lines that get a line of their own.
const MOST_GROUPS: usize = 40;

/// The walls as straight pieces of a building, and which wall each is of.
fn pieces(walls: &[Wall]) -> (Building, Vec<usize>) {
    let material = Material {
        name: String::new(),
        kind: MaterialKind::Other,
        density_kg_m3: 1.0,
        e_modulus_pa: None,
        yield_pa: None,
    };
    let mut out = Building {
        unit_m: 1e-3,
        ..Default::default()
    };
    let mut of = Vec::new();
    for (i, w) in walls.iter().enumerate() {
        let places: Vec<f64> = match w.axis {
            Axis::Line { .. } => w.s.to_vec(),
            Axis::Arc { radius, .. } => {
                let step = 2.0 * (1.0 - (5.0 / radius).min(0.5)).acos() * radius;
                let n = (w.length() / step).ceil().max(1.0) as usize;
                (0..=n)
                    .map(|k| w.s[0] + w.length() * k as f64 / n as f64)
                    .collect()
            }
        };
        for p in places.windows(2) {
            out.walls.push(building::Wall {
                ends: [w.axis.at(p[0]).extend(0.0), w.axis.at(p[1]).extend(0.0)],
                height: 3000.0,
                thickness_mm: w.thickness,
                side: WallSide::Center,
                openings: Vec::new(),
                under: Vec::new(),
                material: material.clone(),
                load_bearing: false,
                external: false,
                name: None,
                key: String::new(),
            });
            of.push(i);
        }
    }
    (out, of)
}

pub(super) fn check(walls: &mut [Wall], plan: &Plan, spec: &PlanSpec) -> Result<Checked> {
    let tol = spec.tolerance;
    let mut doubts: Vec<(DVec2, String)> = Vec::new();
    let (building, of) = pieces(walls);
    let (bodies, _) = building.wall_bodies()?;
    let mut outlines = Vec::with_capacity(bodies.len());
    for ((body, piece), &i) in bodies.iter().zip(&building.walls).zip(&of) {
        let [along, left] = piece.axes().map(|a| a.truncate());
        let start = piece.ends[0].truncate();
        outlines.push(
            body.footprint()
                .iter()
                .map(|p| start + (along * p.x + left * p.y) * 1e3)
                .collect::<Vec<DVec2>>(),
        );
        let w = &mut walls[i];
        if w.axis.is_round() {
            for h in w.holes.drain(..) {
                doubts.push((
                    w.axis.at(0.5 * (h.u[0] + h.u[1])),
                    format!(
                        "an opening of {} in a round wall was not made",
                        length_text(h.u[1] - h.u[0])
                    ),
                ));
            }
            continue;
        }
        // Openings end where the corners of their wall begin.
        let within = [
            body.start[0].max(body.start[1]),
            body.end[0].min(body.end[1]),
        ]
        .map(|x| x * 1e3 + w.s[0]);
        let (axis, mut from) = (w.axis, within[0]);
        w.holes.retain_mut(|h| {
            let whole = h.u[1] - h.u[0];
            let u = [h.u[0].max(from), h.u[1].min(within[1])];
            let left = u[1] - u[0];
            let at = axis.at(0.5 * (h.u[0] + h.u[1]));
            if left < 100.0 || left < 0.5 * whole {
                doubts.push((at, format!("an opening of {} doesn't fit into its wall beside the corner or opening next to it, and was left out", length_text(whole))));
                return false;
            }
            if whole - left > 2.0 * tol + 20.0 {
                doubts.push((at, format!("an opening of {} was made {} wide, to end at the corner or opening beside it", length_text(whole), length_text(left))));
            }
            h.u = u;
            from = u[1];
            true
        });
    }

    // Where two walls still lie in one line, an opening could end up in either: one of the two goes.
    let mut placed: Vec<(usize, DVec2, f64)> = Vec::new();
    for (i, w) in walls.iter_mut().enumerate() {
        let axis = w.axis;
        w.holes.retain(|h| {
            let (at, half) = (axis.at(0.5 * (h.u[0] + h.u[1])), 0.5 * (h.u[1] - h.u[0]));
            let same = |o: &(usize, DVec2, f64)| {
                let q = axis.place(o.1) - axis.place(at);
                o.0 != i && q.y.abs() < 1.0 && q.x.abs() < half + o.2
            };
            if placed.iter().any(same) {
                doubts.push((
                    at,
                    "two openings lie on each other here, in two walls: one was made".into(),
                ));
                return false;
            }
            placed.push((i, at, half));
            true
        });
    }

    // Which parts of the lines lie on or in no wall.
    let mut near = Near::new(plan_cell(plan));
    let far = tol.max(1.0) + 1.0;
    for (i, o) in outlines.iter().enumerate() {
        let (lo, hi) = bounds(o);
        near.add_box(i as u32, lo - far, hi + far);
    }
    let round: Vec<bool> = of.iter().map(|&i| walls[i].axis.is_round()).collect();
    // The space a door swings through, on whichever layer its leaf is drawn.
    let doors: Vec<(Axis, [f64; 2], [f64; 2])> = walls
        .iter()
        .flat_map(|w| {
            w.holes
                .iter()
                .filter(|h| matches!(h.what, What::Door | What::Doors))
                .map(move |h| (w, h))
        })
        .map(|(w, h)| {
            let (half, reach) = (0.5 * w.thickness, h.u[1] - h.u[0] + 100.0);
            (
                w.axis,
                [h.u[0] - 60.0, h.u[1] + 60.0],
                if h.left {
                    [-half - far, half + reach]
                } else {
                    [-half - reach, half + far]
                },
            )
        })
        .collect();
    let mut near_doors = Near::new(plan_cell(plan));
    for (i, (axis, u, _)) in doors.iter().enumerate() {
        let (c, r) = (
            axis.at(0.5 * (u[0] + u[1])),
            1.5 * (u[1] - u[0]) + spec.max_thickness,
        );
        near_doors.add_box(i as u32, c - r, c + r);
    }
    let of_door = |p: DVec2, q: DVec2| {
        near_doors.within(p.min(q), p.max(q)).into_iter().any(|i| {
            let (axis, u, v) = &doors[i as usize];
            [p, q].iter().all(|p| {
                let s = axis.place(*p);
                s.x >= u[0] && s.x <= u[1] && s.y >= v[0] && s.y <= v[1]
            })
        })
    };
    let wall_lines: Vec<(DVec2, DVec2)> = plan
        .lines
        .iter()
        .filter(|l| l.wall && !l.hint.door && !l.hint.window)
        .map(|l| (l.a, l.b))
        .collect();
    let mut total: f64 = wall_lines.iter().map(|(a, b)| a.distance(*b)).sum();
    let step = (total / MOST_SPOTS).max(20.0);
    let mut left: Vec<[DVec2; 2]> = Vec::new();
    for &(a, b) in &wall_lines {
        let length = a.distance(b);
        if of_door(a, b) {
            total -= length;
            continue;
        }
        let n = (length / step).ceil().max(1.0) as usize;
        let mut open: Option<f64> = None;
        for k in 0..=n {
            let bare = k < n && {
                let p = a.lerp(b, (k as f64 + 0.5) / n as f64);
                !near.within(p, p).into_iter().any(|i| {
                    let far = if round[i as usize] { far + 6.0 } else { far };
                    holds(&outlines[i as usize], p, far)
                })
            };
            let at = k as f64 / n as f64;
            match (open, bare) {
                (None, true) => open = Some(at),
                (Some(from), false) => {
                    if (at - from) * length >= (2.0 * tol).max(25.0) {
                        left.push([a.lerp(b, from), a.lerp(b, at)]);
                    }
                    open = None;
                }
                _ => {}
            }
        }
    }
    let left_length = left.iter().fold(0.0, |sum, l| sum + l[0].distance(l[1]));
    doubts.extend(left_over(&left, plan, spec));
    // Windows that stand in no wall.
    let bare = |p: DVec2| {
        let off = DVec2::splat(OFF_WINDOW);
        !near
            .within(p - off, p + off)
            .into_iter()
            .any(|i| holds(&outlines[i as usize], p, OFF_WINDOW))
    };
    let loose: Vec<[DVec2; 2]> = plan
        .lines
        .iter()
        .filter(|l| {
            l.hint.window
                && !l.hint.door
                && l.a.distance(l.b) >= 300.0
                && [0.25, 0.5, 0.75]
                    .into_iter()
                    .all(|k| bare(l.a.lerp(l.b, k)))
        })
        .map(|l| [l.a, l.b])
        .collect();
    let mut seats = Near::new(1000.0);
    loose
        .iter()
        .enumerate()
        .for_each(|(i, l)| seats.add_line(i as u32, l[0], l[1]));
    let mut links = Vec::new();
    for (i, l) in loose.iter().enumerate() {
        let (lo, hi) = (
            l[0].min(l[1]) - spec.max_thickness,
            l[0].max(l[1]) + spec.max_thickness,
        );
        links.extend(
            seats
                .within(lo, hi)
                .into_iter()
                .filter(|&j| (j as usize) < i)
                .map(|j| [j as usize, i]),
        );
    }
    let of = super::grouped(loose.len(), &links);
    let mut said = 0;
    for (i, l) in loose
        .iter()
        .enumerate()
        .filter(|(i, _)| of[*i] == *i)
        .map(|(i, _)| (i, loose[i]))
    {
        let n = of.iter().filter(|g| **g == i).count();
        if n >= 2 && said < MOST_GROUPS {
            doubts.push((
                l[0].midpoint(l[1]),
                "a window is drawn, but no wall was found that it stands in".into(),
            ));
            said += 1;
        }
    }
    Ok(Checked {
        outlines,
        left,
        left_length,
        wall_lines: total,
        doubts,
    })
}

fn plan_cell(plan: &Plan) -> f64 {
    let inf = DVec2::splat(f64::INFINITY);
    let (lo, hi) = plan.lines.iter().fold((inf, -inf), |(lo, hi), l| {
        (lo.min(l.a).min(l.b), hi.max(l.a).max(l.b))
    });
    if lo.is_finite() && hi.is_finite() {
        ((hi - lo).max_element() / 1000.0).max(1000.0)
    } else {
        1000.0
    }
}

fn bounds(points: &[DVec2]) -> (DVec2, DVec2) {
    let inf = DVec2::splat(f64::INFINITY);
    points
        .iter()
        .fold((inf, -inf), |(lo, hi), p| (lo.min(*p), hi.max(*p)))
}

/// Whether a point is in a convex counterclockwise outline, or within `far` of it.
fn holds(ring: &[DVec2], p: DVec2, far: f64) -> bool {
    (0..ring.len()).all(|i| {
        let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
        let d = b - a;
        d.length_squared() < 1e-6 || d.perp_dot(p - a) / d.length() >= -far
    })
}

/// What the lines left over may be, a line of text for each group of them.
fn left_over(left: &[[DVec2; 2]], plan: &Plan, spec: &PlanSpec) -> Vec<(DVec2, String)> {
    let tol = spec.tolerance;
    let mut out = Vec::new();
    let way = |l: &[DVec2; 2]| (l[1] - l[0]).normalize_or_zero();
    // Two long lines a little further apart than walls are thick.
    let mut long: Vec<usize> = (0..left.len())
        .filter(|&i| left[i][0].distance(left[i][1]) >= 1000.0)
        .collect();
    long.sort_by(|&a, &b| {
        left[b][0]
            .distance(left[b][1])
            .total_cmp(&left[a][0].distance(left[a][1]))
    });
    long.truncate(2000);
    let mut paired = vec![false; left.len()];
    for (k, &i) in long.iter().enumerate() {
        if paired[i] {
            continue;
        }
        let d = way(&left[i]);
        let partner = long[k + 1..]
            .iter()
            .copied()
            .filter(|&j| !paired[j] && way(&left[j]).perp_dot(d).abs() < 0.01)
            .find_map(|j| {
                let apart = d.perp_dot(left[j][0] - left[i][0]).abs();
                let along = |p: DVec2| (p - left[i][0]).dot(d);
                let (a, b) = (along(left[j][0]), along(left[j][1]));
                let shared = left[i][0].distance(left[i][1]).min(a.max(b)) - a.min(b).max(0.0);
                (apart > spec.max_thickness + tol
                    && apart <= 2.0 * spec.max_thickness
                    && shared >= 1000.0)
                    .then_some((j, apart))
            });
        if let Some((j, apart)) = partner {
            (paired[i], paired[j]) = (true, true);
            out.push((left[i][0].midpoint(left[j][1]), format!(
                "two lines {apart:.0} mm apart that became no wall: if it is one, `max_thickness_mm` has to be {:.0} or more", apart.ceil()
            )));
        }
    }
    if plan.chosen == Chosen::All {
        out.truncate(MOST_GROUPS);
        return out;
    }
    // Everything else by what hangs together.
    let rest: Vec<usize> = (0..left.len()).filter(|&i| !paired[i]).collect();
    let mut near = Near::new(500.0);
    for (k, &i) in rest.iter().enumerate() {
        left[i]
            .iter()
            .for_each(|p| near.add_box(k as u32, *p - 60.0, *p + 60.0));
    }
    let mut links = Vec::new();
    for (k, &i) in rest.iter().enumerate() {
        for p in left[i] {
            let close = near.within(p, p).into_iter().filter(|&m| {
                (m as usize) < k && left[rest[m as usize]].iter().any(|q| q.distance(p) <= 60.0)
            });
            links.extend(close.map(|m| [m as usize, k]));
        }
    }
    let of = super::grouped(rest.len(), &links);
    let mut groups: std::collections::BTreeMap<usize, Vec<usize>> =
        std::collections::BTreeMap::new();
    for (k, g) in of.iter().enumerate() {
        groups.entry(*g).or_default().push(rest[k]);
    }
    let length =
        |g: &Vec<usize>| -> f64 { g.iter().map(|&i| left[i][0].distance(left[i][1])).sum() };
    let mut groups: Vec<(f64, Vec<usize>)> =
        groups.into_values().map(|g| (length(&g), g)).collect();
    groups.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
    let (named, small): (Vec<_>, Vec<_>) = groups
        .into_iter()
        .enumerate()
        .partition(|(k, g)| *k < MOST_GROUPS && g.0 >= 300.0);
    for (_, (sum, g)) in named {
        let points: Vec<DVec2> = g.iter().flat_map(|&i| left[i]).collect();
        let (lo, hi) = bounds(&points);
        let size = hi - lo;
        let text = if g.len() == 1 {
            format!(
                "a line of {} with no second face within {:.0} mm",
                length_text(sum),
                spec.max_thickness
            )
        } else if g.len() >= 3 && size.max_element() <= 1500.0 {
            format!(
                "a shape of about {:.0} x {:.0} mm on a wall layer that is no wall: a column or pier?",
                size.x, size.y
            )
        } else {
            format!(
                "{} lines, {} in all, that became no wall",
                g.len(),
                length_text(sum)
            )
        };
        // On the line nearest the middle, so that the mark lies on something.
        let mid = 0.5 * (lo + hi);
        let at = g
            .iter()
            .map(|&i| left[i][0].midpoint(left[i][1]))
            .min_by(|a, b| a.distance(mid).total_cmp(&b.distance(mid)))
            .unwrap_or(mid);
        out.push((at, text));
    }
    if !small.is_empty() {
        let sum: f64 = small.iter().map(|g| g.1.0).sum();
        if sum >= 300.0 {
            let i = small[0].1.1[0];
            out.push((
                left[i][0],
                format!(
                    "and {} more small groups of left-over lines, {} in all: see `left_over`",
                    small.len(),
                    length_text(sum)
                ),
            ));
        }
    }
    out
}
