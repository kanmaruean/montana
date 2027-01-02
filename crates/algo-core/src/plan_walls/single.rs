//! Walls that aren't drawn by two faces of their own: as one line along their middle, as the one face
//! that a scanner in the room could see, or as nothing but windows from corner to corner.

use glam::DVec2;

use super::PlanSpec;
use super::gather::Plan;
use super::runs::{Hole, Run, Said, What};
use super::strips::{Frame, Group, Strip};

type Lined = (Vec<Strip>, Vec<[f64; 2]>);

fn strip(track: usize, u: [f64; 2]) -> Strip {
    Strip {
        tracks: [track; 2],
        u,
        layered: false,
        hollow: None,
    }
}

/// Every line as the middle of a wall.
pub(super) fn middles(group: &Group, spec: &PlanSpec) -> Lined {
    let half = 0.5 * spec.line_thickness;
    let mut all: Vec<(Strip, [f64; 2])> = Vec::new();
    for (i, t) in group.tracks.iter().enumerate() {
        all.extend(
            t.spans
                .iter()
                .filter(|s| s[1] - s[0] > 1.0)
                .map(|s| (strip(i, *s), [t.v - half, t.v + half])),
        );
    }
    all.sort_by(|a, b| {
        a.0.u[0]
            .total_cmp(&b.0.u[0])
            .then(a.0.tracks.cmp(&b.0.tracks))
    });
    all.into_iter().unzip()
}

/// Lines shorter than this, in mm, are no faces of walls by themselves.
const SHORTEST: f64 = 300.0;

/// Lines that are the only face of a wall, with the wall on the side away from the room.
pub(super) fn faces(
    groups: &[Group],
    runs: &[Run],
    plan: &Plan,
    spec: &PlanSpec,
) -> Vec<(usize, Vec<Strip>, Vec<[f64; 2]>)> {
    let tol = spec.tolerance;
    let mut out = Vec::new();
    for (g, group) in groups
        .iter()
        .enumerate()
        .filter(|(_, g)| !g.frame.is_round())
    {
        let mut all: Vec<(Strip, [f64; 2])> = Vec::new();
        for (i, t) in group.tracks.iter().enumerate() {
            let mut taken: Vec<[f64; 2]> = runs
                .iter()
                .filter(|r| r.group == g && t.v >= r.v[0] - 2.0 * tol && t.v <= r.v[1] + 2.0 * tol)
                .map(|r| r.u)
                .collect();
            taken.sort_by(|a, b| a[0].total_cmp(&b[0]));
            for s in &t.spans {
                for u in without(*s, &taken)
                    .into_iter()
                    .filter(|u| u[1] - u[0] >= SHORTEST)
                {
                    let Some(room_left) = room_side(&group.frame, u, t.v, plan, spec) else {
                        continue;
                    };
                    let far = spec.line_thickness;
                    all.push((
                        strip(i, u),
                        if room_left {
                            [t.v - far, t.v]
                        } else {
                            [t.v, t.v + far]
                        },
                    ));
                }
            }
        }
        if !all.is_empty() {
            all.sort_by(|a, b| {
                a.0.u[0]
                    .total_cmp(&b.0.u[0])
                    .then(a.0.tracks.cmp(&b.0.tracks))
            });
            let (strips, faces) = all.into_iter().unzip();
            out.push((g, strips, faces));
        }
    }
    out
}

/// Windows with a post at most this wide between them, in mm, are in one wall.
const POST: f64 = 300.0;

/// Windows that take up a wall from corner to corner, so that none of the wall itself is drawn:
/// walls as thick as the lines of the window lie apart. Only what is named as a window counts.
pub(super) fn glazed(
    groups: &mut Vec<Group>,
    runs: &[Run],
    plan: &Plan,
    spec: &PlanSpec,
) -> Vec<Run> {
    let tol = spec.tolerance;
    let in_wall = |p: DVec2| {
        runs.iter().any(|r| {
            let q = groups[r.group].frame.place(p);
            q.x > r.u[0] - tol
                && q.x < r.u[1] + tol
                && q.y > r.v[0] - 2.0 * tol
                && q.y < r.v[1] + 2.0 * tol
        })
    };
    let loose: Vec<(DVec2, DVec2)> = plan
        .lines
        .iter()
        .filter(|l| {
            l.hint.window
                && !l.hint.door
                && l.a.distance(l.b) >= SHORTEST
                && !in_wall(l.a.midpoint(l.b))
        })
        .map(|l| (l.a, l.b))
        .take(5000)
        .collect();
    // By direction, in the frames that are there or new ones.
    let known = groups.len();
    let mut rows: Vec<(usize, f64, [f64; 2])> = Vec::new();
    for (a, b) in loose {
        let len = a.distance(b);
        let fits = |g: &Group| {
            matches!(
                g.frame,
                Frame::Straight(d) if d.perp_dot(b - a).abs() <= tol.min(0.01 * len).max(1e-6 * len)
            )
        };
        let g = groups.iter().position(fits).unwrap_or_else(|| {
            let d = (b - a).normalize();
            let d = if d.x < 0.0 || d.x == 0.0 && d.y < 0.0 {
                -d
            } else {
                d
            };
            groups.push(Group {
                frame: Frame::Straight(d),
                tracks: Vec::new(),
            });
            groups.len() - 1
        });
        let (p, q) = (groups[g].frame.place(a), groups[g].frame.place(b));
        rows.push((g, 0.5 * (p.y + q.y), [p.x.min(q.x), p.x.max(q.x)]));
    }
    rows.sort_by(|a, b| {
        a.0.cmp(&b.0)
            .then(a.2[0].total_cmp(&b.2[0]))
            .then(a.1.total_cmp(&b.1))
    });
    // Lines of one window begin and end together.
    let mut bands: Vec<(usize, [f64; 2], [f64; 2])> = Vec::new();
    let mut used = vec![false; rows.len()];
    for i in 0..rows.len() {
        if used[i] {
            continue;
        }
        let (g, v, u) = rows[i];
        let (mut across, mut from) = ([v; 2], u);
        for (j, r) in rows
            .iter()
            .enumerate()
            .skip(i + 1)
            .take_while(|(_, r)| r.0 == g && r.2[0] <= u[0] + 100.0)
        {
            let wide = [across[0].min(r.1), across[1].max(r.1)];
            if !used[j]
                && (r.2[1] - u[1]).abs() <= 100.0
                && wide[1] - wide[0] <= spec.max_thickness + tol
            {
                used[j] = true;
                across = wide;
                from = [from[0].min(r.2[0]), from[1].max(r.2[1])];
            }
        }
        if across[1] - across[0] >= spec.min_thickness.max(10.0) && from[1] - from[0] >= 400.0 {
            bands.push((g, across, from));
        }
    }
    bands.sort_by(|a, b| {
        a.0.cmp(&b.0)
            .then(a.1[0].round().total_cmp(&b.1[0].round()))
            .then(a.2[0].total_cmp(&b.2[0]))
    });
    let mut out: Vec<Run> = Vec::new();
    for (g, v, u) in bands {
        let window = Hole::new(u, What::Window, Said::Name);
        let goes_on = |r: &&mut Run| {
            r.group == g
                && (0..2).all(|f| (r.v[f] - v[f]).abs() <= 2.0 * tol)
                && u[0] >= r.u[1] - 1.0
                && u[0] - r.u[1] <= POST
        };
        if let Some(r) = out.last_mut().filter(goes_on) {
            r.solid += u[1] - r.u[1];
            r.u[1] = u[1];
            r.drawn[1] = [u[1]; 2];
            r.holes.push(window);
            continue;
        }
        out.push(Run {
            group: g,
            v,
            u,
            drawn: u.map(|u| [u; 2]),
            holes: vec![window],
            solid: u[1] - u[0],
            known: [false; 2],
            layered: false,
            hollow: None,
            closed: vec![(
                u,
                "all window from end to end, and made as thick as the window is drawn".into(),
            )],
        });
    }
    if out.is_empty() {
        groups.truncate(known);
    }
    out
}

/// What is left of a stretch without others, which are in order.
fn without(s: [f64; 2], others: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let (mut from, mut out) = (s[0], Vec::new());
    for o in others {
        if o[0] > from {
            out.push([from, o[0].min(s[1])]);
        }
        from = from.max(o[1]);
        if from >= s[1] {
            return out;
        }
    }
    out.push([from, s[1]]);
    out.retain(|u| u[1] > u[0]);
    out
}

/// Whether the room is on the left of a line, by the places given in rooms or else by where
/// other walls stand across from it: past an outer wall there is nothing.
fn room_side(frame: &Frame, u: [f64; 2], v: f64, plan: &Plan, spec: &PlanSpec) -> Option<bool> {
    let normal = frame.point(0.0, 1.0) - frame.point(0.0, 0.0);
    let spots = [0.5, 0.2, 0.8, 0.35, 0.65].map(|k| frame.point(u[0] + k * (u[1] - u[0]), v));
    let near = 3.0 * spec.tolerance.max(5.0);
    let mut votes = 0;
    for room in &spec.rooms {
        let room = *room - plan.origin;
        for p in spots {
            let to = room - p;
            let far = to.length();
            if far > near && hit(plan, p + to / far * near, to / far, far - near).is_none() {
                votes += if to.dot(normal) > 0.0 { 1 } else { -1 };
            }
        }
    }
    if votes == 0 {
        for p in spots {
            let sides = [normal, -normal].map(|d| hit(plan, p + d * near, d, 60_000.0).is_some());
            votes += i32::from(sides[0]) - i32::from(sides[1]);
        }
    }
    (votes != 0).then_some(votes > 0)
}

/// How far a ray goes before it meets a line of a wall.
pub(super) fn hit(plan: &Plan, from: DVec2, way: DVec2, most: f64) -> Option<f64> {
    const STEP: f64 = 3000.0;
    if !(from.is_finite() && way.is_finite() && most.is_finite() && most > 0.0) {
        return None;
    }
    let step = STEP.max(most / 512.0);
    let mut at = 0.0;
    while at < most {
        let to = (at + step).min(most);
        if to <= at {
            break;
        }
        let (a, b) = (from + way * at, from + way * to);
        let nearest = plan
            .near_lines
            .within(a.min(b), a.max(b))
            .into_iter()
            .map(|i| &plan.lines[i as usize])
            .filter(|l| l.wall)
            .filter_map(|l| {
                let d = l.b - l.a;
                let across = way.perp_dot(d);
                let (t, k) = (
                    (l.a - from).perp_dot(d) / across,
                    (l.a - from).perp_dot(way) / across,
                );
                (across.abs() > 1e-9 && (-1e-9..=1.0 + 1e-9).contains(&k) && t >= 0.0 && t <= to)
                    .then_some(t)
            })
            .fold(f64::INFINITY, f64::min);
        if nearest.is_finite() {
            return Some(nearest);
        }
        at = to;
    }
    None
}
