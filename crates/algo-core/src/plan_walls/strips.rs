//! Which lines are the two faces of a wall. Lines that run the same way are sorted by how far across
//! they lie ([`Track`]); between any two places along them they form stacks, and each stack is
//! divided into walls and the space between them, so that as few lines as possible are left over.

use std::collections::{BTreeMap, HashMap};
use std::f64::consts::{PI, TAU};

use glam::DVec2;

use super::gather::Plan;
use super::{DrawnAs, PlanSpec};
use crate::error::{CoreError, Result};

/// The way lines run: straight, or round a centre. Places are `u` along and `v` across to the left.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Frame {
    Straight(DVec2),
    /// `u` is measured at the radius `at`, and `v` is the radius below zero, as the centre is on
    /// the left.
    Round {
        center: DVec2,
        at: f64,
    },
}

impl Frame {
    pub fn point(&self, u: f64, v: f64) -> DVec2 {
        match *self {
            Self::Straight(d) => d * u + d.perp() * v,
            Self::Round { center, at } => center - DVec2::from_angle(u / at) * v,
        }
    }

    pub fn place(&self, p: DVec2) -> DVec2 {
        match *self {
            Self::Straight(d) => DVec2::new(p.dot(d), d.perp_dot(p)),
            Self::Round { center, at } => {
                let d = p - center;
                DVec2::new(d.to_angle().rem_euclid(TAU) * at, -d.length())
            }
        }
    }

    /// How long a stretch of `u` is at `v`.
    pub fn stretch(&self, v: f64) -> f64 {
        match *self {
            Self::Straight(_) => 1.0,
            Self::Round { at, .. } => v.abs() / at,
        }
    }

    pub fn is_round(&self) -> bool {
        matches!(self, Self::Round { .. })
    }
}

/// A piece of a drawn line in its frame, `lean` how much `v` rises over it.
#[derive(Debug, Clone, Copy)]
pub(super) struct Piece {
    pub u: [f64; 2],
    pub v: f64,
    pub lean: f64,
}

/// All that is drawn along one line.
#[derive(Debug, Clone, Default)]
pub(super) struct Track {
    pub v: f64,
    pub pieces: Vec<Piece>,
    /// Where it is drawn, in order and apart.
    pub spans: Vec<[f64; 2]>,
    /// Which run of spans with only door-sized gaps each belongs to.
    chains: Vec<usize>,
}

impl Track {
    /// The span at `u`, within `near`.
    pub fn span_at(&self, u: f64, near: f64) -> Option<[f64; 2]> {
        let i = self.spans.partition_point(|s| s[1] < u - near);
        self.spans.get(i).copied().filter(|s| s[0] <= u + near)
    }

    /// How much of a stretch is drawn.
    pub fn drawn(&self, from: f64, to: f64) -> f64 {
        let first = self.spans.partition_point(|s| s[1] <= from);
        self.spans[first..]
            .iter()
            .take_while(|s| s[0] < to)
            .map(|s| s[1].min(to) - s[0].max(from))
            .sum()
    }
}

/// Lines that run the same way.
#[derive(Debug, Clone)]
pub(super) struct Group {
    pub frame: Frame,
    /// In order of `v`.
    pub tracks: Vec<Track>,
}

/// A stretch of wall between two tracks.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Strip {
    pub tracks: [usize; 2],
    pub u: [f64; 2],
    /// Lines run along inside it.
    pub layered: bool,
    /// The widest space between two of them, where it could as well be a gap between two walls.
    pub hollow: Option<f64>,
}

/// Two tracks that are the faces of a wall, whether lines run inside it, and the widest space there.
type Pair = (usize, usize, bool, Option<f64>);

/// Directions further apart than this are never the same, however short a line is.
const SAME_WAY: f64 = 0.05;

pub(super) fn groups(plan: &Plan, spec: &PlanSpec) -> Vec<Group> {
    let tol = spec.tolerance;
    let mut out = Vec::new();
    // Straight lines by direction, the longest first: each takes along what leans no more against
    // it than the tolerance over its own length.
    let mut lines: Vec<(f64, f64, DVec2, DVec2)> = Vec::new();
    for l in plan.lines.iter().filter(|l| l.wall) {
        let d = l.b - l.a;
        let angle = d.to_angle().rem_euclid(PI);
        let (a, b) = if (d.to_angle() - angle).abs() < 1e-9 {
            (l.a, l.b)
        } else {
            (l.b, l.a)
        };
        lines.push((angle, d.length(), a, b));
    }
    lines.sort_by(|p, q| {
        p.0.total_cmp(&q.0)
            .then(q.1.total_cmp(&p.1))
            .then(p.2.x.total_cmp(&q.2.x))
            .then(p.2.y.total_cmp(&q.2.y))
    });
    let mut by_length: Vec<usize> = (0..lines.len()).collect();
    by_length.sort_by(|&i, &j| lines[j].1.total_cmp(&lines[i].1).then(i.cmp(&j)));
    let mut taken = vec![false; lines.len()];
    for &i in &by_length {
        if taken[i] {
            continue;
        }
        let around = |angle: f64, taken: &[bool]| -> Vec<(usize, f64)> {
            let mut found = Vec::new();
            for turn in [-PI, 0.0, PI] {
                let from = lines.partition_point(|l| l.0 < angle + turn - SAME_WAY);
                for (j, l) in lines
                    .iter()
                    .enumerate()
                    .skip(from)
                    .take_while(|(_, l)| l.0 <= angle + turn + SAME_WAY)
                {
                    let off = l.0 - turn - angle;
                    if !taken[j] && off.abs() * l.1 * 0.5 <= tol.max(1e-6 * l.1) {
                        found.push((j, off));
                    }
                }
            }
            found
        };
        // The mean direction of what goes with the longest line, by length and long ones most.
        let mut angle = lines[i].0;
        let near = around(angle, &taken);
        let longest = lines[i].1.max(1e-9);
        let weight = |j: usize| (lines[j].1 / longest).powi(3);
        let total: f64 = near.iter().map(|&(j, _)| weight(j)).sum();
        if total > 0.0 {
            angle += near.iter().map(|&(j, off)| off * weight(j)).sum::<f64>() / total;
        }
        let mut members = around(angle, &taken);
        if !members.iter().any(|m| m.0 == i) {
            members.push((i, lines[i].0 - angle));
        }
        // Directions along the axes come out exactly so.
        let exact = (angle / (0.5 * PI)).round() * 0.5 * PI;
        let dir = if (angle - exact).abs() < 1e-9 {
            DVec2::from_angle(exact).round()
        } else {
            DVec2::from_angle(angle)
        };
        let frame = Frame::Straight(dir);
        let mut pieces = Vec::new();
        for (j, _) in members {
            taken[j] = true;
            let (mut a, mut b) = (frame.place(lines[j].2), frame.place(lines[j].3));
            if a.x > b.x {
                std::mem::swap(&mut a, &mut b);
            }
            pieces.push(Piece {
                u: [a.x, b.x],
                v: 0.5 * (a.y + b.y),
                lean: b.y - a.y,
            });
        }
        out.push(Group {
            frame,
            tracks: tracks(pieces, spec),
        });
    }
    // Arcs by centre.
    let mut round: Vec<(DVec2, Vec<Piece>)> = Vec::new();
    let mut at: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    let cell = 4.0 * tol.max(1.0);
    for b in plan.bows.iter().filter(|b| b.wall) {
        let key = (
            (b.center.x / cell).floor() as i64,
            (b.center.y / cell).floor() as i64,
        );
        let near = (-1..=1).flat_map(|i| {
            (-1..=1).filter_map(move |j| Some((key.0.checked_add(i)?, key.1.checked_add(j)?)))
        });
        let same = near
            .filter_map(|k| at.get(&k))
            .flatten()
            .copied()
            .filter(|&g| round[g].0.distance(b.center) <= tol.max(1.0))
            .min();
        let g = same.unwrap_or_else(|| {
            round.push((b.center, Vec::new()));
            at.entry(key).or_default().push(round.len() - 1);
            round.len() - 1
        });
        let from = b.start.rem_euclid(TAU);
        let to = from + b.sweep;
        let mut piece = |from: f64, to: f64| {
            round[g].1.push(Piece {
                u: [from, to],
                v: -b.radius,
                lean: 0.0,
            })
        };
        if to > TAU + 1e-9 {
            piece(from, TAU);
            piece(0.0, to - TAU);
        } else {
            piece(from, to.min(TAU));
        }
    }
    for (center, mut pieces) in round
        .into_iter()
        .filter(|r| spec.drawn_as == DrawnAs::Middles || r.1.len() > 1)
    {
        let at = pieces.iter().map(|p| p.v.abs()).fold(0.0, f64::max);
        pieces.iter_mut().for_each(|p| p.u = p.u.map(|t| t * at));
        out.push(Group {
            frame: Frame::Round { center, at },
            tracks: tracks(pieces, spec),
        });
    }
    out
}

fn tracks(mut pieces: Vec<Piece>, spec: &PlanSpec) -> Vec<Track> {
    let tol = spec.tolerance;
    let length = |p: &Piece| p.u[1] - p.u[0];
    pieces.sort_by(|p, q| {
        length(q)
            .total_cmp(&length(p))
            .then(p.v.total_cmp(&q.v))
            .then(p.u[0].total_cmp(&q.u[0]))
    });
    let mut tracks: Vec<Track> = Vec::new();
    for p in pieces {
        let i = tracks.partition_point(|t| t.v < p.v);
        let nearest = [i.wrapping_sub(1), i]
            .into_iter()
            .filter(|&k| k < tracks.len())
            .min_by(|&a, &b| {
                (tracks[a].v - p.v)
                    .abs()
                    .total_cmp(&(tracks[b].v - p.v).abs())
            });
        match nearest.filter(|&k| (tracks[k].v - p.v).abs() <= tol) {
            Some(k) => tracks[k].pieces.push(p),
            None => tracks.insert(
                i,
                Track {
                    v: p.v,
                    pieces: vec![p],
                    ..Track::default()
                },
            ),
        }
    }
    let mut chain = 0;
    for t in &mut tracks {
        t.pieces.sort_by(|p, q| p.u[0].total_cmp(&q.u[0]));
        for p in &t.pieces {
            match t.spans.last_mut() {
                Some(last) if p.u[0] <= last[1] + tol.max(1.0) => last[1] = last[1].max(p.u[1]),
                _ => t.spans.push(p.u),
            }
        }
        for (i, s) in t.spans.iter().enumerate() {
            chain += usize::from(i == 0 || s[0] - t.spans[i - 1][1] > spec.max_opening);
            t.chains.push(chain);
        }
    }
    tracks
}

/// How long two tracks are drawn side by side, over their chains `c` and `d`.
fn beside(a: &Track, c: usize, b: &Track, d: usize) -> f64 {
    let of = |t: &Track, chain: usize| {
        (
            t.chains.partition_point(|x| *x < chain),
            t.chains.partition_point(|x| *x <= chain),
        )
    };
    let ((mut i, ie), (mut j, je)) = (of(a, c), of(b, d));
    let mut sum = 0.0;
    while i < ie && j < je {
        let (s, t) = (a.spans[i], b.spans[j]);
        sum += (s[1].min(t[1]) - s[0].max(t[0])).max(0.0);
        if s[1] < t[1] { i += 1 } else { j += 1 }
    }
    sum
}

/// Leaving a line over costs this much.
const LINE_LEFT: f64 = 1.0;
/// Space between two walls narrower than this, in mm, is more likely a part of one.
const NARROW: f64 = 250.0;
/// Most steps spent on dividing stacks.
const MOST_WORK: usize = 300_000_000;

/// The stretches of wall in a group.
pub(super) fn strips(
    group: &Group,
    plan: &Plan,
    spec: &PlanSpec,
    work: &mut usize,
) -> Result<Vec<Strip>> {
    let tracks = &group.tracks;
    let mut cuts: Vec<f64> = tracks
        .iter()
        .flat_map(|t| t.spans.iter().flatten().copied())
        .collect();
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|a, b| (*a - *b).abs() < 0.5);
    let mut next = vec![0usize; tracks.len()];
    let mut starts: Vec<(f64, usize)> = tracks
        .iter()
        .enumerate()
        .flat_map(|(i, t)| t.spans.iter().map(move |s| (s[0], i)))
        .collect();
    starts.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    let mut coming = 0;
    // Tracks drawn here, by their place across, with their chain.
    let mut here: BTreeMap<usize, usize> = BTreeMap::new();
    let mut shared: HashMap<(usize, usize), f64> = HashMap::new();
    let mut known: HashMap<Vec<(usize, usize)>, Vec<Pair>> = HashMap::new();
    let mut open: BTreeMap<(usize, usize), Strip> = BTreeMap::new();
    let mut out = Vec::new();
    for w in cuts.windows(2) {
        let (from, to) = (w[0], w[1]);
        let mid = 0.5 * (from + to);
        while let Some(&(_, i)) = starts.get(coming).filter(|s| s.0 <= mid) {
            let t = &tracks[i];
            while next[i] < t.spans.len() && t.spans[next[i]][0] <= mid {
                next[i] += 1;
            }
            here.insert(i, t.chains[next[i] - 1]);
            coming += 1;
        }
        here.retain(|&i, _| tracks[i].spans[next[i] - 1][1] >= mid);
        *work = work.saturating_add(here.len() + 1);
        let too_much = || {
            CoreError::InvalidParameter(
                "the plan has too many lines side by side to find walls among them; choose the layers with the walls in `wall_layers`".into(),
            )
        };
        if *work > MOST_WORK {
            return Err(too_much());
        }
        let all: Vec<(usize, usize)> = here.iter().map(|(i, c)| (*i, *c)).collect();
        let mut found: Vec<Pair> = Vec::new();
        for stack in all
            .chunk_by(|a, b| tracks[b.0].v - tracks[a.0].v <= spec.max_thickness + spec.tolerance)
        {
            if stack.len() < 2 {
                continue;
            }
            // Where areas are filled the answer depends on the place, elsewhere only on the lines.
            let filled: Vec<bool> = if plan.fills.is_empty() {
                Vec::new()
            } else {
                stack
                    .windows(2)
                    .map(|p| {
                        plan.is_filled(
                            group
                                .frame
                                .point(mid, 0.5 * (tracks[p[0].0].v + tracks[p[1].0].v)),
                        )
                    })
                    .collect()
            };
            let cost = 4usize
                .saturating_mul(stack.len())
                .saturating_mul(stack.len());
            if filled.iter().any(|f| *f) {
                *work = work.saturating_add(cost);
                if *work > MOST_WORK {
                    return Err(too_much());
                }
                found.extend(divide(stack, tracks, &filled, spec, &mut shared));
            } else if let Some(k) = known.get(stack) {
                found.extend(k);
            } else {
                *work = work.saturating_add(cost);
                if *work > MOST_WORK {
                    return Err(too_much());
                }
                let k = divide(stack, tracks, &[], spec, &mut shared);
                found.extend(&k);
                known.insert(stack.to_vec(), k);
            }
        }
        let mut goes_on = BTreeMap::new();
        for (a, b, layered, hollow) in found {
            let strip = match open.remove(&(a, b)) {
                Some(mut s) => {
                    s.u[1] = to;
                    s.layered |= layered;
                    s.hollow = s.hollow.or(hollow);
                    s
                }
                None => Strip {
                    tracks: [a, b],
                    u: [from, to],
                    layered,
                    hollow,
                },
            };
            goes_on.insert((a, b), strip);
        }
        out.extend(std::mem::replace(&mut open, goes_on).into_values());
    }
    out.extend(open.into_values());
    out.retain(|s| s.u[1] - s.u[0] > 1.0);
    out.sort_by(|a, b| a.u[0].total_cmp(&b.u[0]).then(a.tracks.cmp(&b.tracks)));
    Ok(out)
}

/// The walls of one stack of lines: which lines are their faces, whether others lie between those,
/// and whether that could be space between two walls.
fn divide(
    stack: &[(usize, usize)],
    tracks: &[Track],
    filled: &[bool],
    spec: &PlanSpec,
    shared: &mut HashMap<(usize, usize), f64>,
) -> Vec<Pair> {
    let even = evenly_spaced(stack, tracks);
    if even.iter().any(|e| *e) {
        let kept: Vec<((usize, usize), usize)> = stack
            .iter()
            .enumerate()
            .filter(|(i, _)| !even[*i])
            .map(|(i, s)| (*s, i))
            .collect();
        if kept.len() < 2 {
            return Vec::new();
        }
        let mut out = Vec::new();
        for chunk in kept.chunk_by(|a, b| {
            tracks[b.0.0].v - tracks[a.0.0].v <= spec.max_thickness + spec.tolerance
        }) {
            if chunk.len() < 2 {
                continue;
            }
            let sub_stack: Vec<(usize, usize)> = chunk.iter().map(|c| c.0).collect();
            let sub_filled: Vec<bool> = if filled.is_empty() {
                Vec::new()
            } else {
                chunk
                    .windows(2)
                    .map(|w| (w[0].1..w[1].1).all(|m| filled[m]))
                    .collect()
            };
            out.extend(divide(&sub_stack, tracks, &sub_filled, spec, shared));
        }
        return out;
    }
    let n = stack.len();
    let v = |i: usize| tracks[stack[i].0].v;
    let can = |i: usize, j: usize| {
        let t = v(j) - v(i);
        t >= spec.min_thickness - 1e-6 && t <= spec.max_thickness + spec.tolerance
    };
    let mut side_by_side = |i: usize, j: usize| {
        let ((a, c), (b, d)) = (stack[i], stack[j]);
        *shared
            .entry((c, d))
            .or_insert_with(|| beside(&tracks[a], c, &tracks[b], d))
    };
    // How long each line runs beside the partner it is longest beside.
    let mut longest = vec![0.0f64; n];
    let mut length = vec![0.0; n * n];
    for i in 0..n {
        for j in i + 1..n {
            if can(i, j) {
                let l = side_by_side(i, j);
                length[i * n + j] = l;
                longest[i] = longest[i].max(l);
                longest[j] = longest[j].max(l);
            }
        }
    }
    let block = |i: usize, j: usize| -> f64 {
        let inner = (j - i - 1) as f64;
        let share = length[i * n + j] / longest[i].max(longest[j]).max(1e-9);
        let mut cost = 0.1 + 0.15 * inner + (1.0 - share);
        if j > i + 1 && (i..j).any(|k| v(k + 1) - v(k) > NARROW) {
            cost += 0.3;
        }
        if !filled.is_empty() {
            let yes = filled[i..j].iter().filter(|f| **f).count();
            cost += if yes == 0 { 0.6 } else { -0.5 };
            // A layer on the outside that isn't filled when others are.
            if yes > 0 && yes < j - i && (!filled[i] || !filled[j - 1]) {
                cost += 0.4;
            }
        }
        cost
    };
    let between = |i: usize| {
        let mut cost = if v(i + 1) - v(i) <= NARROW { 0.3 } else { 0.0 };
        if filled.get(i).copied().unwrap_or(false) {
            cost += 1.0;
        }
        cost
    };
    const NEVER: f64 = f64::INFINITY;
    // Least cost of the lines before `k`: whatever the last is, and with a wall that ends there.
    let mut any = vec![0.0; n + 1];
    let mut ends: Vec<(f64, usize)> = vec![(NEVER, 0); n];
    for k in 0..n {
        for i in 0..k {
            if !can(i, k) {
                continue;
            }
            let after_line = if i == 0 { 0.0 } else { any[i - 1] + LINE_LEFT };
            let after_wall = if i == 0 {
                NEVER
            } else {
                ends[i - 1].0 + between(i - 1)
            };
            let cost = block(i, k) + after_line.min(after_wall);
            if cost < ends[k].0 - 1e-12 {
                ends[k] = (cost, i);
            }
        }
        any[k + 1] = (any[k] + LINE_LEFT).min(ends[k].0);
    }
    let mut out = Vec::new();
    let mut k = n;
    // What the line before `k` has to be: the end of a wall, or left over.
    let mut last: Option<bool> = None;
    while k > 0 {
        let is_end = last
            .take()
            .unwrap_or(ends[k - 1].0 <= any[k - 1] + LINE_LEFT);
        if !is_end {
            k -= 1;
            continue;
        }
        let (i, j) = (ends[k - 1].1, k - 1);
        let widest = (i..j).map(|m| v(m + 1) - v(m)).fold(0.0, f64::max);
        let two = j - i == 3
            && widest >= 120.0
            && widest == v(i + 2) - v(i + 1)
            && can(i, i + 1)
            && can(i + 2, j);
        out.push((
            stack[i].0,
            stack[j].0,
            j > i + 1,
            (two && filled.is_empty()).then_some(widest),
        ));
        if i > 0 {
            last = Some(ends[i - 1].0 + between(i - 1) < any[i - 1] + LINE_LEFT);
        }
        k = i;
    }
    out.reverse();
    out
}

/// Lines with the same space between them, five or more: steps of a stair, tiles, hatching.
fn evenly_spaced(stack: &[(usize, usize)], tracks: &[Track]) -> Vec<bool> {
    let mut out = vec![false; stack.len()];
    let gap = |i: usize| tracks[stack[i + 1].0].v - tracks[stack[i].0].v;
    let mut first = 0;
    for i in 1..stack.len() {
        let same =
            i + 1 < stack.len() && (gap(i) - gap(first)).abs() <= (0.03 * gap(first)).max(1.0);
        if !same {
            if i - first >= 4 {
                out[first..=i].iter_mut().for_each(|e| *e = true);
            }
            first = i;
        }
    }
    out
}
