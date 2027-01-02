//! Walls from end to end: stretches between the same two faces joined across the gaps of doors,
//! windows and the walls that meet them, and what stands in each gap.

use std::collections::BTreeSet;

use glam::DVec2;

use super::gather::{Bow, Hint, Line, Plan};
use super::strips::{Frame, Group, Strip};
use super::{PlainGaps, PlanSpec};

/// Gaps narrower than this, in mm, are no doors.
const MIN_OPENING: f64 = 400.0;
/// Windows may be this long, in mm.
const MAX_WINDOW: f64 = 12_000.0;
/// Garage doors and folding walls, known by name, may be this wide, in mm.
const MAX_GATE: f64 = 7000.0;
/// The furthest a wall may be across a room, in mm.
const INDOORS: f64 = 15_000.0;
/// A door leaf without an arc is no wider than this, in mm.
const MAX_LEAF: f64 = 1400.0;
/// Where a wall stops at most this short of another, in mm, the gap is an opening though nothing is drawn
/// in it.
const PLAIN_AT_END: f64 = 1200.0;
/// How far a hinge may stand off the wall's faces, in mm.
const HINGE_OFF: f64 = 150.0;

/// How it is known what stands in an opening.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Said {
    Swing,
    /// A door leaf without its arc.
    Leaf,
    /// Lines along the wall, as windows have them.
    Lines,
    /// The name of the layer or block.
    Name,
    /// Nothing is drawn in the gap.
    Nothing,
    /// The one who corrected the plan.
    Hand,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum What {
    Door,
    Doors,
    Window,
    Window2,
    Window3,
    Passage,
}

/// An opening in a wall.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Hole {
    pub u: [f64; 2],
    pub what: What,
    /// Whether a door opens to the left of the wall, and has its hinges at the lower end.
    pub left: bool,
    pub hinge_low: bool,
    pub said: Said,
    pub note: Option<String>,
}

impl Hole {
    pub fn new(u: [f64; 2], what: What, said: Said) -> Self {
        Self {
            u,
            what,
            left: true,
            hinge_low: true,
            said,
            note: None,
        }
    }

    fn with_note(self, note: impl Into<String>) -> Self {
        Self {
            note: Some(note.into()),
            ..self
        }
    }
}

/// A wall between two faces, from end to end.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Run {
    pub group: usize,
    pub v: [f64; 2],
    pub u: [f64; 2],
    /// How far each face (right, left) is drawn at the lower and at the upper end.
    pub drawn: [[f64; 2]; 2],
    pub holes: Vec<Hole>,
    /// Length of its strips, without the gaps.
    pub solid: f64,
    /// Whether each face is drawn.
    pub known: [bool; 2],
    pub layered: bool,
    pub hollow: Option<f64>,
    /// Gaps that were closed though nothing in the drawing does so, and why they are worth a look.
    pub closed: Vec<([f64; 2], String)>,
}

impl Run {
    pub fn thickness(&self) -> f64 {
        self.v[1] - self.v[0]
    }

    pub fn middle(&self) -> f64 {
        0.5 * (self.v[0] + self.v[1])
    }

    pub fn length(&self, frame: &Frame) -> f64 {
        (self.u[1] - self.u[0]) * frame.stretch(self.middle())
    }
}

/// A quarter circle, or a part of one, as a door's leaf draws it.
#[derive(Debug, Clone, Copy)]
pub(super) struct Swing {
    pub bow: Bow,
    pub used: bool,
}

/// Where a swing stands on a wall.
#[derive(Debug, Clone, Copy)]
pub(super) struct Hung {
    u: [f64; 2],
    left: bool,
    hinge_low: bool,
}

pub(super) fn swings(plan: &Plan) -> Vec<Swing> {
    let mut out: Vec<Swing> = Vec::new();
    for b in plan.bows.iter().filter(|b| b.could_be_door()) {
        // Drawn twice, as two lines of one leaf or in two layers.
        let again = |s: &Swing| {
            s.bow.center.distance(b.center) < 60.0
                && (s.bow.radius - b.radius).abs() < 60.0
                && s.bow.ends()[0].distance(b.ends()[0]) < 100.0
        };
        if !out.iter().rev().take(200).any(again) {
            out.push(Swing {
                bow: *b,
                used: false,
            });
        }
    }
    out
}

impl Swing {
    /// Whether it hangs in a wall between two faces, one end of its arc along the wall.
    fn hung(&self, frame: &Frame, v: [f64; 2]) -> Option<Hung> {
        let (b, h) = (&self.bow, frame.place(self.bow.center));
        if h.y < v[0] - HINGE_OFF || h.y > v[1] + HINGE_OFF {
            return None;
        }
        let ends = b.ends().map(|p| frame.place(p) - h);
        (0..2).find_map(|k| {
            let (shut, open) = (ends[k], ends[1 - k]);
            let fits = shut.y.abs() <= 0.12 * b.radius && open.y.abs() >= 0.35 * b.radius;
            fits.then(|| Hung {
                u: [h.x.min(h.x + shut.x), h.x.max(h.x + shut.x)],
                left: open.y > 0.0,
                hinge_low: shut.x > 0.0,
            })
        })
    }
}

/// A line seen from a wall: along it and across.
struct Seen {
    a: DVec2,
    b: DVec2,
    hint: Hint,
    wall: bool,
}

impl Seen {
    fn along(&self) -> bool {
        (self.a.y - self.b.y).abs() <= 0.03 * (self.b.x - self.a.x) + 1.0
    }

    fn across(&self) -> bool {
        (self.b.x - self.a.x).abs() <= 0.03 * (self.a.y - self.b.y).abs() + 1.0
    }
}

/// The lines that reach into a stretch of a wall, from their lower end on.
fn seen(plan: &Plan, frame: &Frame, u: [f64; 2], v: [f64; 2]) -> Vec<Seen> {
    let corners = [(0, 0), (1, 0), (1, 1), (0, 1)].map(|(i, j)| frame.point(u[i], v[j]));
    let inf = DVec2::splat(f64::INFINITY);
    let (lo, hi) = corners
        .iter()
        .fold((inf, -inf), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
    let turned = |l: &Line| {
        let (a, b) = (frame.place(l.a), frame.place(l.b));
        let (a, b) = if a.x <= b.x { (a, b) } else { (b, a) };
        let reaches = b.x >= u[0] && a.x <= u[1] && a.y.max(b.y) >= v[0] && a.y.min(b.y) <= v[1];
        reaches.then_some(Seen {
            a,
            b,
            hint: l.hint,
            wall: l.wall,
        })
    };
    plan.near_lines
        .within(lo, hi)
        .into_iter()
        .filter_map(|i| turned(&plan.lines[i as usize]))
        .collect()
}

/// Length of the union of stretches.
fn covered(mut all: Vec<[f64; 2]>) -> f64 {
    all.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let (mut sum, mut to) = (0.0, f64::NEG_INFINITY);
    for [a, b] in all {
        sum += (b - a.max(to)).max(0.0);
        to = to.max(b);
    }
    sum
}

fn cut(s: [f64; 2], to: [f64; 2]) -> Option<[f64; 2]> {
    let c = [s[0].max(to[0]), s[1].min(to[1])];
    (c[1] > c[0]).then_some(c)
}

/// What is in a gap of a wall.
enum Gap {
    /// The wall runs through it; with a word when that is worth a look.
    Closed(Option<String>),
    Holes(Vec<Hole>),
    /// It parts two walls.
    Parts,
}

/// Which ends of a gap a wall across begins at: `outside` faces that run on past this one.
struct Edge {
    outside: bool,
    column: bool,
}

pub(super) struct Finder<'a> {
    pub plan: &'a Plan,
    pub spec: &'a PlanSpec,
    pub swings: Vec<Swing>,
}

impl Finder<'_> {
    /// The runs of one group's strips, whose faces lie at `faces`.
    pub fn runs(
        &mut self,
        index: usize,
        group: &Group,
        strips: &[Strip],
        faces: &[[f64; 2]],
    ) -> Vec<Run> {
        let tol = self.spec.tolerance;
        let length = |i: usize| strips[i].u[1] - strips[i].u[0];
        let mut order: Vec<usize> = (0..strips.len()).collect();
        order.sort_by(|&i, &j| length(j).total_cmp(&length(i)).then(i.cmp(&j)));
        let mut used = vec![false; strips.len()];
        let mut runs = Vec::new();
        for &seed in &order {
            if used[seed] {
                continue;
            }
            used[seed] = true;
            let v = faces[seed];
            let same = |k: usize| {
                (faces[k][0] - v[0]).abs() <= 2.0 * tol && (faces[k][1] - v[1]).abs() <= 2.0 * tol
            };
            let within = |k: usize| faces[k][0] >= v[0] - tol && faces[k][1] <= v[1] + tol;
            let mut run = Run {
                group: index,
                v,
                u: strips[seed].u,
                drawn: [[0.0; 2]; 2],
                holes: Vec::new(),
                solid: length(seed),
                known: v.map(|f| {
                    strips[seed]
                        .tracks
                        .iter()
                        .any(|&t| (group.tracks[t].v - f).abs() < 1e-9)
                }),
                layered: strips[seed].layered,
                hollow: strips[seed].hollow,
                closed: Vec::new(),
            };
            let mut last = [seed, seed];
            for end in 0..2 {
                loop {
                    let from = run.u[end];
                    // The next stretch of the same wall that way, and what lies between.
                    let ahead = |k: usize| {
                        if end == 1 {
                            strips[k].u[0] - from
                        } else {
                            from - strips[k].u[1]
                        }
                    };
                    let mut next: Option<usize> = None;
                    let mut inside: Vec<usize> = Vec::new();
                    let range: Box<dyn Iterator<Item = usize>> = if end == 1 {
                        let first = strips.partition_point(|s| s.u[0] < from - 1.0);
                        Box::new((first..strips.len()).take_while(|&k| ahead(k) <= MAX_WINDOW))
                    } else {
                        let first = strips.partition_point(|s| s.u[0] < from);
                        Box::new((0..first).rev())
                    };
                    let mut blocked = f64::INFINITY;
                    for k in range {
                        let gap = ahead(k);
                        if used[k] || gap < -1.0 || gap > MAX_WINDOW {
                            continue;
                        }
                        if same(k) {
                            if next.is_none_or(|n| gap < ahead(n)) {
                                next = Some(k);
                            }
                        } else if within(k) {
                            inside.push(k);
                        } else if faces[k][0] < v[1] - tol && faces[k][1] > v[0] + tol {
                            blocked = blocked.min(gap);
                        }
                    }
                    let Some(k) = next.filter(|&k| ahead(k) <= blocked) else {
                        break;
                    };
                    let gap = if end == 1 {
                        [from, strips[k].u[0]]
                    } else {
                        [strips[k].u[1], from]
                    };
                    // Another wall in the gap, a little to one side: these two are no more of it.
                    let taken = |(i, s): (usize, &Strip)| {
                        let beside = faces[i][1].min(v[1]) - faces[i][0].max(v[0]) > 2.0 * tol;
                        let long = cut(s.u, gap).map_or(0.0, |c| c[1] - c[0]);
                        beside && !same(i) && !within(i) && long > 0.5 * (gap[1] - gap[0])
                    };
                    if gap[1] - gap[0] > MIN_OPENING && strips.iter().enumerate().any(taken) {
                        break;
                    }
                    inside.retain(|&i| {
                        strips[i].u[0] >= gap[0] - 1.0 && strips[i].u[1] <= gap[1] + 1.0
                    });
                    let found = if gap[1] - gap[0] <= 1.0 {
                        Gap::Closed(None)
                    } else {
                        let goes_on = [0, 1].map(|f| {
                            let t = &group.tracks[strips[seed].tracks[f]];
                            t.drawn(gap[0], gap[1]) >= 0.9 * (gap[1] - gap[0])
                        });
                        self.gap(&group.frame, v, gap, goes_on, &inside, strips, faces)
                    };
                    match found {
                        Gap::Parts => break,
                        Gap::Closed(note) => run.closed.extend(note.map(|n| (gap, n))),
                        Gap::Holes(h) => run.holes.extend(h),
                    }
                    inside.into_iter().for_each(|i| used[i] = true);
                    used[k] = true;
                    run.u[end] = if end == 1 {
                        run.u[1].max(strips[k].u[1])
                    } else {
                        run.u[0].min(strips[k].u[0])
                    };
                    run.solid += length(k);
                    run.layered |= strips[k].layered;
                    run.hollow = run.hollow.or(strips[k].hollow);
                    last[end] = k;
                }
            }
            for end in 0..2 {
                for face in 0..2 {
                    let t = &group.tracks[strips[last[end]].tracks[face]];
                    run.drawn[end][face] =
                        t.span_at(run.u[end], 1.0).map_or(run.u[end], |s| s[end]);
                }
            }
            run.holes.sort_by(|a, b| a.u[0].total_cmp(&b.u[0]));
            runs.push(run);
        }
        runs
    }

    /// Swings that hang in a gap of a wall.
    fn hung_in(&self, frame: &Frame, v: [f64; 2], gap: [f64; 2]) -> Vec<(usize, Hung)> {
        let fits = |h: &Hung| {
            let shared = cut(h.u, gap).map_or(0.0, |c| c[1] - c[0]);
            shared >= 0.7 * (h.u[1] - h.u[0])
        };
        let hung = |(i, s): (usize, &Swing)| s.hung(frame, v).filter(fits).map(|h| (i, h));
        self.swings
            .iter()
            .enumerate()
            .filter(|(_, s)| !s.used)
            .filter_map(hung)
            .collect()
    }

    /// Whether lines of walls leave from an end of a gap to the outside, or bound something
    /// thicker than the wall that stands in it.
    fn edge(&self, seen: &[Seen], v: [f64; 2], at: f64) -> Edge {
        let near = self.spec.tolerance.max(2.0) + 1.0;
        let t = v[1] - v[0];
        let mut edge = Edge {
            outside: false,
            column: false,
        };
        for l in seen
            .iter()
            .filter(|l| l.wall && l.across() && (0.5 * (l.a.x + l.b.x) - at).abs() <= near)
        {
            let (lo, hi) = (l.a.y.min(l.b.y), l.a.y.max(l.b.y));
            // Touching the wall, not something further off in the same line.
            if hi < v[0] - near || lo > v[1] + near {
                continue;
            }
            let past = (v[0] - lo).max(hi - v[1]);
            edge.outside |= past > 150.0f64.max(0.5 * t);
            edge.column |= lo < v[0] - near && hi > v[1] + near
                || past > near && past <= 150.0f64.max(0.5 * t);
        }
        edge
    }

    #[allow(clippy::too_many_arguments)]
    fn gap(
        &mut self,
        frame: &Frame,
        v: [f64; 2],
        gap: [f64; 2],
        goes_on: [bool; 2],
        inside: &[usize],
        strips: &[Strip],
        faces: &[[f64; 2]],
    ) -> Gap {
        let (width, t) = (gap[1] - gap[0], v[1] - v[0]);
        if frame.is_round() {
            let width = width * frame.stretch(0.5 * (v[0] + v[1]));
            return if width <= self.spec.max_thickness {
                Gap::Closed(None)
            } else {
                Gap::Parts
            };
        }
        let around = seen(
            self.plan,
            frame,
            [gap[0] - 200.0, gap[1] + 200.0],
            [v[0] - 400.0, v[1] + 400.0],
        );
        let edges = gap.map(|at| self.edge(&around, v, at));
        // Where another wall meets this one its faces are open for as long as that one is thick.
        let crossing = width <= self.spec.max_thickness + 2.0 * self.spec.tolerance;
        let outside = edges.iter().any(|e| e.outside);
        if crossing && (goes_on.contains(&true) || edges.iter().all(|e| e.outside)) {
            return Gap::Closed(None);
        }
        if outside && width > MIN_OPENING {
            return Gap::Parts;
        }
        let hung = self.hung_in(frame, v, gap);
        if !hung.is_empty() {
            return Gap::Holes(self.doors(&around, gap, &hung));
        }
        if width < MIN_OPENING {
            let lines = around.iter().any(|l| {
                l.hint.window
                    && l.along()
                    && cut([l.a.x, l.b.x], gap).is_some_and(|c| c[1] - c[0] > 0.8 * width)
            });
            return if lines {
                Gap::Holes(vec![Hole::new(gap, What::Window, Said::Lines)])
            } else if outside {
                Gap::Closed(None)
            } else {
                Gap::Closed((width > 20.0).then(|| {
                    format!("a gap of {width:.0} mm in the wall, too narrow for a door, was closed")
                }))
            };
        }
        if self
            .plan
            .is_filled(frame.point(0.5 * (gap[0] + gap[1]), 0.5 * (v[0] + v[1])))
        {
            return Gap::Closed(None);
        }
        // Something thicker than the wall in place of it, no wider than walls are: a column.
        if edges.iter().all(|e| e.column) && width <= 2.0 * self.spec.max_thickness {
            return Gap::Closed(Some(format!(
                "a column or pier {width:.0} mm wide stands in the wall; the wall was drawn through it, and the column itself was not made"
            )));
        }
        match self.unhung(&around, gap, v) {
            Some(hole) => {
                // A thinner wall along one face, as behind a radiator, has the same lines.
                let thin = inside.iter().any(|&k| {
                    let at_face = (faces[k][0] - v[0]).abs() <= self.spec.tolerance
                        || (faces[k][1] - v[1]).abs() <= self.spec.tolerance;
                    at_face
                        && strips[k].u[1] - strips[k].u[0] >= 0.9 * width
                        && faces[k][1] - faces[k][0] < 0.8 * t
                });
                let named = around.iter().any(|l| l.hint.window && l.along());
                let hole = if hole.what == What::Window && thin && !named {
                    hole.with_note("lines along one face of the wall: taken as a window, but it could be a niche")
                } else {
                    hole
                };
                let most = match (hole.what, hole.said) {
                    (What::Window, _) => MAX_WINDOW,
                    (_, Said::Name) => MAX_GATE,
                    _ => self.spec.max_opening,
                };
                if width <= most {
                    Gap::Holes(vec![hole])
                } else {
                    Gap::Parts
                }
            }
            None if width > self.spec.max_opening => Gap::Parts,
            None if goes_on.contains(&true) => Gap::Closed(Some(format!(
                "only one face of the wall is drawn over {width:.0} mm; it was taken to run on"
            ))),
            None => match self.spec.plain_gaps {
                PlainGaps::Opening => {
                    Gap::Holes(vec![Hole::new(gap, What::Passage, Said::Nothing)])
                }
                PlainGaps::Wall => Gap::Closed(Some(format!(
                    "a gap of {width:.0} mm with nothing drawn in it was closed, as `plain_gaps` says"
                ))),
                PlainGaps::Open => Gap::Parts,
            },
        }
    }

    /// A door by its leaf, a window by its lines, or what names say, for a gap no swing hangs in.
    fn unhung(&self, around: &[Seen], gap: [f64; 2], v: [f64; 2]) -> Option<Hole> {
        let (width, t) = (gap[1] - gap[0], v[1] - v[0]);
        let pad = self.spec.tolerance;
        // Lines along the wall over the whole gap, by how far across they lie.
        let mut rows: Vec<(f64, [f64; 2], Hint)> = Vec::new();
        for l in around.iter().filter(|l| l.along()) {
            let y = 0.5 * (l.a.y + l.b.y);
            if y >= v[0] - pad
                && y <= v[1] + pad
                && let Some(c) = cut([l.a.x, l.b.x], gap)
            {
                rows.push((y, c, l.hint));
            }
        }
        rows.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut full = Vec::new();
        for row in rows.chunk_by(|a, b| b.0 - a.0 <= 1.0) {
            if covered(row.iter().map(|r| r.1).collect()) >= 0.7 * width {
                full.push((
                    row[0].0,
                    row.iter().any(|r| r.2.window && !r.2.door),
                    row.iter().any(|r| r.2.door && !r.2.window),
                ));
            }
        }
        // What is named as a door or window counts where it takes up most of the gap.
        let named = |f: fn(&Hint) -> bool| {
            let of = around.iter().filter(|l| {
                f(&l.hint) && l.a.y.max(l.b.y) >= v[0] - pad && l.a.y.min(l.b.y) <= v[1] + pad
            });
            covered(of.filter_map(|l| cut([l.a.x, l.b.x], gap)).collect()) >= 0.5 * width
        };
        let door_only = full.iter().any(|r| r.2) && !full.iter().any(|r| r.1);
        let (window, door) = (named(|h| h.window), named(|h| h.door));
        let inside = |y: f64| y > v[0] + pad.max(0.05 * t) && y < v[1] - pad.max(0.05 * t);
        let within = full.iter().filter(|r| inside(r.0)).count();
        // Panes that slide past each other, each over a part of the gap.
        let panes: Vec<[f64; 2]> = rows
            .iter()
            .filter(|r| inside(r.0) && r.1[1] - r.1[0] >= 0.25 * width)
            .map(|r| r.1)
            .collect();
        let slides = panes.len() >= 2 && covered(panes) >= 0.9 * width;
        // A leaf: a line as long as the gap is wide, from one of its corners to one side; or two of
        // them, half as long.
        let empty = full.is_empty() && !slides;
        let leaves = |share: f64| {
            let long = share * width;
            // Without a name it can be the side of a cupboard, so nothing else may stand in the gap.
            let is_leaf = move |l: &&Seen| {
                long <= MAX_LEAF && (l.hint.door || share == 1.0 && !l.wall && empty)
            };
            around.iter().filter(is_leaf).filter_map(move |l| {
                let d = l.b - l.a;
                if d.length() < 0.75 * long
                    || d.length() > 1.05 * long
                    || d.y.abs() < 0.35 * d.length()
                {
                    return None;
                }
                [(l.a, l.b), (l.b, l.a)].into_iter().find_map(|(h, tip)| {
                    let low = (h.x - gap[0]).abs() <= 120.0;
                    let at_end = low || (h.x - gap[1]).abs() <= 120.0;
                    let at_wall = h.y >= v[0] - HINGE_OFF && h.y <= v[1] + HINGE_OFF;
                    let out = tip.y > v[1] + 0.3 * long || tip.y < v[0] - 0.3 * long;
                    (at_end && at_wall && out).then_some((low, tip.y > h.y))
                })
            })
        };
        if let Some((hinge_low, left)) = leaves(1.0).next() {
            return Some(Hole {
                left,
                hinge_low,
                ..Hole::new(gap, What::Door, Said::Leaf)
            });
        }
        let halves: Vec<(bool, bool)> = leaves(0.5).collect();
        if let Some(&(_, left)) = halves.iter().find(|h| halves.contains(&(!h.0, h.1))) {
            return Some(Hole {
                left,
                ..Hole::new(gap, What::Doors, Said::Leaf)
            });
        }
        if door_only || door && !window && !full.iter().any(|r| r.1) {
            let hole = Hole::new(gap, What::Passage, Said::Name);
            return Some(hole.with_note("named as a door, but no swing is drawn (a sliding or folding door?): an empty opening was made"));
        }
        if within > 0 || slides || window && !full.is_empty() {
            return Some(Hole::new(gap, What::Window, Said::Lines));
        }
        if window {
            return Some(Hole::new(gap, What::Window, Said::Name));
        }
        // Lines at the faces only are an edge overhead or on the floor.
        (full.len() >= 2 || full.len() == 1 && !door)
            .then(|| Hole::new(gap, What::Passage, Said::Lines))
    }

    /// The door or doors that hang in a gap.
    fn doors(&mut self, around: &[Seen], gap: [f64; 2], hung: &[(usize, Hung)]) -> Vec<Hole> {
        hung.iter().for_each(|(i, _)| self.swings[*i].used = true);
        let width = gap[1] - gap[0];
        let first = hung[0].1;
        let door = |u: [f64; 2], h: Hung| Hole {
            left: h.left,
            hinge_low: h.hinge_low,
            ..Hole::new(u, What::Door, Said::Swing)
        };
        let leaf = |h: &Hung| h.u[1] - h.u[0];
        match hung {
            [_] => {
                let rest = width - leaf(&first);
                if rest <= 250.0f64.max(0.25 * leaf(&first)) {
                    return vec![door(gap, first)];
                }
                // More than the leaf fills: something beside the door.
                let snap = |at: f64, to: f64| if (at - to).abs() <= 150.0 { to } else { at };
                let u = [
                    snap(first.u[0].max(gap[0]), gap[0]),
                    snap(first.u[1].min(gap[1]), gap[1]),
                ];
                let beside = [[gap[0], u[0]], [u[1], gap[1]]]
                    .into_iter()
                    .filter(|s| s[1] - s[0] > 1.0);
                let mut out = vec![door(u, first)];
                for s in beside {
                    let lines = around.iter().any(|l| {
                        l.along()
                            && cut([l.a.x, l.b.x], s)
                                .is_some_and(|c| c[1] - c[0] > 0.7 * (s[1] - s[0]))
                    });
                    let what = if lines { What::Window } else { What::Passage };
                    out.push(
                        Hole::new(s, what, if lines { Said::Lines } else { Said::Nothing })
                            .with_note(format!(
                                "{:.0} mm of the gap beside a door leaf of {:.0} mm: taken as {}",
                                s[1] - s[0],
                                leaf(&first),
                                if lines {
                                    "a window"
                                } else {
                                    "an empty opening"
                                }
                            )),
                    );
                }
                out
            }
            [(_, a), (_, b)] if a.hinge_low != b.hinge_low => {
                let both = Hole {
                    what: What::Doors,
                    ..door(gap, first)
                };
                let sum = leaf(a) + leaf(b);
                if a.left != b.left {
                    vec![both.with_note(
                        "two leaves that open to different sides: both were made to open to one",
                    )]
                } else if (width - sum).abs() > 250.0f64.max(0.2 * sum) && cut(a.u, b.u).is_none() {
                    vec![both.with_note(format!(
                        "a gap of {width:.0} mm for two leaves of {sum:.0} mm together"
                    ))]
                } else {
                    vec![both]
                }
            }
            [(_, a), (_, b)] if a.left != b.left && (a.u[0] - b.u[0]).abs() < 100.0 => {
                vec![
                    door(gap, first)
                        .with_note("the door swings to both sides: it was made to open to one"),
                ]
            }
            _ => {
                // One after the other along the wall.
                let mut all: Vec<Hung> = hung.iter().map(|h| h.1).collect();
                all.sort_by(|a, b| a.u[0].total_cmp(&b.u[0]));
                let apart = all.windows(2).all(|w| w[1].u[0] >= w[0].u[1] - 50.0);
                if !apart {
                    return vec![door(gap, first).with_note(format!(
                        "{} swings are drawn in one gap: one door was made",
                        hung.len()
                    ))];
                }
                (0..all.len())
                    .map(|i| {
                        let from = if i == 0 {
                            gap[0]
                        } else {
                            0.5 * (all[i - 1].u[1] + all[i].u[0])
                        };
                        let to = if i + 1 == all.len() {
                            gap[1]
                        } else {
                            0.5 * (all[i].u[1] + all[i + 1].u[0])
                        };
                        door([from, to], all[i])
                    })
                    .collect()
            }
        }
    }

    /// Doors and windows in a wall whose faces are drawn right through them.
    pub fn openings_in(&mut self, frame: &Frame, run: &mut Run) {
        if frame.is_round() || run.length(frame) < 200.0 {
            return;
        }
        let (v, t) = (run.v, run.thickness());
        let around = seen(self.plan, frame, run.u, [v[0] - 150.0, v[1] + 150.0]);
        let near = self.spec.tolerance.max(2.0);
        let free = |u: [f64; 2], holes: &[Hole]| {
            holes
                .iter()
                .all(|h| cut(h.u, u).is_none_or(|c| c[1] - c[0] < 1.0))
        };
        // Lines from face to face.
        let mut jambs: Vec<f64> = around
            .iter()
            .filter(|l| l.across())
            .filter(|l| {
                let (lo, hi) = (l.a.y.min(l.b.y), l.a.y.max(l.b.y));
                hi.min(v[1]) - lo.max(v[0]) >= 0.8 * t && lo >= v[0] - 150.0 && hi <= v[1] + 150.0
            })
            .map(|l| 0.5 * (l.a.x + l.b.x))
            .filter(|&u| u > run.u[0] - 1.0 && u < run.u[1] + 1.0)
            .collect();
        jambs.sort_by(f64::total_cmp);
        jambs.dedup_by(|a, b| (*a - *b).abs() < 2.0);
        let snap = |at: f64, far: f64| {
            jambs
                .iter()
                .copied()
                .filter(|j| (j - at).abs() <= far)
                .min_by(|a, b| (a - at).abs().total_cmp(&(b - at).abs()))
                .unwrap_or(at)
        };
        for (i, h) in self.hung_in(frame, v, run.u) {
            // Outwards rather than in: the opening is a little wider than its leaf.
            let u = [
                snap(h.u[0] - 25.0, 125.0).min(h.u[0] + 25.0),
                snap(h.u[1] + 25.0, 125.0).max(h.u[1] - 25.0),
            ];
            let at_jambs = u.iter().all(|e| jambs.contains(e));
            let u = if at_jambs {
                u
            } else {
                [0, 1].map(|k| if jambs.contains(&u[k]) { u[k] } else { h.u[k] })
            };
            let Some(u) = cut(u, run.u) else { continue };
            if let Some(other) = run
                .holes
                .iter_mut()
                .find(|o| cut(o.u, u).is_some_and(|c| c[1] - c[0] > 1.0))
            {
                // The second leaf of a double door.
                let meets = (other.u[0] - u[1]).abs() < 100.0 || (other.u[1] - u[0]).abs() < 100.0;
                if other.said == Said::Swing && meets {
                    self.swings[i].used = true;
                    if other.what == What::Door
                        && other.hinge_low != h.hinge_low
                        && other.left == h.left
                        && ((other.u[1] - u[0]).abs() < 100.0 && other.hinge_low
                            || (other.u[0] - u[1]).abs() < 100.0 && !other.hinge_low)
                    {
                        other.what = What::Doors;
                        other.u = [other.u[0].min(u[0]), other.u[1].max(u[1])];
                    }
                }
                continue;
            }
            self.swings[i].used = true;
            let twin = run.holes.iter_mut().find(|o| {
                o.said == Said::Swing
                    && o.what == What::Door
                    && o.hinge_low != h.hinge_low
                    && o.left == h.left
                    && ((o.u[1] - u[0]).abs() < 60.0 && o.hinge_low
                        || (o.u[0] - u[1]).abs() < 60.0 && !o.hinge_low)
            });
            match twin {
                Some(o) => {
                    o.what = What::Doors;
                    o.u = [o.u[0].min(u[0]), o.u[1].max(u[1])];
                }
                None => run.holes.push(Hole {
                    left: h.left,
                    hinge_low: h.hinge_low,
                    ..Hole::new(u, What::Door, Said::Swing)
                }),
            }
        }
        // Lines inside the wall, along it.
        let inner: Vec<(f64, [f64; 2], Hint)> = around
            .iter()
            .filter(|l| l.along())
            .map(|l| (0.5 * (l.a.y + l.b.y), [l.a.x, l.b.x], l.hint))
            .collect();
        // Those named as windows say so wherever they lie.
        let mut named: Vec<[f64; 2]> = inner
            .iter()
            .filter(|r| r.2.window && r.0 > v[0] - near && r.0 < v[1] + near)
            .filter_map(|r| cut(r.1, run.u))
            .collect();
        named.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let mut whole: Vec<[f64; 2]> = Vec::new();
        for s in named {
            match whole.last_mut() {
                Some(w) if s[0] <= w[1] + 5.0 => w[1] = w[1].max(s[1]),
                _ => whole.push(s),
            }
        }
        for w in whole.into_iter().filter(|w| w[1] - w[0] >= 200.0) {
            let u = [snap(w[0], 100.0), snap(w[1], 100.0)];
            if u[1] - u[0] >= 200.0 && free(u, &run.holes) {
                run.holes.push(Hole::new(u, What::Window, Said::Lines));
            }
        }
        // Between two lines across: other lines inside than the rest of the wall has.
        let inner: Vec<(f64, [f64; 2])> = inner
            .into_iter()
            .filter(|r| r.0 > v[0] + near.max(0.04 * t) && r.0 < v[1] - near.max(0.04 * t))
            .map(|r| (r.0, r.1))
            .collect();
        if !inner.is_empty() && jambs.len() >= 2 {
            let mut at = vec![run.u[0]];
            at.extend(
                jambs
                    .iter()
                    .copied()
                    .filter(|j| *j > run.u[0] + 2.0 && *j < run.u[1] - 2.0),
            );
            at.push(run.u[1]);
            let set = |s: [f64; 2]| -> BTreeSet<i64> {
                let mut rows: Vec<(f64, [f64; 2])> = inner
                    .iter()
                    .filter_map(|r| cut(r.1, s).map(|c| (r.0, c)))
                    .collect();
                rows.sort_by(|a, b| a.0.total_cmp(&b.0));
                let full = rows
                    .chunk_by(|a, b| b.0 - a.0 <= 1.0)
                    .filter(|c| covered(c.iter().map(|r| r.1).collect()) >= 0.85 * (s[1] - s[0]));
                full.map(|c| (c[0].0 / 4.0).round() as i64).collect()
            };
            let parts: Vec<([f64; 2], BTreeSet<i64>)> = at
                .windows(2)
                .map(|w| ([w[0], w[1]], set([w[0], w[1]])))
                .collect();
            let alike = |a: &BTreeSet<i64>, b: &BTreeSet<i64>| {
                a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.abs_diff(*y) <= 1)
            };
            let (first, last) = (&parts[0].1, &parts[parts.len() - 1].1);
            let usual = if alike(first, last) {
                first.clone()
            } else {
                let lengths: Vec<f64> = parts
                    .iter()
                    .map(|p| {
                        parts
                            .iter()
                            .filter(|q| alike(&q.1, &p.1))
                            .map(|q| q.0[1] - q.0[0])
                            .sum()
                    })
                    .collect();
                parts
                    .iter()
                    .zip(lengths)
                    .max_by(|a, b| a.1.total_cmp(&b.1))
                    .map(|(p, _)| p.1.clone())
                    .unwrap_or_default()
            };
            if parts.len() > 1 {
                for (u, rows) in &parts {
                    let width = u[1] - u[0];
                    let bounded = u.iter().all(|e| jambs.iter().any(|j| (j - e).abs() < 2.0));
                    if !rows.is_empty()
                        && !alike(rows, &usual)
                        && bounded
                        && (250.0..=MAX_WINDOW).contains(&width)
                        && free(*u, &run.holes)
                    {
                        run.holes.push(Hole::new(*u, What::Window, Said::Lines));
                    }
                }
            }
        }
        run.holes.sort_by(|a, b| a.u[0].total_cmp(&b.u[0]));
    }

    /// Lines along an inner wall that no name calls a window are rather a sliding door.
    pub fn sliding(&self, frame: &Frame, run: &mut Run) {
        let v = run.v;
        let way = frame.point(0.0, 1.0) - frame.point(0.0, 0.0);
        let near = 2.0 * self.spec.tolerance.max(5.0);
        for h in run
            .holes
            .iter_mut()
            .filter(|h| h.what == What::Window && h.note.is_none())
        {
            let named = seen(self.plan, frame, h.u, [v[0] - near, v[1] + near])
                .iter()
                .any(|l| {
                    l.hint.window
                        && !l.hint.door
                        && cut([l.a.x, l.b.x], h.u)
                            .is_some_and(|c| c[1] - c[0] > 0.3 * (h.u[1] - h.u[0]))
                });
            if named {
                continue;
            }
            let faced = |k: &&f64| {
                let u = h.u[0] + *k * (h.u[1] - h.u[0]);
                let hits = |v: f64, way: DVec2| {
                    super::single::hit(self.plan, frame.point(u, v), way, INDOORS).is_some()
                };
                hits(v[1] + near, way) && hits(v[0] - near, -way)
            };
            if [0.15, 0.5, 0.85].iter().filter(faced).count() >= 2 {
                h.what = What::Passage;
                h.note = Some("lines are drawn in it but no swing, in a wall with rooms on both sides: a sliding door or an inner window? An empty opening was made".into());
            }
        }
    }

    /// What stands in the gap between the end of a wall and one across it, when the drawing says so, or
    /// `plain` allows an empty one.
    pub fn at_corner(
        &mut self,
        frame: &Frame,
        v: [f64; 2],
        gap: [f64; 2],
        plain: bool,
    ) -> Option<Vec<Hole>> {
        let around = seen(
            self.plan,
            frame,
            [gap[0] - 200.0, gap[1] + 200.0],
            [v[0] - 400.0, v[1] + 400.0],
        );
        let hung = self.hung_in(frame, v, gap);
        if !hung.is_empty() {
            return Some(self.doors(&around, gap, &hung));
        }
        if gap[1] - gap[0] < MIN_OPENING {
            return None;
        }
        // What is named as a window tells where it ends, and the wall goes on to the corner.
        let named: Vec<[f64; 2]> = around
            .iter()
            .filter(|l| l.along() && l.hint.window && l.a.y >= v[0] - 1.0 && l.a.y <= v[1] + 1.0)
            .filter_map(|l| cut([l.a.x, l.b.x], gap))
            .collect();
        let inf = f64::INFINITY;
        let of = named
            .iter()
            .fold([inf, -inf], |o, u| [o[0].min(u[0]), o[1].max(u[1])]);
        let of = if of[1] - of[0] >= MIN_OPENING && of[1] - of[0] < gap[1] - gap[0] - 100.0 {
            of
        } else {
            gap
        };
        let hole = self.unhung(&around, of, v);
        let allow_plain =
            plain && gap[1] - gap[0] <= PLAIN_AT_END && self.spec.plain_gaps == PlainGaps::Opening;
        if hole.is_none() && allow_plain {
            return Some(vec![Hole::new(gap, What::Passage, Said::Nothing)]);
        }
        hole.filter(|h| h.what != What::Passage || h.said == Said::Name || allow_plain)
            .map(|h| vec![h])
    }
}
