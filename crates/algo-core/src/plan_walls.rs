//! Walls from a floor plan: which lines of a drawing, or of a cut through a scan, are the two faces of
//! a wall, how walls meet, and which gaps in them are doors, windows and passages. What comes out is
//! what `building_walls` takes: a line along the middle of each wall with its thickness, and the
//! place, width and kind of each opening.
//!
//! A plan is a drawing for people, so some of it can't be told. Nothing is dropped or made up
//! without saying so: [`FoundPlan::doubts`] names each place, and [`FoundPlan::left`] holds every
//! line of a wall layer that became no wall.
//!
//! The steps, each in a module of its own: `gather` sorts the drawing by layers and blocks, `strips`
//! pairs lines into stretches of wall, `runs` joins stretches across openings and says what stands in
//! those, `joints` leads the ends of walls to each other, `single` makes walls of which only one face
//! is there, `check` holds the result against the drawing, `fixes` has corrections by hand, and `marks`
//! draws what was found.

mod check;
mod fixes;
mod gather;
mod joints;
mod marks;
mod runs;
mod single;
mod strips;

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;

use glam::DVec2;

use crate::drawing::Drawing;
use crate::error::{CoreError, Result};
use crate::geometry::Polyline;

use check::Checked;
use fixes::{Edit, Fixed, RunKey};
use gather::{Chosen, Plan};
use joints::{Axis, Wall};
use runs::{Finder, Hole, Run, Said, What};
use strips::{Frame, Group};

/// What a gap in a wall becomes when nothing is drawn in it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlainGaps {
    /// An opening in a wall that goes on over it.
    Opening,
    /// Two walls with a space between them.
    Open,
    /// Wall.
    Wall,
}

/// How walls are drawn on a plan.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DrawnAs {
    /// By their two faces.
    Faces,
    /// By one line along their middle.
    Middles,
}

/// How to look for walls. Lengths are in the drawing's millimetres.
#[derive(Debug, Clone, PartialEq)]
pub struct PlanSpec {
    /// Names of layers with walls, `*` for any letters; none to go by the names of the layers.
    pub wall_layers: Vec<String>,
    pub skip_layers: Vec<String>,
    /// The outline of the part of the drawing to look at; none for all of it.
    pub area: Vec<DVec2>,
    pub drawn_as: DrawnAs,
    pub min_thickness: f64,
    pub max_thickness: f64,
    /// The thickness of walls drawn as one line, and of those of which only one face is there; 0 to
    /// leave the latter out.
    pub line_thickness: f64,
    /// Places in rooms, to know which side of a single face is the room.
    pub rooms: Vec<DVec2>,
    /// How far lines may lie from where they should.
    pub tolerance: f64,
    /// The widest gap that is an opening when no window or door is drawn in it.
    pub max_opening: f64,
    pub plain_gaps: PlainGaps,
    /// Corrections, one each, such as `Wall 3: remove`.
    pub fixes: Vec<String>,
}

impl Default for PlanSpec {
    fn default() -> Self {
        Self {
            wall_layers: Vec::new(),
            skip_layers: Vec::new(),
            area: Vec::new(),
            drawn_as: DrawnAs::Faces,
            min_thickness: 50.0,
            max_thickness: 500.0,
            line_thickness: 0.0,
            rooms: Vec::new(),
            tolerance: 5.0,
            max_opening: 2500.0,
            plain_gaps: PlainGaps::Opening,
            fixes: Vec::new(),
        }
    }
}

/// A wall, seen from above.
#[derive(Debug, Clone, PartialEq)]
pub struct PlanWall {
    /// Along its middle; more than two points for a round wall, in short straight pieces.
    pub line: Vec<DVec2>,
    pub thickness: f64,
    pub name: String,
}

/// An opening in a wall.
#[derive(Debug, Clone, PartialEq)]
pub struct PlanOpening {
    /// Its wall, by its place in [`FoundPlan::walls`].
    pub wall: usize,
    /// The middle of it, on the middle of the wall.
    pub at: DVec2,
    pub width: f64,
    /// As `building_walls` takes it: `door_left`, `window`, `opening` and so on.
    pub kind: &'static str,
    /// Whether a door opens to the left of the wall's line.
    pub opens_left: bool,
    pub name: String,
}

/// Something about the plan that can't be told from it.
#[derive(Debug, Clone, PartialEq)]
pub struct Doubt {
    pub at: DVec2,
    pub text: String,
}

/// The walls of a plan.
#[derive(Debug, Clone, PartialEq)]
pub struct FoundPlan {
    pub walls: Vec<PlanWall>,
    pub openings: Vec<PlanOpening>,
    pub doubts: Vec<Doubt>,
    /// Lines on wall layers that became no wall.
    pub left: Vec<[DVec2; 2]>,
    /// The result marked on the plan, to lay over it.
    pub marks: Drawing,
    pub report: Vec<String>,
}

fn bad(text: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(text.into())
}

/// `1200 mm` and `12.3 m`.
fn length_text(mm: f64) -> String {
    if mm >= 10_000.0 {
        format!("{:.1} m", mm * 1e-3)
    } else {
        format!("{mm:.0} mm")
    }
}

fn count(n: usize, one: &str, more: &str) -> String {
    format!("{n} {}", if n == 1 { one } else { more })
}

/// A thickness without the last digits of measured ones.
fn thickness_text(t: f64) -> String {
    let t = (t * 10.0).round() / 10.0;
    format!("{t}")
}

impl PlanSpec {
    fn check(&self) -> Result<()> {
        let sizes = [
            ("min_thickness_mm", self.min_thickness, 1.0),
            ("max_thickness_mm", self.max_thickness, self.min_thickness),
            ("tolerance_mm", self.tolerance, 0.0),
            ("max_opening_mm", self.max_opening, 0.0),
            ("line_thickness_mm", self.line_thickness, 0.0),
        ];
        for (name, v, least) in sizes {
            if !v.is_finite() || v < least {
                return Err(bad(format!("{name} must be at least {least}, got {v}")));
            }
        }
        if self.tolerance > 0.5 * self.min_thickness.max(50.0) {
            return Err(bad(format!(
                "tolerance_mm {} is too much to tell the faces of a wall from each other; use half of `min_thickness_mm` or less",
                self.tolerance
            )));
        }
        if self.drawn_as == DrawnAs::Middles && self.line_thickness < 1.0 {
            return Err(bad(
                "walls drawn as one line have no thickness: give it in `line_thickness_mm`",
            ));
        }
        if !self.rooms.iter().all(|p| p.is_finite()) {
            return Err(bad("`rooms` must have finite coordinates"));
        }
        if !self.area.is_empty()
            && (self.area.len() < 3 || !self.area.iter().all(|p| p.is_finite()))
        {
            return Err(bad("`area` must be a closed curve around the plan"));
        }
        Ok(())
    }
}

/// Find the walls on `drawing`, on `curves` that are all lines of walls, or on both.
pub fn plan_walls(
    drawing: Option<&Drawing>,
    curves: &[Polyline],
    spec: &PlanSpec,
) -> Result<FoundPlan> {
    spec.check()?;
    let plan = Plan::gather(drawing, curves, spec)?;
    if !plan.lines.iter().any(|l| l.wall) && !plan.bows.iter().any(|b| b.wall) {
        return Err(bad(no_lines(drawing, spec)));
    }
    let look = Look::new(&plan, spec)?;
    let mut solved = look.solve(&Fixed::default())?;
    let mut names = Names::new(&solved, &look);
    // Each correction goes by the names that those before it gave.
    let (mut fixed, mut said) = (Fixed::default(), Vec::new());
    for fix in fixes::each(&spec.fixes) {
        fixes::read(fix, &mut fixed, &solved, &names, &look)?;
        solved = look.solve(&fixed)?;
        names = names.and(&solved, &look);
        said.push(format!("corrected: {fix}"));
    }
    look.result(solved, &names, &said)
}

fn no_lines(drawing: Option<&Drawing>, spec: &PlanSpec) -> String {
    let names: Vec<String> = drawing
        .map(|d| d.all_layers().into_iter().map(|l| l.name).collect())
        .unwrap_or_default();
    let list = if names.is_empty() {
        "none".into()
    } else {
        names
            .iter()
            .take(40)
            .cloned()
            .collect::<Vec<_>>()
            .join(", ")
    };
    if spec.wall_layers.is_empty() {
        format!("there are no lines to find walls among; the layers are: {list}")
    } else {
        format!(
            "there are no lines on the layers `wall_layers` names ({}); the layers are: {list}",
            spec.wall_layers.join(", ")
        )
    }
}

/// Everything that stays the same while corrections change.
struct Look<'a> {
    plan: &'a Plan,
    spec: &'a PlanSpec,
    groups: Vec<Group>,
    /// Walls between two faces, then those of one.
    runs: Vec<Run>,
    /// Swings that hang in no wall.
    loose: Vec<DVec2>,
}

/// The walls after corrections.
struct Solved {
    walls: Vec<Wall>,
    /// Runs that became no walls, and why that is worth saying.
    dropped: Vec<(usize, String)>,
    /// Every run left out as standing away from other walls, for `keep` in `fixes`.
    dropped_runs: Vec<usize>,
    checked: Checked,
}

/// A run shorter than this and hardly longer than it is thick is a wall only where it goes on from one.
const SHORT: f64 = 300.0;
/// Where walls and furniture share layers, walls that touch no others have to be this long together.
const LEAST_GROUP: f64 = 10_000.0;

impl<'a> Look<'a> {
    fn new(plan: &'a Plan, spec: &'a PlanSpec) -> Result<Self> {
        let groups = strips::groups(plan, spec);
        let mut finder = Finder {
            plan,
            spec,
            swings: runs::swings(plan),
        };
        let mut work = 0;
        let mut found = Vec::new();
        for (i, g) in groups.iter().enumerate() {
            found.push(match spec.drawn_as {
                DrawnAs::Faces => {
                    let strips = strips::strips(g, plan, spec, &mut work)?;
                    let faces = strips
                        .iter()
                        .map(|s| s.tracks.map(|t| g.tracks[t].v))
                        .collect::<Vec<_>>();
                    (i, strips, faces)
                }
                DrawnAs::Middles => {
                    let (strips, faces) = single::middles(g, spec);
                    (i, strips, faces)
                }
            });
        }
        // Long walls take their doors first.
        let length = |(_, strips, _): &(usize, Vec<strips::Strip>, Vec<[f64; 2]>)| -> f64 {
            strips.iter().map(|s| s.u[1] - s.u[0]).fold(0.0, f64::max)
        };
        let mut order: Vec<usize> = (0..found.len()).collect();
        order.sort_by(|&a, &b| {
            length(&found[b])
                .total_cmp(&length(&found[a]))
                .then(a.cmp(&b))
        });
        let mut all: Vec<Run> = Vec::new();
        for &k in &order {
            let (i, strips, faces) = &found[k];
            all.extend(finder.runs(*i, &groups[*i], strips, faces));
        }
        if spec.drawn_as == DrawnAs::Faces && spec.line_thickness > 0.0 {
            let singles = single::faces(&groups, &all, plan, spec);
            for (i, strips, faces) in &singles {
                all.extend(finder.runs(*i, &groups[*i], strips, faces));
            }
        }
        all.sort_by(|a, b| b.solid.total_cmp(&a.solid));
        let all = without_contained(all, &groups);
        let mut look = Self {
            plan,
            spec,
            groups,
            runs: all,
            loose: Vec::new(),
        };
        // Gaps come before walls drawn right through a door: an open leaf lies along the wall beside it,
        // where its swing fits just as well.
        look.corners(&mut finder);
        for run in &mut look.runs {
            finder.openings_in(&look.groups[run.group].frame, run);
        }
        if spec.drawn_as == DrawnAs::Faces {
            let glazed = single::glazed(&mut look.groups, &look.runs, plan, spec);
            look.runs.extend(glazed);
            look.runs.sort_by(|a, b| b.solid.total_cmp(&a.solid));
            look.runs = without_contained(look.runs, &look.groups);
        }
        for i in 0..look.runs.len() {
            let frame = look.groups[look.runs[i].group].frame;
            finder.sliding(&frame, &mut look.runs[i]);
        }
        look.loose = finder
            .swings
            .iter()
            .filter(|s| {
                !s.used
                    && (s.bow.hint.door
                        || s.bow.radius >= 550.0 && (s.bow.sweep - 0.5 * PI).abs() < 0.1)
            })
            .map(|s| s.bow.center)
            .collect();
        Ok(look)
    }

    fn key(&self, run: usize) -> RunKey {
        let r = &self.runs[run];
        [
            r.group as i64,
            (r.v[0] * 10.0).round() as i64,
            (r.v[1] * 10.0).round() as i64,
            (r.u[0] * 10.0).round() as i64,
        ]
    }

    /// Doors and windows between the end of one wall and the side of another.
    fn corners(&mut self, finder: &mut Finder) {
        let mut walls: Vec<Wall> = (0..self.runs.len())
            .filter(|&i| self.is_strong(i))
            .map(|i| self.wall(i, None))
            .collect();
        joints::join(&mut walls, self.spec.tolerance);
        let near = 2.0 * self.spec.tolerance.max(5.0);
        for i in 0..walls.len() {
            for end in 0..2 {
                let Some((frame, start)) = joints::frame_of(&walls[i].axis) else {
                    continue;
                };
                let Some(m) = joints::meetings(&walls, i, end, self.spec.tolerance, 12_000.0)
                    .into_iter()
                    .next()
                else {
                    continue;
                };
                if m.gap <= near {
                    continue;
                }
                // More of the same wall on the way: they were kept apart for a reason.
                let (r, own) = (&self.runs[walls[i].run], walls[i].run);
                let ahead = if end == 1 {
                    [r.u[1], r.u[1] + m.gap]
                } else {
                    [r.u[0] - m.gap, r.u[0]]
                };
                let in_line = |(k, q): (usize, &Run)| {
                    k != own
                        && q.group == r.group
                        && q.v[0] < r.v[1]
                        && q.v[1] > r.v[0]
                        && q.u[0] < ahead[1] - 1.0
                        && q.u[1] > ahead[0] + 1.0
                };
                if self.runs.iter().enumerate().any(in_line) {
                    continue;
                }
                // Among furniture everything stands a little off something.
                let o = &walls[m.other];
                let (d, near_end) = (
                    walls[i].axis.along(walls[i].s[end]) * if end == 1 { 1.0 } else { -1.0 },
                    near.min(0.5 * m.gap),
                );
                let from = walls[i].axis.at(walls[i].s[end]) + d * near_end;
                let clear = single::hit(self.plan, from, d, m.gap - 2.0 * near_end).is_none();
                let at_wall = clear
                    && m.on_other > o.s[0] - 0.6 * o.thickness
                    && m.on_other < o.s[1] + 0.6 * o.thickness;
                let plain = at_wall && self.plan.chosen != Chosen::All;
                let w = &walls[i];
                let s = if end == 1 {
                    [w.s[1], w.s[1] + m.gap]
                } else {
                    [w.s[0] - m.gap, w.s[0]]
                };
                let v = [start.y - 0.5 * w.thickness, start.y + 0.5 * w.thickness];
                let Some(holes) = finder.at_corner(&frame, v, s.map(|s| s + start.x), plain) else {
                    if at_wall && m.gap > 400.0 && m.gap <= self.spec.max_opening {
                        let r = &mut self.runs[w.run];
                        let gap = if end == 1 {
                            [r.u[1], r.u[1] + m.gap]
                        } else {
                            [r.u[0] - m.gap, r.u[0]]
                        };
                        r.closed.push((gap, format!("stops {:.0} mm short of the wall across from it, with nothing drawn between: taken as open space", m.gap)));
                    }
                    continue;
                };
                // Back to the run, whose frame the wall may lean against a little.
                let run = &mut self.runs[walls[i].run];
                let turned = (s[1] - s[0]).abs();
                let old = run.u[end];
                run.u[end] += if end == 1 { turned } else { -turned };
                run.drawn[end] = [run.u[end]; 2];
                for h in holes {
                    let from = if end == 1 {
                        old + (h.u[0] - start.x - s[0])
                    } else {
                        old - (s[1] - (h.u[0] - start.x))
                    };
                    run.holes.push(Hole {
                        u: [from, from + h.u[1] - h.u[0]],
                        ..h
                    });
                }
                run.holes.sort_by(|a, b| a.u[0].total_cmp(&b.u[0]));
                walls[i].s = if end == 1 {
                    [walls[i].s[0], s[1]]
                } else {
                    [s[0], walls[i].s[1]]
                };
                walls[i].drawn[end] = walls[i].s[end];
            }
        }
    }

    fn is_strong(&self, i: usize) -> bool {
        let r = &self.runs[i];
        let frame = &self.groups[r.group].frame;
        let solid = r.solid * frame.stretch(r.middle());
        solid >= SHORT.max(1.2 * r.thickness())
            || r.length(frame) >= SHORT.max(2.0 * r.thickness()) && !r.holes.is_empty()
    }

    /// A run as a wall in place: its middle line through the lines as they are drawn.
    fn wall(&self, i: usize, thickness: Option<f64>) -> Wall {
        let r = &self.runs[i];
        let g = &self.groups[r.group];
        let wanted = thickness.unwrap_or(r.thickness());
        if let Frame::Round { center, at } = g.frame {
            let radius = r.middle().abs();
            let k = radius / at;
            let from = r.u[0] / at;
            let s = |u: f64| (u - r.u[0]) * k;
            let holes = r
                .holes
                .iter()
                .map(|h| Hole {
                    u: h.u.map(s),
                    ..h.clone()
                })
                .collect();
            return Wall {
                run: i,
                part: 0,
                axis: Axis::Arc {
                    center,
                    radius,
                    from,
                },
                thickness: wanted,
                s: [0.0, s(r.u[1])],
                drawn: [
                    s(r.drawn[0][0].min(r.drawn[0][1])),
                    s(r.drawn[1][0].max(r.drawn[1][1])),
                ],
                holes,
            };
        }
        // Where the pieces of both faces lie, and how they lean on average.
        let mut face = [r.v[0], r.v[1]];
        let mut lean = (0.0, 0.0);
        let mut fits = [(0.0, 0.0, 0.0); 2];
        for (f, fit) in fits.iter_mut().enumerate().filter(|(f, _)| r.known[*f]) {
            let near =
                |t: &&strips::Track| (t.v - r.v[f]).abs() <= 2.0 * self.spec.tolerance + 1e-9;
            for p in g.tracks.iter().filter(near).flat_map(|t| &t.pieces) {
                let u = [p.u[0].max(r.u[0]), p.u[1].min(r.u[1])];
                let l = u[1] - u[0];
                if l > 0.0 {
                    let slope = p.lean / (p.u[1] - p.u[0]).max(1e-9);
                    let mid = 0.5 * (u[0] + u[1]);
                    let v = p.v + slope * (mid - 0.5 * (p.u[0] + p.u[1]));
                    *fit = (fit.0 + l, fit.1 + l * mid, fit.2 + l * v);
                }
            }
        }
        for f in (0..2).filter(|&f| fits[f].0 > 0.0) {
            let (mid, v) = (fits[f].1 / fits[f].0, fits[f].2 / fits[f].0);
            let near =
                |t: &&strips::Track| (t.v - r.v[f]).abs() <= 2.0 * self.spec.tolerance + 1e-9;
            for p in g.tracks.iter().filter(near).flat_map(|t| &t.pieces) {
                let u = [p.u[0].max(r.u[0]), p.u[1].min(r.u[1])];
                let l = u[1] - u[0];
                if l > 0.0 {
                    let slope = p.lean / (p.u[1] - p.u[0]).max(1e-9);
                    let at = |u: f64| p.v + slope * (u - 0.5 * (p.u[0] + p.u[1])) - v;
                    for u in u {
                        lean = (
                            lean.0 + 0.5 * l * (u - mid) * at(u),
                            lean.1 + 0.5 * l * (u - mid) * (u - mid),
                        );
                    }
                }
            }
            face[f] = v;
        }
        let slope = if lean.1 > 0.0 { lean.0 / lean.1 } else { 0.0 };
        let slope = if (slope * (r.u[1] - r.u[0])).abs() < 1e-4 {
            0.0
        } else {
            slope
        };
        let mid = 0.5 * (r.u[0] + r.u[1]);
        let at_mid = [0, 1].map(|f| {
            if fits[f].0 > 0.0 {
                face[f] + slope * (mid - fits[f].1 / fits[f].0)
            } else {
                face[f]
            }
        });
        // A face that isn't drawn is as far from the other as asked.
        let full = r.thickness();
        let at_mid = match r.known {
            [true, false] => [at_mid[0], at_mid[0] + full],
            [false, true] => [at_mid[1] - full, at_mid[1]],
            // Faces that lean apart are taken where they were found.
            _ if (at_mid[1] - at_mid[0] - full).abs() > 4.0 * self.spec.tolerance + 1.0 => r.v,
            _ => at_mid,
        };
        let drawn_thick = at_mid[1] - at_mid[0];
        let thick = thickness.unwrap_or(drawn_thick);
        let center = match r.known {
            [true, false] => at_mid[0] + 0.5 * thick,
            [false, true] => at_mid[1] - 0.5 * thick,
            _ => 0.5 * (at_mid[0] + at_mid[1]),
        };
        let at = |u: f64| g.frame.point(u, center + slope * (u - mid));
        let (a, b) = (at(r.u[0]), at(r.u[1]));
        let unit = (g.frame.point(1.0, 0.0) - g.frame.point(0.0, 0.0)).normalize();
        let along = if slope == 0.0 {
            unit
        } else {
            (b - a).normalize_or(unit)
        };
        let scale = (1.0 + slope * slope).sqrt();
        let s = |u: f64| (u - r.u[0]) * scale;
        Wall {
            run: i,
            part: 0,
            axis: Axis::Line { start: a, along },
            thickness: thick,
            s: [0.0, s(r.u[1])],
            drawn: [
                s(r.drawn[0][0].min(r.drawn[0][1])),
                s(r.drawn[1][0].max(r.drawn[1][1])),
            ],
            holes: r
                .holes
                .iter()
                .map(|h| Hole {
                    u: h.u.map(s),
                    ..h.clone()
                })
                .collect(),
        }
    }

    fn solve(&self, fixed: &Fixed) -> Result<Solved> {
        let tol = self.spec.tolerance;
        let wall = |i: usize| self.wall(i, fixed.thickness.get(&self.key(i)).copied());
        let gone = |i: usize| fixed.gone.contains(&self.key(i));
        let there: Vec<usize> = (0..self.runs.len()).filter(|&i| !gone(i)).collect();
        let (mut kept, weak): (Vec<usize>, Vec<usize>) =
            there.into_iter().partition(|&i| self.is_strong(i));
        let mut dropped: Vec<(usize, String)> = Vec::new();
        let mut dropped_runs: Vec<usize> = Vec::new();
        // Short pieces are walls where they go on from one and lie in none.
        let mut walls: Vec<Wall> = kept.iter().map(|&i| wall(i)).collect();
        joints::join(&mut walls, tol);
        let strong = walls.len();
        for i in weak {
            let own = wall(i);
            let covers = walls[..strong].iter().any(|w| {
                let p = w.place(own.middle());
                p.x > w.s[0] - 1.0 && p.x < w.s[1] + 1.0 && p.y.abs() < 0.5 * w.thickness + 1.0
            });
            if covers {
                continue;
            }
            walls.push(own);
        }
        let links = {
            let mut tried = walls.clone();
            joints::join(&mut tried, tol)
        };
        for (k, w) in walls.iter().enumerate().skip(strong) {
            let met = links
                .iter()
                .any(|l| l[0] == k && l[1] < strong || l[1] == k && l[0] < strong);
            // Between two others it would only thicken them.
            if met && w.length() >= 20.0 {
                kept.push(w.run);
            }
        }
        kept.sort_unstable();
        let mut walls: Vec<Wall> = kept.iter().map(|&i| wall(i)).collect();
        if self.plan.chosen == Chosen::All {
            let links = joints::join(&mut walls, tol);
            let group = grouped(walls.len(), &links);
            let mut total: BTreeMap<usize, f64> = BTreeMap::new();
            for (w, g) in walls.iter().zip(&group) {
                *total.entry(*g).or_default() += w.length();
            }
            let largest = total.values().copied().fold(0.0, f64::max);
            let small = |g: usize| total[&g] < LEAST_GROUP.min(largest);
            let wanted: BTreeSet<usize> = (0..walls.len())
                .filter(|&k| fixed.kept.contains(&self.key(walls[k].run)))
                .map(|k| group[k])
                .collect();
            let out: BTreeSet<usize> = (0..walls.len())
                .filter(|&k| small(group[k]) && !wanted.contains(&group[k]))
                .map(|k| walls[k].run)
                .collect();
            // One word for each group, at its longest piece.
            let mut said = BTreeSet::new();
            let mut by_length: Vec<usize> = (0..walls.len())
                .filter(|&k| out.contains(&walls[k].run))
                .collect();
            by_length.sort_by(|&a, &b| {
                walls[b]
                    .length()
                    .total_cmp(&walls[a].length())
                    .then(a.cmp(&b))
            });
            for k in by_length {
                if said.insert(group[k]) && walls[k].length() >= 600.0 {
                    let n = group.iter().filter(|g| **g == group[k]).count();
                    let what = if n == 1 {
                        format!(
                            "two lines {} mm apart and {} long stand",
                            thickness_text(walls[k].thickness),
                            length_text(walls[k].length())
                        )
                    } else {
                        format!(
                            "{n} pairs of lines, {} long together, stand",
                            length_text(total[&group[k]])
                        )
                    };
                    dropped.push((walls[k].run, format!("{what} away from all other walls: furniture, a column or a low wall? Left out; `keep` in `fixes` makes walls of them")));
                }
            }
            dropped_runs.extend(&out);
            kept.retain(|i| !out.contains(i));
            walls = kept.iter().map(|&i| wall(i)).collect();
        }
        joints::join(&mut walls, tol);
        fixes::apply(&mut walls, fixed, self)?;
        joints::part_crossings(&mut walls);
        let checked = check::check(&mut walls, self.plan, self.spec)?;
        Ok(Solved {
            walls,
            dropped,
            dropped_runs,
            checked,
        })
    }

    /// Everything as it goes out, in the drawing's own coordinates.
    fn result(&self, solved: Solved, names: &Names, said: &[String]) -> Result<FoundPlan> {
        let o = self.plan.origin;
        let mut order: Vec<usize> = (0..solved.walls.len()).collect();
        order.sort_by_key(|&k| {
            names
                .walls
                .get(&self.key(solved.walls[k].run))
                .map(|n| (*n, solved.walls[k].part))
        });
        let parts = |run: usize| solved.walls.iter().filter(|w| w.run == run).count();
        let mut walls = Vec::new();
        let mut openings: Vec<(usize, PlanOpening)> = Vec::new();
        let mut doubts: Vec<Doubt> = Vec::new();
        let mut known: BTreeMap<Said, usize> = BTreeMap::new();
        let mut kinds: BTreeMap<&str, usize> = BTreeMap::new();
        for &k in &order {
            let w = &solved.walls[k];
            let key = self.key(w.run);
            let number = names.walls.get(&key).copied().unwrap_or_default();
            let name = if parts(w.run) > 1 {
                format!("Wall {number}.{}", w.part + 1)
            } else {
                format!("Wall {number}")
            };
            for h in &w.holes {
                let (number, word) = names.hole(&key, h);
                let name = format!("{word} {number}");
                *known.entry(h.said).or_default() += 1;
                *kinds.entry(word).or_default() += 1;
                let at = w.axis.at(0.5 * (h.u[0] + h.u[1]));
                if let Some(note) = &h.note {
                    doubts.push(Doubt {
                        at: at + o,
                        text: format!("{name}: {note}"),
                    });
                } else if h.said == Said::Nothing {
                    doubts.push(Doubt { at: at + o, text: format!("{name}: a gap of {} with nothing drawn in it, taken as an empty opening", length_text(h.u[1] - h.u[0])) });
                }
                openings.push((
                    number,
                    PlanOpening {
                        wall: walls.len(),
                        at: at + o,
                        width: h.u[1] - h.u[0],
                        kind: kind_of(h),
                        opens_left: h.left,
                        name,
                    },
                ));
            }
            let line = w.axis.places(w.s);
            if w.axis.is_round() && line.len() > 2 {
                doubts.push(Doubt {
                    at: w.middle() + o,
                    text: format!(
                        "{name}: a round wall, made of {} straight pieces within 5 mm of it",
                        line.len() - 1
                    ),
                });
            }
            walls.push(PlanWall {
                line: line.into_iter().map(|s| w.axis.at(s) + o).collect(),
                thickness: w.thickness,
                name: name.clone(),
            });
        }
        openings.sort_by_key(|(number, p)| {
            (p.name.split(' ').next().unwrap_or("").to_string(), *number)
        });
        let openings: Vec<PlanOpening> = openings.into_iter().map(|p| p.1).collect();
        self.wall_doubts(&solved, names, &mut doubts);
        for (at, text) in &solved.checked.doubts {
            doubts.push(Doubt {
                at: *at + o,
                text: text.clone(),
            });
        }
        doubts.sort_by(|a, b| {
            (-a.at.y / 1000.0)
                .round()
                .total_cmp(&(-b.at.y / 1000.0).round())
                .then(a.at.x.total_cmp(&b.at.x))
        });
        let left: Vec<[DVec2; 2]> = solved
            .checked
            .left
            .iter()
            .map(|l| l.map(|p| p + o))
            .collect();
        let report = self.report(&walls, &solved, &known, &kinds, &doubts, said);
        let marks = marks::draw(
            &walls,
            &openings,
            &doubts,
            &left,
            &solved
                .checked
                .outlines
                .iter()
                .map(|r| r.iter().map(|p| *p + o).collect())
                .collect::<Vec<_>>(),
        );
        Ok(FoundPlan {
            walls,
            openings,
            doubts,
            left,
            marks,
            report,
        })
    }

    /// What is unsure about walls as a whole.
    fn wall_doubts(&self, solved: &Solved, names: &Names, doubts: &mut Vec<Doubt>) {
        let o = self.plan.origin;
        let mut seen = BTreeSet::new();
        for w in &solved.walls {
            if !seen.insert(w.run) {
                continue;
            }
            let (r, frame) = (
                &self.runs[w.run],
                &self.groups[self.runs[w.run].group].frame,
            );
            let name = format!(
                "Wall {}",
                names
                    .walls
                    .get(&self.key(w.run))
                    .copied()
                    .unwrap_or_default()
            );
            for (gap, text) in &r.closed {
                doubts.push(Doubt {
                    at: frame.point(0.5 * (gap[0] + gap[1]), r.middle()) + o,
                    text: format!("{name}: {text}"),
                });
            }
            if let Some(hollow) = r.hollow {
                doubts.push(Doubt { at: w.middle() + o, text: format!(
                    "{name}: taken as one wall of {} mm in layers, but it could be two walls with {hollow:.0} mm between them; `max_thickness_mm` below {} parts it",
                    thickness_text(r.thickness()), thickness_text(r.thickness())
                ) });
            }
        }
        for (run, text) in &solved.dropped {
            let r = &self.runs[*run];
            let at = self.groups[r.group]
                .frame
                .point(0.5 * (r.u[0] + r.u[1]), r.middle());
            doubts.push(Doubt {
                at: at + o,
                text: text.clone(),
            });
        }
        for at in &self.loose {
            doubts.push(Doubt {
                at: *at + o,
                text: "a door swing is drawn, but no wall was found that it hangs in".into(),
            });
        }
    }

    fn report(
        &self,
        walls: &[PlanWall],
        solved: &Solved,
        known: &BTreeMap<Said, usize>,
        kinds: &BTreeMap<&str, usize>,
        doubts: &[Doubt],
        said: &[String],
    ) -> Vec<String> {
        let mut lines = Vec::new();
        let length = |w: &PlanWall| -> f64 { w.line.windows(2).map(|p| p[0].distance(p[1])).sum() };
        let mut by: BTreeMap<i64, (usize, f64)> = BTreeMap::new();
        for w in walls {
            let e = by.entry(w.thickness.round() as i64).or_default();
            *e = (e.0 + 1, e.1 + length(w));
        }
        let total = walls.iter().fold(0.0, |sum, w| sum + length(w));
        let extent = self.plan.extent();
        if extent < 3000.0 || extent > 2e6 {
            lines.push(format!(
                "CHECK THE UNIT: the lines looked at are {} across; if that is wrong, set `unit` in `import_dxf` (such as `inch` or `m`)",
                if extent > 1e6 { format!("{:.1} km", extent * 1e-6) } else { length_text(extent) }
            ));
        }
        lines.push(format!(
            "{}, {} in all",
            count(walls.len(), "wall", "walls"),
            length_text(total)
        ));
        let mut thick: Vec<_> = by.into_iter().collect();
        thick.sort_by(|a, b| b.1.1.total_cmp(&a.1.1));
        if thick.len() > 1 || walls.len() > 1 {
            let more = thick.len().saturating_sub(8);
            let list: Vec<String> = thick
                .iter()
                .take(8)
                .map(|(t, (n, l))| format!("{t} mm: {n} ({})", length_text(*l)))
                .collect();
            lines.push(format!(
                "by thickness: {}{}",
                list.join(", "),
                if more > 0 {
                    format!(", and {more} more")
                } else {
                    String::new()
                }
            ));
        }
        if kinds.is_empty() {
            lines.push("no openings".into());
        } else {
            let list: Vec<String> = kinds
                .iter()
                .map(|(word, n)| {
                    count(
                        *n,
                        &word.to_lowercase(),
                        &format!("{}s", word.to_lowercase()),
                    )
                })
                .collect();
            let how: Vec<String> = known
                .iter()
                .map(|(s, n)| {
                    let by = match s {
                        Said::Swing => "by a door's swing",
                        Said::Leaf => "by a door's leaf",
                        Said::Lines => "by the lines drawn in the wall",
                        Said::Name => "by the name of a layer or block",
                        Said::Nothing => "only a gap",
                        Said::Hand => "by hand",
                    };
                    format!("{n} {by}")
                })
                .collect();
            lines.push(format!("{}: {}", list.join(", "), how.join(", ")));
        }
        let layers = &self.plan.wall_layers;
        if !layers.is_empty() {
            let shown = layers
                .iter()
                .take(12)
                .cloned()
                .collect::<Vec<_>>()
                .join(", ");
            let more = if layers.len() > 12 {
                format!(" and {} more", layers.len() - 12)
            } else {
                String::new()
            };
            lines.push(match self.plan.chosen {
                Chosen::Given => format!("walls from the layers you named: {shown}{more}"),
                Chosen::ByName => format!("walls from the layers named like walls: {shown}{more}; `wall_layers` picks others"),
                Chosen::All => format!("no layer is named like walls, so all lines on these were looked at: {shown}{more}; name the right ones in `wall_layers`"),
            });
        }
        let c = &solved.checked;
        if c.wall_lines > 0.0 {
            lines.push(format!(
                "{:.1}% of the lines on those layers ({}) are on or in these walls; {} are left over",
                100.0 * (1.0 - c.left_length / c.wall_lines),
                length_text(c.wall_lines),
                length_text(c.left_length)
            ));
        }
        lines.extend(apart(walls));
        if self.plan.dashed > 0 {
            lines.push(format!(
                "{} were not taken as walls",
                count(self.plan.dashed, "dashed line", "dashed lines")
            ));
        }
        if self.plan.round > 0 {
            lines.push(format!(
                "{} on the wall layers are no walls: round columns are made with `building_frame`",
                count(self.plan.round, "circle", "circles")
            ));
        }
        lines.extend(said.iter().cloned());
        if doubts.is_empty() {
            lines.push("nothing unsure".into());
        } else {
            lines.push(format!(
                "{} to look at, numbered on `marks`",
                count(doubts.len(), "place", "places")
            ));
        }
        lines
    }
}

/// A word on walls in several places with free space between them, as on a sheet with several plans.
fn apart(walls: &[PlanWall]) -> Option<String> {
    const FREE: f64 = 3000.0;
    let boxes: Vec<(DVec2, DVec2)> = walls
        .iter()
        .map(|w| {
            w.line
                .iter()
                .fold((w.line[0], w.line[0]), |b, p| (b.0.min(*p), b.1.max(*p)))
        })
        .collect();
    let mut order: Vec<usize> = (0..boxes.len()).collect();
    order.sort_by(|&a, &b| boxes[a].0.x.total_cmp(&boxes[b].0.x));
    let mut links = Vec::new();
    for (i, &a) in order.iter().enumerate() {
        for &b in order[i + 1..]
            .iter()
            .take_while(|&&b| boxes[b].0.x <= boxes[a].1.x + FREE)
        {
            if boxes[b].0.y <= boxes[a].1.y + FREE && boxes[a].0.y <= boxes[b].1.y + FREE {
                links.push([a, b]);
            }
        }
    }
    let mut parts: BTreeMap<usize, (DVec2, DVec2)> = BTreeMap::new();
    for (b, g) in boxes.iter().zip(grouped(boxes.len(), &links)) {
        let e = parts.entry(g).or_insert(*b);
        *e = (e.0.min(b.0), e.1.max(b.1));
    }
    // A column or a gate post beside the house is no plan of its own.
    parts.retain(|_, (lo, hi)| (*hi - *lo).element_sum() > 6000.0);
    if parts.len() < 2 {
        return None;
    }
    let list: Vec<String> = parts
        .values()
        .take(6)
        .map(|(lo, hi)| format!("[{:.0}, {:.0}] to [{:.0}, {:.0}]", lo.x, lo.y, hi.x, hi.y))
        .collect();
    let more = if parts.len() > 6 {
        format!(" and {} more", parts.len() - 6)
    } else {
        String::new()
    };
    Some(format!(
        "the walls stand in {} places with more than 3 m between them; if those are different plans, take one with `area`: {}{more}",
        parts.len(),
        list.join(", ")
    ))
}

/// Runs without those that lie in a longer one: a short piece of a thick wall has two ends as far
/// apart as faces are, and looks like a wall across it.
fn without_contained(runs: Vec<Run>, groups: &[Group]) -> Vec<Run> {
    let mut out: Vec<Run> = Vec::with_capacity(runs.len());
    for r in runs {
        let frame = &groups[r.group].frame;
        let spots = [0.0, 0.25, 0.5, 0.75, 1.0]
            .map(|k| frame.point(r.u[0] + k * (r.u[1] - r.u[0]), r.middle()));
        let lies_in = |o: &Run| {
            let other = &groups[o.group].frame;
            let within = |p: &&DVec2| {
                let q = other.place(**p);
                let across = q.y >= o.v[0] - 1.0 && q.y <= o.v[1] + 1.0;
                across && q.x >= o.u[0] - 1.0 && q.x <= o.u[1] + 1.0
            };
            match (frame, other) {
                // Two that lean against each other a little, over the same lines.
                (Frame::Straight(d), Frame::Straight(e)) if d.perp_dot(*e).abs() < 0.05 => {
                    spots.iter().filter(within).count() >= 4
                }
                // Longer ones come first, by what is drawn of them; with its gaps one can still be
                // shorter.
                _ => {
                    [spots[0], spots[4]].iter().filter(within).count() == 2
                        && o.length(other) > r.length(frame)
                }
            }
        };
        if out.iter().any(lies_in) {
            continue;
        }
        let mut r = r;
        for o in &out {
            apart_from(&mut r, frame, o, &groups[o.group].frame);
        }
        if r.u[1] - r.u[0] > 1.0 {
            out.push(r);
        }
    }
    out
}

/// End a run where another that leans against it a little, over some of the same lines, begins.
fn apart_from(r: &mut Run, frame: &Frame, o: &Run, other: &Frame) {
    let (Frame::Straight(d), Frame::Straight(e)) = (frame, other) else {
        return;
    };
    if d.perp_dot(*e).abs() >= 0.05 {
        return;
    }
    let mut ends = o.u.map(|u| frame.place(other.point(u, o.middle())));
    if ends[0].x > ends[1].x {
        ends.swap(0, 1);
    }
    let (from, to) = (ends[0].x.max(r.u[0]), ends[1].x.min(r.u[1]));
    if to - from <= 50.0 {
        return;
    }
    // Where the middle of the other runs over the stretch that both take up.
    let share = (0.5 * (from + to) - ends[0].x) / (ends[1].x - ends[0].x);
    let off = ends[0].lerp(ends[1], share).y - r.middle();
    if off.abs() >= 0.5 * r.thickness().max(o.thickness()) {
        return;
    }
    let end = if from - r.u[0] > r.u[1] - to {
        r.u[1] = from;
        1
    } else {
        r.u[0] = to;
        0
    };
    r.drawn[end] = [r.u[end]; 2];
    r.solid = r.solid.min(r.u[1] - r.u[0]);
    r.holes
        .retain(|h| h.u[0] >= r.u[0] - 1.0 && h.u[1] <= r.u[1] + 1.0);
    r.closed
        .retain(|c| c.0[0] >= r.u[0] - 1.0 && c.0[1] <= r.u[1] + 1.0);
}

/// Which things hang together, each by the first of its group.
fn grouped(n: usize, links: &[[usize; 2]]) -> Vec<usize> {
    let mut of: Vec<usize> = (0..n).collect();
    fn root(of: &mut [usize], mut i: usize) -> usize {
        while of[i] != i {
            of[i] = of[of[i]];
            i = of[i];
        }
        i
    }
    for l in links {
        let (a, b) = (root(&mut of, l[0]), root(&mut of, l[1]));
        of[a.max(b)] = a.min(b);
    }
    (0..n).map(|i| root(&mut of, i)).collect()
}

fn word_of(h: &Hole) -> &'static str {
    match h.what {
        What::Door | What::Doors => "Door",
        What::Window | What::Window2 | What::Window3 => "Window",
        What::Passage => "Opening",
    }
}

/// The door or window as `building_walls` knows it. Hinges are left or right as seen by someone who
/// pushes the door open.
fn kind_of(h: &Hole) -> &'static str {
    match h.what {
        What::Doors => "door_double",
        // Who pushes a door that opens to the left of the wall has the wall's start on the left.
        What::Door => {
            if h.hinge_low == h.left {
                "door_left"
            } else {
                "door_right"
            }
        }
        What::Window => "window",
        What::Window2 => "window_2_panes",
        What::Window3 => "window_3_panes",
        What::Passage => "opening",
    }
}

/// Numbers of walls and openings, which stay while corrections are made.
struct Names {
    walls: BTreeMap<RunKey, usize>,
    holes: Vec<(RunKey, f64, &'static str, usize)>,
}

impl Names {
    /// In reading order: from the top left.
    fn new(solved: &Solved, look: &Look) -> Self {
        Self {
            walls: BTreeMap::new(),
            holes: Vec::new(),
        }
        .and(solved, look)
    }

    /// With numbers for what has none yet.
    fn and(mut self, solved: &Solved, look: &Look) -> Self {
        let order = |p: DVec2| ((-p.y / 500.0).round() as i64, (p.x * 10.0).round() as i64);
        let mut walls: Vec<&Wall> = solved.walls.iter().filter(|w| w.part == 0).collect();
        walls.sort_by_key(|w| order(w.middle()));
        let mut next = self.walls.values().max().copied().unwrap_or(0);
        for w in walls {
            self.walls.entry(look.key(w.run)).or_insert_with(|| {
                next += 1;
                next
            });
        }
        let mut holes: Vec<(&Wall, &Hole)> = solved
            .walls
            .iter()
            .flat_map(|w| w.holes.iter().map(move |h| (w, h)))
            .collect();
        holes.sort_by_key(|(w, h)| order(w.axis.at(0.5 * (h.u[0] + h.u[1]))));
        for (w, h) in holes {
            let (key, word) = (look.key(w.run), word_of(h));
            if self.find(&key, h).is_none() {
                let next = self
                    .holes
                    .iter()
                    .filter(|o| o.2 == word)
                    .map(|o| o.3)
                    .max()
                    .unwrap_or(0)
                    + 1;
                self.holes.push((key, 0.5 * (h.u[0] + h.u[1]), word, next));
            }
        }
        self
    }

    fn find(&self, key: &RunKey, h: &Hole) -> Option<(usize, &'static str)> {
        let (at, word) = (0.5 * (h.u[0] + h.u[1]), word_of(h));
        let own = self
            .holes
            .iter()
            .filter(|o| o.0 == *key && o.2 == word && (o.1 - at).abs() < 0.5 * (h.u[1] - h.u[0]));
        own.min_by(|a, b| (a.1 - at).abs().total_cmp(&(b.1 - at).abs()))
            .map(|o| (o.3, o.2))
    }

    fn hole(&self, key: &RunKey, h: &Hole) -> (usize, &'static str) {
        self.find(key, h).unwrap_or((0, word_of(h)))
    }
}

/// Changes of an opening by hand.
fn edit(h: &mut Hole, edit: &Edit) {
    match edit {
        Edit::OtherSide => h.left = !h.left,
        Edit::OtherHinge => h.hinge_low = !h.hinge_low,
        Edit::Width(w) => {
            let mid = 0.5 * (h.u[0] + h.u[1]);
            h.u = [mid - 0.5 * w, mid + 0.5 * w];
        }
        Edit::Kind(what) => h.what = *what,
        Edit::Hinge(left) => {
            h.what = What::Door;
            h.hinge_low = *left == h.left;
        }
    }
    h.note = None;
    h.said = Said::Hand;
}

#[cfg(test)]
mod tests;
