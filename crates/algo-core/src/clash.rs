//! Which parts of a model are in each other's way: parts that share space, that are nearer to
//! each other than they should be, and that touch.
//!
//! Parts are closed meshes wherever they come from. Two parts clash when the surface of one
//! reaches into the other by more than a tolerance; up to it they only touch, as a bracket on a
//! wall does. Whatever can't be told, such as what is inside a mesh with a face missing, is
//! said, never counted as clear.
//!
//! `clash/shape.rs` readies a part, `clash/pair.rs` holds two against each other, with the
//! search for the deepest point in `clash/depth.rs` and the triangles in `clash/triangles.rs`.

mod depth;
mod pair;
mod shape;
mod triangles;

use std::collections::BTreeSet;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicUsize, Ordering};

use glam::DVec3;

use crate::building::BuildingPart;
use crate::drawing::matches_name;
use crate::error::{CoreError, Result};
use crate::fabrication::csv;
use crate::geometry::Mesh;
use crate::stop;
use pair::Found;
use shape::{Shape, box_gap};

/// Parts with walls thinner than this many tolerances may overlap within it.
const THIN: f64 = 2.0;
/// Most threads to share the pairs.
const MOST_THREADS: usize = 16;

/// Something to check.
#[derive(Debug, Clone, PartialEq)]
pub struct ClashPart {
    /// The name [`Ignore`] goes by.
    pub name: String,
    /// What lists call it: its name, or more when other parts have the same one.
    pub label: String,
    /// What it is, such as `beam` or `IfcPipeSegment`; empty when unknown.
    pub kind: String,
    pub mesh: Mesh,
    /// Whether it is part of what the others are checked against. Such parts are not checked
    /// with each other.
    pub against: bool,
    /// The free space it needs around it, in the model's units.
    pub clearance: f64,
    /// The building it is from, and its place in there.
    pub of_building: Option<(BuildingPart, usize)>,
}

/// Pairs to leave out: one of them fits the first pattern and the other one the second, by name
/// or by kind, `*` standing for any letters. With one pattern, parts to leave out altogether.
#[derive(Debug, Clone, PartialEq)]
pub struct Ignore {
    first: String,
    second: Option<String>,
}

impl Ignore {
    /// Whether it leaves out whole parts rather than pairs.
    pub fn is_whole(&self) -> bool {
        self.second.is_none()
    }
}

impl std::str::FromStr for Ignore {
    type Err = CoreError;

    fn from_str(text: &str) -> Result<Self> {
        let sides: Vec<&str> = text.split('|').map(str::trim).collect();
        match sides[..] {
            [one] if !one.is_empty() => Ok(Self {
                first: one.into(),
                second: None,
            }),
            [a, b] if !a.is_empty() && !b.is_empty() => Ok(Self {
                first: a.into(),
                second: Some(b.into()),
            }),
            _ => Err(CoreError::InvalidParameter(format!(
                "a pair to ignore is two names or kinds with `|` between them, such as `IfcDoor | IfcWall`, or one alone; got '{text}'"
            ))),
        }
    }
}

impl std::fmt::Display for Ignore {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match &self.second {
            Some(second) => write!(f, "{} | {second}", self.first),
            None => f.write_str(&self.first),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ClashSpec {
    /// Parts that reach no deeper than this into each other touch, in the model's units.
    pub tolerance: f64,
    /// Whether the parts that are not [`ClashPart::against`] are checked with each other.
    pub each_other: bool,
    pub ignore: Vec<Ignore>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ClashKind {
    /// They share space. `depth` is how far the surface of one reaches into the other.
    Overlap { depth: f64, at_least: bool },
    /// Their surfaces pass through each other, though they are too thin, or too open, for one to be
    /// deep in the other: two ducts of sheet metal.
    Through,
    /// They, or pieces of them, fill the same place, as when a thing is in the model twice.
    /// `depth` is how far their middle is from their surfaces.
    SamePlace { depth: f64 },
    /// Less free space between them than one of them needs.
    TooClose { gap: f64, needed: f64 },
}

#[derive(Debug, Clone, PartialEq)]
pub struct Clash {
    /// Places in the list of parts, the lower one first.
    pub parts: [usize; 2],
    pub kind: ClashKind,
    /// The middle of the space they share where that is in both, otherwise the deepest point
    /// there; or the middle of the gap.
    pub at: DVec3,
    /// The box around the space they share, or around the nearest point of each.
    pub zone: [DVec3; 2],
}

/// What came of a check. All pairs are places in the list of parts.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ClashCheck {
    pub clashes: Vec<Clash>,
    pub touching: Vec<[usize; 2]>,
    /// Pairs that could not be told, and why.
    pub unsettled: Vec<([usize; 2], &'static str)>,
    /// Parts without a closed surface: what is inside of them can't be known.
    pub open: Vec<usize>,
    /// Parts without any surface: nothing was checked.
    pub empty: Vec<usize>,
    /// Parts with walls so thin that the tolerance may hide an overlap.
    pub thin: Vec<usize>,
    /// Pairs near enough to each other to be looked at closely.
    pub compared: usize,
    /// Near pairs left out as asked, for each [`ClashSpec::ignore`], and parts for those with
    /// one pattern.
    pub ignored: Vec<usize>,
    /// Places in [`ClashSpec::ignore`] of patterns that no part fits.
    pub idle: Vec<usize>,
    /// Near pairs left out because the building joins them.
    pub joined: usize,
}

fn fits(pattern: &str, part: &ClashPart) -> bool {
    matches_name(pattern, &part.name) || !part.kind.is_empty() && matches_name(pattern, &part.kind)
}

/// Hold every part against the others.
pub fn check_clashes(parts: &[ClashPart], spec: &ClashSpec) -> Result<ClashCheck> {
    let tolerance = spec.tolerance;
    if !(tolerance.is_finite() && tolerance > 0.0) {
        return Err(CoreError::InvalidParameter(format!(
            "the tolerance must be > 0, got {tolerance}"
        )));
    }
    if let Some(p) = parts
        .iter()
        .find(|p| !(p.clearance.is_finite() && p.clearance >= 0.0))
    {
        return Err(CoreError::InvalidParameter(format!(
            "the clearance of {} must be 0 or more, got {}",
            p.label, p.clearance
        )));
    }
    let mut out = ClashCheck {
        ignored: vec![0; spec.ignore.len()],
        ..Default::default()
    };

    // Which side of each pattern a part fits.
    let sides: Vec<Vec<[bool; 2]>> = spec
        .ignore
        .iter()
        .map(|i| {
            parts
                .iter()
                .map(|p| {
                    [
                        fits(&i.first, p),
                        i.second.as_ref().is_some_and(|s| fits(s, p)),
                    ]
                })
                .collect()
        })
        .collect();
    out.idle = (0..sides.len())
        .filter(|&k| {
            let none = |side: usize| !sides[k].iter().any(|s| s[side]);
            none(0) || spec.ignore[k].second.is_some() && none(1)
        })
        .collect();
    let mut boxes = Vec::with_capacity(parts.len());
    for (i, p) in parts.iter().enumerate() {
        let left_out = spec
            .ignore
            .iter()
            .position(|g| g.second.is_none() && fits(&g.first, p));
        if let Some(k) = left_out {
            out.ignored[k] += 1;
            continue;
        }
        if p.mesh.faces().is_empty() {
            out.empty.push(i);
            continue;
        }
        let used = p
            .mesh
            .faces()
            .iter()
            .flatten()
            .map(|&v| p.mesh.vertices()[v as usize]);
        let (low, high) = used.fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(l, h), p| {
            (l.min(p), h.max(p))
        });
        boxes.push((i, low, high));
    }

    // Pairs whose boxes come near each other, found by going along x.
    boxes.sort_by(|a, b| a.1.x.total_cmp(&b.1.x).then(a.0.cmp(&b.0)));
    let most = parts.iter().map(|p| p.clearance).fold(tolerance, f64::max);
    let mut pairs = Vec::new();
    let mut open_boxes: Vec<usize> = Vec::new();
    for (k, &(i, low, high)) in boxes.iter().enumerate() {
        open_boxes.retain(|&o| boxes[o].2.x + most >= low.x);
        for &o in &open_boxes {
            let (j, l, h) = boxes[o];
            let (a, b) = (i.min(j), i.max(j));
            let (p, q) = (&parts[a], &parts[b]);
            if p.against && q.against || !spec.each_other && !p.against && !q.against {
                continue;
            }
            if box_gap((low, high), (l, h)) > tolerance.max(p.clearance).max(q.clearance) {
                continue;
            }
            let ignored = sides
                .iter()
                .position(|s| s[a][0] && s[b][1] || s[b][0] && s[a][1]);
            if let Some(k) = ignored {
                out.ignored[k] += 1;
            } else if are_joined(p, q) {
                out.joined += 1;
            } else {
                pairs.push([a, b]);
            }
        }
        open_boxes.push(k);
    }
    pairs.sort_unstable();
    out.compared = pairs.len();

    let shapes: Vec<OnceLock<Option<Shape>>> = parts.iter().map(|_| OnceLock::new()).collect();
    let shape = |i: usize| {
        shapes[i]
            .get_or_init(|| Shape::new(&parts[i].mesh, tolerance))
            .as_ref()
    };
    let found = in_parallel(pairs.len(), |k| {
        let [a, b] = pairs[k];
        let (one, other) = (shape(a)?, shape(b)?);
        Some(pair::check(
            one,
            other,
            tolerance,
            parts[a].clearance.max(parts[b].clearance),
        ))
    });
    // Every part gets its shape, near others or not: that it is open is worth knowing before it
    // is moved.
    let checked: BTreeSet<usize> = boxes.iter().map(|b| b.0).collect();
    let states = in_parallel(parts.len(), |i| {
        let s = checked.contains(&i).then(|| shape(i))?;
        Some(s.map(|s| (s.closed, s.thickness)))
    });
    for (i, state) in states.into_iter().enumerate() {
        match state {
            Some(None) => out.empty.push(i),
            Some(Some((closed, thickness))) => {
                if !closed {
                    out.open.push(i);
                }
                if thickness < THIN * tolerance {
                    out.thin.push(i);
                }
            }
            None => {}
        }
    }
    out.empty.sort_unstable();
    out.empty.dedup();
    for (pair, found) in pairs.into_iter().zip(found) {
        let needed = parts[pair[0]].clearance.max(parts[pair[1]].clearance);
        match found {
            None | Some(Found::Clear) => {}
            Some(Found::Touching) => out.touching.push(pair),
            Some(Found::Unsettled(why)) => out.unsettled.push((pair, why)),
            Some(Found::Near {
                gap,
                between: [p, q],
            }) => {
                if gap < needed {
                    let kind = ClashKind::TooClose { gap, needed };
                    out.clashes.push(Clash {
                        parts: pair,
                        kind,
                        at: p.midpoint(q),
                        zone: [p.min(q), p.max(q)],
                    });
                }
            }
            Some(Found::Through { at, shared }) => {
                out.clashes.push(Clash {
                    parts: pair,
                    kind: ClashKind::Through,
                    at,
                    zone: shared,
                });
            }
            Some(Found::Same { depth, at, shared }) => {
                out.clashes.push(Clash {
                    parts: pair,
                    kind: ClashKind::SamePlace { depth },
                    at,
                    zone: shared,
                });
            }
            Some(Found::Overlap {
                depth,
                at,
                shared,
                at_least,
            }) => {
                out.clashes.push(Clash {
                    parts: pair,
                    kind: ClashKind::Overlap { depth, at_least },
                    at,
                    zone: shared,
                });
            }
        }
    }
    Ok(out)
}

fn are_joined(p: &ClashPart, q: &ClashPart) -> bool {
    match (&p.of_building, &q.of_building) {
        (Some((a, i)), Some((b, j))) => p.against == q.against && a.is_joined_to(b, [*i, *j]),
        _ => false,
    }
}

/// `f(0)`, `f(1)`, ... in order, worked out on several threads.
fn in_parallel<T: Send + Sync>(count: usize, f: impl Fn(usize) -> T + Sync) -> Vec<T> {
    let threads = std::thread::available_parallelism()
        .map_or(1, |n| n.get())
        .min(MOST_THREADS)
        .min(count);
    if threads < 2 {
        return (0..count).map(f).collect();
    }
    let done: Vec<OnceLock<T>> = (0..count).map(|_| OnceLock::new()).collect();
    let next = AtomicUsize::new(0);
    let sign = stop::current();
    let work = || {
        loop {
            let k = next.fetch_add(1, Ordering::Relaxed);
            let Some(slot) = done.get(k) else { break };
            stop::check();
            let _ = slot.set(f(k));
        }
    };
    std::thread::scope(|scope| {
        let threads: Vec<_> = (0..threads)
            .map(|_| scope.spawn(|| stop::with(sign.clone(), work)))
            .collect();
        for thread in threads {
            stop::joined(thread.join());
        }
    });
    done.into_iter()
        .map(|slot| slot.into_inner().expect("every place was worked out"))
        .collect()
}

impl ClashCheck {
    /// The clashes as CSV, one a line; a line that says so when there are none. Lengths and
    /// positions are given in mm, `unit_mm` of them to a unit of the model.
    pub fn table(&self, parts: &[ClashPart], unit_mm: f64) -> String {
        let header = [
            "number",
            "clash",
            "part",
            "part_kind",
            "with",
            "with_kind",
            "depth_mm",
            "gap_mm",
            "needed_mm",
            "x_mm",
            "y_mm",
            "z_mm",
            "zone_x_mm",
            "zone_y_mm",
            "zone_z_mm",
        ];
        // Adding 0 makes a zero of a minus zero.
        let mm = |v: f64| format!("{:.1}", (v * unit_mm * 10.0).round() / 10.0 + 0.0);
        if self.clashes.is_empty() {
            let mut none = vec![String::new(); header.len()];
            (none[0], none[1]) = ("0".into(), "no clashes".into());
            return csv(&header, [none]);
        }
        csv(
            &header,
            self.clashes.iter().enumerate().map(|(k, c)| {
                let [a, b] = c.parts.map(|i| &parts[i]);
                let (what, depth, gap, needed) = match c.kind {
                    ClashKind::Overlap { depth, .. } => {
                        ("overlap", mm(depth), String::new(), String::new())
                    }
                    ClashKind::Through => {
                        ("pass through", String::new(), String::new(), String::new())
                    }
                    ClashKind::SamePlace { depth } => {
                        ("same place", mm(depth), String::new(), String::new())
                    }
                    ClashKind::TooClose { gap, needed } => {
                        ("too close", String::new(), mm(gap), mm(needed))
                    }
                };
                let place = c.at.to_array().map(mm);
                let mut row = vec![(k + 1).to_string(), what.to_string()];
                row.extend([&a.label, &a.kind, &b.label, &b.kind].map(String::clone));
                row.extend([depth, gap, needed]);
                row.extend(place);
                row.extend((c.zone[1] - c.zone[0]).to_array().map(mm));
                row
            }),
        )
    }
}

/// A position in the model's units, to the millimetre.
pub fn position(at: DVec3, unit_mm: f64) -> [String; 3] {
    let decimals = unit_mm.log10().round().clamp(0.0, 6.0) as usize;
    let one = 10f64.powi(decimals as i32);
    at.to_array()
        .map(|v| format!("{:.decimals$}", (v * one).round() / one + 0.0))
}

#[cfg(test)]
mod tests;
