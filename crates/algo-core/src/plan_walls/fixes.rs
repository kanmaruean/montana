//! Corrections by hand, a line of text each: what is meant, by its name on the marks or by a place on the
//! plan, then what to do with it.

use std::collections::{BTreeMap, BTreeSet};

use glam::DVec2;

use super::joints::Wall;
use super::runs::{Hole, Said, What};
use super::{Look, Names, Solved, bad};
use crate::error::Result;

/// A run of the plan, however walls are numbered.
pub(super) type RunKey = [i64; 4];

#[derive(Debug, Clone, PartialEq)]
pub(super) enum Edit {
    OtherSide,
    OtherHinge,
    Width(f64),
    Kind(What),
    /// Hinges on the left, or on the right, as seen by who pushes the door.
    Hinge(bool),
}

/// Changes of one opening, found by its wall and where on it its middle is.
#[derive(Debug, Clone, PartialEq)]
struct OnHole {
    run: RunKey,
    at: f64,
    /// None to close it.
    edits: Option<Vec<Edit>>,
}

/// All corrections, tied to the drawing.
#[derive(Debug, Clone, Default)]
pub(super) struct Fixed {
    pub gone: BTreeSet<RunKey>,
    pub thickness: BTreeMap<RunKey, f64>,
    /// Lines that stand by themselves and are walls all the same.
    pub kept: BTreeSet<RunKey>,
    /// Changes of openings, in the order they were asked for.
    steps: Vec<Step>,
}

#[derive(Debug, Clone)]
enum Step {
    Change(OnHole),
    /// A new opening: its wall, its middle on it, its width and what it is.
    Add(RunKey, f64, f64, Vec<Edit>),
}

/// How far a place may lie from what it means, in mm.
const REACH: f64 = 300.0;

const HOW: &str = "write `Wall 3: remove`, `Wall 3: thickness 150`, `Door 2: other side`, `Door 2: other hinge`, `Window 1: width 900`, `Opening 4: door_left`, `Opening 4: remove` (closes it), `3400, 1200: add door 900` or `3400, 1200: keep` (lines left out as furniture); a place `x, y` can stand for any name, and commas join several changes";

fn kind(word: &str) -> Option<Vec<Edit>> {
    Some(match word {
        "door" => vec![Edit::Kind(What::Door)],
        "door_left" => vec![Edit::Hinge(true)],
        "door_right" => vec![Edit::Hinge(false)],
        "door_double" => vec![Edit::Kind(What::Doors)],
        "window" => vec![Edit::Kind(What::Window)],
        "window_2_panes" => vec![Edit::Kind(What::Window2)],
        "window_3_panes" => vec![Edit::Kind(What::Window3)],
        "opening" => vec![Edit::Kind(What::Passage)],
        _ => return None,
    })
}

/// A wall or an opening of the plan.
enum Target {
    Wall(RunKey),
    Hole(RunKey, f64),
}

fn number(text: &str) -> Option<f64> {
    text.trim()
        .trim_end_matches("mm")
        .trim()
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
}

/// `3400, 1200`, with brackets or without.
fn place(text: &str) -> Option<DVec2> {
    let inner = text
        .trim()
        .trim_start_matches(['(', '['])
        .trim_end_matches([')', ']']);
    let parts: Vec<&str> = inner
        .split([',', ' '])
        .filter(|p| !p.trim().is_empty())
        .collect();
    match parts[..] {
        [x, y] => Some(DVec2::new(number(x)?, number(y)?)),
        _ => None,
    }
}

/// The corrections, one each.
pub(super) fn each(fixes: &[String]) -> impl Iterator<Item = &str> {
    fixes
        .iter()
        .flat_map(|f| f.lines())
        .map(str::trim)
        .filter(|f| !f.is_empty())
}

/// Add one correction to `out`, where `plain` is the plan as the ones before it left it.
pub(super) fn read(
    fix: &str,
    out: &mut Fixed,
    plain: &Solved,
    names: &Names,
    look: &Look,
) -> Result<()> {
    let wrong = |why: String| bad(format!("`fixes`: `{fix}`: {why}"));
    let (who, what) = fix
        .split_once(':')
        .ok_or_else(|| wrong(format!("there is no `:` after what it is about; {HOW}")))?;
    let what = what.trim().to_lowercase();
    let near = place(who).map(|p| p - look.plan.origin);
    let on_wall = |p: DVec2| -> Option<(&Wall, f64)> {
        let off = |w: &Wall| {
            let q = w.axis.place(p);
            let past = (w.s[0] - q.x).max(q.x - w.s[1]).max(0.0);
            (
                past.hypot((q.y.abs() - 0.5 * w.thickness).max(0.0)),
                q.y.abs(),
            )
        };
        let best = plain
            .walls
            .iter()
            .map(|w| (off(w), w))
            .min_by(|a, b| a.0.0.total_cmp(&b.0.0).then(a.0.1.total_cmp(&b.0.1)));
        best.filter(|(o, _)| o.0 <= REACH)
            .map(|(_, w)| (w, w.axis.place(p).x))
    };

    if let Some(rest) = what.strip_prefix("add ") {
        let p = near.ok_or_else(|| wrong(format!("say where with a place on a wall; {HOW}")))?;
        let mut words = rest.split_whitespace();
        let edits = words
            .next()
            .and_then(kind)
            .ok_or_else(|| wrong(format!("say what to add; {HOW}")))?;
        let width = words
            .next()
            .and_then(number)
            .filter(|w| *w >= 100.0)
            .ok_or_else(|| wrong(format!("say how wide it is in mm; {HOW}")))?;
        let mut edits = edits;
        let more = words.collect::<Vec<_>>().join(" ");
        for m in more.split(',').map(str::trim).filter(|m| !m.is_empty()) {
            edits.extend(
                change(m)
                    .ok_or_else(|| wrong(format!("`{m}` is no change of an opening; {HOW}")))?,
            );
        }
        let (w, s) = on_wall(p)
            .ok_or_else(|| wrong(format!("no wall is within {REACH} mm of that place")))?;
        out.steps.push(Step::Add(look.key(w.run), s, width, edits));
        return Ok(());
    }

    if what == "keep" {
        let p = near.ok_or_else(|| {
            wrong(format!(
                "say where with a place on what was left out; {HOW}"
            ))
        })?;
        let off = |run: usize| {
            let w = look.wall(run, None);
            let q = w.axis.place(p);
            (w.s[0] - q.x)
                .max(q.x - w.s[1])
                .max(0.0)
                .hypot((q.y.abs() - 0.5 * w.thickness).max(0.0))
        };
        let best = plain
            .dropped
            .iter()
            .map(|d| (off(d.0), d.0))
            .min_by(|a, b| a.0.total_cmp(&b.0));
        let (_, run) = best.filter(|b| b.0 <= REACH).ok_or_else(|| {
            wrong(format!(
                "nothing that was left out is within {REACH} mm of that place"
            ))
        })?;
        out.kept.insert(look.key(run));
        return Ok(());
    }

    let target = match near {
        Some(p) => {
            let hole = plain
                .walls
                .iter()
                .flat_map(|w| w.holes.iter().map(move |h| (w, h)))
                .find(|(w, h)| {
                    let q = w.axis.place(p);
                    q.x >= h.u[0] && q.x <= h.u[1] && q.y.abs() <= 0.5 * w.thickness + REACH
                });
            match hole {
                Some((w, h)) if !what.starts_with("thickness") => {
                    Target::Hole(look.key(w.run), 0.5 * (h.u[0] + h.u[1]))
                }
                _ => Target::Wall(
                    look.key(
                        on_wall(p)
                            .ok_or_else(|| {
                                wrong(format!("nothing is within {REACH} mm of that place"))
                            })?
                            .0
                            .run,
                    ),
                ),
            }
        }
        None => named(who, names)
            .ok_or_else(|| wrong(format!("there is no `{}`; {HOW}", who.trim())))?,
    };
    match target {
        Target::Wall(key) => {
            for part in what.split(',').map(str::trim) {
                match part.split_whitespace().collect::<Vec<_>>()[..] {
                    ["remove"] => {
                        out.gone.insert(key);
                    }
                    ["thickness", t] => {
                        let t = number(t)
                            .filter(|t| *t >= 1.0)
                            .ok_or_else(|| wrong(format!("`{t}` is no thickness in mm")))?;
                        out.thickness.insert(key, t);
                    }
                    _ => return Err(wrong(format!("`{part}` can't be done to a wall; {HOW}"))),
                }
            }
        }
        Target::Hole(run, at) => {
            let mut edits = Some(Vec::new());
            for part in what.split(',').map(str::trim) {
                if part == "remove" {
                    edits = None;
                    break;
                }
                let change = change(part)
                    .ok_or_else(|| wrong(format!("`{part}` can't be done to an opening; {HOW}")))?;
                edits.iter_mut().for_each(|e| e.extend(change.clone()));
            }
            out.steps.push(Step::Change(OnHole { run, at, edits }));
        }
    }
    Ok(())
}

fn change(part: &str) -> Option<Vec<Edit>> {
    match part.split_whitespace().collect::<Vec<_>>()[..] {
        ["other", "side"] => Some(vec![Edit::OtherSide]),
        ["other", "hinge"] => Some(vec![Edit::OtherHinge]),
        ["width", w] => number(w)
            .filter(|w| *w >= 100.0)
            .map(|w| vec![Edit::Width(w)]),
        [word] => kind(word),
        _ => None,
    }
}

/// `Wall 3`, `Door 2`, ... as the marks and the report call them.
fn named(who: &str, names: &Names) -> Option<Target> {
    let mut words = who.split_whitespace();
    let (word, number) = (words.next()?.to_lowercase(), words.next()?);
    // A part of a wall that others cross stands for all of it.
    let number: usize = number.split('.').next()?.parse().ok()?;
    if words.next().is_some() {
        return None;
    }
    if word == "wall" {
        return names
            .walls
            .iter()
            .find(|w| *w.1 == number)
            .map(|w| Target::Wall(*w.0));
    }
    names
        .holes
        .iter()
        .find(|h| h.2.to_lowercase() == word && h.3 == number)
        .map(|h| Target::Hole(h.0, h.1))
}

/// Change the openings of walls that are joined already.
pub(super) fn apply(walls: &mut [Wall], fixed: &Fixed, look: &Look) -> Result<()> {
    for step in &fixed.steps {
        match step {
            Step::Change(f) => {
                for w in walls.iter_mut().filter(|w| look.key(w.run) == f.run) {
                    let Some(k) = w
                        .holes
                        .iter()
                        .position(|h| f.at >= h.u[0] && f.at <= h.u[1])
                    else {
                        continue;
                    };
                    match &f.edits {
                        Some(edits) => edits.iter().for_each(|e| super::edit(&mut w.holes[k], e)),
                        None => {
                            w.holes.remove(k);
                        }
                    }
                }
            }
            Step::Add(run, at, width, edits) => {
                for w in walls.iter_mut().filter(|w| look.key(w.run) == *run) {
                    let mut h =
                        Hole::new([at - 0.5 * width, at + 0.5 * width], What::Door, Said::Hand);
                    edits.iter().for_each(|e| super::edit(&mut h, e));
                    w.holes.push(h);
                    w.holes.sort_by(|a, b| a.u[0].total_cmp(&b.u[0]));
                }
            }
        }
    }
    Ok(())
}
