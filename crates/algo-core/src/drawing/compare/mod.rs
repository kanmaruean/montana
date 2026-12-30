//! What changed from one issue of a drawing set to the next, and revision clouds round it.
//!
//! Two issues are compared as they are seen: each view of a sheet, thing by thing, in millimetres on
//! paper and with hidden layers left out. So the order of things in a file, how their lines are cut
//! into pieces, whether a dimension is one thing or its lines, and where a drawing lies in the model
//! make no difference. `things.rs` takes a drawing apart, `ink.rs` finds what one shows and the other
//! doesn't, `changes.rs` says what that is, and `clouds.rs` draws.

mod changes;
mod clouds;
mod ink;
#[cfg(test)]
mod tests;
mod things;

use std::collections::{BTreeMap, HashMap, HashSet};

use glam::{DAffine2, DVec2};

use super::dxf_read::{DxfSet, Run, read_dxf_set};
use super::{Drawing, Shape, bad, scale_label};
use crate::error::Result;
use changes::{Change, Found, Scene, TITLE_BLOCK, shift};
use ink::Lines;
use things::{Apart, Kind, Look, Names, Rect, Rules, Thing};

/// An issue of a drawing: one made here, or one read from a file.
#[derive(Debug, Clone)]
pub struct Issue {
    drawing: Drawing,
    /// Which entities were one thing in the file: of the model, and of each sheet.
    model: Vec<Run>,
    sheets: Vec<Vec<Run>>,
    notes: Vec<String>,
    /// Pictures in the model of a file are not read, so there is nothing to hold others against.
    has_pictures: bool,
}

impl Issue {
    pub fn new(drawing: Drawing) -> Self {
        Self { drawing, model: Vec::new(), sheets: Vec::new(), notes: Vec::new(), has_pictures: true }
    }

    /// The model and all sheets of a DXF file.
    pub fn from_dxf(bytes: &[u8]) -> Result<Self> {
        let DxfSet { drawing, model, sheets, notes } = read_dxf_set(bytes)?;
        let has_pictures = !notes.iter().any(|n| n.contains("IMAGE"));
        Ok(Self { drawing, model, sheets, notes, has_pictures })
    }

    pub fn drawing(&self) -> &Drawing {
        &self.drawing
    }
}

/// How to compare two issues.
#[derive(Debug, Clone, PartialEq)]
pub struct IssueSpec {
    /// Written in a triangle beside each cloud; none when empty.
    pub revision: String,
    /// The layer clouds go on. What lies on it already is of an issue before, and is not compared.
    pub layer: String,
    /// Layers that are not compared; `*` stands for any letters.
    pub skip_layers: Vec<String>,
    /// Two opposite corners of the title block, in millimetres on the paper: what it says is only
    /// listed. None goes by the layer of Montana's title blocks.
    pub title_area: Option<[DVec2; 2]>,
    /// Whether the revision table is only put on the new issue after this, so that its words are not
    /// missing in the title block.
    pub table_follows: bool,
    /// Sheets that have another number now, as new and old name; an empty old name is a new sheet.
    pub renumbered: Vec<(String, String)>,
    /// Attributes with a device's own number.
    pub id_tags: Vec<String>,
    /// What lies closer together than this on paper is at the same place, in millimetres.
    pub tolerance: f64,
}

impl Default for IssueSpec {
    fn default() -> Self {
        Self {
            revision: String::new(),
            layer: "REVISION-CLOUDS".into(),
            skip_layers: Vec::new(),
            title_area: None,
            table_follows: false,
            renumbered: Vec::new(),
            id_tags: vec!["ID".into()],
            tolerance: 0.1,
        }
    }
}

/// What became of a sheet.
#[derive(Debug, Clone, PartialEq)]
pub enum SheetState {
    /// In both issues; `was` is its name in the one before when that was another.
    Compared { was: Option<String> },
    New,
    /// Has the name of a sheet of the issue before, and hardly anything else of it.
    Redrawn,
    Removed,
}

/// One change of a sheet.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SheetChange {
    pub what: String,
    /// Whether a cloud shows where.
    pub clouded: bool,
}

impl SheetChange {
    /// Whether it is about the title block, which changes with every issue.
    fn is_title_block(&self) -> bool {
        self.what.starts_with(TITLE_BLOCK)
    }
}

/// A sheet and what changed on it.
#[derive(Debug, Clone, PartialEq)]
pub struct SheetChanges {
    pub name: String,
    pub state: SheetState,
    pub changes: Vec<SheetChange>,
    /// Lower left and upper right corners of its clouds on the paper.
    pub clouds: Vec<[DVec2; 2]>,
}

impl SheetChanges {
    /// In a few words, for a revision table: the first few changes.
    pub fn summary(&self) -> String {
        const MOST: usize = 6;
        match self.state {
            SheetState::New => return "New sheet".into(),
            SheetState::Redrawn => return "Drawn anew".into(),
            SheetState::Removed => return "Sheet removed".into(),
            SheetState::Compared { .. } => {}
        }
        // What has a cloud comes first, and what the title block says is in the title block.
        let mut told: Vec<&SheetChange> = self.changes.iter().filter(|c| !c.is_title_block()).collect();
        if told.iter().any(|c| c.clouded) {
            told.retain(|c| c.clouded);
        }
        let mut out = told.iter().take(MOST).map(|c| c.what.as_str()).collect::<Vec<_>>().join("; ");
        if told.len() > MOST {
            out += &format!("; {} more", told.len() - MOST);
        }
        if let (true, SheetState::Compared { was: Some(was) }) = (out.is_empty(), &self.state) {
            out = format!("Was sheet {was}");
        }
        let mut letters = out.chars();
        letters.next().map_or(String::new(), |c| c.to_uppercase().chain(letters).collect())
    }

    /// Whether it belongs in a revision table.
    pub fn is_changed(&self) -> bool {
        self.state != SheetState::Removed && !self.summary().is_empty()
    }

    /// `A-103: was A-102, 3 changes`.
    pub fn status(&self) -> String {
        let changes = match self.changes.iter().filter(|c| !c.is_title_block()).count() {
            0 if !self.changes.is_empty() => "only its title block changed".to_string(),
            0 => "nothing changed".to_string(),
            1 => "1 change".to_string(),
            n => format!("{n} changes"),
        };
        let what = match &self.state {
            SheetState::New => "new sheet".to_string(),
            SheetState::Redrawn => "drawn anew: hardly anything of the issue before is left, so it has no clouds".to_string(),
            SheetState::Removed => "no longer in the set".to_string(),
            SheetState::Compared { was: Some(was) } => format!("was {was}, {changes}"),
            SheetState::Compared { was: None } => changes,
        };
        format!("{}: {what}", self.name)
    }
}

/// Two issues compared.
#[derive(Debug, Clone)]
pub struct IssueChanges {
    /// The new issue with its clouds.
    pub drawing: Drawing,
    /// The sheets of the new issue in their order, then those that went.
    pub sheets: Vec<SheetChanges>,
    pub notes: Vec<String>,
}

/// A part of a paper with the model behind it, or a drawing without sheets: what is on the paper,
/// and what it shows of the model.
struct Page {
    name: String,
    paper: Rect,
    own: Vec<Thing>,
    title: Option<Rect>,
    views: Vec<View>,
}

struct View {
    place: Rect,
    to_paper: DAffine2,
    scale: f64,
    turn: f64,
    /// How many of its lines and texts show.
    things: Vec<Thing>,
}

struct Reader<'a> {
    spec: &'a IssueSpec,
    names: Names,
    /// The look of each layer, as either issue has it (`None` when scopes disagree).
    looks: [HashMap<usize, Option<Look>>; 2],
}

impl Reader<'_> {
    /// The pages of an issue. One without sheets is seen on paper the way `new` is, as a file doesn't say
    /// at what scale it is plotted.
    fn pages(&mut self, issue: &Issue, which: usize, new: &Drawing) -> Vec<Page> {
        let d = &issue.drawing;
        let skip = |layer: &str| {
            layer.eq_ignore_ascii_case(&self.spec.layer) || self.spec.skip_layers.iter().any(|p| super::matches_name(p, layer))
        };
        let rules = Rules { id_tags: &self.spec.id_tags, skip: &skip };
        let mut looks: HashMap<usize, Option<Look>> = HashMap::new();
        let mut add_looks = |iter: Vec<(usize, Look)>| {
            for (n, l) in iter {
                looks.entry(n).and_modify(|v| if *v != Some(l) { *v = None; }).or_insert(Some(l));
            }
        };
        let given = self.spec.title_area.map(|[a, b]| Rect::new(a.min(b), a.max(b)));
        let title = |a: &Apart, m: &DAffine2, paper: &Rect| {
            let found = || a.on_layer("TITLE-BLOCK", m).filter(|r| r.area() < 0.5 * paper.area()).map(|r| r.grown(0.1));
            given.or_else(found)
        };
        let mut out = Vec::new();
        if d.layouts.is_empty() {
            let scale = new.resolved_scale();
            let a = Apart::new(d, &issue.model, &|_| false, scale, &mut self.names);
            add_looks(a.looks().collect());
            let corner = new.page.map_or(DVec2::ZERO, |p| p.0);
            let m = DAffine2::from_scale(DVec2::splat(1.0 / scale)) * DAffine2::from_translation(-corner);
            let own = a.things(&m, None, &rules);
            let all = own.iter().map(|t| t.place).reduce(|a, b| a.with(&b)).unwrap_or(Rect::new(DVec2::ZERO, DVec2::ONE));
            // Without a sheet round it there is room for clouds on every side.
            let paper = new.page.map_or(all.grown(20.0), |p| Rect::new(DVec2::ZERO, p.1).with(&all));
            out.push(Page { name: String::new(), paper, title: title(&a, &m, &paper), own: Vec::new(), views: vec![View { place: paper, to_paper: m, scale, turn: 0.0, things: own }] });
        }
        let finest = d.layouts.iter().flat_map(|l| &l.viewports).map(|v| v.scale).fold(f64::INFINITY, f64::min);
        // The model as all views that hide the same layers see it.
        let mut seen: Vec<(&[String], Apart)> = Vec::new();
        for (n, l) in d.layouts.iter().enumerate() {
            let runs = issue.sheets.get(n).map_or(&[][..], Vec::as_slice);
            let sheet = Apart::new(&l.sheet, runs, &|_| false, 1.0, &mut self.names);
            add_looks(sheet.looks().collect());
            let paper = Rect::new(DVec2::ZERO, l.paper.size);
            let mut views = Vec::new();
            for v in &l.viewports {
                let k = seen.iter().position(|s| *s.0 == v.frozen).unwrap_or_else(|| {
                    let a = Apart::new(d, &issue.model, &|l| v.hides(l), finest, &mut self.names);
                    add_looks(a.looks().collect());
                    seen.push((&v.frozen, a));
                    seen.len() - 1
                });
                let (lo, hi) = v.corners();
                let place = Rect::new(lo, hi);
                let to_paper = v.transform();
                views.push(View { place, to_paper, scale: v.scale, turn: v.turn, things: seen[k].1.things(&to_paper, Some(&place), &rules) });
            }
            let own = sheet.things(&DAffine2::IDENTITY, Some(&paper), &rules);
            out.push(Page { name: l.name.clone(), paper, title: title(&sheet, &DAffine2::IDENTITY, &paper), own, views });
        }
        self.looks[which] = looks;
        out
    }
}

/// Find what changed from the issue `old` to `new`.
pub fn compare_issues(new: &Issue, old: &Issue, spec: &IssueSpec) -> Result<IssueChanges> {
    if !(spec.tolerance.is_finite() && (0.01..=5.0).contains(&spec.tolerance)) {
        return Err(bad(format!("the tolerance must be from 0.01 to 5 mm on paper, got {}", spec.tolerance)));
    }
    if new.drawing.layouts.is_empty() != old.drawing.layouts.is_empty() {
        let (with, without) = if old.drawing.layouts.is_empty() { ("new", "earlier") } else { ("earlier", "new") };
        return Err(bad(format!(
            "the {with} issue has sheets and the {without} one has none, so there is nothing to hold them against. Give both with their sheets (`drawing_layout`), or both without"
        )));
    }
    new.drawing.check()?;
    old.drawing.check()?;
    let mut reader = Reader { spec, names: Names::default(), looks: Default::default() };
    let (mut a, mut b) = (reader.pages(new, 0, &new.drawing), reader.pages(old, 1, &new.drawing));
    if !(new.has_pictures && old.has_pictures) {
        a.iter_mut().chain(&mut b).flat_map(|p| &mut p.views).for_each(|v| v.things.retain(|t| t.kind != Kind::Picture));
    }
    let restyled: HashSet<usize> = reader.looks[0]
        .iter()
        .filter_map(|(n, look)| (*look).zip(reader.looks[1].get(n).copied().flatten()).filter(|(a, b)| a != b).map(|_| *n))
        .collect();
    let pairs = matched(&a, &b, spec)?;
    let renamed: Vec<(String, String)> = pairs
        .iter()
        .enumerate()
        .filter_map(|(n, o)| o.map(|o| (b[o].name.clone(), a[n].name.clone())))
        .filter(|(old, new)| !old.eq_ignore_ascii_case(new) && !old.is_empty())
        .collect();
    let mut out = IssueChanges { drawing: new.drawing.clone(), sheets: Vec::new(), notes: Vec::new() };
    let (mut unread, mut lookalikes) = (Vec::new(), 0);
    for (n, page) in a.iter().enumerate() {
        let name = if page.name.is_empty() { "drawing".to_string() } else { page.name.clone() };
        let Some(o) = pairs[n] else {
            out.sheets.push(SheetChanges { name, state: SheetState::New, changes: Vec::new(), clouds: Vec::new() });
            continue;
        };
        let was = &b[o];
        let same_name = was.name.eq_ignore_ascii_case(&page.name);
        if !page.name.is_empty() && same_name && is_other(page, was) {
            out.sheets.push(SheetChanges { name, state: SheetState::Redrawn, changes: Vec::new(), clouds: Vec::new() });
            continue;
        }
        let state = SheetState::Compared { was: (!same_name).then(|| was.name.clone()) };
        let c = Comparer { spec, restyled: &restyled, renamed: &renamed };
        let found = c.sheet(page, was);
        for name in found.unread {
            if !unread.contains(&name) {
                unread.push(name);
            }
        }
        lookalikes += found.clouds;
        let clouds = clouds::joined(found.changes.iter().flat_map(|c| &c.places).copied(), &page.paper);
        let told = |c: &Change| match c.places.len() {
            0 | 1 => c.what.clone(),
            n => format!("{} ({n} places)", c.what),
        };
        let changes = found
            .changes
            .iter()
            .map(|c| SheetChange { what: told(c), clouded: c.places.iter().any(|r| r.lo.cmple(r.hi).all()) })
            .collect();
        out.draw(n, page, &clouds, spec)?;
        out.sheets.push(SheetChanges { name, state, changes, clouds: clouds.iter().map(|r| [r.lo, r.hi]).collect() });
    }
    for (_, page) in b.iter().enumerate().filter(|(o, _)| !pairs.contains(&Some(*o))) {
        out.sheets.push(SheetChanges { name: page.name.clone(), state: SheetState::Removed, changes: Vec::new(), clouds: Vec::new() });
    }
    let layers: Vec<&str> = {
        let mut all: Vec<&str> = restyled.iter().map(|n| reader.names.name(*n)).collect();
        all.sort_unstable_by_key(|a| a.to_uppercase());
        all
    };
    if !layers.is_empty() {
        out.notes.push(format!("these layers have another colour or line type now, which has no clouds: {}", layers.join(", ")));
    }
    if !unread.is_empty() {
        out.notes.push(format!("what these linked drawings show is not compared, as one of the issues holds only their path: {}", unread.join(", ")));
    }
    if lookalikes > 0 {
        out.notes.push(format!("{lookalikes} outlines that look like revision clouds of an issue before are left out"));
    }
    out.notes.extend(new.notes.iter().map(|n| format!("new issue: {n}")));
    out.notes.extend(old.notes.iter().map(|n| format!("earlier issue: {n}")));
    Ok(out)
}

impl IssueChanges {
    /// Put clouds on a sheet, or on the drawing itself when it has none.
    fn draw(&mut self, sheet: usize, page: &Page, clouds: &[Rect], spec: &IssueSpec) -> Result<()> {
        if clouds.is_empty() {
            return Ok(());
        }
        let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
        let layer = d.layer(clouds::layer(&spec.layer));
        let revision = spec.revision.trim();
        let all: Vec<&Thing> = page.own.iter().chain(page.views.iter().flat_map(|v| &v.things)).collect();
        let ink = Lines::new(all.iter().copied(), &page.paper, 0.1);
        let taken = |r: &Rect| ink.any_in(r) || clouds.iter().any(|c| c.meets(r)) || all.iter().flat_map(|t| &t.texts).any(|t| t.place.meets(r));
        let mut marks: Vec<Rect> = Vec::new();
        for c in clouds {
            d.push(layer, clouds::cloud(c));
            if !revision.is_empty() {
                let mark = clouds::mark(c, revision, &page.paper, |r| !taken(r) && !marks.iter().any(|m| m.meets(r)));
                marks.extend(mark[0].bounds(1.0).map(|(lo, hi)| Rect::new(lo, hi)));
                mark.into_iter().for_each(|s| d.push(layer, s));
            }
        }
        if !self.drawing.layouts.is_empty() {
            return self.drawing.put_on_sheet(sheet, &d);
        }
        let view = &page.views[0];
        let corner = self.drawing.page.map_or(DVec2::ZERO, |p| p.0);
        let scale = self.drawing.resolved_scale();
        let layer = self.drawing.layer(clouds::layer(&spec.layer));
        for e in d.entities {
            let mut shape = e.shape.scaled(view.scale).moved(corner);
            if let Shape::Text { height, .. } = &mut shape {
                *height *= view.scale / scale;
            }
            self.drawing.push(layer, shape);
        }
        Ok(())
    }
}

/// What is on a sheet, whatever its place: for telling sheets that are the same from others.
fn features(page: &Page, only_words: bool) -> BTreeMap<String, usize> {
    let mut out: BTreeMap<String, usize> = BTreeMap::new();
    let title = |r: &Rect| page.title.is_some_and(|t| r.within(&t));
    for t in page.own.iter().chain(page.views.iter().flat_map(|v| &v.things)) {
        if only_words {
            for w in t.texts.iter().filter(|w| !w.key.eq_ignore_ascii_case(&things::key(&page.name))) {
                *out.entry(w.key.to_uppercase()).or_default() += 1;
            }
        } else if !title(&t.place) && !matches!(t.kind, Kind::Note | Kind::Cloud) {
            let size = t.place.size().round();
            *out.entry(format!("{:?} {} {} {}", t.kind, t.name.to_uppercase(), size.x, size.y)).or_default() += 1;
        }
    }
    out
}

/// How much two sheets have in common, from 0 to 1; none when neither has anything.
fn common(a: &BTreeMap<String, usize>, b: &BTreeMap<String, usize>) -> Option<f64> {
    let all: usize = a.values().chain(b.values()).sum();
    let both: usize = a.iter().filter_map(|(k, n)| b.get(k).map(|m| n.min(m))).sum();
    (all > 0).then_some(2.0 * both as f64 / all as f64)
}

/// Whether hardly anything a sheet shows, its title block apart, is on the other at any scale.
fn is_other(new: &Page, old: &Page) -> bool {
    let shown = |p: &Page, scaled: bool| {
        let (mut words, mut lines): (BTreeMap<String, usize>, BTreeMap<String, usize>) = Default::default();
        for v in &p.views {
            for t in v.things.iter().filter(|t| !p.title.is_some_and(|area| t.place.within(&area))) {
                t.texts.iter().for_each(|w| *words.entry(w.key.to_uppercase()).or_default() += 1);
                let size = t.place.size() * if scaled { v.scale } else { 1.0 };
                *lines.entry(format!("{:?} {:.0} {:.0}", t.kind, size.x, size.y)).or_default() += 1;
            }
        }
        (words, lines)
    };
    let count = |p: &Page| p.views.iter().map(|v| v.things.len()).sum::<usize>();
    count(new).min(count(old)) > 5
        && [false, true].into_iter().all(|scaled| {
            let ((new_words, new_lines), (old_words, old_lines)) = (shown(new, scaled), shown(old, scaled));
            common(&new_lines, &old_lines).unwrap_or(1.0) < 0.1 && common(&new_words, &old_words).unwrap_or(0.0) < 0.5
        })
}

/// For each new sheet the old one it was: by name where that is what it still shows, or else by what is
/// on it.
fn matched(new: &[Page], old: &[Page], spec: &IssueSpec) -> Result<Vec<Option<usize>>> {
    let mut out: Vec<Option<usize>> = vec![None; new.len()];
    let mut is_new = vec![false; new.len()];
    let find = |pages: &[Page], name: &str, which: &str| {
        pages.iter().position(|p| p.name.eq_ignore_ascii_case(name.trim())).ok_or_else(|| {
            let names: Vec<&str> = pages.iter().map(|p| p.name.as_str()).collect();
            bad(format!("`renumbered`: the {which} issue has no sheet '{}'; its sheets are {}", name.trim(), names.join(", ")))
        })
    };
    for (now, was) in &spec.renumbered {
        let n = find(new, now, "new")?;
        if was.trim().is_empty() { is_new[n] = true } else { out[n] = Some(find(old, was, "earlier")?) }
    }
    // Words that every sheet has, such as the client's name, tell nothing apart.
    let words = |pages: &[Page]| pages.iter().map(|p| features(p, true)).collect::<Vec<_>>();
    let (mut new_words, mut old_words) = (words(new), words(old));
    let everywhere: Vec<String> = match new_words.first() {
        Some(first) if new.len().max(old.len()) > 1 => {
            first.keys().filter(|k| new_words.iter().chain(&old_words).all(|p| p.contains_key(*k))).cloned().collect()
        }
        _ => Vec::new(),
    };
    new_words.iter_mut().chain(&mut old_words).for_each(|p| p.retain(|k, _| !everywhere.contains(k)));
    let lines = |pages: &[Page]| pages.iter().map(|p| features(p, false)).collect::<Vec<_>>();
    let (new_lines, old_lines) = (lines(new), lines(old));
    let mut scores: Vec<(f64, bool, usize, usize)> = Vec::new();
    for n in (0..new.len()).filter(|n| out[*n].is_none() && !is_new[*n]) {
        for o in (0..old.len()).filter(|o| !out.contains(&Some(*o))) {
            let same_name = new[n].name.eq_ignore_ascii_case(&old[o].name);
            let (l, w) = (common(&new_lines[n], &old_lines[o]), common(&new_words[n], &old_words[o]));
            let score = match (l, w) {
                (Some(l), Some(w)) => 0.5 * (l + w),
                (l, w) => l.or(w).unwrap_or(0.0),
            };
            let alike = score >= 0.6 && l.unwrap_or(1.0) >= 0.4 && w.unwrap_or(1.0) >= 0.4;
            if alike || same_name {
                scores.push((score + if same_name { 0.05 } else { 0.0 }, alike, n, o));
            }
        }
    }
    // Those with much in common first; a name alone counts for what is left.
    scores.sort_by(|a, b| b.1.cmp(&a.1).then(b.0.total_cmp(&a.0)));
    for (_, _, n, o) in scores {
        if out[n].is_none() && !out.contains(&Some(o)) {
            out[n] = Some(o);
        }
    }
    Ok(out)
}

struct Comparer<'a> {
    spec: &'a IssueSpec,
    restyled: &'a HashSet<usize>,
    renamed: &'a [(String, String)],
}

/// How a view of the issue before lies on one of the new issue.
struct Fit {
    old: usize,
    /// From the paper of the issue before to the new one.
    onto: DAffine2,
    score: f64,
}

impl Comparer<'_> {
    fn sheet(&self, new: &Page, old: &Page) -> Found {
        let mut out = Found::default();
        let fits = self.fits(new, old);
        let mut moves = Vec::new();
        let many = new.views.len().max(old.views.len()) > 1;
        for (n, fit) in fits.iter().enumerate() {
            let view = &new.views[n];
            let name = if many { format!("the view at {}", scale_label(view.scale)) } else { "the view".to_string() };
            let Some(fit) = fit else {
                let what = view.things.iter().map(|t| t.place).reduce(|a, b| a.with(&b)).map(|r| r.common(&view.place));
                merge(&mut out, vec![Change { what: format!("{name} is new"), places: vec![what.unwrap_or(view.place)] }]);
                continue;
            };
            let was = &old.views[fit.old];
            let (things, place) = if fit.onto == DAffine2::IDENTITY {
                (was.things.clone(), was.place)
            } else {
                (was.things.iter().map(|t| t.moved(&fit.onto)).collect(), was.place.moved(&fit.onto))
            };
            let window = view.place.common(&place);
            let is_other_view = fit.onto != DAffine2::IDENTITY;
            if is_other_view {
                moves.push(fit.onto);
                let sheet = !new.name.is_empty();
                let what = if (was.scale / view.scale - 1.0).abs() > 1e-6 {
                    Some(format!("{name} was at {}", scale_label(was.scale)))
                } else if (was.turn - view.turn).abs() > 1e-4 {
                    Some(format!("{name} is turned differently"))
                } else if was.place.middle().distance(view.place.middle()) > 1.0 {
                    Some(format!("{name} stands elsewhere on the sheet"))
                } else if (view.place.middle() - place.middle()).length() > 1.0 {
                    Some(format!("{name} shows another part of the model"))
                } else {
                    None
                };
                merge(&mut out, what.filter(|_| sheet).map(|what| Change { what, places: Vec::new() }).into_iter().collect());
            }
            let scene = Scene {
                new: view.things.clone(),
                old: things,
                window,
                // Without sheets the title block lies in the model.
                title: if new.name.is_empty() { self.title(new, old) } else { None },
                scale: Some(view.scale),
                is_other_view,
                restyled: self.restyled,
                renamed: self.renamed,
                table_follows: self.spec.table_follows,
                near: self.spec.tolerance,
            };
            let mut found = scene.compare();
            gather(&mut found, &scene);
            // A key plan beside the title block shows small what a cloud goes round elsewhere.
            if !new.name.is_empty() && self.title(new, old).is_some_and(|t| view.place.within(&t.grown(1.0))) {
                found.changes.iter_mut().for_each(|c| c.places.clear());
            }
            out.clouds += found.clouds;
            out.unread.append(&mut found.unread);
            merge(&mut out, found.changes);
        }
        for (o, view) in old.views.iter().enumerate() {
            if !fits.iter().flatten().any(|f| f.old == o) {
                merge(&mut out, vec![Change { what: format!("the view at {} is removed", scale_label(view.scale)), places: Vec::new() }]);
            }
        }
        // What was put on the paper over a view went with it.
        let ink = Lines::new(&new.own, &new.paper, 0.5);
        let go = |t: &Thing| {
            let stays = ink.bare(t, &new.paper, None, &|_| true);
            moves.iter().map(|m| t.moved(m)).find(|moved| stays.is_some() && !ink.bare(moved, &new.paper, None, &|_| true).is_some())
        };
        let on_paper: Vec<Thing> = old.own.iter().map(|t| go(t).unwrap_or_else(|| t.clone())).collect();
        let scene = Scene {
            new: new.own.clone(),
            old: on_paper,
            window: new.paper,
            title: self.title(new, old),
            scale: None,
            is_other_view: false,
            restyled: self.restyled,
            renamed: self.renamed,
            // Notes and marks are often placed by hand.
            table_follows: self.spec.table_follows,
            near: self.spec.tolerance.max(0.3),
        };
        if !new.name.is_empty() {
            let mut found = scene.compare();
            out.clouds += found.clouds;
            out.unread.append(&mut found.unread);
            merge(&mut out, found.changes);
        }
        out
    }

    fn title(&self, new: &Page, old: &Page) -> Option<Rect> {
        match (new.title, old.title) {
            (Some(a), Some(b)) => Some(a.with(&b)),
            (a, b) => a.or(b),
        }
    }

    /// Which view of the old sheet each new one was, and how it lies on it.
    fn fits(&self, new: &Page, old: &Page) -> Vec<Option<Fit>> {
        const ENOUGH: f64 = 0.3;
        let near = self.spec.tolerance;
        let mut all: Vec<(usize, Fit)> = Vec::new();
        for (n, view) in new.views.iter().enumerate() {
            let ink = Lines::new(&view.things, &view.place, near);
            for (o, was) in old.views.iter().enumerate() {
                let over = {
                    let common = view.place.common(&was.place);
                    if common.lo.cmple(common.hi).all() { common.area() / view.place.area().max(was.place.area()).max(1e-9) } else { 0.0 }
                };
                let score = |onto: &DAffine2| -> Option<f64> {
                    let window = view.place.common(&was.place.moved(onto));
                    if !window.lo.cmplt(window.hi).all() {
                        return None;
                    }
                    let (mut bare, mut of) = (0, 0);
                    // A part of a big view is enough to tell.
                    let every = was.things.len().div_ceil(2000).max(1);
                    for t in was.things.iter().step_by(every) {
                        let b = ink.bare(&if *onto == DAffine2::IDENTITY { t.clone() } else { t.moved(onto) }, &window, None, &|_| true);
                        bare += b.points.len();
                        of += b.of;
                    }
                    (of > 0).then_some(1.0 - bare as f64 / of as f64)
                };
                if view.things.is_empty() || was.things.is_empty() {
                    if over > 0.5 {
                        all.push((n, Fit { old: o, onto: DAffine2::IDENTITY, score: over }));
                    }
                    continue;
                }
                let same_scale = (view.scale / was.scale - 1.0).abs() < 1e-6;
                let mut best = Fit { old: o, onto: DAffine2::IDENTITY, score: if same_scale { score(&DAffine2::IDENTITY).unwrap_or(0.0) } else { 0.0 } };
                if best.score < 0.98 {
                    let by_model = view.to_paper * was.to_paper.inverse();
                    let turned: Vec<Thing> = was.things.iter().map(|t| t.moved(&by_model)).collect();
                    let by_things = shift(&view.things, &turned, near).map(|by| DAffine2::from_translation(by) * by_model);
                    for onto in std::iter::once(by_model).chain(by_things) {
                        let s = score(&onto).unwrap_or(0.0);
                        if s > best.score + 0.02 {
                            best = Fit { old: o, onto, score: s };
                        }
                    }
                }
                // Views that lie at one place belong together, if nothing fits better.
                if same_scale && best.score < ENOUGH && over > 0.5 {
                    best = Fit { old: o, onto: DAffine2::IDENTITY, score: 0.5 * ENOUGH };
                }
                best.score += 0.05 * over;
                if best.score >= 0.5 * ENOUGH && (best.score >= ENOUGH || over > 0.5) {
                    all.push((n, best));
                }
            }
        }
        all.sort_by(|a, b| b.1.score.total_cmp(&a.1.score));
        let mut out: Vec<Option<Fit>> = new.views.iter().map(|_| None).collect();
        for (n, fit) in all {
            if out[n].is_none() && !out.iter().flatten().any(|f: &Fit| f.old == fit.old) {
                out[n] = Some(fit);
            }
        }
        out
    }
}

/// Add changes to those found before; the same one seen in another view is told once.
fn merge(out: &mut Found, changes: Vec<Change>) {
    for c in changes {
        match out.changes.iter_mut().find(|o| o.what == c.what) {
            Some(o) => o.places.extend(c.places),
            None => out.changes.push(c),
        }
    }
}

/// One cloud for a view of which most changed, in place of many.
fn gather(found: &mut Found, scene: &Scene) {
    let places: Vec<Rect> = found.changes.iter().flat_map(|c| &c.places).copied().collect();
    let all = scene.new.iter().chain(&scene.old).map(|t| t.place.common(&scene.window)).filter(|r| r.lo.cmple(r.hi).all());
    let Some(all) = all.reduce(|a, b| a.with(&b)) else { return };
    let covered: f64 = places.iter().map(Rect::area).sum();
    if places.len() > 5 && covered > 0.6 * all.area() {
        found.changes.iter_mut().filter(|c| !c.places.is_empty()).for_each(|c| c.places = vec![all]);
    }
}

