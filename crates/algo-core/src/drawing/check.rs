//! Looking a drawing over before it is issued: texts that run over equipment, marks or other texts,
//! marks that point to sheets or views that aren't there, and equipment that no note names.
//!
//! Every sheet is looked at as it plots ([`Drawing::view_of`]), so what counts is what its viewports
//! show, at their scales and without their hidden layers. Each shape there is traced back to the entity
//! and the block it comes from, which tells what it is.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use glam::{DAffine2, DVec2};

use super::equipment::EQUIPMENT_VIEWS;
use super::equipment_list::{ends_in, natural, plural};
use super::flat::Origins;
use super::sheet_view::{From, Seen};
use super::text::{lay_lines, line_width};
use super::{Align, Block, Drawing, Entity, Insert, Layer, Letters, Linetype, Shape, VAlign, bad, join_sheets, matches_name, sheet, tidy};
use crate::error::Result;
use crate::fabrication::csv;

mod boxes;

use boxes::{Box2, Grid, Hit};

/// How often equipment of one kind needs a note.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum NotesFor {
    /// Not at all: this is not checked.
    Nothing,
    /// Once in the whole set.
    Set,
    /// Once on every sheet that shows it.
    #[default]
    Sheet,
    /// Once in every viewport that shows it.
    View,
    /// On every single one.
    Each,
}

/// What to check, and what to go by. `*` in names stands for any letters.
#[derive(Debug, Clone)]
pub struct CheckSpec {
    /// The blocks that are equipment, by the name of the block or of the equipment; empty for those
    /// that are known to be, by having an ID or as they were made as equipment.
    pub equipment: Vec<String>,
    /// Blocks that are none.
    pub skip_blocks: Vec<String>,
    /// Attributes with the number of a device.
    pub id_tags: Vec<String>,
    /// Attributes of marks and view titles with the number of a view, that of its sheet, and its title.
    pub number_tags: Vec<String>,
    pub sheet_tags: Vec<String>,
    pub title_tags: Vec<String>,
    /// Sheets that marks may point to though they are not in the drawing.
    pub other_sheets: Vec<String>,
    pub notes_for: NotesFor,
    /// Things may run this far into each other, in paper millimetres.
    pub tolerance: f64,
    /// Findings to leave out: `one | other` by what they name, or one of the two alone.
    pub ignore: Vec<String>,
}

impl Default for CheckSpec {
    fn default() -> Self {
        let words = |w: &str| vec![w.to_string()];
        Self {
            equipment: Vec::new(),
            skip_blocks: Vec::new(),
            id_tags: words("ID"),
            number_tags: words("NUMBER"),
            sheet_tags: words("SHEET"),
            title_tags: words("TITLE"),
            other_sheets: Vec::new(),
            notes_for: NotesFor::default(),
            tolerance: 0.3,
            ignore: Vec::new(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Problem {
    TextOverMark,
    TextOverEquipment,
    TextOverText,
    /// A mark names a sheet that isn't there.
    NoSheet,
    /// The sheet is there, but has no such view.
    NoView,
    /// Equipment that nothing says the name of.
    NoNote,
}

impl Problem {
    pub fn name(self) -> &'static str {
        match self {
            Self::TextOverMark => "text over mark",
            Self::TextOverEquipment => "text over equipment",
            Self::TextOverText => "text over text",
            Self::NoSheet => "no such sheet",
            Self::NoView => "no such view",
            Self::NoNote => "no note",
        }
    }
}

/// Where on a sheet something was found.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FoundAt {
    /// Its place in [`DrawingCheck::sheets`].
    pub sheet: usize,
    /// The corners of the box around it, in millimetres from the paper's lower left corner.
    pub corners: [DVec2; 2],
    /// Its middle in the model, for what is seen through a viewport.
    pub model: Option<DVec2>,
}

impl FoundAt {
    pub fn middle(&self) -> DVec2 {
        0.5 * (self.corners[0] + self.corners[1])
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Finding {
    pub problem: Problem,
    /// What is wrong, and what it is with.
    pub what: String,
    pub with: String,
    /// The same as a sentence.
    pub words: String,
    /// Everywhere it is to be seen, the first sheet first.
    pub at: Vec<FoundAt>,
}

#[derive(Debug, Clone, Default)]
pub struct DrawingCheck {
    /// The names of the sheets looked at; one without a name for a drawing without sheets.
    pub sheets: Vec<String>,
    pub findings: Vec<Finding>,
    /// What could not be told.
    pub not_checked: Vec<String>,
    /// What was looked at and what was left out.
    pub report: Vec<String>,
    /// The drawing with a red box round everything found, numbered like the findings.
    pub marked: Drawing,
}

impl DrawingCheck {
    /// A finding with where it is, in one line.
    pub fn line(&self, f: &Finding) -> String {
        let Some(first) = f.at.first() else { return f.words.clone() };
        let at = first.middle().round();
        let mut line = format!("at {}, {} mm: {}", tidy(at.x), tidy(at.y), f.words);
        if !self.sheets[first.sheet].is_empty() {
            line = format!("{} {line}", self.sheets[first.sheet]);
        }
        let more = f.at.len() - 1;
        if more > 0 {
            let mut on: Vec<&str> = f.at[1..].iter().map(|a| self.sheets[a.sheet].as_str()).collect();
            on.dedup();
            line += &match on[..] {
                [one] if one == self.sheets[first.sheet] => format!(" (and {} there)", plural(more, "more place", "more places")),
                _ => format!(" (also on {})", on.join(", ")),
            };
        }
        line
    }

    /// The findings as CSV, a line for every place.
    pub fn table(&self) -> String {
        let header = ["number", "problem", "sheet", "x_mm", "y_mm", "what", "with", "finding", "model_x", "model_y"];
        let round = |x: f64| tidy((x * 10.0).round() / 10.0).to_string();
        let rows = self.findings.iter().enumerate().flat_map(|(n, f)| {
            f.at.iter().map(move |a| {
                let model = a.model.map_or([String::new(), String::new()], |m| [round(m.x), round(m.y)]);
                let (at, [x, y]) = (a.middle(), model);
                let sheet = self.sheets[a.sheet].clone();
                vec![(n + 1).to_string(), f.problem.name().into(), sheet, round(at.x), round(at.y), f.what.clone(), f.with.clone(), f.words.clone(), x, y]
            })
        });
        csv(&header, rows)
    }
}

/// Look over drawings, taken together as one set.
pub fn check_drawing(drawings: &[&Drawing], spec: &CheckSpec) -> Result<DrawingCheck> {
    if !(spec.tolerance.is_finite() && spec.tolerance >= 0.0) {
        return Err(bad(format!("tolerance_mm must be 0 or more, got {}", spec.tolerance)));
    }
    let ignore = spec.ignore.iter().map(|t| Ignore::read(t)).collect::<Result<Vec<_>>>()?;
    let set = match drawings {
        [one] => (*one).clone(),
        _ => {
            if drawings.iter().any(|d| d.layouts.is_empty()) {
                return Err(bad("several drawings are checked as one set only when all have sheets (`drawing_layout`); check one without sheets on its own"));
            }
            join_sheets(drawings)?
        }
    };
    set.check()?;
    let mut look = Look { spec, sheets: Vec::new(), findings: Vec::new(), not_checked: Vec::new(), twice: 0, others: BTreeMap::new(), matched: vec![false; spec.equipment.len()], linked_marks: 0 };
    look.see(&set);
    look.overlaps();
    look.pointers(&set);
    look.notes();
    look.done(set, &ignore)
}

/// A finding to leave out.
struct Ignore {
    text: String,
    sides: Vec<String>,
}

impl Ignore {
    fn read(text: &str) -> Result<Self> {
        let sides: Vec<String> = text.split('|').map(|s| s.trim().to_string()).collect();
        if sides.len() > 2 || sides.iter().any(String::is_empty) {
            return Err(bad(format!("something to ignore is two names with `|` between them, such as `SP-01 | PENDANT*`, or one alone; got '{text}'")));
        }
        Ok(Self { text: text.trim().to_string(), sides })
    }

    fn fits(&self, f: &Finding) -> bool {
        match &self.sides[..] {
            [a, b] => [(a, b), (b, a)].iter().any(|(a, b)| matches_name(a, &f.what) && matches_name(b, &f.with)),
            [one, ..] => matches_name(one, &f.what) || matches_name(one, &f.with),
            [] => false,
        }
    }
}

/// A view that a mark points to.
#[derive(Debug, Clone, PartialEq)]
struct Target {
    number: String,
    sheet: String,
}

impl Target {
    fn name(&self) -> String {
        match (self.number.as_str(), self.sheet.as_str()) {
            (n, "") => n.to_string(),
            ("", s) => s.to_string(),
            (n, s) => format!("{n}/{s}"),
        }
    }

    fn number_is(&self, other: &str) -> bool {
        plainly(&self.number) == plainly(other)
    }

    /// A dash in place of a sheet stands for the one the mark is on.
    fn is_here(&self) -> bool {
        matches!(self.sheet.as_str(), "" | "-" | "\u{2013}" | "\u{2014}")
    }
}

/// What a block is.
#[derive(Debug, Clone, PartialEq)]
enum Is {
    Mark(Vec<Target>),
    Title(Target, String),
    /// Equipment of a kind, with the number of the device.
    Equipment(String, Option<String>),
    Other,
}

/// What a thing on a sheet is.
#[derive(Debug, Clone, PartialEq)]
enum Kind {
    Text,
    /// A dimension.
    Size,
    Block(Is),
}

/// One line of a text on a sheet.
struct Word {
    thing: usize,
    text: String,
    place: Box2,
}

/// Something on a sheet that has a name.
struct Thing {
    kind: Kind,
    /// Whether it is in the model, and the number of its entity there or on the paper.
    top: (bool, usize),
    /// The viewport it is seen through.
    view: Option<usize>,
    /// The external reference it is in, if any.
    linked: bool,
    /// All it says.
    text: String,
    /// Points on the paper its leaders lead to.
    tips: Vec<DVec2>,
    /// The shapes of the sheet that are its lines, and the corners around them.
    lines: Vec<usize>,
    corners: Option<[DVec2; 2]>,
    text_corners: Option<[DVec2; 2]>,
    /// The middle of its block shows.
    middle_seen: bool,
}

/// A sheet as it was looked at.
struct Sheet {
    name: String,
    view: Drawing,
    things: Vec<Thing>,
    words: Vec<Word>,
    /// From the paper to the model through each viewport.
    to_model: Vec<DAffine2>,
    /// What attributes of the paper's blocks, such as those of a title block, say its number is.
    numbers: Vec<String>,
}

struct Look<'s> {
    spec: &'s CheckSpec,
    sheets: Vec<Sheet>,
    findings: Vec<Found>,
    not_checked: Vec<String>,
    /// Texts that lie on one that says the same.
    twice: usize,
    /// Blocks not taken for equipment, and how many there are.
    others: BTreeMap<String, BTreeSet<usize>>,
    /// Which patterns in `spec.equipment` matched at least one block.
    matched: Vec<bool>,
    /// Marks in references.
    linked_marks: usize,
}

/// A finding, and what tells that one on another sheet is the same.
struct Found {
    finding: Finding,
    /// The entities it is about, when all are in the model.
    model: Option<[usize; 2]>,
}

fn is_word(text: &str) -> bool {
    text.chars().any(char::is_alphanumeric)
}

fn one_line(text: &str) -> String {
    text.split_whitespace().collect::<Vec<_>>().join(" ")
}

/// The words of a text in capitals, whatever stands between them.
fn spaced(text: &str) -> String {
    let words: Vec<String> = text.split(|c: char| !c.is_alphanumeric()).filter(|w| !w.is_empty()).map(str::to_uppercase).collect();
    words.join(" ")
}

/// A text in quotes, cut when it is long.
fn quoted(text: &str) -> String {
    const LONG: usize = 48;
    if text.chars().count() <= LONG {
        return format!("\"{text}\"");
    }
    let cut: String = text.chars().take(LONG - 3).collect();
    format!("\"{}...\"", cut.trim_end())
}

/// The name equipment has whichever side a block shows.
fn equipment_name(block: &Block) -> &str {
    if let Some(side) = block.side.as_ref().filter(|s| !s.view.is_empty()) {
        return &side.of;
    }
    let name = &block.name;
    let end = |v: &str| ["-", "_", " "].iter().find_map(|gap| ends_in(name, &format!("{gap}{v}")));
    EQUIPMENT_VIEWS.iter().find_map(|v| end(v).map(|at| &name[..at])).unwrap_or(name)
}

/// The number of a sheet or view as people compare them: `A 01`, `A-01` and `a1` are one.
fn plainly(number: &str) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    let mut last = None;
    for c in number.chars().flat_map(char::to_uppercase) {
        let kind = if c.is_ascii_digit() { 1 } else { c.is_alphabetic() as usize * 2 };
        match out.last_mut() {
            _ if kind == 0 && matches!(c, ' ' | '-' | '_' | '\u{2013}') => {}
            Some(run) if last == Some(kind) => run.push(c),
            _ => out.push(c.into()),
        }
        last = Some(kind);
    }
    let plain = |run: String| if run.starts_with('0') { format!("{:0>1}", run.trim_start_matches('0')) } else { run };
    out.into_iter().map(plain).collect()
}

/// The number after one of `tags`: `NUMBER` is the first and `NUMBER2` the second.
fn nth_of(tag: &str, tags: &[String]) -> Option<usize> {
    tags.iter().find_map(|t| {
        let t = t.trim();
        if tag.eq_ignore_ascii_case(t) {
            return Some(1);
        }
        let more = tag.get(t.len()..)?;
        if !tag.get(..t.len())?.eq_ignore_ascii_case(t) || !more.bytes().all(|b| b.is_ascii_digit()) {
            return None;
        }
        more.parse().ok().filter(|n| (2..=99).contains(n))
    })
}

impl CheckSpec {
    fn fits(&self, patterns: &[String], block: &Block) -> bool {
        patterns.iter().any(|p| matches_name(p, &block.name) || matches_name(p, equipment_name(block)))
    }

    fn what_is(&self, insert: &Insert, linked: bool) -> Is {
        let block = &*insert.block;
        if block.link.is_some() || self.fits(&self.skip_blocks, block) {
            return Is::Other;
        }
        let said = insert.said();
        let id = self.id_tags.iter().find_map(|t| said.iter().find(|s| s.0.eq_ignore_ascii_case(t.trim())));
        let equipment = || {
            let id = id.map(|s| s.1.clone()).filter(|id| is_word(id) && !id.contains('?'));
            Is::Equipment(equipment_name(block).to_string(), id)
        };
        if self.fits(&self.equipment, block) {
            return equipment();
        }
        if let Some(mark) = self.mark(insert, &said) {
            return mark;
        }
        let has_id = id.is_some()
            || block.attributes.iter().any(|a| self.id_tags.iter().any(|t| a.tag.eq_ignore_ascii_case(t.trim())));
        let known = has_id || block.side.as_ref().is_some_and(|s| !s.view.is_empty());
        if self.equipment.is_empty() && known && !insert.on_paper && !linked { equipment() } else { Is::Other }
    }

    /// A mark or the title of a view: a block with the number of a view and, unless it is one of
    /// Montana's own, its sheet, and little else.
    fn mark(&self, insert: &Insert, said: &[(&str, String, bool)]) -> Option<Is> {
        const OWN: [&str; 3] = ["ELEVATION-MARK*", "SECTION-MARK*", "VIEW-TITLE*"];
        if matches_name("*TITLE*BLOCK*", &insert.block.name) {
            return None;
        }
        let mut pointers: BTreeMap<usize, Target> = BTreeMap::new();
        let (mut title, mut more, mut sheeted) = (None, 0, false);
        for (tag, value, _) in said {
            let blank = || Target { number: String::new(), sheet: String::new() };
            if let Some(n) = nth_of(tag, &self.number_tags) {
                pointers.entry(n).or_insert_with(blank).number = value.clone();
            } else if let Some(n) = nth_of(tag, &self.sheet_tags) {
                sheeted = true;
                pointers.entry(n).or_insert_with(blank).sheet = value.clone();
            } else if self.title_tags.iter().any(|t| t.trim().eq_ignore_ascii_case(tag)) {
                title = Some(value.clone());
            } else {
                more += 1;
            }
        }
        let numbered = said.iter().any(|s| nth_of(s.0, &self.number_tags).is_some());
        let own = insert.on_paper || OWN.iter().any(|n| matches_name(n, &insert.block.name));
        if !numbered || !(sheeted || own) || more > 1 {
            return None;
        }
        let mut pointers: Vec<Target> = pointers.into_values().collect();
        match title {
            Some(title) => Some(Is::Title(pointers.swap_remove(0), title)),
            None => {
                pointers.retain(|p| !p.name().is_empty());
                Some(Is::Mark(pointers))
            }
        }
    }
}

/// A flat drawing's shapes, traced to what they are parts of.
struct Traced<'d> {
    drawing: &'d Drawing,
    origins: Origins<'d>,
    /// For every block, the one it counts as a part of, whether it is in a reference, and what it is.
    blocks: Vec<(usize, bool, Is)>,
}

impl<'d> Traced<'d> {
    fn new(drawing: &'d Drawing, origins: Origins<'d>, spec: &CheckSpec) -> Self {
        let mut blocks: Vec<(usize, bool, Is)> = Vec::new();
        for (n, p) in origins.placed.iter().enumerate() {
            let outer = p.inside.map(|i| &blocks[i]);
            let linked = p.insert.block.link.is_some() || outer.is_some_and(|o| o.1);
            // What is in a device or a mark is a part of it.
            let whole = outer.map(|o| (o.0, &blocks[o.0].2)).filter(|(_, is)| **is != Is::Other);
            let own = match whole {
                Some((of, _)) => (of, linked, Is::Other),
                None => (n, linked, spec.what_is(p.insert, linked)),
            };
            blocks.push(own);
        }
        Self { drawing, origins, blocks }
    }

    /// The entity a shape belongs to, and the block it counts as a part of.
    fn of(&self, shape: usize) -> (usize, Option<usize>) {
        let (entity, block) = self.origins.of[shape];
        (entity, block.map(|b| self.blocks[b].0))
    }
}

/// What a sheet is put together from: the model as each set of hidden layers leaves it, and the paper.
struct Sources<'a, 'd> {
    paper: Option<&'a Traced<'d>>,
    /// For every viewport, the model through it and the way to the paper.
    views: Vec<(&'a Traced<'d>, DAffine2, Option<[DVec2; 2]>)>,
}

impl Look<'_> {
    /// Find everything there is on every sheet.
    fn see(&mut self, set: &Drawing) {
        if set.layouts.is_empty() {
            return self.see_drawing(set);
        }
        let mut models: Vec<(&[String], Traced)> = Vec::new();
        let mut seen: Vec<Seen> = Vec::new();
        for v in set.layouts.iter().flat_map(|l| &l.viewports) {
            if !models.iter().any(|m| m.0 == v.frozen) {
                let (flat, origins) = set.flat_with_origins(&|l| v.hides(l), Some(set.fine()));
                models.push((&v.frozen, Traced::new(set, origins, self.spec)));
                seen.push(Seen::new(&v.frozen, std::borrow::Cow::Owned(flat)));
            }
        }
        for layout in &set.layouts {
            let (view, from) = set.view_of(layout, &mut seen);
            let paper = Traced::new(&layout.sheet, layout.sheet.flat_with_origins(&|_| false, None).1, self.spec);
            let of = |frozen: &Vec<String>| models.iter().find(|m| m.0 == frozen).map(|m| &m.1);
            let views = layout.viewports.iter().filter_map(|v| Some((of(&v.frozen)?, v.transform(), Some(v.corners().into()))));
            let sources = Sources { paper: Some(&paper), views: views.collect() };
            self.look_at(layout.name.clone(), view, &from, &sources);
        }
    }

    /// A drawing without sheets is one sheet itself, as it plots at its scale.
    fn see_drawing(&mut self, set: &Drawing) {
        let (flat, origins) = set.flat_with_origins(&|_| false, None);
        let scale = set.resolved_scale();
        let corner = set.page.map(|p| p.0).or(set.bounds().map(|b| b.0)).unwrap_or_default();
        let to_paper = DAffine2::from_scale(DVec2::splat(1.0 / scale)) * DAffine2::from_translation(-corner);
        let mut view = Drawing { layers: flat.layers.clone(), plot_scale: 1.0, ..Drawing::default() };
        let mut from = Vec::new();
        for (n, e) in flat.entities.iter().enumerate() {
            let paper = e.scale.unwrap_or(scale);
            let letters = flat.letters_of(e);
            for part in e.shape.drawn_in(paper, letters).iter() {
                let shape = part.transformed(&to_paper, 0.01);
                view.entities.push(Entity { shape, scale: Some(paper / scale), letters: Some(letters), ..*e });
                from.push(From::View(0, n));
            }
        }
        let traced = Traced::new(set, origins, self.spec);
        self.look_at(String::new(), view, &from, &Sources { paper: None, views: vec![(&traced, to_paper, None)] });
    }

    fn look_at(&mut self, name: String, view: Drawing, from: &[From], sources: &Sources) {
        let mut sheet = Sheet {
            name,
            things: Vec::new(),
            words: Vec::new(),
            to_model: sources.views.iter().map(|v| v.1.inverse()).collect(),
            numbers: Vec::new(),
            view: Drawing::default(),
        };
        let mut known: HashMap<(Option<usize>, usize, Option<usize>), usize> = HashMap::new();
        for (n, (e, from)) in view.entities.iter().zip(from).enumerate() {
            let (traced, through, shape) = match *from {
                From::Paper => continue,
                From::Sheet(k) => match sources.paper {
                    Some(paper) => (paper, None, k),
                    None => continue,
                },
                From::View(v, k) => (sources.views[v].0, Some(v), k),
            };
            if !view.layers[e.layer].plotted {
                continue;
            }
            let (entity, block) = traced.of(shape);
            let at = *known.entry((through, entity, block)).or_insert_with(|| {
                sheet.things.push(self.meet(traced, entity, block, through, sources));
                sheet.things.len() - 1
            });
            let letters = view.letters_of(e);
            let scale = e.scale.unwrap_or(1.0);
            for part in e.shape.drawn_in(scale, letters).iter() {
                if let Shape::Text { .. } = part {
                    sheet.write(at, part, scale, letters);
                } else if let Some((lo, hi)) = part.bounds_in(scale, letters) {
                    let t = &mut sheet.things[at];
                    if t.lines.last() != Some(&n) {
                        t.lines.push(n);
                    }
                    let c = t.corners.get_or_insert([lo, hi]);
                    *c = [c[0].min(lo), c[1].max(hi)];
                }
            }
        }
        if let Some(paper) = sources.paper {
            sheet.numbers = numbers_in(paper);
        }
        sheet.view = view;
        self.sheets.push(sheet);
    }

    /// Something met on a sheet for the first time.
    fn meet(&mut self, traced: &Traced, entity: usize, block: Option<usize>, through: Option<usize>, sources: &Sources) -> Thing {
        let shape = &traced.drawing.entities[entity].shape;
        let view = through.map(|v| &sources.views[v]);
        let holds = |p: DVec2| view.and_then(|v| v.2).is_none_or(|[lo, hi]| p.cmpge(lo).all() && p.cmple(hi).all());
        let mut thing = Thing {
            kind: if matches!(shape, Shape::Dimension(_)) { Kind::Size } else { Kind::Text },
            top: (through.is_some(), entity),
            view: through,
            linked: block.is_some_and(|b| traced.blocks[b].1),
            text: String::new(),
            tips: Vec::new(),
            lines: Vec::new(),
            corners: None,
            text_corners: None,
            middle_seen: true,
        };
        if let Some(b) = block {
            let placed = &traced.origins.placed[b];
            let is = traced.blocks[b].2.clone();
            let middle = placed.to_drawing.transform_point2(placed.insert.block.middle());
            thing.middle_seen = holds(view.map_or(middle, |v| v.1.transform_point2(middle)));
            if matches!(is, Is::Equipment(..)) {
                let eq = equipment_name(&placed.insert.block);
                for (p, hit) in self.spec.equipment.iter().zip(&mut self.matched) {
                    if matches_name(p, &placed.insert.block.name) || matches_name(p, eq) {
                        *hit = true;
                    }
                }
            }
            if is == Is::Other && through.is_some() && !thing.linked && !placed.insert.on_paper {
                self.others.entry(placed.insert.block.name.clone()).or_default().insert(entity);
            }
            thing.kind = Kind::Block(is);
            return thing;
        }
        let tips = match shape {
            Shape::Leader { tip, .. } => vec![*tip],
            Shape::Note(n) => n.tips.clone(),
            _ => Vec::new(),
        };
        let tips = tips.into_iter().map(|t| view.map_or(t, |v| v.1.transform_point2(t)));
        thing.tips = tips.filter(|t| holds(*t)).collect();
        thing
    }
}

/// The numbers a sheet has by the blocks on its paper: `DRAWING_NO` of a title block.
fn numbers_in(paper: &Traced) -> Vec<String> {
    let says = |tag: &str| {
        let tag = tag.to_uppercase();
        ["SHEET", "DRAWING", "DWG", "NUMBER"].iter().any(|w| tag.contains(w))
            && !["TITLE", "SIZE", "DATE", "SCALE", "REV", "PROJECT", "TOTAL"].iter().any(|w| tag.contains(w))
    };
    let blocks = paper.origins.placed.iter().zip(&paper.blocks).filter(|(_, b)| b.2 == Is::Other);
    blocks.flat_map(|(p, _)| p.insert.said()).filter(|s| says(s.0) && is_word(&s.1)).map(|s| s.1).collect()
}

impl Sheet {
    /// Note the lines of a text.
    fn write(&mut self, thing: usize, shape: &Shape, scale: f64, letters: Letters) {
        let Shape::Text { at, height, text, angle, align, valign } = shape else { return };
        let size = height * scale;
        let across = size * letters.stretch_of(text);
        if !(size > 0.0 && across > 0.0) {
            return;
        }
        let turn = DVec2::from_angle(*angle);
        for (start, line) in lay_lines(text, *align, *valign) {
            let said = line.trim();
            if !is_word(said) {
                continue;
            }
            let left = start.x + line_width(&line[..line.len() - line.trim_start().len()]);
            let from = DVec2::new(left * across, start.y * size);
            let half = 0.5 * DVec2::new(line_width(said) * across, size);
            let place = Box2 { middle: *at + turn.rotate(from + half), half, along: turn };
            let [lo, hi] = place.corners();
            let c = self.things[thing].text_corners.get_or_insert([lo, hi]);
            *c = [c[0].min(lo), c[1].max(hi)];
            let whole = &mut self.things[thing].text;
            if !whole.is_empty() {
                whole.push(' ');
            }
            whole.push_str(&one_line(said));
            self.words.push(Word { thing, text: one_line(said), place });
        }
    }

    /// What to call a thing, a word of it standing for a text in a block.
    fn name(&self, thing: usize, word: Option<&Word>) -> String {
        let t = &self.things[thing];
        match (&t.kind, word) {
            (Kind::Text | Kind::Size, _) => t.text.clone(),
            (Kind::Block(Is::Mark(p)), _) => p.iter().map(Target::name).collect::<Vec<_>>().join(", "),
            (Kind::Block(Is::Title(p, title)), _) => format!("{} {title}", p.number).trim().to_string(),
            (Kind::Block(Is::Equipment(kind, id)), _) => id.as_ref().map_or(kind.clone(), |id| format!("{kind} {id}")),
            (Kind::Block(Is::Other), Some(w)) => w.text.clone(),
            (Kind::Block(Is::Other), None) => t.text.clone(),
        }
    }

    /// The same in a sentence. `word` is what of it is in the way.
    fn called(&self, thing: usize, word: Option<&Word>) -> String {
        let name = self.name(thing, word);
        match (&self.things[thing].kind, word) {
            (Kind::Text, _) | (Kind::Block(Is::Other), _) => quoted(&name),
            (Kind::Size, _) => format!("the dimension {}", quoted(&name)),
            (Kind::Block(Is::Mark(_)), _) => format!("the mark {name}"),
            (Kind::Block(Is::Title(..)), _) => format!("the view title {}", quoted(&name)),
            (Kind::Block(Is::Equipment(..)), Some(w)) => format!("the {} of {name}", quoted(&w.text)),
            (Kind::Block(Is::Equipment(..)), None) => name,
        }
    }

    fn is_mark(&self, thing: usize) -> bool {
        matches!(self.things[thing].kind, Kind::Block(Is::Mark(_) | Is::Title(..)))
    }

    fn found_at(&self, sheet: usize, corners: [DVec2; 2], view: Option<usize>) -> FoundAt {
        let model = view.map(|v| self.to_model[v].transform_point2(0.5 * (corners[0] + corners[1])));
        FoundAt { sheet, corners, model }
    }

    /// What of its texts lies on what else, by the two things.
    fn overlaps(&self, tolerance: f64, twice: &mut usize) -> BTreeMap<(usize, usize), Hit> {
        let mut hits: BTreeMap<(usize, usize), Hit> = BTreeMap::new();
        let mut add = |over: usize, on: usize, word: usize, with: Option<usize>, zone: [DVec2; 2]| {
            let key = if hits.contains_key(&(on, over)) { (on, over) } else { (over, on) };
            let hit = hits.entry(key).or_insert(Hit { word, with, zone });
            hit.zone = [hit.zone[0].min(zone[0]), hit.zone[1].max(zone[1])];
        };
        // Things of one entity belong together, whoever made the block.
        let apart = |a: usize, b: usize| self.things[a].top != self.things[b].top;
        let grid = Grid::new(self.words.iter().map(|w| w.place.corners()));
        for (n, w) in self.words.iter().enumerate() {
            for m in grid.near(w.place.corners()).into_iter().filter(|m| *m > n) {
                let other = &self.words[m];
                if !apart(w.thing, other.thing) || w.place.depth_in(&other.place) <= tolerance {
                    continue;
                }
                if w.text == other.text && w.place.is_like(&other.place, tolerance.max(0.1)) {
                    *twice += 1;
                    continue;
                }
                add(w.thing, other.thing, n, Some(m), w.place.shared(&other.place));
            }
        }
        for (on, t) in self.things.iter().enumerate() {
            let area = match &t.kind {
                Kind::Block(Is::Equipment(..)) => false,
                Kind::Block(Is::Mark(_) | Is::Title(..)) => true,
                _ => continue,
            };
            for e in t.lines.iter().map(|l| &self.view.entities[*l]) {
                let scale = e.scale.unwrap_or(1.0);
                for part in e.shape.drawn_in(scale, self.view.letters_of(e)).iter() {
                    let Some((lo, hi)) = part.bounds_in(scale, Letters::default()) else { continue };
                    let near = grid.near([lo, hi]);
                    if near.is_empty() {
                        continue;
                    }
                    let outlines = part.outlines(0.05);
                    for n in near {
                        let w = &self.words[n];
                        if apart(w.thing, on)
                            && let Some(inner) = w.place.shrunk(tolerance)
                            && outlines.iter().any(|(points, closed)| inner.meets(points, *closed, area && *closed))
                        {
                            let [a, b] = w.place.corners();
                            add(w.thing, on, n, None, [a.max(lo.min(b)), b.min(hi.max(a))]);
                        }
                    }
                }
            }
        }
        hits
    }
}

impl Look<'_> {
    /// Add a finding, or the place of one that is there already.
    fn add(&mut self, finding: Finding, model: Option<[usize; 2]>) {
        let near = |a: &FoundAt, b: &FoundAt| match (a.model, b.model) {
            (Some(p), Some(q)) => p.distance(q) <= 0.5 * (a.corners[1] - a.corners[0]).length().max(1.0) * self.scale_at(a),
            _ => false,
        };
        let same = |f: &Found| {
            let (a, b) = (&f.finding, &finding);
            let alike = a.problem == b.problem && a.what == b.what && a.with == b.with;
            // Marks to one place are one mistake wherever they are; texts only when they are the same.
            alike && match a.problem {
                Problem::NoSheet | Problem::NoView | Problem::NoNote => true,
                _ => model.is_some() && f.model == model && near(&a.at[0], &b.at[0]),
            }
        };
        let known = self.findings.iter().position(same);
        match known {
            Some(k) => {
                // Viewports that lie on each other can show one thing twice in one place.
                let there = &mut self.findings[k].finding.at;
                let new = |a: &FoundAt| !there.iter().any(|b| a.sheet == b.sheet && a.middle().distance(b.middle()) < 0.5);
                let new: Vec<FoundAt> = finding.at.into_iter().filter(new).collect();
                there.extend(new);
            }
            None => self.findings.push(Found { finding, model }),
        }
    }

    /// Model millimetres for one of the paper where something was found.
    fn scale_at(&self, at: &FoundAt) -> f64 {
        let ways = &self.sheets[at.sheet].to_model;
        ways.iter().map(|m| m.matrix2.x_axis.length()).fold(0.0, f64::max)
    }

    /// Texts that run over something.
    fn overlaps(&mut self) {
        for n in 0..self.sheets.len() {
            let mut twice = 0;
            let hits = self.sheets[n].overlaps(self.spec.tolerance, &mut twice);
            self.twice += twice;
            let mut found = Vec::new();
            for ((over, on), hit) in hits {
                let s = &self.sheets[n];
                let marks = [s.is_mark(over), s.is_mark(on)];
                let word = &s.words[hit.word];
                let with = hit.with.map(|w| &s.words[w]);
                // What is covered comes second: a mark, and not the text that lies on it.
                let turned = marks[0] && !marks[1] && with.is_some();
                let ((a, a_word), (b, b_word)) = if turned { ((on, with), (over, Some(word))) } else { ((over, Some(word)), (on, with)) };
                let problem = match with {
                    _ if s.is_mark(b) => Problem::TextOverMark,
                    None => Problem::TextOverEquipment,
                    Some(_) => Problem::TextOverText,
                };
                let does = if problem == Problem::TextOverMark { "covers" } else { "runs over" };
                let words = format!("{} {does} {}", s.called(a, a_word), s.called(b, b_word));
                let things = [&s.things[a], &s.things[b]];
                let view = things.iter().find_map(|t| t.view);
                let model = (things[0].top.0 && things[1].top.0).then_some([things[0].top.1, things[1].top.1]);
                let finding = Finding { problem, what: s.name(a, a_word), with: s.name(b, b_word), words, at: vec![s.found_at(n, hit.zone, view)] };
                found.push((finding, model));
            }
            found.into_iter().for_each(|(f, model)| self.add(f, model));
        }
    }

    /// The sheets that go by a number: by their name, by what comes first in it, or by their title
    /// block.
    fn sheets_called(&self, number: &str) -> Vec<usize> {
        let number = plainly(number);
        let named = |s: &Sheet| {
            let name = s.name.trim();
            let heads = name.char_indices().filter(|(_, c)| c.is_whitespace() || ":,(_".contains(*c)).map(|(at, _)| &name[..at]);
            heads.chain([name]).any(|head| plainly(head) == number)
        };
        let own = |s: &Sheet| s.numbers.iter().any(|n| plainly(n) == number);
        let by_name: Vec<usize> = (0..self.sheets.len()).filter(|n| named(&self.sheets[*n])).collect();
        if by_name.is_empty() { (0..self.sheets.len()).filter(|n| own(&self.sheets[*n])).collect() } else { by_name }
    }

    /// Marks that point nowhere.
    fn pointers(&mut self, set: &Drawing) {
        let mut titles: Vec<(usize, Target)> = Vec::new();
        for (n, s) in self.sheets.iter().enumerate() {
            for t in &s.things {
                if let Kind::Block(Is::Title(p, _)) = &t.kind
                    && is_word(&p.number)
                {
                    titles.push((n, p.clone()));
                }
            }
        }
        let has = |on: &dyn Fn(usize) -> bool, p: &Target| titles.iter().any(|(n, t)| on(*n) && p.number_is(&t.number));
        let numbers = |on: &dyn Fn(usize) -> bool| {
            let mut all: Vec<&str> = titles.iter().filter(|(n, _)| on(*n)).map(|(_, t)| t.number.as_str()).collect();
            all.sort_by(|a, b| natural(a, b));
            all.dedup();
            all.join(", ")
        };
        let other = |sheet: &str| {
            let even = |t: &str| t.replace(['-', '_'], " ");
            self.spec.other_sheets.iter().any(|p| matches_name(p, sheet) || matches_name(&even(p), &even(sheet)))
        };
        let mut found: Vec<Finding> = Vec::new();
        let mut unsure: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
        let mut linked = 0;
        for (n, s) in self.sheets.iter().enumerate() {
            for t in &s.things {
                let (pointers, title) = match &t.kind {
                    Kind::Block(Is::Mark(p)) => (p.iter().collect::<Vec<_>>(), None),
                    Kind::Block(Is::Title(p, title)) => (vec![p], Some(title)),
                    _ => continue,
                };
                if t.linked {
                    linked += 1;
                    continue;
                }
                if !t.middle_seen {
                    continue;
                }
                let at = || vec![s.found_at(n, t.corners.or(t.text_corners).unwrap_or_default(), t.view)];
                for p in pointers {
                    let name = p.name();
                    if p.is_here() {
                        // Its view is on this sheet, or on another when nothing says which.
                        let here = |k: usize| k == n;
                        let anywhere = |_: usize| true;
                        if title.is_some() || !is_word(&p.number) || has(&here, p) || (p.sheet.is_empty() && has(&anywhere, p)) {
                            continue;
                        }
                        if titles.is_empty() {
                            unsure.entry("there are no view titles with numbers to find them by".into()).or_default().insert(name);
                            continue;
                        }
                        let there = numbers(&here);
                        if !p.sheet.is_empty() && there.is_empty() && !s.name.is_empty() {
                            unsure.entry(format!("sheet {} has no view titles with numbers", s.name)).or_default().insert(name);
                            continue;
                        }
                        let only = if there.is_empty() { String::new() } else { format!("; those on this sheet are {there}") };
                        let words = format!("the mark {name} points to a view that isn't there{only}");
                        found.push(Finding { problem: Problem::NoView, what: name, with: s.name.clone(), words, at: at() });
                        continue;
                    }
                    if other(&p.sheet) {
                        continue;
                    }
                    if set.layouts.is_empty() {
                        // The titles say which sheet this is.
                        let named: Vec<&Target> = titles.iter().map(|t| &t.1).filter(|t| plainly(&t.sheet) == plainly(&p.sheet)).collect();
                        if title.is_none() && named.is_empty() {
                            unsure.entry("the drawing has no sheets (`drawing_layout`) to look for them".into()).or_default().insert(name);
                        } else if title.is_none() && is_word(&p.number) && !named.iter().any(|t| p.number_is(&t.number)) {
                            let mut have: Vec<&str> = named.iter().map(|t| t.number.as_str()).collect();
                            have.sort_by(|a, b| natural(a, b));
                            have.dedup();
                            let words = format!("the mark {name} points to a view that {} doesn't have; it has {}", p.sheet, have.join(", "));
                            found.push(Finding { problem: Problem::NoView, what: name, with: p.sheet.clone(), words, at: at() });
                        }
                        continue;
                    }
                    let sheets = self.sheets_called(&p.sheet);
                    if sheets.is_empty() {
                        let words = match title {
                            Some(title) => format!("the view title {} gives its sheet as {}, and there is no such sheet", quoted(title), p.sheet),
                            None => format!("the mark {name} points to sheet {}, which isn't there", p.sheet),
                        };
                        found.push(Finding { problem: Problem::NoSheet, what: name, with: p.sheet.clone(), words, at: at() });
                        continue;
                    }
                    let on = |k: usize| sheets.contains(&k);
                    if title.is_some() || !is_word(&p.number) || has(&on, p) {
                        continue;
                    }
                    let there = numbers(&on);
                    if there.is_empty() {
                        unsure.entry(format!("sheet {} has no view titles with numbers", p.sheet)).or_default().insert(name);
                        continue;
                    }
                    let words = format!("the mark {name} points to a view that {} doesn't have; it has {there}", p.sheet);
                    found.push(Finding { problem: Problem::NoView, what: name, with: p.sheet.clone(), words, at: at() });
                }
            }
        }
        self.linked_marks = linked;
        for (why, marks) in unsure {
            let marks: Vec<String> = marks.into_iter().collect();
            self.not_checked.push(format!("whether what {} to is there: {why}", if marks.len() == 1 { format!("the mark {} points", marks[0]) } else { format!("the marks {} point", marks.join("; ")) }));
        }
        found.into_iter().for_each(|f| self.add(f, None));
    }

    /// Equipment that no note names.
    fn notes(&mut self) {
        /// As near as this, a text belongs to what it stands beside, in millimetres.
        const BESIDE: f64 = 5.0;
        /// A leader may end this far from what it points at.
        const REACH: f64 = 1.0;
        if self.spec.notes_for == NotesFor::Nothing {
            return;
        }
        let with_sheets = self.sheets.iter().any(|s| !s.name.is_empty());
        // What a legend on the paper of some sheet shows has a name.
        let on_paper = |s: &'_ Sheet| -> Vec<String> {
            let of = |t: &Thing| match &t.kind {
                Kind::Block(Is::Equipment(kind, _)) if !t.top.0 => Some(kind.to_uppercase()),
                _ => None,
            };
            s.things.iter().filter_map(of).collect()
        };
        let legend: HashSet<String> = if with_sheets { self.sheets.iter().flat_map(on_paper).collect() } else { HashSet::new() };
        // For each kind in each part of the set that needs its own note: how many, and the first.
        type Group = (String, usize, usize, usize);
        let mut groups: BTreeMap<Group, (usize, String, usize, usize)> = BTreeMap::new();
        let mut named: HashSet<Group> = HashSet::new();
        for (n, s) in self.sheets.iter().enumerate() {
            let tips: Vec<DVec2> = s.things.iter().filter(|t| t.text.is_empty() || is_word(&t.text)).flat_map(|t| t.tips.iter().copied()).collect();
            // What notes say, to look for the names of models.
            let notes: Vec<String> = s.things.iter().filter(|t| t.kind == Kind::Text).map(|t| format!(" {} ", spaced(&t.text))).collect();
            let written = |kind: &str| {
                let model = kind.bytes().any(|b| b.is_ascii_digit()) && kind.chars().any(char::is_alphabetic);
                model && self.spec.notes_for != NotesFor::Each && notes.iter().any(|n| n.contains(&format!(" {} ", spaced(kind))))
            };
            for (k, t) in s.things.iter().enumerate() {
                let Kind::Block(Is::Equipment(kind, _)) = &t.kind else { continue };
                let Some([lo, hi]) = t.corners.filter(|_| t.top.0 && t.middle_seen) else { continue };
                let key = kind.to_uppercase();
                let group = match self.spec.notes_for {
                    NotesFor::Set | NotesFor::Nothing => (key.clone(), 0, 0, 0),
                    NotesFor::Sheet => (key.clone(), n, 0, 0),
                    NotesFor::View => (key.clone(), n, t.view.unwrap_or(0), 0),
                    NotesFor::Each => (key.clone(), n, t.view.unwrap_or(0), k),
                };
                groups.entry(group.clone()).or_insert((0, kind.clone(), n, k)).0 += 1;
                let beside = |w: &Word| {
                    let of = &s.things[w.thing];
                    let label = of.kind == Kind::Text && of.tips.is_empty() || of.kind == Kind::Block(Is::Other);
                    let [a, b] = w.place.corners();
                    let gap = (a - hi).max(lo - b).max(DVec2::ZERO);
                    label && of.top.0 && w.text.chars().any(char::is_alphabetic) && gap.length() <= BESIDE
                };
                let pointed = |p: &DVec2| p.cmpge(lo - REACH).all() && p.cmple(hi + REACH).all();
                if is_word(&t.text) || legend.contains(&key) || tips.iter().any(pointed) || s.words.iter().any(beside) || written(kind) {
                    named.insert(group);
                }
            }
        }
        let mut found = Vec::new();
        for (group, (many, kind, n, k)) in groups {
            if named.contains(&group) {
                continue;
            }
            let s = &self.sheets[n];
            let t = &s.things[k];
            let words = match self.spec.notes_for {
                NotesFor::Each => format!("{} has no note", s.called(k, None)),
                _ if many == 1 => format!("{kind} has no note"),
                _ => format!("{kind} has no note on any of the {many} there"),
            };
            let what = if self.spec.notes_for == NotesFor::Each { s.name(k, None) } else { kind };
            let finding = Finding { problem: Problem::NoNote, what, with: String::new(), words, at: vec![s.found_at(n, t.corners.unwrap_or_default(), t.view)] };
            found.push(finding);
        }
        let each = matches!(self.spec.notes_for, NotesFor::Each);
        for f in found {
            // Every single one is a finding of its own.
            if each { self.findings.push(Found { finding: f, model: None }) } else { self.add(f, None) }
        }
    }

    /// The findings in the order of the sheets, and what else there is to say.
    fn done(mut self, set: Drawing, ignore: &[Ignore]) -> Result<DrawingCheck> {
        let mut left_out = vec![0; ignore.len()];
        self.findings.retain(|f| match ignore.iter().position(|i| i.fits(&f.finding)) {
            Some(k) => {
                left_out[k] += 1;
                false
            }
            None => true,
        });
        let mut findings: Vec<Finding> = self.findings.into_iter().map(|f| f.finding).collect();
        for f in &mut findings {
            f.at.sort_by_key(|a| a.sheet);
        }
        // Down the sheet, line by line, as it is read.
        let order = |f: &Finding| (f.at[0].sheet, f.problem, (-f.at[0].middle().y / 10.0).round() as i64, f.at[0].middle().x.round() as i64);
        findings.sort_by_key(order);

        let count = |is: &dyn Fn(&Thing) -> bool| self.sheets.iter().flat_map(|s| &s.things).filter(|t| is(t)).count();
        let block = |t: &Thing, is: fn(&Is) -> bool| matches!(&t.kind, Kind::Block(b) if is(b));
        let texts: usize = self.sheets.iter().map(|s| s.words.len()).sum();
        let marks = count(&|t| block(t, |b| matches!(b, Is::Mark(_))));
        let titles = count(&|t| block(t, |b| matches!(b, Is::Title(..))));
        let devices = count(&|t| t.top.0 && block(t, |b| matches!(b, Is::Equipment(..))));
        let names: Vec<&str> = self.sheets.iter().map(|s| s.name.as_str()).collect();
        let mut report = vec![match names[..] {
            [""] => "the drawing was checked as one sheet, as it has none of its own".to_string(),
            _ => format!("{} checked: {}", plural(names.len(), "sheet", "sheets"), names.join(", ")),
        }];
        report.push(format!(
            "there are {}, {}, {} and {} on what was checked, those on several sheets or in several views counted each time",
            plural(texts, "line of text", "lines of text"),
            plural(marks, "mark", "marks"),
            plural(titles, "view title", "view titles"),
            plural(devices, "piece of equipment", "pieces of equipment")
        ));
        if self.twice > 0 {
            report.push(format!("{} on one that says the same, which looks like one text; not counted as findings", plural(self.twice, "text lies", "texts lie")));
        }
        if self.linked_marks > 0 {
            report.push(format!("{} in external references; where those point was not looked at", plural(self.linked_marks, "mark is", "marks are")));
        }
        if !self.others.is_empty() && self.spec.equipment.is_empty() {
            let mut list: Vec<String> = self.others.iter().take(12).map(|(name, of)| format!("{name} ({})", of.len())).collect();
            if self.others.len() > 12 {
                list.push(format!("and {} more", self.others.len() - 12));
            }
            let line = format!("blocks not taken for equipment, as they have no ID and were not made by `equipment_blocks`: {}; name those that are equipment in `equipment`", list.join(", "));
            if devices == 0 { self.not_checked.push(line) } else { report.push(line) }
        }
        for (p, hit) in self.spec.equipment.iter().zip(&self.matched) {
            if !hit {
                self.not_checked.push(format!("no block on the sheets is called {p}"));
            }
        }
        for (i, n) in ignore.iter().zip(&left_out) {
            report.push(format!("`{}` left out {}", i.text, plural(*n, "finding", "findings")));
        }
        let sheets = self.sheets.into_iter().map(|s| (s.name, s.to_model)).collect::<Vec<_>>();
        let marked = marked(set, &findings, &sheets);
        let sheets = sheets.into_iter().map(|s| s.0).collect();
        Ok(DrawingCheck { sheets, findings, not_checked: self.not_checked, report, marked })
    }
}

/// The layer the boxes round findings go on.
const MARKED: &str = "DRAWING-CHECK";

/// The drawing with a numbered red box round every finding.
fn marked(mut set: Drawing, findings: &[Finding], sheets: &[(String, Vec<DAffine2>)]) -> Drawing {
    const ROOM: f64 = 1.5;
    const NUMBER: f64 = 3.5;
    let model = set.layouts.is_empty();
    let scale = set.resolved_scale();
    for (n, f) in findings.iter().enumerate() {
        for a in &f.at {
            let [lo, hi] = a.corners;
            let (lo, hi) = (lo - ROOM, hi + ROOM);
            let on = |d: &mut Drawing, to: DAffine2, k: Option<f64>| {
                let layer = d.layer(Layer { letters: Letters { bold: true, ..Letters::default() }, ..Layer::new(MARKED, 1, Linetype::Continuous, 50) });
                let number = Shape::Text { at: DVec2::new(lo.x, hi.y + 1.0), height: NUMBER, text: (n + 1).to_string(), angle: 0.0, align: Align::Left, valign: VAlign::Base };
                for shape in [sheet::rectangle(lo, hi), number] {
                    d.entities.push(Entity { scale: k, ..Entity::new(layer, shape.transformed(&to, 0.01)) });
                }
            };
            if model {
                on(&mut set, sheets[a.sheet].1[0], Some(scale));
            } else {
                on(&mut set.layouts[a.sheet].sheet, DAffine2::IDENTITY, None);
            }
        }
    }
    set
}

#[cfg(test)]
#[path = "check_tests.rs"]
mod tests;
