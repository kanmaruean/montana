//! What changed between two drawings of one place on paper: a view, or the sheet around it.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use glam::DVec2;

use super::ink::{Bare, Lines, spots};
use super::things::{Kind, Rect, Said, Thing, is_filled};

/// How much further than lines texts may stand apart and be at one place, in millimetres on paper:
/// their widths are estimated.
const TEXT_NEAR: f64 = 0.5;
/// What moved less far than this on paper has one cloud round both places.
const SHORT_WAY: f64 = 10.0;
/// Changed lines nearer to each other than this are one change.
const TOGETHER: f64 = 5.0;
/// Changes that say the same are listed as one from this many places on.
const LONGEST: usize = 60;

/// What a change of the title block begins with.
pub(super) const TITLE_BLOCK: &str = "title block: ";

/// One change, and where it shows on paper.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Change {
    pub what: String,
    /// Where to draw clouds; none for what is only told.
    pub places: Vec<Rect>,
}

/// What two drawings show at one place.
pub(super) struct Scene<'a> {
    pub new: Vec<Thing>,
    pub old: Vec<Thing>,
    /// The part of the paper that is compared.
    pub window: Rect,
    /// A part of it in which only words are compared, and get no clouds: the title block.
    pub title: Option<Rect>,
    /// Millimetres of the model for one on paper; none for what is drawn on the paper itself.
    pub scale: Option<f64>,
    /// Whether the view shows its part of the model elsewhere or at another scale than before, so that
    /// texts can stand elsewhere without anyone having moved them.
    pub is_other_view: bool,
    /// Layers whose colour or line type is another one now.
    pub restyled: &'a HashSet<usize>,
    /// The new names of sheets that are called something else now, by their old ones.
    pub renamed: &'a [(String, String)],
    pub table_follows: bool,
    pub near: f64,
}

#[derive(Default)]
pub(super) struct Found {
    pub changes: Vec<Change>,
    /// Outlines like revision clouds that came or went.
    pub clouds: usize,
    /// References that can't be compared, by name.
    pub unread: Vec<String>,
}

impl Found {
    fn add(&mut self, what: impl Into<String>, places: Vec<Rect>) {
        let what = what.into();
        match self.changes.iter_mut().find(|c| c.what == what) {
            Some(c) => c.places.extend(places),
            None => self.changes.push(Change { what, places }),
        }
    }

    fn tell(&mut self, what: impl Into<String>) {
        self.add(what, Vec::new());
    }

    /// Whether a change is shown there already.
    fn has_at(&self, r: &Rect) -> bool {
        self.changes.iter().flat_map(|c| &c.places).any(|p| p.meets(r))
    }
}

/// Words in quotes, cut off where they get too long.
fn quoted(words: &str) -> String {
    let one_line = words.split_whitespace().collect::<Vec<_>>().join(" ");
    let short: String = one_line.chars().take(LONGEST).collect();
    if short.len() < one_line.len() { format!("'{}...'", short.trim_end()) } else { format!("'{one_line}'") }
}

/// The name of a block up to its first number: sizes come after that, as in `VIEW-TITLE-70`.
fn stem(name: &str) -> Option<&str> {
    const LEAST: usize = 5;
    name.split(|c: char| c.is_ascii_digit()).next().filter(|s| s.len() >= LEAST)
}

fn label(t: &Thing) -> String {
    match t.kind {
        Kind::Picture => format!("picture {}", t.name),
        Kind::Link => format!("linked drawing {}", t.name),
        Kind::Block if t.id.is_empty() => t.title.clone(),
        Kind::Block => format!("{} {}", t.title, t.id),
        _ => {
            let filled = !t.strokes.is_empty() && t.strokes.iter().all(|s| is_filled(s.look));
            format!("{} on layer {}", if filled { "fill" } else { "lines" }, t.layer)
        }
    }
}

/// How alike two texts are, from 0 to 1: twice the letters they share in order, of all they have.
fn alike(a: &str, b: &str) -> f64 {
    let (a, b): (Vec<char>, Vec<char>) = (a.chars().take(400).collect(), b.chars().take(400).collect());
    let mut row = vec![0usize; b.len() + 1];
    for x in &a {
        let mut before = 0;
        for (k, y) in b.iter().enumerate() {
            let above = row[k + 1];
            row[k + 1] = if x == y { before + 1 } else { above.max(row[k]) };
            before = above;
        }
    }
    2.0 * row[b.len()] as f64 / (a.len() + b.len()).max(1) as f64
}

/// Whether two boxes round texts stand at one place, whichever side the texts are written from.
fn same_spot(a: &Rect, b: &Rect, near: f64) -> bool {
    let across = [(a.lo.x, b.lo.x), (a.hi.x, b.hi.x), (a.middle().x, b.middle().x)];
    let up = [(a.lo.y, b.lo.y), (a.hi.y, b.hi.y), (a.middle().y, b.middle().y)];
    let close = |all: [(f64, f64); 3]| all.iter().any(|(p, q)| (p - q).abs() <= near);
    close(across) && close(up)
}

/// The text with the old names of sheets in it changed to the new ones.
fn renamed(words: &str, names: &[(String, String)]) -> Option<String> {
    let (mut out, mut rest, mut changed) = (String::new(), words, false);
    let letter = |c: Option<char>| c.is_some_and(char::is_alphanumeric);
    while !rest.is_empty() {
        let free = !letter(out.chars().last());
        let hit = names.iter().filter(|(old, _)| free && rest.starts_with(old.as_str()) && !letter(rest[old.len()..].chars().next()));
        if let Some((old, new)) = hit.max_by_key(|n| n.0.len()) {
            out += new;
            rest = &rest[old.len()..];
            changed = true;
        } else {
            let first = rest.chars().next().map_or(1, char::len_utf8);
            out += &rest[..first];
            rest = &rest[first..];
        }
    }
    changed.then_some(out)
}

/// A pair of things by their places in the lists of new and old ones.
type Pair = (usize, usize);

impl Scene<'_> {
    pub fn compare(&self) -> Found {
        let mut found = Found::default();
        let new_ink = Lines::new(&self.new, &self.window, self.near);
        let old_ink = Lines::new(&self.old, &self.window, self.near);
        let any_look = |layer: usize| self.restyled.contains(&layer);
        let title = self.title.as_ref();
        let bare = |t: &Thing, ink: &Lines| ink.bare(t, &self.window, title, &any_look);
        let new_bare: Vec<Bare> = self.new.iter().map(|t| bare(t, &old_ink)).collect();
        let old_bare: Vec<Bare> = self.old.iter().map(|t| bare(t, &new_ink)).collect();
        let (new_words, old_words) = (Words::of(&self.new), Words::of(&self.old));

        self.titles(&mut found);
        let reads = |t: &Said| self.window.holds(t.place.middle()) && !self.in_title(t);
        let new_says = |n: &usize| self.new[*n].texts.iter().any(|w| reads(w) && !old_words.has(&w.key, &w.place, self.near + TEXT_NEAR));
        let old_says = |o: &usize| {
            let has = |w: &Said| {
                let same = |key: &str| new_words.has(key, &w.place, self.near + TEXT_NEAR);
                same(&w.key) || renamed(&w.words, self.renamed).is_some_and(|w| same(&super::things::key(&w)))
            };
            self.old[*o].texts.iter().any(|w| reads(w) && !has(w))
        };
        // Of a text only the words count: its leaders are looked at by what they point at.
        let a: Vec<usize> = (0..self.new.len()).filter(|n| new_says(n) || self.new[*n].kind != Kind::Note && new_bare[*n].is_some()).collect();
        let b: Vec<usize> = (0..self.old.len()).filter(|o| old_says(o) || self.old[*o].kind != Kind::Note && old_bare[*o].is_some()).collect();

        self.blocks(&a, &b, &new_bare, &old_bare, &new_ink, &mut found);
        self.links(&mut found);
        let texts = self.texts(&a, &b, &mut found);
        self.lines(&a, &b, &new_bare, &old_bare, &new_ink, &mut found);
        self.dimensions(&a, &b, &mut found);
        self.leaders(&texts, &mut found);
        found.clouds += a.iter().filter(|n| self.new[**n].kind == Kind::Cloud).count();
        found.clouds += b.iter().filter(|o| self.old[**o].kind == Kind::Cloud).count();
        found
    }

    fn in_title(&self, t: &Said) -> bool {
        self.title.is_some_and(|r| r.holds(t.place.middle()))
    }

    /// Whether a thing is the frame of a sheet or as big: a cloud round all of it says nothing.
    fn is_frame(&self, r: &Rect) -> bool {
        (r.common(&self.window).size() / self.window.size()).min_element() > 0.7
    }

    /// `500 mm to the right and 200 mm up`, at real size in a view.
    fn way(&self, by: DVec2) -> String {
        let real = by * self.scale.unwrap_or(1.0);
        // As fine as the drawing can show it.
        let step = 10f64.powf((0.1 * self.scale.unwrap_or(1.0)).log10().floor()).max(0.1);
        let one = |x: f64, more: &str, less: &str| {
            let size = (x.abs() / step).round() * step;
            (size > 0.0).then(|| format!("{} mm {}", (size * 10.0).round() / 10.0, if x > 0.0 { more } else { less }))
        };
        let parts: Vec<String> = [one(real.x, "to the right", "to the left"), one(real.y, "up", "down")].into_iter().flatten().collect();
        let way = if parts.is_empty() { "a little".to_string() } else { parts.join(" and ") };
        if self.scale.is_some() { way } else { format!("{way} on the sheet") }
    }

    /// The part of a box that shows.
    fn seen(&self, r: &Rect) -> Rect {
        r.common(&self.window)
    }

    /// Where a thing changed: all of it, or the parts of it that did.
    fn parts(&self, t: &Thing, bare: &Bare) -> Vec<Rect> {
        if bare.part() > 0.5 && !self.is_frame(&t.place) { vec![self.seen(&t.place)] } else { spots(&bare.points, TOGETHER) }
    }

    /// Round something that moved.
    fn moved(&self, new: &Thing, old: &Thing) -> Vec<Rect> {
        let (new, old) = (self.seen(&new.place), self.seen(&old.place));
        vec![if new.gap(&old) <= SHORT_WAY { new.with(&old) } else { new }]
    }

    /// Pairs of the same things at different places. Many things that went the same way are taken
    /// first, so that of a row of lamps each is paired with itself.
    fn movers(&self, a: &[usize], b: &[usize], farthest: f64) -> Vec<Pair> {
        type Signature = (String, String, String, i64, [i64; 2]);
        let signature = |t: &Thing, slack: f64| -> Signature {
            let whole = |x: f64| (x / (4.0 * self.near) + slack).round() as i64;
            let size = t.place.size();
            let name = if t.kind == Kind::Lines { t.layer.to_uppercase() } else { t.name.clone() };
            (name, t.id.clone(), t.words(), (t.length() / 2.0 + slack).round() as i64, [whole(size.x), whole(size.y)])
        };
        let mut out = Vec::new();
        let (mut a, mut b): (BTreeSet<usize>, BTreeSet<usize>) = (a.iter().copied().collect(), b.iter().copied().collect());
        // Sizes on the edge between two numbers can round to either.
        for slack in [0.0, 0.5] {
            let mut alike: BTreeMap<Signature, (Vec<usize>, Vec<usize>)> = BTreeMap::new();
            a.iter().for_each(|n| alike.entry(signature(&self.new[*n], slack)).or_default().0.push(*n));
            b.iter().for_each(|o| alike.entry(signature(&self.old[*o], slack)).or_default().1.push(*o));
            let by = |(n, o): Pair| self.new[n].place.middle() - self.old[o].place.middle();
            let mut ways: BTreeMap<[i64; 2], Vec<Pair>> = BTreeMap::new();
            for (n, o) in alike.into_values().filter(|(n, o)| n.len() * o.len() <= 2500).flat_map(|(n, o)| {
                n.into_iter().flat_map(move |n| o.clone().into_iter().map(move |o| (n, o)))
            }) {
                let d = by((n, o));
                if d.length() <= farthest {
                    ways.entry((d / (4.0 * self.near)).to_array().map(|x| x.round() as i64)).or_default().push((n, o));
                }
            }
            // Each new one counts once for a way, however many old ones it could come from.
            let count = |all: &Vec<Pair>| all.iter().map(|p| p.0).collect::<HashSet<_>>().len();
            let mut ways: Vec<(usize, f64, Vec<Pair>)> = ways.into_values().map(|all| (count(&all), by(all[0]).length(), all)).collect();
            ways.sort_by(|x, y| y.0.cmp(&x.0).then(x.1.total_cmp(&y.1)));
            for (n, o) in ways.into_iter().flat_map(|w| w.2) {
                if a.contains(&n) && b.contains(&o) {
                    a.remove(&n);
                    b.remove(&o);
                    out.push((n, o));
                }
            }
        }
        out
    }

    /// Blocks and pictures.
    fn blocks(&self, a: &[usize], b: &[usize], new_bare: &[Bare], old_bare: &[Bare], new_ink: &Lines, found: &mut Found) {
        let is = |t: &Thing| matches!(t.kind, Kind::Block | Kind::Picture);
        let mut a: Vec<usize> = a.iter().copied().filter(|n| is(&self.new[*n])).collect();
        let mut b: Vec<usize> = b.iter().copied().filter(|o| is(&self.old[*o])).collect();
        // The same at the same place, of which one may show nothing new.
        let here = |x: &Thing, y: &Thing| {
            let same = x.name.eq_ignore_ascii_case(&y.name) || self.scale.is_none() && !x.words().is_empty() && x.words() == y.words();
            is(x) && is(y) && same && (x.at.distance(y.at) <= 3.0 * self.near || x.place.middle().distance(y.place.middle()) <= 3.0 * self.near)
        };
        let mut pairs: Vec<Pair> = Vec::new();
        for n in a.clone() {
            let taken = |o: &usize| pairs.iter().any(|p| p.1 == *o);
            if let Some(o) = (0..self.old.len()).filter(|o| here(&self.new[n], &self.old[*o])).find(|o| !taken(o)) {
                pairs.push((n, o));
            }
        }
        for o in b.clone() {
            let taken = |n: &usize| pairs.iter().any(|p| p.0 == *n || p.1 == o);
            if let Some(n) = (0..self.new.len()).filter(|n| here(&self.new[*n], &self.old[o])).find(|n| !taken(n)) {
                pairs.push((n, o));
            }
        }
        a.retain(|n| !pairs.iter().any(|p| p.0 == *n));
        b.retain(|o| !pairs.iter().any(|p| p.1 == *o));
        for (n, o) in pairs {
            self.at_one_place(n, o, new_bare, old_bare, found);
        }
        // The same device elsewhere, by its number; then the same symbol, wherever it is alone.
        let mut moved = Vec::new();
        for n in a.clone() {
            let new = &self.new[n];
            let same = |o: &&usize| {
                let old = &self.old[**o];
                !new.id.is_empty() && old.id.eq_ignore_ascii_case(&new.id) && old.name.eq_ignore_ascii_case(&new.name)
            };
            let mut others = b.iter().filter(same).copied();
            if let (Some(o), None) = (others.next(), others.next()) {
                moved.push((n, o));
                b.retain(|x| *x != o);
            }
        }
        a.retain(|n| !moved.iter().any(|p| p.0 == *n));
        let more = self.movers(&a, &b, f64::INFINITY);
        a.retain(|n| !more.iter().any(|p| p.0 == *n));
        b.retain(|o| !more.iter().any(|p| p.1 == *o));
        moved.extend(more);
        // The same symbol close by, in another shape.
        for n in a.clone() {
            let new = &self.new[n];
            let off = |o: &usize| new.place.middle().distance(self.old[*o].place.middle());
            let near = b.iter().copied().filter(|o| self.old[*o].name.eq_ignore_ascii_case(&new.name) && self.old[*o].id == new.id && off(o) < 40.0);
            if let Some(o) = near.min_by(|x, y| off(x).total_cmp(&off(y))) {
                moved.push((n, o));
                a.retain(|x| *x != n);
                b.retain(|x| *x != o);
            }
        }
        for (n, o) in moved {
            let (new, old) = (&self.new[n], &self.old[o]);
            let by = new.at - old.at;
            let turned = (new.length() - old.length()).abs() <= 0.01 * new.length() + self.near;
            let off = new.place.middle() - old.place.middle();
            // Of a symbol on the paper with words on it, only the words count.
            if self.scale.is_none() && !new.texts.is_empty() && new.words() == old.words() {
                found.tell(format!("{} stands elsewhere on the sheet", self.words_or_name(new)));
                continue;
            }
            let mut what = if by.length() <= 3.0 * self.near || off.length() <= 3.0 * self.near {
                format!("{} {}", label(new), if turned { "turned" } else { "drawn differently" })
            } else {
                format!("{} moved {}", label(new), self.way(by))
            };
            if new.words() != old.words() {
                what += &format!("; {}", self.words_changed(new, old));
            }
            found.add(what, self.moved(new, old));
        }
        // Another at its place.
        for n in a.clone() {
            let new = &self.new[n];
            let over = |o: &usize| self.old[*o].place.meets(&new.place);
            let off = |o: &usize| new.place.middle().distance(self.old[*o].place.middle());
            if let Some(o) = b.iter().copied().filter(over).min_by(|x, y| off(x).total_cmp(&off(y))) {
                let old = &self.old[o];
                a.retain(|x| *x != n);
                b.retain(|x| *x != o);
                let words = !new.texts.is_empty() && !old.texts.is_empty() && new.words() != old.words();
                let what = if words && (self.scale.is_none() || stem(&new.name) == stem(&old.name) && new.at.distance(old.at) <= 3.0 * self.near) {
                    self.told_of(new, self.words_changed(new, old))
                } else {
                    format!("{} replaced by {}", label(old), label(new))
                };
                let place = if self.is_frame(&new.place) { Vec::new() } else { vec![self.seen(&new.place.with(&old.place))] };
                found.add(what, place);
            }
        }
        for (all, things, what) in [(&a, &self.new, "added"), (&b, &self.old, "removed")] {
            let mut by_name: BTreeMap<String, Vec<Rect>> = BTreeMap::new();
            for n in all {
                let t = &things[*n];
                let name = if self.scale.is_none() { self.words_or_name(t) } else { label(t) };
                let mut place = self.seen(&t.place);
                if self.is_frame(&t.place) {
                    continue;
                }
                // What takes the place of a thing that went has a cloud of its own.
                if what == "removed" && new_ink.any_in(&place) && found.has_at(&place) {
                    place = Rect::new(DVec2::INFINITY, DVec2::NEG_INFINITY);
                }
                by_name.entry(name).or_default().push(place);
            }
            for (name, places) in by_name {
                let many = if places.len() > 1 { format!("{} x ", places.len()) } else { String::new() };
                found.add(format!("{many}{name} {what}"), places.into_iter().filter(|p| p.lo.is_finite()).collect());
            }
        }
    }

    /// What there is to tell of a block, after its name where that says something.
    fn told_of(&self, t: &Thing, what: String) -> String {
        if self.scale.is_none() || t.is_symbol { what } else { format!("{}: {what}", label(t)) }
    }

    /// What to call a symbol on the paper: by its words, as its name says little.
    fn words_or_name(&self, t: &Thing) -> String {
        if t.texts.is_empty() { label(t) } else { quoted(&t.texts.iter().map(|w| w.words.as_str()).collect::<Vec<_>>().join(" ")) }
    }

    /// `MODEL 'X1' is now 'X2'`: how the words of a block differ.
    fn words_changed(&self, new: &Thing, old: &Thing) -> String {
        let own = |t: &Thing| -> Vec<(Option<String>, String, String)> {
            t.texts.iter().filter(|w| !self.in_title(w)).map(|w| (w.tag.clone(), w.key.clone(), w.words.clone())).collect()
        };
        let (mut a, mut b) = (own(new), own(old));
        a.retain(|x| match b.iter().position(|y| y.1 == x.1) {
            Some(k) => {
                b.remove(k);
                false
            }
            None => true,
        });
        let mut said = Vec::new();
        for (tag, _, words) in a {
            let k = b.iter().position(|y| tag.is_some() && y.0 == tag).or_else(|| b.iter().position(|y| tag.is_none() || y.0.is_none()));
            // On the paper the words themselves say what it is.
            let name = tag.filter(|_| self.scale.is_some() && !new.is_symbol).map_or(String::new(), |t| format!("{t} "));
            said.push(match k.map(|k| b.remove(k)) {
                Some(was) => format!("{name}{} is now {}", quoted(&was.2), quoted(&words)),
                None => format!("{name}{} added", quoted(&words)),
            });
        }
        said.extend(b.into_iter().map(|(_, _, words)| format!("{} removed", quoted(&words))));
        said.join(", ")
    }

    /// The same block at the same place in both.
    fn at_one_place(&self, n: usize, o: usize, new_bare: &[Bare], old_bare: &[Bare], found: &mut Found) {
        let (new, old) = (&self.new[n], &self.old[o]);
        let (x, y) = (&new_bare[n], &old_bare[o]);
        let words = |t: &Thing| {
            let mut all: Vec<String> = t.texts.iter().filter(|w| !self.in_title(w)).map(|w| w.key.clone()).collect();
            all.sort_unstable();
            all
        };
        let frame = self.is_frame(&new.place);
        let name = if self.scale.is_none() && !new.texts.is_empty() && !frame { self.words_or_name(old) } else { label(new) };
        let new_words = words(new);
        if new_words != words(old) {
            let renamed_old = || {
                let mut changed = false;
                let mut all: Vec<String> = old
                    .texts
                    .iter()
                    .filter(|w| !self.in_title(w))
                    .map(|w| match renamed(&w.words, self.renamed) {
                        Some(after) => {
                            changed = true;
                            super::things::key(&after)
                        }
                        None => w.key.clone(),
                    })
                    .collect();
                all.sort_unstable();
                changed.then_some(all)
            };
            if renamed_old().is_some_and(|w| w == new_words) {
                return;
            }
            let mut changed: Vec<Rect> = new
                .texts
                .iter()
                .filter(|w| !self.in_title(w) && !old.texts.iter().any(|v| v.key == w.key))
                .map(|w| w.place)
                .collect();
            changed.extend(
                old.texts
                    .iter()
                    .filter(|w| !self.in_title(w) && !new.texts.iter().any(|v| v.key == w.key))
                    .map(|w| w.place),
            );
            let what = self.words_changed(new, old);
            let what = self.told_of(old, what);
            let place = if frame { changed } else { vec![self.seen(&new.place)] };
            found.add(what, place);
        } else if x.is_some() || y.is_some() {
            let only_look = x.is_some() && y.is_some() && x.is_look_only() && y.is_look_only();
            let what = if only_look { "in another colour or line type" } else { "drawn differently" };
            if frame {
                // A cloud round a whole sheet says nothing.
                found.tell(format!("the frame of the sheet ({name}) is {what}"));
                return;
            }
            let mut places = self.parts(new, x);
            places.extend(self.parts(old, y).into_iter().filter(|_| y.is_some()));
            let whole = places.iter().any(|p| *p == self.seen(&new.place));
            found.add(format!("{name} {what}"), if whole { vec![self.seen(&new.place)] } else { places });
        }
    }

    /// Drawings in files of their own. What they show is only known where it was given.
    fn links(&self, found: &mut Found) {
        let of = |all: &[Thing]| -> Vec<usize> { (0..all.len()).filter(|n| all[*n].kind == Kind::Link).collect() };
        let (mut a, mut b) = (of(&self.new), of(&self.old));
        for near in [3.0 * self.near, f64::INFINITY] {
            for n in a.clone() {
                let new = &self.new[n];
                let at = |o: &usize| self.old[*o].at.distance(new.at);
                let same = b.iter().copied().filter(|o| self.old[*o].name.eq_ignore_ascii_case(&new.name) && at(o) <= near);
                let Some(o) = same.min_by(|x, y| at(x).total_cmp(&at(y))) else { continue };
                a.retain(|x| *x != n);
                b.retain(|x| *x != o);
                let old = &self.old[o];
                let known = |t: &Thing| !t.strokes.is_empty() || !t.texts.is_empty();
                if at(&o) > 3.0 * self.near && !self.is_other_view {
                    found.add(format!("{} moved {}", label(new), self.way(new.at - old.at)), Vec::new());
                } else if known(new) && known(old) {
                    self.linked(new, old, found);
                } else if !found.unread.contains(&new.name) {
                    found.unread.push(new.name.clone());
                }
            }
        }
        a.iter().for_each(|n| found.tell(format!("{} added", label(&self.new[*n]))));
        b.iter().for_each(|o| found.tell(format!("{} removed", label(&self.old[*o]))));
    }

    /// What changed in a linked drawing that is known in both.
    fn linked(&self, new: &Thing, old: &Thing, found: &mut Found) {
        let ink = |t: &Thing| Lines::new([t], &self.window, self.near);
        let any_look = |layer: usize| self.restyled.contains(&layer);
        let come = ink(old).bare(new, &self.window, None, &any_look);
        let gone = ink(new).bare(old, &self.window, None, &any_look);
        let points: Vec<DVec2> = [come, gone].into_iter().filter(Bare::is_some).flat_map(|b| b.points).collect();
        let differs = |a: &Thing, b: &Thing| -> Vec<Rect> {
            let there = Words::of(std::slice::from_ref(b));
            a.texts.iter().filter(|w| !there.has(&w.key, &w.place, self.near + TEXT_NEAR)).map(|w| w.place).filter(|p| p.meets(&self.window)).collect()
        };
        let mut places = spots(&points, TOGETHER);
        places.extend(differs(new, old).into_iter().chain(differs(old, new)));
        if !places.is_empty() {
            found.add(format!("{} changed", label(new)), places);
        }
    }

    fn dimensions(&self, a: &[usize], b: &[usize], found: &mut Found) {
        let is = |t: &Thing| t.kind == Kind::Dimension;
        let mut a: Vec<usize> = a.iter().copied().filter(|n| is(&self.new[*n])).collect();
        let mut b: Vec<usize> = b.iter().copied().filter(|o| is(&self.old[*o])).collect();
        let says = |t: &Thing| t.texts.iter().map(|w| w.words.trim()).collect::<Vec<_>>().join(" ");
        let figure = |t: &Thing| self.seen(&t.texts.iter().map(|w| w.place).reduce(|a, b| a.with(&b)).unwrap_or(t.place));
        let off = |n: usize, o: usize| self.new[n].place.middle().distance(self.old[o].place.middle());
        // First those that say the same and only stand elsewhere, then those with a new figure.
        for same in [true, false] {
            let mut near: Vec<Pair> = a.iter().flat_map(|n| b.iter().map(move |o| (*n, *o))).collect();
            near.retain(|(n, o)| {
                let (x, y) = (&self.new[*n], &self.old[*o]);
                let close = if same { off(*n, *o) < 25.0 } else { off(*n, *o) < 25.0 && x.place.grown(3.0).meets(&y.place) };
                close && (x.words() == y.words()) == same
            });
            near.sort_by(|p, q| off(p.0, p.1).total_cmp(&off(q.0, q.1)));
            for (n, o) in near {
                if !a.contains(&n) || !b.contains(&o) {
                    continue;
                }
                a.retain(|x| *x != n);
                b.retain(|x| *x != o);
                let (x, y) = (&self.new[n], &self.old[o]);
                if !same {
                    found.add(format!("dimension {} is now {}", says(y), says(x)), vec![figure(x)]);
                } else if !self.is_other_view {
                    found.tell(format!("dimension {} stands elsewhere", says(x)));
                }
            }
        }
        a.iter().for_each(|n| found.add(format!("dimension {} added", says(&self.new[*n])), vec![self.seen(&self.new[*n].place)]));
        b.iter().for_each(|o| found.add(format!("dimension {} removed", says(&self.old[*o])), vec![self.seen(&self.old[*o].place)]));
    }

    /// Loose lines, outlines and fills.
    fn lines(&self, a: &[usize], b: &[usize], new_bare: &[Bare], old_bare: &[Bare], new_ink: &Lines, found: &mut Found) {
        let is = |t: &Thing| t.kind == Kind::Lines;
        let mut a: Vec<usize> = a.iter().copied().filter(|n| is(&self.new[*n])).collect();
        let mut b: Vec<usize> = b.iter().copied().filter(|o| is(&self.old[*o])).collect();
        // Whole outlines that are the same elsewhere have moved.
        let whole = |all: &[usize], bare: &[Bare]| all.iter().copied().filter(|n| bare[*n].part() > 0.5 && !bare[*n].is_look_only()).collect::<Vec<_>>();
        let moved = self.movers(&whole(&a, new_bare), &whole(&b, old_bare), 100.0);
        a.retain(|n| !moved.iter().any(|p| p.0 == *n));
        b.retain(|o| !moved.iter().any(|p| p.1 == *o));
        // Those that lie together and went the same way are one part.
        let mut parts: BTreeMap<(String, String), Vec<(Rect, Rect)>> = BTreeMap::new();
        for (n, o) in moved {
            let (new, old) = (&self.new[n], &self.old[o]);
            let key = (label(new), self.way(new.at - old.at));
            parts.entry(key).or_default().push((self.seen(&new.place), self.seen(&old.place)));
        }
        for ((name, way), mut places) in parts {
            let mut clouds = Vec::new();
            while let Some((mut new, mut old)) = places.pop() {
                while let Some(k) = places.iter().position(|p| p.0.gap(&new) <= TOGETHER) {
                    let more = places.swap_remove(k);
                    (new, old) = (new.with(&more.0), old.with(&more.1));
                }
                clouds.push(if new.gap(&old) <= SHORT_WAY { new.with(&old) } else { new });
            }
            found.add(format!("{name} moved {way}"), clouds);
        }
        // Of the rest only what the other drawing doesn't show, where it lies together.
        type Points = (Vec<DVec2>, Vec<DVec2>, bool);
        let mut layers: BTreeMap<String, Points> = BTreeMap::new();
        for (all, things, bare, is_new) in [(&a, &self.new, new_bare, true), (&b, &self.old, old_bare, false)] {
            for n in all.iter().filter(|n| bare[**n].is_some()) {
                let of = layers.entry(label(&things[*n])).or_insert_with(|| (Vec::new(), Vec::new(), true));
                let points = if is_new { &mut of.0 } else { &mut of.1 };
                points.extend(&bare[*n].points);
                of.2 &= bare[*n].is_look_only();
            }
        }
        for (name, (new, old, only_look)) in layers {
            let both: Vec<DVec2> = new.iter().chain(&old).copied().collect();
            for spot in spots(&both, TOGETHER) {
                let any = |points: &[DVec2]| points.iter().any(|p| spot.holds(*p));
                let what = match (any(&new), any(&old)) {
                    (true, true) if only_look => "in another colour or line type",
                    (true, false) => "added",
                    (false, true) => "removed",
                    _ => "changed",
                };
                // What a part that changed uncovers belongs to it.
                if what == "removed" && new_ink.any_in(&spot) && found.has_at(&spot.grown(-self.near)) {
                    continue;
                }
                let frame = self.is_frame(&spot);
                found.add(format!("{name} {what}"), if frame { Vec::new() } else { vec![self.seen(&spot)] });
            }
        }
    }

    /// Texts by what they say. Gives those that are the same or only changed their words, new and old.
    fn texts(&self, a: &[usize], b: &[usize], found: &mut Found) -> Vec<Pair> {
        let is = |t: &Thing| t.kind == Kind::Note && t.texts.iter().any(|w| self.window.holds(w.place.middle()) && !self.in_title(w));
        let mut a: Vec<usize> = a.iter().copied().filter(|n| is(&self.new[*n])).collect();
        let mut b: Vec<usize> = b.iter().copied().filter(|o| is(&self.old[*o])).collect();
        let key = |t: &Thing| t.texts.iter().map(|w| w.key.as_str()).collect::<String>();
        let says = |t: &Thing| t.texts.iter().map(|w| w.words.as_str()).collect::<Vec<_>>().join(" ");
        let place = |t: &Thing| t.texts.iter().map(|w| w.place).reduce(|a, b| a.with(&b)).unwrap_or(t.place);
        let old_key = |t: &Thing| renamed(&says(t), self.renamed).map(|w| super::things::key(&w));
        let mut pairs = Vec::new();
        for n in a.clone() {
            let new = &self.new[n];
            let off = |o: &usize| place(new).middle().distance(place(&self.old[*o]).middle());
            let same = b.iter().copied().filter(|o| key(&self.old[*o]) == key(new) || old_key(&self.old[*o]).is_some_and(|k| k == key(new)));
            let Some(o) = same.min_by(|x, y| off(x).total_cmp(&off(y))) else { continue };
            a.retain(|x| *x != n);
            b.retain(|x| *x != o);
            pairs.push((n, o));
            if off(&o) > self.near + TEXT_NEAR && !self.is_other_view && !same_spot(&place(new), &place(&self.old[o]), 1.0) {
                found.tell(format!("text {} stands elsewhere", quoted(&says(new))));
            }
        }
        let mut near: Vec<(f64, usize, usize)> = Vec::new();
        for n in &a {
            for o in &b {
                let (x, y) = (place(&self.new[*n]), place(&self.old[*o]));
                let one_place = same_spot(&x, &y, 1.0) && x.grown(1.0).meets(&y);
                if !one_place && a.len() * b.len() > 10_000 {
                    continue;
                }
                let score = alike(&key(&self.new[*n]), &key(&self.old[*o])) + if one_place { 1.0 } else { -0.001 * x.gap(&y).min(300.0) };
                if score >= 0.6 {
                    near.push((score, *n, *o));
                }
            }
        }
        near.sort_by(|x, y| y.0.total_cmp(&x.0));
        for (_, n, o) in near {
            if !a.contains(&n) || !b.contains(&o) {
                continue;
            }
            a.retain(|x| *x != n);
            b.retain(|x| *x != o);
            pairs.push((n, o));
            let (what, place) = reworded(&self.new[n].texts, &self.old[o].texts);
            found.add(what, place.into_iter().map(|p| self.seen(&p)).collect());
        }
        for n in a {
            found.add(format!("text {} added", quoted(&says(&self.new[n]))), vec![self.seen(&place(&self.new[n]))]);
        }
        for o in b {
            let old = &self.old[o];
            // Beside the drawing its empty place says little: what it was about does.
            let about: Vec<Rect> = old.tips.iter().map(|p| Rect::around(*p, 2.0)).filter(|r| r.meets(&self.window)).collect();
            found.add(format!("text {} removed", quoted(&says(old))), if about.is_empty() { vec![self.seen(&place(old))] } else { about });
        }
        pairs
    }

    /// Leaders that point at something else.
    fn leaders(&self, texts: &[Pair], found: &mut Found) {
        const SAME_TIP: f64 = 2.0;
        let tips = |all: &[Thing]| -> Vec<DVec2> { all.iter().flat_map(|t| &t.tips).copied().collect() };
        let (new, old) = (tips(&self.new), tips(&self.old));
        if self.is_other_view {
            return;
        }
        for (n, t) in self.new.iter().enumerate() {
            // A new note has a cloud as it is.
            if t.kind == Kind::Note && !texts.iter().any(|p| p.0 == n) && !self.old.iter().any(|o| o.kind == Kind::Note && o.words() == t.words()) {
                continue;
            }
            for tip in &t.tips {
                let r = Rect::around(*tip, 2.0);
                if r.meets(&self.window) && !old.iter().any(|p| p.distance(*tip) <= SAME_TIP) && !found.has_at(&r) {
                    let of = if t.texts.is_empty() { "a leader".to_string() } else { format!("the leader of {}", quoted(&t.texts[0].words)) };
                    found.add(format!("{of} points elsewhere"), vec![r]);
                }
            }
        }
        for t in self.old.iter().filter(|t| t.kind == Kind::Leader) {
            for tip in &t.tips {
                let r = Rect::around(*tip, 2.0);
                if r.meets(&self.window) && !new.iter().any(|p| p.distance(*tip) <= SAME_TIP) && !found.has_at(&r) {
                    found.tell("a leader is gone or points elsewhere");
                }
            }
        }
    }

    /// The texts of the title block, which change with every issue: told, without clouds.
    fn titles(&self, found: &mut Found) {
        let of = |all: &[Thing]| -> Vec<Said> { all.iter().flat_map(|t| &t.texts).filter(|w| self.in_title(w)).cloned().collect() };
        let (mut a, mut b) = (of(&self.new), of(&self.old));
        let new_key = |y: &Said| renamed(&y.words, self.renamed).map(|w| super::things::key(&w));
        a.retain(|x| match b.iter().position(|y| y.key == x.key).or_else(|| b.iter().position(|y| new_key(y).is_some_and(|k| k == x.key))) {
            Some(k) => {
                b.remove(k);
                false
            }
            None => true,
        });
        let (mut said, mut added) = (Vec::new(), 0);
        for x in a {
            let k = b.iter().position(|y| x.tag.is_some() && y.tag == x.tag && same_spot(&x.place, &y.place, 1.0));
            let k = k.or_else(|| b.iter().position(|y| same_spot(&x.place, &y.place, 1.0) && x.place.grown(1.0).meets(&y.place)));
            match k.map(|k| b.remove(k)) {
                Some(y) => said.push(format!("{} is now {}", quoted(&y.words), quoted(&x.words))),
                None => added += 1,
            }
        }
        // Counted only, as a revision table grows with every issue.
        for (n, what) in [(added, "added"), (if self.table_follows { 0 } else { b.len() }, "removed")].into_iter().filter(|n| n.0 > 0) {
            said.push(format!("{n} {} {what}", if n == 1 { "text" } else { "texts" }));
        }
        if !said.is_empty() {
            found.tell(format!("{TITLE_BLOCK}{}", said.join(", ")));
        }
    }
}

/// How a text changed, and where: of a long one only the lines that did.
fn reworded(new: &[Said], old: &[Said]) -> (String, Vec<Rect>) {
    let lines = |all: &[Said]| -> Vec<(String, Rect)> {
        all.iter()
            .flat_map(|w| {
                let own: Vec<&str> = w.words.lines().collect();
                let high = w.place.size().y / own.len().max(1) as f64;
                let row = move |k: usize| Rect::new(DVec2::new(w.place.lo.x, w.place.hi.y - high * (k + 1) as f64), DVec2::new(w.place.hi.x, w.place.hi.y - high * k as f64));
                own.into_iter().enumerate().map(|(k, l)| (l.trim().to_string(), row(k))).collect::<Vec<_>>()
            })
            .filter(|l| !l.0.is_empty())
            .collect()
    };
    let (a, b) = (lines(new), lines(old));
    let has = |all: &[(String, Rect)], l: &str| all.iter().any(|x| super::things::key(&x.0) == super::things::key(l));
    let come: Vec<&(String, Rect)> = a.iter().filter(|l| !has(&b, &l.0)).collect();
    let gone: Vec<&(String, Rect)> = b.iter().filter(|l| !has(&a, &l.0)).collect();
    let said = |all: &[&(String, Rect)]| quoted(&all.iter().map(|l| l.0.as_str()).collect::<Vec<_>>().join(" "));
    let what = match (come.is_empty(), gone.is_empty()) {
        (false, false) => format!("text {} is now {}", said(&gone), said(&come)),
        (false, true) => format!("text {} added", said(&come)),
        (true, false) => format!("text {} removed", said(&gone)),
        _ => format!("text {} is in another order", said(&a.iter().collect::<Vec<_>>())),
    };
    let all = |of: Vec<Rect>| of.into_iter().reduce(|a, b| a.with(&b));
    let whole = all(a.iter().map(|l| l.1).collect());
    let place = all(come.iter().map(|l| l.1).collect()).filter(|_| a.len() > 3).or(whole);
    (what, place.into_iter().collect())
}

/// The texts of a drawing by what they say.
struct Words<'a> {
    all: HashMap<&'a str, Vec<Rect>>,
}

impl<'a> Words<'a> {
    fn of(things: &'a [Thing]) -> Self {
        let mut all: HashMap<&str, Vec<Rect>> = HashMap::new();
        for t in things.iter().flat_map(|t| &t.texts) {
            all.entry(&t.key).or_default().push(t.place);
        }
        Self { all }
    }

    fn has(&self, key: &str, place: &Rect, near: f64) -> bool {
        self.all.get(key).is_some_and(|all| all.iter().any(|r| same_spot(r, place, near)))
    }
}

/// Things that look alike by kind, name, words and size: where they are in the new and in the old drawing.
type Alike = BTreeMap<(Kind, String, String, [i64; 2]), (Vec<DVec2>, Vec<DVec2>)>;

/// How a view of the old drawing has to be moved to lie on the new one, by the things in both.
pub(super) fn shift(new: &[Thing], old: &[Thing], near: f64) -> Option<DVec2> {
    let step = 4.0 * near;
    let mut alike = Alike::new();
    for (all, is_new) in [(new, true), (old, false)] {
        for t in all {
            let size = t.place.size().to_array().map(|x| (x / (5.0 * step)).round() as i64);
            let of = alike.entry((t.kind, t.name.clone(), t.words(), size)).or_default();
            if is_new { of.0.push(t.place.middle()) } else { of.1.push(t.place.middle()) }
        }
    }
    let mut ways: BTreeMap<[i64; 2], (usize, DVec2)> = BTreeMap::new();
    for (a, b) in alike.into_values().filter(|(a, b)| a.len() * b.len() <= 400) {
        for (p, q) in a.iter().flat_map(|p| b.iter().map(move |q| (*p, *q))) {
            let way = ways.entry(((p - q) / step).to_array().map(|x| x.round() as i64)).or_insert((0, DVec2::ZERO));
            *way = (way.0 + 1, way.1 + (p - q));
        }
    }
    let best = ways.into_iter().max_by(|a, b| a.1.0.cmp(&b.1.0).then_with(|| b.0.cmp(&a.0)))?;
    Some(best.1.1 / best.1.0 as f64)
}
