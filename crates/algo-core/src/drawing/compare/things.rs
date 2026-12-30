//! A drawing as things on paper: a block, a dimension, a note, an outline, each with the lines and
//! the words it shows.

use std::ops::Range;

use glam::{DAffine2, DVec2};

use super::super::color::plotted_rgb;
use super::super::dxf_read::{Run, RunKind};
use super::super::sheet::PAPER_EDGE;
use super::super::{Drawing, Ink, Insert, Path, Shape, StyledText};

/// How far chords may lie off an arc on paper, in millimetres.
const FINE: f64 = 0.02;

/// Lower and upper corners.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Rect {
    pub lo: DVec2,
    pub hi: DVec2,
}

impl Rect {
    pub fn new(lo: DVec2, hi: DVec2) -> Self {
        Self { lo, hi }
    }

    pub fn around(p: DVec2, by: f64) -> Self {
        Self::new(p, p).grown(by)
    }

    pub fn of(points: impl IntoIterator<Item = DVec2>) -> Option<Self> {
        points.into_iter().map(|p| Self::new(p, p)).reduce(|a, b| a.with(&b))
    }

    pub fn with(&self, o: &Self) -> Self {
        Self::new(self.lo.min(o.lo), self.hi.max(o.hi))
    }

    pub fn grown(&self, by: f64) -> Self {
        Self::new(self.lo - by, self.hi + by)
    }

    pub fn size(&self) -> DVec2 {
        (self.hi - self.lo).max(DVec2::ZERO)
    }

    pub fn area(&self) -> f64 {
        self.size().element_product()
    }

    pub fn middle(&self) -> DVec2 {
        0.5 * (self.lo + self.hi)
    }

    pub fn meets(&self, o: &Self) -> bool {
        self.lo.cmple(o.hi).all() && o.lo.cmple(self.hi).all()
    }

    pub fn holds(&self, p: DVec2) -> bool {
        self.lo.cmple(p).all() && p.cmple(self.hi).all()
    }

    pub fn within(&self, o: &Self) -> bool {
        o.holds(self.lo) && o.holds(self.hi)
    }

    pub fn common(&self, o: &Self) -> Self {
        Self::new(self.lo.max(o.lo), self.hi.min(o.hi))
    }

    /// The width of the empty space between two boxes.
    pub fn gap(&self, o: &Self) -> f64 {
        (self.lo - o.hi).max(o.lo - self.hi).max(DVec2::ZERO).length()
    }

    pub fn moved(&self, m: &DAffine2) -> Self {
        let corners = [self.lo, self.hi, DVec2::new(self.lo.x, self.hi.y), DVec2::new(self.hi.x, self.lo.y)].map(|p| m.transform_point2(p));
        Self::new(corners.into_iter().fold(corners[0], DVec2::min), corners.into_iter().fold(corners[0], DVec2::max))
    }
}

/// What a line looks like, in one number: its colour on paper, whether it is dashed, and whether it
/// bounds a pattern or a fill.
pub(super) type Look = u32;
const DASHED: Look = 1 << 24;
const PATTERN: Look = 1 << 25;
const SOLID: Look = 1 << 26;

pub(super) fn is_filled(look: Look) -> bool {
    look & (PATTERN | SOLID) != 0
}

#[derive(Debug, Clone, Copy)]
pub(super) struct Stroke {
    pub a: DVec2,
    pub b: DVec2,
    pub look: Look,
    /// Its layer, by its place in [`Scene::layers`](super::changes::Scene).
    pub layer: usize,
}

/// A text as it is read.
#[derive(Debug, Clone)]
pub(super) struct Said {
    /// Its name, when it is an attribute of a block.
    pub tag: Option<String>,
    pub words: String,
    /// The words without spaces and line ends, which move when a file is written and read.
    pub key: String,
    pub place: Rect,
}

pub(super) fn key(words: &str) -> String {
    words.chars().filter(|c| !c.is_whitespace() && *c != '\u{200B}').collect()
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Kind {
    Block,
    /// A drawing that stays in a file of its own.
    Link,
    Picture,
    Dimension,
    /// A text, with leaders or without.
    Note,
    /// Leaders whose text is something else.
    Leader,
    /// An outline that looks like a revision cloud.
    Cloud,
    Lines,
}

/// One thing of a drawing, on paper.
#[derive(Debug, Clone)]
pub(super) struct Thing {
    pub kind: Kind,
    /// Of its block, picture or file.
    pub name: String,
    /// What to call it: the equipment its block shows, where that is known, whatever side it shows.
    pub title: String,
    /// Whether it is a symbol drawn in the size of the paper, such as the title of a view.
    pub is_symbol: bool,
    /// The device's own number, from its attributes.
    pub id: String,
    pub layer: String,
    /// Where it is put.
    pub at: DVec2,
    pub strokes: Vec<Stroke>,
    pub texts: Vec<Said>,
    /// What its leaders point at.
    pub tips: Vec<DVec2>,
    pub place: Rect,
    /// Of a chain of dimensions: how many of its lines come before the end of each.
    parted: Vec<usize>,
}

impl Thing {
    pub fn moved(&self, m: &DAffine2) -> Self {
        let on = |p: DVec2| m.transform_point2(p);
        Self {
            at: on(self.at),
            strokes: self.strokes.iter().map(|s| Stroke { a: on(s.a), b: on(s.b), ..*s }).collect(),
            texts: self.texts.iter().map(|t| Said { place: t.place.moved(m), ..t.clone() }).collect(),
            tips: self.tips.iter().map(|p| on(*p)).collect(),
            place: self.place.moved(m),
            ..self.clone()
        }
    }

    /// The dimensions of a chain: the lines of each come before its text.
    fn each_dimension(self) -> Vec<Self> {
        let mut from = 0;
        let ends = self.parted.clone();
        let one = |(text, end): (&Said, usize)| {
            let strokes = self.strokes[from..end].to_vec();
            from = end;
            let place = Rect::of(strokes.iter().flat_map(|s| [s.a, s.b]).chain([text.place.lo, text.place.hi])).unwrap_or(text.place);
            Self { strokes, texts: vec![text.clone()], place, at: place.middle(), tips: Vec::new(), parted: Vec::new(), ..self.clone() }
        };
        self.texts.iter().zip(ends).map(one).collect()
    }

    pub fn length(&self) -> f64 {
        self.strokes.iter().map(|s| s.a.distance(s.b)).sum()
    }

    /// All its words in one, whatever pieces they are in.
    pub fn words(&self) -> String {
        let mut all: Vec<&str> = self.texts.iter().map(|t| t.key.as_str()).collect();
        all.sort_unstable();
        all.join("\n")
    }
}

/// Names of layers by number, the same for both drawings.
#[derive(Default)]
pub(super) struct Names {
    all: std::collections::HashMap<String, usize>,
    display: Vec<String>,
}

impl Names {
    pub fn number(&mut self, name: &str) -> usize {
        let key = name.to_uppercase();
        if let Some(&n) = self.all.get(&key) {
            return n;
        }
        let n = self.display.len();
        self.all.insert(key, n);
        self.display.push(name.to_string());
        n
    }

    pub fn name(&self, n: usize) -> &str {
        &self.display[n]
    }
}

/// A drawing taken apart, each piece still known by the thing it is part of.
pub(super) struct Apart<'a> {
    source: &'a Drawing,
    flat: Drawing,
    /// The pieces of each entity.
    pieces: Vec<Range<usize>>,
    /// Entities that are one thing.
    things: Vec<(Range<usize>, Option<RunKind>)>,
    /// For each entity, its corners in the drawing.
    corners: Vec<Option<Rect>>,
    /// The look and the number of each layer of `flat`.
    layers: Vec<(Look, usize)>,
    /// Whether what has the colour of each shows on paper: 255 is white.
    seen: Vec<bool>,
    hidden: Vec<bool>,
    scale: f64,
}

/// Which attributes hold a device's own number, and which layers and blocks are left out.
pub(super) struct Rules<'a> {
    pub id_tags: &'a [String],
    pub skip: &'a dyn Fn(&str) -> bool,
}

impl<'a> Apart<'a> {
    pub fn new(source: &'a Drawing, runs: &[Run], hides: &dyn Fn(&str) -> bool, finest: f64, names: &mut Names) -> Self {
        let (flat, ends) = source.flat_with_ends(hides, Some(FINE * finest));
        let mut from = 0;
        let pieces: Vec<Range<usize>> = ends.into_iter().map(|end| std::mem::replace(&mut from, end)..end).collect();
        let mut things = Vec::new();
        let mut next = 0;
        for r in runs.iter().filter(|r| r.end <= source.entities.len()) {
            things.extend((next..r.start).map(|i| (i..i + 1, None)));
            things.push((r.start..r.end, Some(r.kind)));
            next = r.end;
        }
        things.extend((next..source.entities.len()).map(|i| (i..i + 1, None)));
        let scale = flat.resolved_scale();
        let corners = |r: &Range<usize>| {
            let own = flat.entities[r.clone()].iter().filter_map(|e| e.shape.bounds_in(e.scale.unwrap_or(scale), flat.letters_of(e)));
            own.map(|(lo, hi)| Rect::new(lo, hi)).reduce(|a, b| a.with(&b))
        };
        let corners = pieces.iter().map(corners).collect();
        let look = |l: &super::super::Layer| color(l.color) | if l.linetype.pattern().is_empty() { 0 } else { DASHED };
        let layers = flat.layers.iter().map(|l| (look(l), names.number(&l.name))).collect();
        let seen = flat.layers.iter().map(|l| l.color != 255).collect();
        let hidden = source.layers.iter().map(|l| l.frozen || l.off || hides(&l.name)).collect();
        Self { source, flat, pieces, things, corners, layers, seen, hidden, scale }
    }

    /// The look of every layer, by its number.
    pub fn looks(&self) -> impl Iterator<Item = (usize, Look)> + '_ {
        self.layers.iter().map(|(look, number)| (*number, *look))
    }

    /// Everything that `to_paper` puts inside `window`, wholly or in part.
    pub fn things(&self, to_paper: &DAffine2, window: Option<&Rect>, rules: &Rules) -> Vec<Thing> {
        let mut out = Vec::new();
        for (own, run) in &self.things {
            if let Some(t) = self.thing(own, *run, to_paper, window, rules) {
                // A chain of dimensions is several, as it is in a file.
                if t.kind == Kind::Dimension && run.is_none() && t.texts.len() > 1 { out.extend(t.each_dimension()) } else { out.push(t) }
            }
        }
        out
    }

    fn thing(&self, own: &Range<usize>, run: Option<RunKind>, m: &DAffine2, window: Option<&Rect>, rules: &Rules) -> Option<Thing> {
        let first = &self.source.entities[own.start];
        let layer = &self.source.layers[first.layer].name;
        if layer == PAPER_EDGE || (rules.skip)(layer) {
            return None;
        }
        let shown = |r: &Rect| window.is_none_or(|w| w.meets(r));
        let place = self.corners[own.clone()].iter().flatten().copied().reduce(|a, b| a.with(&b)).map(|c| c.moved(m));
        let on = |p: DVec2| m.transform_point2(p);
        let new = |kind: Kind, name: &str, at: DVec2| Thing {
            kind,
            name: name.to_string(),
            title: name.to_string(),
            is_symbol: matches!(&first.shape, Shape::Insert(i) if i.on_paper),
            id: String::new(),
            layer: layer.clone(),
            at,
            strokes: Vec::new(),
            texts: Vec::new(),
            tips: Vec::new(),
            place: place.unwrap_or(Rect::new(at, at)),
            parted: Vec::new(),
        };
        let mut thing = match &first.shape {
            Shape::Insert(Insert { block, at, .. }) if block.link.is_none() && let Some(side) = &block.side => {
                Thing { title: side.of.clone(), ..new(Kind::Block, &block.name, on(*at)) }
            }
            Shape::Insert(i) => match &i.block.link {
                Some(link) => new(Kind::Link, link.path.rsplit(['/', '\\']).next().unwrap_or(&i.block.name), on(i.at)),
                None => new(Kind::Block, &i.block.name, on(i.at)),
            },
            Shape::Image(p) => new(Kind::Picture, &p.image.name, on(p.at)),
            Shape::Path(p) if run.is_none() && is_cloud(p) => new(Kind::Cloud, "", place?.middle()),
            _ => new(Kind::Lines, "", place?.middle()),
        };
        if thing.kind == Kind::Link {
            let hidden = self.hidden.get(first.layer).copied().unwrap_or(false);
            if hidden || !shown(&thing.place) {
                return None;
            }
        } else if place.is_none_or(|p| !shown(&p)) {
            return None;
        }
        match &first.shape {
            Shape::Dimension(_) => thing.kind = Kind::Dimension,
            Shape::Leader { tip, .. } => {
                thing.kind = Kind::Note;
                thing.tips = vec![on(*tip)];
            }
            Shape::Note(n) => {
                thing.kind = if n.text.trim().is_empty() { Kind::Leader } else { Kind::Note };
                thing.tips = n.tips.iter().map(|p| on(*p)).collect();
            }
            Shape::Text { .. } | Shape::Styled(_) if run.is_none() => thing.kind = Kind::Note,
            _ => {}
        }
        let grown = m.matrix2.determinant().abs().sqrt();
        for (n, e) in own.clone().zip(&self.source.entities[own.clone()]) {
            let mut said = Vec::new();
            for piece in &self.flat.entities[self.pieces[n].clone()] {
                let letters = self.flat.letters_of(piece);
                let paper = piece.scale.unwrap_or(self.scale);
                for part in piece.shape.drawn_in(paper, letters).iter() {
                    if let (Some(RunKind::Leader), Shape::Path(p)) = (run, part)
                        && let Some(&(tip, _)) = p.vertices.first()
                    {
                        thing.tips.push(on(tip));
                    }
                    let (ink, _) = piece.shape.look_of(part, piece.ink, piece.pen);
                    let (layer_look, number) = self.layers[piece.layer];
                    let shows = match ink {
                        Ink::Index(c) => c != 255,
                        _ => self.seen[piece.layer],
                    };
                    if !shows || !self.flat.layers[piece.layer].plotted || (rules.skip)(&self.flat.layers[piece.layer].name) {
                        continue;
                    }
                    let placed = part.transformed(m, FINE);
                    if let Shape::Text { text, .. } = &placed {
                        if let Some((lo, hi)) = placed.bounds_in(paper * grown, letters)
                            && !text.trim().is_empty()
                        {
                            said.push((text.clone(), Rect::new(lo, hi)));
                            thing.parted.push(thing.strokes.len());
                        }
                        continue;
                    }
                    let colour = match ink {
                        Ink::Index(c) => color(c),
                        _ => layer_look & !DASHED,
                    };
                    let fill = match &placed {
                        Shape::Solid(_) => SOLID,
                        Shape::Fill(f) if f.is_solid() => SOLID,
                        Shape::Fill(_) | Shape::Hatch(_) => PATTERN,
                        _ => 0,
                    };
                    let linetype = piece.pen.linetype.unwrap_or(self.flat.layers[piece.layer].linetype);
                    let dashed = if fill == 0 && !linetype.pattern().is_empty() { DASHED } else { 0 };
                    let look = colour | fill | dashed;
                    for (points, closed) in placed.outlines(FINE) {
                        let last = if closed { points.first().copied() } else { None };
                        let ends = points.iter().skip(1).copied().chain(last);
                        thing.strokes.extend(points.iter().zip(ends).map(|(a, b)| Stroke { a: *a, b, look, layer: number }));
                    }
                }
            }
            self.words_of(&e.shape, said, &mut thing, rules);
        }
        if run == Some(RunKind::Dimension) {
            thing.kind = Kind::Dimension;
        } else if run == Some(RunKind::Leader) {
            thing.kind = if thing.texts.is_empty() { Kind::Leader } else { Kind::Note };
        }
        let inside = thing.strokes.iter().flat_map(|s| [s.a, s.b]).chain(thing.texts.iter().flat_map(|t| [t.place.lo, t.place.hi]));
        match Rect::of(inside) {
            Some(place) => thing.place = place,
            None if thing.kind != Kind::Link => return None,
            None => {}
        }
        if thing.kind == Kind::Lines {
            thing.at = thing.place.middle();
        }
        Some(thing)
    }

    /// Give a thing the texts one of its entities shows: `said` are their pieces.
    fn words_of(&self, shape: &Shape, said: Vec<(String, Rect)>, thing: &mut Thing, rules: &Rules) {
        let whole = |words: String, pieces: &[(String, Rect)]| {
            let place = pieces.iter().map(|p| p.1).reduce(|a, b| a.with(&b))?;
            Some(Said { tag: None, key: key(&words), words, place })
        };
        let joined = |pieces: &[(String, Rect)]| pieces.iter().map(|p| p.0.as_str()).collect::<Vec<_>>().join(" ");
        if said.is_empty() && !matches!(shape, Shape::Insert(_)) {
            return;
        }
        match shape {
            Shape::Insert(i) => {
                let mut attributes: Vec<(String, String)> = i
                    .shown()
                    .map(|(a, value)| {
                        let words = a.styled.as_ref().map_or_else(|| value.to_string(), |t| StyledText { raw: value.to_string(), ..(**t).clone() }.words());
                        (a.tag.clone(), words)
                    })
                    .collect();
                let known = |tag: &&String| i.attributes().find(|(a, v)| a.tag.eq_ignore_ascii_case(tag) && !v.trim().is_empty() && !v.contains('?'));
                if let Some((_, id)) = rules.id_tags.iter().find_map(|tag| known(&tag)) {
                    thing.id = id.trim().to_string();
                }
                for (words, place) in said {
                    let key = key(&words);
                    let tag = attributes.iter().position(|(_, v)| self::key(v) == key).map(|n| attributes.remove(n).0);
                    thing.texts.push(Said { tag, words, key, place });
                }
            }
            Shape::Dimension(_) => thing.texts.extend(said.iter().filter_map(|p| whole(p.0.clone(), std::slice::from_ref(p)))),
            Shape::Styled(t) => thing.texts.extend(whole(t.words(), &said)),
            Shape::Note(n) if !n.text.trim().is_empty() => thing.texts.extend(whole(n.text.clone(), &said)),
            _ => thing.texts.extend(whole(joined(&said), &said)),
        }
    }

    /// The box round the lines on a layer, on paper.
    pub fn on_layer(&self, layer: &str, m: &DAffine2) -> Option<Rect> {
        let there = |e: &&super::super::Entity| self.flat.layers[e.layer].name.eq_ignore_ascii_case(layer) && !e.shape.on_paper();
        let boxes = self.flat.entities.iter().filter(there).filter_map(|e| e.shape.bounds_in(self.scale, self.flat.letters_of(e)));
        boxes.map(|(lo, hi)| Rect::new(lo, hi)).reduce(|a, b| a.with(&b)).map(|r| r.moved(m))
    }
}

fn color(index: u8) -> Look {
    let [r, g, b] = plotted_rgb(index);
    Look::from(r) << 16 | Look::from(g) << 8 | Look::from(b)
}

/// Whether an outline is a revision cloud: Montana's, or drawn by a CAD program or a hand.
fn is_cloud(p: &Path) -> bool {
    let bent = p.segments().filter(|(a, b, k)| a != b && (0.25..=1.1).contains(&k.abs())).count();
    let all = p.segments().filter(|(a, b, _)| a != b).count();
    let same_way = p.segments().filter(|s| s.2 > 0.0).count();
    let ends = p.vertices.first().zip(p.vertices.last()).is_some_and(|(a, b)| p.closed || a.0.distance(b.0) < 1e-6);
    let turns = p.as_circle().is_none();
    all >= 8 && ends && turns && bent * 10 >= all * 9 && (same_way * 10 >= all * 9 || same_way * 10 <= all)
}
