//! Backgrounds behind texts, so that lines and hatches don't run through their words.
//!
//! A background hides the drawing under it: lines, hatches, pictures and blocks. Dimensions, notes,
//! marks and other texts of the drawing are drawn over it, so that none of them can get lost.

use glam::DVec2;

use super::color::plotted_rgb;
use super::text::text_size;
use super::{Align, Dimension, Drawing, Entity, Form, Letters, Path, Shape, StyledText, VAlign, bad, matches_name};
use crate::error::Result;

/// What lies behind the texts of an entity.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ground {
    /// A colour index, or none for the paper's own colour.
    pub color: Option<u8>,
    /// How far it reaches past the letters on every side, in their heights.
    pub margin: f64,
    /// Its entity stays where it is among the others, as one from a file does.
    pub in_place: bool,
}

/// The widest margin CAD programs take, in letter heights.
const WIDEST: f64 = 4.0;

impl Ground {
    /// Half a letter's height all round, as CAD programs offer it.
    pub const USUAL: f64 = 0.5;

    pub fn new(color: Option<u8>, margin: f64) -> Result<Self> {
        if !(0.0..=WIDEST).contains(&margin) {
            return Err(bad(format!("margin must be from 0 to {WIDEST} letter heights, got {margin}")));
        }
        Ok(Self { color, margin, in_place: false })
    }

    /// Its colour on white paper.
    pub(super) fn rgb(self) -> [u8; 3] {
        self.color.map_or([255; 3], plotted_rgb)
    }

    /// The same behind the texts of a dimension, whose own line it must leave alone.
    pub(super) fn of_dimension(self, d: &Dimension) -> Self {
        Self { margin: self.margin.min(d.style().clear()), ..self }
    }
}

/// The room a text takes, along its lines and up them.
#[derive(Debug, Clone, Copy)]
struct Room {
    /// The direction of its lines.
    along: DVec2,
    lo: DVec2,
    hi: DVec2,
    height: f64,
}

impl Room {
    fn new(angle: f64, height: f64) -> Self {
        Self { along: DVec2::from_angle(angle), lo: DVec2::INFINITY, hi: DVec2::NEG_INFINITY, height }
    }

    /// Where a point of the drawing is, seen along the lines.
    fn seen(&self, p: DVec2) -> DVec2 {
        DVec2::new(p.dot(self.along), p.dot(self.along.perp()))
    }

    fn add(&mut self, lo: DVec2, hi: DVec2) {
        (self.lo, self.hi) = (self.lo.min(lo), self.hi.max(hi));
    }

    /// Of a plain text.
    fn of(shape: &Shape, scale: f64, letters: Letters) -> Option<Self> {
        let Shape::Text { at, height, text, angle, align, valign } = shape else { return None };
        if text.trim().is_empty() {
            return None;
        }
        let mut room = Self::new(*angle, height * scale);
        let size = text_size(text) * room.height * DVec2::new(letters.stretch_of(text), 1.0);
        let left = match align {
            Align::Left => 0.0,
            Align::Center => 0.5,
            Align::Right => 1.0,
        };
        let down = match valign {
            VAlign::Top => 1.0,
            VAlign::Middle => 0.5,
            VAlign::Base => 0.0,
        };
        let lo = room.seen(*at) - size * DVec2::new(left, down);
        room.add(lo, lo + size);
        Some(room)
    }

    /// Of a text with its own formatting. One that is wrapped takes the width it is wrapped to, also
    /// where its lines are shorter, as in CAD programs.
    fn of_styled(text: &StyledText) -> Option<Self> {
        let mut room = Self::new(text.angle, text.height);
        for r in text.runs() {
            let at = room.seen(r.at);
            room.add(at, at + DVec2::new(text_size(&r.text).x * r.letters.stretch_of(&r.text), 1.0) * r.height);
        }
        if room.lo.x > room.hi.x {
            return None;
        }
        if let Form::Paragraph { width, place, .. } = text.form
            && width > 0.0
        {
            let left = room.seen(text.at).x - width * 0.5 * ((place.clamp(1, 9) - 1) % 3) as f64;
            (room.lo.x, room.hi.x) = (room.lo.x.min(left), room.hi.x.max(left + width));
        }
        Some(room)
    }

    /// Its corners, `margin` letter heights outside of it.
    fn corners(&self, margin: f64) -> [DVec2; 4] {
        let out = DVec2::splat(margin * self.height);
        let (lo, hi) = (self.lo - out, self.hi + out);
        [lo, DVec2::new(hi.x, lo.y), hi, DVec2::new(lo.x, hi.y)].map(|p| self.along * p.x + self.along.perp() * p.y)
    }
}

impl Entity {
    /// Whether it says anything a background could go behind.
    fn has_words(&self) -> bool {
        match &self.shape {
            Shape::Text { text, .. } | Shape::Leader { text, .. } => !text.trim().is_empty(),
            Shape::Note(n) => n.has_text(),
            Shape::Styled(_) | Shape::Dimension(_) => true,
            _ => false,
        }
    }

    /// The rooms of its texts among the shapes it is drawn with.
    fn rooms<'a>(&self, scale: f64, parts: impl Iterator<Item = (&'a Shape, Letters)>) -> Vec<Room> {
        let styled = match &self.shape {
            Shape::Styled(t) => Some(&**t),
            Shape::Note(n) => n.given.as_ref().and_then(|g| g.text.as_ref()),
            _ => None,
        };
        match styled {
            Some(t) => Room::of_styled(t).into_iter().collect(),
            None => parts.filter_map(|(s, letters)| Room::of(s, scale, letters)).collect(),
        }
    }

    /// The outlines of its background, given the shapes it is drawn with at a plot scale.
    pub(super) fn grounds<'a>(&self, scale: f64, parts: impl Iterator<Item = (&'a Shape, Letters)>) -> Vec<[DVec2; 4]> {
        let Some(ground) = self.ground else { return Vec::new() };
        let ground = if let Shape::Dimension(d) = &self.shape { ground.of_dimension(d) } else { ground };
        self.rooms(scale, parts).into_iter().map(|r| r.corners(ground.margin)).collect()
    }

    /// Where it goes when backgrounds are drawn: what they hide, then texts on backgrounds, then
    /// everything they must not hide. Of the texts on backgrounds those with lines come last, notes
    /// after dimensions, as a line that ends under another text would be missed. What came with a file
    /// is part of the drawing, texts too.
    fn level(&self) -> u8 {
        if self.ground.is_some_and(|g| g.in_place) {
            return 0;
        }
        match (&self.shape, self.ground.is_some()) {
            (Shape::Note(_) | Shape::Leader { .. }, true) => 3,
            (Shape::Dimension(_), true) => 2,
            (_, true) => 1,
            (Shape::Text { .. } | Shape::Dimension(_) | Shape::Leader { .. }, _) => 4,
            (Shape::Note(n), _) if n.given.is_none() => 4,
            (Shape::Insert(i), _) if i.on_paper => 4,
            _ => 0,
        }
    }
}

/// Lower and upper corners of some points.
pub(super) struct Extent {
    pub lo: DVec2,
    pub hi: DVec2,
}

impl Extent {
    pub fn of(points: &[DVec2]) -> Self {
        let lo = points.iter().copied().fold(DVec2::INFINITY, DVec2::min);
        Self { lo, hi: points.iter().copied().fold(DVec2::NEG_INFINITY, DVec2::max) }
    }
}

/// The outline of a background.
pub(super) fn outline(corners: [DVec2; 4]) -> Path {
    Path { vertices: corners.map(|p| (p, 0.0)).to_vec(), closed: true }
}

/// The part of a line from `a` to `b` inside a convex outline that runs counterclockwise, as shares of
/// its length.
pub(super) fn inside(corners: &[DVec2], a: DVec2, b: DVec2) -> Option<[f64; 2]> {
    if corners.len() < 3 {
        return None;
    }
    let (mut from, mut to) = (0.0f64, 1.0f64);
    for (k, &p) in corners.iter().enumerate() {
        let side = corners[(k + 1) % corners.len()] - p;
        // How far inside this edge each end lies.
        let (s, t) = (side.perp_dot(a - p), side.perp_dot(b - p));
        if s < 0.0 && t < 0.0 {
            return None;
        }
        if s < 0.0 {
            from = from.max(s / (s - t));
        } else if t < 0.0 {
            to = to.min(s / (s - t));
        }
    }
    (from < to).then_some([from, to])
}

/// Whether two convex outlines share more than an edge.
fn overlap(a: &[DVec2; 4], b: &[DVec2; 4]) -> bool {
    let apart = |a: &[DVec2; 4], b: &[DVec2; 4]| {
        (0..4).any(|k| {
            let side = a[(k + 1) % 4] - a[k];
            b.iter().all(|p| side.perp_dot(*p - a[k]) <= 1e-9 * side.length_squared())
        })
    };
    !apart(a, b) && !apart(b, a)
}

fn quoted(words: &str) -> String {
    let words = words.split_whitespace().collect::<Vec<_>>().join(" ");
    match words.char_indices().nth(40) {
        Some((end, _)) => format!("`{}...`", words[..end].trim_end()),
        None => format!("`{words}`"),
    }
}

impl Drawing {
    /// Its entities in the order they are drawn in: as they are, but for backgrounds, which go over
    /// what they hide and under what they must not.
    pub(crate) fn in_order_indexed(&self) -> Vec<(usize, &Entity)> {
        let mut all: Vec<(usize, &Entity)> = self.entities.iter().enumerate().collect();
        if all.iter().any(|(_, e)| e.ground.is_some_and(|g| !g.in_place)) {
            all.sort_by_key(|(_, e)| e.level());
        }
        all
    }

    pub(crate) fn in_order(&self) -> Vec<&Entity> {
        self.in_order_indexed().into_iter().map(|(_, e)| e).collect()
    }

    /// Change the entities on layers named like one of `layers`, on the drawing and its sheets.
    /// Returns how many `change` had something to do with.
    fn change_on(&mut self, layers: &[String], change: &mut dyn FnMut(&mut Entity) -> bool) -> usize {
        let on: Vec<bool> = self.layers.iter().map(|l| layers.iter().any(|p| matches_name(p, &l.name))).collect();
        let mut count = 0;
        for e in self.entities.iter_mut().filter(|e| on[e.layer]) {
            count += usize::from(change(e));
        }
        count + self.layouts.iter_mut().map(|l| l.sheet.change_on(layers, change)).sum::<usize>()
    }

    /// Put a background behind every text, note and dimension on layers named like one of `layers`
    /// (`*` stands for any letters), on the drawing and its sheets, or take it away. Returns how many
    /// there are.
    pub fn set_ground(&mut self, layers: &[String], ground: Option<Ground>) -> usize {
        self.change_on(layers, &mut |e| {
            if !e.has_words() {
                return false;
            }
            e.ground = ground;
            if ground.is_some()
                && let Shape::Styled(t) = &mut e.shape
            {
                // Only paragraphs can have one in CAD programs.
                t.make_paragraph();
            }
            true
        })
    }

    /// Write every note on layers named like one of `layers` as one multileader, or as a text beside
    /// its leaders. Returns how many there are.
    pub fn set_multileaders(&mut self, layers: &[String], on: bool) -> usize {
        self.change_on(layers, &mut |e| {
            if on && let Some(note) = e.shape.as_note() {
                if !note.can_be_one() {
                    return false;
                }
                e.shape = Shape::Note(Box::new(note));
            }
            let Shape::Note(n) = &mut e.shape else { return false };
            if !n.can_be_one() {
                return false;
            }
            n.multileader = on;
            true
        })
    }

    /// Names of the layers its texts, notes and dimensions lie on, those of its sheets too.
    pub fn text_layers(&self) -> Vec<String> {
        let mut out: Vec<String> = Vec::new();
        for d in std::iter::once(self).chain(self.layouts.iter().map(|l| &l.sheet)) {
            for e in d.entities.iter().filter(|e| e.has_words()) {
                let name = &d.layers[e.layer].name;
                if !out.iter().any(|n| n.eq_ignore_ascii_case(name)) {
                    out.push(name.clone());
                }
            }
        }
        out.sort();
        out
    }

    /// What the backgrounds of texts hide that a reader would miss: words and leaders of other texts
    /// with a background, and texts that are part of the drawing. One line for each.
    pub fn hidden_by_grounds(&self) -> Vec<String> {
        let scale = self.resolved_scale();
        let mut out = Vec::new();
        struct Drawn {
            words: String,
            rooms: Vec<[DVec2; 4]>,
            lines: Vec<(DVec2, DVec2)>,
        }
        let mut under: Vec<Drawn> = Vec::new();
        for e in self.in_order() {
            let shows = self.layers.get(e.layer).is_none_or(|l| !l.frozen && !l.off);
            if !shows || !e.has_words() {
                continue;
            }
            let own = e.scale.unwrap_or(scale);
            let letters = e.shape.own_letters().unwrap_or(self.letters_of(e));
            let parts = e.shape.drawn_in(own, letters);
            let each = || parts.iter().map(|s| (s, letters));
            let words = match &e.shape {
                Shape::Text { text, .. } | Shape::Leader { text, .. } => text.clone(),
                Shape::Note(n) => n.text.clone(),
                Shape::Styled(t) => t.words(),
                _ => parts.iter().find_map(|s| if let Shape::Text { text, .. } = s { Some(text.clone()) } else { None }).unwrap_or_default(),
            };
            for corners in e.grounds(own, each()) {
                for Drawn { words: other, rooms, lines } in &under {
                    let what = if rooms.iter().any(|r| overlap(&corners, r)) {
                        "part of the text"
                    } else if lines.iter().any(|(a, b)| inside(&corners, *a, *b).is_some_and(|[s, t]| t - s > 1e-6)) {
                        "part of the lines of"
                    } else {
                        continue;
                    };
                    out.push(format!("the background of {} hides {what} {}", quoted(&words), quoted(other)));
                }
            }
            let rooms = e.rooms(own, each()).iter().map(|r| r.corners(0.0)).collect();
            let lines = parts.iter().filter_map(|s| if let Shape::Line(a, b) = s { Some((*a, *b)) } else { None }).collect();
            under.push(Drawn { words, rooms, lines });
        }
        out.extend(self.layouts.iter().flat_map(|l| l.sheet.hidden_by_grounds()));
        out
    }

    /// How many texts have a background and how many notes are multileaders, on the drawing, its
    /// sheets and in its blocks, each counted once: what a DXF needs a newer format for.
    pub fn newer_texts(&self) -> [usize; 2] {
        fn count(d: &Drawing, seen: &mut Vec<*const super::Block>, out: &mut [usize; 2]) {
            for e in &d.entities {
                out[0] += usize::from(e.ground.is_some());
                match &e.shape {
                    Shape::Note(n) => out[1] += usize::from(n.is_multileader()),
                    // What an external reference shows is in its own file.
                    Shape::Insert(i) if i.block.link.is_none() && !seen.contains(&std::sync::Arc::as_ptr(&i.block)) => {
                        seen.push(std::sync::Arc::as_ptr(&i.block));
                        count(&i.block.drawing, seen, out);
                    }
                    _ => {}
                }
            }
        }
        let (mut seen, mut out) = (Vec::new(), [0; 2]);
        count(self, &mut seen, &mut out);
        self.layouts.iter().for_each(|l| count(&l.sheet, &mut seen, &mut out));
        out
    }
}

#[cfg(test)]
mod tests;
