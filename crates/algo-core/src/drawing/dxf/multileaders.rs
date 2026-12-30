//! Notes in DXF as `MULTILEADER`s: one entity that holds a text and its leaders, so that they stay
//! together when someone moves it. AutoCAD 2008 and later know them.

use std::cell::RefCell;
use std::io::Write;

use glam::{DVec2, DVec3};

use super::annotations::words;
use super::blocks::Definition;
use super::notes::{DOT, DOT_ACROSS};
use super::{Dxf, ROOT, dxf_text};
use crate::drawing::text::text_size;
use crate::drawing::{Align, Form, Ink, LeaderEnd, LeaderMeets, Note, VAlign};
use crate::error::Result;

// Handles of the block for leaders that end in nothing, and of the list of styles with its first.
const NONE: u32 = 0x34;
const NONE_BEGIN: u32 = 0x35;
const NONE_END: u32 = 0x36;
const STYLES: u32 = 0x37;
const STANDARD: u32 = 0x38;
/// The record of the line type `ByBlock`.
const LINE_BY_BLOCK: u32 = 0x14;

const NONE_NAME: &str = "_None";

/// What a multileader looks like, in the drawing's units: the style new ones like it can be made in.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Look {
    height: f64,
    end: LeaderEnd,
    /// Length of an arrow, which a dot is a part of.
    arrow: f64,
    gap: f64,
    landing: f64,
    level: i64,
    ink: Ink,
    lineweight: i64,
    /// Handle of the text style.
    text: u32,
    /// Which side of the text its lines start from, counted from 1 on the left.
    side: i64,
    /// The plot scale it is for.
    scale: f64,
}

/// The multileaders of a file: their styles, and how many there are.
#[derive(Default)]
pub(super) struct MultiLeaders {
    styles: RefCell<Vec<(Look, u32)>>,
    count: RefCell<usize>,
}

impl MultiLeaders {
    pub fn is_empty(&self) -> bool {
        self.styles.borrow().is_empty()
    }

    pub fn has_dot(&self) -> bool {
        self.styles.borrow().iter().any(|s| s.0.end == LeaderEnd::Dot)
    }

    /// Entry for the file's root dictionary; none without multileaders.
    pub fn dictionary(&self) -> Option<(&'static str, u32)> {
        (!self.is_empty()).then_some(("ACAD_MLEADERSTYLE", STYLES))
    }
}

/// A colour as multileaders hold it: its kind in the first byte.
fn raw(ink: Ink) -> i32 {
    let raw: u32 = match ink {
        Ink::ByLayer => 0xC000_0000,
        Ink::ByBlock => 0xC100_0000,
        Ink::Index(c) => 0xC300_0000 | u32::from(c),
    };
    raw.cast_signed()
}

/// The colour of the drawing area.
const PAPER: i32 = 0xC800_0000_u32.cast_signed();

/// Where the text of a multileader stands, and what it says.
struct Text {
    /// The upper end of the side its lines start from (or the exact attachment point when imported).
    at: DVec2,
    /// Horizontal alignment (`1` left, `2` centre, `3` right).
    side: i64,
    /// MTEXT attachment point (`1..=9`).
    place: i64,
    way: DVec2,
    width: f64,
    spacing: (i64, f64),
    /// Its left end, along `way` from `at`.
    left: f64,
    raw: String,
    height: f64,
    style: u32,
}

impl<W: Write> Dxf<'_, W> {
    pub(super) fn multileader(&mut self, layer: &str, note: &Note, scale: f64) -> Result<()> {
        let mut laid = note.laid_out(scale, self.letters);
        let Some(text) = self.multileader_text(note, scale) else {
            return Ok(());
        };
        // Trim any underline tail on the first leader before computing the landing length.
        let raw_end = note.given.as_ref().and_then(|g| g.joint).map_or(laid.end, |j| j.end);
        if let Some(l) = laid.leaders.first_mut() {
            if l.len() >= 3 && l[l.len() - 2].distance(raw_end) <= 1e-6 * text.height {
                l.pop();
            } else if let Some(p) = l.last_mut() {
                *p = raw_end;
            }
            while l.len() > 2 && l[l.len() - 2].distance(raw_end) <= 1e-6 * text.height {
                l.pop();
            }
        }
        let Some((end, landing, gap, level)) = joint(note, &laid, scale) else {
            return Ok(());
        };
        if let Some(p) = laid.leaders.first_mut().and_then(|l| l.last_mut()) {
            *p = end;
        }
        laid.leaders.retain(|l| l.len() > 1);
        // Leaders that end in one point are one branch, with one level piece.
        let mut branches: Vec<Vec<Vec<DVec2>>> = Vec::new();
        for l in laid.leaders {
            let ends = |b: &Vec<Vec<DVec2>>| b[0][b[0].len() - 1].distance(l[l.len() - 1]) <= 1e-6 * text.height;
            match branches.iter_mut().find(|b| ends(b)) {
                Some(b) => b.push(l),
                None => branches.push(vec![l]),
            }
        }
        let dot = note.end == LeaderEnd::Dot;
        let arrow = scale * if dot { note.dot() / DOT_ACROSS } else { note.arrow };
        let look = Look {
            height: text.height,
            end: note.end,
            arrow,
            gap,
            landing,
            level,
            ink: if note.ink == Ink::ByLayer { Ink::ByBlock } else { note.ink },
            lineweight: note.lineweight.map_or(-2, |w| super::nearest_lineweight(w).into()),
            text: text.style,
            side: text.side,
            scale,
        };
        let style = self.multileader_style(look);
        *self.tables.multileaders.count.borrow_mut() += 1;

        self.entity("MULTILEADER", layer, "AcDbMLeader")?;
        self.put(270, 2)?;
        self.put(300, "CONTEXT_DATA{")?;
        self.num(40, 1.0)?;
        // Where a leader from the left would end, whichever side they come from.
        let left = text.at + text.way * (text.left - gap);
        let first = branches.first().and_then(|b| b[0].last().copied()).unwrap_or(left);
        self.at3(10, DVec2::new(left.x, first.y).extend(0.0))?;
        self.num(41, text.height)?;
        self.num(140, arrow)?;
        self.num(145, gap)?;
        for (code, v) in [(174, level), (175, level), (176, text.side - 1), (177, 0), (290, 1)] {
            self.put(code, v)?;
        }
        self.put(304, &text.raw)?;
        self.at3(11, DVec3::Z)?;
        self.handle(340, text.style)?;
        self.at3(12, text.at.extend(0.0))?;
        self.at3(13, text.way.extend(0.0))?;
        self.num(42, text.way.to_angle())?;
        self.num(43, text.width)?;
        self.num(44, 0.0)?;
        self.num(45, text.spacing.1)?;
        for (code, v) in [(170, text.spacing.0), (90, raw(Ink::ByBlock).into()), (171, text.place), (172, 1)] {
            self.put(code, v)?;
        }
        let ground = self.ground;
        self.put(91, ground.and_then(|g| g.color).map_or(PAPER, |c| raw(Ink::Index(c))))?;
        self.num(141, 1.0 + ground.map_or(crate::drawing::Ground::USUAL, |g| g.margin))?;
        for (code, v) in [(92, 0), (291, ground.is_some_and(|g| g.color.is_none()).into()), (292, ground.is_some().into()), (173, 0), (293, 0)] {
            self.put(code, v)?;
        }
        self.num(142, 0.0)?;
        self.num(143, 0.0)?;
        for (code, v) in [(294, 0), (295, 0), (296, 0)] {
            self.put(code, v)?;
        }
        for (code, p) in [(110, text.at.extend(0.0)), (111, DVec3::X), (112, DVec3::Y)] {
            self.at3(code, p)?;
        }
        self.put(297, 0)?;
        let mut line_index = 0usize;
        for (n, b) in branches.iter().enumerate() {
            self.branch(n, b, landing, note.leftward, &mut line_index)?;
        }
        self.put(272, 9)?;
        self.put(273, 9)?;
        self.put(301, "}")?;

        self.handle(340, style)?;
        // Nothing differs from the style.
        self.put(90, 0)?;
        self.put(170, 1)?;
        self.put(91, raw(look.ink))?;
        self.handle(341, LINE_BY_BLOCK)?;
        self.put(171, look.lineweight)?;
        self.put(290, 1)?;
        self.put(291, (landing > 0.0) as u8)?;
        self.num(41, landing)?;
        if let Some(h) = head(look.end) {
            self.handle(342, h)?;
        }
        self.num(42, arrow)?;
        self.put(172, 2)?;
        self.handle(343, text.style)?;
        for (code, v) in [(173, level), (95, level), (174, 1), (175, text.side - 1), (92, raw(Ink::ByBlock).into()), (292, 0), (93, raw(Ink::ByBlock).into())] {
            self.put(code, v)?;
        }
        self.at3(10, DVec3::ONE)?;
        self.num(43, 0.0)?;
        for (code, v) in [(176, 0), (293, 0), (294, 0), (178, 0), (179, text.side)] {
            self.put(code, v)?;
        }
        self.num(45, 1.0)?;
        for (code, v) in [(271, 0), (272, 9), (273, 9)] {
            self.put(code, v)?;
        }
        Ok(())
    }

    /// The leaders that end in one point, their level piece `landing` long.
    fn branch(&mut self, number: usize, leaders: &[Vec<DVec2>], landing: f64, leftward: bool, line_index: &mut usize) -> Result<()> {
        let last = &leaders[0];
        let (before, end) = (last[last.len() - 2], last[last.len() - 1]);
        let way = if landing > 0.0 {
            (end - before).normalize_or(DVec2::X)
        } else if (end.x - before.x).abs() <= 1e-9 {
            DVec2::X * if leftward { -1.0 } else { 1.0 }
        } else {
            DVec2::X * if end.x < before.x { -1.0 } else { 1.0 }
        };
        let bend = end - way * landing;
        self.put(302, "LEADER{")?;
        self.put(290, 1)?;
        self.put(291, 1)?;
        self.at3(10, bend.extend(0.0))?;
        self.at3(11, way.extend(0.0))?;
        self.put(90, number)?;
        self.num(40, landing)?;
        for l in leaders {
            self.put(304, "LEADER_LINE{")?;
            // The bend before the level piece is the branch's own.
            let own = l[..l.len() - 1].iter().enumerate().filter(|(k, p)| *k == 0 || p.distance(bend) > 1e-9 * landing.max(1.0));
            for (_, p) in own {
                self.at3(10, p.extend(0.0))?;
            }
            self.put(91, *line_index)?;
            *line_index += 1;
            self.put(92, raw(Ink::ByBlock))?;
            self.put(305, "}")?;
        }
        self.put(271, 0)?;
        self.put(303, "}")
    }

    fn multileader_text(&self, note: &Note, scale: f64) -> Option<Text> {
        let tables = self.tables;
        if let Some(t) = note.given.as_ref().and_then(|g| g.text.as_ref()) {
            let Form::Paragraph { width, place, spacing, .. } = t.form else { return None };
            let way = DVec2::from_angle(t.angle);
            let place = if (1..=9).contains(&place) { place } else { 1 };
            let side = (place - 1).rem_euclid(3) + 1;
            let left = t.bounds().map_or(0.0, |(lo, _)| if side == 1 || t.angle != 0.0 { 0.0 } else { lo.x - t.at.x });
            let style = tables.text_style_handle(&t.style)?;
            return Some(Text { at: t.at, side, place, way, width, spacing, left, raw: dxf_text(&t.raw), height: t.height, style });
        }
        let laid = note.laid_out(scale, self.letters);
        let height = note.height * scale;
        let size = text_size(&note.text) * height;
        let down = match laid.valign {
            VAlign::Top => 0.0,
            VAlign::Middle => 0.5,
            VAlign::Base => 1.0,
        };
        let (side, left) = match laid.align {
            Align::Left => (1, 0.0),
            Align::Center => (2, -0.5 * laid.width),
            Align::Right => (3, -laid.width),
        };
        let letters = self.letters.for_text(&note.text);
        tables.fonts.style_for(letters, &note.text);
        Some(Text {
            at: laid.text_at + DVec2::Y * (down * size.y),
            side,
            place: side,
            way: DVec2::X,
            width: 0.0,
            spacing: (1, 1.0),
            left,
            raw: words(&note.text, true),
            height,
            style: tables.fonts.handle(letters),
        })
    }

    /// The handle of the style that looks like this, a new one the first time.
    fn multileader_style(&mut self, look: Look) -> u32 {
        let mut styles = self.tables.multileaders.styles.borrow_mut();
        if let Some(s) = styles.iter().find(|s| s.0 == look) {
            return s.1;
        }
        self.next += 1;
        styles.push((look, self.next - 1));
        self.next - 1
    }

    /// The block of leaders that end in nothing.
    pub(super) fn none_block(&self) -> Option<Definition> {
        let used = self.tables.multileaders.styles.borrow().iter().any(|s| s.0.end == LeaderEnd::Plain);
        used.then(|| Definition { name: NONE_NAME.into(), ..Definition::space(NONE, NONE_BEGIN, NONE_END, "") })
    }

    pub(super) fn multileader_classes(&mut self) -> Result<()> {
        if self.tables.multileaders.is_empty() {
            return Ok(());
        }
        let (count, styles) = (*self.tables.multileaders.count.borrow(), self.tables.multileaders.styles.borrow().len() + 1);
        self.class("MULTILEADER", "AcDbMLeader", "ACDB_MLEADER_CLASS", 1025, (count, 1))?;
        self.class("MLEADERSTYLE", "AcDbMLeaderStyle", "ACDB_MLEADERSTYLE_CLASS", 4095, (styles, 0))
    }

    /// The styles of the file's multileaders. AutoCAD wants one called `Standard`, which is the first.
    pub(super) fn multileader_styles(&mut self) -> Result<()> {
        let styles = self.tables.multileaders.styles.borrow().clone();
        let Some(first) = styles.first() else { return Ok(()) };
        let mut all: Vec<(String, Look, u32)> = vec![("Standard".into(), first.0, STANDARD)];
        for (look, handle) in &styles {
            let usual = look.name();
            let taken = |n: &String| all.iter().any(|a| a.0 == *n);
            let name = std::iter::once(usual.clone()).chain((2..).map(|k| format!("{usual}_{k}"))).find(|n| !taken(n)).unwrap_or(usual);
            all.push((name, *look, *handle));
        }
        let entries: Vec<(&str, u32)> = all.iter().map(|a| (a.0.as_str(), a.2)).collect();
        self.dictionary(STYLES, ROOT, &entries)?;
        for (name, look, handle) in &all {
            self.multileader_record(name, look, *handle)?;
        }
        Ok(())
    }

    fn multileader_record(&mut self, name: &str, look: &Look, handle: u32) -> Result<()> {
        self.put(0, "MLEADERSTYLE")?;
        self.handle(5, handle)?;
        self.put(102, "{ACAD_REACTORS")?;
        self.handle(330, STYLES)?;
        self.put(102, "}")?;
        self.handle(330, STYLES)?;
        self.put(100, "AcDbMLeaderStyle")?;
        // Of the text and the leaders, the leaders are drawn last, over the text's background.
        for (code, v) in [(179, 2), (170, 2), (171, 0), (172, 0), (90, 2)] {
            self.put(code, v)?;
        }
        self.num(40, 0.0)?;
        self.num(41, 0.0)?;
        self.put(173, 1)?;
        self.put(91, raw(look.ink))?;
        self.handle(340, LINE_BY_BLOCK)?;
        self.put(92, look.lineweight)?;
        self.put(290, 1)?;
        self.num(42, look.gap)?;
        self.put(291, (look.landing > 0.0) as u8)?;
        self.num(43, look.landing)?;
        self.put(3, name)?;
        if let Some(h) = head(look.end) {
            self.handle(341, h)?;
        }
        self.num(44, look.arrow)?;
        self.put(300, "")?;
        self.handle(342, look.text)?;
        for (code, v) in [(174, look.level), (178, look.level), (175, 1), (176, look.side - 1), (93, raw(Ink::ByBlock).into())] {
            self.put(code, v)?;
        }
        self.num(45, look.height)?;
        self.put(292, 0)?;
        self.put(297, 0)?;
        self.num(46, look.height)?;
        self.put(94, raw(Ink::ByBlock))?;
        self.num(47, 1.0)?;
        self.num(49, 1.0)?;
        self.num(140, 1.0)?;
        self.put(293, 1)?;
        self.num(141, 0.0)?;
        self.put(294, 1)?;
        self.put(177, 0)?;
        self.num(142, 1.0)?;
        self.put(295, 0)?;
        self.put(296, 0)?;
        self.num(143, 1.5 * look.height)?;
        for (code, v) in [(271, 0), (272, 9), (273, 9)] {
            self.put(code, v)?;
        }
        Ok(())
    }
}

impl Look {
    /// By its sizes on paper, like the dimension styles.
    fn name(&self) -> String {
        let mm = |x: f64| (x / self.scale * 1000.0).round() / 1000.0;
        let end = match self.end {
            LeaderEnd::Arrow => "ARROW",
            LeaderEnd::Dot => "DOT",
            LeaderEnd::Plain => "PLAIN",
        };
        let scale = if self.scale == 1.0 { String::new() } else { format!("-AT{}", self.scale) };
        format!("MONTANA-NOTE-{}MM-{end}{scale}", mm(self.height)).replace('.', "_")
    }
}

/// The block a leader ends in; none for the usual arrow.
fn head(end: LeaderEnd) -> Option<u32> {
    match end {
        LeaderEnd::Arrow => None,
        LeaderEnd::Dot => Some(DOT),
        LeaderEnd::Plain => Some(NONE),
    }
}

/// Where the first leader of a note ends, how long its level piece is there, how far the text is from
/// it, and which height of the text it is level with.
fn joint(note: &Note, laid: &crate::drawing::notes::Laid, scale: f64) -> Option<(DVec2, f64, f64, i64)> {
    let given = note.given.as_ref().map(|g| g.joint);
    let (end, wanted, gap, level) = match given {
        Some(j) => j.map(|j| (j.end, j.landing, j.gap, j.level))?,
        None => {
            let level = match note.meets {
                LeaderMeets::FirstLine => 1,
                LeaderMeets::Middle => 2,
                // With a line under the last line of the text, or under its first.
                LeaderMeets::Underline => 5,
                LeaderMeets::Between => 6,
            };
            (laid.end, note.landing * scale, note.gap() * scale, level)
        }
    };
    // All of them have to be level that far, and one that is nothing else keeps a piece before it.
    let long = |(n, l): (usize, &Vec<DVec2>)| {
        let [.., before, last] = l[..] else { return f64::INFINITY };
        let last = if n == 0 { end } else { last };
        let piece = last - before;
        if piece.y.abs() > 1e-6 * piece.length() {
            0.0
        } else if l.len() == 2 {
            0.5 * piece.length()
        } else {
            piece.length()
        }
    };
    let landing = laid.leaders.iter().enumerate().map(long).fold(wanted, f64::min);
    Some((end, landing, gap, level))
}
