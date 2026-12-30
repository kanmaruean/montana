//! Signal diagrams: devices as boxes with named ports, and the cables between them, drawn from
//! lists. `list.rs` reads and checks the lists, `arrange.rs` places the devices in columns the way
//! the signals run, `route.rs` finds the cables' ways and `draw.rs` draws it all.
//!
//! Everything lies on a grid of half the distance between two ports, in paper millimetres, with the
//! upper left corner of the diagram at the origin.

mod arrange;
mod draw;
mod list;
mod route;

use super::text::{line_width, wrap};
use super::{Drawing, Letters, bad};
use crate::error::Result;

use arrange::{Arranged, Item, Link, Room, Tip, arrange};
use list::{End, Lists, Side, some_of};
use route::{At, Grid, Trip};

/// What to draw and how. Rows are cells of text; `list.rs` says what each cell is.
#[derive(Debug, Clone, PartialEq)]
pub struct DiagramSpec {
    pub devices: Vec<Vec<String>>,
    pub cables: Vec<Vec<String>>,
    pub kinds: Vec<Vec<String>>,
    /// Devices placed by hand.
    pub places: Vec<Vec<String>>,
    /// Put devices of a column in the order that has the fewest crossings, not in that of the list.
    pub untangle: bool,
    /// Cables longer than this in millimetres end in words at both ends; 0 for none.
    pub longest_line: f64,
    /// Fail when something in the lists is wrong, instead of drawing what is right.
    pub strict: bool,
    pub arrows: bool,
    /// Capital height of the ports' names, which everything else goes by.
    pub text_height: f64,
    /// Least space between devices one under another; 0 for the usual one.
    pub gap: f64,
    pub letters: Letters,
    /// What the names of the layers begin with.
    pub layer: String,
    pub device_color: u8,
    pub group_color: u8,
}

impl Default for DiagramSpec {
    fn default() -> Self {
        Self {
            devices: Vec::new(),
            cables: Vec::new(),
            kinds: Vec::new(),
            places: Vec::new(),
            untangle: false,
            longest_line: 0.0,
            strict: true,
            arrows: true,
            text_height: 2.0,
            gap: 0.0,
            letters: Letters::default(),
            layer: "SIGNAL".into(),
            device_color: 7,
            group_color: 8,
        }
    }
}

/// A diagram with its upper left corner at the origin.
#[derive(Debug, Clone, PartialEq)]
pub struct Diagram {
    pub drawing: Drawing,
    pub size: glam::DVec2,
    /// Where each device is: its ID, and how far right of and below the corner its own is.
    pub places: Vec<(String, f64, f64)>,
    /// How often cables cross.
    pub crossings: usize,
    pub notes: Vec<String>,
}

/// The most points a grid may have.
const LARGEST: i64 = 6_000_000;
/// Room kept for cables beside a column, in tenths of what they could need at most: more each time
/// a cable finds no way, or only a long one.
const TRACKS: [i32; 3] = [6, 10, 15];

/// A device drawn: its box in steps of the grid.
#[derive(Debug, Clone, PartialEq)]
struct Body {
    x: i32,
    y: i32,
    width: i32,
    height: i32,
    /// Height of the part with its name.
    head: i32,
    name: Vec<String>,
    /// How far its cables run straight on each side, and how far words reach beyond that.
    stub: [i32; 2],
    halo: [i32; 2],
}

impl Body {
    fn edge(&self, side: Side) -> i32 {
        if side == Side::Left { self.x } else { self.x + self.width }
    }

    /// The box with what stands beside it: left, top, right, bottom.
    fn around(&self) -> [i32; 4] {
        [self.x - self.halo[0], self.y, self.x + self.width + self.halo[1], self.y + self.height]
    }
}

/// The frame of a group: left, top, right, bottom.
type Frame = [i32; 4];

/// How a cable is drawn.
#[derive(Debug, Clone, PartialEq)]
enum Way {
    /// The points it runs through, and whether its label has room at the first and the last end.
    Line { points: Vec<At>, labels: [bool; 2] },
    /// Words at each end that is on the diagram.
    Words,
}

/// The ways found with the devices in place.
struct Routed {
    ways: Vec<Way>,
    crossings: usize,
    /// How many cables go a long way round.
    far: usize,
    /// Cables no way was found for.
    lost: Vec<usize>,
}

/// Everything placed, ready to draw.
struct Plan {
    bodies: Vec<Body>,
    frames: Vec<Option<Frame>>,
    ways: Vec<Way>,
    crossings: usize,
}

/// Sizes in millimetres that go by the text height.
struct Sizes {
    /// A step of the grid.
    step: f64,
    text: f64,
    /// Capital height of a device's ID, and of a group's name.
    id: f64,
    label: f64,
    arrow: f64,
    letters: Letters,
}

impl Sizes {
    fn new(spec: &DiagramSpec) -> Self {
        let h = spec.text_height;
        Self { step: 1.25 * h, text: h, id: 1.2 * h, label: 0.9 * h, arrow: if spec.arrows { 1.1 * h } else { 0.0 }, letters: spec.letters }
    }

    fn bold(&self) -> Letters {
        Letters { bold: true, ..self.letters }
    }

    /// The width of one line of text.
    fn wide(&self, text: &str, height: f64, letters: Letters) -> f64 {
        line_width(text) * height * letters.stretch_of(text)
    }

    /// Steps of the grid that hold a length.
    fn steps(&self, mm: f64) -> i32 {
        (mm / self.step - 1e-9).ceil() as i32
    }
}

/// Clear space beside words, in text heights.
const PAD: f64 = 0.6;
/// Room for a group's name at the top of its frame, and inside its edges, in steps.
const TITLE: i32 = 2;
const EDGE: i32 = 2;

pub fn signal_diagram(spec: &DiagramSpec) -> Result<Diagram> {
    if !(0.5..=50.0).contains(&spec.text_height) {
        return Err(bad(format!("text_height_mm of a diagram must be from 0.5 to 50, got {}", spec.text_height)));
    }
    for (what, v) in [("gap_mm", spec.gap), ("longest_line_mm", spec.longest_line)] {
        if !(0.0..=10_000.0).contains(&v) {
            return Err(bad(format!("{what} must be from 0 to 10000, got {v}")));
        }
    }
    let mut lists = list::read(spec)?;
    if spec.strict && !lists.mistakes.is_empty() {
        const SHOWN: usize = 20;
        let n = lists.mistakes.len();
        let mut all = lists.mistakes.iter().take(SHOWN).map(|m| format!("\n- {m}")).collect::<String>();
        if n > SHOWN {
            all += &format!("\n- and {} more", n - SHOWN);
        }
        return Err(bad(format!("{} in the lists:{all}", if n == 1 { "a mistake".into() } else { format!("{n} mistakes") })));
    }
    let sizes = Sizes::new(spec);
    let mut words: Vec<bool> = lists
        .cables
        .iter()
        .map(|c| c.as_text == Some(true) || matches!(c.from, End::Elsewhere(_)) || matches!(c.to, End::Elsewhere(_)))
        .collect();
    let mut notes = std::mem::take(&mut lists.notes);
    let mut mistakes = std::mem::take(&mut lists.mistakes);
    let is_long = |steps: i32| f64::from(steps) * sizes.step > spec.longest_line;
    if spec.longest_line > 0.0 {
        // What is too far apart as the crow flies needs no way looked for.
        let bodies = lists.placed(lists.bodies(&sizes, &words), spec, &sizes, &words, TRACKS[0])?;
        for (c, words) in lists.cables.iter().zip(&mut words) {
            if let (None, Some(a), Some(b)) = (c.as_text, lists.at(&c.from), lists.at(&c.to)) {
                let spot = |(d, p, side): (usize, usize, Side)| (bodies[d].edge(side), bodies[d].y + lists.row(d, p, &bodies));
                let (a, b) = (spot(a), spot(b));
                *words |= is_long((a.0 - b.0).abs() + (a.1 - b.1).abs());
            }
        }
    }
    let mut plan = lists.plan(spec, &sizes, &mut words, &mut notes)?;
    if spec.longest_line > 0.0 {
        let mut any = false;
        for (i, way) in plan.ways.iter().enumerate() {
            if let Way::Line { points, .. } = way
                && lists.cables[i].as_text.is_none()
                && is_long(points.windows(2).map(|w| (w[0].0 - w[1].0).abs() + (w[0].1 - w[1].1).abs()).sum())
            {
                words[i] = true;
                any = true;
            }
        }
        if any {
            plan = lists.plan(spec, &sizes, &mut words, &mut notes)?;
        }
    }
    mistakes.append(&mut notes);
    lists.look_at(&plan, &mut mistakes);
    let (drawing, size) = draw::draw(&lists, &plan, &sizes, spec);
    let places = lists.devices.iter().zip(&plan.bodies).map(|(d, b)| (d.id.clone(), f64::from(b.x) * sizes.step, f64::from(b.y) * sizes.step)).collect();
    Ok(Diagram { drawing, size, places, crossings: plan.crossings, notes: mistakes })
}

impl Lists {
    /// The end of a cable that is on the diagram: device, port and its side.
    fn at(&self, end: &End) -> Option<(usize, usize, Side)> {
        match end {
            End::Port { device, port } => Some((*device, *port, self.devices[*device].ports[*port].side)),
            End::Elsewhere(_) => None,
        }
    }

    /// Place everything and find the cables' ways, with more room when one finds none; one that
    /// still has none ends in words.
    fn plan(&self, spec: &DiagramSpec, sizes: &Sizes, words: &mut [bool], notes: &mut Vec<String>) -> Result<Plan> {
        // The best so far, and how many of its cables go a long way round.
        let mut best: Option<(usize, Plan)> = None;
        let mut tries = TRACKS.iter().copied().peekable();
        let mut tracks = TRACKS[0];
        loop {
            tracks = tries.next().unwrap_or(tracks);
            let bodies = self.placed(self.bodies(sizes, words), spec, sizes, words, tracks)?;
            let frames = self.frames(&bodies, sizes);
            let routed = self.ways(&bodies, &frames, sizes, words)?;
            // More room helps nobody whose place is given.
            let last = tries.peek().is_none() || self.devices.iter().all(|d| d.place.is_some());
            if routed.lost.is_empty() {
                let plan = Plan { bodies, frames, ways: routed.ways, crossings: routed.crossings };
                if best.as_ref().is_none_or(|b| routed.far < b.0) {
                    best = Some((routed.far, plan));
                }
            } else if last && best.is_none() {
                let names: Vec<String> = routed.lost.iter().map(|&i| self.called(i)).collect();
                notes.push(format!("there is no room for a line, so words stand at both ends of {}; give the devices more room", some_of(&names)));
                routed.lost.into_iter().for_each(|i| words[i] = true);
                continue;
            }
            match best {
                Some((far, plan)) if far == 0 || last => return Ok(plan),
                _ => {}
            }
        }
    }

    /// How big each device is.
    fn bodies(&self, sizes: &Sizes, words: &[bool]) -> Vec<Body> {
        let pad = PAD * sizes.text;
        let mut out: Vec<Body> = self
            .devices
            .iter()
            .map(|d| {
                let widest = |side: Side| {
                    d.ports.iter().filter(|p| p.side == side).map(|p| sizes.wide(&p.name, sizes.text, sizes.letters)).fold(0.0, f64::max)
                };
                let (left, right) = (widest(Side::Left), widest(Side::Right));
                let between = if left > 0.0 && right > 0.0 { 2.0 * sizes.text } else { 0.0 };
                let id = sizes.wide(&d.id, sizes.id, sizes.bold());
                let room = (left + between + right).max(id).max(14.0 * sizes.text);
                let mut name = wrap(&d.name, room / sizes.text / sizes.letters.stretch_of(&d.name).max(1e-9));
                name.retain(|l| !l.is_empty());
                let named = name.iter().map(|l| sizes.wide(l, sizes.text, sizes.letters)).fold(id, f64::max);
                let head = 2.0 * 0.6 * sizes.text + sizes.id + name.len() as f64 * sizes.text * super::text::LINE_PITCH;
                let head = sizes.steps(head);
                // Boxes grow in lots of four steps, so that those of a column seldom change width.
                let width = (sizes.steps((left + between + right).max(named) + 2.0 * pad) + 3) / 4 * 4;
                let rows = d.rows() as i32;
                Body { x: 0, y: 0, width, height: head + 2 * rows, head, name, stub: [1; 2], halo: [1; 2] }
            })
            .collect();
        // The longest label on a side says how far its cables run straight.
        for pass in 0..2 {
            for (i, c) in self.cables.iter().enumerate() {
                for (end, other, arrives) in [(&c.from, &c.to, false), (&c.to, &c.from, true)] {
                    let Some((device, _, side)) = self.at(end) else { continue };
                    let b = &mut out[device];
                    let arrow = if arrives || words[i] { sizes.arrow } else { 0.0 };
                    let label = sizes.wide(&c.label, sizes.label, sizes.letters);
                    if pass == 0 {
                        let s = &mut b.stub[side as usize];
                        // In lots of two steps, so that another label seldom moves anything.
                        *s = (*s).max((sizes.steps(label + arrow + pad) + 1) / 2 * 2).max(2);
                    } else {
                        let words = if words[i] { sizes.steps(sizes.wide(&self.words(other), sizes.text, sizes.letters) + 2.0 * pad) } else { 0 };
                        b.halo[side as usize] = b.halo[side as usize].max(b.stub[side as usize] + words);
                    }
                }
            }
        }
        out
    }

    /// Height of a port below the top of its device.
    fn row(&self, device: usize, port: usize, bodies: &[Body]) -> i32 {
        bodies[device].head + 1 + 2 * self.devices[device].ports[port].row as i32
    }

    /// Put the devices in place: those of each group first, then the groups and the devices without
    /// one, then what is placed by hand.
    fn placed(&self, mut bodies: Vec<Body>, spec: &DiagramSpec, sizes: &Sizes, words: &[bool], tracks: i32) -> Result<Vec<Body>> {
        let below = if spec.gap > 0.0 { sizes.steps(spec.gap).max(1) } else { 3 };
        let room = Room { below, tracks, untangle: spec.untangle };
        let item = |b: &Body| Item { width: b.width, height: b.height, left: b.halo[0], right: b.halo[1], stretch: true };
        let ends = |c: &list::Cable| Some((self.at(&c.from)?, self.at(&c.to)?));

        // Which item of the whole each device is in, items in the order the list first names them.
        let mut items: Vec<(Option<usize>, Vec<usize>)> = Vec::new();
        let mut item_of = vec![0; bodies.len()];
        for (i, d) in self.devices.iter().enumerate() {
            let known = d.group.and_then(|_| items.iter().position(|g| g.0 == d.group));
            item_of[i] = known.unwrap_or(items.len());
            if known.is_none() {
                items.push((d.group, Vec::new()));
            }
            items[item_of[i]].1.push(i);
        }

        let mut inner = vec![(0, 0); bodies.len()];
        let mut outer: Vec<Item> = Vec::new();
        for (k, (group, members)) in items.iter().enumerate() {
            let Some(g) = group else {
                outer.push(item(&bodies[members[0]]));
                continue;
            };
            let place = |device: usize| members.iter().position(|m| *m == device).expect("a member of the group");
            let (mut links, mut loose) = (Vec::new(), Vec::new());
            for (i, c) in self.cables.iter().enumerate() {
                let Some((a, b)) = ends(c) else { continue };
                let tip = |e: (usize, usize, Side)| Tip { item: place(e.0), y: self.row(e.0, e.1, &bodies), right: e.2 == Side::Right };
                match (item_of[a.0] == k, item_of[b.0] == k) {
                    (true, true) => links.push(Link { from: tip(a), to: tip(b), line: !words[i] }),
                    (true, false) if !words[i] => loose.push((place(a.0), a.2 == Side::Right)),
                    (false, true) if !words[i] => loose.push((place(b.0), b.2 == Side::Right)),
                    _ => {}
                }
            }
            let own: Vec<Item> = members.iter().map(|&m| item(&bodies[m])).collect();
            let Arranged { at, width, size } = arrange(&own, &links, &loose, room);
            for (j, &m) in members.iter().enumerate() {
                inner[m] = (at[j].0 + EDGE, at[j].1 + EDGE + TITLE);
                bodies[m].width = width[j];
            }
            let inset = members.iter().enumerate().map(|(j, _)| at[j].0 - own[j].left).min().unwrap_or(0);
            let title = sizes.steps(sizes.wide(&self.groups[*g], sizes.id, sizes.bold()) + 2.0 * PAD * sizes.text);
            outer.push(Item { width: (size.0 + 2 * EDGE).max(inset + title + 2), height: size.1 + 2 * EDGE + TITLE, left: 1, right: 1, stretch: false });
        }
        let mut links = Vec::new();
        for (i, c) in self.cables.iter().enumerate() {
            let Some((a, b)) = ends(c) else { continue };
            let tip = |e: (usize, usize, Side)| Tip { item: item_of[e.0], y: inner[e.0].1 + self.row(e.0, e.1, &bodies), right: e.2 == Side::Right };
            if item_of[a.0] != item_of[b.0] || self.devices[a.0].group.is_none() {
                links.push(Link { from: tip(a), to: tip(b), line: !words[i] });
            }
        }
        let all = arrange(&outer, &links, &[], Room { below: below + 1, ..room });
        for (i, b) in bodies.iter_mut().enumerate() {
            let (x, y) = all.at[item_of[i]];
            (b.x, b.y) = (x + inner[i].0, y + inner[i].1);
            if self.devices[i].group.is_none() {
                b.width = all.width[item_of[i]];
            }
        }
        self.by_hand(&mut bodies, sizes, below)?;
        Ok(bodies)
    }

    /// Put devices where `places` says. The others stay where they are, and move down only where one
    /// placed by hand stands in their way.
    fn by_hand(&self, bodies: &mut [Body], sizes: &Sizes, below: i32) -> Result<()> {
        let hand: Vec<usize> = (0..bodies.len()).filter(|&i| self.devices[i].place.is_some()).collect();
        if hand.is_empty() {
            return Ok(());
        }
        for &i in &hand {
            let [x, y] = self.devices[i].place.expect("placed by hand").map(|mm| (mm / sizes.step).round() as i32);
            // Cables on its left, and the frame of its group with the name, need room too.
            let frame = if self.devices[i].group.is_some() { EDGE } else { 0 };
            let b = &mut bodies[i];
            (b.x, b.y) = (x.max(b.halo[0] + frame), y.max(if frame > 0 { frame + TITLE } else { 0 }));
        }
        let meet = |a: [i32; 4], b: [i32; 4]| a[0] < b[2] && b[0] < a[2] && a[1] < b[3] && b[1] < a[3];
        let own = |b: &Body| [b.x, b.y, b.x + b.width, b.y + b.height];
        for (n, &i) in hand.iter().enumerate() {
            if let Some(&j) = hand[..n].iter().find(|&&j| meet(own(&bodies[i]), own(&bodies[j]))) {
                return Err(bad(format!("`places` puts '{}' and '{}' on top of each other", self.devices[j].id, self.devices[i].id)));
            }
        }
        let mut fixed = hand;
        let mut rest: Vec<usize> = (0..bodies.len()).filter(|i| !fixed.contains(i)).collect();
        rest.sort_by_key(|&i| (bodies[i].y, i));
        for i in rest {
            while let Some(&j) = fixed.iter().find(|&&j| meet(bodies[i].around(), bodies[j].around())) {
                bodies[i].y = bodies[j].y + bodies[j].height + below;
            }
            fixed.push(i);
        }
        Ok(())
    }

    fn frames(&self, bodies: &[Body], sizes: &Sizes) -> Vec<Option<Frame>> {
        let mut frames: Vec<Option<Frame>> = vec![None; self.groups.len()];
        for (d, b) in self.devices.iter().zip(bodies) {
            let Some(g) = d.group else { continue };
            let [x0, y0, x1, y1] = b.around();
            let own = [x0 - EDGE, y0 - EDGE - TITLE, x1 + EDGE, y1 + EDGE];
            frames[g] = Some(frames[g].map_or(own, |f| [f[0].min(own[0]), f[1].min(own[1]), f[2].max(own[2]), f[3].max(own[3])]));
        }
        for (name, f) in self.groups.iter().zip(&mut frames) {
            if let Some(f) = f {
                f[2] = f[2].max(f[0] + 2 + sizes.steps(sizes.wide(name, sizes.id, sizes.bold()) + 2.0 * PAD * sizes.text));
            }
        }
        frames
    }

    /// The ways of all cables.
    fn ways(&self, bodies: &[Body], frames: &[Option<Frame>], sizes: &Sizes, words: &[bool]) -> Result<Routed> {
        let around = bodies.iter().map(Body::around).chain(frames.iter().flatten().copied());
        let (right, bottom) = around.fold((0, 0), |(r, b), a| (r.max(a[2]), b.max(a[3])));
        let more = 6 + (self.cables.len() as i32).min(120);
        let (width, height) = (right + more, bottom + more);
        if i64::from(width) * i64::from(height) > LARGEST || width.max(height) > i32::from(u16::MAX) {
            return Err(bad(format!(
                "the diagram would be {:.0} x {:.0} mm, too large to find ways for its cables; split it into several diagrams, joined by cables that end in `> WORDS`",
                f64::from(width) * sizes.step,
                f64::from(height) * sizes.step
            )));
        }
        let mut grid = Grid::new(width, height);
        for b in bodies {
            grid.wall((b.x, b.y), (b.x + b.width, b.y + b.height));
        }
        for (name, f) in self.groups.iter().zip(frames).filter_map(|(n, f)| f.map(|f| (n, f))) {
            let title = sizes.steps(sizes.wide(name, sizes.id, sizes.bold()) + PAD * sizes.text);
            grid.wall((f[0] + 1, f[1] + 1), (f[0] + 1 + title, f[1] + TITLE));
            grid.shun((f[0], f[1]), (f[2], f[3]));
        }
        let spot = |end: &End| {
            self.at(end).map(|(d, p, side)| (bodies[d].edge(side), bodies[d].y + self.row(d, p, bodies), side, bodies[d].stub[side as usize]))
        };
        let toward = |side: Side| if side == Side::Left { -1 } else { 1 };
        let mut ways: Vec<Option<Way>> = vec![None; self.cables.len()];
        let mut lost = Vec::new();

        // Straight ones too short for a label at each end first, then words: neither can go anywhere
        // else.
        let mut straight = vec![false; self.cables.len()];
        for (i, c) in self.cables.iter().enumerate().filter(|(i, _)| !words[*i]) {
            let (Some(a), Some(b)) = (spot(&c.from), spot(&c.to)) else { continue };
            let long = (b.0 - a.0) * toward(a.2);
            straight[i] = a.1 == b.1 && a.2 != b.2 && long > 0 && (long < 2 || grid.is_free(a.1, a.0 + toward(a.2), b.0 - toward(a.2)));
            if straight[i] && long < a.3 + b.3 + 4 {
                grid.keep(a.1, a.0, b.0);
                let room = f64::from(long) * sizes.step >= sizes.wide(&c.label, sizes.label, sizes.letters) + sizes.arrow;
                ways[i] = Some(Way::Line { points: vec![(a.0, a.1), (b.0, b.1)], labels: [room, false] });
            }
        }
        for (i, c) in self.cables.iter().enumerate().filter(|(i, _)| words[*i]) {
            for (end, other) in [(&c.from, &c.to), (&c.to, &c.from)] {
                let Some((x, y, side, stub)) = spot(end) else { continue };
                let words = sizes.steps(sizes.wide(&self.words(other), sizes.text, sizes.letters) + 2.0 * PAD * sizes.text);
                grid.keep(y, x, x + toward(side) * (stub + words));
            }
            ways[i] = Some(Way::Words);
        }

        // The straight piece at each port, long enough for the label, or as long as there is room.
        let mut open = Vec::new();
        for (i, c) in self.cables.iter().enumerate() {
            if ways[i].is_some() {
                continue;
            }
            let mut tips = Vec::new();
            let pad = PAD * sizes.text;
            for (end, extra) in [(&c.from, 0.5 * pad), (&c.to, sizes.arrow + 0.25 * pad)] {
                let (x, y, side, stub) = spot(end).expect("lines have both ends on the diagram");
                let out = toward(side);
                let long = (1..=stub).take_while(|k| grid.is_free(y, x + out * k, x + out * k)).last();
                let Some(long) = long else { break };
                let room = f64::from(long) * sizes.step >= sizes.wide(&c.label, sizes.label, sizes.letters) + extra;
                grid.keep(y, x, x + out * long);
                tips.push(((x, y), (x + out * long, y), side, room));
            }
            match tips[..] {
                [a, b] => open.push((i, a, b)),
                _ => lost.push(i),
            }
        }
        // Cables that can run straight across go first, so that no other bends in their way.
        open.sort_by_key(|o| !straight[o.0]);
        let trips: Vec<Trip> =
            open.iter().map(|(_, a, b)| Trip { from: a.1, out: a.2 == Side::Right, to: b.1, into: b.2 == Side::Left }).collect();
        let found = grid.ways(&trips);
        for ((i, a, b), way) in open.into_iter().zip(found.ways) {
            let Some(way) = way else {
                lost.push(i);
                continue;
            };
            let points: Vec<At> = [a.0].into_iter().chain(way).chain([b.0]).collect();
            ways[i] = Some(Way::Line { points: corners(&points), labels: [a.3, b.3] });
        }
        lost.sort_unstable();
        let ways = ways.into_iter().map(|w| w.unwrap_or(Way::Words)).collect();
        Ok(Routed { ways, crossings: found.crossings, far: found.far, lost })
    }

    /// What whoever reads the diagram may want to know.
    fn look_at(&self, plan: &Plan, notes: &mut Vec<String>) {
        let bare: Vec<&str> = self
            .cables
            .iter()
            .zip(&plan.ways)
            .filter(|(c, w)| !c.label.is_empty() && matches!(w, Way::Line { labels: [false, false], .. }))
            .map(|(c, _)| c.label.as_str())
            .collect();
        if !bare.is_empty() {
            notes.push(format!("the devices stand too near each other for the label of {}", some_of(&bare)));
        }
        let frames: Vec<(usize, Frame)> = plan.frames.iter().enumerate().filter_map(|(g, f)| f.map(|f| (g, f))).collect();
        let meet = |a: Frame, b: Frame| a[0] < b[2] && b[0] < a[2] && a[1] < b[3] && b[1] < a[3];
        for (n, (g, f)) in frames.iter().enumerate() {
            for (h, _) in frames[..n].iter().filter(|(_, other)| meet(*f, *other)) {
                notes.push(format!("the frames of '{}' and '{}' lie over each other", self.groups[*h], self.groups[*g]));
            }
            let inside: Vec<&str> = self
                .devices
                .iter()
                .zip(&plan.bodies)
                .filter(|(d, b)| d.group != Some(*g) && meet([b.x, b.y, b.x + b.width, b.y + b.height], *f))
                .map(|(d, _)| d.id.as_str())
                .collect();
            if !inside.is_empty() {
                notes.push(format!("the frame of '{}' runs round {}, which {} not in it", self.groups[*g], some_of(&inside), if inside.len() == 1 { "is" } else { "are" }));
            }
        }
    }
}

/// The points where a way starts, bends and ends.
fn corners(points: &[At]) -> Vec<At> {
    let mut out: Vec<At> = Vec::new();
    for &p in points {
        if let [.., a, b] = out[..]
            && ((a.0 == b.0 && b.0 == p.0) || (a.1 == b.1 && b.1 == p.1))
        {
            out.pop();
        }
        if out.last() != Some(&p) {
            out.push(p);
        }
    }
    out
}

#[cfg(test)]
mod tests;
