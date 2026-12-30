//! Reading the lists of a diagram: devices with their ports, cables, how each kind of cable looks
//! and what was placed by hand. Whatever is wrong is collected, so that one run names it all.

use std::collections::{BTreeMap, HashMap};

use super::super::{Layer, Linetype, layer_name, matches_name};
use super::{DiagramSpec, bad};
use crate::error::Result;

/// More than this many of anything is a mistake in a range rather than a diagram.
const MOST: usize = 5000;
/// Colours for kinds of cable nobody chose one for, in the order they come up.
const COLORS: [u8; 10] = [5, 1, 94, 6, 30, 134, 8, 214, 42, 174];

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(super) enum Side {
    Left,
    Right,
}

#[derive(Debug, Clone, PartialEq)]
pub(super) struct Port {
    pub name: String,
    pub side: Side,
    /// Which row of its side it is in, from the top.
    pub row: usize,
    /// The cable in it.
    pub cable: Option<usize>,
}

#[derive(Debug, Clone, PartialEq)]
pub(super) struct Device {
    pub id: String,
    pub name: String,
    pub group: Option<usize>,
    pub ports: Vec<Port>,
    /// Where its upper left corner was put by hand, in millimetres right of and below the diagram's.
    pub place: Option<[f64; 2]>,
}

impl Device {
    pub fn rows(&self) -> usize {
        self.ports.iter().map(|p| p.row + 1).max().unwrap_or(0)
    }

    fn add(&mut self, name: &str, side: Side) -> usize {
        let row = self.ports.iter().filter(|p| p.side == side).count();
        self.ports.push(Port { name: name.into(), side, row, cable: None });
        self.ports.len() - 1
    }
}

/// One end of a cable.
#[derive(Debug, Clone, PartialEq)]
pub(super) enum End {
    Port { device: usize, port: usize },
    /// Somewhere that is not on the diagram, in words.
    Elsewhere(String),
}

#[derive(Debug, Clone, PartialEq)]
pub(super) struct Cable {
    pub label: String,
    pub kind: usize,
    pub from: End,
    pub to: End,
    /// Drawn as two short ends with words, or as one line; what the diagram says where it is none.
    pub as_text: Option<bool>,
}

/// How the cables of a kind look.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Kind {
    pub name: String,
    pub layer: Layer,
    /// Names of the ports it goes into, `*` for any letters; empty for all.
    ports: Vec<String>,
}

/// What the lists say.
#[derive(Debug, Clone, Default, PartialEq)]
pub(super) struct Lists {
    pub devices: Vec<Device>,
    pub groups: Vec<String>,
    pub cables: Vec<Cable>,
    pub kinds: Vec<Kind>,
    pub mistakes: Vec<String>,
    pub notes: Vec<String>,
}

/// Names are the same whatever their case and spaces.
fn key(s: &str) -> String {
    s.split_whitespace().collect::<Vec<_>>().join(" ").to_uppercase()
}

fn tidied(s: &str) -> String {
    s.split_whitespace().collect::<Vec<_>>().join(" ")
}

/// The first and the last number of a range, and how many figures the first has.
type Range = (u64, u64, usize);

/// `CAM-01..12` as twelve texts, with as many figures as the first number has. Several ranges in one
/// text run side by side. The error says what is wrong with them.
pub(super) fn spread(text: &str) -> std::result::Result<Vec<String>, String> {
    let c: Vec<char> = text.chars().collect();
    let digits = |mut i: usize| {
        while i < c.len() && c[i].is_ascii_digit() {
            i += 1;
        }
        i
    };
    // Plain pieces and ranges by turns.
    let mut pieces: Vec<(String, Option<Range>)> = vec![(String::new(), None)];
    let mut i = 0;
    while i < c.len() {
        let a = digits(i);
        let b = if a > i && c.get(a) == Some(&'.') && c.get(a + 1) == Some(&'.') { digits(a + 2) } else { 0 };
        if b > a + 2 {
            let number = |r: std::ops::Range<usize>| c[r].iter().collect::<String>().parse::<u64>().map_err(|_| format!("the numbers of the range in '{text}' are too big"));
            pieces.last_mut().expect("never empty").1 = Some((number(i..a)?, number(a + 2..b)?, a - i));
            pieces.push((String::new(), None));
            i = b;
        } else {
            let to = a.max(i + 1);
            pieces.last_mut().expect("never empty").0.extend(&c[i..to]);
            i = to;
        }
    }
    let mut n = None;
    for (from, to, _) in pieces.iter().filter_map(|p| p.1) {
        if to < from {
            return Err(format!("the range in '{text}' counts down; write the smaller number first"));
        }
        let long = (to - from).saturating_add(1);
        if long > MOST as u64 {
            return Err(format!("the range in '{text}' has {long} numbers; {MOST} is the most"));
        }
        if n.replace(long).is_some_and(|n| n != long) {
            return Err(format!("the ranges in '{text}' are not equally long"));
        }
    }
    Ok((0..n.unwrap_or(1))
        .map(|k| {
            pieces.iter().fold(String::new(), |mut out, (plain, range)| {
                out += plain;
                if let Some((from, _, figures)) = range {
                    out += &format!("{:0figures$}", from + k);
                }
                out
            })
        })
        .collect())
}

/// The cells of a row, each for every number of its ranges: all ranges of a row run side by side.
fn spread_row<const N: usize>(row: &[String]) -> std::result::Result<Vec<[String; N]>, String> {
    let mut cells: [Vec<String>; N] = std::array::from_fn(|_| Vec::new());
    for (i, cell) in cells.iter_mut().enumerate() {
        *cell = spread(&tidied(row.get(i).map_or("", String::as_str)))?;
    }
    let n = cells.iter().map(Vec::len).max().unwrap_or(1);
    if let Some(c) = cells.iter().find(|c| c.len() != 1 && c.len() != n) {
        return Err(format!("its ranges are not equally long: one has {} numbers and another {n}", c.len()));
    }
    Ok((0..n).map(|k| std::array::from_fn(|i| cells[i][if cells[i].len() == 1 { 0 } else { k }].clone())).collect())
}

/// How many letters have to change to make one text another.
fn letters_apart(a: &str, b: &str) -> usize {
    let b: Vec<char> = b.chars().collect();
    let mut row: Vec<usize> = (0..=b.len()).collect();
    for (i, x) in a.chars().enumerate() {
        let mut before = std::mem::replace(&mut row[0], i + 1);
        for (j, y) in b.iter().enumerate() {
            let swap = before + usize::from(x != *y);
            before = row[j + 1];
            row[j + 1] = swap.min(before + 1).min(row[j] + 1);
        }
    }
    row[b.len()]
}

/// ` (did you mean 'X'?)` for the nearest of the names there are, if one is near.
fn meant<'a>(name: &str, names: impl Iterator<Item = &'a str>) -> String {
    let name = key(name);
    names
        .map(|n| (letters_apart(&name, &key(n)), n))
        .min_by_key(|n| n.0)
        .filter(|(off, _)| *off <= 1 + name.chars().count() / 4)
        .map_or(String::new(), |(_, n)| format!(" (did you mean '{n}'?)"))
}

/// Some names for a message, the rest only counted.
pub(super) fn some_of<S: AsRef<str>>(names: &[S]) -> String {
    const NAMED: usize = 12;
    let shown: Vec<&str> = names.iter().take(NAMED).map(AsRef::as_ref).collect();
    let more = names.len() - shown.len();
    if more == 0 { shown.join(", ") } else { format!("{} and {more} more", shown.join(", ")) }
}

fn is_empty(row: &[String]) -> bool {
    row.iter().all(|c| c.trim().is_empty())
}

pub(super) fn read(spec: &DiagramSpec) -> Result<Lists> {
    let mut l = Lists::default();
    let ids = l.read_devices(&spec.devices)?;
    if l.devices.is_empty() {
        return Err(bad("`devices` is empty: give a row for each device, such as `CAM-1 | Camera | STAGE | | SDI, LAN`"));
    }
    let listed = l.read_kinds(&spec.kinds, spec)?;
    l.read_cables(&spec.cables, &ids, listed, spec)?;
    l.read_places(&spec.places, &ids);
    l.look_over();
    Ok(l)
}

impl Lists {
    /// `ID | name | group | ports on the left | ports on the right`.
    fn read_devices(&mut self, rows: &[Vec<String>]) -> Result<HashMap<String, usize>> {
        let mut ids = HashMap::new();
        let mut groups: HashMap<String, usize> = HashMap::new();
        for (n, row) in rows.iter().enumerate().filter(|(_, r)| !is_empty(r)) {
            let n = n + 1;
            if row.len() > 5 && !is_empty(&row[5..]) {
                self.mistakes.push(format!("row {n} of `devices` has {} cells; a device has five: ID, name, group, ports on the left, ports on the right", row.len()));
            }
            let each = match spread_row::<3>(row) {
                Ok(each) => each,
                Err(e) => {
                    self.mistakes.push(format!("row {n} of `devices`: {e}"));
                    continue;
                }
            };
            let mut ports = Vec::new();
            for (cell, side) in [(3, Side::Left), (4, Side::Right)] {
                for name in row.get(cell).map_or("", String::as_str).split(',').map(tidied).filter(|p| !p.is_empty()) {
                    match spread(&name) {
                        Ok(names) => ports.extend(names.into_iter().map(|p| (p, side))),
                        Err(e) => self.mistakes.push(format!("row {n} of `devices`: {e}")),
                    }
                }
            }
            if let Some(i) = (1..ports.len()).find(|&i| ports[..i].iter().any(|p| p.1 == ports[i].1 && key(&p.0) == key(&ports[i].0))) {
                let side = if ports[i].1 == Side::Left { "left" } else { "right" };
                self.mistakes.push(format!("row {n} of `devices`: '{}' has two ports '{}' on the {side}; number them, such as `{} 1..2`", each[0][0], ports[i].0, ports[i].0));
            }
            for [id, name, group] in each {
                if id.is_empty() {
                    self.mistakes.push(format!("row {n} of `devices` has no ID in its first cell"));
                    continue;
                }
                if ids.contains_key(&key(&id)) {
                    self.mistakes.push(format!("row {n} of `devices`: '{id}' is there twice"));
                    continue;
                }
                let group = (!group.is_empty()).then(|| {
                    *groups.entry(key(&group)).or_insert_with(|| {
                        self.groups.push(group.clone());
                        self.groups.len() - 1
                    })
                });
                let mut device = Device { id: id.clone(), name, group, ports: Vec::new(), place: None };
                for (name, side) in &ports {
                    device.add(name, *side);
                }
                ids.insert(key(&id), self.devices.len());
                self.devices.push(device);
            }
            if self.devices.len() > MOST {
                return Err(bad(format!("`devices` lists more than {MOST} devices")));
            }
        }
        Ok(ids)
    }

    /// `kind | colour | line type | thickness | ports`. Returns how many were listed.
    fn read_kinds(&mut self, rows: &[Vec<String>], spec: &DiagramSpec) -> Result<usize> {
        for (n, row) in rows.iter().enumerate().filter(|(_, r)| !is_empty(r)) {
            let n = n + 1;
            let cell = |i: usize| row.get(i).map_or("", |c| c.trim());
            let mut wrong = |what: String| self.mistakes.push(format!("row {n} of `kinds`: {what}"));
            let name = tidied(cell(0));
            if name.is_empty() {
                wrong("the first cell names the kind of cable".into());
                continue;
            }
            if self.kinds.iter().any(|k| key(&k.name) == key(&name)) {
                wrong(format!("'{name}' is there twice"));
                continue;
            }
            let mut layer = usual_layer(&name, self.kinds.len(), spec);
            if !cell(1).is_empty() {
                match cell(1).parse::<u8>().ok().filter(|c| *c > 0) {
                    Some(c) => layer.color = c,
                    None => wrong(format!("the colour is a colour index from 1 to 255 (1 red, 3 green, 5 blue, 7 black), got '{}'", cell(1))),
                }
            }
            if !cell(2).is_empty() {
                match Linetype::from_name(cell(2)) {
                    Some(t) => layer.linetype = t,
                    None => wrong(format!("unknown line type '{}'; use continuous, dashed, hidden or center", cell(2))),
                }
            }
            if !cell(3).is_empty() {
                match cell(3).parse::<f64>().ok().filter(|w| (0.0..=2.11).contains(w)) {
                    Some(w) => layer.lineweight = (100.0 * w).round() as u16,
                    None => wrong(format!("the line thickness is 0 to 2.11 mm, got '{}'", cell(3))),
                }
            }
            let ports = cell(4).split(',').map(tidied).filter(|p| !p.is_empty()).collect();
            self.kinds.push(Kind { name, layer, ports });
        }
        Ok(self.kinds.len())
    }

    /// `from | to | kind | label | line or text`.
    fn read_cables(&mut self, rows: &[Vec<String>], ids: &HashMap<String, usize>, listed: usize, spec: &DiagramSpec) -> Result<()> {
        for (n, row) in rows.iter().enumerate().filter(|(_, r)| !is_empty(r)) {
            let n = n + 1;
            if row.len() > 5 && !is_empty(&row[5..]) {
                self.mistakes.push(format!("row {n} of `cables` has {} cells; a cable has five: from, to, kind, label, and `line` or `text`", row.len()));
            }
            let each = match spread_row::<5>(row) {
                Ok(each) => each,
                Err(e) => {
                    self.mistakes.push(format!("row {n} of `cables`: {e}"));
                    continue;
                }
            };
            for [from, to, kind, label, how] in each {
                let name = if label.is_empty() { format!("the cable from '{from}' to '{to}' (row {n})") } else { format!("cable '{label}' (row {n})") };
                let as_text = match how.to_lowercase().as_str() {
                    "" => None,
                    "line" => Some(false),
                    "text" => Some(true),
                    other => {
                        self.mistakes.push(format!("{name}: the last cell is `line`, `text` or empty, got '{other}'"));
                        None
                    }
                };
                let kind = self.kind(&kind, listed, &name, spec);
                let (from, to) = (self.end(&from, Side::Right, &name, ids), self.end(&to, Side::Left, &name, ids));
                let (Some(from), Some(to)) = (from, to) else { continue };
                if matches!((&from, &to), (End::Elsewhere(_), End::Elsewhere(_))) {
                    self.mistakes.push(format!("{name} has no end at a device"));
                    continue;
                }
                self.join(Cable { label, kind, from, to, as_text }, &name);
            }
            if self.cables.len() > MOST {
                return Err(bad(format!("`cables` lists more than {MOST} cables")));
            }
        }
        Ok(())
    }

    /// Put a cable into its ports, unless one of them is taken.
    fn join(&mut self, cable: Cable, name: &str) {
        let ends: Vec<(usize, usize)> = [&cable.from, &cable.to]
            .into_iter()
            .filter_map(|e| if let End::Port { device, port } = e { Some((*device, *port)) } else { None })
            .collect();
        if ends.len() == 2 && ends[0] == ends[1] {
            let d = &self.devices[ends[0].0];
            self.mistakes.push(format!("{name} has both ends in port '{}' of '{}'", d.ports[ends[0].1].name, d.id));
            return;
        }
        let mut free = true;
        for &(device, port) in &ends {
            let (d, p) = (&self.devices[device], &self.devices[device].ports[port]);
            if let Some(other) = p.cable {
                free = false;
                self.mistakes.push(format!(
                    "port '{}' of '{}' is used twice: by {} and by {name}. A port takes one cable; give the device another port",
                    p.name, d.id, self.called(other)
                ));
            }
        }
        if !free {
            return;
        }
        for (device, port) in ends {
            let (d, p) = (&self.devices[device], &self.devices[device].ports[port]);
            let kind = &self.kinds[cable.kind];
            if !kind.ports.is_empty() && !p.name.is_empty() && !kind.ports.iter().any(|w| matches_name(w, &p.name)) {
                self.mistakes.push(format!("{name} is {}, which doesn't go into port '{}' of '{}'; `kinds` says it goes into {}", kind.name, p.name, d.id, kind.ports.join(", ")));
            }
            self.devices[device].ports[port].cable = Some(self.cables.len());
        }
        self.cables.push(cable);
    }

    /// What messages call a cable.
    pub fn called(&self, cable: usize) -> String {
        let c = &self.cables[cable];
        if c.label.is_empty() { format!("the cable from {} to {}", self.words(&c.from), self.words(&c.to)) } else { format!("cable '{}'", c.label) }
    }

    /// An end in words: `SW-1/LAN 3`.
    pub fn words(&self, end: &End) -> String {
        match end {
            End::Elsewhere(words) => words.clone(),
            End::Port { device, port } => {
                let d = &self.devices[*device];
                let port = &d.ports[*port].name;
                if port.is_empty() { d.id.clone() } else { format!("{}/{port}", d.id) }
            }
        }
    }

    /// The kind with a name, made up when `kinds` lists none.
    fn kind(&mut self, name: &str, listed: usize, cable: &str, spec: &DiagramSpec) -> usize {
        if let Some(i) = self.kinds.iter().position(|k| key(&k.name) == key(name)) {
            if listed > 0 && !name.is_empty() && i >= listed {
                let near = meant(name, self.kinds[..listed].iter().map(|k| k.name.as_str()));
                self.mistakes.push(format!("{cable} is of kind '{name}', which `kinds` doesn't list{near}"));
            }
            return i;
        }
        if listed > 0 && !name.is_empty() {
            let near = meant(name, self.kinds[..listed].iter().map(|k| k.name.as_str()));
            self.mistakes.push(format!("{cable} is of kind '{name}', which `kinds` doesn't list{near}"));
        }
        self.kinds.push(Kind { name: name.into(), layer: usual_layer(name, self.kinds.len(), spec), ports: Vec::new() });
        self.kinds.len() - 1
    }

    /// `DEVICE/PORT`, `DEVICE` alone for a port without a name, or `> WORDS` for somewhere else.
    /// None, with the mistake noted, when there is no such port.
    fn end(&mut self, text: &str, side: Side, cable: &str, ids: &HashMap<String, usize>) -> Option<End> {
        if let Some(words) = text.strip_prefix('>') {
            let words = words.trim();
            if words.is_empty() {
                self.mistakes.push(format!("{cable}: write where it goes after `>`"));
                return None;
            }
            return Some(End::Elsewhere(words.into()));
        }
        if text.is_empty() {
            self.mistakes.push(format!("{cable} has an empty end; write `DEVICE/PORT`, or `> WORDS` for a place that is not on the diagram"));
            return None;
        }
        let find = |id: &str| ids.get(&key(id)).copied();
        if let Some(device) = find(text) {
            let port = self.devices[device].add("", side);
            return Some(End::Port { device, port });
        }
        // An ID can have a stroke in it too, so the longest one that is there counts.
        let split = text.rmatch_indices('/').find_map(|(i, _)| find(&text[..i]).map(|d| (d, text[i + 1..].trim())));
        let Some((device, name)) = split else {
            let id = text.split('/').next().unwrap_or(text).trim();
            let near = meant(id, self.devices.iter().map(|d| d.id.as_str()));
            self.mistakes.push(format!("{cable} goes to '{id}', and there is no such device{near}"));
            return None;
        };
        let d = &self.devices[device];
        let called = |s: Side| d.ports.iter().position(|p| p.side == s && !p.name.is_empty() && key(&p.name) == key(name));
        let other = if side == Side::Left { Side::Right } else { Side::Left };
        if let Some(port) = called(side).or_else(|| called(other)) {
            return Some(End::Port { device, port });
        }
        let names: Vec<&str> = d.ports.iter().map(|p| p.name.as_str()).filter(|n| !n.is_empty()).collect();
        let has = if names.is_empty() { "has no ports with names".into() } else { format!("has {}", some_of(&names)) };
        self.mistakes.push(format!("{cable} goes to port '{name}' of '{}', which {has}{}", d.id, meant(name, names.iter().copied())));
        None
    }

    /// `ID | mm right | mm down`.
    fn read_places(&mut self, rows: &[Vec<String>], ids: &HashMap<String, usize>) {
        for (n, row) in rows.iter().enumerate().filter(|(_, r)| !is_empty(r)) {
            let n = n + 1;
            let number = |i: usize| row.get(i).and_then(|c| c.trim().parse::<f64>().ok()).filter(|v| (0.0..=1e5).contains(v));
            let id = tidied(&row[0]);
            let Some(&device) = ids.get(&key(&id)) else {
                let near = meant(&id, self.devices.iter().map(|d| d.id.as_str()));
                self.mistakes.push(format!("row {n} of `places`: there is no device '{id}'{near}"));
                continue;
            };
            let (Some(x), Some(y)) = (number(1), number(2)) else {
                self.mistakes.push(format!("row {n} of `places`: write `{id} | 120 | 45`, the millimetres from the upper left corner of the diagram to that of the device, right and down, 0 or more"));
                continue;
            };
            if self.devices[device].place.replace([x, y]).is_some() {
                self.mistakes.push(format!("row {n} of `places`: '{id}' is there twice"));
            }
        }
    }

    /// Things that are no mistake for sure, but worth a look.
    fn look_over(&mut self) {
        let mut labels: BTreeMap<String, (String, usize)> = BTreeMap::new();
        for c in &self.cables {
            // A label like `Cat6` on every cable of the kind says what it is, not which.
            if !c.label.is_empty() && key(&c.label) != key(&self.kinds[c.kind].name) {
                labels.entry(key(&c.label)).or_insert_with(|| (c.label.clone(), 0)).1 += 1;
            }
        }
        for (label, n) in labels.into_values().filter(|l| l.1 > 1) {
            self.notes.push(format!("{n} cables have the label '{label}'"));
        }
        let loose: Vec<&str> = self.devices.iter().filter(|d| d.ports.iter().all(|p| p.cable.is_none())).map(|d| d.id.as_str()).collect();
        if !loose.is_empty() {
            self.notes.push(format!("no cable goes to {}", some_of(&loose)));
        }
    }
}

fn usual_layer(name: &str, n: usize, spec: &DiagramSpec) -> Layer {
    let name = if name.is_empty() { "CABLE".to_string() } else { name.to_uppercase() };
    Layer::new(layer_name(&format!("{}-{name}", spec.layer)), COLORS[n % COLORS.len()], Linetype::Continuous, 25)
}
