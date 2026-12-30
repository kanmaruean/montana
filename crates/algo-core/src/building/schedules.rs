//! Schedules: the doors, windows, rooms, walls, slabs and equipment of a building as lists.
//!
//! Names, types and quantities are those an IFC file of the same building has, so a list can be
//! held against the model in a BIM program. Types go by what a part is (`Window 900 x 1300 mm -
//! Wood`), never by a running number, so they stay the same whatever is added.

use std::collections::BTreeMap;

use glam::{DVec2, DVec3};

use super::slab::inside;
use super::{
    Building, DoorLeaves, Equipment, Filling, FillingKind, Material, OnStorey, OpensTo, Room, RoomBody, SlabKind, Storey, WindowPanes,
};
use crate::error::Result;
use crate::fabrication::csv;
use crate::ifc::{OWN_SET, equipment_types};

/// How far in front of a wall's faces a room is looked for, in metres.
const BEFORE_WALL_M: f64 = 0.1;
/// Equipment that ends this little above a room's ceiling or below its floor, in metres, is in it.
const REACH_M: f64 = 0.02;
/// Names given in one note before the rest are only counted.
const NAMED: usize = 8;
/// Stands where the parts of one type differ.
const VARIES: &str = "varies";

/// One list: its columns, units in their names, and a row of cells per part or type.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Schedule {
    pub columns: Vec<String>,
    pub rows: Vec<Vec<String>>,
}

impl Schedule {
    fn new(columns: &[&str]) -> Self {
        Self { columns: columns.iter().map(|c| c.to_string()).collect(), rows: Vec::new() }
    }

    pub fn to_csv(&self) -> String {
        let header: Vec<&str> = self.columns.iter().map(String::as_str).collect();
        csv(&header, self.rows.iter().cloned())
    }

    /// Only the columns named, in that order and with the headings given for them. The first
    /// column says what a row is about, so it always stays in front. A list that has none of the
    /// columns stays whole.
    pub fn pick(&self, wanted: &[(&str, &str)]) -> Self {
        let place = |name: &str| self.columns.iter().position(|c| c == name);
        let mut picked: Vec<(usize, &str)> = Vec::new();
        for (name, heading) in wanted {
            if let Some(i) = place(name).filter(|i| picked.iter().all(|p| p.0 != *i)) {
                picked.push((i, heading));
            }
        }
        if picked.is_empty() {
            return self.clone();
        }
        let first = picked.iter().position(|p| p.0 == 0).map_or((0, self.columns[0].as_str()), |i| picked.remove(i));
        picked.insert(0, first);
        Self {
            columns: picked.iter().map(|(_, heading)| heading.to_string()).collect(),
            rows: self.rows.iter().map(|r| picked.iter().map(|(i, _)| r[*i].clone()).collect()).collect(),
        }
    }
}

/// The schedules of a building. Rows go from the lowest storey up, and by name on each, `D2` before
/// `D10`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Schedules {
    pub doors: Schedule,
    pub windows: Schedule,
    pub rooms: Schedule,
    pub walls: Schedule,
    pub slabs: Schedule,
    pub equipment: Schedule,
    /// Those that are alike counted together.
    pub door_types: Schedule,
    pub window_types: Schedule,
    pub wall_types: Schedule,
    pub slab_types: Schedule,
    pub equipment_types: Schedule,
    /// What each storey holds, and all of them together.
    pub storeys: Schedule,
    /// What is not listed, and what to look at.
    pub notes: Vec<String>,
}

impl Schedules {
    /// Every list with its name.
    pub fn all(&self) -> [(&'static str, &Schedule); 12] {
        [
            ("doors", &self.doors),
            ("windows", &self.windows),
            ("rooms", &self.rooms),
            ("walls", &self.walls),
            ("slabs", &self.slabs),
            ("equipment", &self.equipment),
            ("door_types", &self.door_types),
            ("window_types", &self.window_types),
            ("wall_types", &self.wall_types),
            ("slab_types", &self.slab_types),
            ("equipment_types", &self.equipment_types),
            ("storeys", &self.storeys),
        ]
    }
}

/// A number with no more than `digits` after the point, and never `-0`.
fn number(v: f64, digits: i32) -> String {
    let steps = 10f64.powi(digits);
    format!("{}", (v * steps).round() / steps + 0.0)
}

/// Metres as millimetres.
fn mm(v: f64) -> String {
    number(v * 1e3, 1)
}

fn m2(v: f64) -> String {
    format!("{:.2}", v + 0.0)
}

fn m3(v: f64) -> String {
    format!("{:.3}", v + 0.0)
}

fn kg(v: f64) -> String {
    format!("{:.1}", v + 0.0)
}

fn yes(v: bool) -> String {
    if v { "yes" } else { "no" }.into()
}

/// Names one after the other, with `D1 to D9` for a run of them.
fn names_in_short(names: &[&str]) -> String {
    // What a name has in front of its number, and the number.
    let split = |name: &str| {
        let digits = name.bytes().rev().take_while(u8::is_ascii_digit).count();
        let (stem, number) = name.split_at(name.len() - digits);
        let n: u64 = number.parse().ok()?;
        // Numbers with zeros in front follow each other only when they are equally long.
        Some((stem.to_string(), n, if number.starts_with('0') { digits } else { 0 }))
    };
    let follows = |a: &str, b: &str| match (split(a), split(b)) {
        (Some((s, n, w)), Some((t, m, v))) => {
            s == t && n.checked_add(1) == Some(m) && (w == v || (w > 0 && v == 0 && m.to_string().len() == w))
        }
        _ => false,
    };
    let mut out: Vec<String> = Vec::new();
    let mut from = 0;
    while from < names.len() {
        let mut to = from;
        while to + 1 < names.len() && follows(names[to], names[to + 1]) {
            to += 1;
        }
        if to - from >= 2 {
            out.push(format!("{} to {}", names[from], names[to]));
        } else {
            out.extend(names[from..=to].iter().map(|n| n.to_string()));
        }
        from = to + 1;
    }
    out.join("; ")
}

/// The first few of a list, and how many more there are.
fn some_of(list: &[String]) -> String {
    let more = if list.len() > NAMED { format!(" and {} more", list.len() - NAMED) } else { String::new() };
    list[..list.len().min(NAMED)].join(", ") + &more
}

fn count(n: usize, one: &str, many: &str) -> String {
    format!("{n} {}", if n == 1 { one } else { many })
}

/// A part of the building in a list.
struct Row {
    storey: usize,
    name: String,
    cells: Vec<String>,
}

impl Row {
    /// From the lowest storey up, then by name.
    fn order(&self) -> (usize, Vec<(String, u64)>) {
        (self.storey, by_number(&self.name))
    }
}

/// A name in pieces that sort `D2` before `D10`: words, each with the number after it.
fn by_number(name: &str) -> Vec<(String, u64)> {
    let mut pieces = vec![(String::new(), 0u64)];
    let mut in_number = false;
    for c in name.chars() {
        let last = pieces.last_mut().expect("never empty");
        match c.to_digit(10) {
            Some(d) => last.1 = last.1.saturating_mul(10).saturating_add(d.into()),
            None if in_number => pieces.push((c.to_string(), 0)),
            None => last.0.push(c),
        }
        in_number = c.is_ascii_digit();
    }
    pieces
}

/// The cells of the parts, in their order.
fn rows(mut parts: Vec<Row>) -> Vec<Vec<String>> {
    parts.sort_by_key(Row::order);
    parts.into_iter().map(|r| r.cells).collect()
}

/// The places of parts that have the same key, in the keys' order.
fn alike<K: Ord>(keys: impl IntoIterator<Item = K>) -> Vec<Vec<usize>> {
    let mut groups: BTreeMap<K, Vec<usize>> = BTreeMap::new();
    for (i, key) in keys.into_iter().enumerate() {
        groups.entry(key).or_default().push(i);
    }
    groups.into_values().collect()
}

/// The value all have in common.
fn common(mut values: impl Iterator<Item = String>) -> String {
    let first = values.next().unwrap_or_default();
    if values.all(|v| v == first) { first } else { VARIES.into() }
}

/// What a storey holds: its rooms, doors, windows and pieces of equipment, and areas and volumes in
/// metres.
#[derive(Clone, Copy, Default)]
struct Holds {
    rooms: usize,
    room_area: f64,
    room_volume: f64,
    doors: usize,
    windows: usize,
    window_area: f64,
    wall_area: f64,
    slab_area: f64,
    equipment: usize,
}

impl Holds {
    fn and(self, o: Self) -> Self {
        Self {
            rooms: self.rooms + o.rooms,
            room_area: self.room_area + o.room_area,
            room_volume: self.room_volume + o.room_volume,
            doors: self.doors + o.doors,
            windows: self.windows + o.windows,
            window_area: self.window_area + o.window_area,
            wall_area: self.wall_area + o.wall_area,
            slab_area: self.slab_area + o.slab_area,
            equipment: self.equipment + o.equipment,
        }
    }

    fn row(&self, storey: &str, level: String) -> Vec<String> {
        vec![
            storey.to_string(),
            level,
            self.rooms.to_string(),
            m2(self.room_area),
            m3(self.room_volume),
            self.doors.to_string(),
            self.windows.to_string(),
            m2(self.window_area),
            m2(self.wall_area),
            m2(self.slab_area),
            self.equipment.to_string(),
        ]
    }
}

/// The rooms of a building, to find the one a point is in.
struct Rooms {
    bodies: Vec<RoomBody>,
    /// Number and name: `0.03 Kitchen`.
    labels: Vec<String>,
}

impl Rooms {
    /// The room that holds a place seen from above and reaches into these heights, in metres: the
    /// one that has the most of them.
    fn at(&self, place: DVec2, [low, high]: [f64; 2]) -> Option<&str> {
        let mut best: Option<(f64, usize)> = None;
        for (i, room) in self.bodies.iter().enumerate() {
            let floor = room.origin.z;
            let shared = high.min(floor + room.height) - low.max(floor);
            let p = place - room.origin.truncate();
            let within = shared >= -REACH_M && inside(&room.outline, p) && !room.holes.iter().any(|h| inside(h, p));
            if within && best.is_none_or(|b| shared > b.0 + 1e-9) {
                best = Some((shared, i));
            }
        }
        best.map(|b| self.labels[b.1].as_str())
    }
}

/// A wall or slab as its type sees it.
struct Plate<'a> {
    /// The kind of a slab.
    kind: Option<SlabKind>,
    thickness: f64,
    material: &'a Material,
    /// Along the wall.
    length: f64,
    /// Before and after the openings.
    areas: [f64; 2],
    volume: f64,
}

impl Plate<'_> {
    fn weight(&self) -> f64 {
        self.volume * self.material.density_kg_m3
    }

    fn type_name(&self) -> String {
        format!("{} mm - {}", number(self.thickness * 1e3, 3), self.material.name)
    }
}

/// The rows of the types of walls or slabs.
fn plate_types(plates: &[Plate], parts: &[Row], levels: &[Storey]) -> Vec<Vec<String>> {
    // Materials of one name can still differ in their density.
    let mut materials: Vec<&Material> = Vec::new();
    let keys = plates.iter().map(|p| {
        let material = materials.iter().position(|m| *m == p.material).unwrap_or_else(|| {
            materials.push(p.material);
            materials.len() - 1
        });
        (p.kind, (p.thickness * 1e6).round() as i64, p.material.name.as_str(), material)
    });
    let groups = alike(keys.collect::<Vec<_>>());
    let row = |group: &Vec<usize>| {
        let first = &plates[group[0]];
        let sum = |of: &dyn Fn(&Plate) -> f64| group.iter().map(|&i| of(&plates[i])).sum::<f64>();
        let [quantity, by_storey, names] = counted(group, parts, levels);
        let mut cells = vec![first.type_name()];
        cells.extend(first.kind.map(|k| k.to_string()));
        cells.extend([mm(first.thickness), first.material.name.clone(), quantity]);
        cells.extend(first.kind.is_none().then(|| mm(sum(&|p| p.length))));
        cells.extend([m2(sum(&|p| p.areas[0])), m2(sum(&|p| p.areas[1])), m3(sum(&|p| p.volume)), kg(sum(&|p| p.weight()))]);
        cells.extend([by_storey, names]);
        cells
    };
    groups.iter().map(row).collect()
}

/// How many parts a type has, how many on each storey, and their names.
fn counted(group: &[usize], parts: &[Row], levels: &[Storey]) -> [String; 3] {
    let mut parts: Vec<&Row> = group.iter().map(|&i| &parts[i]).collect();
    parts.sort_by_key(|r| r.order());
    let on = alike(parts.iter().map(|r| r.storey));
    let on: Vec<String> = on.iter().map(|p| format!("{}: {}", levels[parts[p[0]].storey].name, p.len())).collect();
    let names: Vec<&str> = parts.iter().map(|r| r.name.as_str()).collect();
    [parts.len().to_string(), on.join("; "), names_in_short(&names)]
}

/// A door or window as its type sees it.
struct Filled {
    filling: Filling,
    size: [f64; 2],
}

impl Filled {
    /// A door's hinges, or the number of a window's panes.
    fn layout(&self) -> &'static str {
        match self.filling.kind {
            FillingKind::Door { leaves: DoorLeaves::HingedLeft, .. } => "left",
            FillingKind::Door { leaves: DoorLeaves::HingedRight, .. } => "right",
            FillingKind::Door { leaves: DoorLeaves::Double, .. } => "double",
            FillingKind::Window { panes: WindowPanes::One } => "1",
            FillingKind::Window { panes: WindowPanes::Two } => "2",
            FillingKind::Window { panes: WindowPanes::Three } => "3",
        }
    }

    fn area(&self) -> f64 {
        self.size[0] * self.size[1]
    }

    /// Its type, width, height, hinges or panes, and frame.
    fn cells(&self) -> [String; 5] {
        let [width, height] = self.size.map(mm);
        [self.filling.type_name(self.size), width, height, self.layout().into(), self.filling.frame.title()]
    }
}

/// Names of parts, and whether each is the designer's own.
type Names = Vec<(String, bool)>;

/// The doors or the windows of a building.
#[derive(Default)]
struct FilledList {
    rows: Vec<Row>,
    parts: Vec<Filled>,
    names: Names,
}

/// The rows of the types of doors or windows.
fn filled_types(list: &[Filled], parts: &[Row], levels: &[Storey]) -> Vec<Vec<String>> {
    let steps = |v: f64| (v * 1e6).round() as i64;
    let groups = alike(list.iter().map(|f| (f.layout(), f.size.map(steps), f.filling.frame)));
    let row = |group: &Vec<usize>| {
        let [quantity, by_storey, names] = counted(group, parts, levels);
        let area = group.iter().map(|&i| list[i].area()).sum();
        list[group[0]].cells().into_iter().chain([quantity, m2(area), by_storey, names]).collect()
    };
    groups.iter().map(row).collect()
}

/// The properties equipment is given, by set and name in the order they first come up, with a
/// heading for each: the name alone where that says enough.
fn property_columns(equipment: &[Equipment], taken: &[&str]) -> Vec<([String; 2], String)> {
    let mut found: Vec<[String; 2]> = Vec::new();
    for [set, name, _] in equipment.iter().flat_map(|e| &e.properties) {
        if !found.iter().any(|f| f[0] == *set && f[1] == *name) {
            found.push([set.clone(), name.clone()]);
        }
    }
    let heading = |p: &[String; 2]| {
        let [set, name] = p;
        if taken.contains(&name.as_str()) || found.iter().filter(|f| f[1] == *name).count() > 1 {
            format!("{}.{name}", if set.is_empty() { OWN_SET } else { set })
        } else {
            name.clone()
        }
    };
    found.iter().map(|p| (p.clone(), heading(p))).collect()
}

/// The building, its storeys, and what the lists of it say so far.
struct Lists<'a> {
    b: &'a Building,
    levels: Vec<Storey>,
    on: OnStorey,
    rooms: Rooms,
    /// What each storey holds.
    holds: Vec<Holds>,
    /// The names in each list, and what the list is of.
    names: Vec<(&'static str, Names)>,
    notes: Vec<String>,
    out: Schedules,
}

impl<'a> Lists<'a> {
    fn new(b: &'a Building) -> Result<Self> {
        let levels = b.levels();
        let label = |(i, r): (usize, &Room)| {
            let number = r.number.clone().unwrap_or_else(|| (i + 1).to_string());
            r.name.as_ref().map_or(number.clone(), |name| format!("{number} {name}"))
        };
        Ok(Self {
            b,
            on: b.on_storey(&levels),
            rooms: Rooms { bodies: b.room_bodies()?, labels: b.rooms.iter().enumerate().map(label).collect() },
            holds: vec![Holds::default(); levels.len()],
            levels,
            names: Vec::new(),
            notes: Vec::new(),
            out: Schedules::default(),
        })
    }

    fn storey(&self, i: usize) -> String {
        self.levels[i].name.clone()
    }

    fn rooms(&mut self) {
        let mut parts = Vec::new();
        let mut names = Vec::new();
        for (i, (r, body)) in self.b.rooms.iter().zip(&self.rooms.bodies).enumerate() {
            let storey = self.on.rooms[i];
            let number = r.number.clone().unwrap_or_else(|| (i + 1).to_string());
            let height = if body.level { mm(body.height) } else { String::new() };
            let cells = vec![
                number.clone(),
                r.name.clone().unwrap_or_default(),
                self.storey(storey),
                m2(body.area()),
                mm(body.perimeter()),
                height,
                m3(body.volume()),
                yes(r.external),
            ];
            let holds = &mut self.holds[storey];
            holds.rooms += 1;
            holds.room_area += body.area();
            holds.room_volume += body.volume();
            names.push((number.clone(), r.number.is_some()));
            parts.push(Row { storey, name: number, cells });
        }
        self.out.rooms = Schedule::new(&["room", "name", "storey", "area_m2", "perimeter_mm", "height_mm", "volume_m3", "external"]);
        self.out.rooms.rows = rows(parts);
        self.names.push(("room", names));
    }

    fn walls(&mut self) -> Result<()> {
        let bodies = self.b.wall_bodies()?.0;
        let (mut parts, mut plates, mut names) = (Vec::new(), Vec::new(), Vec::new());
        // Doors, then windows.
        let mut filled: [FilledList; 2] = Default::default();
        let mut empty = 0;
        for (i, (wall, body)) in self.b.walls.iter().zip(&bodies).enumerate() {
            let storey = self.on.walls[i];
            let name = wall.name.clone().unwrap_or_else(|| format!("Wall {}", i + 1));
            let plate = Plate {
                kind: None,
                thickness: body.thickness(),
                material: &wall.material,
                length: body.length(),
                areas: body.side_areas(),
                volume: body.volumes()[1],
            };
            let cells = vec![
                name.clone(),
                self.storey(storey),
                plate.type_name(),
                mm(plate.length),
                mm(plate.thickness),
                if body.top.is_none() { mm(body.height) } else { String::new() },
                m2(plate.areas[0]),
                m2(plate.areas[1]),
                m3(plate.volume),
                kg(plate.weight()),
                wall.material.name.clone(),
                wall.openings.len().to_string(),
                yes(wall.load_bearing),
                yes(wall.external),
            ];
            self.holds[storey].wall_area += plate.areas[1];
            names.push((name.clone(), wall.name.is_some()));
            parts.push(Row { storey, name: name.clone(), cells });
            plates.push(plate);

            let [along, left] = wall.axes();
            for (o, &[x, z]) in wall.openings.iter().zip(&body.holes) {
                let Some(filling) = o.filling else {
                    empty += 1;
                    continue;
                };
                let door = filling.is_door();
                let one = Filled { filling, size: [x[1] - x[0], z[1] - z[0]] };
                let list = &mut filled[usize::from(!door)];
                let title = if door { "Door" } else { "Window" };
                let own = o.name.clone().unwrap_or_else(|| format!("{title} {}", list.parts.len() + 1));
                // The room in front of either face of the wall.
                let middle = wall.ends[0] * self.b.unit_m + along * (0.5 * (x[0] + x[1])) + DVec3::Z * (0.5 * (z[0] + z[1]));
                let beside = |y: f64| {
                    let p = middle + left * y;
                    self.rooms.at(p.truncate(), [p.z; 2]).unwrap_or_default().to_string()
                };
                let (on_right, on_left) = (beside(body.faces[0] - BEFORE_WALL_M), beside(body.faces[1] + BEFORE_WALL_M));

                let mut cells = vec![own.clone(), self.levels[storey].name.clone()];
                cells.extend(one.cells());
                if !door {
                    cells.push(mm(z[0]));
                }
                cells.extend([m2(one.area()), name.clone(), mm(body.thickness()), yes(wall.external)]);
                let holds = &mut self.holds[storey];
                match filling.kind {
                    FillingKind::Door { opens_to, .. } => {
                        holds.doors += 1;
                        cells.extend(if opens_to == OpensTo::Left { [on_right, on_left] } else { [on_left, on_right] });
                    }
                    FillingKind::Window { .. } => {
                        holds.windows += 1;
                        holds.window_area += one.area();
                        let both = !on_left.is_empty() && !on_right.is_empty() && on_left != on_right;
                        cells.push(if both { format!("{on_left}; {on_right}") } else if on_left.is_empty() { on_right } else { on_left });
                    }
                }
                list.names.push((own.clone(), o.name.is_some()));
                list.rows.push(Row { storey, name: own, cells });
                list.parts.push(one);
            }
        }
        if empty > 0 {
            self.notes.push(format!("Not listed: {} with no door or window in {}", count(empty, "wall opening", "wall openings"), if empty == 1 { "it" } else { "them" }));
        }
        let sloping = bodies.iter().filter(|b| b.top.is_some()).count();
        let rooms = self.rooms.bodies.iter().filter(|b| !b.level).count();
        if sloping + rooms > 0 {
            let which = [(sloping, "wall", "walls"), (rooms, "room", "rooms")].into_iter().filter(|w| w.0 > 0);
            let which: Vec<String> = which.map(|(n, one, many)| count(n, one, many)).collect();
            self.notes.push(format!("No height is given for {}, as a slab above cuts them off at more than one", which.join(" and ")));
        }

        self.out.walls = Schedule::new(&[
            "wall", "storey", "type", "length_mm", "thickness_mm", "height_mm", "gross_area_m2", "net_area_m2", "volume_m3", "weight_kg",
            "material", "openings", "load_bearing", "external",
        ]);
        self.out.wall_types = Schedule::new(&[
            "wall_type", "thickness_mm", "material", "quantity", "length_mm", "gross_area_m2", "net_area_m2", "volume_m3", "weight_kg",
            "by_storey", "walls",
        ]);
        self.out.wall_types.rows = plate_types(&plates, &parts, &self.levels);
        self.out.walls.rows = rows(parts);

        let [doors, windows] = filled;
        self.out.doors = Schedule::new(&[
            "door", "storey", "type", "width_mm", "height_mm", "hinges", "frame", "area_m2", "wall", "wall_thickness_mm", "external",
            "from_room", "to_room",
        ]);
        self.out.door_types = Schedule::new(&[
            "door_type", "width_mm", "height_mm", "hinges", "frame", "quantity", "total_area_m2", "by_storey", "doors",
        ]);
        self.out.windows = Schedule::new(&[
            "window", "storey", "type", "width_mm", "height_mm", "panes", "frame", "sill_mm", "area_m2", "wall", "wall_thickness_mm",
            "external", "room",
        ]);
        self.out.window_types = Schedule::new(&[
            "window_type", "width_mm", "height_mm", "panes", "frame", "quantity", "total_area_m2", "by_storey", "windows",
        ]);
        self.out.door_types.rows = filled_types(&doors.parts, &doors.rows, &self.levels);
        self.out.window_types.rows = filled_types(&windows.parts, &windows.rows, &self.levels);
        self.out.doors.rows = rows(doors.rows);
        self.out.windows.rows = rows(windows.rows);
        self.names.extend([("door", doors.names), ("window", windows.names), ("wall", names)]);
        Ok(())
    }

    fn slabs(&mut self) -> Result<()> {
        let bodies = self.b.slab_bodies()?;
        let (mut parts, mut plates, mut names) = (Vec::new(), Vec::new(), Vec::new());
        let mut counts: BTreeMap<SlabKind, usize> = BTreeMap::new();
        for (i, (slab, body)) in self.b.slabs.iter().zip(&bodies).enumerate() {
            let storey = self.on.slabs[i];
            let n = counts.entry(slab.kind).or_default();
            *n += 1;
            let name = slab.name.clone().unwrap_or_else(|| format!("{} {n}", slab.kind.title()));
            let areas = body.areas();
            let plate = Plate {
                kind: Some(slab.kind),
                thickness: body.thickness,
                material: &slab.material,
                length: 0.0,
                areas,
                volume: areas[1] * body.thickness,
            };
            let cells = vec![
                name.clone(),
                self.storey(storey),
                plate.type_name(),
                slab.kind.to_string(),
                mm(plate.thickness),
                number(body.slope_deg(), 2),
                mm(body.perimeter()),
                m2(areas[0]),
                m2(areas[1]),
                m3(plate.volume),
                kg(plate.weight()),
                slab.material.name.clone(),
                slab.openings.len().to_string(),
                yes(slab.load_bearing),
                yes(slab.external),
            ];
            self.holds[storey].slab_area += areas[1];
            names.push((name.clone(), slab.name.is_some()));
            parts.push(Row { storey, name, cells });
            plates.push(plate);
        }
        self.out.slabs = Schedule::new(&[
            "slab", "storey", "type", "kind", "thickness_mm", "slope_deg", "perimeter_mm", "gross_area_m2", "net_area_m2", "volume_m3",
            "weight_kg", "material", "openings", "load_bearing", "external",
        ]);
        self.out.slab_types = Schedule::new(&[
            "slab_type", "kind", "thickness_mm", "material", "quantity", "gross_area_m2", "net_area_m2", "volume_m3", "weight_kg",
            "by_storey", "slabs",
        ]);
        self.out.slab_types.rows = plate_types(&plates, &parts, &self.levels);
        self.out.slabs.rows = rows(parts);
        self.names.push(("slab", names));
        Ok(())
    }

    fn equipment(&mut self) -> Result<()> {
        let equipment = &self.b.equipment;
        let unit = self.b.unit_m;
        let size = |e: &Equipment| e.shape.size_mm().map(|v| number(v, 1)).join(" x ");
        let mut types = equipment_types(equipment)?;
        types.sort_by(|a, b| {
            let key = |t: &(String, Vec<usize>)| (equipment[t.1[0]].kind.label(), t.0.clone());
            key(a).cmp(&key(b))
        });
        let mut type_of = vec![""; equipment.len()];
        types.iter().for_each(|(name, pieces)| pieces.iter().for_each(|&i| type_of[i] = name));

        let columns = [
            "equipment", "storey", "room", "type", "kind", "product", "material", "size_mm", "above_storey_mm",
        ];
        let type_columns = ["equipment_type", "kind", "product", "material", "size_mm"];
        let type_ends = ["quantity", "by_storey", "equipment"];
        let taken = [&columns[..], &type_columns, &type_ends].concat();
        let properties = property_columns(equipment, &taken);
        let value = |e: &Equipment, [set, name]: &[String; 2]| {
            e.properties.iter().find(|p| p[0] == *set && p[1] == *name).map_or(String::new(), |p| p[2].clone())
        };

        let (mut parts, mut names) = (Vec::new(), Vec::new());
        for (i, (e, (name, _))) in equipment.iter().zip(self.b.equipment_names()).enumerate() {
            let storey = self.on.equipment[i];
            let (low, high) = e.reach(unit);
            let middle = 0.5 * (low + high);
            let mut cells = vec![
                name.clone(),
                self.storey(storey),
                self.rooms.at(middle.truncate() * unit, [low.z * unit, high.z * unit]).unwrap_or_default().to_string(),
                type_of[i].to_string(),
                e.kind.label().to_string(),
                e.product.clone().unwrap_or_default(),
                e.material.clone().unwrap_or_default(),
                size(e),
                mm((low.z - self.levels[storey].elevation) * unit),
            ];
            cells.extend(properties.iter().map(|(p, _)| value(e, p)));
            self.holds[storey].equipment += 1;
            names.push((name.clone(), e.name.is_some()));
            parts.push(Row { storey, name, cells });
        }
        let headings = || properties.iter().map(|(_, heading)| heading.clone());
        self.out.equipment = Schedule::new(&columns);
        self.out.equipment.columns.extend(headings());
        self.out.equipment_types = Schedule::new(&type_columns);
        self.out.equipment_types.columns.extend(headings().chain(type_ends.map(String::from)));
        let row = |(name, pieces): &(String, Vec<usize>)| {
            let all = |of: &dyn Fn(&Equipment) -> String| common(pieces.iter().map(|&i| of(&equipment[i])));
            let mut cells = vec![name.clone(), equipment[pieces[0]].kind.label().to_string()];
            cells.push(equipment[pieces[0]].product.clone().unwrap_or_default());
            cells.extend([all(&|e| e.material.clone().unwrap_or_default()), all(&size)]);
            cells.extend(properties.iter().map(|(p, _)| all(&|e| value(e, p))));
            cells.extend(counted(pieces, &parts, &self.levels));
            cells
        };
        self.out.equipment_types.rows = types.iter().map(row).collect();
        self.out.equipment.rows = rows(parts);
        self.names.push(("piece of equipment", names));
        Ok(())
    }

    fn storeys(&mut self) {
        self.out.storeys = Schedule::new(&[
            "storey", "level_mm", "rooms", "room_area_m2", "room_volume_m3", "doors", "windows", "window_area_m2", "wall_net_area_m2",
            "slab_net_area_m2", "equipment",
        ]);
        let total = self.holds.iter().fold(Holds::default(), |sum, h| sum.and(*h));
        let each = self.levels.iter().zip(&self.holds).map(|(l, h)| h.row(&l.name, mm(l.elevation * self.b.unit_m)));
        self.out.storeys.rows = each.chain([total.row("Total", String::new())]).collect();
    }

    /// What the names of the parts can do to someone who reads the lists.
    fn about_names(&mut self) {
        let many = |what: &str| if what == "piece of equipment" { "pieces of equipment".to_string() } else { format!("{what}s") };
        let unnamed = self.names.iter().map(|(what, names)| (what, names.iter().filter(|n| !n.1).count()));
        let unnamed: Vec<String> = unnamed.filter(|u| u.1 > 0).map(|(what, n)| count(n, what, &many(what))).collect();
        if !unnamed.is_empty() {
            self.notes.push(format!(
                "Numbered in the building's order, so that a new one before them moves the numbers on: {}. Those with a name of their own keep it",
                unnamed.join(", ")
            ));
        }
        for (what, names) in &self.names {
            let mut times: BTreeMap<&str, usize> = BTreeMap::new();
            names.iter().for_each(|(n, _)| *times.entry(n).or_default() += 1);
            let more: Vec<String> = times.iter().filter(|t| *t.1 > 1).map(|(name, n)| format!("{name} ({n} times)")).collect();
            if !more.is_empty() {
                self.notes.push(format!("More than one {what} has the name {}", some_of(&more)));
            }
        }
        // A spreadsheet that opens the file makes 0.1 of room 0.10 and a day of room 1-2.
        let read_as_number = |n: &str| n.parse::<f64>().is_ok_and(|v| v.is_finite() && v.to_string() != n);
        let read_as_day = |n: &str| {
            let parts: Vec<&str> = n.split(['-', '/']).collect();
            (2..=3).contains(&parts.len()) && parts.iter().all(|p| (1..=4).contains(&p.len()) && p.bytes().all(|b| b.is_ascii_digit()))
        };
        let numbers = self.names.iter().filter(|n| n.0 == "room").flat_map(|n| &n.1).map(|n| &n.0);
        let changed: Vec<String> = numbers.filter(|n| read_as_number(n) || read_as_day(n)).cloned().collect();
        if !changed.is_empty() {
            self.notes.push(format!(
                "Spreadsheets can turn room numbers into other numbers or dates when they open the file, here {}: import the column `room` as text",
                some_of(&changed)
            ));
        }
    }
}

impl Building {
    /// The schedules of the building, with the names and numbers an IFC file of it has.
    pub fn schedules(&self) -> Result<Schedules> {
        self.check()?;
        let mut lists = Lists::new(self)?;
        let others = [(self.members.len(), "beam, column or brace", "beams, columns and braces"), (self.stairs.len(), "stair", "stairs")];
        let others: Vec<String> = others.into_iter().filter(|o| o.0 > 0).map(|(n, one, many)| count(n, one, many)).collect();
        if !others.is_empty() {
            let with = if self.members.is_empty() { "" } else { "; `parts_list` lists the members" };
            lists.notes.push(format!("Not listed: {}{with}", others.join(" and ")));
        }
        lists.rooms();
        lists.walls()?;
        lists.slabs()?;
        lists.equipment()?;
        lists.storeys();
        lists.about_names();
        lists.out.notes = lists.notes;
        Ok(lists.out)
    }
}

#[cfg(test)]
mod tests;
