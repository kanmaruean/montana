//! `clash_check`: which parts of a model are in each other's way. The work is done by
//! `algo_core::clash`.

use std::collections::{BTreeMap, HashMap};

use algo_core::clash::{
    Clash, ClashCheck, ClashKind, ClashPart, ClashSpec, Ignore, check_clashes, position,
};
use algo_core::{Brep, Building, CoreError, DataTree, Mesh, Value, ValueType};
use glam::DVec3;
use serde_json::json;

use crate::building::{bad, names_for, sizes, unit_of};
use crate::nodes::single_item;
use crate::registry::{NodeMeta, NodeOp, ParamAccess, PortSpec, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

/// Curved faces of exact solids are meshed within this part of the tolerance, so that a pin in its
/// hole does not seem to clash.
const MESHED: f64 = 0.1;
/// Names given in one line of the report before the rest are only counted.
const NAMED: usize = 8;
/// A zone is drawn at least this many tolerances wide.
const ZONE: f64 = 10.0;

const CLEAR: [u8; 3] = [214, 217, 220];
const NOT_TOLD: [u8; 3] = [146, 104, 196];
/// Of the parts, of what they are checked against (a wall is large, and what hits it matters
/// more), and of the zones.
const OVERLAP: [[u8; 3]; 3] = [[220, 62, 54], [238, 186, 180], [140, 0, 70]];
const TOO_CLOSE: [[u8; 3]; 3] = [[240, 160, 36], [246, 222, 176], [168, 92, 0]];

const GEOMETRY: &str = "exact solids, meshes and buildings, in one list (use `merge_lists` to join wires). A building is taken apart into its members, walls, slabs, stairs, doors, windows and equipment; its rooms are space and left out";

/// Everything wired to a port as one list; empty when nothing is. One node makes one check, so
/// parts in different branches are held against each other too.
fn all(inputs: &Outputs, name: &str) -> Vec<Value> {
    inputs
        .get(name)
        .map(|t| t.iter_items().cloned().collect())
        .unwrap_or_default()
}

fn list(values: impl IntoIterator<Item = Value>) -> DataTree<Value> {
    DataTree::from_list(values.into_iter().collect())
}

fn words(name: &str, what: &str) -> PortSpec {
    optional_port(name, ValueType::Text, ParamAccess::Tree, what)
}

pub(crate) struct ClashCheckNode;
impl NodeOp for ClashCheckNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "clash_check".into(),
            category: "analysis".into(),
            description: "Find what is in the way of what in 3D: equipment, pipes and ducts that run into walls, beams or each other, parts of an assembly that share space, and with `clearance_mm` things with too little free space around them. Wire what you place into `parts` and what is there already into `against`: parts are checked with each other and with everything in `against`, but `against` not with itself. Two parts overlap when the surface of one reaches into the other by more than `tolerance_mm`; up to that they only touch, as a bracket on a wall does, and are listed in `touching`. Read `report` and `not_checked` as well as `count`: whatever could not be told is named there and never counts as clear. Export the list with `table` and `--out clashes.csv`. All branches make one check.".into(),
            inputs: vec![
                port("parts", ValueType::Any, ParamAccess::Tree, None, &format!("What to check: {GEOMETRY}")),
                words("names", "A name per item of `parts`, such as `names` of `import_ifc`. Unnamed items are numbered, and names that come more than once get their place in the list"),
                words("kinds", "What each item of `parts` is, such as `kinds` of `import_ifc`; one for all or one per item. Shown with the name, and `ignore` can go by it"),
                optional_port("against", ValueType::Any, ParamAccess::Tree, &format!("What the parts have to stay clear of: {GEOMETRY}")),
                words("against_names", "A name per item of `against`"),
                words("against_kinds", "What each item of `against` is; one for all or one per item"),
                port("tolerance_mm", ValueType::Number, ParamAccess::Tree, Some(json!(1.0)), "Parts that reach no deeper than this into each other only touch. 1 suits buildings and equipment; take 0.1 or less for small assemblies. Curved faces of exact solids are meshed ten times finer"),
                port("clearance_mm", ValueType::Number, ParamAccess::Tree, Some(json!(0.0)), "Free space to keep around the parts, in all directions, for service, air or fingers; one for all or one per item of `parts`. Anything nearer clashes as `too close`, but for what the part touches, as that is what it stands on or hangs from"),
                port("check_parts_together", ValueType::Bool, ParamAccess::Tree, Some(json!(true)), "Check the parts with each other too, not only with `against`"),
                words("ignore", "Pairs to leave out, as `one | other` by name or kind, `*` standing for any letters: `IfcDoor | IfcWall`, `Hanger* | *`. One alone leaves that part out altogether: `IfcSpace`. The report says how many pairs each left out"),
                optional_port("model_unit_m", ValueType::Number, ParamAccess::Tree, "Length of one model unit in metres: 1 for metres, 0.001 for millimetres. Buildings are brought to it by themselves. Unwired: the buildings' own unit, or millimetres (what the import nodes give) without any"),
            ],
            outputs: vec![
                out_port("count", ValueType::Int, "How many pairs clash"),
                out_port("clashes", ValueType::Text, "Each clash in words: what hits what, how deep, and where"),
                out_port("table", ValueType::Text, "The clashes as CSV: number, clash (`overlap`, `pass through`, `same place` or `too close`), part, part_kind, with, with_kind, depth_mm, gap_mm, needed_mm, x_mm, y_mm, z_mm, and the size of the zone along x, y and z, all lengths and places in mm"),
                out_port("points", ValueType::Point, "Where each clash is: in the overlap, in the middle of it where that lies in both, or in the middle of the gap"),
                out_port("depths_mm", ValueType::Number, "How far one reaches into the material of the other, in mm: no more than half a wall for thin-walled parts, however far they cross. 0 for `too close` and `pass through`"),
                out_port("gaps_mm", ValueType::Number, "The free space left between them, in mm; 0 for overlaps"),
                out_port("zones", ValueType::Mesh, "A box around the space each clash is in, to show it or to draw it on a plan"),
                out_port("clashing", ValueType::Mesh, "The parts that clash, one mesh each: red for overlaps, orange for too close, and paler for what is in `against`"),
                out_port("mesh", ValueType::Mesh, "All parts in one mesh, coloured the same way, clear ones grey and those that could not be checked violet"),
                out_port("touching", ValueType::Text, "Pairs that only touch"),
                out_port("not_checked", ValueType::Text, "Parts and pairs that could not be checked, and why. Look at these yourself"),
                out_port("report", ValueType::Text, "What was checked and what was left out, a line each"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let positive = |name: &str| {
            let v = single_item(&all(inputs, name), name)?.as_number()?;
            if v.is_finite() && v > 0.0 {
                Ok(v)
            } else {
                Err(bad(format!("{name} must be > 0, got {v}")))
            }
        };
        let tolerance_mm = positive("tolerance_mm")?;
        let given = [all(inputs, "parts"), all(inputs, "against")];
        let unit_m = match &all(inputs, "model_unit_m")[..] {
            [] => common_unit(&given)?,
            wired => unit_of(wired)?,
        };
        let unit_mm = unit_m * 1e3;
        let tolerance = tolerance_mm / unit_mm;
        let clearance = sizes(&all(inputs, "clearance_mm"), given[0].len(), "clearance_mm")?;
        let clearance: Vec<f64> = clearance.into_iter().map(|c| c / unit_mm).collect();
        let mut taken = Taken {
            unit_m,
            tolerance,
            parts: Vec::new(),
            failed: Vec::new(),
            rooms: 0,
        };
        for (against, items) in given.iter().enumerate() {
            let [names, kinds] = [["names", "kinds"], ["against_names", "against_kinds"]][against];
            let mut kind_each = all(inputs, kinds);
            if let [one] = &kind_each[..] {
                kind_each = vec![one.clone(); items.len()];
            }
            let port = ["parts", "against"][against];
            let names = names_for(
                &all(inputs, names),
                items.len(),
                names,
                &format!("item of `{port}`"),
            )?;
            let kinds = names_for(&kind_each, items.len(), kinds, &format!("item of `{port}`"))?;
            taken.take(
                items,
                names,
                kinds,
                against == 1,
                if against == 0 { &clearance } else { &[] },
            )?;
        }
        let Taken {
            mut parts,
            failed,
            rooms,
            ..
        } = taken;
        if parts.len() < 2 {
            return Err(bad(
                "there is nothing to check: give at least two `parts`, or one and something in `against`",
            ));
        }
        tell_apart(&mut parts);
        let ignore = all(inputs, "ignore");
        let ignore = ignore
            .iter()
            .map(Value::as_text)
            .collect::<Result<Vec<_>, _>>()?;
        let ignore = ignore
            .iter()
            .flat_map(|t| t.lines())
            .filter(|t| !t.trim().is_empty());
        let spec = ClashSpec {
            tolerance,
            each_other: single_item(&all(inputs, "check_parts_together"), "check_parts_together")?
                .as_bool()?,
            ignore: ignore.map(str::parse::<Ignore>).collect::<Result<_, _>>()?,
        };
        let found = check_clashes(&parts, &spec)?;
        let told = Told {
            parts: &parts,
            found: &found,
            unit_mm,
            failed,
            rooms,
        };
        let clashes = &found.clashes;
        let mm = |v: f64| Value::Number(v * unit_mm);
        let depth = |c: &Clash| match c.kind {
            ClashKind::Overlap { depth, .. } | ClashKind::SamePlace { depth } => mm(depth),
            ClashKind::TooClose { .. } | ClashKind::Through => mm(0.0),
        };
        let gap = |c: &Clash| match c.kind {
            ClashKind::TooClose { gap, .. } => mm(gap),
            _ => mm(0.0),
        };
        let text = |lines: Vec<String>| list(lines.into_iter().map(Value::Text));
        let zones = clashes
            .iter()
            .map(|c| zone(c, tolerance))
            .collect::<Result<Vec<_>, _>>()?;
        let (clashing, whole) = told.coloured()?;
        Ok([
            (
                "count",
                DataTree::singleton(Value::Int(clashes.len() as i64)),
            ),
            (
                "clashes",
                text(clashes.iter().map(|c| told.clash(c)).collect()),
            ),
            (
                "table",
                DataTree::singleton(Value::Text(found.table(&parts, unit_mm))),
            ),
            ("points", list(clashes.iter().map(|c| Value::Point(c.at)))),
            ("depths_mm", list(clashes.iter().map(depth))),
            ("gaps_mm", list(clashes.iter().map(gap))),
            ("zones", list(zones.into_iter().map(Value::Mesh))),
            ("clashing", list(clashing.into_iter().map(Value::Mesh))),
            ("mesh", DataTree::singleton(Value::Mesh(whole))),
            (
                "touching",
                text(found.touching.iter().map(|p| told.pair(*p)).collect()),
            ),
            ("not_checked", text(told.not_checked())),
            ("report", text(told.report(&spec))),
        ]
        .map(|(n, t)| (n.to_string(), t))
        .into())
    }
}

/// The unit of the buildings given, or millimetres without any.
fn common_unit(given: &[Vec<Value>; 2]) -> Result<f64, CoreError> {
    let mut units = given
        .iter()
        .flatten()
        .filter_map(|v| v.as_building().ok())
        .map(|b| b.unit_m);
    let Some(first) = units.next() else {
        return Ok(1e-3);
    };
    match units.find(|u| (u / first - 1.0).abs() > 1e-9) {
        Some(other) => Err(bad(format!(
            "the buildings are drawn in different units ({first} m and {other} m each): set `model_unit_m` to the one the other parts are in"
        ))),
        None => Ok(first),
    }
}

/// The parts of both inputs, one after the other.
struct Taken {
    unit_m: f64,
    tolerance: f64,
    parts: Vec<ClashPart>,
    /// Parts that have no mesh, and why.
    failed: Vec<(usize, String)>,
    /// How many rooms the buildings have.
    rooms: usize,
}

impl Taken {
    fn take(
        &mut self,
        items: &[Value],
        names: Vec<Option<String>>,
        kinds: Vec<Option<String>>,
        against: bool,
        clearance: &[f64],
    ) -> Result<(), CoreError> {
        let clearance = |i: usize| clearance.get(i).copied().unwrap_or(0.0);
        let mut buildings = Vec::new();
        for (i, (item, name)) in items.iter().zip(&names).enumerate() {
            let mesh = match item {
                Value::Mesh(m) => m.clone(),
                Value::Brep(b) => {
                    let fine = (MESHED * self.tolerance).max(Brep::MIN_TESSELLATION_TOL);
                    b.to_mesh(fine).unwrap_or_else(|e| {
                        self.failed.push((self.parts.len(), e.to_string()));
                        Mesh::empty()
                    })
                }
                Value::Building(b) => {
                    buildings.push((i, b));
                    continue;
                }
                other => {
                    return Err(bad(format!(
                        "item {i} of `{}` is a {}; a clash check takes solids, meshes and buildings",
                        if against { "against" } else { "parts" },
                        other.value_type()
                    )));
                }
            };
            let one = if against { "Against" } else { "Part" };
            let name = name
                .as_deref()
                .map_or_else(|| format!("{one} {}", i + 1), in_one_line);
            self.parts.push(ClashPart {
                label: name.clone(),
                name,
                kind: kinds[i].as_deref().map(in_one_line).unwrap_or_default(),
                mesh,
                against,
                clearance: clearance(i),
                of_building: None,
            });
        }
        if buildings.is_empty() {
            return Ok(());
        }
        // Put together first, as walls from several nodes meet each other.
        let nameless = |b: &Building| Building {
            project: String::new(),
            name: String::new(),
            ..b.clone()
        };
        let whole = Building::merge(
            buildings.iter().map(|(_, b)| nameless(b)).collect(),
            self.unit_m,
        )?;
        let from = |count: fn(&Building) -> usize| -> Vec<usize> {
            buildings
                .iter()
                .flat_map(|&(i, b)| std::iter::repeat_n(i, count(b)))
                .collect()
        };
        let (members, walls, slabs, stairs, equipment) = (
            from(|b| b.members.len()),
            from(|b| b.walls.len()),
            from(|b| b.slabs.len()),
            from(|b| b.stairs.len()),
            from(|b| b.equipment.len()),
        );
        self.rooms += whole.rooms.len();
        let (mut member, mut wall, mut slab) = (members.iter(), walls.iter(), slabs.iter());
        let mut stair = stairs.iter();
        let mut item_of: Vec<usize> = Vec::new();
        let parts = whole.parts()?;
        // Equipment comes last.
        let built = parts.len() - equipment.len();
        for (place, p) in parts.into_iter().enumerate() {
            let i = match (p.in_wall, p.kind) {
                _ if place >= built => equipment[place - built],
                (Some(w), _) => item_of[w],
                (_, "wall") => *wall.next().expect("a wall of one of them"),
                (_, "column" | "beam" | "brace") => {
                    *member.next().expect("a member of one of them")
                }
                (_, "stair") => *stair.next().expect("a stair of one of them"),
                _ => *slab.next().expect("a slab of one of them"),
            };
            item_of.push(i);
            let name = in_one_line(
                &names[i]
                    .as_deref()
                    .map_or_else(|| p.name.clone(), |n| format!("{n}: {}", p.name)),
            );
            self.parts.push(ClashPart {
                label: name.clone(),
                name,
                kind: p.kind.to_string(),
                mesh: p.mesh.clone(),
                against,
                clearance: clearance(i),
                of_building: Some((p, place)),
            });
        }
        Ok(())
    }
}

fn in_one_line(text: &str) -> String {
    text.split_whitespace().collect::<Vec<_>>().join(" ")
}

/// Number the names that come more than once, through the parts that have them.
fn tell_apart(parts: &mut [ClashPart]) {
    let mut times: HashMap<String, [usize; 2]> = HashMap::new();
    for p in parts.iter() {
        times.entry(p.name.clone()).or_default()[0] += 1;
    }
    for p in parts {
        let [all, seen] = times.get_mut(&p.name).expect("counted above");
        if *all > 1 {
            *seen += 1;
            p.label = format!("{} [{seen}]", p.name);
        }
    }
}

/// A box around where a clash is, wide enough to be seen.
fn zone(c: &Clash, tolerance: f64) -> Result<Mesh, CoreError> {
    let [low, high] = c.zone;
    let size = (high - low + 2.0 * tolerance).max(DVec3::splat(ZONE * tolerance));
    let mesh = Mesh::box_centered(low.midpoint(high), size)?;
    let [_, _, color] = if matches!(c.kind, ClashKind::TooClose { .. }) {
        TOO_CLOSE
    } else {
        OVERLAP
    };
    let colors = vec![color; mesh.faces().len()];
    mesh.with_face_colors(colors)
}

struct Told<'a> {
    parts: &'a [ClashPart],
    found: &'a ClashCheck,
    unit_mm: f64,
    failed: Vec<(usize, String)>,
    rooms: usize,
}

fn count(n: usize, what: &str) -> String {
    format!("{n} {what}{}", if n == 1 { "" } else { "s" })
}

impl Told<'_> {
    fn name(&self, i: usize) -> String {
        let p = &self.parts[i];
        if p.kind.is_empty() {
            p.label.clone()
        } else {
            format!("{} ({})", p.label, p.kind)
        }
    }

    fn pair(&self, [a, b]: [usize; 2]) -> String {
        format!("{} and {}", self.name(a), self.name(b))
    }

    fn mm(&self, v: f64) -> String {
        let v = v * self.unit_mm;
        if v >= 100.0 {
            format!("{v:.0} mm")
        } else {
            format!("{} mm", (v * 10.0).round() / 10.0)
        }
    }

    fn clash(&self, c: &Clash) -> String {
        let [a, b] = c.parts.map(|i| self.name(i));
        let [x, y, z] = position(c.at, self.unit_mm);
        let what = match c.kind {
            ClashKind::Overlap { depth, at_least } => {
                let at_least = if at_least { "at least " } else { "" };
                format!("{a} and {b} overlap, {at_least}{} deep", self.mm(depth))
            }
            ClashKind::Through => format!("{a} and {b} pass through each other"),
            ClashKind::SamePlace { .. } => format!("{a} and {b} are in the same place"),
            ClashKind::TooClose { gap, needed } => {
                format!(
                    "{a} and {b} are {} apart and need {}",
                    self.mm(gap),
                    self.mm(needed)
                )
            }
        };
        format!("{what}, at ({x}, {y}, {z})")
    }

    fn not_checked(&self) -> Vec<String> {
        let why = |i: usize| {
            self.failed
                .iter()
                .find(|(k, _)| *k == i)
                .map_or("it has no surface", |(_, why)| why)
        };
        let empty = self
            .found
            .empty
            .iter()
            .map(|&i| format!("{}: {}", self.name(i), why(i)));
        let pairs = self
            .found
            .unsettled
            .iter()
            .map(|&(pair, why)| format!("{}: {why}", self.pair(pair)));
        empty.chain(pairs).collect()
    }

    fn some(&self, which: &[usize]) -> String {
        let named: Vec<String> = which.iter().take(NAMED).map(|&i| self.name(i)).collect();
        let more = which.len() - named.len();
        let more = if more > 0 {
            format!(" and {more} more")
        } else {
            String::new()
        };
        named.join(", ") + more.as_str()
    }

    fn report(&self, spec: &ClashSpec) -> Vec<String> {
        let f = self.found;
        let of = |kind: fn(&ClashKind) -> bool| f.clashes.iter().filter(|c| kind(&c.kind)).count();
        let kinds = [
            (
                of(|k| matches!(k, ClashKind::Overlap { .. })),
                "overlapping",
            ),
            (
                of(|k| matches!(k, ClashKind::Through)),
                "passing through each other",
            ),
            (
                of(|k| matches!(k, ClashKind::SamePlace { .. })),
                "in the same place",
            ),
            (of(|k| matches!(k, ClashKind::TooClose { .. })), "too close"),
        ];
        let kinds: Vec<String> = kinds
            .iter()
            .filter(|(n, _)| *n > 0)
            .map(|(n, what)| format!("{n} {what}"))
            .collect();
        let mut out = vec![match f.clashes.len() {
            0 => "No clashes".to_string(),
            1 => format!("1 clash: {}", kinds.join(", ")),
            n => format!("{n} clashes: {}", kinds.join(", ")),
        }];
        let bad = self.not_checked().len();
        if bad > 0 {
            out.push(format!(
                "{} could not be checked: see `not_checked`",
                count(bad, "thing")
            ));
        }
        let against = self.parts.iter().filter(|p| p.against).count();
        let parts = count(self.parts.len() - against, "part");
        let held = match (against, spec.each_other) {
            (0, _) => format!("{parts} checked with each other"),
            (n, true) => format!("{parts} checked with each other and against {n}"),
            (n, false) => format!("{parts} checked against {n}, not with each other"),
        };
        out.push(format!(
            "{held}: {} near enough to look at, overlaps up to {} are touching",
            count(f.compared, "pair"),
            self.mm(spec.tolerance)
        ));
        if !f.touching.is_empty() {
            out.push(format!("{} touching", count(f.touching.len(), "pair")));
        }
        if f.joined > 0 {
            out.push(format!("Left out: {} that the building joins (members and walls that meet, doors and windows in their walls)", count(f.joined, "pair")));
        }
        if self.rooms > 0 {
            out.push(format!(
                "Left out: {}, as they are the space between the parts",
                count(self.rooms, "room")
            ));
        }
        for (k, (rule, n)) in spec.ignore.iter().zip(&f.ignored).enumerate() {
            out.push(if f.idle.contains(&k) {
                format!(
                    "`{rule}` leaves nothing out: no part fits it, so check the names and kinds"
                )
            } else {
                format!(
                    "Left out by `{rule}`: {}",
                    count(*n, if rule.is_whole() { "part" } else { "pair" })
                )
            });
        }
        if !f.open.is_empty() {
            out.push(format!(
                "{} not closed, so only what passes through the surface is found: {}",
                if f.open.len() == 1 {
                    "1 part is".to_string()
                } else {
                    format!("{} parts are", f.open.len())
                },
                self.some(&f.open)
            ));
        }
        if !f.thin.is_empty() {
            out.push(format!(
                "{} thin for a tolerance of {}, so an overlap could be taken for touching; a smaller one tells better: {}",
                if f.thin.len() == 1 { "1 part is".to_string() } else { format!("{} parts are", f.thin.len()) },
                self.mm(spec.tolerance),
                self.some(&f.thin)
            ));
        }
        if against > 0
            && let Some(far) = self.worlds_apart()
        {
            out.push(far);
        }
        out
    }

    /// Whether what is checked and what it is checked against are not even in one place, as
    /// happens when one is in metres and the other in millimetres.
    fn worlds_apart(&self) -> Option<String> {
        let around = |against: bool| {
            let points = self
                .parts
                .iter()
                .filter(|p| p.against == against)
                .flat_map(|p| p.mesh.vertices());
            points.fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(l, h), &p| {
                (l.min(p), h.max(p))
            })
        };
        let ((l, h), (low, high)) = (around(false), around(true));
        let apart = l.cmpgt(high).any() || low.cmpgt(h).any();
        let sizes = [(h - l).max_element(), (high - low).max_element()];
        let ratio = sizes[0].max(sizes[1]) / sizes[0].min(sizes[1]);
        (apart || ratio > 500.0).then(|| {
            format!(
                "`parts` are {:.4} units across and `against` {:.4}, {}: check that both are in one unit and one place",
                sizes[0],
                sizes[1],
                if apart { "beside each other" } else { "in one place" }
            )
        })
    }

    /// The parts that clash, and all parts together, by colour.
    fn coloured(&self) -> Result<(Vec<Mesh>, Mesh), CoreError> {
        let mut colors = vec![CLEAR; self.parts.len()];
        let unsure = self
            .found
            .unsettled
            .iter()
            .flat_map(|(p, _)| p)
            .chain(&self.found.empty);
        unsure.for_each(|&i| colors[i] = NOT_TOLD);
        let mut clashes = vec![false; self.parts.len()];
        // Overlaps last, over what is only too close.
        for (close, shades) in [(true, TOO_CLOSE), (false, OVERLAP)] {
            for c in self
                .found
                .clashes
                .iter()
                .filter(|c| matches!(c.kind, ClashKind::TooClose { .. }) == close)
            {
                for i in c.parts {
                    (clashes[i], colors[i]) = (true, shades[usize::from(self.parts[i].against)]);
                }
            }
        }
        let painted: Vec<Mesh> = self
            .parts
            .iter()
            .zip(&colors)
            .map(|(p, &c)| {
                p.mesh
                    .clone()
                    .with_face_colors(vec![c; p.mesh.faces().len()])
            })
            .collect::<Result<_, _>>()?;
        let whole = Mesh::merge(&painted.iter().collect::<Vec<_>>())?;
        let clashing = painted
            .into_iter()
            .zip(clashes)
            .filter(|(_, clashes)| *clashes)
            .map(|(m, _)| m);
        Ok((clashing.collect(), whole))
    }
}

#[cfg(test)]
mod tests;
