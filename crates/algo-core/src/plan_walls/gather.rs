//! The lines, arcs and filled areas of a plan, sorted by what their layers and blocks say they are.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::TAU;

use glam::DVec2;

use super::PlanSpec;
use crate::drawing::{Drawing, Layer, Path, Shape, matches_name};
use crate::error::{CoreError, Result};
use crate::geometry::Polyline;

/// What the name of a layer or block says about what is on it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(super) struct Hint {
    pub door: bool,
    pub window: bool,
}

/// Which part a layer has in finding walls.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Part {
    /// Its lines are faces of walls.
    Walls,
    /// Only its filled areas are walls.
    Fills,
    /// It is looked at for doors and windows alone.
    Signs,
    Nothing,
}

#[derive(Debug, Clone, Copy)]
pub(super) struct Line {
    pub a: DVec2,
    pub b: DVec2,
    /// Whether it can be the face of a wall.
    pub wall: bool,
    pub hint: Hint,
}

/// A piece of a circle, counterclockwise from `start`.
#[derive(Debug, Clone, Copy)]
pub(super) struct Bow {
    pub center: DVec2,
    pub radius: f64,
    pub start: f64,
    pub sweep: f64,
    pub wall: bool,
    pub hint: Hint,
}

/// How far a door's leaf may lie beside the line from its hinge to the end of its arc, in mm: it is
/// drawn as thick as it is.
const OFF_LEAF: f64 = 60.0;

impl Bow {
    /// Whether it has the size of the arc a door swings.
    pub fn could_be_door(&self) -> bool {
        (350.0..=1700.0).contains(&self.radius) && (0.3..=2.0).contains(&self.sweep)
    }

    pub fn ends(&self) -> [DVec2; 2] {
        [self.start, self.start + self.sweep]
            .map(|t| self.center + DVec2::from_angle(t) * self.radius)
    }
}

/// A filled area narrow enough to be a wall seen from above.
#[derive(Debug, Clone)]
pub(super) struct Filled {
    pub loops: Vec<Vec<DVec2>>,
    lo: DVec2,
    hi: DVec2,
}

impl Filled {
    fn new(loops: Vec<Vec<DVec2>>) -> Self {
        let inf = DVec2::splat(f64::INFINITY);
        let (lo, hi) = loops
            .iter()
            .flatten()
            .fold((inf, -inf), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
        Self { loops, lo, hi }
    }

    pub fn holds(&self, p: DVec2) -> bool {
        p.cmpge(self.lo).all()
            && p.cmple(self.hi).all()
            && self.loops.iter().filter(|l| inside(l, p)).count() % 2 == 1
    }
}

pub(super) fn inside(ring: &[DVec2], p: DVec2) -> bool {
    let mut within = false;
    for (i, &a) in ring.iter().enumerate() {
        let b = ring[(i + 1) % ring.len()];
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            within = !within;
        }
    }
    within
}

fn area(ring: &[DVec2]) -> f64 {
    let Some(&o) = ring.first() else { return 0.0 };
    (0..ring.len())
        .map(|i| 0.5 * (ring[i] - o).perp_dot(ring[(i + 1) % ring.len()] - o))
        .sum()
}

/// Things sorted into square cells, to find those near a place.
pub(super) struct Near {
    cell: f64,
    cells: HashMap<(i64, i64), Vec<u32>>,
    /// What covers so many cells that it is looked at every time.
    large: Vec<u32>,
}

/// Most cells that one thing is sorted into.
const MOST_CELLS: i64 = 4096;

impl Near {
    pub fn new(cell: f64) -> Self {
        Self {
            cell,
            cells: HashMap::new(),
            large: Vec::new(),
        }
    }

    fn cell_of(&self, p: DVec2) -> (i64, i64) {
        (
            (p.x / self.cell).floor() as i64,
            (p.y / self.cell).floor() as i64,
        )
    }

    /// The cells a rectangle lies in, and how many those are.
    fn over(&self, lo: DVec2, hi: DVec2) -> ([i64; 2], [i64; 2], i64) {
        let ((i0, j0), (i1, j1)) = (self.cell_of(lo), self.cell_of(hi));
        let size = |a: i64, b: i64| b.saturating_sub(a).saturating_add(1).max(0);
        (
            [i0, i1],
            [j0, j1],
            size(i0, i1).saturating_mul(size(j0, j1)),
        )
    }

    pub fn add_line(&mut self, id: u32, a: DVec2, b: DVec2) {
        let (a, b) = if a.x <= b.x { (a, b) } else { (b, a) };
        let (across, up, _) = self.over(a.min(b), a.max(b));
        let span = across[1]
            .saturating_sub(across[0])
            .saturating_add(up[1].saturating_sub(up[0]))
            .saturating_add(2);
        if span > MOST_CELLS {
            self.large.push(id);
            return;
        }
        let (first, last) = (across[0], across[1]);
        for i in first..=last {
            // The part of the line over this column of cells.
            let at = |x: f64| {
                if b.x > a.x {
                    a.y + (b.y - a.y) * ((x - a.x) / (b.x - a.x)).clamp(0.0, 1.0)
                } else {
                    a.y
                }
            };
            let ys = if first == last {
                [a.y, b.y]
            } else {
                [at(i as f64 * self.cell), at((i as f64 + 1.0) * self.cell)]
            };
            let rows = ys.map(|y| (y / self.cell).floor() as i64);
            for j in rows[0].min(rows[1])..=rows[0].max(rows[1]) {
                self.cells.entry((i, j)).or_default().push(id);
            }
        }
    }

    pub fn add_box(&mut self, id: u32, lo: DVec2, hi: DVec2) {
        let (across, up, count) = self.over(lo, hi);
        if count > MOST_CELLS {
            self.large.push(id);
            return;
        }
        for i in across[0]..=across[1] {
            for j in up[0]..=up[1] {
                self.cells.entry((i, j)).or_default().push(id);
            }
        }
    }

    /// Everything that may reach into a rectangle, in order.
    pub fn within(&self, lo: DVec2, hi: DVec2) -> Vec<u32> {
        let (across, up, count) = self.over(lo, hi);
        let mut out = self.large.clone();
        if count > self.cells.len() as i64 {
            let holds = |c: &(i64, i64)| {
                (across[0]..=across[1]).contains(&c.0) && (up[0]..=up[1]).contains(&c.1)
            };
            out.extend(
                self.cells
                    .iter()
                    .filter(|(c, _)| holds(c))
                    .flat_map(|(_, ids)| ids),
            );
        } else {
            for i in across[0]..=across[1] {
                for j in up[0]..=up[1] {
                    out.extend(self.cells.get(&(i, j)).into_iter().flatten());
                }
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }
}

/// Everything of a plan that says something about its walls, seen from a point near its middle so
/// that plans in survey coordinates keep their precision.
pub(super) struct Plan {
    pub origin: DVec2,
    pub lines: Vec<Line>,
    pub bows: Vec<Bow>,
    pub fills: Vec<Filled>,
    pub near_lines: Near,
    pub near_fills: Near,
    /// The layers whose lines were taken as walls, and how they came to be chosen.
    pub wall_layers: Vec<String>,
    pub chosen: Chosen,
    pub dashed: usize,
    pub round: usize,
    /// Filled triangles, two of which make a filled strip.
    triangles: Vec<([DVec2; 3], Hint)>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Chosen {
    Given,
    ByName,
    /// No layer is named like walls: all are looked at, but those named as something else.
    All,
}

/// How thick round walls with the radius of a door's swing are; the two lines of a leaf lie closer.
const ROUND_WALL: std::ops::RangeInclusive<f64> = 70.0..=600.0;
/// Most lines a plan may have.
const MOST_LINES: usize = 400_000;

/// Parts of names that mean a wall, anywhere in a word.
const WALLS: [&str; 19] = [
    "WALL",
    "WAND",
    "WAENDE",
    "WÄNDE",
    "MAUER",
    "PARED",
    "PAREDE",
    "PARET",
    "VEGG",
    "VÄGG",
    "VAEGG",
    "VÆG",
    "SEINÄ",
    "ŚCIAN",
    "SCIAN",
    "СТЕН",
    "ผนัง",
    "กำแพง",
    "PARTITION",
];
/// The same, only where a word starts with them.
const WALL_STARTS: [&str; 2] = ["MUR", "MUUR"];
/// What stands on a layer of walls that is no wall of this floor.
const NOT_WALLS: [&str; 14] = [
    "STEM", "FOOT", "FOUND", "TEXT", "IDEN", "DIM", "NOTE", "HEAD", "PAPER", "ELEV", "TAG", "SYMB",
    "RETAIN", "DEMO",
];
const FILLS: [&str; 5] = ["PATT", "HATCH", "SCHRAFF", "POCHE", "FILL"];
const DOORS: [&str; 10] = [
    "DOOR",
    "TUER",
    "TÜR",
    "PORTE",
    "PUERTA",
    "PORTA",
    "DEUR",
    "DÖRR",
    "ДВЕР",
    "ประตู",
];
const WINDOWS: [&str; 11] = [
    "WINDOW",
    "GLAZ",
    "GLASS",
    "FENSTER",
    "FENET",
    "FENÊT",
    "VENTAN",
    "JANELA",
    "FINEST",
    "ОКН",
    "หน้าต่าง",
];
/// Layers that are never walls, by how a word of their name starts.
const OTHERS: [&str; 50] = [
    "DIM",
    "COTE",
    "BEMASS",
    "TEXT",
    "ANNO",
    "NOTE",
    "TITLE",
    "GRID",
    "AXIS",
    "AXES",
    "ACHS",
    "FURN",
    "MOEB",
    "MÖB",
    "MOBIL",
    "EQP",
    "EQUIP",
    "STAIR",
    "STRS",
    "TREPP",
    "ESCAL",
    "PLUMB",
    "PFIX",
    "SANIT",
    "FIXT",
    "CASE",
    "ELEC",
    "LIGHT",
    "LITE",
    "HVAC",
    "PLANT",
    "TREE",
    "LANDS",
    "TOPO",
    "VIEWPORT",
    "VPORT",
    "DEFPOINTS",
    "HATCH",
    "PATT",
    "CEIL",
    "CLNG",
    "ROOF",
    "CAR",
    "PARK",
    "PROJECTION",
    "OVERHEAD",
    "HIDDEN",
    "NPLT",
    "LEVEL",
    "SECTION",
];

fn says(name: &str, words: &[&str]) -> bool {
    words.iter().any(|w| name.contains(w))
}

fn starts(name: &str, words: &[&str]) -> bool {
    name.split(|c: char| !c.is_alphanumeric())
        .any(|part| words.iter().any(|w| part.starts_with(w)))
}

/// A layer's own name in capitals, without that of the reference it came with.
fn own_name(name: &str) -> String {
    name.rsplit(['|', '$'])
        .next()
        .unwrap_or(name)
        .to_uppercase()
}

fn is_wall_name(name: &str) -> bool {
    says(name, &WALLS) || starts(name, &WALL_STARTS)
}

fn hint_of(name: &str) -> Hint {
    let name = own_name(name);
    let both = says(
        &name,
        &["OPENING", "OEFFNUNG", "ÖFFNUNG", "OUVERTURE", "ABERTURA"],
    );
    Hint {
        door: both || says(&name, &DOORS),
        window: both || says(&name, &WINDOWS),
    }
}

fn parts(layers: &[Layer], spec: &PlanSpec) -> (Vec<Part>, Chosen) {
    let skipped = |l: &Layer| spec.skip_layers.iter().any(|p| matches_name(p, &l.name));
    let given = |l: &Layer| spec.wall_layers.iter().any(|p| matches_name(p, &l.name));
    let named = |l: &Layer| {
        let name = own_name(&l.name);
        (is_wall_name(&name) && !starts(&name, &NOT_WALLS)).then(|| {
            if starts(&name, &FILLS) {
                Part::Fills
            } else {
                Part::Walls
            }
        })
    };
    let chosen = if !spec.wall_layers.is_empty() {
        Chosen::Given
    } else if layers
        .iter()
        .any(|l| !skipped(l) && named(l) == Some(Part::Walls))
    {
        Chosen::ByName
    } else {
        Chosen::All
    };
    let part = |l: &Layer| match chosen {
        _ if skipped(l) => Part::Nothing,
        Chosen::Given => {
            if given(l) {
                Part::Walls
            } else {
                Part::Signs
            }
        }
        Chosen::ByName => named(l).unwrap_or(Part::Signs),
        Chosen::All => {
            let (name, hint) = (own_name(&l.name), hint_of(&l.name));
            if starts(&name, &OTHERS) || hint.door || hint.window {
                Part::Signs
            } else {
                Part::Walls
            }
        }
    };
    (layers.iter().map(part).collect(), chosen)
}

/// Whether two numbers are nearly the same.
fn alike(a: f64, b: f64, share: f64) -> bool {
    (a - b).abs() <= share * a.abs().max(b.abs())
}

impl Plan {
    pub fn gather(drawing: Option<&Drawing>, curves: &[Polyline], spec: &PlanSpec) -> Result<Self> {
        let nothing = Drawing::default();
        let drawing = drawing.unwrap_or(&nothing);
        let (flat, origins) = drawing.flat_with_origins(&|_| false, Some(0.1));
        let (parts, chosen) = parts(&flat.layers, spec);
        let mut plan = Self {
            origin: DVec2::ZERO,
            lines: Vec::new(),
            bows: Vec::new(),
            fills: Vec::new(),
            near_lines: Near::new(1.0),
            near_fills: Near::new(1.0),
            wall_layers: Vec::new(),
            chosen,
            dashed: 0,
            round: 0,
            triangles: Vec::new(),
        };
        // Blocks that are a door or a window, by their names or those of what they are in.
        let mut blocks: Vec<Hint> = Vec::with_capacity(origins.placed.len());
        for p in &origins.placed {
            let own = hint_of(&p.insert.block.name);
            let outer = p
                .inside
                .and_then(|i| blocks.get(i))
                .copied()
                .unwrap_or_default();
            blocks.push(Hint {
                door: own.door || outer.door,
                window: own.window || outer.window,
            });
        }
        let hints: Vec<Hint> = flat.layers.iter().map(|l| hint_of(&l.name)).collect();
        let mut used = vec![false; flat.layers.len()];
        for (i, e) in flat.entities.iter().enumerate() {
            let part = parts[e.layer];
            if part == Part::Nothing {
                continue;
            }
            let block = origins
                .of
                .get(i)
                .and_then(|o| o.1)
                .and_then(|b| blocks.get(b))
                .copied()
                .unwrap_or_default();
            let hint = Hint {
                door: hints[e.layer].door || block.door,
                window: hints[e.layer].window || block.window,
            };
            let linetype = e.pen.linetype.unwrap_or(flat.layers[e.layer].linetype);
            let dashed = linetype.pattern().iter().any(|d| *d < 0.0);
            // What a block for a door or window draws is no wall, whatever layer it is on.
            let wall = part == Part::Walls && !block.door && !block.window;
            if wall
                && dashed
                && !matches!(e.shape, Shape::Fill(_) | Shape::Hatch(_) | Shape::Solid(_))
            {
                plan.dashed += 1;
            }
            let before = (
                plan.lines.len(),
                plan.bows.len(),
                plan.fills.len(),
                plan.triangles.len(),
            );
            let fills = (wall || part == Part::Fills) && !block.door && !block.window;
            plan.add(&e.shape, wall && !dashed, fills, hint, spec);
            let grown = plan.lines[before.0..].iter().any(|l| l.wall)
                || plan.bows[before.1..].iter().any(|b| b.wall)
                || plan.fills.len() > before.2
                || plan.triangles.len() > before.3;
            used[e.layer] |= grown;
            if plan.lines.len() + plan.bows.len() + plan.triangles.len() > MOST_LINES {
                return Err(CoreError::InvalidParameter(format!(
                    "the plan has more than {MOST_LINES} lines; choose the layers with the walls in `wall_layers`, or read fewer layers with `import_dxf`"
                )));
            }
        }
        plan.wall_layers = flat
            .layers
            .iter()
            .zip(&used)
            .filter(|(_, u)| **u)
            .map(|(l, _)| l.name.clone())
            .collect();
        for c in curves {
            let path = Path {
                vertices: c.points().iter().map(|p| (p.truncate(), 0.0)).collect(),
                closed: c.is_closed(),
            };
            plan.add_path(&path, true, Hint::default());
            if plan.lines.len() + plan.bows.len() > MOST_LINES {
                return Err(CoreError::InvalidParameter(format!(
                    "the plan has more than {MOST_LINES} lines; choose the layers with the walls in `wall_layers`, or read fewer layers with `import_dxf`"
                )));
            }
        }
        plan.settle(&spec.area);
        Ok(plan)
    }

    fn line(&mut self, a: DVec2, b: DVec2, wall: bool, hint: Hint) {
        let d2 = a.distance_squared(b);
        if a.is_finite() && b.is_finite() && d2.is_finite() && d2 > 1e-6 {
            self.lines.push(Line { a, b, wall, hint });
        }
    }

    fn bow(&mut self, center: DVec2, radius: f64, start: f64, sweep: f64, wall: bool, hint: Hint) {
        if center.is_finite()
            && radius.is_finite()
            && start.is_finite()
            && sweep.is_finite()
            && radius > 1.0
            && sweep.abs() > 1e-6
        {
            let (start, sweep) = if sweep < 0.0 {
                (start + sweep, -sweep)
            } else {
                (start, sweep)
            };
            self.bows.push(Bow {
                center,
                radius,
                start,
                sweep: sweep.min(TAU),
                wall,
                hint,
            });
        }
    }

    fn add_path(&mut self, path: &Path, wall: bool, hint: Hint) {
        for (a, b, bulge) in path.segments() {
            if bulge.abs() < 1e-6 {
                self.line(a, b, wall, hint);
            } else if a != b {
                let sweep = 4.0 * bulge.atan();
                let half = 0.5 * a.distance(b);
                let center = 0.5 * (a + b)
                    + (b - a).perp().normalize_or_zero()
                        * (half * (1.0 - bulge * bulge) / (2.0 * bulge));
                self.bow(
                    center,
                    center.distance(a),
                    (a - center).to_angle(),
                    sweep,
                    wall,
                    hint,
                );
            }
        }
        self.add_chords(path, hint);
    }

    /// Runs of short even pieces that turn evenly are arcs that some program cut into chords.
    fn add_chords(&mut self, path: &Path, hint: Hint) {
        let pieces: Vec<(DVec2, DVec2)> = path
            .segments()
            .filter(|s| s.2 == 0.0 && s.0 != s.1)
            .map(|s| (s.0, s.1))
            .collect();
        let turn =
            |i: usize| (pieces[i].1 - pieces[i].0).angle_to(pieces[i + 1].1 - pieces[i + 1].0);
        let goes_on = |i: usize| {
            let (a, b) = (
                pieces[i].0.distance(pieces[i].1),
                pieces[i + 1].0.distance(pieces[i + 1].1),
            );
            pieces[i].1.distance(pieces[i + 1].0) < 1e-3
                && alike(a, b, 0.05)
                && (0.01..0.45).contains(&turn(i).abs())
        };
        let mut i = 0;
        while i + 1 < pieces.len() {
            let first = i;
            while i + 1 < pieces.len() && goes_on(i) && alike(turn(first), turn(i), 0.1) {
                i += 1;
            }
            if i - first >= 3 {
                let turned: f64 = (first..i).map(turn).sum();
                let sweep = turned * (i - first + 1) as f64 / (i - first) as f64;
                let (a, b) = (pieces[first].0, pieces[i].1);
                let half = 0.5 * a.distance(b);
                if sweep.abs() < 3.0 && half > 1.0 {
                    let center = 0.5 * (a + b)
                        + (b - a).perp().normalize_or_zero() * (half / (0.5 * sweep).tan());
                    self.bow(
                        center,
                        center.distance(a),
                        (a - center).to_angle(),
                        sweep,
                        false,
                        hint,
                    );
                }
            }
            i = i.max(first + 1);
        }
    }

    /// The outlines of a filled area, when it is as narrow as a wall. Sides that two of its loops
    /// share are inside it.
    fn add_fill(&mut self, loops: Vec<Vec<DVec2>>, wall: bool, hint: Hint, spec: &PlanSpec) {
        let loops: Vec<Vec<DVec2>> = loops
            .into_iter()
            .filter(|l| l.len() > 2 && l.iter().all(|p| p.is_finite()))
            .collect();
        if loops.is_empty() || loops.len() > 5000 {
            return;
        }
        let around: f64 = loops
            .iter()
            .map(|l| {
                (0..l.len())
                    .map(|i| l[i].distance(l[(i + 1) % l.len()]))
                    .sum::<f64>()
            })
            .sum();
        // Holes lie in an odd number of other loops.
        let signed = |(i, l): (usize, &Vec<DVec2>)| {
            let depth = if loops.len() > 400 {
                0
            } else {
                loops
                    .iter()
                    .enumerate()
                    .filter(|(j, o)| *j != i && inside(o, l[0]))
                    .count()
            };
            area(l).abs() * if depth % 2 == 1 { -1.0 } else { 1.0 }
        };
        let filled: f64 = loops.iter().enumerate().map(signed).sum();
        if !filled.is_finite()
            || !around.is_finite()
            || filled <= 0.0
            || 2.0 * filled / around > spec.max_thickness
            || filled < 400.0
        {
            return;
        }
        let key = |p: DVec2| ((p.x * 100.0).round() as i64, (p.y * 100.0).round() as i64);
        let mut sides: BTreeMap<[(i64, i64); 2], (usize, DVec2, DVec2)> = BTreeMap::new();
        for l in &loops {
            for i in 0..l.len() {
                let (a, b) = (l[i], l[(i + 1) % l.len()]);
                let k = [key(a).min(key(b)), key(a).max(key(b))];
                sides.entry(k).or_insert((0, a, b)).0 += 1;
            }
        }
        for (_, a, b) in sides.into_values().filter(|s| s.0 % 2 == 1) {
            self.line(a, b, wall, hint);
        }
        self.fills.push(Filled::new(loops));
    }

    fn add(&mut self, shape: &Shape, wall: bool, fills: bool, hint: Hint, spec: &PlanSpec) {
        match shape {
            Shape::Line(a, b) => self.line(*a, *b, wall, hint),
            Shape::Path(p) => match p.as_circle() {
                Some(_) => self.round += usize::from(wall),
                None => self.add_path(p, wall, hint),
            },
            Shape::Circle { .. } => self.round += usize::from(wall),
            Shape::Arc {
                center,
                radius,
                start,
                end,
            } => {
                let sweep = (end - start).rem_euclid(TAU);
                self.bow(*center, *radius, *start, sweep, wall, hint);
            }
            Shape::Ellipse {
                center,
                major,
                ratio,
                start,
                end,
            } => {
                let at = |t: f64| *center + *major * t.cos() + major.perp() * *ratio * t.sin();
                if (ratio - 1.0).abs() < 0.02 {
                    let turned = major.to_angle();
                    self.bow(
                        *center,
                        major.length(),
                        start + turned,
                        end - start,
                        wall,
                        hint,
                    );
                } else {
                    // A block stretched to a door's width: its ends still say where hinge and leaf are.
                    let (a, b) = (at(*start) - *center, at(*end) - *center);
                    self.bow(
                        *center,
                        0.5 * (a.length() + b.length()),
                        a.to_angle(),
                        a.angle_to(b),
                        false,
                        hint,
                    );
                    let n = 16;
                    let step = (end - start) / n as f64;
                    (0..n).for_each(|k| {
                        self.line(
                            at(start + step * k as f64),
                            at(start + step * (k + 1) as f64),
                            wall,
                            hint,
                        )
                    });
                }
            }
            Shape::Curve(c) => {
                let path = Path {
                    vertices: c.points().iter().map(|p| (p.truncate(), 0.0)).collect(),
                    closed: c.is_closed(),
                };
                self.add_path(&path, wall, hint);
            }
            Shape::Wide(w) => {
                let mut loops = Vec::new();
                for part in w.parts() {
                    match part {
                        Shape::Fill(f) => loops.extend(f.loops.iter().map(|l| l.flatten(1.0))),
                        other => self.add(&other, wall, fills, hint, spec),
                    }
                }
                if fills {
                    self.add_fill(loops, wall, hint, spec);
                }
            }
            Shape::Hatch(loops) if fills => self.add_fill(
                loops.iter().map(|l| l.flatten(1.0)).collect(),
                true,
                hint,
                spec,
            ),
            Shape::Fill(f) if fills => self.add_fill(
                f.loops.iter().map(|l| l.flatten(1.0)).collect(),
                true,
                hint,
                spec,
            ),
            Shape::Solid(p) if fills => self.triangles.push((*p, hint)),
            _ => {}
        }
    }

    /// Triangles side by side make a filled strip: sides that two of them share are inside it.
    fn add_triangles(&mut self) {
        let key = |p: DVec2| ((p.x * 100.0).round() as i64, (p.y * 100.0).round() as i64);
        let mut sides: BTreeMap<_, (usize, DVec2, DVec2, Hint)> = BTreeMap::new();
        for (t, hint) in std::mem::take(&mut self.triangles) {
            let a = area(&t).abs();
            if !t.iter().all(|p| p.is_finite()) || !a.is_finite() || a < 400.0 {
                continue;
            }
            for i in 0..3 {
                let (a, b) = (t[i], t[(i + 1) % 3]);
                sides
                    .entry((key(a).min(key(b)), key(a).max(key(b))))
                    .or_insert((0, a, b, hint))
                    .0 += 1;
            }
            self.fills.push(Filled::new(vec![t.to_vec()]));
        }
        for (_, a, b, hint) in sides.into_values().filter(|s| s.0 == 1) {
            self.line(a, b, true, hint);
        }
    }

    /// Move everything to the origin and sort it into cells. Only what has its middle in `area` stays,
    /// if there is one.
    fn settle(&mut self, area: &[DVec2]) {
        self.add_triangles();
        if area.len() > 2 {
            self.lines.retain(|l| inside(area, 0.5 * (l.a + l.b)));
            self.bows.retain(|b| {
                inside(
                    area,
                    b.center + b.radius * DVec2::from_angle(b.start + 0.5 * b.sweep),
                )
            });
            self.fills.retain(|f| inside(area, 0.5 * (f.lo + f.hi)));
        }
        let key = |p: DVec2| ((p.x * 100.0).round() as i64, (p.y * 100.0).round() as i64);
        let mut seen = HashSet::new();
        self.lines.retain(|l| {
            let (a, b) = (key(l.a), key(l.b));
            seen.insert((a.min(b), a.max(b), l.wall, l.hint.door, l.hint.window))
        });
        let inf = DVec2::splat(f64::INFINITY);
        let ends = self
            .lines
            .iter()
            .flat_map(|l| [l.a, l.b])
            .chain(self.bows.iter().map(|b| b.center));
        let (lo, hi) = ends.fold((inf, -inf), |(lo, hi), p| (lo.min(p), hi.max(p)));
        if !lo.is_finite() || !hi.is_finite() {
            return;
        }
        let o = (0.5 * lo + 0.5 * hi).round();
        if !o.is_finite() {
            return;
        }
        self.origin = o;
        for l in &mut self.lines {
            (l.a, l.b) = (l.a - o, l.b - o);
        }
        self.bows.iter_mut().for_each(|b| b.center -= o);
        let span = (hi - lo).max_element();
        let cell = if span.is_finite() {
            (span / 2000.0).max(500.0)
        } else {
            500.0
        };
        self.near_lines = Near::new(cell);
        for (i, l) in self.lines.iter().enumerate() {
            self.near_lines.add_line(i as u32, l.a, l.b);
        }
        self.find_leaves();
        self.near_fills = Near::new(4.0 * cell);
        for (i, f) in self.fills.iter_mut().enumerate() {
            f.loops.iter_mut().flatten().for_each(|p| *p -= o);
            (f.lo, f.hi) = (f.lo - o, f.hi - o);
            self.near_fills.add_box(i as u32, f.lo, f.hi);
        }
    }

    /// How far the lines that can be walls reach.
    pub fn extent(&self) -> f64 {
        let inf = DVec2::splat(f64::INFINITY);
        let ends = self
            .lines
            .iter()
            .filter(|l| l.wall)
            .flat_map(|l| [l.a, l.b]);
        let (lo, hi) = ends.fold((inf, -inf), |(lo, hi), p| (lo.min(p), hi.max(p)));
        if lo.is_finite() && hi.is_finite() {
            (hi - lo).max_element()
        } else {
            0.0
        }
    }

    /// Lines that are the leaf of a door, between its hinge and an end of its arc, are no walls,
    /// whatever layer they are on.
    fn find_leaves(&mut self) {
        let mut leaves = Vec::new();
        // Arcs on wall layers by centre: two of them a wall's thickness apart are a round wall.
        let cell = |p: DVec2| (p.x.div_euclid(10.0) as i64, p.y.div_euclid(10.0) as i64);
        let mut round: HashMap<(i64, i64), Vec<(DVec2, f64)>> = HashMap::new();
        for b in self.bows.iter().filter(|b| b.wall) {
            round
                .entry(cell(b.center))
                .or_default()
                .push((b.center, b.radius));
        }
        let is_round_wall = |b: &Bow| {
            let (i, j) = cell(b.center);
            b.wall
                && (-1..=1)
                    .flat_map(|x| (-1..=1).map(move |y| (x, y)))
                    .filter_map(|(x, y)| round.get(&(i.saturating_add(x), j.saturating_add(y))))
                    .flatten()
                    .any(|(center, radius)| {
                        center.distance(b.center) <= 10.0
                            && ROUND_WALL.contains(&(radius - b.radius).abs())
                    })
        };
        let could_hang = |b: &&Bow| b.could_be_door() && !is_round_wall(b);
        for b in self.bows.iter().filter(could_hang) {
            for end in b.ends() {
                let way = (end - b.center) / b.radius;
                let (lo, hi) = (b.center.min(end) - OFF_LEAF, b.center.max(end) + OFF_LEAF);
                let on = |p: DVec2| {
                    let d = p - b.center;
                    way.perp_dot(d).abs() <= OFF_LEAF
                        && (-OFF_LEAF..=b.radius + OFF_LEAF).contains(&d.dot(way))
                };
                let is_leaf = |i: &u32| {
                    let l = &self.lines[*i as usize];
                    l.wall && l.a.distance(l.b) >= 0.5 * b.radius && on(l.a) && on(l.b)
                };
                leaves.extend(self.near_lines.within(lo, hi).into_iter().filter(is_leaf));
            }
        }
        for i in leaves {
            let l = &mut self.lines[i as usize];
            (l.wall, l.hint.door) = (false, true);
        }
    }

    pub fn is_filled(&self, p: DVec2) -> bool {
        !self.fills.is_empty()
            && self
                .near_fills
                .within(p, p)
                .into_iter()
                .any(|i| self.fills[i as usize].holds(p))
    }
}
