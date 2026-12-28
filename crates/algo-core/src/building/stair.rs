//! Stairs: straight flights of equal steps from one floor to the next, with a landing where they
//! turn or rest. Each flight is one solid with steps on top and a sloping underside.
//!
//! A [`Stair`] keeps what the designer gave; [`Stair::body`] works out flights, landings and the
//! hole the floor above needs, and the mesh and the IFC file are both made from that.

use std::fmt;

use glam::{DVec2, DVec3};

use super::{Building, Material, invalid, part_error};
use crate::error::{CoreError, Result};
use crate::ring_fill::fill_ring;

/// Lengths closer than this, in metres, are the same.
const SAME_M: f64 = 1e-3;
/// Most risers in one stair; more is a slip in a unit.
const MAX_RISERS: usize = 1000;

/// How a stair runs, turning left or right as someone walking up does.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum StairShape {
    /// One flight.
    Straight,
    /// Two flights in one line with a landing between them.
    StraightLanding,
    QuarterLeft,
    QuarterRight,
    HalfLeft,
    HalfRight,
}

impl StairShape {
    pub const ALL: [Self; 6] =
        [Self::Straight, Self::StraightLanding, Self::QuarterLeft, Self::QuarterRight, Self::HalfLeft, Self::HalfRight];

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Straight => "straight",
            Self::StraightLanding => "straight_landing",
            Self::QuarterLeft => "quarter_left",
            Self::QuarterRight => "quarter_right",
            Self::HalfLeft => "half_left",
            Self::HalfRight => "half_right",
        }
    }

    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|k| k.as_str().eq_ignore_ascii_case(name.trim()))
    }

    pub fn has_landing(self) -> bool {
        self != Self::Straight
    }

    /// 1 when it turns left, -1 when it turns right.
    fn side(self) -> f64 {
        if matches!(self, Self::QuarterRight | Self::HalfRight) { -1.0 } else { 1.0 }
    }
}

impl fmt::Display for StairShape {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Stair {
    /// Middle of the lowest riser's foot, on the lower floor, in the building's units.
    pub foot: DVec3,
    /// The way the first flight climbs; only its level part counts.
    pub direction: DVec3,
    /// From floor to floor, in the building's units.
    pub height: f64,
    pub shape: StairShape,
    /// Steps up from floor to floor, the ones onto the landing and the upper floor included.
    pub risers: usize,
    /// How many of them come before the landing, the one onto it included.
    pub first_risers: usize,
    pub width_mm: f64,
    /// Depth of a tread from riser to riser.
    pub going_mm: f64,
    /// Length of the landing along the first flight; as long as the stair is wide at a quarter
    /// turn, whatever is given here.
    pub landing_mm: f64,
    /// Room between the flights of a half turn.
    pub gap_mm: f64,
    /// Thickness under the steps, square to the slope, and of the landing.
    pub thickness_mm: f64,
    /// Thickness of the floor it leads to, which the last flight reaches under.
    pub floor_thickness_mm: f64,
    pub material: Material,
    pub load_bearing: bool,
    pub external: bool,
    pub name: Option<String>,
    pub key: String,
}

/// One flight, in metres in the stair's axes: x the way the first flight climbs, y to its left,
/// z up from the lower floor.
#[derive(Debug, Clone, PartialEq)]
pub struct FlightBody {
    /// Middle of its lowest riser's foot.
    pub foot: DVec3,
    /// The way it climbs.
    pub along: DVec2,
    /// Its side, counter-clockwise: distance climbed along, and height above its foot.
    pub outline: Vec<DVec2>,
    pub width: f64,
    pub risers: usize,
    /// Rise and going of a step.
    pub step: [f64; 2],
}

impl FlightBody {
    pub fn treads(&self) -> usize {
        self.risers - 1
    }

    /// Length seen from above, from the first riser to the last.
    pub fn run(&self) -> f64 {
        self.treads() as f64 * self.step[1]
    }

    pub fn volume(&self) -> f64 {
        super::slab::area(&self.outline) * self.width
    }

    /// To its left, seen from above.
    pub fn left(&self) -> DVec2 {
        self.along.perp()
    }

    /// Where it arrives, on the landing or floor.
    fn end(&self) -> DVec3 {
        self.foot + (self.along * self.run()).extend(self.risers as f64 * self.step[0])
    }

    /// Corners of the strip it covers seen from above, counter-clockwise from its right foot.
    fn strip(&self) -> [DVec2; 4] {
        let (foot, end, side) = (self.foot.truncate(), self.end().truncate(), self.left() * (0.5 * self.width));
        [foot - side, end - side, end + side, foot + side]
    }
}

/// A landing, level and square to the first flight, in metres in the stair's axes.
#[derive(Debug, Clone, PartialEq)]
pub struct LandingBody {
    /// The corner of its underside where x and y are least.
    pub corner: DVec3,
    /// Along x and y.
    pub size: DVec2,
    pub thickness: f64,
}

/// The solids of a stair, in metres in its own axes (see [`FlightBody`]).
#[derive(Debug, Clone, PartialEq)]
pub struct StairBody {
    pub flights: Vec<FlightBody>,
    pub landings: Vec<LandingBody>,
    /// The stair seen from above, counter-clockwise: the hole it needs in the floor it leads to.
    pub plan: Vec<DVec2>,
    /// The middle of the last riser's top, on the upper floor.
    pub arrival: DVec3,
}

impl StairBody {
    pub fn volume(&self) -> f64 {
        let landings = self.landings.iter().map(|l| l.size.x * l.size.y * l.thickness);
        self.flights.iter().map(FlightBody::volume).chain(landings).sum()
    }

    /// Every part's closed mesh in the stair's axes.
    #[allow(clippy::type_complexity)]
    pub(super) fn meshes(&self) -> Result<Vec<(Vec<DVec3>, Vec<[u32; 3]>)>> {
        let mut out = Vec::new();
        for f in &self.flights {
            let right = -f.left() * (0.5 * f.width);
            // Seen from its right side: along the flight and up, swept to the left.
            let at = |p: &DVec2, side: DVec2| f.foot + (f.along * p.x + side).extend(p.y);
            out.push(swept(&f.outline, |p| [at(p, right), at(p, -right)])?);
        }
        for l in &self.landings {
            let ring = [DVec2::ZERO, DVec2::new(l.size.x, 0.0), l.size, DVec2::new(0.0, l.size.y)];
            // Swept down from its top, the outline goes round the other way.
            out.push(swept(&ring, |p| {
                let foot = l.corner + p.extend(0.0);
                [foot + DVec3::Z * l.thickness, foot]
            })?);
        }
        Ok(out)
    }
}

/// The closed mesh between the front of an outline, seen counter-clockwise from outside, and its
/// back.
fn swept(ring: &[DVec2], ends: impl Fn(&DVec2) -> [DVec3; 2]) -> Result<(Vec<DVec3>, Vec<[u32; 3]>)> {
    let caps = fill_ring(ring).ok_or_else(|| invalid("a stair could not be meshed"))?;
    let n = ring.len() as u32;
    let sides: Vec<[DVec3; 2]> = ring.iter().map(ends).collect();
    let vertices = sides.iter().map(|s| s[0]).chain(sides.iter().map(|s| s[1])).collect();
    let mut faces = Vec::new();
    for [i, j, k] in caps {
        faces.push([i, j, k]);
        faces.push([n + i, n + k, n + j]);
    }
    for i in 0..n {
        let j = (i + 1) % n;
        faces.push([j, i, n + i]);
        faces.push([j, n + i, n + j]);
    }
    Ok((vertices, faces))
}

/// The side of a flight of `n` risers `rise` high and `going` deep, counter-clockwise, from the
/// foot of its first riser. It starts at the height `base` (0 on a floor, a landing's underside
/// below that) and ends under a slab `floor` thick whose top is one riser above its last tread.
fn flight_side(n: usize, [rise, going]: [f64; 2], thickness: f64, base: f64, floor: f64) -> Vec<DVec2> {
    let mut side = vec![DVec2::new(0.0, base)];
    for i in 0..n - 1 {
        side.push(DVec2::new(i as f64 * going, (i + 1) as f64 * rise));
        side.push(DVec2::new((i + 1) as f64 * going, (i + 1) as f64 * rise));
    }
    let end = DVec2::new((n - 1) as f64 * going, (n - 1) as f64 * rise);
    // The underside runs along the inner corners of the steps, `thickness` square to them away.
    let below = thickness * rise.hypot(going) / going;
    let across = |z: f64| (z + below) * going / rise;
    let slab = n as f64 * rise - floor;
    let mut foot = across(base);
    if slab > end.y - below && slab > base {
        // Up or down to the slab's underside, along it, then down the slope.
        side.extend([DVec2::new(end.x, slab), DVec2::new(across(slab), slab)]);
    } else {
        side.push(DVec2::new(end.x, (end.y - below).max(base)));
        foot = foot.min(end.x);
    }
    side.push(DVec2::new(foot, base));
    let mut out: Vec<DVec2> = Vec::new();
    for p in side {
        if out.last().is_none_or(|q| q.distance(p) > 1e-6) {
            out.push(p);
        }
    }
    while out.len() > 1 && out[0].distance(out[out.len() - 1]) <= 1e-6 {
        out.pop();
    }
    out.reverse();
    out
}

impl Stair {
    /// The fewest equal risers for a height, none higher than `most` (both in one unit).
    pub fn risers_for(height: f64, most: f64) -> usize {
        // A height of 18 x 0.175 needs 18 risers, not 19 for a rounding error.
        (height / most - 1e-9).ceil().clamp(1.0, 1e6) as usize
    }

    /// Its x axis: the level direction the first flight climbs in, then the one to its left.
    pub fn axes(&self) -> [DVec3; 2] {
        let along = DVec3::new(self.direction.x, self.direction.y, 0.0).normalize_or(DVec3::X);
        [along, DVec3::new(-along.y, along.x, 0.0)]
    }

    fn check(&self, unit_m: f64) -> Result<()> {
        if !self.foot.is_finite() || !self.direction.is_finite() {
            return Err(CoreError::NonFiniteCoordinate { context: "stair" });
        }
        if self.direction.truncate().length() < 1e-9 {
            return Err(invalid("the direction must have a level part: it is the way the stair climbs, seen from above"));
        }
        let sizes = [
            ("height", self.height * unit_m),
            ("width", self.width_mm * 1e-3),
            ("going", self.going_mm * 1e-3),
            ("thickness", self.thickness_mm * 1e-3),
            ("floor's thickness", self.floor_thickness_mm * 1e-3),
        ];
        let landing = [("landing's length", self.landing_mm * 1e-3)];
        for (what, v) in sizes.iter().chain(landing.iter().filter(|_| self.shape.has_landing())) {
            if !(v.is_finite() && *v >= SAME_M) {
                return Err(invalid(format!("the {what} must be at least 1 mm, got {} mm", v * 1e3)));
            }
        }
        if !(self.gap_mm.is_finite() && self.gap_mm >= 0.0) {
            return Err(invalid(format!("the gap between the flights must be 0 or more, got {} mm", self.gap_mm)));
        }
        if self.risers > MAX_RISERS {
            return Err(invalid(format!("{} risers are too many (at most {MAX_RISERS}); check the height and `model_unit_m`", self.risers)));
        }
        let (fewest, last) = if self.shape.has_landing() { (4, self.risers.saturating_sub(self.first_risers)) } else { (2, 2) };
        if self.risers < fewest {
            return Err(invalid(format!("a {} stair needs at least {fewest} risers, got {}", self.shape, self.risers)));
        }
        if self.shape.has_landing() && (self.first_risers < 2 || last < 2) {
            return Err(invalid(format!(
                "each flight needs at least 2 risers, but {} of the {} come before the landing",
                self.first_risers, self.risers
            )));
        }
        Ok(())
    }

    pub fn body(&self, unit_m: f64) -> Result<StairBody> {
        self.check(unit_m)?;
        let step = [self.height * unit_m / self.risers as f64, self.going_mm * 1e-3];
        let [width, thickness, floor] = [self.width_mm, self.thickness_mm, self.floor_thickness_mm].map(|v| v * 1e-3);
        let flight = |foot: DVec3, along: DVec2, risers: usize, base: f64, floor: f64| FlightBody {
            foot,
            along,
            outline: flight_side(risers, step, thickness, base, floor),
            width,
            risers,
            step,
        };
        if !self.shape.has_landing() {
            let f = flight(DVec3::ZERO, DVec2::X, self.risers, 0.0, floor);
            let (plan, arrival) = (f.strip().to_vec(), f.end());
            return Ok(StairBody { flights: vec![f], landings: Vec::new(), plan, arrival });
        }

        let first = flight(DVec3::ZERO, DVec2::X, self.first_risers, 0.0, thickness);
        let end = first.end();
        let side = self.shape.side();
        let quarter = matches!(self.shape, StairShape::QuarterLeft | StairShape::QuarterRight);
        let length = if quarter { width } else { self.landing_mm * 1e-3 };
        let reach = first.outline.iter().map(|p| p.x).fold(0.0, f64::max) - first.run();
        if reach > length + 1e-9 {
            return Err(invalid(format!(
                "the first flight reaches {:.0} mm under the landing, which is only {:.0} mm long; make the landing longer or the stair thinner",
                reach * 1e3, length * 1e3
            )));
        }
        let gap = self.gap_mm * 1e-3;
        // The landing across the first flight, and where the second one starts.
        let half = 0.5 * width;
        let (across, foot, along) = match self.shape {
            StairShape::HalfLeft | StairShape::HalfRight => {
                let far = side * (half + gap + width);
                let foot = DVec2::new(end.x, side * (width + gap));
                ([(-side * half).min(far), (-side * half).max(far)], foot, -DVec2::X)
            }
            StairShape::QuarterLeft | StairShape::QuarterRight => {
                ([-half, half], DVec2::new(end.x + half, side * half), DVec2::Y * side)
            }
            _ => ([-half, half], DVec2::new(end.x + length, 0.0), DVec2::X),
        };
        let landing = LandingBody {
            corner: DVec3::new(end.x, across[0], end.z - thickness),
            size: DVec2::new(length, across[1] - across[0]),
            thickness,
        };
        let second = flight(foot.extend(end.z), along, self.risers - self.first_risers, -thickness, floor);
        let arrival = second.end();
        let x = [end.x, end.x + length];
        let reached = arrival.truncate();
        let plan: Vec<[f64; 2]> = match self.shape {
            // Drawn for a turn to the left; the other side is its mirror image.
            StairShape::HalfLeft | StairShape::HalfRight => {
                let far = half + gap + width;
                // The gap goes with the longer flight.
                let step_at = if reached.x < 0.0 { half } else { half + gap };
                vec![[0.0, -half], [x[1], -half], [x[1], far], [reached.x, far], [reached.x, step_at], [0.0, step_at]]
            }
            StairShape::QuarterLeft | StairShape::QuarterRight => {
                let up = reached.y * side;
                vec![[0.0, -half], [x[1], -half], [x[1], up], [x[0], up], [x[0], half], [0.0, half]]
            }
            _ => vec![[0.0, -half], [reached.x, -half], [reached.x, half], [0.0, half]],
        };
        let mut plan: Vec<DVec2> = plan.into_iter().map(|[x, y]| DVec2::new(x, y * side)).collect();
        // Flights of one length leave no corner between them.
        let n = plan.len();
        plan = (0..n)
            .filter(|&i| {
                let (a, b, c) = (plan[(i + n - 1) % n], plan[i], plan[(i + 1) % n]);
                a.distance(b) > SAME_M && (b - a).perp_dot(c - a).abs() > 1e-9
            })
            .map(|i| plan[i])
            .collect();
        if side < 0.0 {
            plan.reverse();
        }
        Ok(StairBody { flights: vec![first, second], landings: vec![landing], plan, arrival })
    }

    /// Bring points in the stair's axes (metres) to the building's units and place.
    pub fn place(&self, p: DVec3, unit_m: f64) -> DVec3 {
        let [along, left] = self.axes();
        self.foot + (along * p.x + left * p.y + DVec3::Z * p.z) / unit_m
    }
}

impl Building {
    pub fn stair_bodies(&self) -> Result<Vec<StairBody>> {
        let named = |(i, s): (usize, &Stair)| s.body(self.unit_m).map_err(|e| part_error("stair", i, s.name.as_deref(), e));
        self.stairs.iter().enumerate().map(named).collect()
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::building::MaterialKind;
    use crate::building::slab::{apart, area, inside};

    pub(crate) fn stair(shape: StairShape, risers: usize, first_risers: usize) -> Stair {
        Stair {
            foot: DVec3::new(1.0, 2.0, 0.0),
            direction: DVec3::X,
            height: 3.2,
            shape,
            risers,
            first_risers,
            width_mm: 1000.0,
            going_mm: 270.0,
            landing_mm: 1100.0,
            gap_mm: 100.0,
            thickness_mm: 150.0,
            floor_thickness_mm: 200.0,
            material: Material { name: "Concrete".into(), kind: MaterialKind::Concrete, density_kg_m3: 2400.0, e_modulus_pa: None, yield_pa: None },
            load_bearing: true,
            external: false,
            name: None,
            key: "0".into(),
        }
    }

    fn volume(vertices: &[DVec3], faces: &[[u32; 3]]) -> f64 {
        faces.iter().map(|t| t.map(|i| vertices[i as usize])).map(|[a, b, c]| a.dot(b.cross(c)) / 6.0).sum()
    }

    #[test]
    fn risers_are_as_many_as_the_height_needs() {
        assert_eq!([(3.2, 0.18), (3.15, 0.175), (0.18 * 3.0, 0.18), (0.1, 0.18)].map(|(h, r)| Stair::risers_for(h, r)), [18, 18, 3, 1]);
    }

    #[test]
    fn every_shape_arrives_at_the_floor_above() {
        for (shape, n, first, arrival, box_area) in [
            (StairShape::Straight, 18, 0, [4.59, 0.0], 4.59),
            (StairShape::StraightLanding, 18, 9, [2.16 + 1.1 + 2.16, 0.0], 5.42),
            (StairShape::QuarterLeft, 18, 9, [2.66, 2.66], 2.16 * 2.0 + 1.0),
            (StairShape::QuarterRight, 18, 12, [2.97 + 0.5, -0.5 - 1.35], 2.97 + 1.0 + 1.35),
            (StairShape::HalfLeft, 18, 9, [0.0, 1.1], 3.26 * 2.1),
            // The gap goes with the longer flight: 0.27 m more on its side.
            (StairShape::HalfRight, 19, 10, [0.27, -1.1], (2.43 + 1.1) * 2.1 - 0.27),
            (StairShape::HalfLeft, 19, 9, [-0.27, 1.1], 3.26 * 2.1 + 0.27 * 1.1),
        ] {
            let s = stair(shape, n, first);
            let body = s.body(1.0).unwrap();
            let want = DVec3::new(arrival[0], arrival[1], 3.2);
            assert!(body.arrival.distance(want) < 1e-9, "{shape} {n}: {}", body.arrival);
            assert!((area(&body.plan) - box_area).abs() < 1e-9, "{shape} {n}: {} for {box_area}", area(&body.plan));
            // The hole in the floor holds every flight and landing.
            let mut strips: Vec<Vec<DVec2>> = body.flights.iter().map(|f| f.strip().to_vec()).collect();
            strips.extend(body.landings.iter().map(|l| {
                let (c, s) = (l.corner.truncate(), l.size);
                vec![c, c + DVec2::X * s.x, c + s, c + DVec2::Y * s.y]
            }));
            for ring in &strips {
                let middle = ring.iter().copied().sum::<DVec2>() / 4.0;
                let shrunk: Vec<DVec2> = ring.iter().map(|&p| middle + (p - middle) * 0.999).collect();
                assert!(area(ring) > 0.0 && shrunk.iter().all(|&p| inside(&body.plan, p)) && apart(&shrunk, &body.plan) > 0.0, "{shape} {n}");
            }
            // Each part is closed and as big as it says.
            let meshes = body.meshes().unwrap();
            let mut sum = 0.0;
            for (vertices, faces) in meshes {
                sum += volume(&vertices, &faces);
                assert!(crate::geometry::Mesh::new(vertices, faces).unwrap().stats().is_watertight);
            }
            assert!((sum - body.volume()).abs() < 1e-9, "{shape} {n}: {sum}");
        }
    }

    #[test]
    fn a_flight_reaches_under_the_slab_it_leads_to() {
        // 3 risers of 0.2 and goings of 0.25; the slab's underside is at 0.6 - 0.15.
        let below = 0.1 * 0.2f64.hypot(0.25) / 0.25;
        let side = flight_side(3, [0.2, 0.25], 0.1, 0.0, 0.15);
        let want = [
            [below * 1.25, 0.0], [(0.45 + below) * 1.25, 0.45], [0.5, 0.45], [0.5, 0.4], [0.25, 0.4], [0.25, 0.2], [0.0, 0.2], [0.0, 0.0],
        ];
        assert_eq!(side.len(), want.len(), "{side:?}");
        assert!(side.iter().zip(want).all(|(p, q)| p.distance(q.into()) < 1e-12), "{side:?}");
        // Under a thick floor it stops at the floor's edge; with a thick waist its foot is a block.
        let end = |s: Vec<DVec2>| s.iter().map(|p| p.x).fold(0.0, f64::max);
        assert_eq!(end(flight_side(3, [0.2, 0.25], 0.1, 0.0, 0.5)), 0.5);
        for (n, thickness, floor) in [(2, 0.3, 0.2), (2, 1.0, 0.1), (3, 1.0, 1.0), (2, 0.01, 0.01), (20, 0.15, 0.15)] {
            for base in [0.0, -thickness] {
                let side = flight_side(n, [0.18, 0.27], thickness, base, floor);
                assert!(area(&side) > 0.0 && fill_ring(&side).is_some(), "{n} {thickness} {base} {floor}: {side:?}");
            }
        }
    }

    #[test]
    fn stairs_that_cannot_be_built_say_why() {
        let bad = |change: fn(&mut Stair)| {
            let mut s = stair(StairShape::HalfLeft, 18, 9);
            change(&mut s);
            s.body(1.0).unwrap_err().to_string()
        };
        assert!(bad(|s| s.direction = DVec3::Z).contains("level part"));
        assert!(bad(|s| s.risers = 3).contains("at least 4 risers"));
        assert!(bad(|s| s.first_risers = 17).contains("17 of the 18 come before the landing"));
        assert!(bad(|s| s.landing_mm = 200.0).contains("under the landing, which is only 200 mm long"));
        assert!(bad(|s| s.width_mm = 0.0).contains("the width must be at least 1 mm"));
        assert!(bad(|s| s.gap_mm = -1.0).contains("gap"));
        assert!(bad(|s| (s.risers, s.first_risers) = (5000, 9)).contains("too many"));
    }
}
