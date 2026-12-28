//! Rooms: the space between walls, floor and what is above. A room's outline is drawn, or found
//! as what the walls around a point leave open; its height is given, or found from the slabs
//! above it, whose undersides cut it off either way.

use std::collections::BTreeMap;

use glam::{DVec2, DVec3};
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation, mitigate_underflow};

use super::cover::{Cover, End, Top};
use super::slab::{apart, area, inside, ring, sides};
use super::{Building, invalid, part_error};
use crate::error::{CoreError, Result};
use crate::ring_fill::fill;

/// Lengths closer than this, in metres, are the same.
const SAME_M: f64 = 1e-3;
/// Walls that stand this high above a room's floor, in metres, are its sides: kerbs and what
/// hangs under the ceiling are not.
const SIDES_AT_M: f64 = 1.0;
/// Walls closer together than this, in metres, leave no way through.
const NO_GAP_M: f64 = 5e-4;
/// Corners of walls closer than this, in metres, are one.
const SAME_CORNER_M: f64 = 1e-6;

#[derive(Debug, Clone, PartialEq)]
pub struct Room {
    /// Closed level outline on the floor, in the building's units.
    pub outline: Vec<DVec3>,
    /// Outlines of what stands inside it, such as a shaft.
    pub holes: Vec<Vec<DVec3>>,
    /// In the building's units; none to go up to the slabs above.
    pub height: Option<f64>,
    /// The slabs above it.
    pub under: Vec<Cover>,
    /// What it is called: "Kitchen".
    pub name: Option<String>,
    /// Its number on plans: "0.03".
    pub number: Option<String>,
    pub external: bool,
    pub key: String,
}

/// The solid of a room, in metres: from its floor up, seen from its origin along the world's axes.
#[derive(Debug, Clone, PartialEq)]
pub struct RoomBody {
    pub origin: DVec3,
    /// Counter-clockwise, like the holes.
    pub outline: Vec<DVec2>,
    pub holes: Vec<Vec<DVec2>>,
    /// Its height, or the highest point under a slope.
    pub height: f64,
    /// Whether the height is the same all over.
    pub level: bool,
    pub top: Top,
}

impl RoomBody {
    /// Floor area. Where a roof comes down to the floor the room ends.
    pub fn area(&self) -> f64 {
        self.top.area()
    }

    pub fn perimeter(&self) -> f64 {
        self.top.perimeter()
    }

    pub fn volume(&self) -> f64 {
        self.top.volume()
    }

    /// Its closed mesh in place, in the building's units.
    pub(super) fn placed_mesh(&self, unit_m: f64) -> (Vec<DVec3>, Vec<[u32; 3]>) {
        let (mut vertices, faces) = self.top.mesh(&[]);
        vertices.iter_mut().for_each(|v| *v = (self.origin + *v) / unit_m);
        (vertices, faces)
    }
}

impl Room {
    pub fn body(&self, unit_m: f64) -> Result<RoomBody> {
        let first = *self.outline.first().ok_or_else(|| invalid("the outline needs at least three points"))?;
        let points = || self.outline.iter().chain(self.holes.iter().flatten());
        if points().any(|p| !p.is_finite()) {
            return Err(CoreError::NonFiniteCoordinate { context: "room outline" });
        }
        if points().any(|p| (p.z - first.z).abs() * unit_m > SAME_M) {
            return Err(invalid("the outline lies on the room's floor, so it must be level"));
        }
        let height = self.height.map(|h| h * unit_m);
        if let Some(h) = height.filter(|h| !(h.is_finite() && *h >= SAME_M)) {
            return Err(invalid(format!("the height must be at least 1 mm, got {} mm", h * 1e3)));
        }
        let flat = |r: &[DVec3]| ring(r.iter().map(|&p| (p - first).truncate() * unit_m).collect());
        let outline = flat(&self.outline).map_err(|e| invalid(format!("the outline {e}")))?;
        let holes = self.holes.iter().map(|h| flat(h)).collect::<std::result::Result<Vec<_>, _>>();
        let holes = holes.map_err(|e| invalid(format!("what stands in the room {e}")))?;
        if holes.iter().any(|h| apart(h, &outline) < 1e-9 || !inside(&outline, h[0])) {
            return Err(invalid("what stands in the room reaches its outline"));
        }

        // The floor in triangles, then what is above each part of it.
        let rings: Vec<&[DVec2]> = std::iter::once(&outline).chain(&holes).map(Vec::as_slice).collect();
        let within = |p: DVec2| rings.iter().filter(|r| inside(r, p)).count() == 1;
        let floor = fill(&rings, within).ok_or_else(|| invalid("a room could not be meshed"))?;
        let corners = rings.concat();
        let shape: Vec<Vec<DVec2>> = floor.into_iter().map(|t| t.map(|i| corners[i as usize]).to_vec()).collect();
        let unders = self.under.iter().map(|c| c.seen_from(first, [DVec3::X, DVec3::Y], unit_m)).collect();
        let top = Top::new(&shape, height, unders, &[]);
        let top = match (top, height) {
            (Some(top), _) => top,
            // Nothing cuts it.
            (None, Some(_)) => Top {
                height,
                unders: Vec::new(),
                cells: shape.into_iter().map(|ring| super::cover::Cell { ring, end: End::Height }).collect(),
            },
            (None, None) => return Err(invalid("no slab is above the room; give its height, or wire in the building with the slab")),
        };
        if height.is_none() && top.cells.iter().any(|c| c.end == End::Height) {
            return Err(invalid("part of the room has no slab above it; give its height"));
        }
        if top.volume() < SAME_M * SAME_M * SAME_M {
            return Err(invalid("the slab above comes down to the room's floor, so nothing is left of it"));
        }
        Ok(RoomBody { origin: first * unit_m, outline, holes, height: top.highest(), level: top.level().is_some(), top })
    }
}

impl Building {
    pub fn room_bodies(&self) -> Result<Vec<RoomBody>> {
        let named = |(i, r): (usize, &Room)| {
            let name = r.name.as_deref().or(r.number.as_deref());
            r.body(self.unit_m).map_err(|e| part_error("room", i, name, e))
        };
        self.rooms.iter().enumerate().map(named).collect()
    }

    /// The outline of the room around each point, between the faces of the walls that stand 1 m
    /// above it, then the outlines of what stands free inside it. In the building's units, at the
    /// point's height. An error comes with the point it is about.
    #[allow(clippy::type_complexity)]
    pub fn rooms_around(&self, points: &[DVec3]) -> std::result::Result<Vec<Vec<Vec<DVec3>>>, (usize, CoreError)> {
        let bodies = self.wall_bodies().map_err(|e| (0, e))?.0;
        let unit = self.unit_m;
        let mut plans: Vec<(DVec3, OpenPlan)> = Vec::new();
        let mut out: Vec<Vec<Vec<DVec3>>> = Vec::new();
        for (i, &point) in points.iter().enumerate() {
            let at_point = |e| (i, e);
            if !point.is_finite() {
                return Err(at_point(CoreError::NonFiniteCoordinate { context: "room" }));
            }
            let place = match plans.iter().position(|(o, _)| o.z == point.z) {
                Some(place) => place,
                None => {
                    // Every wall that stands there, seen from above in metres around the point.
                    let stands = |foot: f64, height: f64| (0.0..=height * unit).contains(&((point.z - foot) * unit + SIDES_AT_M));
                    let walls = self.walls.iter().zip(&bodies).filter(|(w, _)| stands(w.ends[0].z, w.height)).map(|(w, body)| {
                        let ([along, left], from) = (w.axes().map(DVec3::truncate), (w.ends[0] - point).truncate() * unit);
                        body.footprint().iter().map(|p| from + along * p.x + left * p.y).collect()
                    });
                    plans.push((point, OpenPlan::new(walls.collect()).map_err(at_point)?));
                    plans.len() - 1
                }
            };
            let (origin, plan) = &plans[place];
            let rings = plan.around((point - *origin).truncate() * unit).map_err(at_point)?;
            let back = |p: DVec2| *origin + (p / unit).extend(0.0);
            let rings: Vec<Vec<DVec3>> = rings.into_iter().map(|r| r.into_iter().map(back).collect()).collect();
            if let Some(j) = out.iter().position(|o| *o == rings) {
                return Err(at_point(invalid(format!("is in the same room as point {j}; give one point per room"))));
            }
            out.push(rings);
        }
        Ok(out)
    }
}

/// Distance from a point to a convex counter-clockwise outline, 0 inside it.
fn off(ring: &[DVec2], p: DVec2) -> f64 {
    if sides(ring).all(|(a, b)| (b - a).perp_dot(p - a) >= 0.0) {
        return 0.0;
    }
    let to = |(a, b): (DVec2, DVec2)| {
        let along = b - a;
        let t = ((p - a).dot(along) / along.length_squared()).clamp(0.0, 1.0);
        p.distance(a + along * t)
    };
    sides(ring).map(to).fold(f64::INFINITY, f64::min)
}

/// The walls of a floor seen from above, and the triangles that fill the floor between and inside
/// them: each is inside or outside of every wall.
struct OpenPlan {
    walls: Vec<Vec<DVec2>>,
    mesh: ConstrainedDelaunayTriangulation<Point2<f64>>,
}

impl OpenPlan {
    /// From the walls' outlines, convex and counter-clockwise.
    fn new(walls: Vec<Vec<DVec2>>) -> Result<Self> {
        let far = walls.iter().flatten().map(|p| p.abs().max_element()).fold(0.0, f64::max) + 10.0;
        let frame = vec![DVec2::new(-far, -far), DVec2::new(far, -far), DVec2::new(far, far), DVec2::new(-far, far)];
        let mut corners: Vec<DVec2> = Vec::new();
        let corner = |p: DVec2, corners: &mut Vec<DVec2>| {
            corners.iter().position(|q| q.distance(p) <= SAME_CORNER_M).unwrap_or_else(|| {
                corners.push(p);
                corners.len() - 1
            })
        };
        let mut lines: Vec<[usize; 2]> = Vec::new();
        for ring in std::iter::once(&frame).chain(&walls) {
            let ring: Vec<usize> = ring.iter().map(|&p| corner(p, &mut corners)).collect();
            lines.extend((0..ring.len()).map(|i| [ring[i], ring[(i + 1) % ring.len()]]).filter(|[a, b]| a != b));
        }
        // Walls that run through each other get corners where their faces cross.
        for i in 0..lines.len() {
            let [a, b] = lines[i].map(|k| corners[k]);
            let (lo, hi) = (a.min(b), a.max(b));
            for line in &lines[..i] {
                let [c, d] = line.map(|k| corners[k]);
                if c.max(d).cmplt(lo).any() || c.min(d).cmpgt(hi).any() {
                    continue;
                }
                let across = (b - a).perp_dot(d - c);
                let (s, t) = ((c - a).perp_dot(d - c) / across, (c - a).perp_dot(b - a) / across);
                if (0.0..=1.0).contains(&s) && (0.0..=1.0).contains(&t) {
                    corner(a + (b - a) * s, &mut corners);
                }
            }
        }
        // Each line goes from corner to corner, so that one a rounding error beside it is on it.
        let mut mesh = ConstrainedDelaunayTriangulation::<Point2<f64>>::new();
        let mut handles = Vec::new();
        for p in &corners {
            handles.push(mesh.insert(mitigate_underflow(Point2::new(p.x, p.y))).map_err(|_| invalid("the walls lie too far away"))?);
        }
        for [a, b] in lines {
            let (from, along) = (corners[a], corners[b] - corners[a]);
            let length = along.length();
            let mut on: Vec<(f64, usize)> = corners
                .iter()
                .enumerate()
                .map(|(k, p)| ((*p - from).dot(along) / length, (*p - from).perp_dot(along) / length, k))
                .filter(|&(t, off, k)| k != a && k != b && off.abs() <= SAME_CORNER_M && 0.0 < t && t < length)
                .map(|(t, _, k)| (t, k))
                .collect();
            on.sort_by(|p, q| p.0.total_cmp(&q.0));
            let way: Vec<usize> = std::iter::once(a).chain(on.into_iter().map(|c| c.1)).chain([b]).collect();
            for w in way.windows(2) {
                let (p, q) = (handles[w[0]], handles[w[1]]);
                if !mesh.can_add_constraint(p, q) {
                    return Err(invalid("the walls around it cross in a way that can't be followed; draw the room's outline"));
                }
                mesh.add_constraint(p, q);
            }
        }
        Ok(Self { walls, mesh })
    }

    fn in_wall(&self, p: DVec2) -> bool {
        self.walls.iter().any(|w| off(w, p) <= NO_GAP_M)
    }

    /// The outline of the open space around a point, counter-clockwise, then those of what stands
    /// free in it: the open triangles gathered from the point on.
    fn around(&self, p: DVec2) -> Result<Vec<Vec<DVec2>>> {
        if self.in_wall(p) {
            return Err(invalid("lies in a wall; give a point in the open part of the room"));
        }
        let open_ended = || invalid("is not closed in by walls (standing 1 m above it); close the gap, or draw the room's outline");
        let mesh = &self.mesh;
        let at = |p: Point2<f64>| DVec2::new(p.x, p.y);
        let holds = |t: &[DVec2; 3]| sides(t).all(|(a, b)| (b - a).perp_dot(p - a) >= 0.0);
        let start = mesh.inner_faces().find(|f| holds(&f.positions().map(at))).ok_or_else(open_ended)?;
        let mut found = vec![false; mesh.num_all_faces()];
        found[start.fix().index()] = true;
        let mut next = vec![start.fix()];
        while let Some(f) = next.pop() {
            for side in mesh.face(f).adjacent_edges() {
                let Some(beside) = side.rev().face().as_inner() else { return Err(open_ended()) };
                if !found[beside.fix().index()] && !self.in_wall(at(beside.center())) {
                    found[beside.fix().index()] = true;
                    next.push(beside.fix());
                }
            }
        }
        // Its sides, with the space on their left, one after the other.
        let mut after: BTreeMap<usize, Vec<(usize, DVec2)>> = BTreeMap::new();
        let mut count = 0;
        for side in mesh.directed_edges() {
            if found[side.face().fix().index()] && !found[side.rev().face().fix().index()] {
                after.entry(side.from().fix().index()).or_default().push((side.to().fix().index(), at(side.to().position())));
                count += 1;
            }
        }
        let lost = || invalid("its outline could not be followed; draw the room's outline");
        let mut rings = Vec::new();
        while let Some((&from, _)) = after.iter().find(|(_, list)| !list.is_empty()) {
            let mut ring: Vec<DVec2> = Vec::new();
            let mut here = from;
            for _ in 0..=count {
                let list = after.get_mut(&here).filter(|l| !l.is_empty()).ok_or_else(lost)?;
                // Where two corners of walls touch, the side that turns most to the left is next.
                let pick = match ring.last_chunk::<2>() {
                    Some(&[a, b]) if list.len() > 1 => {
                        let turn = |p: DVec2| (b - a).angle_to(p - b);
                        (0..list.len()).max_by(|&i, &j| turn(list[i].1).total_cmp(&turn(list[j].1))).unwrap_or(0)
                    }
                    _ => 0,
                };
                let (to, p) = list.swap_remove(pick);
                ring.push(p);
                here = to;
                if here == from {
                    break;
                }
            }
            rings.push(straightened(ring));
        }
        rings.retain(|r| r.len() > 2);
        rings.sort_by(|a, b| area(b).total_cmp(&area(a)));
        if rings.first().is_none_or(|r| area(r) <= 0.0) {
            return Err(lost());
        }
        for hole in rings.iter_mut().skip(1) {
            hole.reverse();
        }
        Ok(rings)
    }
}

/// An outline without the points along its sides, which walls that end there leave.
fn straightened(mut ring: Vec<DVec2>) -> Vec<DVec2> {
    let mut i = 0;
    let mut kept = 0;
    while ring.len() > 2 && kept < ring.len() {
        let n = ring.len();
        let (a, b, c) = (ring[(i + n - 1) % n], ring[i % n], ring[(i + 1) % n]);
        let across = (c - a).try_normalize().map_or(0.0, |d| d.perp_dot(b - a).abs());
        if across <= 2.0 * SAME_CORNER_M || a.distance(b) <= SAME_CORNER_M {
            ring.remove(i % n);
            i = i.saturating_sub(1) % ring.len();
            kept = 0;
        } else {
            i = (i + 1) % n;
            kept += 1;
        }
    }
    ring
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::building::{Material, MaterialKind, Wall, WallSide};

    fn wall(a: [f64; 2], b: [f64; 2], thickness_mm: f64) -> Wall {
        Wall {
            ends: [a, b].map(|[x, y]| DVec3::new(x, y, 0.0)),
            height: 3.0,
            thickness_mm,
            side: WallSide::Center,
            openings: Vec::new(),
            under: Vec::new(),
            material: Material { name: "Brick".into(), kind: MaterialKind::Brick, density_kg_m3: 1800.0, e_modulus_pa: None, yield_pa: None },
            load_bearing: true,
            external: false,
            name: None,
            key: format!("{a:?}{b:?}"),
        }
    }

    /// 8 by 5 m between the lines, turned about the origin and moved, with a wall across at x = 5
    /// and one from there to the right side.
    fn house(turn: f64, by: [f64; 2]) -> (Building, impl Fn([f64; 2]) -> DVec3) {
        let dir = DVec2::from_angle(turn);
        let at = move |p: [f64; 2]| (dir.rotate(p.into()) + DVec2::from(by)).to_array();
        let w = |a, b, t| wall(at(a), at(b), t);
        let walls = vec![
            w([0.0, 0.0], [8.0, 0.0], 300.0),
            w([8.0, 0.0], [8.0, 5.0], 300.0),
            w([0.0, 5.0], [8.0, 5.0], 300.0),
            w([0.0, 5.0], [0.0, 0.0], 200.0),
            w([5.0, 0.0], [5.0, 5.0], 100.0),
            w([5.0, 2.0], [8.0, 2.0], 100.0),
        ];
        (Building { unit_m: 1.0, walls, ..Default::default() }, move |p| DVec2::from(at(p)).extend(0.0))
    }

    fn areas(rings: &[Vec<DVec3>]) -> Vec<f64> {
        rings.iter().map(|r| area(&r.iter().map(|p| (*p - r[0]).truncate()).collect::<Vec<_>>())).collect()
    }

    #[test]
    fn rooms_end_at_the_faces_of_the_walls_around_them() {
        for (turn, by) in [(0.0, [0.0, 0.0]), (0.3, [12.0, -7.0]), (2.0, [400_000.0, 5_000_000.0])] {
            let (b, at) = house(turn, by);
            let rooms = b.rooms_around(&[at([1.0, 1.0]), at([7.0, 1.0]), at([5.5, 4.0])]).unwrap();
            let want = [(5.0 - 0.1 - 0.05) * 4.7, 2.8 * 1.8, 2.8 * 2.8];
            for (room, want) in rooms.iter().zip(want) {
                assert_eq!((room.len(), room[0].len()), (1, 4), "{turn}: {room:?}");
                assert!((areas(room)[0] - want).abs() < 1e-6, "{turn}: {:?} for {want}: {room:?}", areas(room));
            }
        }
    }

    #[test]
    fn a_shaft_in_the_middle_is_a_hole() {
        let (mut b, at) = house(0.0, [0.0, 0.0]);
        let p = [[1.0, 1.0], [3.0, 1.0], [3.0, 3.0], [1.0, 3.0]];
        b.walls.extend((0..4).map(|i| wall(p[i], p[(i + 1) % 4], 200.0)));
        let rooms = b.rooms_around(&[at([0.5, 0.5]), at([2.0, 2.0])]).unwrap();
        for (got, want) in [(areas(&rooms[0]), vec![4.85 * 4.7, 4.84]), (areas(&rooms[1]), vec![1.8 * 1.8])] {
            assert!(got.len() == want.len() && got.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-9), "{got:?}");
        }
        let mut room = room(rooms[0][0].clone());
        room.holes = rooms[0][1..].to_vec();
        room.height = Some(2.5);
        let body = room.body(1.0).unwrap();
        assert!((body.volume() - 2.5 * (4.85 * 4.7 - 4.84)).abs() < 1e-9 && body.level);
        assert!((body.perimeter() - 2.0 * (4.85 + 4.7) - 8.8).abs() < 1e-9);
        let (vertices, faces) = body.top.mesh(&[]);
        assert!(crate::geometry::Mesh::new(vertices, faces).unwrap().stats().is_watertight);
    }

    #[test]
    fn points_that_are_in_no_room_say_so() {
        let (mut b, at) = house(0.0, [0.0, 0.0]);
        let err = |b: &Building, points: &[DVec3]| {
            let (i, e) = b.rooms_around(points).unwrap_err();
            (i, e.to_string())
        };
        let ok = at([1.0, 1.0]);
        for (p, says) in [
            (at([5.02, 1.0]), "lies in a wall"),
            (at([-3.0, 1.0]), "is not closed in by walls"),
            (at([1.0, 4.0]), "is in the same room as point 0"),
            // On the roof, no wall stands around it.
            (at([1.0, 1.0]) + DVec3::Z * 3.2, "is not closed in by walls"),
        ] {
            let (i, e) = err(&b, &[ok, p]);
            assert!(i == 1 && e.contains(says), "{i}: {e}");
        }
        // The wall across stops 100 mm short: the two rooms beside it are one, but closed.
        b.walls[4].ends[1].y = 4.75;
        let rooms = b.rooms_around(&[ok]).unwrap();
        assert!((areas(&rooms[0])[0] - (4.7 * 7.75 - 4.6 * 0.1 - 2.8 * 1.9)).abs() < 1e-9, "{:?}", areas(&rooms[0]));
        b.walls.remove(1);
        assert!(err(&b, &[ok]).1.contains("is not closed in"));
    }

    fn room(outline: Vec<DVec3>) -> Room {
        Room {
            outline,
            holes: Vec::new(),
            height: None,
            under: Vec::new(),
            name: Some("Hall".into()),
            number: None,
            external: false,
            key: "0".into(),
        }
    }

    #[test]
    fn a_room_goes_up_to_the_slab_above() {
        let outline = [[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [2.0, 4.0], [2.0, 2.0], [0.0, 2.0]];
        let mut r = room(outline.iter().map(|&[x, y]| DVec3::new(x, y, 1.0)).collect());
        assert!(r.body(1.0).unwrap_err().to_string().contains("no slab is above the room"));
        let cover = |x: [f64; 2], z: f64, normal: DVec3| Cover {
            outline: [[x[0], -1.0], [x[1], -1.0], [x[1], 5.0], [x[0], 5.0]].map(|[x, y]| DVec3::new(x, y, z)).to_vec(),
            on: DVec3::new(0.0, 0.0, z),
            normal,
            rise: 0.2,
        };
        // Its own floor doesn't count.
        r.under = vec![cover([-1.0, 5.0], 0.8, DVec3::Z), cover([-1.0, 1.0], 3.5, DVec3::Z)];
        assert!(r.body(1.0).unwrap_err().to_string().contains("part of the room has no slab"));
        r.under.push(cover([-1.0, 5.0], 5.0, DVec3::Z));
        let body = r.body(1.0).unwrap();
        assert!((body.volume() - (2.0 * 2.5 + 10.0 * 4.0)).abs() < 1e-9 && !body.level && body.height == 4.0);
        // A roof that comes down to the floor 3 m along x ends the room there.
        r.under = vec![cover([-1.0, 5.0], 4.0, DVec3::new(1.0, 0.0, 1.0).normalize())];
        let body = r.body(1.0).unwrap();
        assert!((body.area() - 8.0).abs() < 1e-9, "{}", body.area());
        assert!((body.volume() - (4.5 * 2.0 + 0.5 * 2.0)).abs() < 1e-9, "{}", body.volume());
        r.height = Some(2.0);
        assert!((r.body(1.0).unwrap().volume() - (2.0 * (2.0 + 1.5) + 4.0 * 0.5)).abs() < 1e-9);
    }
}
