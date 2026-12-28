//! Cuts at the tip of a cone that lies on a surface of the other solid.
//!
//! The cut runs into the tip there from two sides, or turns around it closer by than the meshes
//! are to their surfaces. The meshes show neither: they cross beside the tip, in the wrong face of
//! the cone or not at all. So a small ball around the tip is taken out of what the meshes show,
//! and the exact cut, followed from the ball's rim inwards, is put in there instead.

use std::f64::consts::{PI, TAU};

use glam::{DVec2, DVec3};
use truck_modeling::{
    BoundedCurve, Curve, InnerSpace, MetricSpace, Origin as _, ParametricSurface,
    ParametricSurface3D, Point3, PolylineCurve, Surface, TOLERANCE, Tolerance, Vector3,
};
use truck_topology::{Face, Shell, VertexID};

use crate::error::{CoreError, Result};
use crate::surface_search::search_nearest_parameter;

use super::analytic::{AnalyticSurface, recognize_surface};
use super::intersection::IntersectionCurveWithParameters;
use super::loops::{Crossing, Origin, depth_within};

fn vec3(v: DVec3) -> Vector3 {
    Vector3::new(v.x, v.y, v.z)
}

fn dvec3(v: Vector3) -> DVec3 {
    DVec3::new(v.x, v.y, v.z)
}

/// The axis of the cone that `surface` is, on the side a normal of it is turned to, where `p` is
/// its tip. A cone has no normal there, and whatever `normal` gives at the tip is wrong.
pub(crate) fn up_at_tip(surface: &Surface, p: Point3) -> Option<Vector3> {
    let (u, v) = search_nearest_parameter(surface, p, None, 100)?;
    if !surface.uder(u, v).so_small() && !surface.vder(u, v).so_small() {
        return None;
    }
    match recognize_surface(surface)? {
        AnalyticSurface::Cone {
            apex,
            axis,
            outward,
            ..
        } if vec3(apex - DVec3::new(p.x, p.y, p.z)).magnitude() <= TOLERANCE * 10.0 => {
            Some(vec3(if outward { -axis } else { axis }))
        }
        _ => None,
    }
}

/// The tip of a cone with nothing but the cone around it.
struct Tip {
    at: Point3,
    axis: DVec3,
    half_angle: f64,
    /// The faces around it, each with the direction around the axis where it begins, and how far
    /// it goes from there.
    faces: Vec<(usize, DVec3, f64)>,
    /// The length of the shortest edge that ends here.
    reach: f64,
}

/// The turn around `axis` from one direction to another, from 0 to a whole one.
fn turn(axis: DVec3, from: DVec3, to: DVec3) -> f64 {
    axis.dot(from.cross(to)).atan2(from.dot(to)).rem_euclid(TAU)
}

fn tips(shell: &Shell<Point3, Curve, Surface>) -> Vec<Tip> {
    let mut found: Vec<(VertexID<Point3>, Tip)> = Vec::new();
    for (index, face) in shell.iter().enumerate() {
        // Only a side turned about an axis has a tip, and few faces are.
        if !matches!(face.surface(), Surface::RevolutedCurve(_)) {
            continue;
        }
        let Some(AnalyticSurface::Cone {
            apex,
            axis,
            half_angle,
            outward,
        }) = recognize_surface(&face.surface())
        else {
            continue;
        };
        for wire in face.absolute_boundaries() {
            let edges: Vec<_> = wire.edge_iter().collect();
            for (i, leaving) in edges.iter().enumerate() {
                let at = leaving.front().point();
                if at.distance(Point3::new(apex.x, apex.y, apex.z)) > TOLERANCE {
                    continue;
                }
                let coming = edges[(i + edges.len() - 1) % edges.len()].inverse();
                let curves = [leaving.oriented_curve(), coming.oriented_curve()];
                let around = |curve: &Curve| {
                    let d = dvec3(curve.back() - at);
                    (d - axis * d.dot(axis)).normalize_or_zero()
                };
                // The edge that a cut has left there needn't be straight, and then the face has
                // no one direction to begin at.
                if !curves.iter().all(|curve| matches!(curve, Curve::Line(_))) {
                    continue;
                }
                let [leaves, comes] = [around(&curves[0]), around(&curves[1])];
                // The face is to the left of its edges, seen from the side of its normal.
                let (from, to) = if outward {
                    (comes, leaves)
                } else {
                    (leaves, comes)
                };
                let sector = (index, from, turn(axis, from, to));
                let length = |curve: &Curve| curve.front().distance(curve.back());
                let reach = curves.iter().map(length).fold(f64::INFINITY, f64::min);
                let id = leaving.front().id();
                if let Some((_, tip)) = found.iter_mut().find(|(other, _)| *other == id) {
                    tip.faces.push(sector);
                    tip.reach = tip.reach.min(reach);
                } else {
                    let faces = vec![sector];
                    found.push((
                        id,
                        Tip {
                            at,
                            axis,
                            half_angle,
                            faces,
                            reach,
                        },
                    ));
                }
            }
        }
    }
    // With a flat side through its axis, a cone has other faces at the tip.
    let whole = |tip: &Tip| {
        let all: f64 = tip.faces.iter().map(|(_, _, width)| width).sum();
        (all - TAU).abs() < 1e-6
    };
    found
        .into_iter()
        .map(|(_, tip)| tip)
        .filter(whole)
        .collect()
}

/// A place on the cone: its distance from the tip, and the angle around the axis.
#[derive(Clone, Copy, Debug)]
struct Place {
    distance: f64,
    angle: f64,
}

/// A part of the exact cut, in one face of the cone.
#[derive(Debug)]
struct Piece {
    face: usize,
    points: Vec<Point3>,
    /// Which of its ends are on the rim of the ball.
    on_rim: [bool; 2],
}

/// A tip on a surface of the other solid.
struct Contact<'a> {
    tip: &'a Tip,
    surface: &'a Surface,
    hint: (f64, f64),
    /// Square to the axis, and to each other.
    across: [DVec3; 2],
    /// Where the faces around the tip begin, as angles.
    seams: Vec<f64>,
}

impl<'a> Contact<'a> {
    /// `None` where the tip isn't on the surface, or is at a tip of that too.
    fn new(tip: &'a Tip, surface: &'a Surface) -> Option<Self> {
        let hint = search_nearest_parameter(surface, tip.at, None, 100)?;
        if surface.subs(hint.0, hint.1).distance(tip.at) > TOLERANCE
            || surface.uder(hint.0, hint.1).so_small()
            || surface.vder(hint.0, hint.1).so_small()
        {
            return None;
        }
        let first = tip.axis.any_orthonormal_vector();
        let across = [first, tip.axis.cross(first)];
        let seams = tip
            .faces
            .iter()
            .map(|&(_, from, _)| turn(tip.axis, first, from))
            .collect();
        Some(Self {
            tip,
            surface,
            hint,
            across,
            seams,
        })
    }

    fn point(&self, at: Place) -> Point3 {
        self.tip.at + vec3(self.way_out(at.angle) * at.distance)
    }

    /// The direction from the tip along the cone at an angle around the axis.
    fn way_out(&self, angle: f64) -> DVec3 {
        let (sin, cos) = self.tip.half_angle.sin_cos();
        let (s, c) = angle.sin_cos();
        self.tip.axis * cos + (self.across[0] * c + self.across[1] * s) * sin
    }

    /// How far a place on the cone is off the surface, and how that changes with the logarithm of
    /// the distance from the tip, and with the angle. All as parts of the distance.
    fn height(&self, at: Place) -> Option<(f64, DVec2)> {
        let p = self.point(at);
        let (u, v) = search_nearest_parameter(self.surface, p, Some(self.hint), 100)?;
        let normal = dvec3(self.surface.normal(u, v));
        let off = dvec3(p - self.surface.subs(u, v)).dot(normal) / at.distance;
        let (s, c) = at.angle.sin_cos();
        let moves = (self.across[1] * c - self.across[0] * s) * self.tip.half_angle.sin();
        let outwards = self.way_out(at.angle).dot(normal) - off;
        Some((off, DVec2::new(outwards, moves.dot(normal))))
    }

    /// The place on the cut nearest to one beside it, moving `along` one way only if that is given.
    fn settled(&self, mut at: Place, along: Option<DVec2>) -> Option<Place> {
        for _ in 0..30 {
            let (off, slope) = self.height(at)?;
            let way = along.unwrap_or(slope);
            let step = way * (off / slope.dot(way));
            if !step.is_finite() || step.length() > 0.7 {
                return None;
            }
            at = Place {
                distance: at.distance * (-step.x).exp(),
                angle: at.angle - step.y,
            };
            if step.length() * at.distance <= 1e-13 * (1.0 + at.distance) {
                break;
            }
        }
        let (off, _) = self.height(at)?;
        (off.abs() * at.distance <= 1e-10 * (1.0 + at.distance)).then_some(at)
    }

    /// Where the cut crosses the rim of a ball around the tip.
    fn on_rim(&self, radius: f64) -> Option<Vec<f64>> {
        const AROUND: usize = 72;
        let height = |angle: f64| {
            Some(
                self.height(Place {
                    distance: radius,
                    angle,
                })?
                .0,
            )
        };
        let angle = |i: usize| i as f64 * TAU / AROUND as f64;
        let heights = (0..=AROUND)
            .map(|i| height(angle(i)))
            .collect::<Option<Vec<f64>>>()?;
        let mut crossed = Vec::new();
        for i in 0..AROUND {
            if (heights[i] > 0.0) == (heights[i + 1] > 0.0) {
                continue;
            }
            let (mut a, mut b) = (angle(i), angle(i + 1));
            for _ in 0..50 {
                let middle = 0.5 * (a + b);
                let same = (height(middle)? > 0.0) == (heights[i] > 0.0);
                if same { a = middle } else { b = middle }
            }
            crossed.push(0.5 * (a + b));
        }
        Some(crossed)
    }

    /// The cut inside a ball around the tip, parted where it goes from one face of the cone to
    /// the next. `None` where it can't be followed, or nearly runs along an edge.
    fn pieces(&self, radius: f64) -> Option<Vec<Piece>> {
        let mut starts = self.on_rim(radius)?;
        let mut pieces = Vec::new();
        let mut into_tip = 0;
        while let Some(start) = starts.pop() {
            let (places, ends_at_tip) = self.followed(Place {
                distance: radius,
                angle: start,
            })?;
            if ends_at_tip {
                into_tip += 1;
            } else {
                // It is out on the rim again, where another one would have started.
                let end = places.last()?.angle;
                let apart = |start: f64| (start - end + PI).rem_euclid(TAU) - PI;
                let other = starts.iter().position(|&start| apart(start).abs() < 1e-6)?;
                starts.swap_remove(other);
            }
            self.part(&places, ends_at_tip, &mut pieces)?;
        }
        // One that ends there would leave a slit.
        (into_tip != 1).then_some(pieces)
    }

    /// Follows the cut from the rim of the ball inwards, to the tip or out to the rim again. Tells
    /// which of the two.
    fn followed(&self, start: Place) -> Option<(Vec<Place>, bool)> {
        const STEP: f64 = 0.2;
        let radius = start.distance;
        let mut places = vec![start];
        let mut way = DVec2::new(-1.0, 0.0);
        for _ in 0..400 {
            let at = *places.last()?;
            let (_, slope) = self.height(at)?;
            let on = slope.perp().try_normalize()?;
            way = if on.dot(way) < 0.0 { -on } else { on };
            let mut step = STEP;
            let next = loop {
                let moved = way * step;
                let ahead = Place {
                    distance: at.distance * moved.x.exp(),
                    angle: at.angle + moved.y,
                };
                let settled = self.settled(ahead, None).filter(|to| {
                    let gone = DVec2::new((to.distance / at.distance).ln(), to.angle - at.angle);
                    gone.dot(way) > 0.5 * step && gone.length() < 1.5 * step
                });
                if let Some(to) = settled {
                    break to;
                }
                step *= 0.5;
                if step < 1e-3 {
                    return None;
                }
            };
            if next.distance >= radius {
                let (inside, mut near) = ((next.distance / radius).ln(), next);
                near.distance = radius;
                near.angle -= inside * way.y / way.x;
                places.push(self.settled(near, Some(DVec2::Y))?);
                return Some((places, false));
            }
            places.push(next);
            // Straight on, it would pass the tip closer by than two points can be told apart; or
            // it goes there, and has settled for a direction.
            let steady = slope.x.abs() < 1e-3 * slope.y.abs();
            if next.distance < 2.0 * TOLERANCE || (steady && next.distance < radius / 50.0) {
                return Some((places, true));
            }
        }
        None
    }

    /// Adds what was followed to `pieces`, one for each face it is in.
    fn part(&self, places: &[Place], ends_at_tip: bool, pieces: &mut Vec<Piece>) -> Option<()> {
        let mut face = self.face_at(places[0].angle)?;
        let mut points = vec![self.point(places[0])];
        let mut on_rim = true;
        for step in places.windows(2) {
            let next = self.face_at(step[1].angle)?;
            if next != face {
                // Only one edge lies between them, as steps are short and faces wide.
                let gone = step[1].angle - step[0].angle;
                let part = |seam: f64| {
                    ((seam - step[0].angle) * gone.signum()).rem_euclid(TAU) / gone.abs()
                };
                let to = self
                    .seams
                    .iter()
                    .map(|&seam| part(seam))
                    .fold(f64::INFINITY, f64::min);
                if to >= 1.0 {
                    return None;
                }
                let [from, end] = [step[0], step[1]];
                let distance = from.distance * (end.distance / from.distance).powf(to);
                let on_edge = Place {
                    distance,
                    angle: from.angle + gone * to,
                };
                let crossed = self.point(self.settled(on_edge, Some(DVec2::X))?);
                points.push(crossed);
                pieces.push(Piece {
                    face,
                    points,
                    on_rim: [on_rim, false],
                });
                (face, points, on_rim) = (next, vec![crossed], false);
            }
            points.push(self.point(step[1]));
        }
        if ends_at_tip {
            points.push(self.tip.at);
        }
        pieces.push(Piece {
            face,
            points,
            on_rim: [on_rim, !ends_at_tip],
        });
        Some(())
    }

    /// The face of the cone at an angle, unless an edge is as good as there.
    fn face_at(&self, angle: f64) -> Option<usize> {
        let within = |&(seam, &(_, _, width)): &(&f64, &(usize, DVec3, f64))| {
            let on = (angle - seam).rem_euclid(TAU);
            on > 1e-6 && on < width - 1e-6
        };
        self.seams
            .iter()
            .zip(&self.tip.faces)
            .find(within)
            .map(|(_, &(face, ..))| face)
    }
}

/// A part of a cut outside of the ball, and which of its ends are on the ball's rim.
struct Outside {
    points: Vec<Point3>,
    on_rim: [bool; 2],
}

/// The parts of a polyline outside of a ball. `None` where it doesn't reach into it.
fn outside(line: &PolylineCurve<Point3>, center: Point3, radius: f64) -> Option<Vec<Outside>> {
    let mut parts: Vec<Outside> = Vec::new();
    let mut open = false;
    let mut reaches = false;
    for step in line.windows(2) {
        let (way, from) = (step[1] - step[0], step[0] - center);
        let (a, b) = (way.magnitude2(), from.dot(way));
        let root = b * b - a * (from.magnitude2() - radius * radius);
        // Where the step is inside, from 0 to 1 along it.
        let (enters, leaves) = if a <= 0.0 || root <= 0.0 {
            (1.0, 1.0)
        } else {
            let root = root.sqrt();
            (
                ((-b - root) / a).clamp(0.0, 1.0),
                ((-b + root) / a).clamp(0.0, 1.0),
            )
        };
        if leaves - enters <= 0.0 {
            // None of it, or it starts and ends beyond the same side.
            let part = match parts.last_mut().filter(|_| open) {
                Some(part) => part,
                None => {
                    let on_rim = [!parts.is_empty() || reaches, false];
                    parts.push(Outside {
                        points: vec![step[0]],
                        on_rim,
                    });
                    parts.last_mut()?
                }
            };
            part.points.push(step[1]);
            open = true;
            continue;
        }
        reaches = true;
        if enters > 0.0 {
            let rim = step[0] + way * enters;
            match parts.last_mut().filter(|_| open) {
                Some(part) => {
                    part.points.push(rim);
                    part.on_rim[1] = true;
                }
                None => parts.push(Outside {
                    points: vec![step[0], rim],
                    on_rim: [false, true],
                }),
            }
        } else if let Some(part) = parts.last_mut().filter(|_| open) {
            part.on_rim[1] = true;
        }
        open = leaves < 1.0;
        if open {
            let points = vec![step[0] + way * leaves, step[1]];
            parts.push(Outside {
                points,
                on_rim: [true, false],
            });
        }
    }
    if !reaches {
        return None;
    }
    // A closed line begins somewhere along one of its parts.
    if line.front().near(&line.back()) && parts.len() > 1 && !parts[0].on_rim[0] {
        let last = parts.pop().filter(|last| !last.on_rim[1])?;
        let first = &mut parts[0];
        first.on_rim[0] = last.on_rim[0];
        let points = last.points.into_iter().chain(first.points.drain(1..));
        first.points = points.collect();
    }
    Some(parts)
}

/// A stretch of a cut in one face of the cone: from the meshes outside of the ball, or exact inside
/// of it.
struct Strand {
    face: usize,
    points: Vec<Point3>,
    /// Where it goes on, on the rim of the ball. `None` for an end of its own.
    rim: [Option<Point3>; 2],
}

impl Strand {
    fn turn(&mut self) {
        self.points.reverse();
        self.rim.reverse();
    }
}

/// Joins stretches outside of the ball and inside of it where they meet on its rim. `None` where
/// one of them has nothing to go on with there.
fn stitched(outer: Vec<Strand>, inner: Vec<Strand>, radius: f64) -> Option<Vec<Strand>> {
    let mut pools = [outer, inner];
    let mut lines = Vec::new();
    while let Some(first) = pools.iter().position(|pool| !pool.is_empty()) {
        let mut line = pools[first].pop()?;
        // On from one end, and then from the other.
        for _ in 0..2 {
            let mut last = first;
            while let Some(end) = line.rim[1] {
                let pool = &mut pools[1 - last];
                let far = |rim: Option<Point3>| rim.map_or(f64::INFINITY, |p| p.distance(end));
                let nearest = pool
                    .iter()
                    .enumerate()
                    .filter(|(_, strand)| strand.face == line.face)
                    .flat_map(|(i, strand)| [0, 1].map(|k| (far(strand.rim[k]), i, k)))
                    .min_by(|a, b| a.0.total_cmp(&b.0))
                    .filter(|&(off, ..)| off <= 0.25 * radius);
                if let Some((_, i, k)) = nearest {
                    let mut next = pool.swap_remove(i);
                    if k == 1 {
                        next.turn();
                    }
                    line.points.append(&mut next.points);
                    line.rim[1] = next.rim[1];
                    last = 1 - last;
                } else if last != first && far(line.rim[0]) <= 0.25 * radius {
                    // Back where it began.
                    line.points.push(line.points[0]);
                    line.rim = [None; 2];
                } else {
                    return None;
                }
            }
            line.turn();
        }
        lines.push(line);
    }
    Some(lines)
}

/// The cuts of one tip's cone with one face of the other solid, with the ball of `radius` around
/// the tip taken out of those from the meshes and the exact ones put in. Gives the crossings that
/// are to go, and those to come. `None` where the meshes show something else on the ball's rim.
fn led_in(
    crossings: &[Crossing],
    contact: &Contact<'_>,
    pair: impl Fn(usize) -> [usize; 2],
    surfaces: impl Fn([usize; 2]) -> [Surface; 2],
    radius: f64,
    tol: f64,
) -> Option<(Vec<usize>, Vec<Crossing>)> {
    let center = contact.tip.at;
    let (mut gone, mut outer) = (Vec::new(), Vec::new());
    for (index, (faces, (line, _, origin))) in crossings.iter().enumerate() {
        let mut around = contact.tip.faces.iter().map(|&(face, ..)| face);
        let Some(face) = around.find(|&face| pair(face) == *faces) else {
            continue;
        };
        if !matches!(origin, Origin::Meshes) {
            return None;
        }
        let Some(parts) = outside(line, center, radius) else {
            continue;
        };
        gone.push(index);
        for Outside { mut points, on_rim } in parts {
            let ends = [points[0], *points.last()?];
            let rim = [0, 1].map(|k| on_rim[k].then_some(ends[k]));
            // Nothing close behind the rim, where the meshes would lead back.
            let own = |p: &Point3| (0..2).any(|k| !on_rim[k] && ends[k] == *p);
            points.retain(|p| own(p) || p.distance(center) > 1.25 * radius);
            outer.push(Strand { face, points, rim });
        }
    }
    let inner = contact.pieces(radius)?.into_iter().map(
        |Piece {
             face,
             points,
             on_rim,
         }| {
            let ends = [points.first().copied(), points.last().copied()];
            Strand {
                face,
                points,
                rim: [0, 1].map(|k| ends[k].filter(|_| on_rim[k])),
            }
        },
    );
    let mut new = Vec::new();
    for Strand { face, points, .. } in stitched(outer, inner.collect(), radius)? {
        let faces = pair(face);
        let exact = |line: &PolylineCurve<Point3>| {
            let [surface0, surface1] = surfaces(faces);
            IntersectionCurveWithParameters::try_new(surface0, surface1, line.clone(), tol)
        };
        let whole = PolylineCurve(points);
        let found = exact(&whole)?;
        if whole.front() == center && whole.back() == center {
            // Out from the tip and back to it: two cuts, as one would be a loop on its own.
            let points = &found.leader().0;
            let middle = points.len() / 2;
            for half in [&points[..=middle], &points[middle..]] {
                let half = PolylineCurve(half.to_vec());
                let found = exact(&half)?;
                new.push((faces, (half, Some(found), Origin::Meshes)));
            }
        } else {
            new.push((faces, (whole, Some(found), Origin::Meshes)));
        }
    }
    Some((gone, new))
}

/// Puts the exact cuts in around the tips of cones that lie on a face of the other solid. An error
/// where the cuts from the meshes don't lead on from them, whatever the size of the ball: finer
/// meshes come closer, and those as they are would leave a part of the cone out.
pub(crate) fn lead_around_tips(
    crossings: &mut Vec<Crossing>,
    shells: [&Shell<Point3, Curve, Surface>; 2],
    tol: f64,
) -> Result<()> {
    for side in 0..2 {
        for tip in tips(shells[side]) {
            let pair = |face: usize, other: usize| {
                if side == 0 {
                    [face, other]
                } else {
                    [other, face]
                }
            };
            let mut others: Vec<usize> = crossings
                .iter()
                .filter(|(faces, _)| tip.faces.iter().any(|&(face, ..)| face == faces[side]))
                .map(|(faces, _)| faces[1 - side])
                .collect();
            others.sort_unstable();
            others.dedup();
            for other in others {
                let face: &Face<Point3, Curve, Surface> = &shells[1 - side][other];
                let surface = face.surface();
                let Some(contact) = Contact::new(&tip, &surface) else {
                    continue;
                };
                let Some(depth) = depth_within(tip.at, face, &surface) else {
                    continue;
                };
                let most = 0.9 * depth.min(tip.reach);
                if most <= 0.0 {
                    continue;
                }
                let surfaces =
                    |[a, b]: [usize; 2]| [shells[0][a].surface(), shells[1][b].surface()];
                // The smallest ball that the meshes are right about, as they are off by a part of
                // the tolerance whatever the distance from the tip.
                let (mut settled, mut differs) = (None, false);
                let steps = (0..40).map(|i| 0.5 * tol * 1.5f64.powi(i));
                for radius in steps.take_while(|&radius| radius < most).chain([most]) {
                    let found = led_in(
                        crossings,
                        &contact,
                        |f| pair(f, other),
                        surfaces,
                        radius,
                        tol,
                    );
                    let Some((gone, new)) = found else {
                        differs = true;
                        continue;
                    };
                    // Where the two surfaces nearly touch, the meshes can show a cut much closer to
                    // the tip than it is, and it isn't found on the surfaces then.
                    let missed = |(index, (faces, (line, exact, _))): (usize, &Crossing)| {
                        exact.is_none()
                            && !gone.contains(&index)
                            && tip
                                .faces
                                .iter()
                                .any(|&(face, ..)| pair(face, other) == *faces)
                            && line.iter().any(|p| p.distance(tip.at) < most)
                    };
                    let whole = !crossings.iter().enumerate().any(missed);
                    // Where neither shows a cut yet, one may still be just outside.
                    let some = !gone.is_empty() || !new.is_empty();
                    if some && (whole || settled.is_none()) {
                        settled = Some((gone, new));
                    }
                    if some && whole {
                        break;
                    }
                }
                if let Some((gone, new)) = settled {
                    for index in gone.into_iter().rev() {
                        crossings.remove(index);
                    }
                    crossings.extend(new);
                } else if differs {
                    let [a, b] = pair(tip.faces[0].0, other);
                    return Err(CoreError::InvalidParameter(format!(
                        "brep boolean failed at the tip of a cone: the cuts around it between faces ({a}, {b}) can't be made out"
                    )));
                }
            }
        }
    }
    Ok(())
}
