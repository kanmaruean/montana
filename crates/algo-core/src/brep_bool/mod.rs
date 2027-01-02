pub(crate) mod analytic;
mod closed_form;
mod collision;
mod coplanar;
mod divide;
#[cfg(test)]
mod hard_cases;
mod intersection;
mod loops;
mod multi;
mod outline;
mod pipe;
mod polyline;
mod sphere_cylinder;
mod tips;
mod turn;

use std::collections::{HashMap, HashSet};
use truck_meshalgo::prelude::{MeshedShape, PolygonMesh, RobustMeshableShape};
use truck_modeling::{
    BoundedCurve, Curve, InnerSpace, Matrix4, ParameterDivision1D, ParametricCurve,
    ParametricSurface, ParametricSurface3D, Point3, PolylineCurve, Solid, Surface, TOLERANCE,
    Vector3, builder,
};

use truck_topology::{EdgeID, Face, Shell};

use crate::brep::{MeshedShell, Outlines, mesh_faces, mesh_faces_apart, mesh_shell, weld_meshed_shells};
use crate::error::{CoreError, Result};
use crate::seal::surely_closes;
use crate::stop::{self, catch_failure};
use crate::surface_search::{mesh_by_truck, search_nearest_parameter};

use analytic::{AnalyticSurface, recognize_surface};
use coplanar::CoplanarInfo;
use divide::{
    ClassifiedShells, FaceClassification, FaceDomain, FacesClassification, divide_faces,
    shell_components_split_at, shell_connected_components,
};
use intersection::promote_solid_curves;
use loops::{LoopsStoreQuadruple, create_loops_stores};

pub(crate) use multi::union_all;
pub(crate) use outline::runs_along_itself;
pub(crate) use pipe::pipe_network_merged;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum BoolOp {
    Union,
    Intersection,
    Difference,
}

impl BoolOp {
    fn op_name(self) -> &'static str {
        match self {
            Self::Union => "brep_union",
            Self::Intersection => "brep_intersection",
            Self::Difference => "brep_difference",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct BBox3 {
    pub(crate) min: Point3,
    pub(crate) max: Point3,
}

impl BBox3 {
    pub(crate) fn empty() -> Self {
        Self {
            min: Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
            max: Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
        }
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.min.x > self.max.x || self.min.y > self.max.y || self.min.z > self.max.z
    }

    pub(crate) fn expand_point(&mut self, p: Point3) {
        self.min.x = self.min.x.min(p.x);
        self.min.y = self.min.y.min(p.y);
        self.min.z = self.min.z.min(p.z);
        self.max.x = self.max.x.max(p.x);
        self.max.y = self.max.y.max(p.y);
        self.max.z = self.max.z.max(p.z);
    }

    pub(crate) fn expand_pad(&mut self, pad: f64) {
        if !self.is_empty() && pad > 0.0 && pad.is_finite() {
            self.min.x -= pad;
            self.min.y -= pad;
            self.min.z -= pad;
            self.max.x += pad;
            self.max.y += pad;
            self.max.z += pad;
        }
    }

    pub(crate) fn contains_box(&self, other: &Self) -> bool {
        self.min.x <= other.min.x
            && self.min.y <= other.min.y
            && self.min.z <= other.min.z
            && other.max.x <= self.max.x
            && other.max.y <= self.max.y
            && other.max.z <= self.max.z
    }

    pub(crate) fn overlaps(&self, other: &Self, tol: f64) -> bool {
        if self.is_empty() || other.is_empty() {
            return false;
        }
        let pad = tol.max(0.0);
        self.min.x <= other.max.x + pad
            && other.min.x <= self.max.x + pad
            && self.min.y <= other.max.y + pad
            && other.min.y <= self.max.y + pad
            && self.min.z <= other.max.z + pad
            && other.min.z <= self.max.z + pad
    }

    pub(crate) fn merge(&self, other: &Self) -> Self {
        if self.is_empty() {
            return *other;
        }
        if other.is_empty() {
            return *self;
        }
        Self {
            min: Point3::new(
                self.min.x.min(other.min.x),
                self.min.y.min(other.min.y),
                self.min.z.min(other.min.z),
            ),
            max: Point3::new(
                self.max.x.max(other.max.x),
                self.max.y.max(other.max.y),
                self.max.z.max(other.max.z),
            ),
        }
    }

    pub(crate) fn translated(&self, delta: Vector3) -> Self {
        if self.is_empty() {
            return *self;
        }
        Self {
            min: self.min + delta,
            max: self.max + delta,
        }
    }

    pub(crate) fn from_polygon_mesh(mesh: &PolygonMesh) -> Self {
        let mut bbox = Self::empty();
        for &p in mesh.positions() {
            if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
                bbox.expand_point(p);
            }
        }
        bbox
    }

    pub(crate) fn from_solid(solid: &Solid) -> Result<Self> {
        let mut bbox = Self::empty();
        for v in solid.vertex_iter() {
            let p = v.point();
            if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                return Err(CoreError::NonFiniteCoordinate {
                    context: "brep solid vertex",
                });
            }
            bbox.expand_point(p);
        }
        if bbox.is_empty() {
            return Err(CoreError::InvalidParameter(
                "brep solid contains no vertices".into(),
            ));
        }

        let raw_diag = (bbox.max - bbox.min).magnitude();
        let diag = if raw_diag.is_finite() && raw_diag > 0.0 {
            raw_diag
        } else {
            1.0
        };
        let edge_tol = (diag * 0.02).clamp(1e-5, 0.5);
        let has_curved_edge = solid
            .edge_iter()
            .any(|e| !matches!(e.curve(), Curve::Line(_)));
        for edge in solid.edge_iter() {
            let curve = edge.curve();
            if let Curve::Line(_) = curve {
                continue;
            }
            if matches!(curve, Curve::IntersectionCurve(_)) {
                let (t0, t1) = curve.range_tuple();
                for step in 0..=8 {
                    let t = t0 + (t1 - t0) * (step as f64 / 8.0);
                    let p = curve.subs(t);
                    if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
                        bbox.expand_point(p);
                    }
                }
            } else {
                let (_, pts) = curve.parameter_division(curve.range_tuple(), edge_tol);
                for p in pts {
                    if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
                        bbox.expand_point(p);
                    }
                }
            }
        }

        let has_curved_surface = solid
            .face_iter()
            .any(|f| !matches!(f.surface(), Surface::Plane(_)));
        if has_curved_surface {
            let mesh_tol = (diag * 0.05).clamp(1e-5, 1.0);
            for shell in solid.boundaries() {
                let poly = mesh_by_truck(shell, mesh_tol).to_polygon();
                for &p in poly.positions() {
                    if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
                        bbox.expand_point(p);
                    }
                }
            }
            bbox.expand_pad(mesh_tol);
        } else if has_curved_edge {
            bbox.expand_pad(edge_tol);
        }

        Ok(bbox)
    }
}

const PROBE_DIRS: [(f64, f64, f64); 3] = [
    (0.5773502691896257, 0.4319105319784523, 0.6921401987451234),
    (-0.6180339887498949, 0.7236067977499789, 0.3077861045123456),
    (0.3819660112501051, -0.5257311121191336, 0.7611164839451234),
];

/// How close to `tol` a component is meshed to find points on it.
fn probe_tolerance(tol: f64) -> f64 {
    tol.max(1e-3)
}

/// The middles of the triangles of a mesh, the largest first, of the faces that `counts` takes.
fn middles(meshed: &MeshedShell, counts: impl Fn(&MeshedFace) -> bool) -> Vec<Point3> {
    let mut found: Vec<(f64, Point3)> = Vec::new();
    for face in meshed.face_iter().filter(|face| counts(face)) {
        let Some(mesh) = face.surface() else {
            continue;
        };
        for [a, b, c] in triangles(&mesh) {
            let area2 = (b - a).cross(c - a).magnitude2();
            if area2.is_finite() {
                let middle = Point3::new(
                    (a.x + b.x + c.x) / 3.0,
                    (a.y + b.y + c.y) / 3.0,
                    (a.z + b.z + c.z) / 3.0,
                );
                found.push((area2, middle));
            }
        }
    }
    found.sort_by(|(a, _), (b, _)| b.total_cmp(a));
    found.into_iter().map(|(_, middle)| middle).collect()
}

/// A component meshed to find points on it. A face narrower than the tolerance could mesh as the
/// rest of its surface, and the points then lie nowhere near it: thin faces are meshed as strips,
/// and [`face_mesh_within_bounds`] tells which still went astray.
fn probe_mesh(comp: &Shell<Point3, Curve, Surface>, probe_tol: f64) -> MeshedShell {
    let meshed = mesh_by_truck(comp, probe_tol);
    crate::thin_face::mesh_thin_faces(comp, &meshed, probe_tol);
    meshed
}

/// Points on a component to try it at: the middles of its triangles, the largest first. Without
/// any triangle, the middle of a face's corners.
fn interior_probe_points(comp: &Shell<Point3, Curve, Surface>, tol: f64) -> Vec<Point3> {
    let probe_tol = probe_tolerance(tol);
    let meshed = probe_mesh(comp, probe_tol);
    let points = middles(&meshed, |face| face_mesh_within_bounds(face, probe_tol));
    if !points.is_empty() {
        return points;
    }
    let points = middles(&meshed, |_| true);
    if !points.is_empty() {
        return points;
    }
    let points = middles(&comp.robust_triangulation(probe_tol), |_| true);
    if !points.is_empty() {
        return points;
    }

    for face in comp.face_iter() {
        let mut sum = Vector3::new(0.0, 0.0, 0.0);
        let mut n = 0usize;
        for v in face.vertex_iter() {
            sum += Vector3::new(v.point().x, v.point().y, v.point().z);
            n += 1;
        }
        if n > 0 {
            return vec![Point3::new(
                sum.x / n as f64,
                sum.y / n as f64,
                sum.z / n as f64,
            )];
        }
    }
    Vec::new()
}

fn best_interior_probe_point(comp: &Shell<Point3, Curve, Surface>, tol: f64) -> Option<Point3> {
    interior_probe_points(comp, tol).into_iter().next()
}

/// The triangles of a mesh, larger faces cut into fans.
fn triangles(mesh: &PolygonMesh) -> impl Iterator<Item = [Point3; 3]> + '_ {
    let pos = mesh.positions();
    mesh.face_iter().flat_map(move |face| {
        (2..face.len()).filter_map(move |i| {
            Some([
                *pos.get(face[0].pos)?,
                *pos.get(face[i - 1].pos)?,
                *pos.get(face[i].pos)?,
            ])
        })
    })
}

/// How far a point is from a surface given as triangles, or nothing when that is `floor` or less.
fn distance_over(pt: Point3, surface: &[[glam::DVec3; 3]], floor: f64) -> Option<f64> {
    stop::check();
    let pt = glam::DVec3::new(pt.x, pt.y, pt.z);
    let mut nearest = f64::INFINITY;
    for &triangle in surface {
        let [a, b, c] = triangle;
        let outside = (a.min(b).min(c) - pt).max(pt - a.max(b).max(c)).max(glam::DVec3::ZERO);
        if outside.length_squared() >= nearest * nearest {
            continue;
        }
        nearest = nearest.min(crate::collision::distance_to_triangle(pt, triangle));
        if nearest <= floor {
            return None;
        }
    }
    Some(nearest)
}

/// The first of `points` that is clear of the other solid's surface by more than `margin`, or
/// the one farthest from it, and how far that is. Where two solids touch, as a ball does the rod
/// of its radius around it, their meshes run in and out of each other, and a point there can look
/// inside or outside.
fn clear_of_surface(
    points: &[Point3],
    other_meshes: &[(PolygonMesh, bool)],
    margin: f64,
) -> Option<(Point3, f64)> {
    let glam = |p: Point3| glam::DVec3::new(p.x, p.y, p.z);
    let surface: Vec<[glam::DVec3; 3]> =
        other_meshes.iter().flat_map(|(mesh, _)| triangles(mesh)).map(|t| t.map(glam)).collect();
    let mut best = None;
    let mut farthest = -1.0;
    for &pt in points {
        if let Some(distance) = distance_over(pt, &surface, farthest) {
            (best, farthest) = (Some((pt, distance)), distance);
            if distance > margin {
                break;
            }
        }
    }
    best
}

/// How far a point has to be from the other solid's surface for its mesh to tell the side the
/// point is on: twice as far as the two meshes can be off together.
fn clear_margin(tol: f64) -> f64 {
    2.0 * (probe_tolerance(tol) + tol)
}

/// How often a ray from `pt` leaves a mesh, less how often it enters it.
///
/// Only signs are compared, and two triangles beside each other work out the same product for
/// the side they share, so no triangle is too small to count and no ray gets between two.
/// truck's own count leaves out triangles smaller than about 1e-6, whole meshes at times.
fn signed_crossings(mesh: &PolygonMesh, pt: Point3, dir: Vector3) -> isize {
    let mut crossings = 0;
    for triangle in triangles(mesh) {
        let [a, b, c] = triangle.map(|corner| corner - pt);
        let sides = [b.cross(c), c.cross(a), a.cross(b)].map(|side| side.dot(dir));
        let leaves = sides.iter().all(|&side| side > 0.0);
        if !leaves && !sides.iter().all(|&side| side < 0.0) {
            continue;
        }
        let ahead = a.dot(dir) * sides[0] + b.dot(dir) * sides[1] + c.dot(dir) * sides[2];
        if leaves && ahead > 0.0 {
            crossings += 1;
        } else if !leaves && ahead < 0.0 {
            crossings -= 1;
        }
    }
    crossings
}

fn is_point_inside_mesh(pt: Point3, other_meshes: &[(PolygonMesh, bool)]) -> bool {
    let mut inside_votes = 0usize;
    for &(dx, dy, dz) in &PROBE_DIRS {
        stop::check();
        let dir = Vector3::new(dx, dy, dz).normalize();
        let crossings: isize = other_meshes
            .iter()
            .map(|(mesh, oriented)| {
                let sign = if *oriented { 1 } else { -1 };
                sign * signed_crossings(mesh, pt, dir)
            })
            .sum();
        if crossings >= 1 {
            inside_votes += 1;
        }
    }
    inside_votes >= 2
}

fn is_component_inside_mesh(
    comp: &Shell<Point3, Curve, Surface>,
    other_meshes: &[(PolygonMesh, bool)],
    tol: f64,
) -> Result<bool> {
    let points = interior_probe_points(comp, tol);
    let clear = clear_of_surface(&points, other_meshes, clear_margin(tol));
    let (pt, _) = clear.ok_or_else(|| {
        CoreError::InvalidParameter(
            "brep boolean failed in classification: unknown component has no sample point".into(),
        )
    })?;
    Ok(is_point_inside_mesh(pt, other_meshes))
}

/// Whether the pieces cut from one solid lie on the side of the other they were put on.
///
/// The side comes from the direction in which the surfaces cross, which says little where they
/// barely meet, as in the tip of a cone, and the pieces beside it take over a wrong one. A point
/// well clear of the other solid settles it. A piece without such a point counts as right.
fn pieces_lie(
    inside: bool,
    pieces: &Shell<Point3, Curve, Surface>,
    other_meshes: &[(PolygonMesh, bool)],
    tol: f64,
) -> bool {
    let margin = clear_margin(tol);
    shell_connected_components(pieces).iter().all(|piece| {
        let probe_tol = probe_tolerance(tol);
        let on_piece = |face: &MeshedFace| face_mesh_within_bounds(face, probe_tol);
        let points = middles(&probe_mesh(piece, probe_tol), on_piece);
        clear_of_surface(&points, other_meshes, margin)
            .filter(|&(_, distance)| distance > margin)
            .is_none_or(|(pt, _)| is_point_inside_mesh(pt, other_meshes) == inside)
    })
}

fn classify_coplanar_subfaces(
    cls: &mut FacesClassification<Point3, Curve, Surface>,
    side: usize,
    coplanar: &CoplanarInfo,
    other_meshes: &[(PolygonMesh, bool)],
    tess_tol: f64,
) -> Result<()> {
    let boundary_tol = (TOLERANCE * 10.0).max(1e-5);
    let nudge = (tess_tol * 1e-3).clamp(1e-6, 1e-5);
    let candidates: Vec<_> = cls
        .faces()
        .iter()
        .filter_map(|face| {
            let orig_idx = cls.source_of(&face.id())?;
            let outward = coplanar.outward_normal(side, orig_idx)?;
            Some((face.clone(), orig_idx, outward))
        })
        .collect();

    for (face, orig_idx, outward) in candidates {
        let single: Shell<Point3, Curve, Surface> = Shell::from(vec![face.clone()]);
        let pt = best_interior_probe_point(&single, tess_tol).ok_or_else(|| {
            CoreError::InvalidParameter(
                "brep boolean failed in coplanar classification: sub-face has no sample point"
                    .into(),
            )
        })?;
        let status =
            if let Some(same_dir) = coplanar.classify_subface(side, orig_idx, pt, boundary_tol) {
                if same_dir {
                    FaceClassification::CoplanarSame
                } else {
                    FaceClassification::CoplanarOpposite
                }
            } else {
                let probe_pt = Point3::new(
                    pt.x - outward.x * nudge,
                    pt.y - outward.y * nudge,
                    pt.z - outward.z * nudge,
                );
                if is_point_inside_mesh(probe_pt, other_meshes) {
                    FaceClassification::And
                } else {
                    FaceClassification::Or
                }
            };
        cls.set_status(face.id(), status);
    }
    Ok(())
}

/// Marks the pieces of faces that lie on the same curved surface as a face of the other solid,
/// and inside that face, as shared with it: same way out or opposite.
fn classify_cosurface_subfaces(
    cls: &mut FacesClassification<Point3, Curve, Surface>,
    side: usize,
    cosurface: &[(usize, usize)],
    other_shell: &Shell<Point3, Curve, Surface>,
    tess_tol: f64,
) -> Result<()> {
    if cosurface.is_empty() {
        return Ok(());
    }
    let mut domains: HashMap<usize, Option<FaceDomain>> = HashMap::new();
    let faces: Vec<_> = cls.faces().iter().cloned().collect();
    for face in faces {
        let Some(orig_idx) = cls.source_of(&face.id()) else {
            continue;
        };
        let partners: Vec<usize> = cosurface
            .iter()
            .filter_map(|&(i0, i1)| match side {
                0 if i0 == orig_idx => Some(i1),
                1 if i1 == orig_idx => Some(i0),
                _ => None,
            })
            .collect();
        if partners.is_empty() {
            continue;
        }
        let single: Shell<Point3, Curve, Surface> = Shell::from(vec![face.clone()]);
        let Some(probe) = best_interior_probe_point(&single, tess_tol) else {
            continue;
        };
        let Some((pt, normal)) = outward_normal_at(&face, probe) else {
            continue;
        };
        for partner in partners {
            let other = &other_shell[partner];
            let inside = domains
                .entry(partner)
                .or_insert_with(|| FaceDomain::new(other, tess_tol))
                .as_ref()
                .is_some_and(|domain| domain.contains(pt));
            if !inside {
                continue;
            }
            let Some((_, other_normal)) = outward_normal_at(other, pt) else {
                continue;
            };
            let status = if normal.dot(other_normal) > 0.0 {
                FaceClassification::CoplanarSame
            } else {
                FaceClassification::CoplanarOpposite
            };
            cls.set_status(face.id(), status);
            break;
        }
    }
    Ok(())
}

/// The point of the face's surface nearest `pt`, and the face's outward normal there.
fn outward_normal_at(face: &Face<Point3, Curve, Surface>, pt: Point3) -> Option<(Point3, Vector3)> {
    let surface = face.surface();
    let (u, v) = search_nearest_parameter(&surface, pt, None, 100)?;
    let normal = surface.normal(u, v);
    let normal = if face.orientation() { normal } else { -normal };
    Some((surface.subs(u, v), normal))
}

fn classify_unknown_into(
    unknown: Shell<Point3, Curve, Surface>,
    other_meshes: &[(PolygonMesh, bool)],
    and_shell: &mut Shell<Point3, Curve, Surface>,
    or_shell: &mut Shell<Point3, Curve, Surface>,
    blocked: &HashSet<EdgeID<Curve>>,
    tol: f64,
) -> Result<()> {
    for comp in shell_components_split_at(&unknown, blocked) {
        if is_component_inside_mesh(&comp, other_meshes, tol)? {
            for face in comp.face_into_iter() {
                and_shell.push(face);
            }
        } else {
            for face in comp.face_into_iter() {
                or_shell.push(face);
            }
        }
    }
    Ok(())
}

/// What a boolean gives.
pub(crate) struct Found {
    pub solid: Solid,
    /// How far one of the two solids was moved to get it ([`boolean_with_shift`]); 0 for an exact
    /// result.
    pub moved_by: f64,
}

impl Found {
    fn exact(solid: Solid) -> Self {
        Self { solid, moved_by: 0.0 }
    }
}

/// A boolean of two solids as the user asks for one: the result of the first meshing is checked
/// for gaps and stray faces too, and solved another way when it has them.
pub(crate) fn boolean_checked(a: &Solid, b: &Solid, op: BoolOp, tol: f64) -> Result<Found> {
    boolean_with(a, b, op, tol, true)
}

/// A boolean of two solids inside a larger operation, such as merging a pipe network or
/// [`union_all`]. The result of the first meshing isn't meshed to see that it closes, which on a
/// growing union costs more than the booleans themselves. It is only looked at for outlines that
/// cross themselves: that takes next to no time, and a later union at that place would fail in
/// every way there is, which on a large joint takes minutes.
pub(crate) fn boolean(a: &Solid, b: &Solid, op: BoolOp, tol: f64) -> Result<Found> {
    boolean_with(a, b, op, tol, false)
}

fn boolean_with(a: &Solid, b: &Solid, op: BoolOp, tol: f64, check_first: bool) -> Result<Found> {
    if !tol.is_finite() || tol <= 0.0 {
        return Err(CoreError::InvalidParameter(format!(
            "{} failed: tolerance must be finite and > 0, got {tol}",
            op.op_name()
        )));
    }
    if a.boundaries().is_empty() || b.boundaries().is_empty() {
        return Err(CoreError::InvalidParameter(format!(
            "{} failed: input solid has no boundary shells",
            op.op_name()
        )));
    }

    let bbox_a = BBox3::from_solid(a)?;
    let bbox_b = BBox3::from_solid(b)?;
    if !bbox_a.overlaps(&bbox_b, tol) {
        return match op {
            BoolOp::Union => {
                let mut boundaries =
                    Vec::with_capacity(a.boundaries().len() + b.boundaries().len());
                boundaries.extend(a.boundaries().iter().cloned());
                boundaries.extend(b.boundaries().iter().cloned());
                let solid = Solid::try_new(boundaries).map_err(|e| {
                    CoreError::InvalidParameter(format!(
                        "brep_union failed combining disjoint shells: {e}"
                    ))
                })?;
                maybe_promote(solid, tol).map(Found::exact)
            }
            BoolOp::Difference => Ok(Found::exact(a.clone())),
            BoolOp::Intersection => Err(CoreError::InvalidParameter(
                "brep_intersection failed: solids are disjoint (empty intersection)".into(),
            )),
        };
    }

    let min_diag = (bbox_a.max - bbox_a.min)
        .magnitude()
        .min((bbox_b.max - bbox_b.min).magnitude());
    if min_diag.is_finite() && min_diag > 1e-9 && min_diag < 0.25 {
        let exp = (2.0 / min_diag).log2().ceil().clamp(1.0, 17.0) as i32;
        let scale = 2.0_f64.powi(exp);
        let inv_scale = 2.0_f64.powi(-exp);
        let merged = bbox_a.merge(&bbox_b);
        let pivot = Vector3::new(
            (merged.min.x + merged.max.x) * 0.5,
            (merged.min.y + merged.max.y) * 0.5,
            (merged.min.z + merged.max.z) * 0.5,
        );
        let up = Matrix4::from_scale(scale) * Matrix4::from_translation(-pivot);
        let down = Matrix4::from_translation(pivot) * Matrix4::from_scale(inv_scale);
        let sa = builder::transformed(a, up);
        let sb = builder::transformed(b, up);
        let scaled_tol = (tol * scale).min(0.05);
        let found = boolean_at_scale(&sa, &sb, op, scaled_tol, check_first)?;
        return Ok(Found {
            solid: builder::transformed(&found.solid, down),
            moved_by: found.moved_by * inv_scale,
        });
    }

    boolean_at_scale(a, b, op, tol, check_first)
}

/// How the two solids are meshed to find where their faces cross.
///
/// The crossings come from intersecting tessellations, and when the two meshes line up exactly
/// (a mesh row lying in the other solid's flat face, a vertex sitting on a seam) the mesh
/// intersection comes back broken. The exact result does not depend on the meshes, so a failed
/// attempt is repeated with finer meshes or with the second mesh nudged by a tiny fraction of
/// the tolerance, which breaks those exact alignments.
#[derive(Clone, Copy)]
struct MeshAttempt {
    /// Multiplier on the tessellation tolerance.
    refine: f64,
    /// Offset of the second mesh, as a fraction of the tolerance.
    nudge: f64,
    /// Whether cuts along lines and conics come from their closed form instead of the meshes.
    closed_form: bool,
}

const MESH_ATTEMPTS: [MeshAttempt; 6] = [
    MeshAttempt {
        refine: 1.0,
        nudge: 0.0,
        closed_form: false,
    },
    MeshAttempt {
        refine: 0.5,
        nudge: 0.0,
        closed_form: false,
    },
    MeshAttempt {
        refine: 1.0,
        nudge: 1e-4,
        closed_form: false,
    },
    MeshAttempt {
        refine: 0.25,
        nudge: 0.0,
        closed_form: false,
    },
    MeshAttempt {
        refine: 0.5,
        nudge: 1e-4,
        closed_form: false,
    },
    MeshAttempt {
        refine: 0.5,
        nudge: 0.0,
        closed_form: true,
    },
];

/// Why one meshing attempt gave no solid.
enum AttemptError {
    /// The result is genuinely empty: another meshing would say the same.
    Empty(CoreError),
    /// The pipeline broke down, possibly because of how the meshes lined up.
    Failed(CoreError),
}

fn boolean_at_scale(
    a: &Solid,
    b: &Solid,
    op: BoolOp,
    tol: f64,
    check_first: bool,
) -> Result<Found> {
    let mut rough = None;
    let crossing = CrossingCheck::new(a, b, tol);
    let first_error = match boolean_with_meshes(
        a,
        b,
        op,
        tol,
        &MESH_ATTEMPTS,
        check_first,
        &mut rough,
        &crossing,
        false,
    ) {
        Ok(solid) => {
            let better = has_cap_sliver(a, b, &solid, tol)
                .then(|| boolean_with_turn(a, b, op, tol, &crossing))
                .flatten();
            return Ok(Found::exact(better.unwrap_or(solid)));
        }
        Err(AttemptError::Empty(e)) => return Err(e),
        Err(AttemptError::Failed(e)) => e,
    };
    if let Some(solid) = boolean_with_turn(a, b, op, tol, &crossing) {
        return Ok(Found::exact(solid));
    }
    if let Some(solid) = boolean_at_finer_tolerance(a, b, op, tol, &crossing) {
        return Ok(Found::exact(solid));
    }
    if let Some(result) = boolean_with_shift(a, b, op, tol, &crossing) {
        return result;
    }
    // Nothing better: keep the first meshing's result, gaps and all, as before these checks.
    rough.map(Found::exact).ok_or(first_error)
}

/// Runs the meshing attempts in order and returns the first sound result. Of the first attempt's
/// result only the outlines are checked without `check_first`; when it fails the check, it is kept
/// in `rough`.
///
/// Once a meshing has failed (here, or in an earlier pass when `after_failure` is set), an
/// attempt that finds no crossing at all, an uncut result or an empty one, is taken only when
/// the surfaces do not clearly cross: at fine tolerances a finer meshing can miss the crossing
/// that a coarser one saw but could not close.
#[allow(clippy::too_many_arguments)]
fn boolean_with_meshes(
    a: &Solid,
    b: &Solid,
    op: BoolOp,
    tol: f64,
    attempts: &[MeshAttempt],
    check_first: bool,
    rough: &mut Option<Solid>,
    crossing: &CrossingCheck,
    after_failure: bool,
) -> std::result::Result<Solid, AttemptError> {
    let mut first_error = None;
    for (index, &attempt) in attempts.iter().enumerate() {
        let suspect = after_failure || first_error.is_some();
        let check = index > 0 || check_first;
        let is_good = |solid: &Solid| {
            if check {
                result_is_sound(solid, tol)
            } else {
                !outline::crosses_itself(solid, outline_clear(tol))
            }
        };
        // truck panics on some of what badly lined up meshes give it. Other meshes don't.
        let tried = catch_failure(|| boolean_attempt(a, b, op, tol, attempt, check));
        match tried.unwrap_or_else(|_| {
            let what = format!("{} failed: the solids can't be cut along each other", op.op_name());
            Err(AttemptError::Failed(CoreError::InvalidParameter(what)))
        }) {
            // Mesh alignments can also leave a solid that passes the topology checks but has
            // gaps, or a sliver face that meshes as the rest of its surface.
            Ok(solid) if !is_good(&solid) => {
                if index == 0 {
                    *rough = Some(solid);
                }
            }
            Ok(solid) if suspect && cuts_nothing(a, b, &solid) && crossing.surfaces_cross() => {}
            Ok(solid) => return Ok(solid),
            Err(AttemptError::Empty(_)) if suspect && crossing.surfaces_cross() => {}
            Err(AttemptError::Empty(e)) => return Err(AttemptError::Empty(e)),
            Err(AttemptError::Failed(e)) => {
                first_error.get_or_insert(e);
            }
        }
    }
    Err(AttemptError::Failed(first_error.unwrap_or_else(|| {
        CoreError::InvalidParameter(format!(
            "{} failed: the result does not close up",
            op.op_name()
        ))
    })))
}

/// Whether every edge of `result` is an edge of `a` or `b`: no face of either solid was cut.
fn cuts_nothing(a: &Solid, b: &Solid, result: &Solid) -> bool {
    let input: HashSet<_> = a.edge_iter().chain(b.edge_iter()).map(|e| e.id()).collect();
    result.edge_iter().all(|e| input.contains(&e.id()))
}

/// Whether the surfaces of two solids clearly cross, worked out once and only when asked.
struct CrossingCheck<'a> {
    a: &'a Solid,
    b: &'a Solid,
    tol: f64,
    result: std::cell::OnceCell<bool>,
}

impl<'a> CrossingCheck<'a> {
    fn new(a: &'a Solid, b: &'a Solid, tol: f64) -> Self {
        Self {
            a,
            b,
            tol,
            result: std::cell::OnceCell::new(),
        }
    }

    /// Whether an earlier call already found the surfaces crossing; works nothing out itself.
    fn known_to_cross(&self) -> bool {
        self.result.get() == Some(&true)
    }

    fn surfaces_cross(&self) -> bool {
        *self
            .result
            .get_or_init(|| surfaces_cross(self.a, self.b, self.tol))
    }
}

/// Whether some point of one solid's surface lies well inside the other solid and another well
/// outside it, from meshes of both: the surfaces then cross, so the exact result cuts faces.
///
/// "Well" is farther than the meshes' own error plus the tolerance, so solids that only touch
/// (a box face tangent to a cylinder) or one inside the other do not count. When either solid
/// cannot be meshed closed this says no, which keeps the result the meshing gave.
fn surfaces_cross(a: &Solid, b: &Solid, tol: f64) -> bool {
    let meshed = |solid: &Solid| {
        let (lo, hi) = crate::brep::vertex_bounds(solid);
        let chord = ((hi - lo).length() * 1e-3).max(crate::brep::Brep::MIN_TESSELLATION_TOL);
        let (vertices, faces) = crate::brep::tessellate_solid(solid, chord).ok()?;
        let mesh = crate::geometry::Mesh::new(vertices.clone(), faces).ok()?;
        let inside = crate::lattice::Solid::from_mesh(&mesh).ok()?;
        Some((vertices, inside, chord))
    };
    let (Some((points_a, shape_a, chord_a)), Some((points_b, shape_b, chord_b))) =
        (meshed(a), meshed(b))
    else {
        return false;
    };
    let both_sides = |points: &[glam::DVec3], shape: &crate::lattice::Solid, chord: f64| {
        let margin = 2.0 * (chord + tol);
        let (mut inside, mut outside) = (false, false);
        for &p in points {
            if inside && outside {
                break;
            }
            if shape.is_on_surface(p, margin) {
                continue;
            }
            if shape.contains(p) {
                inside = true;
            } else {
                outside = true;
            }
        }
        inside && outside
    };
    both_sides(&points_b, &shape_a, chord_a) || both_sides(&points_a, &shape_b, chord_b)
}

/// How far the second solid is moved when no meshing works, as fractions of the tolerance, and
/// how the two solids are meshed for it. The last step meshes finely enough that a contact moved
/// apart by the offset also shows apart in the meshes; it is slow, so it comes last.
const SHIFT_STEPS: [(f64, &[MeshAttempt]); 3] = [
    (0.02, &MESH_ATTEMPTS_COARSE),
    (0.1, &MESH_ATTEMPTS_COARSE),
    (
        0.1,
        &[MeshAttempt {
            refine: 0.05,
            nudge: 0.0,
            closed_form: false,
        }],
    ),
];

const MESH_ATTEMPTS_COARSE: [MeshAttempt; 1] = [MESH_ATTEMPTS[0]];

/// Directions of those offsets: three along no axis or face, then the axes, which keep faces
/// that lie in axis planes in their planes.
const SHIFT_DIRECTIONS: [[f64; 3]; 6] = [
    [0.31, 0.58, 0.74],
    [-0.62, 0.27, 0.71],
    [0.55, -0.73, 0.38],
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, 0.0, 1.0],
];

/// Solves the boolean with the second solid moved by a small fraction of the tolerance.
///
/// When faces of the two solids touch without crossing (a box face tangent to a cylinder, two
/// cylinders touching along a line), the exact contact is too fine for the mesh-based crossing
/// search and every meshing fails. Moving one solid by much less than the tolerance turns the
/// contact into a clear crossing or a clear gap, and the result is still within the tolerance of
/// the exact one. It isn't exact, so it says how far the solid was moved.
///
/// Each offset is tried both ways and the side with fewer faces wins: that is the side where the
/// contact disappears instead of leaving a sliver. A union first keeps the side with fewer
/// pieces, so solids that overlap by less than the offset are not pulled apart.
fn boolean_with_shift(
    a: &Solid,
    b: &Solid,
    op: BoolOp,
    tol: f64,
    crossing: &CrossingCheck,
) -> Option<Result<Found>> {
    for (index, (step, attempts)) in SHIFT_STEPS.into_iter().enumerate() {
        // The last, slow step pulls a touching contact apart. Surfaces already seen to cross
        // well past the tolerance do not just touch, so it cannot help them.
        if index == SHIFT_STEPS.len() - 1 && crossing.known_to_cross() {
            break;
        }
        for [x, y, z] in SHIFT_DIRECTIONS {
            let offset = Vector3::new(x, y, z).normalize() * (step * tol);
            let mut best: Option<((usize, usize), Result<Solid>)> = None;
            for offset in [offset, -offset] {
                let moved = builder::transformed(b, Matrix4::from_translation(offset));
                let candidate = match boolean_with_meshes(
                    a, &moved, op, tol, attempts, true, &mut None, crossing, true,
                ) {
                    Ok(solid) => {
                        let pieces = match op {
                            BoolOp::Union => solid.boundaries().len(),
                            _ => 0,
                        };
                        ((pieces, solid.face_iter().count()), Ok(solid))
                    }
                    // The solids only touch there: the exact result is empty.
                    Err(AttemptError::Empty(e)) => ((0, 0), Err(e)),
                    Err(AttemptError::Failed(_)) => continue,
                };
                if best.as_ref().is_none_or(|(rank, _)| candidate.0 < *rank) {
                    best = Some(candidate);
                }
            }
            if let Some((_, result)) = best {
                let moved_by = step * tol;
                return Some(match result {
                    Ok(solid) => Ok(Found { solid, moved_by }),
                    Err(CoreError::InvalidParameter(what)) => Err(CoreError::InvalidParameter(format!(
                        "{what}; this isn't exact: it was found with one solid moved by {moved_by:.1e}, so something thinner than that can be left"
                    ))),
                    Err(e) => Err(e),
                });
            }
        }
    }
    None
}

/// Solves the boolean with the seams of round solids turned to other places. Their shapes stay
/// the same, so unlike with [`boolean_with_shift`] the result is exact.
fn boolean_with_turn(
    a: &Solid,
    b: &Solid,
    op: BoolOp,
    tol: f64,
    crossing: &CrossingCheck,
) -> Option<Solid> {
    let (round_a, round_b) = (turn::round(a), turn::round(b));
    turn::TURNS.iter().find_map(|&[by_a, by_b]| {
        let turned = |solid, round: Option<turn::Round>, by: f64| {
            round.filter(|_| by != 0.0).map(|round| turn::turned(solid, round, by))
        };
        let (new_a, new_b) = (turned(a, round_a, by_a), turned(b, round_b, by_b));
        if new_a.is_none() && new_b.is_none() {
            return None;
        }
        let (a, b) = (new_a.as_ref().unwrap_or(a), new_b.as_ref().unwrap_or(b));
        let attempts = &MESH_ATTEMPTS_COARSE;
        boolean_with_meshes(a, b, op, tol, attempts, true, &mut None, crossing, true).ok()
    })
}

/// Fractions of the tolerance tried when no meshing works, before moving the second solid.
const FINER_TOLERANCES: [f64; 2] = [0.25, 0.1];

/// Solves the boolean again with every tolerance of the pipeline made finer.
///
/// When faces of the two solids come within the tolerance of each other without touching (a
/// box face 0.008 from a cylinder's side at a tolerance of 0.01), the meshes cannot tell whether
/// they cross, and moving one solid by a fraction of the tolerance does not change that. At a
/// finer tolerance the gap or the overlap shows clearly and the exact result comes out, with a
/// narrow face where the solids nearly touch. It runs before the shift: a few finer attempts
/// cost much less than a dozen shifted ones, above all on large solids such as pipe networks.
fn boolean_at_finer_tolerance(
    a: &Solid,
    b: &Solid,
    op: BoolOp,
    tol: f64,
    crossing: &CrossingCheck,
) -> Option<Solid> {
    FINER_TOLERANCES.iter().find_map(|&fraction| {
        let fine = tol * fraction;
        if fine < TOLERANCE * 10.0 {
            return None;
        }
        boolean_with_meshes(
            a,
            b,
            op,
            fine,
            &MESH_ATTEMPTS[..3],
            true,
            &mut None,
            crossing,
            true,
        )
        .ok()
    })
}

/// How far the outline of a face may run past itself, as a fraction of the tolerance: about as
/// far as the curves a boolean writes are off the exact ones.
const OUTLINE_CLEAR: f64 = 0.03;

/// How far the outline of a face may run past itself in the result of a boolean at a tolerance.
fn outline_clear(tol: f64) -> f64 {
    (OUTLINE_CLEAR * tol).max(TOLERANCE * 10.0)
}

/// Whether the solid meshes the way export and preview will see it: closed, with every face's
/// mesh near the face's own boundary, and no face's outline crosses itself.
fn result_is_sound(solid: &Solid, tol: f64) -> bool {
    let (lo, hi) = crate::brep::vertex_bounds(solid);
    // The finer of the boolean's tolerance and the automatic preview tessellation, and a much
    // finer one: gaps along a short or grazing edge often show at one tolerance only.
    let tolerance = tol.min((hi - lo).length() * 2e-3).max(TOLERANCE * 10.0);
    let fine = (tolerance * 0.2).max(TOLERANCE * 10.0);
    let clear = outline_clear(tol);
    if outline::crosses_itself(solid, clear) {
        return false;
    }
    // Where the faces' rims don't tell, the whole mesh does.
    let sound = surely_closes(solid, tolerance) || {
        let meshed = mesh_faces(solid, tolerance);
        meshed.iter().all(|shell| faces_mesh_within_bounds(shell, tolerance))
            && closes(solid, &meshed, tolerance, clear)
    };
    sound
        // At fine tolerances both meshings stop at the same floor, and the second would only
        // repeat the first: on a solid a unit across at 1e-5 that costs some ten seconds.
        && (fine > tolerance * (1.0 - 1e-9)
            || surely_closes(solid, fine)
            || closes(solid, &mesh_faces(solid, fine), fine, clear))
}

/// Whether the faces' meshes make one without gaps. If they don't, that can be the mesher's fault,
/// so they are mended as [`crate::Brep::to_mesh`] does: triangles without area turned over, parts
/// of outlines that were missed added, and edges parted that run closer together than the
/// tolerance. An outline that runs along itself would close with those too, but is no part of a
/// sound solid, and the next boolean there could fail.
fn closes(solid: &Solid, meshed: &[MeshedShell], tolerance: f64, clear: f64) -> bool {
    let is_watertight = |vertices, faces| {
        crate::geometry::Mesh::new(vertices, faces).is_ok_and(|mesh| mesh.stats().is_watertight)
    };
    let welded = |meshed: &[MeshedShell]| weld_meshed_shells(solid, meshed);
    if welded(meshed).is_ok_and(|(vertices, faces)| is_watertight(vertices, faces)) {
        return true;
    }
    if runs_along_itself(solid, clear) {
        return false;
    }
    let mended = |meshed: &[MeshedShell]| {
        welded(meshed).is_ok_and(|(vertices, mut faces)| {
            crate::flat_triangles::turn_over(&vertices, &mut faces);
            is_watertight(vertices, faces)
        })
    };
    let whole = || {
        for (shell, meshed) in solid.boundaries().iter().zip(meshed) {
            crate::whole_outline::mesh_whole_outlines(shell, meshed, tolerance);
        }
        mended(meshed)
    };
    let apart = || mesh_faces_apart(solid, tolerance, Outlines::Whole);
    mended(meshed) || whole() || apart().is_some_and(|meshed| mended(&meshed))
}

pub(crate) type MeshedFace = Face<Point3, PolylineCurve<Point3>, Option<PolygonMesh>>;

/// Whether every face's mesh stays near the face's own boundary.
fn faces_mesh_within_bounds(shell: &MeshedShell, tolerance: f64) -> bool {
    shell.face_iter().all(|face| face_mesh_within_bounds(face, tolerance))
}

/// Whether a face's mesh stays near the face's own boundary.
///
/// A sliver face (two edges a hair apart along a seam) can be meshed as the rest of its surface
/// instead of the sliver, which closes up but adds a whole surface's worth of volume.
pub(crate) fn face_mesh_within_bounds(face: &MeshedFace, tolerance: f64) -> bool {
    let Some(mesh) = face.surface() else {
        return true;
    };
    let mut bounds = BBox3::empty();
    for edge in face.edge_iter() {
        for &p in edge.curve().iter() {
            bounds.expand_point(p);
        }
    }
    if bounds.is_empty() {
        return true;
    }
    // A face can bulge past its boundary, as a spherical cap does past its rim, but not by more
    // than the boundary's own size.
    let mut allowed = bounds;
    allowed.expand_pad((bounds.max - bounds.min).magnitude() + tolerance * 4.0);
    let mut mesh_bounds = BBox3::empty();
    for &p in mesh.positions() {
        mesh_bounds.expand_point(p);
    }
    mesh_bounds.is_empty() || allowed.contains_box(&mesh_bounds)
}

fn boolean_attempt(
    a: &Solid,
    b: &Solid,
    op: BoolOp,
    tol: f64,
    attempt: MeshAttempt,
    check: bool,
) -> std::result::Result<Solid, AttemptError> {
    let tess_tol = tol.max(TOLERANCE * 10.0);
    let shell0: Shell<Point3, Curve, Surface> = a.face_iter().cloned().collect();
    let shell1: Shell<Point3, Curve, Surface> = b.face_iter().cloned().collect();

    let poly_shell0 = mesh_shell(&shell0, tess_tol * attempt.refine);
    let poly_shell1 = mesh_shell(&shell1, tess_tol * attempt.refine);
    // A direction along no axis or face, so the nudge cannot create new alignments.
    let nudge = Vector3::new(std::f64::consts::FRAC_1_PI, 0.58, 0.74) * (tess_tol * attempt.nudge);

    let failed = AttemptError::Failed;
    let LoopsStoreQuadruple {
        geom_loops_store0: loops_store0,
        geom_loops_store1: loops_store1,
        coplanar,
        cosurface,
        contact_edges,
    } = create_loops_stores(
        &shell0,
        &poly_shell0,
        &shell1,
        &poly_shell1,
        tess_tol,
        nudge,
        attempt.closed_form,
    )
    .map_err(failed)?;

    let meshes1: Vec<(PolygonMesh, bool)> = poly_shell1
        .face_iter()
        .filter_map(|f| f.surface().map(|mesh| (mesh, f.orientation())))
        .collect();
    let meshes0: Vec<(PolygonMesh, bool)> = poly_shell0
        .face_iter()
        .filter_map(|f| f.surface().map(|mesh| (mesh, f.orientation())))
        .collect();

    let flags0 = coplanar.coplanar_flags0();
    let flags1 = coplanar.coplanar_flags1();

    let mut cls0 = divide_faces(&shell0, &loops_store0, &flags0, tess_tol).map_err(failed)?;
    classify_coplanar_subfaces(&mut cls0, 0, &coplanar, &meshes1, tess_tol).map_err(failed)?;
    classify_cosurface_subfaces(&mut cls0, 0, &cosurface, &shell1, tess_tol).map_err(failed)?;
    cls0.integrate_by_component(&contact_edges);

    let mut cls1 = divide_faces(&shell1, &loops_store1, &flags1, tess_tol).map_err(failed)?;
    classify_coplanar_subfaces(&mut cls1, 1, &coplanar, &meshes0, tess_tol).map_err(failed)?;
    classify_cosurface_subfaces(&mut cls1, 1, &cosurface, &shell0, tess_tol).map_err(failed)?;
    cls1.integrate_by_component(&contact_edges);

    let mut s0: ClassifiedShells<Point3, Curve, Surface> = cls0.partition_shells();
    let mut s1: ClassifiedShells<Point3, Curve, Surface> = cls1.partition_shells();

    if check
        && !(pieces_lie(true, &s0.and, &meshes1, tess_tol)
            && pieces_lie(false, &s0.or, &meshes1, tess_tol)
            && pieces_lie(true, &s1.and, &meshes0, tess_tol)
            && pieces_lie(false, &s1.or, &meshes0, tess_tol))
    {
        return Err(failed(CoreError::InvalidParameter(format!(
            "{} failed: the surfaces barely meet, and the parts inside and outside can't be told apart",
            op.op_name()
        ))));
    }

    if !s0.unknown.is_empty() {
        classify_unknown_into(
            s0.unknown,
            &meshes1,
            &mut s0.and,
            &mut s0.or,
            &contact_edges,
            tess_tol,
        )
        .map_err(failed)?;
    }
    if !s1.unknown.is_empty() {
        classify_unknown_into(
            s1.unknown,
            &meshes0,
            &mut s1.and,
            &mut s1.or,
            &contact_edges,
            tess_tol,
        )
        .map_err(failed)?;
    }

    let mut combined = Shell::new();
    match op {
        BoolOp::Union => {
            combined.append(&mut s0.or);
            combined.append(&mut s1.or);
            combined.append(&mut s0.coplanar_same);
        }
        BoolOp::Intersection => {
            combined.append(&mut s0.and);
            combined.append(&mut s1.and);
            combined.append(&mut s0.coplanar_same);
        }
        BoolOp::Difference => {
            combined.append(&mut s0.or);
            combined.append(&mut s0.coplanar_opposite);
            for face in s1.and.face_into_iter() {
                combined.push(face.inverse());
            }
        }
    }

    let mut components = shell_connected_components(&combined);
    if op == BoolOp::Difference {
        components.retain(|component| !is_pole_lens(component));
    }
    if components.is_empty() {
        return Err(AttemptError::Empty(CoreError::InvalidParameter(match op {
            BoolOp::Intersection => {
                "brep_intersection failed: solids have empty intersection".into()
            }
            BoolOp::Difference => {
                "brep_difference failed: base solid is completely contained inside cutter (empty result)".into()
            }
            BoolOp::Union => "brep_union failed: resulting shell is empty".into(),
        })));
    }

    let solid = Solid::try_new(components)
        .map_err(|e| {
            CoreError::InvalidParameter(format!(
                "{} failed constructing manifold solid: {e}",
                op.op_name()
            ))
        })
        .map_err(failed)?;

    maybe_promote(solid, tess_tol).map_err(failed)
}

/// Whether a face of the other solid shows as a sliver beside the flat cap at the pole of a ball,
/// as the end of a rod does with a ball of the rod's radius on it. It is no part of the shape,
/// and later booleans fail on it; with the ball turned it is gone.
fn has_cap_sliver(a: &Solid, b: &Solid, result: &Solid, tol: f64) -> bool {
    let is_ball = |solid| matches!(turn::round(solid), Some(turn::Round::Ball(_)));
    if !is_ball(a) && !is_ball(b) {
        return false;
    }
    result.face_iter().any(|face| {
        if !matches!(face.surface(), Surface::Plane(_)) {
            return false;
        }
        let points: Vec<Point3> = face
            .absolute_boundaries()
            .iter()
            .flat_map(|wire| wire.edge_iter())
            .flat_map(|edge| points_along(&edge.curve()))
            .collect();
        let farthest = |from: Point3| {
            let off = |p: &Point3| (p - from).magnitude();
            points.iter().copied().max_by(|p, q| off(p).total_cmp(&off(q))).unwrap_or(from)
        };
        let Some(&first) = points.first() else {
            return false;
        };
        let from = farthest(first);
        let along = farthest(from) - from;
        let width = 0.1 * tol * along.magnitude();
        points.iter().all(|p| (p - from).cross(along).magnitude() < width)
    })
}

/// Points of a curve: its ends and three between them.
fn points_along(curve: &Curve) -> [Point3; 5] {
    let (t0, t1) = curve.range_tuple();
    [0.0, 0.25, 0.5, 0.75, 1.0].map(|part| curve.subs(t0 + (t1 - t0) * part))
}

/// Whether a piece is only what lies between the flat cap at the pole of one ball and another ball
/// in the same place that is turned: no part of either shape, but of how balls are built.
fn is_pole_lens(piece: &Shell<Point3, Curve, Surface>) -> bool {
    let surfaces = piece.face_iter().map(|face| recognize_surface(&face.surface()));
    let Some(surfaces) = surfaces.collect::<Option<Vec<_>>>() else {
        return false;
    };
    let ball = surfaces.iter().find_map(|surface| match *surface {
        AnalyticSurface::Sphere { center, radius, .. } => Some((center, radius)),
        _ => None,
    });
    let Some((center, radius)) = ball else {
        return false;
    };
    let near = 1e-6 * radius;
    // The way out to each cap, and how far off the center it is.
    let mut caps = Vec::new();
    for surface in surfaces {
        match surface {
            AnalyticSurface::Sphere { center: c, radius: r, .. }
                if c.distance(center) <= near && (r - radius).abs() <= near => {}
            AnalyticSurface::Plane { origin, normal } => {
                let off = (origin - center).dot(normal);
                let rim = (radius * radius - off * off).max(0.0).sqrt();
                if (rim - radius * crate::brep::POLE_CAP).abs() > near {
                    return false;
                }
                caps.push((normal * off.signum(), off.abs()));
            }
            _ => return false,
        }
    }
    // All of it lies beyond one of them. A whole ball has two caps, and lies between them.
    let points: Vec<Point3> =
        piece.edge_iter().flat_map(|edge| points_along(&edge.curve())).collect();
    caps.iter().any(|&(out, off)| {
        let beyond = |p: &Point3| (glam::DVec3::new(p.x, p.y, p.z) - center).dot(out) >= off - near;
        points.iter().all(beyond)
    })
}

fn maybe_promote(solid: Solid, tol: f64) -> Result<Solid> {
    if solid
        .edge_iter()
        .any(|e| matches!(e.curve(), Curve::IntersectionCurve(_)))
    {
        promote_solid_curves(&solid, tol)
    } else {
        Ok(solid)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brep::Brep;
    use glam::DVec3;

    /// Volumes of `a` − `b`, `a` ∩ `b` and `a` ∪ `b`, whose meshes must close and add up.
    fn volumes(a: &Brep, b: &Brep, tol: f64, case: &str) -> [f64; 3] {
        let volume = |solid: &Brep| {
            let mesh = solid.to_mesh(tol).unwrap();
            assert!(mesh.stats().is_watertight, "{case}");
            let corner = |i: u32| mesh.vertices()[i as usize];
            mesh.faces()
                .iter()
                .map(|f| corner(f[0]).dot(corner(f[1]).cross(corner(f[2]))) / 6.0)
                .sum::<f64>()
        };
        let results = [
            a.difference(b, tol),
            a.intersection(b, tol),
            a.union(b, tol),
        ]
        .map(|r| volume(&r.unwrap_or_else(|e| panic!("{case}: {e}"))));
        let [cut, shared, both] = results;
        let (whole, tool) = (volume(a), volume(b));
        assert!(
            (cut + shared - whole).abs() < 0.01 * whole,
            "{case}: {results:?} of {whole}"
        );
        assert!(
            (both + shared - whole - tool).abs() < 0.01 * whole,
            "{case}: {results:?}"
        );
        results
    }

    fn turned(profile: &[(f64, f64)], size: f64) -> Brep {
        let points = profile
            .iter()
            .map(|&(r, z)| DVec3::new(r, 0.0, z) * size)
            .collect();
        let outline = crate::geometry::Polyline::new(points, true).unwrap();
        Brep::revolve_curve(&outline, DVec3::ZERO, DVec3::Z, 360.0).unwrap()
    }

    #[test]
    fn cuts_passing_near_the_axis_of_a_cylinder_give_its_exact_volume() {
        for (size, tol) in [(1.0, 0.01), (100.0, 0.5)] {
            let rod = turned(&[(0.0, 0.0), (4.0, 0.0), (4.0, 5.0), (0.0, 5.0)], size);
            for off in [0.001, 0.02] {
                // A flat side of the box passes the axis at `off`, turned to line up with nothing.
                let tool = Brep::box_centered(
                    DVec3::new(5.0 + off, 0.3, 2.5) * size,
                    DVec3::new(10.0, 11.0, 8.0) * size,
                )
                .unwrap()
                .rotate_axis(DVec3::ZERO, DVec3::Z, 17.0)
                .unwrap();
                let case = format!("size {size}, {off} from the axis");
                let [_, shared, _] = volumes(&rod, &tool, tol, &case);
                let (r, h) = (4.0f64, 5.0);
                let exact = h * (r * r * (off / r).acos() - off * (r * r - off * off).sqrt());
                assert!(
                    (shared / size.powi(3) - exact).abs() < 0.01 * exact,
                    "{case}: {shared}"
                );
            }
        }
    }

    #[test]
    fn cuts_near_the_axis_of_a_leaning_cylinder_give_its_exact_volume() {
        // Away from the coordinate axes the ends of the profile are only nearly on the axis.
        let profile = [(0.0, 0.0), (4.0, 0.0), (4.0, 5.0), (0.0, 5.0)];
        for (n, lean) in [(1.0, -0.4, 0.3), (0.2, 1.0, -0.5), (-1.0, 0.1, 0.8)]
            .into_iter()
            .enumerate()
        {
            let lean = DVec3::new(lean.0, lean.1, lean.2).normalize();
            let (turn, at) = (
                glam::DQuat::from_axis_angle(lean, 0.7),
                DVec3::new(3.0, -7.0, 2.0),
            );
            let points = profile
                .map(|(r, z)| at + turn * DVec3::new(r, 0.0, z))
                .to_vec();
            let outline = crate::geometry::Polyline::new(points, true).unwrap();
            let rod = Brep::revolve_curve(&outline, at, turn * DVec3::Z, 360.0).unwrap();
            for off in [0.017, 0.3] {
                let tool = Brep::box_centered(
                    DVec3::new(5.0 + off, 0.3, 2.5),
                    DVec3::new(10.0, 11.0, 8.0),
                )
                .unwrap()
                .rotate_axis(DVec3::ZERO, DVec3::Z, 17.0)
                .unwrap()
                .rotate_axis(DVec3::ZERO, lean, 0.7f64.to_degrees())
                .unwrap()
                .translate(at)
                .unwrap();
                let case = format!("lean {n}, {off} from the axis");
                let [_, shared, _] = volumes(&rod, &tool, 0.01, &case);
                let (r, h) = (4.0f64, 5.0);
                let exact = h * (r * r * (off / r).acos() - off * (r * r - off * off).sqrt());
                assert!((shared - exact).abs() < 0.01 * exact, "{case}: {shared}");
            }
        }
    }

    #[test]
    fn tilted_cuts_passing_near_the_tip_of_a_cone_work() {
        for (size, tol) in [(1.0, 0.01), (100.0, 0.5)] {
            let cone = turned(&[(0.0, 0.0), (4.0, 2.5), (0.0, 5.0)], size);
            for tip in [DVec3::ZERO, DVec3::new(0.0, 0.0, 5.0)] {
                // One side of the box, leaning, passes the tip at 0.01.
                let tool = Brep::box_centered(
                    (tip + DVec3::new(5.01, 0.2, 0.4)) * size,
                    DVec3::new(10.0, 9.0, 14.0) * size,
                )
                .unwrap()
                .rotate_axis(tip * size, DVec3::new(0.3, 1.0, 0.2), 20.0)
                .unwrap();
                volumes(&cone, &tool, tol, &format!("size {size}, tip at {tip}"));
            }
        }
    }

    #[test]
    fn small_triangles_count_when_a_point_is_looked_for_inside() {
        // Every triangle of this box is smaller than those truck's own count leaves out.
        let cube = Brep::box_centered(DVec3::ZERO, DVec3::splat(8e-4)).unwrap();
        let shell: Shell<Point3, Curve, Surface> = cube.solid().face_iter().cloned().collect();
        let meshed = mesh_shell(&shell, 1e-5);
        let meshes: Vec<(PolygonMesh, bool)> =
            meshed.face_iter().map(|f| (f.surface().unwrap(), f.orientation())).collect();
        for i in 0..40 {
            let t = i as f64;
            let dir = Vector3::new((1.3 * t).sin(), (2.1 * t).cos(), (0.7 * t + 1.0).sin());
            let at = |r: f64| Point3::new(0.0, 0.0, 0.0) + dir.normalize() * r;
            assert!(is_point_inside_mesh(at(3e-4), &meshes), "inside, {i}");
            assert!(!is_point_inside_mesh(at(8e-4), &meshes), "outside, {i}");
        }
    }

    /// Surfaces that pass exactly through the tip of a cone, without going any deeper into it.
    /// The pieces inside and outside came out the wrong way round there: more was left of the
    /// cone than there had been, or a ball inside out.
    #[test]
    fn a_surface_through_the_tip_of_a_cone_leaves_the_right_side() {
        let volume = |solid: &Brep| {
            let mesh = solid.to_mesh(0.005).unwrap();
            let corner = |i: u32| mesh.vertices()[i as usize];
            let six = |f: &[u32; 3]| corner(f[0]).dot(corner(f[1]).cross(corner(f[2])));
            mesh.faces().iter().map(six).sum::<f64>() / 6.0
        };
        // The cone's radius and height, the tool's radius, and how the tool is turned.
        for (radius, height, size, turns, is_ball) in [
            (0.8, 0.9, 0.9, [129.0, 83.0, 292.0], true),
            (1.3, 1.45, 1.05, [232.0, 99.0, 149.0], true),
            (0.95, 1.85, 1.0, [250.0, 86.0, 150.0], false),
        ] {
            let cone = turned(&[(0.0, -height), (radius, -height), (0.0, 0.0)], 1.0);
            let mut tool = if is_ball {
                Brep::sphere(DVec3::new(size, 0.0, 0.0), size).unwrap()
            } else {
                Brep::cylinder(DVec3::new(size, 0.0, -1.0), size, 4.0).unwrap()
            };
            for (axis, turn) in [DVec3::Z, DVec3::Y, DVec3::Z].into_iter().zip(turns) {
                tool = tool.rotate_axis(DVec3::ZERO, axis, turn).unwrap();
            }
            let left = volume(&cone.difference(&tool, 0.01).unwrap());
            let shared = cone.intersection(&tool, 0.01).map_or(0.0, |solid| volume(&solid));
            let whole = volume(&cone);
            assert!(
                shared > -1e-3 && shared < whole && (left + shared - whole).abs() < 0.02,
                "{left} + {shared} for {whole}"
            );
        }
    }

    /// A bar as wide as the rod it joins, as in a link arm: its sides touch the rod along lines
    /// that are its own edges, and turned by 30° one of them is the rod's seam too.
    #[test]
    fn a_bar_as_wide_as_a_rod_joins_it_exactly() {
        // The turn, where the bar starts from the rod's axis, its heights (the rod's is 1), and
        // the size of it all.
        for (turn, start, low, high, size) in [
            (0.0, 0.0, 0.5, 1.5, 20.0),
            (0.0, 0.0, -0.5, 1.5, 1.0),
            (30.0, 0.0, 0.25, 0.75, 1.0),
            (30.0, -0.2, 0.25, 0.75, 20.0),
        ] {
            let case = format!("turn {turn}, from {start}, {low} to {high}");
            let rod = Brep::cylinder(DVec3::ZERO, 0.5 * size, size).unwrap();
            let middle = DVec3::new(start + 2.0, 0.0, low + high) * 0.5;
            let sides = DVec3::new(2.0 - start, 1.0, high - low);
            let bar = Brep::box_centered(middle * size, sides * size).unwrap();
            let bar = bar.rotate_axis(DVec3::ZERO, DVec3::Z, turn).unwrap();
            let both = rod.union(&bar, 0.01).unwrap();
            let volume = crate::finish::measure(&both, None).unwrap().volume / size.powi(3);
            let segment = 0.25 * (2.0 * start).acos() - start * (0.25 - start * start).sqrt();
            let shared = segment * (high.min(1.0) - low.max(0.0));
            let exact = std::f64::consts::PI * 0.25 + sides.x * sides.z - shared;
            assert!((volume - exact).abs() < 1e-8, "{case}: {volume} for {exact}");
            // Another cut through the place where they join.
            let tool = Brep::box_centered(DVec3::Y * 5.125 * size, DVec3::splat(10.0 * size));
            assert!(both.difference(&tool.unwrap(), 0.01).is_ok(), "{case}");
        }
    }

    /// The head of a hexagonal bolt: its corners are cut by a cone whose rim touches the middle of
    /// each flat side, where the cut comes in along the rim from both sides.
    #[test]
    fn a_hexagon_with_its_corners_turned_off_is_exact() {
        // Across the flats, the height, and the axis and angle it is turned by.
        for (across, axis, angle) in [
            (50.0, DVec3::X, 90.0),
            (50.0, DVec3::X, 0.0),
            (50.0, DVec3::Y, 90.0),
            (50.0, DVec3::new(1.0, 2.0, 3.0), 40.0),
            (13.0, DVec3::X, 90.0),
            (2.0, DVec3::Y, 90.0),
        ] {
            let case = format!("{across} across, turned {angle} about {axis}");
            let (r, h) = (0.5 * across, 0.4 * across);
            let corners = (0..6)
                .map(|i| {
                    let (sin, cos) = (i as f64 * 60.0 + 30.0).to_radians().sin_cos();
                    DVec3::new(cos, sin, 0.0) * (r / 30f64.to_radians().cos())
                })
                .collect();
            let outline = crate::geometry::Polyline::new(corners, true).unwrap();
            let prism = Brep::extrude_curve(&outline, DVec3::Z * h).unwrap();
            let disc = turned(&[(0.0, 0.0), (1.2 * r, 0.0), (1.2 * r, h - 0.1 * r), (r, h), (0.0, h)], 1.0);
            let [prism, disc] = [prism, disc].map(|b| b.rotate_axis(DVec3::ZERO, axis, angle).unwrap());
            let head = prism.intersection(&disc, 0.01).unwrap_or_else(|e| panic!("{case}: {e}"));
            assert!(head.to_mesh_auto().unwrap().stats().is_watertight, "{case}");
            let volume = crate::finish::measure(&head, None).unwrap().volume;
            // What lies outside the cone, over the sixth of the hexagon around each corner.
            let lost: f64 = (0..20_000)
                .map(|i| {
                    let turn = (i as f64 + 0.5) / 20_000.0 * 30f64.to_radians();
                    let out = r / turn.cos();
                    // The cone falls by half of how far it is from the rim.
                    let below = |s: f64| 0.5 * (s * s * s / 3.0 - r * s * s / 2.0);
                    (below(out) - below(r)) * 30f64.to_radians() / 20_000.0
                })
                .sum::<f64>()
                * 12.0;
            let whole = 6.0 * r * r * 30f64.to_radians().tan() * h;
            assert!((volume - (whole - lost)).abs() < 1e-7 * whole, "{case}: {volume} for {}", whole - lost);
        }
    }

    /// A countersink as it is usually drawn: a cone that starts with the radius of the hole.
    #[test]
    fn a_countersink_cuts_into_a_drilled_hole_exactly() {
        let pi = std::f64::consts::PI;
        for (size, axis, angle) in [
            (10.0, DVec3::X, 90.0),
            (1.0, DVec3::new(1.0, 2.0, 3.0), 40.0),
        ] {
            let case = format!("size {size}, turned {angle} about {axis}");
            let block = Brep::box_centered(DVec3::Z * 0.5 * size, DVec3::new(4.0, 4.0, 1.0) * size);
            let drill = Brep::cylinder(DVec3::Z * -size, 0.5 * size, 3.0 * size);
            let sink = turned(&[(0.0, 0.5), (0.5, 0.5), (1.0, 1.0), (0.0, 1.0)], size);
            let [block, drill, sink] = [block.unwrap(), drill.unwrap(), sink]
                .map(|solid| solid.rotate_axis(DVec3::ZERO, axis, angle).unwrap());
            let exact = 16.0 - pi * 0.125 - pi / 6.0 * 1.75;
            for [first, second] in [[&drill, &sink], [&sink, &drill]] {
                let cut = block.difference(first, 0.01).and_then(|cut| cut.difference(second, 0.01));
                let cut = cut.unwrap_or_else(|e| panic!("{case}: {e}"));
                assert!(cut.to_mesh_auto().unwrap().stats().is_watertight, "{case}");
                let volume = crate::finish::measure(&cut, None).unwrap().volume / size.powi(3);
                assert!((volume - exact).abs() < 1e-8, "{case}: {volume} for {exact}");
            }
        }
    }

    /// Cuts that meet in one point of a face: on the end rim of a rod that another rod crosses,
    /// and on the side of a plate that a rod and a box beside each other run into.
    #[test]
    fn cuts_that_meet_in_one_point_divide_a_face_rightly() {
        let volume = |solid: &Brep| crate::finish::measure(solid, None).unwrap().volume;
        let rod = |radius: f64, height: f64, axis: DVec3, angle: f64, at: DVec3| {
            let rod = Brep::cylinder(DVec3::Z * (-0.5 * height), radius, height).unwrap();
            rod.rotate_axis(DVec3::ZERO, axis, angle).unwrap().translate(at).unwrap()
        };
        let block = |at: DVec3, size: DVec3| Brep::box_centered(at, size).unwrap();
        let lying = rod(0.25, 0.5, DVec3::Y, 90.0, DVec3::new(-0.5, -0.5, 1.0));
        let leaning = rod(0.25, 1.5, DVec3::X, 45.0, DVec3::new(-0.5, 0.0, 0.5));
        let along = rod(0.5, 2.0, DVec3::X, 90.0, DVec3::new(1.0, 0.5, -1.0))
            .union(&block(DVec3::new(1.0, 1.0, 0.5), DVec3::new(1.0, 1.0, 2.0)), 0.01)
            .unwrap();
        let plate = block(DVec3::X * -0.5, DVec3::new(3.0, 1.5, 1.5));
        let made = |solid: Result<Brep>| {
            let solid = solid.unwrap();
            assert!(solid.to_mesh_auto().unwrap().stats().is_watertight);
            volume(&solid)
        };
        let (a, b) = (&lying, &leaning);
        let (both, shared) = (made(a.union(b, 0.01)), made(a.intersection(b, 0.01)));
        let (left, right) = (made(a.difference(b, 0.01)), made(b.difference(a, 0.01)));
        // Moved by the least a boolean moves solids by, they would be off by a thousand times more.
        assert!((left + shared - volume(a)).abs() < 1e-7, "{left} + {shared}");
        assert!((right + shared - volume(b)).abs() < 1e-7, "{right} + {shared}");
        assert!((left + shared + right - both).abs() < 1e-7, "{both}");

        // The plate holds half of the lens the rod reaches into it with, and a corner of the box.
        // Rod and box touch along a line on the plate's side, which takes moving the plate a little.
        let both = made(along.union(&plate, 0.01));
        let lens = 0.25 * 0.5f64.acos() - 0.25 * 0.1875f64.sqrt();
        let exact = 0.5 * std::f64::consts::PI + 2.0 + 6.75 - 0.5 * lens * 1.25 - 0.15625;
        assert!((both - exact).abs() < 1e-3, "{both} for {exact}");
    }

    /// Two pipes that meet at a corner with a ball in it: all three touch in the same two points,
    /// and the cut between the pipes, the ball's edge and the rims of the pipes all end there.
    #[test]
    fn pipes_meet_at_a_corner_with_a_ball_in_it() {
        for (r, length) in [(0.5f64, 3.0), (12.5, 75.0)] {
            let pipe = Brep::cylinder(DVec3::ZERO, r, length).unwrap();
            let along_x = pipe.rotate_axis(DVec3::ZERO, DVec3::Y, 90.0).unwrap();
            let along_y = pipe.rotate_axis(DVec3::ZERO, DVec3::X, -90.0).unwrap();
            let ball = Brep::sphere(DVec3::ZERO, r).unwrap();
            let tol = 0.02 * r;
            let corner = along_x.union(&ball, tol).unwrap().union(&along_y, tol).unwrap();
            assert!(corner.to_mesh(tol).unwrap().stats().is_watertight);
            // The pipes share a quarter of what two crossing pipes share, and a quarter of the
            // ball is in neither.
            let (pi, cube) = (std::f64::consts::PI, r.powi(3));
            let exact = 2.0 * pi * r * r * length - 4.0 / 3.0 * cube + pi / 3.0 * cube;
            let volume = crate::finish::measure(&corner, None).unwrap().volume;
            assert!((volume / exact - 1.0).abs() < 1e-5, "{volume} for {exact}");
        }
    }

    /// A cone standing in a rod, its rim on the wall of the rod: the wall is outside of the cone
    /// on both sides of the rim, and nothing is cut there.
    #[test]
    fn a_rim_that_only_touches_a_wall_does_not_cut_it() {
        let rod = Brep::cylinder(DVec3::new(0.0, 0.0, -2.0), 0.75, 2.0).unwrap();
        let cone = turned(&[(0.0, -0.25), (0.75, -0.25), (0.375, 0.25), (0.0, 0.25)], 1.0);
        let slice = |bottom: f64, top: f64| {
            std::f64::consts::PI * 0.25 / 3.0 * (bottom * bottom + bottom * top + top * top)
        };
        let whole = 1.125 * std::f64::consts::PI;
        let (within, above) = (slice(0.75, 0.5625), slice(0.5625, 0.375));
        // Cut out of the rod, the cone would leave no wall at its rim, which no solid can have.
        for (case, solid, exact) in [
            ("union", rod.union(&cone, 0.01), whole + above),
            ("shared", rod.intersection(&cone, 0.01), within),
        ] {
            let solid = solid.unwrap_or_else(|e| panic!("{case}: {e}"));
            assert!(solid.to_mesh_auto().unwrap().stats().is_watertight, "{case}");
            let volume = crate::finish::measure(&solid, None).unwrap().volume;
            assert!((volume - exact).abs() < 1e-7, "{case}: {volume} for {exact}");
        }
    }

    /// The tip of a cone just reaches the inside of a ball, and pokes through its mesh. The ball
    /// stays whole there.
    #[test]
    fn a_tip_that_only_touches_does_not_cut() {
        let volume = |solid: &Brep| crate::finish::measure(solid, None).unwrap().volume;
        let cone = turned(&[(0.0, -3.0), (1.5, -3.0), (0.0, 0.0)], 1.0);
        for (middle, radius) in [((0.4, 0.4, -0.7), 0.9), ((-0.9, 0.6, -1.8), 2.1), ((0.2, 0.6, -0.9), 1.1)] {
            let ball = Brep::sphere(DVec3::from(middle), radius).unwrap();
            let shared = volume(&ball.intersection(&cone, 0.01).unwrap());
            let left = ball.difference(&cone, 0.01).unwrap();
            assert!(left.to_mesh_auto().unwrap().stats().is_watertight);
            let off = volume(&left) + shared - volume(&ball);
            assert!(off.abs() < 1e-6, "ball of {radius}: {off} off");
        }
        // Every attempt failed at the loop around this tip.
        let cone = turned(&[(0.0, -2.862506949079328), (1.7101449144492333, -2.862506949079328), (0.0, 0.0)], 1.0);
        let axis = DVec3::new(0.622835661644022, 0.6516178701010173, -0.39074879561109666);
        let ball = Brep::sphere(DVec3::ZERO, 1.746247894586903).unwrap();
        let ball = ball.rotate_axis(DVec3::ZERO, axis, 164.92293637492443).unwrap();
        let ball = ball.translate(DVec3::new(-0.8509323523320848, 0.47897676376604853, -1.447714440376962)).unwrap();
        let both = volume(&cone.union(&ball, 0.01).unwrap());
        assert!((both - 25.208425).abs() < 1e-5, "{both}");
    }

    /// A step on a rod, thinner than the tolerance the result is checked at: the two sides of the
    /// ring between them are meshed as lines that cross.
    #[test]
    fn a_step_thinner_than_the_tolerance_is_sound() {
        let rod = Brep::cylinder(DVec3::ZERO, 10.0, 40.0).unwrap();
        for aside in [0.0, 0.005] {
            let collar = Brep::cylinder(DVec3::new(aside, 0.0, 10.0), 10.01, 20.0).unwrap();
            let solid = rod.union(&collar, 0.01).unwrap();
            assert!(result_is_sound(solid.solid(), 0.02), "{aside} aside");
        }
    }

    /// The side of the tall block cuts the top of the low one. Where the rod's flat end stands on
    /// it there is an edge along the cut already, and past the rod there is none.
    #[test]
    fn a_cut_that_leaves_an_edge_is_parted_there() {
        let at = DVec3::new;
        let block = |middle, size| Brep::box_centered(middle, size).unwrap();
        let low = block(at(0.75, 0.75, -0.25), at(2.0, 2.0, 1.0));
        let rod = Brep::cylinder(DVec3::ZERO, 1.0, 2.0).unwrap();
        let rod = rod.rotate_axis(DVec3::ZERO, DVec3::X, 90.0).unwrap();
        let rod = rod.translate(at(0.5, 0.75, 1.0)).unwrap();
        let tall = block(at(0.0, 0.0, 0.25), at(1.0, 1.5, 2.0));
        let solid = low.union(&rod, 0.01).unwrap().intersection(&tall, 0.01).unwrap();
        assert!(!runs_along_itself(solid.solid(), 1e-4));
        // A quarter of the rod's circle and what the tall block leaves of the one above, less what
        // is in the low block as well.
        let circle = |x: f64| 0.5 * (x * (1.0 - x * x).sqrt() + x.asin());
        let (above, below) = (15f64.sqrt() / 4.0, 7f64.sqrt() / 4.0);
        let quarter = circle(1.0);
        let round = quarter + 0.25 * above + quarter - circle(above);
        let volume = 0.75 + 1.5 * round - (circle(below) - 0.75 * below);
        let found = crate::finish::measure(&solid, None).unwrap().volume;
        assert!((found - volume).abs() < 1e-6, "{found} for {volume}");
    }

    /// Two rods of one radius that cross where one of them ends: beside the point where they touch,
    /// the end cuts a small triangle off the other rod's side, and what is left of the side comes
    /// back to its own outline in that point.
    #[test]
    fn a_face_may_come_back_to_its_outline_in_one_point() {
        let volume = |solid: &Brep| crate::finish::measure(solid, None).unwrap().volume;
        let rod = Brep::cylinder(DVec3::Z * -1.5, 1.5, 3.0).unwrap();
        let turned = |angle: f64, at: DVec3| {
            rod.rotate_axis(DVec3::ZERO, DVec3::X, angle).unwrap().translate(at).unwrap()
        };
        let (a, b) = (turned(45.0, -DVec3::Y), turned(90.0, -DVec3::Z));
        let made = |solid: Result<Brep>| {
            let solid = solid.unwrap();
            assert!(solid.to_mesh_auto().unwrap().stats().is_watertight);
            volume(&solid)
        };
        let shared = made(a.intersection(&b, 0.01));
        let (both, left) = (made(a.union(&b, 0.01)), made(a.difference(&b, 0.01)));
        let whole = 6.75 * std::f64::consts::PI;
        assert!((left + shared - whole).abs() < 1e-6, "{left} + {shared}");
        assert!((both + shared - 2.0 * whole).abs() < 1e-6, "{both} + {shared}");
    }

    #[test]
    fn booleans_of_twisted_lofts_work() {
        let section = |r: f64, z: f64, turn: f64| {
            let corner = |i: usize| {
                let (sin, cos) = (i as f64 * std::f64::consts::FRAC_PI_2 + turn).sin_cos();
                DVec3::new(r * cos, r * sin, z)
            };
            crate::geometry::Polyline::new((0..4).map(corner).collect(), true).unwrap()
        };
        for (radius, height, turn) in [(4.0, 5.0, 0.8), (3.0, 6.0, 1.2)] {
            let loft = Brep::loft_curves(&[section(4.0, 0.0, 0.0), section(radius, height, turn)])
                .unwrap();
            for (center, angle) in [((3.0, 1.0, 2.0), 25.0), ((-1.0, 2.5, 3.0), 50.0)] {
                let center = DVec3::from(center);
                let tool = Brep::box_centered(center, DVec3::new(5.0, 4.0, 6.0))
                    .unwrap()
                    .rotate_axis(center, DVec3::new(0.4, -0.3, 1.0), angle)
                    .unwrap();
                volumes(
                    &loft,
                    &tool,
                    0.01,
                    &format!("turned {turn}, box at {center}"),
                );
            }
        }
    }

    fn rod() -> Brep {
        Brep::cylinder(DVec3::ZERO, 1.0, 4.0).unwrap()
    }

    fn ball(x: f64) -> Brep {
        Brep::sphere(DVec3::new(x, 0.0, 2.0), 0.2).unwrap()
    }

    #[test]
    fn a_ball_in_a_rod_of_its_radius_is_inside_it() {
        // The ball touches the rod's side all round. The largest triangle of the rod's mesh has
        // its middle halfway up, so a ball there passed for one that holds the rod.
        let pi = std::f64::consts::PI;
        for (radius, height, up, share, turn) in [
            (1.0, 4.0, 0.0, 1.0, 0.0),
            (1.0, 4.0, 0.0, 1.0, 17.0),
            (1.0, 3.0, 0.0, 1.0, 0.0),
            (1.0, 6.0, 0.01, 1.0, 0.0),
            (1.0, 5.0, 0.5, 1.0, 0.0),
            (25.0, 100.0, 0.0, 1.0, 0.0),
            (0.05, 0.2, 0.0, 1.0, 0.0),
            // Nearly touching: 0.001 of room all round.
            (1.0, 4.0, 0.0, 0.999, 0.0),
        ] {
            let case = format!("radius {radius}, height {height}, {up} up, ball {share}, turned {turn}");
            let rod = Brep::cylinder(DVec3::Z * (-0.5 * height), radius, height).unwrap();
            let rod = rod.rotate_axis(DVec3::ZERO, DVec3::Z, turn).unwrap();
            let ball = Brep::sphere(DVec3::Z * up, radius * share).unwrap();
            let volume = |b: Result<Brep>| {
                let brep = b.unwrap_or_else(|e| panic!("{case}: {e}"));
                assert!(brep.to_mesh_auto().unwrap().stats().is_watertight, "{case}");
                crate::finish::measure(&brep, None).unwrap().volume
            };
            let whole = pi * radius * radius * height;
            let inside = 4.0 / 3.0 * pi * (radius * share).powi(3);
            for (got, want) in [
                (volume(rod.union(&ball, 0.01)), whole),
                (volume(ball.union(&rod, 0.01)), whole),
                (volume(rod.intersection(&ball, 0.01)), inside),
                (volume(ball.intersection(&rod, 0.01)), inside),
                (volume(rod.difference(&ball, 0.01)), whole - inside),
            ] {
                assert!((got - want).abs() < 1e-6 * want, "{case}: {got}, want {want}");
            }
            let nothing = ball.difference(&rod, 0.01).unwrap_err().to_string();
            assert!(nothing.contains("completely contained"), "{case}: {nothing}");
        }
    }

    #[test]
    fn surfaces_cross_only_when_one_surface_runs_through_the_other_solid() {
        let rod = rod();
        let tol = 1e-5;
        // Sunk 0.05 into the rod: part of the ball inside, part outside.
        assert!(surfaces_cross(rod.solid(), ball(1.15).solid(), tol));
        // Touching the rod's side from outside, wholly inside it, or apart: no crossing.
        assert!(!surfaces_cross(rod.solid(), ball(1.2).solid(), tol));
        assert!(!surfaces_cross(rod.solid(), ball(0.0).solid(), tol));
        assert!(!surfaces_cross(rod.solid(), ball(3.0).solid(), tol));
    }

    #[test]
    fn sphere_booleans_at_a_tolerance_of_1e_5_cut_along_the_crossing() {
        // At 1e-5 most of the ball's mesh triangles have an area below 1e-6, which truck's mesh
        // crossing search skipped as degenerate: the crossing curve came back in broken pieces,
        // every meshing failed, and the booleans ended in an error after minutes. The union and
        // difference take the same crossing curve; the intersection is the quickest to check.
        let (rod_radius, height, ball_radius) = (0.3, 0.3, 0.08);
        let rod = Brep::cylinder(DVec3::ZERO, rod_radius, height).unwrap();
        // Sunk 0.03 into the rod's side.
        let d = rod_radius + ball_radius - 0.03;
        let ball = Brep::sphere(DVec3::new(d, 0.0, 0.5 * height), ball_radius).unwrap();

        // Area shared by disks of radii r0 and r1 whose centers are d apart.
        let shared = |r0: f64, r1: f64, d: f64| {
            if d >= r0 + r1 {
                return 0.0;
            }
            let a0 = ((d * d + r0 * r0 - r1 * r1) / (2.0 * d * r0)).acos();
            let a1 = ((d * d + r1 * r1 - r0 * r0) / (2.0 * d * r1)).acos();
            r0 * r0 * (a0 - a0.sin() * a0.cos()) + r1 * r1 * (a1 - a1.sin() * a1.cos())
        };
        let n = 20_000;
        let lens: f64 = (0..n)
            .map(|i| {
                let z = ball_radius * (-1.0 + (i as f64 + 0.5) * 2.0 / n as f64);
                let r = (ball_radius * ball_radius - z * z).sqrt();
                shared(rod_radius, r, d) * 2.0 * ball_radius / n as f64
            })
            .sum();
        let tol = 1e-5;
        let mesh = rod.intersection(&ball, tol).unwrap().to_mesh(2e-5).unwrap();
        assert!(
            mesh.stats().is_watertight,
            "the intersection is not watertight"
        );
        let v = mesh.vertices();
        let got: f64 = mesh
            .faces()
            .iter()
            .map(|f| {
                let [a, b, c] = f.map(|i| v[i as usize]);
                a.dot(b.cross(c)) / 6.0
            })
            .sum();
        assert!(
            (got - lens).abs() < 0.005 * lens,
            "intersection {got}, want {lens}"
        );
    }

    #[test]
    fn a_ball_crossing_a_rod_s_seam_near_its_end_cuts_at_a_tolerance_of_1e_5() {
        // The crossing passes the rod's side seam 0.003 from its bottom edge. There the meshes
        // at 1e-5 cross in runs of pieces shorter than the snapping distance, which used to be
        // dropped: the crossing came back in fragments, every attempt left an unclosed slit, and
        // the boolean ended in an error after minutes.
        let (base, rod_radius, height) = (DVec3::new(-0.0385, 0.1249, -0.9596), 0.5121, 1.4996);
        let (center, ball_radius) = (DVec3::new(-0.4738, -0.7816, -0.8987), 0.4998);
        let rod = Brep::cylinder(base, rod_radius, height).unwrap();
        let ball = Brep::sphere(center, ball_radius).unwrap();

        // The shared volume, slice by slice above the rod's bottom.
        let d = (center - base).truncate().length();
        let shared = |r1: f64| {
            let r0 = rod_radius;
            let a0 = ((d * d + r0 * r0 - r1 * r1) / (2.0 * d * r0)).acos();
            let a1 = ((d * d + r1 * r1 - r0 * r0) / (2.0 * d * r1)).acos();
            r0 * r0 * (a0 - a0.sin() * a0.cos()) + r1 * r1 * (a1 - a1.sin() * a1.cos())
        };
        let (z0, z1, n) = (base.z, center.z + ball_radius, 20_000);
        let want: f64 = (0..n)
            .map(|i| {
                let z = z0 + (i as f64 + 0.5) * (z1 - z0) / n as f64;
                let r2 = ball_radius * ball_radius - (z - center.z).powi(2);
                if r2 > 0.0 && r2.sqrt() > d - rod_radius {
                    shared(r2.sqrt()) * (z1 - z0) / n as f64
                } else {
                    0.0
                }
            })
            .sum();

        let lens = rod.intersection(&ball, 1e-5).unwrap();
        let got = crate::finish::measure(&lens, None).unwrap().volume;
        assert!(
            (got - want).abs() < 0.02 * want,
            "intersection {got}, want {want}"
        );
        assert!(lens.to_mesh(1e-4).unwrap().stats().is_watertight);
    }

    #[test]
    fn cuts_nothing_tells_an_uncut_result_from_a_cut_one() {
        let (rod, ball) = (rod(), ball(1.15));
        assert!(cuts_nothing(rod.solid(), ball.solid(), rod.solid()));
        let union = rod.union(&ball, 0.01).unwrap();
        assert!(!cuts_nothing(rod.solid(), ball.solid(), union.solid()));
    }
}
