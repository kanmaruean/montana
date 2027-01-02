use std::collections::{HashMap, HashSet, VecDeque};
use std::ops::Deref;

use truck_geometry::prelude::IntersectionCurve;
use truck_modeling::{
    BoundedCurve, Curve, InnerSpace, Line, MetricSpace, Origin, ParameterDivision1D,
    ParametricCurve, ParametricSurface, ParametricSurface3D, Plane, Point2, Point3, PolylineCurve,
    Surface, TOLERANCE, Tolerance,
};
use truck_topology::{Edge, EdgeID, Face, FaceID, Shell, Wire};

use crate::error::{CoreError, Result};
use crate::stop;
use crate::surface_search::{search_nearest_parameter, search_parameter};

use super::analytic::{build_analytic_curve_for_polyline, exact_path};
use super::intersection::{
    SurfaceSeed, double_projection_with_fallback, promote_intersection_curve,
};
use super::loops::{BoundaryWire, Loops, LoopsStore, ShapesOpStatus};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum FaceClassification {
    Unknown,
    And,
    Or,
    CoplanarSame,
    CoplanarOpposite,
}

impl From<ShapesOpStatus> for FaceClassification {
    fn from(status: ShapesOpStatus) -> Self {
        match status {
            ShapesOpStatus::Unknown => Self::Unknown,
            ShapesOpStatus::And => Self::And,
            ShapesOpStatus::Or => Self::Or,
        }
    }
}

pub(crate) struct ClassifiedShells<P, C, S> {
    pub(crate) and: Shell<P, C, S>,
    pub(crate) or: Shell<P, C, S>,
    pub(crate) unknown: Shell<P, C, S>,
    pub(crate) coplanar_same: Shell<P, C, S>,
    pub(crate) coplanar_opposite: Shell<P, C, S>,
}

#[derive(Clone, Debug)]
pub(crate) struct FacesClassification<P, C, S> {
    shell: Shell<P, C, S>,
    status: HashMap<FaceID<S>, FaceClassification>,
    source_face: HashMap<FaceID<S>, usize>,
}

impl<P, C, S> Default for FacesClassification<P, C, S> {
    fn default() -> Self {
        Self {
            shell: Default::default(),
            status: HashMap::default(),
            source_face: HashMap::default(),
        }
    }
}

pub(crate) fn shell_connected_components<P, C, S>(shell: &Shell<P, C, S>) -> Vec<Shell<P, C, S>> {
    shell_components_split_at(shell, &HashSet::new())
}

/// The connected components of `shell`, with faces joined only across edges not in `blocked`.
pub(crate) fn shell_components_split_at<P, C, S>(
    shell: &Shell<P, C, S>,
    blocked: &HashSet<EdgeID<C>>,
) -> Vec<Shell<P, C, S>> {
    let n = shell.len();
    if n == 0 {
        return Vec::new();
    }
    let mut edge_faces: HashMap<EdgeID<C>, Vec<usize>> = HashMap::new();
    for (fi, face) in shell.iter().enumerate() {
        for edge in face.edge_iter() {
            if blocked.contains(&edge.id()) {
                continue;
            }
            edge_faces.entry(edge.id()).or_default().push(fi);
        }
    }
    let mut visited = vec![false; n];
    let mut components = Vec::new();
    let mut queue = VecDeque::new();
    for start in 0..n {
        if visited[start] {
            continue;
        }
        visited[start] = true;
        queue.push_back(start);
        let mut comp_indices = Vec::new();
        while let Some(curr) = queue.pop_front() {
            comp_indices.push(curr);
            for edge in shell[curr].edge_iter() {
                if let Some(nbrs) = edge_faces.get(&edge.id()) {
                    for &nbr in nbrs {
                        if !visited[nbr] {
                            visited[nbr] = true;
                            queue.push_back(nbr);
                        }
                    }
                }
            }
        }
        comp_indices.sort_unstable();
        components.push(comp_indices.into_iter().map(|i| shell[i].clone()).collect());
    }
    components
}

impl<P, C, S> FacesClassification<P, C, S> {
    pub(crate) fn push(&mut self, face: Face<P, C, S>, status: FaceClassification, source: usize) {
        let id = face.id();
        self.status.insert(id, status);
        self.source_face.insert(id, source);
        self.shell.push(face);
    }

    pub(crate) fn faces(&self) -> &Shell<P, C, S> {
        &self.shell
    }

    pub(crate) fn source_of(&self, id: &FaceID<S>) -> Option<usize> {
        self.source_face.get(id).copied()
    }

    pub(crate) fn set_status(&mut self, id: FaceID<S>, status: FaceClassification) {
        self.status.insert(id, status);
    }

    pub(crate) fn partition_shells(&self) -> ClassifiedShells<P, C, S> {
        let mut and = Shell::new();
        let mut or = Shell::new();
        let mut unknown = Shell::new();
        let mut coplanar_same = Shell::new();
        let mut coplanar_opposite = Shell::new();
        for face in &self.shell {
            match self
                .status
                .get(&face.id())
                .copied()
                .unwrap_or(FaceClassification::Unknown)
            {
                FaceClassification::And => and.push(face.clone()),
                FaceClassification::Or => or.push(face.clone()),
                FaceClassification::Unknown => unknown.push(face.clone()),
                FaceClassification::CoplanarSame => coplanar_same.push(face.clone()),
                FaceClassification::CoplanarOpposite => coplanar_opposite.push(face.clone()),
            }
        }
        ClassifiedShells {
            and,
            or,
            unknown,
            coplanar_same,
            coplanar_opposite,
        }
    }

    /// Gives each unknown component the status of the classified faces it borders, where it
    /// borders only one kind. Faces are not joined, nor take a status, across `blocked` edges.
    pub(crate) fn integrate_by_component(&mut self, blocked: &HashSet<EdgeID<C>>) {
        let ClassifiedShells {
            and, or, unknown, ..
        } = self.partition_shells();
        if unknown.is_empty() {
            return;
        }
        let and_edges: HashSet<EdgeID<C>> = and
            .extract_boundaries()
            .into_iter()
            .flatten()
            .map(|e| e.id())
            .collect();
        let or_edges: HashSet<EdgeID<C>> = or
            .extract_boundaries()
            .into_iter()
            .flatten()
            .map(|e| e.id())
            .collect();

        for comp in shell_components_split_at(&unknown, blocked) {
            let boundary = comp.extract_boundaries();
            if boundary.is_empty() {
                continue;
            }
            let open = |edge: &&Edge<P, C>| !blocked.contains(&edge.id());
            let touches_and = boundary
                .iter()
                .flatten()
                .filter(open)
                .any(|edge| and_edges.contains(&edge.id()));
            let touches_or = boundary
                .iter()
                .flatten()
                .filter(open)
                .any(|edge| or_edges.contains(&edge.id()));

            let target = match (touches_and, touches_or) {
                (true, false) => Some(FaceClassification::And),
                (false, true) => Some(FaceClassification::Or),
                _ => None,
            };
            if let Some(status) = target {
                for face in &comp {
                    if let Some(slot) = self.status.get_mut(&face.id()) {
                        *slot = status;
                    }
                }
            }
        }
    }
}

pub(crate) fn unwrap_period(val: f64, prev: f64, period: Option<f64>) -> f64 {
    let Some(period) = period else {
        return val;
    };
    (-2..=2)
        .map(|k| val + k as f64 * period)
        .min_by(|a, b| (a - prev).abs().total_cmp(&(b - prev).abs()))
        .unwrap_or(val)
}

fn safe_curve_division(curve: &Curve, tol: f64) -> PolylineCurve<Point3> {
    match curve {
        Curve::IntersectionCurve(ic) => {
            let mut pts = Vec::new();
            let leader = ic.leader();
            let (t0, t1) = curve.range_tuple();
            let (ts, _) = leader.parameter_division((t0, t1), tol);
            let mut hint0 = None;
            let mut hint1 = None;
            let max_drift = (tol * 4.0).max(1e-4);
            for (idx, &t) in ts.iter().enumerate() {
                let seed = leader.subs(t);
                let mut der = leader.der(t);
                if der.magnitude2() <= 1e-24 && idx + 1 < ts.len() {
                    der = leader.subs(ts[idx + 1]) - seed;
                }
                let proj = if der.magnitude2() > 1e-24 {
                    double_projection_with_fallback(
                        SurfaceSeed::new(ic.surface0(), hint0),
                        SurfaceSeed::new(ic.surface1(), hint1),
                        seed,
                        der.normalize(),
                        60,
                        max_drift,
                    )
                } else {
                    None
                };
                if let Some((q, p0, p1)) = proj {
                    hint0 = Some((p0.x, p0.y));
                    hint1 = Some((p1.x, p1.y));
                    pts.push(q);
                } else {
                    pts.push(seed);
                }
            }
            if pts.len() < 2 {
                pts = vec![curve.front(), curve.back()];
            }
            PolylineCurve(pts)
        }
        other => {
            let div = other.parameter_division(other.range_tuple(), tol).1;
            PolylineCurve(div)
        }
    }
}

fn search_surface_uv(
    surface: &Surface,
    pt: Point3,
    hint: Option<(f64, f64)>,
    near_tol: f64,
) -> Option<(f64, f64)> {
    search_parameter(surface, pt, hint, 100)
        .or_else(|| search_parameter(surface, pt, None, 100))
        .or_else(|| {
            let uv = search_nearest_parameter(surface, pt, hint, 50)
                .or_else(|| search_nearest_parameter(surface, pt, None, 50))?;
            (surface.subs(uv.0, uv.1).distance(pt) <= near_tol).then_some(uv)
        })
}

fn create_parameter_boundary(
    face: &Face<Point3, Curve, Surface>,
    wire: &Wire<Point3, Curve>,
    polys: &mut HashMap<EdgeID<Curve>, PolylineCurve<Point3>>,
    tol: f64,
) -> Result<PolylineCurve<Point2>> {
    let surface = face.surface();
    let (up, vp) = (surface.u_period(), surface.v_period());
    let (urange, vrange) = surface.try_range_tuple();
    let div_tol = if up.is_some() || vp.is_some() {
        tol.min(0.05)
    } else {
        tol
    };
    let near_tol = (tol * 0.1).max(TOLERANCE * 100.0);

    let front_vert = wire.front_vertex().ok_or_else(|| {
        CoreError::InvalidParameter("brep boolean failed in divide_faces: empty face wire".into())
    })?;
    let start_pt = front_vert.point();
    let first_uv = search_surface_uv(&surface, start_pt, None, near_tol).ok_or_else(|| {
        CoreError::InvalidParameter(format!(
            "brep boolean failed in divide_faces: parameter search failed at wire start {start_pt:?}"
        ))
    })?;

    let mut vec = vec![Point2::new(first_uv.0, first_uv.1)];
    for edge in wire.edge_iter() {
        let mut poly = polys
            .entry(edge.id())
            .or_insert_with(|| safe_curve_division(&edge.curve(), div_tol))
            .clone();
        if (up.is_some() || vp.is_some()) && poly.len() == 2 {
            let curve = edge.curve();
            let (t0, t1) = curve.range_tuple();
            poly = PolylineCurve(vec![poly[0], curve.subs((t0 + t1) * 0.5), poly[1]]);
        }

        let mut prev = *vec.last().ok_or_else(|| {
            CoreError::InvalidParameter("brep boolean failed in divide_faces: empty UV loop".into())
        })?;
        let mut step_uv = |q: &Point3| -> Result<Vec<Point2>> {
            let (mut u, mut v) = search_surface_uv(&surface, *q, Some((prev.x, prev.y)), near_tol)
                .ok_or_else(|| {
                    CoreError::InvalidParameter(format!(
                        "brep boolean failed in divide_faces: parameter search failed near {q:?}"
                    ))
                })?;
            u = unwrap_period(u, prev.x, up);
            v = unwrap_period(v, prev.y, vp);

            let out = if !prev.x.near(&u) && surface.uder(prev.x, prev.y).so_small() {
                vec![Point2::new(u, prev.y), Point2::new(u, v)]
            } else if !prev.y.near(&v) && surface.vder(prev.x, prev.y).so_small() {
                vec![Point2::new(prev.x, v), Point2::new(u, v)]
            } else {
                vec![Point2::new(u, v)]
            };
            prev = Point2::new(u, v);
            Ok(out)
        };

        if edge.orientation() {
            for q in poly.iter().skip(1) {
                vec.extend(step_uv(q)?);
            }
        } else {
            for q in poly.iter().rev().skip(1) {
                vec.extend(step_uv(q)?);
            }
        }
    }

    if !vec.is_empty() {
        let grav = vec.iter().fold(Point2::new(0.0, 0.0), |acc, p| {
            Point2::new(acc.x + p.x, acc.y + p.y)
        }) / vec.len() as f64;
        if let (Some(up), Some((u0, _))) = (up, urange) {
            let shift = ((grav.x - u0) / up).floor() * up;
            for p in &mut vec {
                p.x -= shift;
            }
        }
        if let (Some(vp), Some((v0, _))) = (vp, vrange) {
            let shift = ((grav.y - v0) / vp).floor() * vp;
            for p in &mut vec {
                p.y -= shift;
            }
        }
        if let Some(&last) = vec.last()
            && !vec[0].near(&last)
            && (surface.uder(last.x, last.y).so_small() || surface.vder(last.x, last.y).so_small())
        {
            vec.push(vec[0]);
        }
    }

    Ok(PolylineCurve(vec))
}

/// The parameter domain of a face: tells whether a point of its surface lies inside it.
pub(crate) struct FaceDomain {
    surface: Surface,
    wires: Vec<PolylineCurve<Point2>>,
    near_tol: f64,
}

impl FaceDomain {
    pub(crate) fn new(face: &Face<Point3, Curve, Surface>, tol: f64) -> Option<Self> {
        let mut polys = HashMap::new();
        let outlines = face
            .boundaries()
            .iter()
            .map(|wire| create_parameter_boundary(face, wire, &mut polys, tol).ok())
            .collect::<Option<Vec<_>>>()?;
        Some(Self::around(face, outlines, tol))
    }

    /// The part of the surface of `face` within `outlines`.
    fn around(
        face: &Face<Point3, Curve, Surface>,
        outlines: impl IntoIterator<Item = PolylineCurve<Point2>>,
        tol: f64,
    ) -> Self {
        // truck takes nothing to be inside a clockwise outline. Those of holes are, and those
        // around a face that is turned round, such as the wall of a drilled hole.
        let counterclockwise = |mut outline: PolylineCurve<Point2>| {
            if outline.area() < 0.0 {
                outline.reverse();
            }
            outline
        };
        Self {
            surface: face.surface(),
            wires: outlines.into_iter().map(counterclockwise).collect(),
            near_tol: (tol * 0.1).max(TOLERANCE * 100.0),
        }
    }

    /// Whether `point`, which lies on the face's surface, is inside the face.
    pub(crate) fn contains(&self, point: Point3) -> bool {
        let Some((u, v)) = search_surface_uv(&self.surface, point, None, self.near_tol) else {
            return false;
        };
        let (up, vp) = (self.surface.u_period(), self.surface.v_period());
        let ku_range = if up.is_some() { -1..=1 } else { 0..=0 };
        let kv_range = if vp.is_some() { -1..=1 } else { 0..=0 };
        let (up, vp) = (up.unwrap_or(0.0), vp.unwrap_or(0.0));
        let crossings = self
            .wires
            .iter()
            .filter(|wire| {
                ku_range.clone().any(|ku| {
                    kv_range
                        .clone()
                        .any(|kv| wire.include(Point2::new(u + ku as f64 * up, v + kv as f64 * vp)))
                })
            })
            .count();
        crossings % 2 == 1
    }
}

/// One of the outlines a face is divided along: its place in the list of them, and the outline in
/// the parameters of the surface.
#[derive(Clone, Debug)]
struct WireChunk {
    poly: PolylineCurve<Point2>,
    wire: usize,
}

fn poly_include_periodic(
    outer: &PolylineCurve<Point2>,
    hole: &PolylineCurve<Point2>,
    u_period: Option<f64>,
    v_period: Option<f64>,
) -> bool {
    let middle = hole.windows(2).take(1).map(|w| w[0] + (w[1] - w[0]) * 0.5);
    let mut probes = middle.chain(hole.iter().take(4).copied());
    probes.any(|p| point_include_periodic(outer, p, u_period, v_period))
}

fn point_include_periodic(
    outer: &PolylineCurve<Point2>,
    p: Point2,
    u_period: Option<f64>,
    v_period: Option<f64>,
) -> bool {
    let turns = |period: Option<f64>| if period.is_some() { -1..=1 } else { 0..=0 };
    let (up, vp) = (u_period.unwrap_or(0.0), v_period.unwrap_or(0.0));
    turns(u_period).any(|ku| {
        turns(v_period)
            .any(|kv| outer.include(Point2::new(p.x + ku as f64 * up, p.y + kv as f64 * vp)))
    })
}

type FaceWithShapesOpStatus = (Face<Point3, Curve, Surface>, ShapesOpStatus);

fn divide_one_face(
    face_idx: usize,
    face: &Face<Point3, Curve, Surface>,
    loops: &Loops<Point3, Curve>,
    tol: f64,
) -> Result<Vec<FaceWithShapesOpStatus>> {
    for (w_idx, wire) in loops.iter().enumerate() {
        let edges: Vec<_> = wire.edge_iter().collect();
        let n = edges.len();
        if n >= 2 {
            for i in 0..n {
                let a = &edges[i];
                let b = &edges[(i + 1) % n];
                if a.id() == b.id() && a.orientation() != b.orientation() {
                    return Err(CoreError::InvalidParameter(format!(
                        "brep boolean failed in divide_faces: unclosed slit on wire {w_idx} (incomplete intersection curve)"
                    )));
                }
            }
        }
    }

    let mut wires: Vec<BoundaryWire<Point3, Curve>> = loops.iter().flat_map(simple_parts).collect();
    let mut regions = regions_within(face, &wires, tol)?;
    // Every bridge parts one region in two, so that there are never many.
    for _ in 0..wires.len() {
        let Some(([i, j], joined)) = bridge(face, &wires, &regions, tol) else {
            break;
        };
        [wires[i], wires[j]] = joined;
        regions = regions_within(face, &wires, tol)?;
    }

    let mut out = Vec::with_capacity(regions.len());
    for region in regions {
        let statuses = region.iter().map(|chunk| wires[chunk.wire].status());
        let known = statuses
            .into_iter()
            .find(|&status| status != ShapesOpStatus::Unknown);
        let status = known.unwrap_or(ShapesOpStatus::Unknown);
        let wires: Vec<Wire<Point3, Curve>> = region
            .iter()
            .map(|chunk| wires[chunk.wire].deref().clone())
            .collect();
        let mut new_face = Face::try_new(wires.clone(), face.surface()).map_err(|e| {
            let wire_info: Vec<String> = wires
                .iter()
                .enumerate()
                .map(|(wi, w)| {
                    let verts: Vec<_> = w.vertex_iter().map(|v| format!("{:?}@({:.3},{:.3},{:.3})", v.id(), v.point().x, v.point().y, v.point().z)).collect();
                    format!("w{wi}[closed={},simple={},verts={verts:?}]", w.is_closed(), w.is_simple())
                })
                .collect();
            CoreError::InvalidParameter(format!(
                "brep boolean failed in divide_faces(face={face_idx}): invalid trimmed face: {e}; {wire_info:?}"
            ))
        })?;
        if !face.orientation() {
            new_face.invert();
        }
        out.push((new_face, status));
    }
    Ok(out)
}

/// The simple outlines `wire` is made of: cut where it comes back to a corner it has passed, as
/// where two parts of a face meet in one point only, or a cut ends where it began on the rim.
fn simple_parts(wire: &BoundaryWire<Point3, Curve>) -> Vec<BoundaryWire<Point3, Curve>> {
    let edges: HashSet<_> = wire.edge_iter().map(|edge| edge.id()).collect();
    // One that runs along an edge there and back encloses no part of its own beside it.
    if wire.is_simple() || edges.len() < wire.len() {
        return vec![wire.clone()];
    }
    let (mut parts, mut path) = (Vec::new(), Vec::<Edge<Point3, Curve>>::new());
    for edge in wire.edge_iter() {
        path.push(edge.clone());
        if let Some(start) = path.iter().position(|begun| begun.front() == edge.back()) {
            parts.push(BoundaryWire::new(
                path.split_off(start).into(),
                wire.status(),
            ));
        }
    }
    parts
}

/// Whether an outline is so narrow for its length that how finely it is divided may decide which way
/// round it goes.
fn is_thin(outline: &PolylineCurve<Point2>, area: f64) -> bool {
    let around: f64 = outline
        .windows(2)
        .map(|side| side[0].distance(side[1]))
        .sum();
    area.abs() < 1e-2 * around * around
}

/// The parts of `face` that `wires` divide it into: for each, its outer outline and then those of
/// its holes.
fn regions_within(
    face: &Face<Point3, Curve, Surface>,
    wires: &[BoundaryWire<Point3, Curve>],
    tol: f64,
) -> Result<Vec<Vec<WireChunk>>> {
    let (mut pre_faces, mut negative_wires) = (Vec::new(), Vec::new());
    let mut map = HashMap::default();
    let mut saw_zero_area = false;
    for (wire, edges) in wires.iter().enumerate() {
        let mut poly = create_parameter_boundary(face, edges, &mut map, tol)?;
        let mut area = poly.area();
        // A part thinner than the tolerance, as where a cut barely leaves the edge it starts and
        // ends on, may have two sides that are divided into the same line, or change places.
        let curved = edges
            .edge_iter()
            .any(|edge| !matches!(edge.curve(), Curve::Line(_)));
        let mut finer = tol;
        while curved && finer > TOLERANCE && is_thin(&poly, area) {
            finer = (0.1 * finer).max(TOLERANCE);
            poly = create_parameter_boundary(face, edges, &mut HashMap::default(), finer)?;
            let before = std::mem::replace(&mut area, poly.area());
            if area != 0.0 && (area - before).abs() <= 0.1 * area.abs() {
                break;
            }
        }
        if !area.is_finite() {
            return Err(CoreError::InvalidParameter(
                "brep boolean failed in divide_faces: wire bounds non-finite parametric area"
                    .into(),
            ));
        }
        if area.abs() <= 1e-12 {
            saw_zero_area = true;
            continue;
        }
        if area > 0.0 {
            pre_faces.push(vec![WireChunk { poly, wire }]);
        } else {
            negative_wires.push(WireChunk { poly, wire });
        }
    }
    if pre_faces.is_empty() && saw_zero_area {
        return Err(CoreError::InvalidParameter(
            "brep boolean failed in divide_faces: wire bounds zero parametric area".into(),
        ));
    }

    let surface = face.surface();
    let (up, vp) = (surface.u_period(), surface.v_period());
    for chunk in negative_wires {
        let hole_area = chunk.poly.area();
        let host = pre_faces
            .iter_mut()
            .filter(|cand| {
                let outer = &cand[0].poly;
                if outer.area() + hole_area <= 1e-12 {
                    return false;
                }
                match shared_corners(&wires[cand[0].wire], &wires[chunk.wire]).len() {
                    0 => poly_include_periodic(outer, &chunk.poly, up, vp),
                    // It touches the outline in one point, from inside or from outside.
                    1 => {
                        let middles = chunk.poly.windows(2).map(|w| w[0] + (w[1] - w[0]) * 0.5);
                        let held = middles.filter(|&p| point_include_periodic(outer, p, up, vp));
                        2 * held.count() > chunk.poly.len()
                    }
                    // The outline of a part that was cut out is the hole itself.
                    _ => false,
                }
            })
            .min_by(|a, b| a[0].poly.area().total_cmp(&b[0].poly.area()))
            .ok_or_else(|| {
                CoreError::InvalidParameter(
                    "brep boolean failed in divide_faces: inner hole wire fell outside all outer loops"
                        .into(),
                )
            })?;
        host.push(chunk);
    }
    Ok(pre_faces)
}

/// Where the edges of each of two wires begin at a corner that both have.
fn shared_corners<C>(a: &Wire<Point3, C>, b: &Wire<Point3, C>) -> Vec<[usize; 2]> {
    let corners = a.edge_iter().enumerate().flat_map(|(i, edge)| {
        let same = b
            .edge_iter()
            .enumerate()
            .filter(|(_, other)| other.front() == edge.front());
        same.map(move |(j, _)| [i, j])
    });
    corners.collect()
}

type Bridged = ([usize; 2], [BoundaryWire<Point3, Curve>; 2]);

/// Joins two outlines of one region that touch in a point, which no face may have: an edge from a
/// corner of one to a corner of the other parts the region in two there. Tells which two outlines
/// of `wires` it joins, and what becomes of them. `None` where none touch, or no such edge fits.
fn bridge(
    face: &Face<Point3, Curve, Surface>,
    wires: &[BoundaryWire<Point3, Curve>],
    regions: &[Vec<WireChunk>],
    tol: f64,
) -> Option<Bridged> {
    let pairs = regions.iter().flat_map(|region| {
        let pairs = (0..region.len()).flat_map(|i| (i + 1..region.len()).map(move |j| (i, j)));
        pairs.map(move |(i, j)| (region, [region[i].wire, region[j].wire]))
    });
    for (region, [i, j]) in pairs {
        let [corner] = shared_corners(&wires[i], &wires[j])[..] else {
            continue;
        };
        // Both from the shared corner on.
        let [a, b] = [(i, corner[0]), (j, corner[1])].map(|(wire, at)| {
            let mut edges: Vec<_> = wires[wire].edge_iter().cloned().collect();
            edges.rotate_left(at);
            edges
        });
        let ends = (1..a.len()).flat_map(|p| (1..b.len()).map(move |q| (p, q)));
        let mut ends: Vec<_> = ends
            .map(|(p, q)| (a[p].front().point().distance(b[q].front().point()), p, q))
            .collect();
        ends.sort_by(|x, y| x.0.total_cmp(&y.0));
        let domain = FaceDomain::around(face, region.iter().map(|chunk| chunk.poly.clone()), tol);
        for (_, p, q) in ends {
            let (from, to) = (a[p].front(), b[q].front());
            let Some(curve) = path_within(&domain, from.point(), to.point(), tol) else {
                continue;
            };
            let Ok(edge) = Edge::try_new(from, to, curve) else {
                continue;
            };
            let one = a[..p].iter().chain([&edge]).chain(&b[q..]);
            let other = b[..q].iter().cloned().chain([edge.inverse()]);
            let other: Vec<_> = other.chain(a[p..].iter().cloned()).collect();
            let one: Vec<_> = one.cloned().collect();
            let joined =
                [one, other].map(|edges| BoundaryWire::new(edges.into(), wires[i].status()));
            return Some(([i, j], joined));
        }
    }
    None
}

/// A curve on the surface of `domain` from one point to another that stays inside it, in the plane
/// that stands on the surface between them: a line or a conic where it is one, and otherwise a
/// spline as close as those of other cuts.
fn path_within(domain: &FaceDomain, from: Point3, to: Point3, tol: f64) -> Option<Curve> {
    const STEPS: usize = 64;
    let middle = from + (to - from) * 0.5;
    let (u, v) = search_nearest_parameter(&domain.surface, middle, None, 100)?;
    let up = domain.surface.normal(u, v);
    let plane = Surface::Plane(Plane::new(from, to, from + up));
    let inside = |points: &[Point3]| points[1..STEPS].iter().all(|&p| domain.contains(p));
    if let Some(points) = exact_path(&domain.surface, &plane, from, to, STEPS) {
        if !inside(&points) {
            return None;
        }
        if matches!(domain.surface, Surface::Plane(_)) {
            return Some(Curve::Line(Line(from, to)));
        }
        let points = PolylineCurve(points);
        return build_analytic_curve_for_polyline(&domain.surface, &plane, &points, tol);
    }
    // A hyperbola down the side of a cone, or a curve that is no conic: followed point by point.
    let way = to - from;
    let mut points = vec![from];
    for k in 1..STEPS {
        let (ahead, seeds) = (
            from + way * (k as f64 / STEPS as f64),
            [&domain.surface, &plane].map(|surface| SurfaceSeed::new(surface, None)),
        );
        let [on_face, on_plane] = seeds;
        let max_drift = 0.5 * way.magnitude();
        let found = double_projection_with_fallback(on_face, on_plane, ahead, way, 100, max_drift)?;
        points.push(found.0);
    }
    points.push(to);
    if !inside(&points) {
        return None;
    }
    let line = PolylineCurve(points);
    let cut = IntersectionCurve::new_unchecked(
        Box::new(domain.surface.clone()),
        Box::new(plane),
        line,
        tol,
    );
    promote_intersection_curve(&cut, tol, 0.0, 0.0).ok()
}

fn wire_edges_match_face(
    face: &Face<Point3, Curve, Surface>,
    loops: &Loops<Point3, Curve>,
) -> bool {
    let orig = face.absolute_boundaries();
    if orig.len() != loops.len() {
        return false;
    }
    orig.iter().zip(loops.iter()).all(|(ow, bw)| {
        ow.len() == bw.len()
            && ow
                .edge_iter()
                .zip(bw.iter())
                .all(|(oe, le)| oe.id() == le.id() && oe.orientation() == le.orientation())
    })
}

pub(crate) fn divide_faces(
    shell: &Shell<Point3, Curve, Surface>,
    loops_store: &LoopsStore<Point3, Curve>,
    coplanar_involved: &[bool],
    tol: f64,
) -> Result<FacesClassification<Point3, Curve, Surface>> {
    let mut res = FacesClassification::<Point3, Curve, Surface>::default();
    for (face_idx, (face, loops)) in shell.iter().zip(loops_store).enumerate() {
        stop::check();
        let is_coplanar = coplanar_involved.get(face_idx).copied().unwrap_or(false);
        if !is_coplanar
            && loops
                .iter()
                .all(|wire| wire.status() == ShapesOpStatus::Unknown)
            && wire_edges_match_face(face, loops)
        {
            res.push(face.clone(), FaceClassification::Unknown, face_idx);
        } else {
            for (new_face, status) in divide_one_face(face_idx, face, loops, tol)? {
                res.push(new_face, FaceClassification::from(status), face_idx);
            }
        }
    }
    Ok(res)
}

#[cfg(test)]
mod tests {
    use glam::DVec3;
    use truck_topology::Vertex;

    use super::*;
    use crate::Brep;

    #[test]
    fn a_face_holds_its_points_whichever_way_it_is_turned() {
        // The wall of a hole is a face turned round, and the plate around it has a hole in it.
        let plate = Brep::box_centered(DVec3::ZERO, DVec3::new(8.0, 8.0, 2.0)).unwrap();
        let drill = Brep::cylinder(DVec3::new(0.0, 0.0, -2.0), 1.0, 4.0).unwrap();
        let drilled = plate.difference(&drill, 0.01).unwrap();
        let (mut walls, mut tops) = (0, 0);
        for face in drilled.solid().face_iter() {
            let domain = FaceDomain::new(face, 0.01).unwrap();
            let held = |points: &[(f64, f64, f64)]| {
                let inside = |&&(x, y, z): &&(f64, f64, f64)| domain.contains(Point3::new(x, y, z));
                points.iter().filter(inside).count()
            };
            let corners: Vec<Point3> = face.vertex_iter().map(|v| v.point()).collect();
            if corners.iter().all(|p| p.x.hypot(p.y) < 1.01) {
                let around = (0..12).map(|i| (i as f64 * 30.0 + 7.0).to_radians().sin_cos());
                let around: Vec<_> = around.map(|(y, x)| (x, y, 0.3)).collect();
                walls += held(&around);
            } else if corners.iter().all(|p| (p.z - 1.0).abs() < 1e-9) {
                assert_eq!(held(&[(3.0, 0.5, 1.0), (-2.0, -2.0, 1.0)]), 2);
                assert_eq!(held(&[(0.2, 0.1, 1.0), (5.0, 0.0, 1.0)]), 0);
                tops += 1;
            }
        }
        assert_eq!((walls, tops), (12, 1));
    }

    /// A square divided along `wires`, each through the corners it names.
    fn divided(corners: &[(f64, f64)], wires: &[&[usize]]) -> Vec<f64> {
        let corners: Vec<Vertex<Point3>> = corners
            .iter()
            .map(|&(x, y)| Vertex::new(Point3::new(x, y, 0.0)))
            .collect();
        let mut edges: HashMap<(usize, usize), Edge<Point3, Curve>> = HashMap::new();
        let mut wire = |path: &[usize]| -> Wire<Point3, Curve> {
            let steps = path.iter().zip(path.iter().cycle().skip(1));
            let edge = |(&a, &b): (&usize, &usize)| {
                if let Some(back) = edges.get(&(b, a)) {
                    return back.inverse();
                }
                let line = Curve::Line(Line(corners[a].point(), corners[b].point()));
                let edge = Edge::new(&corners[a], &corners[b], line);
                edges.entry((a, b)).or_insert(edge).clone()
            };
            steps.map(edge).collect()
        };
        let plane = Plane::new(
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
        );
        let face = Face::new(vec![wire(&[0, 1, 2, 3])], plane.into());
        let loops = wires
            .iter()
            .map(|path| BoundaryWire::new(wire(path), ShapesOpStatus::Or));
        let parts = divide_one_face(0, &face, &loops.collect(), 0.01).unwrap();
        let area = |face: &Face<Point3, Curve, Surface>| {
            let outlines = face.boundaries();
            let outline = |w: &Wire<Point3, Curve>| {
                let points: Vec<Point3> = w.vertex_iter().map(|v| v.point()).collect();
                let next = points.iter().cycle().skip(1);
                points
                    .iter()
                    .zip(next)
                    .map(|(p, q)| 0.5 * (p.x * q.y - p.y * q.x))
                    .sum::<f64>()
            };
            outlines.iter().map(outline).sum::<f64>()
        };
        let mut areas: Vec<f64> = parts.iter().map(|(face, _)| area(face)).collect();
        areas.sort_by(f64::total_cmp);
        areas
    }

    #[test]
    fn outlines_that_touch_in_a_point_are_parted_there() {
        // A square with a corner in the middle of its lower side, and a triangle standing on it.
        let corners = [
            (0.0, 0.0),
            (4.0, 0.0),
            (4.0, 4.0),
            (0.0, 4.0),
            (2.0, 0.0),
            (3.0, 1.0),
            (1.0, 1.0),
        ];
        // What is left around the triangle passes the corner twice, and is one area still.
        let around = divided(&corners, &[&[0, 4, 6, 5, 4, 1, 2, 3], &[4, 5, 6]]);
        assert_eq!(around.len(), 3, "{around:?}");
        assert!(
            (around.iter().sum::<f64>() - 16.0).abs() < 1e-9,
            "{around:?}"
        );
        assert!((around[0] - 1.0).abs() < 1e-9, "{around:?}");
        // A triangle on its own, and one that touches it in a corner from outside.
        let corners = [
            (0.0, 0.0),
            (4.0, 0.0),
            (4.0, 4.0),
            (0.0, 4.0),
            (2.0, 2.0),
            (1.0, 3.0),
            (1.0, 1.0),
            (3.0, 1.5),
            (3.0, 2.5),
        ];
        let square = [0, 1, 2, 3];
        let beside = divided(
            &corners,
            &[&square, &[4, 5, 6], &[4, 7, 8], &[4, 6, 5, 4, 8, 7]],
        );
        // The two holes in the square touch as well, and the edge between them cuts off 0.75.
        let exact = [0.5, 0.75, 1.0, 13.75];
        let near = |(area, exact): (&f64, f64)| (area - exact).abs() < 1e-9;
        assert_eq!(beside.len(), 4, "{beside:?}");
        assert!(beside.iter().zip(exact).all(near), "{beside:?}");
        // Two triangles that only meet in the middle.
        let corners = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0), (2.0, 2.0)];
        let apart = divided(&corners, &[&[0, 1, 4, 2, 3, 4], &[1, 2, 4], &[3, 0, 4]]);
        assert_eq!(apart.len(), 4, "{apart:?}");
        assert!(
            apart.iter().all(|area| (area - 4.0).abs() < 1e-9),
            "{apart:?}"
        );
    }
}
