use std::collections::{BTreeMap, HashMap};
use std::f64::consts::{PI, TAU};

use glam::{DQuat, DVec2, DVec3};
use serde::{Deserialize, Serialize};

use crate::error::{CoreError, Result};
use crate::parallel::{fill, map, parts, threads_for};
use crate::stop;

fn check_finite(v: DVec3, context: &'static str) -> Result<()> {
    if !v.is_finite() {
        return Err(CoreError::NonFiniteCoordinate { context });
    }
    Ok(())
}

fn check_finite_f64(x: f64, context: &'static str) -> Result<()> {
    if !x.is_finite() {
        return Err(CoreError::NonFiniteCoordinate { context });
    }
    Ok(())
}

/// Axis-aligned bounding box in double precision.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BBox {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

impl BBox {
    pub fn from_points(points: &[DVec3]) -> Option<Self> {
        let first = *points.first()?;
        let mut min = first;
        let mut max = first;
        for &p in &points[1..] {
            min = min.min(p);
            max = max.max(p);
        }
        Some(Self {
            min: min.to_array(),
            max: max.to_array(),
        })
    }

    pub fn size(&self) -> [f64; 3] {
        [
            self.max[0] - self.min[0],
            self.max[1] - self.min[1],
            self.max[2] - self.min[2],
        ]
    }

    pub fn center(&self) -> [f64; 3] {
        [
            0.5 * (self.min[0] + self.max[0]),
            0.5 * (self.min[1] + self.max[1]),
            0.5 * (self.min[2] + self.max[2]),
        ]
    }

    pub fn merge(&self, other: &Self) -> Self {
        Self {
            min: [
                self.min[0].min(other.min[0]),
                self.min[1].min(other.min[1]),
                self.min[2].min(other.min[2]),
            ],
            max: [
                self.max[0].max(other.max[0]),
                self.max[1].max(other.max[1]),
                self.max[2].max(other.max[2]),
            ],
        }
    }
}

/// An ordered polyline curve in 3D space (open or closed).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Polyline {
    points: Vec<DVec3>,
    closed: bool,
}

impl Polyline {
    pub fn new(points: Vec<DVec3>, closed: bool) -> Result<Self> {
        let min_pts = if closed { 3 } else { 2 };
        if points.len() < min_pts {
            return Err(CoreError::InvalidParameter(format!(
                "{} polyline requires at least {min_pts} points, got {}",
                if closed { "closed" } else { "open" },
                points.len()
            )));
        }
        for &p in &points {
            check_finite(p, "polyline vertex")?;
        }
        Ok(Self { points, closed })
    }

    pub fn points(&self) -> &[DVec3] {
        &self.points
    }

    pub fn is_closed(&self) -> bool {
        self.closed
    }

    /// Regular polygon in the XY plane centered at `center`.
    pub fn polygon(center: DVec3, radius: f64, sides: usize) -> Result<Self> {
        check_finite(center, "polygon center")?;
        check_finite_f64(radius, "polygon radius")?;
        if radius <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "polygon radius must be > 0, got {radius}"
            )));
        }
        if sides < 3 {
            return Err(CoreError::InvalidParameter(format!(
                "polygon requires at least 3 sides, got {sides}"
            )));
        }

        let mut points = Vec::with_capacity(sides);
        for i in 0..sides {
            let angle = TAU * (i as f64) / (sides as f64);
            points.push(center + DVec3::new(radius * angle.cos(), radius * angle.sin(), 0.0));
        }
        Self::new(points, true)
    }

    /// Axis-aligned rectangle in the XY plane centered at `center`.
    pub fn rectangle(center: DVec3, width: f64, depth: f64) -> Result<Self> {
        check_finite(center, "rectangle center")?;
        check_finite_f64(width, "rectangle width")?;
        check_finite_f64(depth, "rectangle depth")?;
        if width <= 0.0 || depth <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "rectangle width and depth must be > 0, got ({width}, {depth})"
            )));
        }
        let hw = 0.5 * width;
        let hd = 0.5 * depth;
        let points = vec![
            center + DVec3::new(-hw, -hd, 0.0),
            center + DVec3::new(hw, -hd, 0.0),
            center + DVec3::new(hw, hd, 0.0),
            center + DVec3::new(-hw, hd, 0.0),
        ];
        Self::new(points, true)
    }

    /// Evaluate an arbitrary-degree Bezier curve from `control_points` using De Casteljau's algorithm.
    pub fn bezier(control_points: &[DVec3], segments: usize, closed: bool) -> Result<Self> {
        if control_points.len() < 2 {
            return Err(CoreError::InvalidParameter(format!(
                "bezier curve requires at least 2 control points, got {}",
                control_points.len()
            )));
        }
        let min_segs = if closed { 3 } else { 2 };
        if segments < min_segs {
            return Err(CoreError::InvalidParameter(format!(
                "bezier curve requires at least {min_segs} segments, got {segments}"
            )));
        }
        for &p in control_points {
            check_finite(p, "bezier control point")?;
        }

        let mut pts = control_points.to_vec();
        if closed {
            pts.push(control_points[0]);
        }

        let sample_count = if closed { segments } else { segments + 1 };
        let mut out = Vec::with_capacity(sample_count);
        let mut scratch = vec![DVec3::ZERO; pts.len()];

        for s in 0..sample_count {
            let t = (s as f64) / (segments as f64);
            scratch.copy_from_slice(&pts);
            for r in 1..pts.len() {
                for i in 0..(pts.len() - r) {
                    scratch[i] = scratch[i].lerp(scratch[i + 1], t);
                }
            }
            out.push(scratch[0]);
        }

        Self::new(out, closed)
    }

    /// Evaluate a uniform clamped (open) or periodic (closed) B-Spline curve via Cox-de Boor.
    pub fn bspline(
        control_points: &[DVec3],
        degree: usize,
        segments: usize,
        closed: bool,
    ) -> Result<Self> {
        if degree == 0 {
            return Err(CoreError::InvalidParameter(
                "bspline degree must be >= 1".into(),
            ));
        }
        if control_points.len() < degree + 1 {
            return Err(CoreError::InvalidParameter(format!(
                "bspline of degree {degree} requires at least {} control points, got {}",
                degree + 1,
                control_points.len()
            )));
        }
        let min_segs = if closed { 3 } else { 2 };
        if segments < min_segs {
            return Err(CoreError::InvalidParameter(format!(
                "bspline requires at least {min_segs} segments, got {segments}"
            )));
        }
        for &p in control_points {
            check_finite(p, "bspline control point")?;
        }

        let (pts, knots, t_start, t_end): (Vec<DVec3>, Vec<f64>, f64, f64) = if closed {
            // Periodic uniform B-spline: wrap first `degree` control points.
            let n = control_points.len();
            let mut wrapped = Vec::with_capacity(n + degree);
            wrapped.extend_from_slice(control_points);
            wrapped.extend_from_slice(&control_points[..degree]);
            let m = wrapped.len() + degree + 1;
            let knots: Vec<f64> = (0..m).map(|i| i as f64).collect();
            (wrapped, knots, degree as f64, (n + degree) as f64)
        } else {
            // Open clamped uniform knot vector in [0, 1].
            let n = control_points.len();
            let num_knots = n + degree + 1;
            let internal_spans = n - degree;
            let mut knots = Vec::with_capacity(num_knots);
            for i in 0..num_knots {
                if i <= degree {
                    knots.push(0.0);
                } else if i >= n {
                    knots.push(1.0);
                } else {
                    knots.push(((i - degree) as f64) / (internal_spans as f64));
                }
            }
            (control_points.to_vec(), knots, 0.0, 1.0)
        };

        let sample_count = if closed { segments } else { segments + 1 };
        let mut out = Vec::with_capacity(sample_count);
        for s in 0..sample_count {
            let u = (s as f64) / (segments as f64);
            let t = t_start + (t_end - t_start) * u;
            out.push(eval_de_boor(&pts, &knots, degree, t));
        }

        Self::new(out, closed)
    }

    pub fn centroid(&self) -> DVec3 {
        let sum: DVec3 = self.points.iter().copied().sum();
        sum / (self.points.len() as f64)
    }

    pub fn translate(&self, delta: DVec3) -> Result<Self> {
        check_finite(delta, "translation vector")?;
        let points = self.points.iter().map(|&p| p + delta).collect();
        Self::new(points, self.closed)
    }

    pub fn rotate_axis(&self, origin: DVec3, axis: DVec3, angle_deg: f64) -> Result<Self> {
        check_finite(origin, "rotation origin")?;
        check_finite(axis, "rotation axis")?;
        check_finite_f64(angle_deg, "rotation angle")?;
        let norm_axis = axis.try_normalize().ok_or_else(|| {
            CoreError::InvalidParameter("rotation axis cannot be zero vector".into())
        })?;
        let q = DQuat::from_axis_angle(norm_axis, angle_deg.to_radians());
        let points = self
            .points
            .iter()
            .map(|&p| origin + q.mul_vec3(p - origin))
            .collect();
        Self::new(points, self.closed)
    }

    pub fn scale_about(&self, origin: DVec3, factor: DVec3) -> Result<Self> {
        check_finite(origin, "scale origin")?;
        check_finite(factor, "scale factor")?;
        let points = self
            .points
            .iter()
            .map(|&p| origin + (p - origin) * factor)
            .collect();
        Self::new(points, self.closed)
    }

    pub fn bbox(&self) -> Option<BBox> {
        BBox::from_points(&self.points)
    }

    /// Straight segments `(start, end)` in order, including the closing segment of a closed polyline.
    pub fn segments(&self) -> impl Iterator<Item = (DVec3, DVec3)> + '_ {
        let n = self.points.len();
        let seg_count = if self.closed { n } else { n - 1 };
        (0..seg_count).map(move |i| (self.points[i], self.points[(i + 1) % n]))
    }

    /// Total arc length: the sum of segment lengths, closing segment included when closed.
    pub fn length(&self) -> Result<f64> {
        let len: f64 = self.segments().map(|(a, b)| a.distance(b)).sum();
        check_finite_f64(len, "curve length")?;
        Ok(len)
    }

    fn require_length(&self) -> Result<f64> {
        let total = self.length()?;
        if total <= 1e-12 {
            return Err(CoreError::InvalidParameter("curve has zero length".into()));
        }
        Ok(total)
    }

    /// Point at normalized arc-length parameter `t` in `[0, 1]`
    /// (0 = start, 1 = end; on a closed curve 1 is back at the start).
    pub fn point_at(&self, t: f64) -> Result<DVec3> {
        check_finite_f64(t, "curve parameter t")?;
        if !(0.0..=1.0).contains(&t) {
            return Err(CoreError::InvalidParameter(format!(
                "curve parameter t must be in [0, 1], got {t}"
            )));
        }
        Ok(self.points_at(&[t])?[0])
    }

    /// Divide the curve into `count` segments of equal arc length.
    /// Returns `(point, t)` pairs, `t` being the normalized arc-length parameter:
    /// `count + 1` pairs for an open curve (both ends included), `count` for a closed one
    /// (its end coincides with its start).
    pub fn divide(&self, count: usize) -> Result<Vec<(DVec3, f64)>> {
        if count == 0 {
            return Err(CoreError::InvalidParameter("divide count must be >= 1".into()));
        }
        let n_points = if self.closed { count } else { count + 1 };
        let ts: Vec<f64> = (0..n_points).map(|k| k as f64 / count as f64).collect();
        let points = self.points_at(&ts)?;
        Ok(points.into_iter().zip(ts).collect())
    }

    /// Points at ascending normalized arc-length parameters, walking the curve once.
    fn points_at(&self, ts: &[f64]) -> Result<Vec<DVec3>> {
        let total = self.require_length()?;
        let segs: Vec<(DVec3, DVec3, f64)> =
            self.segments().map(|(a, b)| (a, b, a.distance(b))).collect();
        let end = if self.closed { self.points[0] } else { self.points[self.points.len() - 1] };
        let mut out = Vec::with_capacity(ts.len());
        let mut seg_idx = 0;
        let mut walked = 0.0;
        for &t in ts {
            if t >= 1.0 {
                out.push(end);
                continue;
            }
            let target = t * total;
            while seg_idx + 1 < segs.len() && walked + segs[seg_idx].2 <= target {
                walked += segs[seg_idx].2;
                seg_idx += 1;
            }
            let (a, b, len) = segs[seg_idx];
            let p = if len > 0.0 {
                a.lerp(b, ((target - walked) / len).clamp(0.0, 1.0))
            } else {
                a
            };
            check_finite(p, "curve point")?;
            out.push(p);
        }
        Ok(out)
    }

    /// Closest point on the curve to `query`.
    /// Returns `(point, t, distance)`, `t` being the normalized arc-length parameter in `[0, 1]`.
    /// Ties resolve to the earliest point along the curve.
    pub fn closest_point(&self, query: DVec3) -> Result<(DVec3, f64, f64)> {
        check_finite(query, "closest point query")?;
        let total = self.length()?;
        let mut best = (self.points[0], 0.0, f64::INFINITY);
        let mut walked = 0.0;
        for (a, b) in self.segments() {
            let ab = b - a;
            let len_sq = ab.length_squared();
            let f = if len_sq > 0.0 {
                ((query - a).dot(ab) / len_sq).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let p = a + ab * f;
            let d_sq = p.distance_squared(query);
            let len = len_sq.sqrt();
            if d_sq < best.2 {
                best = (p, walked + f * len, d_sq);
            }
            walked += len;
        }
        let (point, along, _) = best;
        let distance = point.distance(query);
        check_finite(point, "closest point")?;
        check_finite_f64(distance, "closest point distance")?;
        let t = if total > 1e-12 { (along / total).clamp(0.0, 1.0) } else { 0.0 };
        Ok((point, t, distance))
    }
}

/// Diagnostic summary of a mesh for AI self-inspection.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MeshStats {
    pub vertex_count: usize,
    pub face_count: usize,
    pub bbox: Option<BBox>,
    pub size: Option<[f64; 3]>,
    pub degenerate_faces: usize,
    pub open_boundary_edges: usize,
    pub non_manifold_edges: usize,
    pub is_watertight: bool,
    pub surface_area: f64,
}

/// Most Taubin smoothing passes one call runs; each pass touches every vertex.
pub const MAX_SMOOTH_ITERATIONS: usize = 1000;
/// Most triangles that [`Mesh::subdivide_loop`] makes, which takes some 3 GB.
pub const MAX_SUBDIVIDED_TRIANGLES: usize = 10_000_000;

/// Faces and vertices that are worth a thread of their own.
const FACES_EACH: usize = 20_000;
const VERTICES_EACH: usize = 10_000;

/// An edge between vertices `a <= b`, and how many faces run along it from `a` to `b` and back.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct EdgeUse {
    pub a: u32,
    pub b: u32,
    pub forward: u32,
    pub back: u32,
}

impl EdgeUse {
    fn count(&self) -> u32 {
        self.forward + self.back
    }

    /// Whether two faces run along the edge, one each way.
    pub fn is_paired(&self) -> bool {
        (self.forward, self.back) == (1, 1)
    }
}

/// The sides of triangles, each from a vertex to the next.
pub(crate) fn sides_of(faces: &[[u32; 3]]) -> impl Iterator<Item = (u32, u32)> {
    faces.iter().flat_map(|&[a, b, c]| [(a, b), (b, c), (c, a)])
}

/// Every edge between `n` vertices once, in the order of its lower and then its higher vertex,
/// with how often `sides` of faces run along it each way.
pub(crate) fn edge_uses<I: Iterator<Item = (u32, u32)>>(n: usize, sides: impl Fn() -> I) -> Vec<EdgeUse> {
    // The sides, sorted by their lower vertex: the higher one, and the way round in the lowest bit.
    let mut starts = vec![0usize; n + 1];
    for (u, v) in sides() {
        starts[u.min(v) as usize + 1] += 1;
    }
    for i in 0..n {
        starts[i + 1] += starts[i];
    }
    let mut free = starts.clone();
    let mut ends = vec![0u64; starts[n]];
    for (u, v) in sides() {
        let place = &mut free[u.min(v) as usize];
        ends[*place] = u64::from(u.max(v)) << 1 | u64::from(u > v);
        *place += 1;
    }
    let threads = threads_for(starts[n], 3 * FACES_EACH);
    let found = map(&parts(n, threads), threads, |vertices| {
        let mut edges: Vec<EdgeUse> = Vec::with_capacity(starts[vertices.end] - starts[vertices.start]);
        let mut here = Vec::new();
        for a in vertices.clone() {
            here.clear();
            here.extend_from_slice(&ends[starts[a]..starts[a + 1]]);
            here.sort_unstable();
            let first = edges.len();
            for end in &here {
                let b = (end >> 1) as u32;
                if edges.len() == first || edges.last().is_some_and(|e| e.b != b) {
                    edges.push(EdgeUse { a: a as u32, b, forward: 0, back: 0 });
                }
                let edge = edges.last_mut().expect("one was just put there");
                if end & 1 == 0 { edge.forward += 1 } else { edge.back += 1 }
            }
        }
        edges
    });
    found.concat()
}

/// Validated indexed triangle mesh in double precision.
/// Invariant: all vertex coordinates are finite, all face indices are in bounds,
/// and if `face_colors` is `Some`, its length equals `faces.len()`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Mesh {
    vertices: Vec<DVec3>,
    faces: Vec<[u32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    face_colors: Option<Vec<[u8; 3]>>,
}

impl Mesh {
    pub fn empty() -> Self {
        Self {
            vertices: Vec::new(),
            faces: Vec::new(),
            face_colors: None,
        }
    }

    pub fn new(vertices: Vec<DVec3>, faces: Vec<[u32; 3]>) -> Result<Self> {
        if vertices.len() > u32::MAX as usize {
            return Err(CoreError::VertexOverflow);
        }
        for &v in &vertices {
            check_finite(v, "mesh vertex")?;
        }
        let vertex_count = vertices.len();
        for (face_index, &[a, b, c]) in faces.iter().enumerate() {
            for idx in [a as usize, b as usize, c as usize] {
                if idx >= vertex_count {
                    return Err(CoreError::MeshIndexOutOfBounds {
                        face_index,
                        vertex_index: idx,
                        vertex_count,
                    });
                }
            }
        }
        Ok(Self {
            vertices,
            faces,
            face_colors: None,
        })
    }

    pub fn with_face_colors(mut self, colors: Vec<[u8; 3]>) -> Result<Self> {
        if colors.len() != self.faces.len() {
            return Err(CoreError::InvalidParameter(format!(
                "face_colors length ({}) must match face count ({})",
                colors.len(),
                self.faces.len()
            )));
        }
        self.face_colors = Some(colors);
        Ok(self)
    }

    pub fn vertices(&self) -> &[DVec3] {
        &self.vertices
    }

    pub fn faces(&self) -> &[[u32; 3]] {
        &self.faces
    }

    pub fn face_colors(&self) -> Option<&[[u8; 3]]> {
        self.face_colors.as_deref()
    }

    pub fn bbox(&self) -> Option<BBox> {
        BBox::from_points(&self.vertices)
    }

    /// Axis-aligned watertight box centered at `center` with dimensions `size` (x, y, z).
    pub fn box_centered(center: DVec3, size: DVec3) -> Result<Self> {
        check_finite(center, "box center")?;
        check_finite(size, "box size")?;
        if size.x <= 0.0 || size.y <= 0.0 || size.z <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "box dimensions must be > 0, got ({}, {}, {})",
                size.x, size.y, size.z
            )));
        }

        let h = size * 0.5;
        let vertices = vec![
            center + DVec3::new(-h.x, -h.y, -h.z), // 0
            center + DVec3::new(h.x, -h.y, -h.z),  // 1
            center + DVec3::new(h.x, h.y, -h.z),   // 2
            center + DVec3::new(-h.x, h.y, -h.z),  // 3
            center + DVec3::new(-h.x, -h.y, h.z),  // 4
            center + DVec3::new(h.x, -h.y, h.z),   // 5
            center + DVec3::new(h.x, h.y, h.z),    // 6
            center + DVec3::new(-h.x, h.y, h.z),   // 7
        ];

        // Outward-facing counter-clockwise triangles.
        let faces = vec![
            // Bottom (-Z)
            [0, 2, 1],
            [0, 3, 2],
            // Top (+Z)
            [4, 5, 6],
            [4, 6, 7],
            // Front (-Y)
            [0, 1, 5],
            [0, 5, 4],
            // Back (+Y)
            [2, 3, 7],
            [2, 7, 6],
            // Left (-X)
            [3, 0, 4],
            [3, 4, 7],
            // Right (+X)
            [1, 2, 6],
            [1, 6, 5],
        ];

        Self::new(vertices, faces)
    }

    /// Flat rectangular grid mesh in the XY plane centered at `center`: `u_count` x `v_count`
    /// quads, each split into two triangles with the diagonal alternating in a checkerboard so
    /// the grid has no preferred direction. Faces point +Z.
    pub fn plane(center: DVec3, width: f64, depth: f64, u_count: usize, v_count: usize) -> Result<Self> {
        check_finite(center, "plane center")?;
        check_finite_f64(width, "plane width")?;
        check_finite_f64(depth, "plane depth")?;
        if width <= 0.0 || depth <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "plane width and depth must be > 0, got width={width}, depth={depth}"
            )));
        }
        if u_count == 0 || v_count == 0 {
            return Err(CoreError::InvalidParameter(format!(
                "plane needs at least 1 x 1 faces, got {u_count} x {v_count}"
            )));
        }
        let too_many = || CoreError::InvalidParameter("plane has too many vertices".into());
        let cols = u_count.checked_add(1).ok_or_else(too_many)?;
        let vertex_count = v_count
            .checked_add(1)
            .and_then(|rows| cols.checked_mul(rows))
            .filter(|&c| c <= u32::MAX as usize)
            .ok_or_else(too_many)?;
        let face_count = u_count
            .checked_mul(v_count)
            .and_then(|q| q.checked_mul(2))
            .ok_or_else(too_many)?;
        let mut vertices = Vec::with_capacity(vertex_count);
        for j in 0..=v_count {
            for i in 0..=u_count {
                vertices.push(
                    center
                        + DVec3::new(
                            width * (i as f64 / u_count as f64 - 0.5),
                            depth * (j as f64 / v_count as f64 - 0.5),
                            0.0,
                        ),
                );
            }
        }
        let mut faces = Vec::with_capacity(face_count);
        for j in 0..v_count {
            for i in 0..u_count {
                let a = (j * cols + i) as u32;
                let b = a + 1;
                let c = a + cols as u32 + 1;
                let d = a + cols as u32;
                if (i + j) % 2 == 0 {
                    faces.push([a, b, c]);
                    faces.push([a, c, d]);
                } else {
                    faces.push([a, b, d]);
                    faces.push([b, c, d]);
                }
            }
        }
        Self::new(vertices, faces)
    }

    /// Indices of vertices on an open boundary (an edge used by exactly one face), ascending.
    pub fn boundary_vertex_indices(&self) -> Vec<usize> {
        let mut edge_use: std::collections::BTreeMap<(u32, u32), usize> = std::collections::BTreeMap::new();
        for f in &self.faces {
            for k in 0..3 {
                let (a, b) = (f[k], f[(k + 1) % 3]);
                *edge_use.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
        let mut on_boundary = vec![false; self.vertices.len()];
        for ((a, b), n) in edge_use {
            if n == 1 {
                on_boundary[a as usize] = true;
                on_boundary[b as usize] = true;
            }
        }
        (0..self.vertices.len()).filter(|&i| on_boundary[i]).collect()
    }

    /// Return a copy with the same faces (and colours) on new vertex positions.
    pub fn with_vertices(&self, vertices: Vec<DVec3>) -> Result<Self> {
        if vertices.len() != self.vertices.len() {
            return Err(CoreError::InvalidParameter(format!(
                "mesh has {} vertices, got {} new positions",
                self.vertices.len(),
                vertices.len()
            )));
        }
        for &v in &vertices {
            check_finite(v, "mesh vertex")?;
        }
        Ok(Self { vertices, faces: self.faces.clone(), face_colors: self.face_colors.clone() })
    }

    /// Watertight cylinder along the Z axis, base at `base_center`.
    pub fn cylinder(base_center: DVec3, radius: f64, height: f64, segments: usize) -> Result<Self> {
        check_finite(base_center, "cylinder base")?;
        check_finite_f64(radius, "cylinder radius")?;
        check_finite_f64(height, "cylinder height")?;
        if radius <= 0.0 || height <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "cylinder radius and height must be > 0, got radius={radius}, height={height}"
            )));
        }
        if segments < 3 {
            return Err(CoreError::InvalidParameter(format!(
                "cylinder requires at least 3 segments, got {segments}"
            )));
        }

        let bottom = Polyline::polygon(base_center, radius, segments)?;
        let top = bottom.translate(DVec3::new(0.0, 0.0, height))?;
        Self::loft(&[bottom, top], true)
    }

    /// UV sphere centered at `center`.
    pub fn sphere(center: DVec3, radius: f64, u_segments: usize, v_segments: usize) -> Result<Self> {
        check_finite(center, "sphere center")?;
        check_finite_f64(radius, "sphere radius")?;
        if radius <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "sphere radius must be > 0, got {radius}"
            )));
        }
        if u_segments < 3 || v_segments < 2 {
            return Err(CoreError::InvalidParameter(format!(
                "sphere requires u_segments >= 3 and v_segments >= 2, got ({u_segments}, {v_segments})"
            )));
        }

        let mut vertices = Vec::with_capacity(2 + u_segments * (v_segments - 1));
        let mut faces = Vec::new();

        // Bottom pole (index 0) and top pole (index 1).
        vertices.push(center + DVec3::new(0.0, 0.0, -radius));
        vertices.push(center + DVec3::new(0.0, 0.0, radius));

        for iv in 1..v_segments {
            let phi = -0.5 * PI + PI * (iv as f64) / (v_segments as f64);
            let ring_r = radius * phi.cos();
            let z = radius * phi.sin();
            for iu in 0..u_segments {
                let theta = TAU * (iu as f64) / (u_segments as f64);
                vertices.push(
                    center + DVec3::new(ring_r * theta.cos(), ring_r * theta.sin(), z),
                );
            }
        }

        let ring_idx = |ring: usize, iu: usize| -> u32 {
            (2 + ring * u_segments + (iu % u_segments)) as u32
        };

        // Bottom cap to ring 0 (outward normal points -Z).
        for iu in 0..u_segments {
            let a = ring_idx(0, iu);
            let b = ring_idx(0, iu + 1);
            faces.push([0, b, a]);
        }

        // Middle bands.
        for ring in 0..(v_segments - 2) {
            for iu in 0..u_segments {
                let a = ring_idx(ring, iu);
                let b = ring_idx(ring, iu + 1);
                let c = ring_idx(ring + 1, iu + 1);
                let d = ring_idx(ring + 1, iu);
                faces.push([a, b, c]);
                faces.push([a, c, d]);
            }
        }

        // Top cap from last ring to top pole (index 1).
        let last_ring = v_segments - 2;
        for iu in 0..u_segments {
            let a = ring_idx(last_ring, iu);
            let b = ring_idx(last_ring, iu + 1);
            faces.push([a, b, 1]);
        }

        Self::new(vertices, faces)
    }

    /// Loft a sequence of curves with matching point counts into a triangle mesh.
    /// If `cap` is true and the curves are closed, both ends are closed too: by a fan around the
    /// middle where that covers the end just once, and otherwise by triangles between its points.
    pub fn loft(curves: &[Polyline], cap: bool) -> Result<Self> {
        if curves.len() < 2 {
            return Err(CoreError::InvalidParameter(format!(
                "loft requires at least 2 curves, got {}",
                curves.len()
            )));
        }

        let closed = curves[0].is_closed();
        let mut n_pts = curves[0].points().len();
        for (idx, c) in curves.iter().enumerate().skip(1) {
            if c.is_closed() != closed {
                return Err(CoreError::InvalidParameter(format!(
                    "loft curve {idx} closed={} does not match curve 0 closed={closed}",
                    c.is_closed()
                )));
            }
            if c.points().len() != n_pts {
                return Err(CoreError::InvalidParameter(format!(
                    "loft requires matching point counts across all curves: curve 0 has {n_pts}, curve {idx} has {}",
                    c.points().len()
                )));
            }
        }

        // A point that comes twice in a row, such as a first one repeated to close the curve,
        // would leave sides without width, and a solid that isn't closed.
        let mut kept: Vec<usize> = (0..n_pts).collect();
        if cap && closed {
            kept.retain(|&i| curves.iter().any(|c| c.points()[i] != c.points()[(i + 1) % n_pts]));
            if kept.len() < 3 {
                kept = (0..n_pts).collect();
            }
        }
        n_pts = kept.len();

        let mut vertices = Vec::with_capacity(curves.len() * n_pts + if cap && closed { 2 } else { 0 });
        for c in curves {
            vertices.extend(kept.iter().map(|&i| c.points()[i]));
        }

        let mut faces = Vec::new();
        let seg_count = if closed { n_pts } else { n_pts - 1 };

        for row in 0..(curves.len() - 1) {
            let r0 = row * n_pts;
            let r1 = (row + 1) * n_pts;
            for i in 0..seg_count {
                let next_i = (i + 1) % n_pts;
                let a = (r0 + i) as u32;
                let b = (r0 + next_i) as u32;
                let c = (r1 + next_i) as u32;
                let d = (r1 + i) as u32;
                faces.push([a, b, c]);
                faces.push([a, c, d]);
            }
        }

        if cap && closed {
            // Start cap: reverse winding relative to side strip bottom edge (a -> b).
            // End cap: forward winding relative to top edge (d -> c).
            for (first, forward) in [(0, false), ((curves.len() - 1) * n_pts, true)] {
                let end = &vertices[first..first + n_pts];
                let middle = end.iter().copied().sum::<DVec3>() / n_pts as f64;
                let triangles = end_triangles(end, middle).unwrap_or_else(|| {
                    vertices.push(middle);
                    let middle = (vertices.len() - 1 - first) as u32;
                    (0..n_pts).map(|i| [middle, i as u32, ((i + 1) % n_pts) as u32]).collect()
                });
                faces.extend(triangles.into_iter().map(|t| {
                    let [a, b, c] = t.map(|i| i + first as u32);
                    if forward { [a, b, c] } else { [a, c, b] }
                }));
            }

            // Ensure outward-facing winding regardless of curve orientation or loft direction
            // (e.g., extruding along -Z) by checking signed volume.
            let signed_vol6: f64 = faces
                .iter()
                .map(|&[a, b, c]| {
                    let va = vertices[a as usize];
                    let vb = vertices[b as usize];
                    let vc = vertices[c as usize];
                    va.dot(vb.cross(vc))
                })
                .sum();
            if signed_vol6 < 0.0 {
                for face in &mut faces {
                    face.swap(1, 2);
                }
            }
        }

        Self::new(vertices, faces)
    }

    /// Extrude a polyline along `vector`.
    pub fn extrude(curve: &Polyline, vector: DVec3, cap: bool) -> Result<Self> {
        check_finite(vector, "extrude vector")?;
        if vector.length_squared() <= 1e-24 {
            return Err(CoreError::InvalidParameter(
                "extrude vector cannot be zero".into(),
            ));
        }
        let end = curve.translate(vector)?;
        Self::loft(&[curve.clone(), end], cap)
    }

    /// Merge multiple meshes into a single mesh with safe index offsetting.
    pub fn merge(meshes: &[&Mesh]) -> Result<Self> {
        let total_verts: usize = meshes.iter().map(|m| m.vertices.len()).sum();
        if total_verts > u32::MAX as usize {
            return Err(CoreError::VertexOverflow);
        }
        let total_faces: usize = meshes.iter().map(|m| m.faces.len()).sum();
        let any_colors = meshes.iter().any(|m| m.face_colors.is_some());

        let mut vertices = Vec::with_capacity(total_verts);
        let mut faces = Vec::with_capacity(total_faces);
        let mut face_colors = if any_colors {
            Some(Vec::with_capacity(total_faces))
        } else {
            None
        };

        for mesh in meshes {
            let offset = vertices.len() as u32;
            vertices.extend_from_slice(&mesh.vertices);
            for &[a, b, c] in &mesh.faces {
                faces.push([a + offset, b + offset, c + offset]);
            }
            if let Some(colors) = &mut face_colors {
                if let Some(src) = &mesh.face_colors {
                    colors.extend_from_slice(src);
                } else {
                    colors.extend(std::iter::repeat_n([178, 194, 214], mesh.faces.len()));
                }
            }
        }

        let merged = Self::new(vertices, faces)?;
        match face_colors {
            Some(c) => merged.with_face_colors(c),
            None => Ok(merged),
        }
    }

    pub fn translate(&self, delta: DVec3) -> Result<Self> {
        check_finite(delta, "translation vector")?;
        let vertices = self.vertices.iter().map(|&v| v + delta).collect();
        let out = Self::new(vertices, self.faces.clone())?;
        match &self.face_colors {
            Some(c) => out.with_face_colors(c.clone()),
            None => Ok(out),
        }
    }

    pub fn rotate_axis(&self, origin: DVec3, axis: DVec3, angle_deg: f64) -> Result<Self> {
        check_finite(origin, "rotation origin")?;
        check_finite(axis, "rotation axis")?;
        check_finite_f64(angle_deg, "rotation angle")?;
        let norm_axis = axis.try_normalize().ok_or_else(|| {
            CoreError::InvalidParameter("rotation axis cannot be zero vector".into())
        })?;
        let q = DQuat::from_axis_angle(norm_axis, angle_deg.to_radians());
        let vertices = self
            .vertices
            .iter()
            .map(|&v| origin + q.mul_vec3(v - origin))
            .collect();
        let out = Self::new(vertices, self.faces.clone())?;
        match &self.face_colors {
            Some(c) => out.with_face_colors(c.clone()),
            None => Ok(out),
        }
    }

    pub fn scale_about(&self, origin: DVec3, factor: DVec3) -> Result<Self> {
        check_finite(origin, "scale origin")?;
        check_finite(factor, "scale factor")?;
        let vertices = self
            .vertices
            .iter()
            .map(|&v| origin + (v - origin) * factor)
            .collect();
        // Flip winding if reflection (negative determinant) so normals remain outward.
        let det = factor.x * factor.y * factor.z;
        let faces = if det < 0.0 {
            self.faces.iter().map(|&[a, b, c]| [a, c, b]).collect()
        } else {
            self.faces.clone()
        };
        let out = Self::new(vertices, faces)?;
        match &self.face_colors {
            Some(c) => out.with_face_colors(c.clone()),
            None => Ok(out),
        }
    }

    /// Smooth triangle mesh using Loop subdivision (4x triangles per iteration).
    /// Preserves manifold topology and handles both closed solids and open boundaries.
    pub fn subdivide_loop(&self, iterations: usize) -> Result<Self> {
        if iterations > 6 {
            return Err(CoreError::InvalidParameter(format!(
                "subdivide_loop iterations capped at 6 to prevent exponential blowup, got {iterations}"
            )));
        }
        let (had, makes) = (self.faces.len(), self.faces.len().saturating_mul(1 << (2 * iterations)));
        if makes > MAX_SUBDIVIDED_TRIANGLES {
            return Err(CoreError::InvalidParameter(format!(
                "subdividing {had} triangles {iterations} time(s) makes {makes}, and the limit is {MAX_SUBDIVIDED_TRIANGLES}: use fewer iterations or a coarser mesh"
            )));
        }
        let mut current = self.clone();
        for _ in 0..iterations {
            stop::check();
            current = loop_subdivide_once(&current)?;
        }
        Ok(current)
    }

    /// Non-shrinking Taubin smoothing (alternating +lambda / -mu Laplacian steps).
    pub fn smooth_taubin(&self, iterations: usize, lambda: f64) -> Result<Self> {
        check_finite_f64(lambda, "smooth lambda")?;
        if iterations > MAX_SMOOTH_ITERATIONS {
            return Err(CoreError::InvalidParameter(format!(
                "smoothing iterations must be at most {MAX_SMOOTH_ITERATIONS}, got {iterations}"
            )));
        }
        if lambda <= 0.0 || lambda >= 1.0 {
            return Err(CoreError::InvalidParameter(format!(
                "smooth factor must be in (0, 1), got {lambda}"
            )));
        }
        if iterations == 0 || self.faces.is_empty() {
            return Ok(self.clone());
        }

        let n = self.vertices.len();
        let edges = self.edge_uses();
        // The neighbours of each vertex, in order, and whether its ring is the rim of a hole: then
        // it has only those along the rim.
        let mut on_rim = vec![false; n];
        for e in edges.iter().filter(|e| e.count() == 1) {
            on_rim[e.a as usize] = true;
            on_rim[e.b as usize] = true;
        }
        let in_ring = |e: &EdgeUse, i: u32| e.count() == 1 || !on_rim[i as usize];
        let mut starts = vec![0usize; n + 1];
        for e in &edges {
            starts[e.a as usize + 1] += usize::from(in_ring(e, e.a));
            starts[e.b as usize + 1] += usize::from(in_ring(e, e.b));
        }
        for i in 0..n {
            starts[i + 1] += starts[i];
        }
        let mut free = starts.clone();
        let mut rings = vec![0u32; starts[n]];
        for e in &edges {
            for (i, other) in [(e.a, e.b), (e.b, e.a)] {
                if in_ring(e, i) {
                    rings[free[i as usize]] = other;
                    free[i as usize] += 1;
                }
            }
        }

        // Standard Taubin passband k_PB = 0.1 => 1/lambda + 1/mu = 0.1.
        let mu = -lambda / (1.0 - 0.1 * lambda);
        let mut verts = self.vertices.clone();
        let mut next = vec![DVec3::ZERO; n];
        let threads = threads_for(n, VERTICES_EACH);

        for _ in 0..iterations {
            stop::check();
            for factor in [lambda, mu] {
                fill(&mut next, 1, threads, |part, next| {
                    for (i, next) in part.zip(next) {
                        let ring = &rings[starts[i]..starts[i + 1]];
                        if ring.is_empty() {
                            *next = verts[i];
                            continue;
                        }
                        let avg: DVec3 =
                            ring.iter().map(|&j| verts[j as usize]).sum::<DVec3>() / (ring.len() as f64);
                        *next = verts[i] + (avg - verts[i]) * factor;
                    }
                });
                std::mem::swap(&mut verts, &mut next);
            }
        }

        let out = Self::new(verts, self.faces.clone())?;
        match &self.face_colors {
            Some(c) => out.with_face_colors(c.clone()),
            None => Ok(out),
        }
    }

    /// Every edge once, in the order of its lower and then its higher vertex, with how often faces
    /// run along it each way.
    fn edge_uses(&self) -> Vec<EdgeUse> {
        edge_uses(self.vertices.len(), || sides_of(&self.faces))
    }

    /// Compute geometric and topological diagnostics (watertightness, surface area, bbox).
    pub fn stats(&self) -> MeshStats {
        let bbox = self.bbox();
        let size = bbox.map(|b| b.size());

        let mut degenerate_faces = 0usize;
        let mut surface_area = 0.0f64;
        for &[a, b, c] in &self.faces {
            let va = self.vertices[a as usize];
            let vb = self.vertices[b as usize];
            let vc = self.vertices[c as usize];
            let area = 0.5 * (vb - va).cross(vc - va).length();
            if area <= 1e-12 || a == b || b == c || c == a {
                degenerate_faces += 1;
            }
            surface_area += area;
        }

        let mut open_boundary_edges = 0usize;
        let mut non_manifold_edges = 0usize;
        for e in self.edge_uses() {
            if e.count() == 1 {
                open_boundary_edges += 1;
            } else if !e.is_paired() {
                // Consistent manifold orientation requires one (a, b) and one (b, a).
                non_manifold_edges += 1;
            }
        }

        let is_watertight = !self.faces.is_empty()
            && open_boundary_edges == 0
            && non_manifold_edges == 0
            && degenerate_faces == 0;

        MeshStats {
            vertex_count: self.vertices.len(),
            face_count: self.faces.len(),
            bbox,
            size,
            degenerate_faces,
            open_boundary_edges,
            non_manifold_edges,
            is_watertight,
            surface_area,
        }
    }
}

fn eval_de_boor(control_points: &[DVec3], knots: &[f64], degree: usize, t: f64) -> DVec3 {
    let n = control_points.len();
    // Locate knot span k such that knots[k] <= t < knots[k + 1], clamping at the end.
    let mut k = degree;
    if t >= knots[n] {
        k = n - 1;
    } else {
        for i in degree..n {
            if t >= knots[i] && t < knots[i + 1] {
                k = i;
                break;
            }
        }
    }

    let mut d: Vec<DVec3> = (0..=degree).map(|j| control_points[k - degree + j]).collect();
    for r in 1..=degree {
        for j in (r..=degree).rev() {
            let idx = k - degree + j;
            let denom = knots[idx + degree + 1 - r] - knots[idx];
            let alpha = if denom.abs() <= 1e-15 {
                0.0
            } else {
                (t - knots[idx]) / denom
            };
            d[j] = d[j - 1].lerp(d[j], alpha);
        }
    }
    d[degree]
}

fn loop_subdivide_once(mesh: &Mesh) -> Result<Mesh> {
    if mesh.faces.is_empty() {
        return Ok(mesh.clone());
    }

    let old_n = mesh.vertices.len();
    // Map undirected edge (u < v) -> list of opposite vertices in adjacent triangles (deterministic order).
    let mut edge_opposites: BTreeMap<(u32, u32), Vec<u32>> = BTreeMap::new();
    for &[a, b, c] in &mesh.faces {
        stop::check();
        for (u, v, opp) in [(a, b, c), (b, c, a), (c, a, b)] {
            let key = if u < v { (u, v) } else { (v, u) };
            edge_opposites.entry(key).or_default().push(opp);
        }
    }

    // Build 1-ring adjacency and boundary adjacency for updating even vertices.
    let mut neighbors: Vec<Vec<usize>> = vec![Vec::new(); old_n];
    let mut boundary_neighbors: Vec<Vec<usize>> = vec![Vec::new(); old_n];
    for (&(u, v), opps) in &edge_opposites {
        stop::check();
        let ui = u as usize;
        let vi = v as usize;
        neighbors[ui].push(vi);
        neighbors[vi].push(ui);
        if opps.len() == 1 {
            boundary_neighbors[ui].push(vi);
            boundary_neighbors[vi].push(ui);
        }
    }

    let mut new_verts = Vec::with_capacity(old_n + edge_opposites.len());
    // 1. Reposition existing (even) vertices.
    for i in 0..old_n {
        stop::check();
        let p = mesh.vertices[i];
        let b_ring = &boundary_neighbors[i];
        if b_ring.len() == 2 {
            new_verts.push(p * 0.75 + (mesh.vertices[b_ring[0]] + mesh.vertices[b_ring[1]]) * 0.125);
        } else if !b_ring.is_empty() {
            new_verts.push(p);
        } else {
            let ring = &neighbors[i];
            let k = ring.len();
            if k < 3 {
                new_verts.push(p);
            } else {
                let beta = if k == 3 {
                    3.0 / 16.0
                } else {
                    3.0 / (8.0 * (k as f64))
                };
                let sum: DVec3 = ring.iter().map(|&j| mesh.vertices[j]).sum();
                new_verts.push(p * (1.0 - (k as f64) * beta) + sum * beta);
            }
        }
    }

    // 2. Create odd vertices on each edge in deterministic order via face traversal.
    let mut edge_mid_idx: HashMap<(u32, u32), u32> = HashMap::with_capacity(edge_opposites.len());
    let mut new_faces = Vec::with_capacity(mesh.faces.len() * 4);

    let mut get_or_create_mid = |u: u32, v: u32| -> Result<u32> {
        let key = if u < v { (u, v) } else { (v, u) };
        if let Some(&idx) = edge_mid_idx.get(&key) {
            return Ok(idx);
        }
        let pu = mesh.vertices[u as usize];
        let pv = mesh.vertices[v as usize];
        let opps = &edge_opposites[&key];
        let pos = if opps.len() == 2 {
            (pu + pv) * 0.375
                + (mesh.vertices[opps[0] as usize] + mesh.vertices[opps[1] as usize]) * 0.125
        } else {
            (pu + pv) * 0.5
        };
        let idx = u32::try_from(new_verts.len()).map_err(|_| CoreError::VertexOverflow)?;
        new_verts.push(pos);
        edge_mid_idx.insert(key, idx);
        Ok(idx)
    };

    for &[a, b, c] in &mesh.faces {
        stop::check();
        let ab = get_or_create_mid(a, b)?;
        let bc = get_or_create_mid(b, c)?;
        let ca = get_or_create_mid(c, a)?;
        new_faces.push([a, ab, ca]);
        new_faces.push([ab, b, bc]);
        new_faces.push([ca, bc, c]);
        new_faces.push([ab, bc, ca]);
    }

    Mesh::new(new_verts, new_faces)
}

/// Triangles between the points of a closed outline, wound the way it runs. None where a fan
/// around `middle` covers it just once, as it does any convex outline, and where the outline
/// crosses itself seen square to it.
fn end_triangles(outline: &[DVec3], middle: DVec3) -> Option<Vec<[u32; 3]>> {
    let around: Vec<DVec3> = outline.iter().map(|&p| p - middle).collect();
    // Twice the area of each triangle of the fan, as a vector square to it.
    let fan: Vec<DVec3> = (0..around.len()).map(|i| around[i].cross(around[(i + 1) % around.len()])).collect();
    let normal = fan.iter().copied().sum::<DVec3>().try_normalize()?;
    let size = around.iter().map(|p| p.length_squared()).fold(0.0, f64::max);
    if fan.iter().all(|t| t.dot(normal) > 1e-12 * size) {
        return None;
    }
    let u = normal.any_orthonormal_vector();
    let v = normal.cross(u);
    let flat: Vec<DVec2> = around.iter().map(|p| DVec2::new(p.dot(u), p.dot(v))).collect();
    crate::ring_fill::fill_ring(&flat)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn box_is_watertight_with_expected_area() {
        let m = Mesh::box_centered(DVec3::ZERO, DVec3::new(2.0, 3.0, 4.0)).unwrap();
        let stats = m.stats();
        assert_eq!(stats.vertex_count, 8);
        assert_eq!(stats.face_count, 12);
        assert!(stats.is_watertight);
        assert!((stats.surface_area - 52.0).abs() < 1e-9);
    }

    #[test]
    fn cylinder_and_sphere_are_watertight() {
        let cyl = Mesh::cylinder(DVec3::ZERO, 2.0, 5.0, 16).unwrap();
        assert!(cyl.stats().is_watertight);

        let sph = Mesh::sphere(DVec3::ZERO, 3.0, 16, 12).unwrap();
        assert!(sph.stats().is_watertight);
    }

    #[test]
    fn loft_rejects_mismatched_point_counts() {
        let c1 = Polyline::polygon(DVec3::ZERO, 1.0, 6).unwrap();
        let c2 = Polyline::polygon(DVec3::Z, 1.0, 8).unwrap();
        assert!(Mesh::loft(&[c1, c2], true).is_err());
    }

    #[test]
    fn extrude_negative_z_keeps_outward_normals() {
        let poly = Polyline::polygon(DVec3::ZERO, 2.0, 6).unwrap();
        let mesh = Mesh::extrude(&poly, DVec3::new(0.0, 0.0, -4.0), true).unwrap();
        assert!(mesh.stats().is_watertight);
        let signed_vol: f64 = mesh
            .faces()
            .iter()
            .map(|&[a, b, c]| {
                let v = mesh.vertices();
                v[a as usize].dot(v[b as usize].cross(v[c as usize])) / 6.0
            })
            .sum();
        assert!(signed_vol > 0.0, "expected positive signed volume, got {signed_vol}");
    }

    fn volume(mesh: &Mesh) -> f64 {
        let v = mesh.vertices();
        let o = v[0];
        mesh.faces()
            .iter()
            .map(|f| f.map(|i| v[i as usize] - o))
            .map(|[a, b, c]| a.dot(b.cross(c)) / 6.0)
            .sum()
    }

    /// Corners of a flat outline of any shape, and its area.
    fn hollow_outlines() -> Vec<(&'static str, Vec<[f64; 2]>, f64)> {
        let comb: Vec<[f64; 2]> = (0..9)
            .flat_map(|i| [[0.0, 0.0], [0.0, 3.0], [0.4, 3.0], [0.4, 0.0]].map(|[x, y]| [i as f64 + x, y]))
            .chain([[8.4, -1.0], [0.0, -1.0]])
            .collect();
        let arm = |r: f64| (0..=40).map(move |i| i as f64 * 0.3).map(move |t| [(r + t) * t.cos(), (r + t) * t.sin()]);
        let spiral: Vec<[f64; 2]> = arm(1.0).chain(arm(2.0).collect::<Vec<_>>().into_iter().rev()).collect();
        let around = |p: &[[f64; 2]]| {
            (0..p.len()).map(|i| (p[i], p[(i + 1) % p.len()])).map(|(a, b)| 0.5 * (a[0] * b[1] - a[1] * b[0])).sum::<f64>().abs()
        };
        let turns = around(&spiral);
        vec![
            ("L", vec![[0.0, 0.0], [10.0, 0.0], [10.0, 2.0], [2.0, 2.0], [2.0, 10.0], [0.0, 10.0]], 36.0),
            (
                "U",
                vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [8.0, 10.0], [8.0, 2.0], [2.0, 2.0], [2.0, 10.0], [0.0, 10.0]],
                52.0,
            ),
            ("comb", comb, 9.0 * 0.4 * 3.0 + 8.4),
            ("spiral", spiral, turns),
        ]
    }

    #[test]
    fn hollow_ends_are_covered_once() {
        // A fan around the middle of an L runs across the empty corner and back.
        for (name, corners, area) in hollow_outlines() {
            for (turn, height, backwards) in [(0.0, 1.0, false), (0.0, -3.0, true), (0.7, 2.0, true), (2.1, -5.0, false)] {
                let q = glam::DQuat::from_euler(glam::EulerRot::XYZ, turn, 2.0 * turn, -turn);
                let place = |z: f64| {
                    let mut points: Vec<DVec3> =
                        corners.iter().map(|&[x, y]| q * DVec3::new(x, y, z) + DVec3::splat(200.0 * turn)).collect();
                    if backwards {
                        points.reverse();
                    }
                    Polyline::new(points, true).unwrap()
                };
                let round = place(0.0).length().unwrap();
                let extruded = Mesh::extrude(&place(0.0), q * DVec3::Z * height, true).unwrap();
                let lofted = Mesh::loft(&[place(0.0), place(0.5 * height), place(height)], true).unwrap();
                for (mesh, rows) in [(extruded, 1), (lofted, 2)] {
                    let stats = mesh.stats();
                    assert!(stats.is_watertight, "{name}: {stats:?}");
                    let want = 2.0 * area + round * height.abs();
                    assert!((stats.surface_area - want).abs() < 1e-9 * want, "{name}: {} for {want}", stats.surface_area);
                    let want = area * height.abs();
                    assert!((volume(&mesh) - want).abs() < 1e-9 * want, "{name}: {} for {want}", volume(&mesh));
                    assert_eq!(stats.face_count, 2 * rows * corners.len() + 2 * (corners.len() - 2), "{name}");
                }
            }
        }
    }

    #[test]
    fn a_post_in_the_gap_of_a_hollow_shape_misses_it() {
        use crate::csg::CsgOp;
        for (name, corners, area) in hollow_outlines().into_iter().take(2) {
            let points = corners.iter().map(|&[x, y]| DVec3::new(x, y, 0.0)).collect();
            let shape = Mesh::extrude(&Polyline::new(points, true).unwrap(), DVec3::Z, true).unwrap();
            let post = |x: f64, y: f64| Mesh::box_centered(DVec3::new(x, y, 0.5), DVec3::new(1.0, 1.0, 3.0)).unwrap();
            for (at, op, want) in [
                ((5.0, 5.0), CsgOp::Difference, area),
                ((5.0, 5.0), CsgOp::Union, area + 3.0),
                ((5.0, 1.0), CsgOp::Difference, area - 1.0),
                ((5.0, 1.0), CsgOp::Union, area + 2.0),
            ] {
                let mesh = crate::csg::boolean(&shape, &post(at.0, at.1), op).unwrap();
                assert!(mesh.stats().is_watertight, "{name}, {op:?} at {at:?}");
                assert!((volume(&mesh) - want).abs() < 1e-9, "{name}, {op:?} at {at:?}: {}", volume(&mesh));
            }
        }
    }

    #[test]
    fn ends_a_fan_covers_keep_it() {
        // Convex or not, such an end stays as it was: a fan around a point in the middle.
        let star = Polyline::new(
            (0..10)
                .map(|i| (if i % 2 == 0 { 5.0 } else { 2.0 }, i as f64 * std::f64::consts::PI / 5.0))
                .map(|(r, t)| DVec3::new(r * t.cos(), r * t.sin(), 0.0))
                .collect(),
            true,
        )
        .unwrap();
        for outline in [Polyline::polygon(DVec3::ZERO, 2.0, 6).unwrap(), star] {
            let n = outline.points().len();
            let mesh = Mesh::extrude(&outline, DVec3::Z, true).unwrap();
            assert_eq!((mesh.vertices().len(), mesh.faces().len()), (2 * n + 2, 4 * n));
            assert_eq!(mesh.faces()[2 * n], [2 * n as u32, 1, 0]);
        }
    }

    #[test]
    fn a_first_point_repeated_to_close_the_outline_does_no_harm() {
        for (name, corners, area) in
            hollow_outlines().into_iter().chain([("square", vec![[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0]], 16.0)])
        {
            let mut points: Vec<DVec3> = corners.iter().map(|&[x, y]| DVec3::new(x, y, 0.0)).collect();
            let plain = Mesh::extrude(&Polyline::new(points.clone(), true).unwrap(), DVec3::Z, true).unwrap();
            points.push(points[0]);
            let closed = Mesh::extrude(&Polyline::new(points, true).unwrap(), DVec3::Z, true).unwrap();
            assert!(closed.stats().is_watertight, "{name}");
            assert!((volume(&closed) - area).abs() < 1e-9 * area, "{name}");
            assert_eq!(closed.faces().len(), plain.faces().len(), "{name}");
        }
    }

    #[test]
    fn bezier_and_bspline_endpoints_and_closed_loops() {
        let ctrl = vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.0, 2.0, 0.0),
            DVec3::new(3.0, 2.0, 0.0),
            DVec3::new(4.0, 0.0, 0.0),
        ];
        let bez = Polyline::bezier(&ctrl, 16, false).unwrap();
        assert_eq!(bez.points().len(), 17);
        assert!(bez.points()[0].distance(ctrl[0]) < 1e-12);
        assert!(bez.points()[16].distance(ctrl[3]) < 1e-12);

        let bsp_open = Polyline::bspline(&ctrl, 3, 20, false).unwrap();
        assert_eq!(bsp_open.points().len(), 21);
        assert!(bsp_open.points()[0].distance(ctrl[0]) < 1e-12);
        assert!(bsp_open.points()[20].distance(ctrl[3]) < 1e-12);

        let bsp_closed = Polyline::bspline(&ctrl, 3, 24, true).unwrap();
        assert_eq!(bsp_closed.points().len(), 24);
        assert!(bsp_closed.is_closed());
    }

    #[test]
    fn loop_subdivision_and_taubin_smoothing_stay_watertight() {
        let cube = Mesh::box_centered(DVec3::ZERO, DVec3::splat(2.0)).unwrap();
        let sub = cube.subdivide_loop(2).unwrap();
        assert_eq!(sub.faces().len(), 12 * 16);
        assert!(sub.stats().is_watertight);

        let fine = Mesh::sphere(DVec3::ZERO, 1.0, 100, 100).unwrap();
        let err = fine.subdivide_loop(5).unwrap_err().to_string();
        assert!(err.contains("5 time(s) makes 20275200"), "{err}");

        let smooth = sub.smooth_taubin(3, 0.4).unwrap();
        assert!(smooth.stats().is_watertight);
    }

    #[test]
    fn mesh_rejects_out_of_bounds_face() {
        let err = Mesh::new(vec![DVec3::ZERO, DVec3::X], vec![[0, 1, 2]]).unwrap_err();
        assert!(matches!(err, CoreError::MeshIndexOutOfBounds { .. }));
    }

    fn near(a: DVec3, b: DVec3) -> bool {
        a.distance(b) < 1e-9
    }

    #[test]
    fn polyline_length_divide_and_point_at_follow_arc_length() {
        // L-shaped open polyline: 3 along X, then 1 along Y (length 4).
        let l = Polyline::new(
            vec![DVec3::ZERO, DVec3::new(3.0, 0.0, 0.0), DVec3::new(3.0, 1.0, 0.0)],
            false,
        )
        .unwrap();
        assert!((l.length().unwrap() - 4.0).abs() < 1e-12);

        let pts = l.divide(4).unwrap();
        assert_eq!(pts.len(), 5);
        let expected = [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [3.0, 0.0], [3.0, 1.0]];
        for (k, ((p, t), [x, y])) in pts.iter().zip(expected).enumerate() {
            assert!(near(*p, DVec3::new(x, y, 0.0)), "point {k} = {p}");
            assert!((t - k as f64 / 4.0).abs() < 1e-12);
        }
        assert!(near(l.point_at(0.875).unwrap(), DVec3::new(3.0, 0.5, 0.0)));
        assert!(l.point_at(1.5).is_err());
        assert!(l.divide(0).is_err());

        // Closed unit square: perimeter 4, divide(4) gives the 4 corners without repeating the start.
        let sq = Polyline::rectangle(DVec3::new(0.5, 0.5, 0.0), 1.0, 1.0).unwrap();
        assert!((sq.length().unwrap() - 4.0).abs() < 1e-12);
        let corners = sq.divide(4).unwrap();
        assert_eq!(corners.len(), 4);
        for ((p, _), corner) in corners.iter().zip(sq.points()) {
            assert!(near(*p, *corner), "{p} != {corner}");
        }
        assert!(near(sq.point_at(1.0).unwrap(), sq.points()[0]));

        let dot = Polyline::new(vec![DVec3::ONE, DVec3::ONE], false).unwrap();
        assert!(dot.divide(3).is_err());
    }

    #[test]
    fn polyline_closest_point_projects_onto_nearest_segment() {
        let l = Polyline::new(
            vec![DVec3::ZERO, DVec3::new(3.0, 0.0, 0.0), DVec3::new(3.0, 1.0, 0.0)],
            false,
        )
        .unwrap();
        let (p, t, d) = l.closest_point(DVec3::new(1.5, -2.0, 0.0)).unwrap();
        assert!(near(p, DVec3::new(1.5, 0.0, 0.0)));
        assert!((t - 1.5 / 4.0).abs() < 1e-12);
        assert!((d - 2.0).abs() < 1e-12);

        // Past the end clamps to the end point.
        let (p, t, _) = l.closest_point(DVec3::new(5.0, 3.0, 0.0)).unwrap();
        assert!(near(p, DVec3::new(3.0, 1.0, 0.0)));
        assert!((t - 1.0).abs() < 1e-12);

        // Closing segment of a closed curve counts too.
        let tri = Polyline::new(
            vec![DVec3::ZERO, DVec3::new(2.0, 0.0, 0.0), DVec3::new(0.0, 2.0, 0.0)],
            true,
        )
        .unwrap();
        let (p, _, d) = tri.closest_point(DVec3::new(-1.0, 1.0, 0.0)).unwrap();
        assert!(near(p, DVec3::new(0.0, 1.0, 0.0)));
        assert!((d - 1.0).abs() < 1e-12);

        assert!(l.closest_point(DVec3::new(f64::NAN, 0.0, 0.0)).is_err());
    }

    #[test]
    fn plane_grid_has_alternating_diagonals_and_a_boundary() {
        assert!(Mesh::plane(DVec3::ZERO, 1.0, 1.0, usize::MAX, 1).is_err());
        assert!(Mesh::plane(DVec3::ZERO, 1.0, 1.0, 1 << 40, 1 << 40).is_err());
        let m = Mesh::plane(DVec3::new(1.0, 2.0, 3.0), 4.0, 2.0, 4, 2).unwrap();
        assert_eq!(m.vertices().len(), 15);
        assert_eq!(m.faces().len(), 16);
        let stats = m.stats();
        assert!((stats.surface_area - 8.0).abs() < 1e-12);
        assert_eq!(stats.degenerate_faces, 0);
        assert_eq!(stats.non_manifold_edges, 0);
        assert_eq!(m.bbox().unwrap().size(), [4.0, 2.0, 0.0]);
        // All 12 outer vertices are on the boundary; the 3 inner ones are not.
        assert_eq!(m.boundary_vertex_indices().len(), 12);
        assert!(!m.boundary_vertex_indices().contains(&6));
        // Neighbouring quads use opposite diagonals.
        assert_eq!(m.faces()[0], [0, 1, 6]);
        assert_eq!(m.faces()[2], [1, 2, 6]);
        for f in m.faces() {
            let [a, b, c] = f.map(|i| m.vertices()[i as usize]);
            assert!((b - a).cross(c - a).z > 0.0, "faces point +Z");
        }
        assert!(Mesh::plane(DVec3::ZERO, 1.0, 1.0, 0, 1).is_err());
        assert!(Mesh::plane(DVec3::ZERO, -1.0, 1.0, 1, 1).is_err());
        assert!(m.with_vertices(vec![DVec3::ZERO]).is_err());
    }

    /// Edges by a map, as plainly as it can be said.
    fn edges_by_map(m: &Mesh) -> Vec<EdgeUse> {
        let mut uses: BTreeMap<(u32, u32), [u32; 2]> = BTreeMap::new();
        for &[a, b, c] in m.faces() {
            for (u, v) in [(a, b), (b, c), (c, a)] {
                uses.entry((u.min(v), u.max(v))).or_default()[usize::from(u > v)] += 1;
            }
        }
        uses.into_iter().map(|((a, b), [forward, back])| EdgeUse { a, b, forward, back }).collect()
    }

    /// Smoothing with each vertex's neighbours gathered from that map.
    fn smoothed_by_map(m: &Mesh, iterations: usize, lambda: f64) -> Vec<DVec3> {
        let edges = edges_by_map(m);
        let ring = |i: u32, rim: bool| -> Vec<u32> {
            let of = |e: &EdgeUse| [(e.a, e.b), (e.b, e.a)].into_iter().filter(|p| p.0 == i).map(|p| p.1).collect::<Vec<_>>();
            edges.iter().filter(|e| !rim || e.count() == 1).flat_map(of).collect()
        };
        let mut at = m.vertices().to_vec();
        for _ in 0..iterations {
            for factor in [lambda, -lambda / (1.0 - 0.1 * lambda)] {
                let moved = |i: usize| {
                    let rim = ring(i as u32, true);
                    let ring = if rim.is_empty() { ring(i as u32, false) } else { rim };
                    if ring.is_empty() {
                        return at[i];
                    }
                    let middle = ring.iter().map(|&j| at[j as usize]).sum::<DVec3>() / ring.len() as f64;
                    at[i] + (middle - at[i]) * factor
                };
                at = (0..at.len()).map(moved).collect();
            }
        }
        at
    }

    #[test]
    fn edges_and_smoothing_hold_for_any_mesh() {
        let mut rng = crate::random::Rng::new(9);
        for round in 0..200 {
            // Few vertices and many faces give open, doubled and crossing edges, and faces that are
            // none, with a corner twice.
            let n = 3 + round % 20;
            let mut pick = || ((rng.next_f64() * n as f64) as u32).min(n as u32 - 1);
            let faces: Vec<[u32; 3]> = (0..round % 37).map(|_| [pick(), pick(), pick()]).collect();
            let vertices = (0..n).map(|_| DVec3::new(rng.next_f64(), rng.next_f64(), rng.next_f64())).collect();
            let m = Mesh::new(vertices, faces).unwrap();
            let edges = edges_by_map(&m);
            assert_eq!(m.edge_uses(), edges);
            let stats = m.stats();
            assert_eq!(stats.open_boundary_edges, edges.iter().filter(|e| e.count() == 1).count());
            let bad = edges.iter().filter(|e| e.count() > 1 && (e.forward != 1 || e.back != 1)).count();
            assert_eq!(stats.non_manifold_edges, bad);
            assert_eq!(m.smooth_taubin(2, 0.4).unwrap().vertices(), smoothed_by_map(&m, 2, 0.4));
        }
    }

    #[test]
    fn big_meshes_are_checked_and_smoothed_the_same_on_any_number_of_cores() {
        let ball = Mesh::sphere(DVec3::ZERO, 3.0, 400, 200).unwrap();
        let run = |cores: usize| {
            crate::parallel::with_cores(cores, || (ball.edge_uses(), ball.smooth_taubin(2, 0.45).unwrap()))
        };
        let one = run(1);
        assert_eq!(one.0, edges_by_map(&ball));
        assert!(ball.stats().is_watertight);
        for cores in [2, 3, 16] {
            assert!(run(cores) == one, "{cores} cores");
        }
    }
}
