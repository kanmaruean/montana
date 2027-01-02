use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::f64::consts::PI;
use std::ops::Range;

use glam::DVec3;

use crate::error::{CoreError, Result};
use crate::geometry::{Mesh, Polyline};
use crate::lattice::Welder;
use crate::parallel::{fill, map, parts, threads_for};
use crate::stop;

const MAX_GRID_CELLS: usize = 12_000_000;
/// Nodes of a grid that are worth a thread of their own.
const NODES_EACH: usize = 20_000;
/// Distances from a point to a line that are.
const DISTANCES_EACH: usize = 100_000;

/// Two pieces joined end to end are one pipe where they bend by less than the first angle, and two
/// pipes that meet where they bend by more than the second. The blend grows in between.
const ONE_PIPE: f64 = PI / 6.0;
const TWO_PIPES: f64 = PI / 3.0;

/// Distance from point `p` to finite 3D line segment `(a, b)`.
pub(crate) fn point_segment_dist_sq(p: DVec3, a: DVec3, b: DVec3) -> f64 {
    let ba = b - a;
    let len_sq = ba.length_squared();
    if len_sq <= 1e-24 {
        return p.distance_squared(a);
    }
    let t = ((p - a).dot(ba) / len_sq).clamp(0.0, 1.0);
    p.distance_squared(a + ba * t)
}

pub(crate) fn extract_segments(curves: &[Polyline]) -> Vec<(DVec3, DVec3)> {
    let mut segs = Vec::new();
    for curve in curves {
        let pts = curve.points();
        if pts.len() < 2 {
            continue;
        }
        for i in 0..(pts.len() - 1) {
            if pts[i].distance_squared(pts[i + 1]) > 1e-18 {
                segs.push((pts[i], pts[i + 1]));
            }
        }
        if curve.is_closed() && pts[pts.len() - 1].distance_squared(pts[0]) > 1e-18 {
            segs.push((pts[pts.len() - 1], pts[0]));
        }
    }
    segs
}

/// Thicken an arbitrary 3D network of curves into a single watertight, organically blended
/// triangle mesh (similar to Grasshopper's MultiPipe / Dendro) using a sparse narrow-band
/// smooth-minimum capsule SDF, Naive Surface Nets, and Taubin smoothing.
///
/// Pipes blend where they meet, not along themselves: a curve, or a strut drawn in pieces, is as
/// thick as asked for however many points it has.
pub fn multipipe(
    curves: &[Polyline],
    radius: f64,
    blend: f64,
    voxel_size: f64,
    smooth_iters: usize,
) -> Result<Mesh> {
    if !radius.is_finite() || radius <= 0.0 {
        return Err(CoreError::InvalidParameter(format!(
            "multipipe radius must be > 0, got {radius}"
        )));
    }
    multipipe_radii(curves, &vec![radius; curves.len()], blend, voxel_size, smooth_iters)
}

/// [`multipipe`] with one radius per curve: `radii[i]` thickens `curves[i]`, so legs can be
/// thicker than braces in one blended mesh. `radii` must have one entry per curve.
pub fn multipipe_radii(
    curves: &[Polyline],
    radii: &[f64],
    blend: f64,
    voxel_size: f64,
    smooth_iters: usize,
) -> Result<Mesh> {
    if radii.len() != curves.len() {
        return Err(CoreError::InvalidParameter(format!(
            "multipipe got {} radii for {} curves; give one radius per curve",
            radii.len(),
            curves.len()
        )));
    }
    for (i, &r) in radii.iter().enumerate() {
        if !r.is_finite() || r <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "multipipe radius of curve {i} must be > 0, got {r}"
            )));
        }
    }
    if !blend.is_finite() || blend < 0.0 {
        return Err(CoreError::InvalidParameter(format!(
            "multipipe blend must be >= 0, got {blend}"
        )));
    }
    if !voxel_size.is_finite() || voxel_size <= 0.0 {
        return Err(CoreError::InvalidParameter(format!(
            "multipipe voxel_size must be > 0, got {voxel_size}"
        )));
    }

    // Each segment carries the radius of the curve it came from.
    let mut segs: Vec<(DVec3, DVec3, f64)> = Vec::new();
    for (curve, &r) in curves.iter().zip(radii) {
        let curve_segs = extract_segments(std::slice::from_ref(curve));
        segs.extend(curve_segs.into_iter().map(|(a, b)| (a, b, r)));
    }
    if segs.is_empty() {
        return Err(CoreError::InvalidParameter(
            "multipipe requires at least one non-degenerate curve segment".into(),
        ));
    }

    // Compute world AABB across all segments with generous padding so the isosurface stays strictly interior.
    let mut min_pt = segs[0].0;
    let mut max_pt = segs[0].0;
    let mut max_radius = 0.0f64;
    for &(a, b, r) in &segs {
        min_pt = min_pt.min(a).min(b);
        max_pt = max_pt.max(a).max(b);
        max_radius = max_radius.max(r);
    }

    // Each segment writes the SDF within its own radius plus this margin.
    let margin = blend + voxel_size * 2.5;
    let influence = max_radius + margin;
    let grid = SdfGrid::new(
        min_pt - DVec3::splat(influence + voxel_size),
        max_pt + DVec3::splat(influence + voxel_size),
        voxel_size,
        "multipipe",
    )?;
    let sdf = capsule_sdf(&grid, &segs, blend, margin, 1.0);

    let raw_mesh = grid.extract(&sdf)?;
    if smooth_iters > 0 && !raw_mesh.faces().is_empty() {
        raw_mesh.smooth_taubin(smooth_iters, 0.45)
    } else {
        Ok(raw_mesh)
    }
}

/// A regular grid of SDF sample nodes: node `(ix, iy, iz)` sits at `min + (ix, iy, iz) * h`,
/// stored x fastest.
#[derive(Debug, Clone, Copy)]
pub(crate) struct SdfGrid {
    pub min: DVec3,
    pub h: f64,
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
}

impl SdfGrid {
    /// Grid covering `[min, max]` at spacing `h`, refused past [`MAX_GRID_CELLS`] nodes.
    pub fn new(min: DVec3, max: DVec3, h: f64, label: &str) -> Result<Self> {
        let extent = max - min;
        // Count the nodes in floating point first: a float-to-int cast saturates, so a huge or
        // overflowing extent would otherwise wrap round to an empty grid and index out of bounds.
        let counts = (extent / h).ceil().max(DVec3::ONE) + DVec3::ONE;
        let total = counts.x * counts.y * counts.z;
        if !total.is_finite() || total > MAX_GRID_CELLS as f64 {
            return Err(CoreError::InvalidParameter(format!(
                "{label} grid ({} x {} x {} nodes) exceeds the limit of {MAX_GRID_CELLS} nodes; increase voxel_size or check the curves and radii for extreme values",
                counts.x, counts.y, counts.z
            )));
        }
        Ok(Self { min, h, nx: counts.x as usize, ny: counts.y as usize, nz: counts.z as usize })
    }

    pub fn len(&self) -> usize {
        self.nx * self.ny * self.nz
    }

    /// Nodes of one layer along z.
    pub fn layer(&self) -> usize {
        self.nx * self.ny
    }

    /// Threads to share work on every node out to.
    pub fn threads(&self) -> usize {
        threads_for(self.len(), NODES_EACH)
    }

    /// Whether any of `layers` may be within a capsule's radius plus `margin` of it.
    fn reaches(&self, layers: &Range<usize>, (a, b, radius): (DVec3, DVec3, f64), margin: f64) -> bool {
        let band = DVec3::splat(radius + margin);
        let range = self.node_range(a.min(b) - band, a.max(b) + band);
        range.is_some_and(|(lo, hi)| lo[2] < layers.end && hi[2] >= layers.start)
    }

    pub fn index(&self, ix: usize, iy: usize, iz: usize) -> usize {
        (iz * self.ny + iy) * self.nx + ix
    }

    pub fn pos(&self, ix: usize, iy: usize, iz: usize) -> DVec3 {
        self.min + DVec3::new(ix as f64, iy as f64, iz as f64) * self.h
    }

    /// Inclusive node index range along each axis covering the box `[lo, hi]`, clamped to the grid.
    pub fn node_range(&self, lo: DVec3, hi: DVec3) -> Option<([usize; 3], [usize; 3])> {
        let inv = 1.0 / self.h;
        let n = [self.nx, self.ny, self.nz];
        let mut a = [0usize; 3];
        let mut b = [0usize; 3];
        for k in 0..3 {
            let l = ((lo[k] - self.min[k]) * inv).floor();
            let u = ((hi[k] - self.min[k]) * inv).ceil();
            if !(l.is_finite() && u.is_finite()) || u < 0.0 || l > (n[k] - 1) as f64 {
                return None;
            }
            a[k] = l.max(0.0) as usize;
            b[k] = (u as usize).min(n[k] - 1);
        }
        Some((a, b))
    }

    pub fn extract(&self, sdf: &[f32]) -> Result<Mesh> {
        extract_surface_nets(sdf, self.nx, self.ny, self.nz, self.min, self.h)
    }
}

/// Calls `visit` with the index of each grid node in `layers` (along z) within `radius + margin` of
/// the capsule's axis, and its distance from the capsule.
fn near_capsule(
    grid: &SdfGrid,
    layers: &Range<usize>,
    (a, b, radius): (DVec3, DVec3, f64),
    margin: f64,
    mut visit: impl FnMut(usize, f32),
) {
    let band = radius + margin;
    let Some((lo, hi)) = grid.node_range(a.min(b) - DVec3::splat(band), a.max(b) + DVec3::splat(band)) else {
        return;
    };
    for iz in lo[2].max(layers.start)..(hi[2] + 1).min(layers.end) {
        for iy in lo[1]..=hi[1] {
            for ix in lo[0]..=hi[0] {
                let d_sq = point_segment_dist_sq(grid.pos(ix, iy, iz), a, b);
                if d_sq <= band * band {
                    visit(grid.index(ix, iy, iz), (d_sq.sqrt() - radius) as f32);
                }
            }
        }
    }
}

/// Which pieces of a network are joined end to end.
struct Joints<'a> {
    segs: &'a [(DVec3, DVec3, f64)],
    /// The direction of each piece, from its first end to its second.
    along: Vec<DVec3>,
    /// The joint at each end of each piece.
    ends: Vec<[usize; 2]>,
    /// The pieces at each joint, and which of their ends is there.
    at: Vec<Vec<(usize, usize)>>,
}

/// The pieces that are one pipe with a given one, and how far the pipe bends in all on the way to
/// each: infinitely far for all others.
struct SamePipe {
    bends: Vec<f64>,
    pieces: Vec<usize>,
}

impl<'a> Joints<'a> {
    fn new(segs: &'a [(DVec3, DVec3, f64)], grid: &SdfGrid) -> Self {
        let mut weld = Welder::new(grid.h * 1e-6);
        let ends: Vec<[usize; 2]> =
            segs.iter().map(|&(a, b, _)| [a, b].map(|p| weld.insert(p - grid.min) as usize)).collect();
        let mut at = vec![Vec::new(); ends.iter().flatten().max().map_or(0, |last| last + 1)];
        for (piece, joints) in ends.iter().enumerate() {
            for (end, &joint) in joints.iter().enumerate() {
                at[joint].push((piece, end));
            }
        }
        Self { segs, along: segs.iter().map(|&(a, b, _)| (b - a).normalize_or_zero()).collect(), ends, at }
    }

    /// Whether two pieces are the same line, drawn twice.
    fn is_same_line(&self, i: usize, j: usize) -> bool {
        let [a, b] = self.ends[i];
        self.ends[j] == [a, b] || self.ends[j] == [b, a]
    }

    /// Finds the pieces on the same line as `start`, and those that carry on from it, directly or
    /// through others, with less than [`TWO_PIPES`] of bends on the way, as long as the joints
    /// passed are within `reach` of `start`.
    fn follow(&self, start: usize, reach: f64, found: &mut SamePipe) {
        for piece in found.pieces.drain(..) {
            found.bends[piece] = f64::INFINITY;
        }
        let (a, b, _) = self.segs[start];
        for &(other, _) in &self.at[self.ends[start][0]] {
            if self.is_same_line(start, other) {
                found.bends[other] = 0.0;
                found.pieces.push(other);
            }
        }
        // The least bend first. A bend is never negative, so its bits sort as it does.
        let mut next = BinaryHeap::from([Reverse((0u64, start, 0usize)), Reverse((0, start, 1))]);
        while let Some(Reverse((bits, piece, end))) = next.pop() {
            let bend = f64::from_bits(bits);
            if piece != start {
                if found.bends[piece].is_finite() {
                    continue;
                }
                found.bends[piece] = bend;
                found.pieces.push(piece);
            }
            let (first, last, _) = self.segs[piece];
            if point_segment_dist_sq(if end == 0 { first } else { last }, a, b) > reach * reach {
                continue;
            }
            let ahead = if end == 0 { -self.along[piece] } else { self.along[piece] };
            for &(other, near) in &self.at[self.ends[piece][end]] {
                let away = if near == 0 { self.along[other] } else { -self.along[other] };
                // The angle takes longer to find than that it is less than 90 degrees.
                let dot = ahead.dot(away);
                if dot > 0.0 && found.bends[other].is_infinite() {
                    let bend = bend + ahead.cross(away).length().atan2(dot);
                    if bend < TWO_PIPES {
                        next.push(Reverse((bend.to_bits(), other, 1 - near)));
                    }
                }
            }
        }
    }
}

/// Sample the smooth union of capsules `(a, b, radius)` on `grid`. Nodes farther than a
/// capsule's radius plus `margin` from every capsule get `outside`.
///
/// Each node blends its nearest capsule with one other, the one that adds most, which gives
/// concave fillets without inflating joints of many struts into bulbs. Capsules that carry on
/// from each other are one pipe and don't blend, or they would thicken it all along: all they
/// get is a fillet as deep as the step between their radii. Nor does a line drawn twice.
pub(crate) fn capsule_sdf(
    grid: &SdfGrid,
    segs: &[(DVec3, DVec3, f64)],
    blend: f64,
    margin: f64,
    outside: f32,
) -> Vec<f32> {
    let joints = (blend > 1e-6).then(|| Joints::new(segs, grid));
    let mut sdf = vec![outside; grid.len()];
    fill(&mut sdf, grid.layer(), grid.threads(), |layers, sdf| {
        capsule_layers(grid, layers, segs, joints.as_ref(), blend, margin, sdf);
    });
    sdf
}

/// [`capsule_sdf`] for the nodes in `layers`. Nodes far from all capsules are left as they are.
fn capsule_layers(
    grid: &SdfGrid,
    layers: Range<usize>,
    segs: &[(DVec3, DVec3, f64)],
    joints: Option<&Joints<'_>>,
    blend: f64,
    margin: f64,
    sdf: &mut [f32],
) {
    let below = layers.start * grid.layer();
    let mut nearest = vec![(f32::INFINITY, 0u32); sdf.len()];
    for (i, &seg) in segs.iter().enumerate() {
        stop::check();
        near_capsule(grid, &layers, seg, margin, |node, d| {
            let nearest = &mut nearest[node - below];
            if d < nearest.0 {
                *nearest = (d, i as u32);
            }
        });
    }
    for (sdf, &(d, _)) in sdf.iter_mut().zip(&nearest) {
        if d.is_finite() {
            *sdf = d;
        }
    }
    let Some(joints) = joints else { return };

    let thickest = segs.iter().map(|s| s.2).fold(0.0, f64::max);
    let mut same_pipe = SamePipe { bends: vec![f64::INFINITY; segs.len()], pieces: Vec::new() };
    // How far the capsule at hand blends into each of the others.
    let mut blends = vec![blend as f32; segs.len()];
    for (i, &seg) in segs.iter().enumerate() {
        stop::check();
        if !grid.reaches(&layers, seg, margin) {
            continue;
        }
        joints.follow(i, seg.2 + thickest + 2.0 * margin, &mut same_pipe);
        for &j in &same_pipe.pieces {
            let meet = blend * ((same_pipe.bends[j] - ONE_PIPE) / (TWO_PIPES - ONE_PIPE)).max(0.0);
            let step = if joints.is_same_line(i, j) { 0.0 } else { 2.0 * (seg.2 - segs[j].2).abs() };
            blends[j] = meet.max(step).min(blend) as f32;
        }
        near_capsule(grid, &layers, seg, margin, |node, d| {
            let node = node - below;
            let (first, j) = nearest[node];
            let k = blends[j as usize];
            if k > 1e-6 {
                // Symmetric quadratic polynomial smooth minimum.
                let h = (k - (d - first)).max(0.0) / k;
                sdf[node] = sdf[node].min(first - 0.25 * k * h * h);
            }
        });
        for &j in &same_pipe.pieces {
            blends[j] = blend as f32;
        }
    }
}

/// Corners of a grid cell, as steps from its lowest one.
const CORNERS: [[usize; 3]; 8] =
    [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [0, 0, 1], [1, 0, 1], [0, 1, 1], [1, 1, 1]];

/// Edges of a cell, by the corners at their ends: along x, then y, then z.
const EDGES: [[usize; 2]; 12] =
    [[0, 1], [2, 3], [4, 5], [6, 7], [0, 2], [1, 3], [4, 6], [5, 7], [0, 4], [1, 5], [2, 6], [3, 7]];

/// Sides of a cell, low and high along x, y and z: their corners in order round them, and the edge
/// from each corner to the next. The corners of two sides that touch come in the same order.
const SIDES: [([usize; 4], [usize; 4]); 6] = [
    ([0, 2, 6, 4], [4, 10, 6, 8]),
    ([1, 3, 7, 5], [5, 11, 7, 9]),
    ([0, 1, 5, 4], [0, 9, 2, 8]),
    ([2, 3, 7, 6], [1, 11, 3, 10]),
    ([0, 1, 3, 2], [0, 5, 1, 4]),
    ([4, 5, 7, 6], [2, 7, 3, 6]),
];

/// A cell the surface runs through, which it can do in up to four separate sheets.
struct SurfaceCell {
    at: [usize; 3],
    corners: [f32; 8],
    /// Sides, as bits, on which the corners that would be joined are kept apart, or the other way
    /// round.
    turned: u8,
    /// Vertex of the first sheet. The others come right after it.
    vertex: u32,
    /// The sheet through each edge that the surface crosses, and how many there are.
    sheet: [u8; 12],
    sheets: u8,
}

impl SurfaceCell {
    const NO_SHEET: u8 = u8::MAX;

    /// Whether the corners round a side lie inside and outside by turns, so that two lines of the
    /// surface cross it.
    fn is_crossed_twice(&self, side: usize) -> bool {
        let inside = SIDES[side].0.map(|c| self.corners[c] < 0.0);
        inside[0] != inside[1] && inside[0] == inside[2] && inside[1] == inside[3]
    }

    /// Finds the sheets by following the lines in which the surface crosses the sides.
    fn trace(&mut self) {
        const NONE: usize = usize::MAX;
        let mut links = [[NONE; 2]; 12];
        let mut link = |a: usize, b: usize| {
            for (from, to) in [(a, b), (b, a)] {
                let free = usize::from(links[from][0] != NONE);
                links[from][free] = to;
            }
        };
        for (side, (corners, edges)) in SIDES.iter().enumerate() {
            let v = corners.map(|c| self.corners[c]);
            if self.is_crossed_twice(side) {
                // Corners across from each other are joined if the middle of the side, where the
                // values between the corners have their saddle, is inside as they are.
                let [a, b, c, d] = v.map(f64::from);
                let saddle = (a * c - b * d) / (a + c - b - d);
                let inside_joined = (saddle < 0.0) != (self.turned >> side & 1 == 1);
                // Each line goes round one of the two corners that aren't joined.
                let alone = usize::from((v[0] < 0.0) == inside_joined);
                link(edges[(alone + 3) % 4], edges[alone]);
                link(edges[alone + 1], edges[alone + 2]);
            } else {
                let mut crossed = (0..4).filter(|&i| (v[i] < 0.0) != (v[(i + 1) % 4] < 0.0));
                if let (Some(a), Some(b)) = (crossed.next(), crossed.next()) {
                    link(edges[a], edges[b]);
                }
            }
        }
        self.sheet = [Self::NO_SHEET; 12];
        self.sheets = 0;
        for start in 0..12 {
            if links[start][0] == NONE || self.sheet[start] != Self::NO_SHEET {
                continue;
            }
            let mut edge = Some(start);
            while let Some(e) = edge {
                self.sheet[e] = self.sheets;
                edge = links[e].into_iter().find(|&l| self.sheet[l] == Self::NO_SHEET);
            }
            self.sheets += 1;
        }
    }

    /// Whether one sheet makes both of the lines across a side.
    fn is_one_sheet_across(&self, side: usize) -> bool {
        let edges = SIDES[side].1;
        edges.iter().all(|&e| self.sheet[e] == self.sheet[edges[0]])
    }
}

/// Extract a watertight manifold triangle mesh from a scalar 3D SDF grid via Naive Surface Nets,
/// with a vertex for each sheet of the surface in a cell. With one for the whole cell, surfaces that
/// pass close to each other would share vertices, and edges with four triangles.
fn extract_surface_nets(
    sdf: &[f32],
    nx: usize,
    ny: usize,
    nz: usize,
    grid_min: DVec3,
    h: f64,
) -> Result<Mesh> {
    let cx_n = nx - 1;
    let cy_n = ny - 1;
    let cz_n = nz - 1;

    let node_idx = |x: usize, y: usize, z: usize| -> usize { (z * ny + y) * nx + x };
    let cell_idx = |x: usize, y: usize, z: usize| -> usize { (z * cy_n + y) * cx_n + x };

    // Layers along z are shared out, and what each part finds is put together in their order.
    let threads = threads_for(sdf.len(), NODES_EACH);

    // 1. Find the cells with corners on both sides of the surface.
    let found = map(&parts(cz_n, threads), threads, |layers| {
        let mut cells: Vec<SurfaceCell> = Vec::new();
        for z in layers.clone() {
            stop::check();
            for y in 0..cy_n {
                for x in 0..cx_n {
                    let corners = CORNERS.map(|[dx, dy, dz]| sdf[node_idx(x + dx, y + dy, z + dz)]);
                    let inside = corners.iter().filter(|&&v| v < 0.0).count();
                    if inside == 0 || inside == 8 {
                        continue;
                    }
                    let mut cell = SurfaceCell { at: [x, y, z], corners, turned: 0, vertex: 0, sheet: [0; 12], sheets: 0 };
                    cell.trace();
                    cells.push(cell);
                }
            }
        }
        cells
    });
    let mut cells: Vec<SurfaceCell> = found.into_iter().flatten().collect();
    let mut cell_at = vec![u32::MAX; cx_n * cy_n * cz_n];
    for (k, cell) in cells.iter().enumerate() {
        let [x, y, z] = cell.at;
        cell_at[cell_idx(x, y, z)] = u32::try_from(k).map_err(|_| CoreError::VertexOverflow)?;
    }

    // 2. Where one sheet makes both lines across a side in the cells on either side of it, the two
    // vertices would have four triangles on the edge between them. Joining the corners of that side
    // the other way parts the sheet in both cells, and never joins sheets that were apart.
    for here in 0..cells.len() {
        for axis in 0..3 {
            let (low, high) = (2 * axis, 2 * axis + 1);
            let mut at = cells[here].at;
            if at[axis] == 0 || !cells[here].is_crossed_twice(low) {
                continue;
            }
            at[axis] -= 1;
            let there = cell_at[cell_idx(at[0], at[1], at[2])] as usize;
            if cells[here].is_one_sheet_across(low) && cells[there].is_one_sheet_across(high) {
                for (cell, side) in [(here, low), (there, high)] {
                    cells[cell].turned |= 1 << side;
                    cells[cell].trace();
                }
            }
        }
    }

    // 3. Create one vertex per sheet at the average of its edge crossings.
    let mut count = 0usize;
    for cell in &mut cells {
        cell.vertex = u32::try_from(count).map_err(|_| CoreError::VertexOverflow)?;
        count += usize::from(cell.sheets);
    }
    let place = |cell: &SurfaceCell, vertices: &mut Vec<DVec3>| {
        for sheet in 0..cell.sheets {
            let mut sum = DVec3::ZERO;
            let mut count = 0usize;
            for (edge, &[a, b]) in EDGES.iter().enumerate() {
                if cell.sheet[edge] == sheet {
                    let (va, vb) = (cell.corners[a], cell.corners[b]);
                    let t = (va / (va - vb)).clamp(0.0, 1.0) as f64;
                    let [pa, pb] = [a, b].map(|c| DVec3::from(CORNERS[c].map(|step| step as f64)));
                    sum += pa.lerp(pb, t);
                    count += 1;
                }
            }
            let local = sum / (count as f64);
            let [cx, cy, cz] = cell.at.map(|c| c as f64);
            vertices.push(grid_min + DVec3::new((cx + local.x) * h, (cy + local.y) * h, (cz + local.z) * h));
        }
    };
    let placed = map(&parts(cells.len(), threads), threads, |part| {
        let mut vertices = Vec::with_capacity(part.len());
        cells[part.clone()].iter().for_each(|cell| place(cell, &mut vertices));
        vertices
    });
    let vertices = placed.concat();
    let vertex = |x: usize, y: usize, z: usize, edge: usize| -> u32 {
        let cell = &cells[cell_at[cell_idx(x, y, z)] as usize];
        cell.vertex + u32::from(cell.sheet[edge])
    };

    let emit_quad = |faces: &mut Vec<[u32; 3]>, [c0, c1, c2, c3]: [u32; 4], flip: bool| {
        // Choose shorter diagonal for cleaner triangles.
        let d02 = vertices[c0 as usize].distance_squared(vertices[c2 as usize]);
        let d13 = vertices[c1 as usize].distance_squared(vertices[c3 as usize]);
        if !flip {
            if d02 <= d13 {
                faces.push([c0, c1, c2]);
                faces.push([c0, c2, c3]);
            } else {
                faces.push([c0, c1, c3]);
                faces.push([c1, c2, c3]);
            }
        } else if d02 <= d13 {
            faces.push([c0, c2, c1]);
            faces.push([c0, c3, c2]);
        } else {
            faces.push([c0, c3, c1]);
            faces.push([c1, c3, c2]);
        }
    };

    // 4. Emit one quad (2 triangles) per interior sign-changing grid edge: first those of all edges
    // along x, then along y, then along z. `round` has the cells round such an edge, as steps down
    // from the one at its lower end, and which of their edges it is.
    let round: [[([usize; 3], usize); 4]; 3] = [
        [([0, 1, 1], 3), ([0, 0, 1], 2), ([0, 0, 0], 0), ([0, 1, 0], 1)],
        [([1, 0, 1], 7), ([1, 0, 0], 5), ([0, 0, 0], 4), ([0, 0, 1], 6)],
        [([1, 1, 0], 11), ([0, 1, 0], 10), ([0, 0, 0], 8), ([1, 0, 0], 9)],
    ];
    let mut jobs = Vec::new();
    for axis in 0..3 {
        jobs.extend(parts(cz_n, threads).into_iter().map(|layers| (axis, layers)));
    }
    let found = map(&jobs, threads, |(axis, layers)| {
        let mut faces: Vec<[u32; 3]> = Vec::new();
        // Edges on the rim of the grid have no cells on one side.
        let first = [0, 1, 2].map(|k| usize::from(k != *axis));
        let step = [1, nx, nx * ny][*axis];
        for z in layers.start.max(first[2])..layers.end {
            stop::check();
            for y in first[1]..cy_n {
                for x in first[0]..cx_n {
                    let node = node_idx(x, y, z);
                    let (v0, v1) = (sdf[node], sdf[node + step]);
                    if (v0 < 0.0) != (v1 < 0.0) {
                        let quad = round[*axis].map(|([dx, dy, dz], edge)| vertex(x - dx, y - dy, z - dz, edge));
                        emit_quad(&mut faces, quad, v0 >= 0.0);
                    }
                }
            }
        }
        faces
    });
    let faces = found.concat();

    Mesh::new(vertices, faces)
}

/// Assign per-face colors to a mesh based on whether each face centroid is closer to
/// `curves_a` or `curves_b` (useful for coloring multi-layer space frames cleanly).
pub fn color_mesh_by_curves(
    mesh: &Mesh,
    curves_a: &[Polyline],
    curves_b: &[Polyline],
    color_a: [u8; 3],
    color_b: [u8; 3],
) -> Result<Mesh> {
    let segs_a = extract_segments(curves_a);
    let segs_b = extract_segments(curves_b);
    if segs_a.is_empty() && segs_b.is_empty() {
        return Ok(mesh.clone());
    }

    let verts = mesh.vertices();
    let color = |&[ia, ib, ic]: &[u32; 3]| {
        let centroid = (verts[ia as usize] + verts[ib as usize] + verts[ic as usize]) / 3.0;
        let dist_a = segs_a
            .iter()
            .map(|&(a, b)| point_segment_dist_sq(centroid, a, b))
            .fold(f64::INFINITY, f64::min);
        let dist_b = segs_b
            .iter()
            .map(|&(a, b)| point_segment_dist_sq(centroid, a, b))
            .fold(f64::INFINITY, f64::min);
        // Slight bias toward primary chords so node hubs read cleanly as primary color.
        if dist_a <= dist_b * 1.15 {
            color_a
        } else {
            color_b
        }
    };
    let faces = mesh.faces();
    let threads = threads_for(faces.len() * (segs_a.len() + segs_b.len()), DISTANCES_EACH);
    let colors = map(&parts(faces.len(), threads), threads, |part| faces[part.clone()].iter().map(color).collect::<Vec<_>>());

    mesh.clone().with_face_colors(colors.concat())
}

/// Generated strut curves for a double-layer offset space-truss dish/basket.
pub struct SpaceTrussFrame {
    pub chords: Vec<Polyline>,
    pub webs: Vec<Polyline>,
}

/// Configuration parameters for a double-layer offset space-truss dish/basket.
#[derive(Debug, Clone, Copy)]
pub struct SpaceTrussSpec {
    pub bays_x: usize,
    pub bays_y: usize,
    pub top_size_x: f64,
    pub top_size_y: f64,
    pub bottom_size_x: f64,
    pub bottom_size_y: f64,
    pub height: f64,
    pub floor_z: f64,
}

/// Generate a double-layer offset square space-truss dish / basket:
/// - Upper (inner) grid has `(bays_x + 1) x (bays_y + 1)` nodes forming a flared rim & dished floor.
/// - Lower (outer) grid has `bays_x x bays_y` nodes sitting flat on `z = 0` at the offset half-bays.
/// - `chords`: orthogonal grid struts of both upper and lower layers.
/// - `webs`: diagonal struts connecting every lower node to its 4 surrounding upper nodes.
pub fn space_truss_dish(spec: SpaceTrussSpec) -> Result<SpaceTrussFrame> {
    let SpaceTrussSpec {
        bays_x,
        bays_y,
        top_size_x,
        top_size_y,
        bottom_size_x,
        bottom_size_y,
        height,
        floor_z,
    } = spec;

    if bays_x < 2 || bays_y < 2 {
        return Err(CoreError::InvalidParameter(format!(
            "space_truss_dish requires bays_x >= 2 and bays_y >= 2, got ({bays_x}, {bays_y})"
        )));
    }
    for (val, name) in [
        (top_size_x, "top_size_x"),
        (top_size_y, "top_size_y"),
        (bottom_size_x, "bottom_size_x"),
        (bottom_size_y, "bottom_size_y"),
        (height, "height"),
    ] {
        if !val.is_finite() || val <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "space_truss_dish {name} must be > 0, got {val}"
            )));
        }
    }
    if !floor_z.is_finite() || floor_z < 0.0 || floor_z >= height {
        return Err(CoreError::InvalidParameter(format!(
            "space_truss_dish floor_z must be in [0, height), got {floor_z}"
        )));
    }

    // Lower flat grid L[ix][iy] on z = 0: bays_x x bays_y nodes.
    let mut lower = vec![vec![DVec3::ZERO; bays_y]; bays_x];
    for (ix, col) in lower.iter_mut().enumerate() {
        let ux = (ix as f64) / ((bays_x - 1) as f64) - 0.5;
        for (iy, cell) in col.iter_mut().enumerate() {
            let uy = (iy as f64) / ((bays_y - 1) as f64) - 0.5;
            *cell = DVec3::new(ux * bottom_size_x, uy * bottom_size_y, 0.0);
        }
    }

    // Upper flared dish grid U[ix][iy]: (bays_x + 1) x (bays_y + 1) nodes.
    let ux_n = bays_x + 1;
    let uy_n = bays_y + 1;
    let mut upper = vec![vec![DVec3::ZERO; uy_n]; ux_n];
    let inner_step_x = bottom_size_x / ((bays_x - 1) as f64);
    let inner_step_y = bottom_size_y / ((bays_y - 1) as f64);

    for (ix, col) in upper.iter_mut().enumerate() {
        for (iy, cell) in col.iter_mut().enumerate() {
            let is_rim = ix == 0 || ix == bays_x || iy == 0 || iy == bays_y;
            if is_rim {
                let fx = (ix as f64) / (bays_x as f64) - 0.5;
                let fy = (iy as f64) / (bays_y as f64) - 0.5;
                *cell = DVec3::new(fx * top_size_x, fy * top_size_y, height);
            } else {
                // Interior nodes sit halfway between lower grid nodes with a gentle concave dish.
                let px = (ix as f64 - 0.5 * (bays_x as f64)) * inner_step_x;
                let py = (iy as f64 - 0.5 * (bays_y as f64)) * inner_step_y;
                let rx = (px / (0.5 * bottom_size_x)).abs();
                let ry = (py / (0.5 * bottom_size_y)).abs();
                let r_sq = (rx * rx + ry * ry).min(1.0);
                let z = floor_z * (0.68 + 0.32 * r_sq);
                *cell = DVec3::new(px, py, z);
            }
        }
    }

    let mut chords = Vec::new();
    // Upper grid chords.
    for ix in 0..ux_n {
        for iy in 0..uy_n {
            if ix + 1 < ux_n {
                chords.push(Polyline::new(vec![upper[ix][iy], upper[ix + 1][iy]], false)?);
            }
            if iy + 1 < uy_n {
                chords.push(Polyline::new(vec![upper[ix][iy], upper[ix][iy + 1]], false)?);
            }
        }
    }
    // Lower grid chords.
    for ix in 0..bays_x {
        for iy in 0..bays_y {
            if ix + 1 < bays_x {
                chords.push(Polyline::new(vec![lower[ix][iy], lower[ix + 1][iy]], false)?);
            }
            if iy + 1 < bays_y {
                chords.push(Polyline::new(vec![lower[ix][iy], lower[ix][iy + 1]], false)?);
            }
        }
    }

    // Diagonal web struts connecting each lower node to its 4 surrounding upper nodes.
    let mut webs = Vec::with_capacity(bays_x * bays_y * 4);
    for ix in 0..bays_x {
        for iy in 0..bays_y {
            let p_low = lower[ix][iy];
            for (du, dv) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                webs.push(Polyline::new(vec![p_low, upper[ix + du][iy + dv]], false)?);
            }
        }
    }

    Ok(SpaceTrussFrame { chords, webs })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn multipipe_y_junction_is_watertight() {
        let curves = vec![
            Polyline::new(vec![DVec3::ZERO, DVec3::new(2.0, 0.0, 0.0)], false).unwrap(),
            Polyline::new(vec![DVec3::ZERO, DVec3::new(-1.0, 1.7, 0.0)], false).unwrap(),
            Polyline::new(vec![DVec3::ZERO, DVec3::new(-1.0, -1.7, 0.0)], false).unwrap(),
            Polyline::new(vec![DVec3::ZERO, DVec3::new(0.0, 0.0, 2.0)], false).unwrap(),
        ];

        let mesh = multipipe(&curves, 0.25, 0.12, 0.08, 2).unwrap();
        let stats = mesh.stats();
        assert!(stats.face_count > 100);
        assert!(stats.is_watertight);
    }

    /// Every edge has two triangles that run along it opposite ways, and the triangles round every
    /// vertex make one ring.
    fn assert_manifold(mesh: &Mesh, what: &str) {
        let mut after = std::collections::HashMap::new();
        for &[a, b, c] in mesh.faces() {
            for (from, to, last) in [(a, b, c), (b, c, a), (c, a, b)] {
                assert!(after.insert((from, to), last).is_none(), "{what}: two triangles run from {from} to {to}");
            }
        }
        let mut triangles = vec![0; mesh.vertices().len()];
        mesh.faces().iter().flatten().for_each(|&v| triangles[v as usize] += 1);
        let mut seen = vec![false; mesh.vertices().len()];
        for &(v, first) in after.keys() {
            if std::mem::replace(&mut seen[v as usize], true) {
                continue;
            }
            let (mut to, mut ring) = (first, 0);
            loop {
                to = *after.get(&(v, to)).unwrap_or_else(|| panic!("{what}: an open edge at {v}"));
                ring += 1;
                if to == first {
                    break;
                }
            }
            assert_eq!(ring, triangles[v as usize], "{what}: more than one ring round {v}");
        }
    }

    fn volume(mesh: &Mesh) -> f64 {
        mesh.faces()
            .iter()
            .map(|f| f.map(|i| mesh.vertices()[i as usize]))
            .map(|[a, b, c]| a.dot(b.cross(c)) / 6.0)
            .sum()
    }

    fn line(a: DVec3, b: DVec3) -> Polyline {
        Polyline::new(vec![a, b], false).unwrap()
    }

    #[test]
    fn any_field_gives_a_manifold_mesh() {
        // Noise has every way the surface can run through a cell, and every pair of neighbours.
        let mut rng = crate::random::Rng::new(5);
        for (round, share) in [0.5, 0.5, 0.5, 0.3, 0.7].into_iter().enumerate() {
            let n = 24;
            let mut sdf = vec![1.0f32; n * n * n];
            for z in 1..n - 1 {
                for y in 1..n - 1 {
                    for x in 1..n - 1 {
                        let size = 0.05 + rng.next_f64() as f32;
                        sdf[(z * n + y) * n + x] = if rng.next_f64() < share { -size } else { size };
                    }
                }
            }
            let mesh = extract_surface_nets(&sdf, n, n, n, DVec3::ZERO, 1.0).unwrap();
            assert!(mesh.faces().len() > 10_000);
            assert_manifold(&mesh, &format!("noise {round}"));
        }
    }

    #[test]
    fn struts_that_cross_anywhere_give_a_manifold_mesh() {
        for seed in 0..6 {
            let mut rng = crate::random::Rng::new(seed);
            let nodes: Vec<DVec3> = (0..14).map(|_| rng.in_box(DVec3::ZERO, DVec3::splat(3.0))).collect();
            let curves: Vec<Polyline> = (0..30)
                .map(|_| [0, 1].map(|_| rng.below(14) as usize))
                .filter(|[a, b]| a != b)
                .map(|[a, b]| line(nodes[a], nodes[b]))
                .collect();
            let mesh = multipipe(&curves, 0.14, 0.09, 0.075, 2).unwrap();
            assert!(mesh.stats().is_watertight);
            assert_manifold(&mesh, &format!("network {seed}"));
        }
    }

    #[test]
    fn a_strut_in_pieces_is_as_thick_as_a_whole_one() {
        let end = DVec3::new(3.0, 1.0, 2.0);
        let whole = volume(&multipipe(&[line(DVec3::ZERO, end)], 0.3, 0.2, 0.05, 0).unwrap());
        for n in [2, 7, 40] {
            // Every other piece is drawn backwards.
            let pieces: Vec<Polyline> = (0..n)
                .map(|i| [i, i + 1].map(|k| end * (k as f64 / n as f64)))
                .enumerate()
                .map(|(i, [a, b])| if i % 2 == 0 { line(a, b) } else { line(b, a) })
                .collect();
            let split = volume(&multipipe(&pieces, 0.3, 0.2, 0.05, 0).unwrap());
            assert!((split / whole - 1.0).abs() < 1e-4, "{n} pieces: {split} for {whole}");
        }
    }

    #[test]
    fn a_strut_drawn_twice_is_the_same_as_once() {
        let (a, b, c) = (DVec3::ZERO, DVec3::new(2.0, 0.5, 0.0), DVec3::new(0.0, 2.0, 1.0));
        let once = multipipe(&[line(a, b), line(a, c)], 0.3, 0.2, 0.08, 0).unwrap();
        let twice = [line(a, b), line(a, c), line(b, a), line(a, b)];
        for radii in [[0.3, 0.3, 0.3, 0.3], [0.3, 0.3, 0.2, 0.1]] {
            let mesh = multipipe_radii(&twice, &radii, 0.2, 0.08, 0).unwrap();
            assert_eq!(mesh.vertices().len(), once.vertices().len());
            assert!((volume(&mesh) - volume(&once)).abs() < 1e-6);
        }
    }

    #[test]
    fn a_ring_is_as_thick_however_many_points_it_has() {
        // Blended with themselves, these came out up to half as thick again.
        for sides in [24, 60, 400] {
            let ring = Polyline::polygon(DVec3::ZERO, 2.0, sides).unwrap();
            let round = ring.length().unwrap();
            let mesh = multipipe(&[ring], 0.2, 0.4, 0.04, 0).unwrap();
            let radius = (volume(&mesh) / round / PI).sqrt();
            assert!((radius - 0.2).abs() < 0.002, "{sides} sides: radius {radius}");
        }
    }

    #[test]
    fn a_pipe_that_tapers_in_steps_keeps_its_radii() {
        let at = |i: usize| DVec3::new(0.1 * i as f64, 0.0, 0.0);
        let radius = |i: usize| 0.5 - 0.005 * i as f64;
        let curves: Vec<Polyline> = (0..50).map(|i| line(at(i), at(i + 1))).collect();
        let radii: Vec<f64> = (0..50).map(radius).collect();
        let mesh = multipipe_radii(&curves, &radii, 0.3, 0.05, 0).unwrap();
        for v in mesh.vertices().iter().filter(|v| v.x > 0.5 && v.x < 4.5) {
            // The wider end of a piece reaches a little over the next.
            let over = v.y.hypot(v.z) - (0.5 - 0.05 * v.x);
            assert!((-0.005..0.015).contains(&over), "{over} too thick at {}", v.x);
        }
    }

    #[test]
    fn pieces_carry_on_by_how_far_they_bend() {
        let turned = |deg: f64| DVec3::new(deg.to_radians().cos(), deg.to_radians().sin(), 0.0);
        // Three pieces in a row that bend by 20 degrees each, one that turns off by 70, and a pair
        // that leaves the start 10 degrees to either side.
        let segs: Vec<(DVec3, DVec3, f64)> = [
            (DVec3::ZERO, DVec3::X),
            (DVec3::X + turned(20.0), DVec3::X),
            (DVec3::X + turned(20.0), DVec3::X + turned(20.0) + turned(40.0)),
            (DVec3::X, DVec3::X + turned(70.0)),
            (-turned(10.0), DVec3::ZERO),
            (-turned(-10.0), DVec3::ZERO),
        ]
        .map(|(a, b)| (a, b, 0.1))
        .to_vec();
        let grid = SdfGrid::new(DVec3::splat(-3.0), DVec3::splat(3.0), 0.1, "test").unwrap();
        let joints = Joints::new(&segs, &grid);
        let mut found = SamePipe { bends: vec![f64::INFINITY; segs.len()], pieces: Vec::new() };
        let mut from = |piece: usize, reach: f64| {
            joints.follow(piece, reach, &mut found);
            let mut others: Vec<_> = found.pieces.iter().filter(|&&p| p != piece).collect();
            others.sort();
            others.into_iter().map(|&p| (p, found.bends[p].to_degrees().round())).collect::<Vec<_>>()
        };
        assert_eq!(from(0, 9.0), [(1, 20.0), (2, 40.0), (4, 10.0), (5, 10.0)]);
        assert_eq!(from(2, 9.0), [(0, 40.0), (1, 20.0), (4, 50.0), (5, 50.0)]);
        // The pair of the fork are two pipes, however small the angle between them.
        assert_eq!(from(4, 9.0), [(0, 10.0), (1, 30.0), (2, 50.0)]);
        assert_eq!(from(3, 9.0), []);
        // Farther along than the reach doesn't matter.
        assert_eq!(from(2, 0.5), [(1, 20.0)]);
    }

    #[test]
    fn struts_that_meet_at_an_angle_blend_as_before() {
        // The middle of the crotch of a right angle, by the blend of two pipes.
        let segs = [(DVec3::ZERO, DVec3::X, 0.1), (DVec3::ZERO, DVec3::Y, 0.1)];
        let grid = SdfGrid::new(DVec3::splat(-1.0), DVec3::splat(2.0), 0.25, "test").unwrap();
        let sdf = capsule_sdf(&grid, &segs, 0.4, 1.0, 1.0);
        let at = |p: [f64; 3]| {
            let [x, y, z] = p.map(|c| ((c + 1.0) / 0.25).round() as usize);
            sdf[grid.index(x, y, z)]
        };
        assert!((at([0.5, 0.5, 0.0]) - (0.4 - 0.1)).abs() < 1e-6);
        assert!((at([0.5, 0.25, 0.0]) - (0.15 - 0.25 * 0.4 * (0.15f32 / 0.4).powi(2))).abs() < 1e-6);
    }

    #[test]
    fn multipipe_refuses_grids_too_large_to_count_instead_of_crashing() {
        let strut = |end: DVec3| vec![Polyline::new(vec![DVec3::ZERO, end], false).unwrap()];
        // Each of these made a grid whose node count saturated and wrapped round to an empty
        // grid, then indexed it out of bounds (or looped for ever).
        let cases = [
            multipipe(&strut(DVec3::new(1e300, 0.0, 0.0)), 0.25, 0.1, 0.08, 2),
            multipipe(&strut(DVec3::new(2.0, 0.0, 0.0)), 1e300, 0.1, 0.08, 2),
            multipipe(&strut(DVec3::new(2.0, 0.0, 0.0)), 0.25, 1e300, 0.08, 2),
            multipipe(&strut(DVec3::new(2.0, 0.0, 0.0)), 0.25, 0.1, 1e-300, 2),
            multipipe(&strut(DVec3::new(f64::MAX, 0.0, 0.0)), 0.25, 0.1, 0.08, 2),
        ];
        for result in cases {
            let msg = result.unwrap_err().to_string();
            assert!(msg.contains("exceeds the limit"), "{msg}");
        }
        // Smoothing passes are capped too.
        let msg = multipipe(&strut(DVec3::new(2.0, 0.0, 0.0)), 0.25, 0.1, 0.08, usize::MAX)
            .unwrap_err()
            .to_string();
        assert!(msg.contains("at most 1000"), "{msg}");
    }

    #[test]
    fn multipipe_radii_thickens_each_curve_by_its_own_radius() {
        // Two vertical struts 10 apart: radius 1 at x = 0, radius 2 at x = 10.
        let curves = vec![
            Polyline::new(vec![DVec3::ZERO, DVec3::new(0.0, 0.0, 4.0)], false).unwrap(),
            Polyline::new(vec![DVec3::new(10.0, 0.0, 0.0), DVec3::new(10.0, 0.0, 4.0)], false)
                .unwrap(),
        ];
        let mesh = multipipe_radii(&curves, &[1.0, 2.0], 0.0, 0.05, 0).unwrap();
        assert!(mesh.stats().is_watertight);
        let bbox = mesh.bbox().unwrap();
        // Surface Nets places vertices within a voxel of the true surface.
        let near = |got: f64, want: f64| (got - want).abs() < 0.06;
        assert!(near(bbox.min[0], -1.0), "thin strut reaches x = {}", bbox.min[0]);
        assert!(near(bbox.max[0], 12.0), "thick strut reaches x = {}", bbox.max[0]);
        assert!(near(bbox.max[1], 2.0), "thick strut is {} wide in y", bbox.max[1]);

        // One radius per curve: a short or long list is an error, not a silent broadcast.
        assert!(multipipe_radii(&curves, &[1.0], 0.0, 0.05, 0).is_err());
        assert!(multipipe_radii(&curves, &[1.0, 0.0], 0.0, 0.05, 0).is_err());

        // A uniform list gives exactly the single-radius mesh.
        let uniform = multipipe_radii(&curves, &[1.5, 1.5], 0.3, 0.1, 2).unwrap();
        let single = multipipe(&curves, 1.5, 0.3, 0.1, 2).unwrap();
        assert_eq!(uniform.vertices(), single.vertices());
        assert_eq!(uniform.faces(), single.faces());
    }

    #[test]
    fn space_truss_dish_has_expected_strut_counts() {
        let frame = space_truss_dish(SpaceTrussSpec {
            bays_x: 5,
            bays_y: 5,
            top_size_x: 12.0,
            top_size_y: 12.0,
            bottom_size_x: 8.2,
            bottom_size_y: 8.2,
            height: 3.4,
            floor_z: 0.75,
        })
        .unwrap();
        // Upper 6x6 grid has 60 edges, lower 5x5 grid has 40 edges => 100 chord struts.
        assert_eq!(frame.chords.len(), 100);
        // 5x5 = 25 lower nodes x 4 diagonals => 100 web struts.
        assert_eq!(frame.webs.len(), 100);
    }

    #[test]
    fn pipes_are_the_same_on_any_number_of_cores() {
        let mut rng = crate::random::Rng::new(5);
        let mut point = || DVec3::new(rng.next_f64(), rng.next_f64(), rng.next_f64()) * 6.0;
        let curves: Vec<Polyline> =
            (0..30).map(|k| Polyline::new(vec![point(), point(), point()], k % 5 == 0).unwrap()).collect();
        let radii: Vec<f64> = (0..30).map(|k| 0.1 + 0.01 * k as f64).collect();
        let mesh = |cores: usize| {
            crate::parallel::with_cores(cores, || {
                let pipes = multipipe_radii(&curves, &radii, 0.2, 0.1, 2).unwrap();
                color_mesh_by_curves(&pipes, &curves[..10], &curves[10..], [1; 3], [2; 3]).unwrap()
            })
        };
        let one = mesh(1);
        assert!(one.faces().len() > 50_000);
        for cores in [2, 3, 16] {
            assert!(mesh(cores) == one, "{cores} cores");
        }
    }
}
