//! The mesh of one face, as truck makes it, in less time.
//!
//! This does what the `triangulation` of `truck-meshalgo` does with a face, step by step and with
//! the same numbers, so that the meshes are the same to the last bit: the outline is put into the
//! surface's parameters, a constrained Delaunay triangulation joins it with a grid on the surface,
//! and the triangles outside the outline are left out. Booleans find their cuts on these meshes,
//! and a good deal of what is here rests on how they come out.
//!
//! Truck holds every point of the grid and the middle of every triangle against every piece of the
//! outline, which on a plate with many holes takes most of the time. Here the pieces are looked at
//! in runs, and a run that lies to one side of the line through the point can't count
//! ([`Outline::includes`]).
//!
//! The steps are those of `tessellation/triangulation.rs` in `truck-meshalgo` 0.4 (RICOS Co. Ltd.,
//! Apache-2.0; see `THIRD_PARTY.md`).

use std::f64::consts::PI;

use spade::{ConstrainedDelaunayTriangulation, MIN_ALLOWED_VALUE, Triangulation};
use truck_geometry::prelude::{HashGen, PCurve};
use truck_meshalgo::filters::NormalFilters;
use truck_meshalgo::prelude::{
    BoundingBox, Faces, MeshableSurface, Origin, PolygonMesh, PolylineCurve, PreMeshableSurface,
    StandardAttributes, StandardVertex,
};
use truck_modeling::{
    BoundedCurve, EuclideanSpace, Line, MetricSpace, ParameterDivision1D, ParametricCurve, Point2,
    Point3, TOLERANCE, Tolerance, Vector2,
};

use crate::stop;

type Cdt = ConstrainedDelaunayTriangulation<spade::Point2<f64>>;

/// How many pieces of an outline are passed over together.
const RUN: usize = 24;

/// The mesh of the part of a surface within an outline, given as its wires and the lines that
/// stand for their edges; `None` when a point of it isn't found on the surface.
pub(crate) fn trimmed_mesh<S: MeshableSurface>(
    surface: &S,
    wires: &[Vec<PolylineCurve<Point3>>],
    tol: f64,
) -> Option<PolygonMesh> {
    let loops: Option<Vec<_>> = wires
        .iter()
        .map(|wire| in_parameters(surface, wire))
        .collect();
    let outline = Outline::new(closed_loops(loops?, surface, tol));
    let mut triangulation = Cdt::new();
    insert_outline(&outline, &mut triangulation);
    insert_grid(&mut triangulation, surface, &outline, tol);
    let mut mesh = within(&triangulation, surface, &outline);
    mesh.make_face_compatible_to_normal();
    Some(mesh)
}

/// The pairs of neighbours in a closed row.
fn around<T: Copy>(row: &[T]) -> impl Iterator<Item = (T, T)> + '_ {
    (0..row.len()).map(|i| (row[i], row[(i + 1) % row.len()]))
}

/// A wire's points in the parameters of the surface, each from the one before it.
fn in_parameters<S: MeshableSurface>(
    surface: &S,
    wire: &[PolylineCurve<Point3>],
) -> Option<Vec<Point2>> {
    let (u_period, v_period) = (surface.u_period(), surface.v_period());
    let (u_range, v_range) = surface.try_range_tuple();
    let mut points: Vec<Point3> = wire
        .iter()
        .flat_map(|line| line.iter().copied().take(line.len() - 1))
        .collect();
    points.push(points[0]);
    let mut previous: Option<(f64, f64)> = None;
    let mut found: Vec<Point2> = Vec::with_capacity(points.len());
    for point in points {
        stop::check();
        let (mut u, mut v) = surface
            .search_parameter(point, previous, 100)
            .or_else(|| surface.search_parameter(point, None, 100))?;
        if let Some((u0, v0)) = previous {
            if let Some(period) = u_period {
                u = nearest_turn(u, u0, period);
            }
            if let Some(period) = v_period {
                v = nearest_turn(v, v0, period);
            }
            // At a pole, where a whole side of the parameters is one point, along that side first.
            if !u0.near(&u) && surface.uder(u0, v0).so_small() {
                found.push(Point2::new(u, v0));
            } else if !v0.near(&v) && surface.vder(u0, v0).so_small() {
                found.push(Point2::new(u0, v));
            }
        }
        found.push(Point2::new(u, v));
        previous = Some((u, v));
    }
    let middle = found
        .iter()
        .fold(Point2::origin(), |sum, p| sum + p.to_vec())
        / found.len() as f64;
    if let (Some(period), Some((u0, _))) = (u_period, u_range) {
        let turns = f64::floor((middle.x - u0) / period);
        found.iter_mut().for_each(|p| p.x -= turns * period);
    }
    if let (Some(period), Some((v0, _))) = (v_period, v_range) {
        let turns = f64::floor((middle.y - v0) / period);
        found.iter_mut().for_each(|p| p.y -= turns * period);
    }
    let last = found[found.len() - 1];
    if !found[0].near(&last)
        && (surface.uder(last.x, last.y).so_small() || surface.vder(last.x, last.y).so_small())
    {
        found.push(found[0]);
    }
    Some(found)
}

/// `u`, up to two turns on or back, where it is nearest to `u0`.
fn nearest_turn(u: f64, u0: f64, period: f64) -> f64 {
    let off = |x: &f64| f64::abs(x - u0);
    let turns = (-2..=2).map(|i| u + i as f64 * period);
    turns
        .min_by(|a, b| off(a).partial_cmp(&off(b)).expect("parameters are numbers"))
        .unwrap_or(u)
}

/// A row that goes all the way through a periodic direction (`axis`), moved and cut so that it
/// runs from one end of the range to the other.
fn cut_to_range(row: &mut Vec<Point2>, axis: usize, (from, to): (f64, f64)) {
    let (p, q) = (row[0], row[row.len() - 1]);
    let least = f64::min(p[axis], q[axis]) + TOLERANCE;
    let shift = f64::floor((least - from) / (to - from)) * (to - from);
    row.iter_mut().for_each(|p| p[axis] -= shift);
    let passes = |p: &Point2| (row[0][axis] - to) * (p[axis] - to) < 0.0;
    let Some(i) = row.iter().position(passes) else {
        return;
    };
    let mut rest = row.split_off(i + 1);
    rest.pop();
    rest.insert(0, row[i]);
    let past = if row[0][axis] < row[row.len() - 1][axis] {
        &mut rest
    } else {
        &mut *row
    };
    past.iter_mut().for_each(|p| p[axis] -= to - from);
    rest.append(row);
    *row = rest;
}

fn turns_left(row: &[Point2]) -> bool {
    around(row).fold(0.0, |sum, (p, q)| sum + (q.x + p.x) * (q.y - p.y)) > 0.0
}

/// The line between two places in the parameters, divided as the surface bends under it.
fn line_on(surface: &impl PreMeshableSurface, p: Point2, q: Point2, tol: f64) -> Vec<Point2> {
    let line = Line(p, q);
    let on_surface = PCurve::new(line, surface);
    let (places, _) = on_surface.parameter_division(on_surface.range_tuple(), tol);
    places.into_iter().map(|t| line.subs(t)).collect()
}

/// Rows that each end where the next one starts, as one closed row.
fn joined(rows: impl IntoIterator<Item = Vec<Point2>>) -> Vec<Point2> {
    let without_last = |row: Vec<Point2>| {
        let most = row.len() - 1;
        row.into_iter().take(most)
    };
    rows.into_iter().flat_map(without_last).collect()
}

/// The wires as closed loops in the parameters. One that goes round a periodic surface is open
/// there and closed along the end of the range, or with the other one that does. When none is the
/// outside of a face, that is the whole range.
fn closed_loops(
    wires: Vec<Vec<Point2>>,
    surface: &impl PreMeshableSurface,
    tol: f64,
) -> Vec<Vec<Point2>> {
    let (mut closed, mut open) = (Vec::new(), Vec::new());
    for mut row in wires {
        if row[0].distance(row[row.len() - 1]) < 1.0e-3 {
            row.pop();
            closed.push(row);
        } else {
            open.push(row);
        }
    }
    let ends = |row: &[Point2]| (row[0], row[row.len() - 1]);
    let line = |p: Point2, q: Point2| line_on(surface, p, q, tol);
    match open.len() {
        1 => {
            let mut row = open.remove(0);
            let (p, q) = ends(&row);
            if let (Some((u0, u1)), Some((v0, v1))) = surface.try_range_tuple() {
                // The axis it goes along, and the far corners that the way back passes.
                let way = if p.x < q.x - TOLERANCE {
                    Some((0, Point2::new(u1, v1), Point2::new(u0, v1)))
                } else if q.x < p.x - TOLERANCE {
                    Some((0, Point2::new(u0, v0), Point2::new(u1, v0)))
                } else if p.y < q.y - TOLERANCE {
                    Some((1, Point2::new(u0, v1), Point2::new(u0, v0)))
                } else if q.y < p.y - TOLERANCE {
                    Some((1, Point2::new(u1, v0), Point2::new(u1, v1)))
                } else {
                    None
                };
                if let Some((axis, first, second)) = way {
                    cut_to_range(&mut row, axis, [(u0, u1), (v0, v1)][axis]);
                    let (p, q) = ends(&row);
                    closed.push(joined([
                        line(q, first),
                        line(first, second),
                        line(second, p),
                        row,
                    ]));
                }
            }
        }
        2 => {
            let (mut second, mut first) = (open.remove(1), open.remove(0));
            let ((p0, p1), (q0, q1)) = (ends(&first), ends(&second));
            let (u_range, v_range) = surface.try_range_tuple();
            let along = if !p0.x.near(&p1.x) && !q0.x.near(&q1.x) {
                u_range.map(|range| (0, range))
            } else if !p0.y.near(&p1.y) && !q0.y.near(&q1.y) {
                v_range.map(|range| (1, range))
            } else {
                None
            };
            if let Some((axis, range)) = along {
                cut_to_range(&mut first, axis, range);
                cut_to_range(&mut second, axis, range);
            }
            let ((p0, p1), (q0, q1)) = (ends(&first), ends(&second));
            let (there, back) = (line(p1, q0), line(q1, p0));
            closed.push(joined([first, there, second, back]));
        }
        _ => {}
    }
    if !closed.iter().any(|row| turns_left(row))
        && let (Some((u0, u1)), Some((v0, v1))) = surface.try_range_tuple()
    {
        let corners = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)].map(|(u, v)| Point2::new(u, v));
        closed.push(joined(
            around(&corners)
                .map(|(p, q)| line(p, q))
                .collect::<Vec<_>>(),
        ));
    }
    closed
}

/// The outline of a face in the parameters of its surface.
struct Outline {
    loops: Vec<Vec<Point2>>,
    /// The pieces of all loops, one after the other.
    pieces: Vec<(Point2, Point2)>,
    /// The middle of the box around each run of [`RUN`] pieces, and how far it reaches from there.
    runs: Vec<(Point2, Vector2)>,
}

impl Outline {
    fn new(loops: Vec<Vec<Point2>>) -> Self {
        let pieces: Vec<_> = loops.iter().flat_map(|row| around(row)).collect();
        let bounds = |run: &[(Point2, Point2)]| {
            let points = || run.iter().flat_map(|&(p, q)| [p, q]);
            let axis = |k: usize| {
                let low = points().map(|p| p[k]).fold(f64::INFINITY, f64::min);
                let high = points().map(|p| p[k]).fold(f64::NEG_INFINITY, f64::max);
                (0.5 * (low + high), 0.5 * (high - low))
            };
            let ((x, reach_x), (y, reach_y)) = (axis(0), axis(1));
            (Point2::new(x, y), Vector2::new(reach_x, reach_y))
        };
        let runs = pieces.chunks(RUN).map(bounds).collect();
        Self {
            loops,
            pieces,
            runs,
        }
    }

    /// Whether a point is inside: how often a ray from it crosses the outline, one way less the
    /// other. The ray's direction comes from the point, so that no row of points is unlucky
    /// together. A point on the outline isn't inside.
    fn includes(&self, c: Point2) -> bool {
        let angle = 2.0 * PI * HashGen::hash1(c);
        let ray = Vector2::new(f64::cos(angle), f64::sin(angle));
        let mut crossings = 0;
        for (&(middle, reach), run) in self.runs.iter().zip(self.pieces.chunks(RUN)) {
            // How far the middle is to the left of the line that the ray lies on, and how far to
            // either side of it the run reaches, with more to spare than rounding takes. A piece
            // that doesn't come to the line has no crossing and the point isn't on it.
            let off = middle - c;
            let left = ray.x * off.y - ray.y * off.x;
            let sizes = [middle.x, middle.y, c.x, c.y]
                .map(f64::abs)
                .iter()
                .sum::<f64>();
            let wide = ray.x.abs() * reach.y + ray.y.abs() * reach.x;
            if left.abs() > wide + 1e-12 * (sizes + reach.x + reach.y) {
                continue;
            }
            for &(p0, p1) in run {
                let (a, b) = (p0 - c, p1 - c);
                let s0 = ray.x * a.y - ray.y * a.x;
                let s1 = ray.x * b.y - ray.y * b.x;
                let s2 = a.x * b.y - a.y * b.x;
                let x = s2 / (s1 - s0);
                if x.so_small() && s0 * s1 < 0.0 {
                    return false;
                } else if x > 0.0 && s0 <= 0.0 && s1 > 0.0 {
                    crossings += 1;
                } else if x > 0.0 && s0 >= 0.0 && s1 < 0.0 {
                    crossings -= 1;
                }
            }
        }
        crossings > 0
    }
}

/// Puts the outline into the triangulation, and its pieces as sides that have to be in it.
fn insert_outline(outline: &Outline, triangulation: &mut Cdt) {
    let rounded = |x: f64| {
        if f64::abs(x) < MIN_ALLOWED_VALUE {
            0.0
        } else {
            x
        }
    };
    let corners: Vec<_> = outline
        .loops
        .iter()
        .flatten()
        .map(|p| {
            stop::check();
            triangulation
                .insert(spade::Point2::new(rounded(p.x), rounded(p.y)))
                .ok()
        })
        .collect();
    // Where a piece can't be put in, the next one starts where it did.
    let mut waiting: Option<usize> = None;
    let mut start = 0;
    for row in &outline.loops {
        let places: Vec<usize> = (start..start + row.len()).collect();
        start += row.len();
        for (i, j) in around(&places) {
            let Some(to) = corners[j] else { continue };
            let Some(from) = corners[waiting.unwrap_or(i)] else {
                continue;
            };
            if triangulation.can_add_constraint(from, to) {
                triangulation.add_constraint(from, to);
                waiting = None;
            } else if waiting.is_none() {
                waiting = Some(i);
            }
        }
    }
}

/// Puts in the grid that the surface is divided into, as far as it is inside the outline.
fn insert_grid(
    triangulation: &mut Cdt,
    surface: &impl PreMeshableSurface,
    outline: &Outline,
    tol: f64,
) {
    let bounds: BoundingBox<Point2> = outline.loops.iter().flatten().collect();
    let (low, high) = (bounds.min(), bounds.max());
    let (us, vs) = surface.parameter_division(((low.x, high.x), (low.y, high.y)), tol);
    let grid: Vec<Vec<Option<_>>> = us
        .into_iter()
        .map(|u| {
            let inserted = |&v: &f64| {
                stop::check();
                outline
                    .includes(Point2::new(u, v))
                    .then(|| triangulation.insert(spade::Point2::new(u, v)).ok())
                    .flatten()
            };
            vs.iter().map(inserted).collect()
        })
        .collect();
    let mut join = |a: Option<_>, b: Option<_>| {
        if let (Some(a), Some(b)) = (a, b)
            && triangulation.can_add_constraint(a, b)
        {
            triangulation.add_constraint(a, b);
        }
    };
    for rows in grid.windows(2) {
        stop::check();
        for (pair, &beside) in rows[0].windows(2).zip(&rows[1]) {
            join(pair[0], pair[1]);
            join(pair[0], beside);
        }
        let last = rows[0].len() - 1;
        join(rows[0][last], rows[1][last]);
    }
}

/// The triangles inside the outline, on the surface.
fn within(
    triangulation: &Cdt,
    surface: &impl PreMeshableSurface,
    outline: &Outline,
) -> PolygonMesh {
    let count = triangulation.num_vertices();
    let mut positions = Vec::with_capacity(count);
    let mut uv_coords = Vec::with_capacity(count);
    let mut normals = Vec::with_capacity(count);
    for vertex in triangulation.vertices() {
        let p = *vertex.as_ref();
        positions.push(surface.subs(p.x, p.y));
        uv_coords.push(Vector2::new(p.x, p.y));
        normals.push(surface.normal(p.x, p.y));
    }
    let faces: Vec<[StandardVertex; 3]> = triangulation
        .inner_faces()
        .map(|triangle| triangle.vertices())
        .filter(|corners| {
            stop::check();
            let [p, q, r] = corners.map(|corner| {
                let at = *corner.as_ref();
                Point2::new(at.x, at.y)
            });
            let (a, b) = (q - p, r - p);
            let middle = p + (a + b) / 3.0;
            let area = a.x * b.y - a.y * b.x;
            outline.includes(middle) && !area.so_small2()
        })
        .map(|corners| {
            corners.map(|corner| {
                let i = corner.fix().index();
                [i, i, i].into()
            })
        })
        .collect();
    PolygonMesh::debug_new(
        StandardAttributes {
            positions,
            uv_coords,
            normals,
        },
        Faces::from_tri_and_quad_faces(faces, Vec::new()),
    )
}

#[cfg(test)]
pub(crate) mod tests {
    use glam::DVec3;
    use truck_meshalgo::prelude::MeshableShape;
    use truck_modeling::{Shell, Surface};

    use crate::brep::{Brep, MeshedShell};
    use crate::geometry::Polyline;
    use crate::meshed_before::triangulation;
    use crate::random::Rng;
    use crate::step_import::read_step_solids;
    use crate::surface_search::Searched;

    fn primitive(rng: &mut Rng) -> Brep {
        let mut size = || 0.3 + 2.0 * rng.next_f64();
        let (a, b, c) = (size(), size(), size());
        let solid = match rng.below(6) {
            0 | 1 => Brep::box_centered(DVec3::ZERO, DVec3::new(a, b, c)),
            2 | 3 => Brep::cylinder(DVec3::ZERO, 0.5 * a, b),
            4 => Brep::sphere(DVec3::ZERO, 0.6 * a),
            _ => {
                let side = [(0.0, 0.0), (0.6 * a, 0.0), (0.2 * b, c), (0.0, c)];
                let side = side.map(|(r, z)| DVec3::new(r, 0.0, z)).to_vec();
                Brep::revolve_curve(
                    &Polyline::new(side, true).unwrap(),
                    DVec3::ZERO,
                    DVec3::Z,
                    360.0,
                )
            }
        };
        let turned =
            solid
                .unwrap()
                .rotate_axis(DVec3::ZERO, rng.unit_vector(), 360.0 * rng.next_f64());
        turned
            .unwrap()
            .translate(rng.in_box(DVec3::splat(-0.9), DVec3::splat(0.9)))
            .unwrap()
    }

    /// Solids cut out of each other at random, with their tolerance.
    pub(crate) fn random_solids(seed: u64, count: usize) -> Vec<(Brep, f64)> {
        let mut rng = Rng::new(seed);
        let mut solids = Vec::new();
        while solids.len() < count {
            let tol = [0.05, 0.01, 0.002][rng.below(3) as usize];
            let mut solid = primitive(&mut rng);
            for _ in 0..1 + rng.below(3) {
                let other = primitive(&mut rng);
                let next = match rng.below(5) {
                    0 | 1 => solid.union(&other, tol),
                    2 | 3 => solid.difference(&other, tol),
                    _ => solid.intersection(&other, tol),
                };
                solid = next.unwrap_or(solid);
            }
            solids.push((solid, tol));
        }
        solids
    }

    /// Solids of files in `tests/step` with faces of other kinds, with a tolerance for each.
    pub(crate) fn solids_of_files() -> Vec<(Brep, f64)> {
        let names = [
            "assembly_pegs",
            "blind_hole",
            "cone_sections",
            "hollow",
            "loft_to_a_tip_cut",
            "oval_ring",
            "plate_holes",
            "revolve_spline",
            "spline_ball",
            "spline_extrude",
            "torus",
            "touching_tips",
            "vase_no_seams",
        ];
        let solids = names.iter().flat_map(|name| {
            let file = format!("{}/tests/step/{name}.step", env!("CARGO_MANIFEST_DIR"));
            read_step_solids(&std::fs::read_to_string(file).unwrap()).unwrap()
        });
        solids
            .map(|solid| (solid.vertex_diagonal() * 2e-3, solid))
            .map(|(tol, solid)| (solid, tol))
            .collect()
    }

    /// All numbers of a shell's mesh, bit by bit: nothing else tells 0 from -0.
    fn numbers(shell: &MeshedShell) -> Vec<String> {
        shell
            .face_iter()
            .map(|face| format!("{:?} {:?}", face.orientation(), face.surface()))
            .collect()
    }

    fn compare(shell: &Shell, tol: f64) {
        assert_eq!(
            numbers(&triangulation(shell, tol, false, Surface::clone)),
            numbers(&shell.triangulation(tol)),
        );
        let searched = |surface: &Surface| Searched::here(surface.clone());
        let by_truck = shell
            .mapped(|p| *p, Clone::clone, searched)
            .triangulation(tol);
        // From the store the second time.
        for _ in 0..2 {
            assert_eq!(
                numbers(&triangulation(shell, tol, true, searched)),
                numbers(&by_truck)
            );
        }
    }

    /// Truck's own mesher and the one here, on faces of all kinds.
    #[test]
    fn meshes_are_the_same_as_trucks() {
        let mut solids = random_solids(1, 12);
        solids.extend(solids_of_files());
        let mut faces = 0;
        for (solid, tol) in &solids {
            for shell in solid.solid().boundaries() {
                compare(shell, *tol);
                faces += shell.len();
            }
        }
        assert!(faces > 150, "{faces}");
    }
}
