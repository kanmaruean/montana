//! Curves and surfaces that truck's mesher can't divide without end.
//!
//! It halves a curve, or all of a surface, until every piece is straight within the tolerance.
//! Where a file's numbers don't fit together that may never be: an edge that lies off its surface
//! is looked for far outside it, say, where the formula of a spline runs off to huge values. So
//! the points it asks for on a face's outline are counted, and past a limit they are all the same
//! one: whatever is still to be divided is straight then, and the mesh, which is no good, is soon
//! done. The grid on the surface is worked out beforehand, and only made if it isn't too big.

use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};

use truck_geometry::prelude::{HashGen, MetricSpace, algo};
use truck_meshalgo::prelude::{
    MeshableShape, MeshedShape, PolygonMesh, PolylineableCurve, RobustMeshableShape,
    RobustMeshableSurface,
};
use truck_modeling::{
    BoundedCurve, Curve, D2, EuclideanSpace, ParameterDivision1D, ParameterDivision2D,
    ParameterRange, ParametricCurve, ParametricSurface, ParametricSurface3D, Point3, SPHint2D,
    SearchNearestParameter, SearchParameter, Shell, Surface, Vector3,
};
use truck_topology::Face;

use crate::surface_search::{Searched, comes_to_a_point};

/// Most points for a face's outline, which take some three for each piece of it. A shell is
/// meshed to a thousandth of its size, which takes a circle 36 pieces.
const MAX_OUTLINE: usize = 1 << 14;
/// Most fields of the grid on its surface.
const MAX_GRID: usize = 1 << 16;

/// The mesh of one face; `None` where that takes too much, or where the face's outline is farther
/// than `loosest` off its surface.
pub(crate) fn mesh_face<C, S>(
    face: Face<Point3, C, S>,
    tol: f64,
    loosest: f64,
) -> Option<PolygonMesh>
where
    C: PolylineableCurve,
    S: RobustMeshableSurface,
{
    let one = truck_topology::Shell::from(vec![face]);
    let (work, one) = limited(&one, loosest);
    let mesh = one.robust_triangulation(tol).to_polygon();
    (!work.gave_up()).then_some(mesh)
}

/// Whether every face of a shell can be meshed within the limits, by each of the ways that
/// [`crate::brep::mesh_shell`] may go.
pub(crate) fn can_mesh(shell: &Shell, tol: f64) -> bool {
    let flat = |face: &truck_modeling::Face| {
        let straight = |edge: truck_modeling::Edge| matches!(edge.curve(), Curve::Line(_));
        matches!(face.surface(), Surface::Plane(_)) && face.edge_iter().all(straight)
    };
    shell.face_iter().filter(|face| !flat(face)).all(|face| {
        let one = Shell::from(vec![face.clone()]);
        let searched = one.mapped(|p| *p, Clone::clone, |s| Searched::here(s.clone()));
        let (first, by_truck) = limited(&one, f64::INFINITY);
        let (second, by_search) = limited(&searched, f64::INFINITY);
        let (third, robust) = limited(&searched, f64::INFINITY);
        if !comes_to_a_point(&one) {
            by_truck.triangulation(tol);
        }
        by_search.triangulation(tol);
        robust.robust_triangulation(tol);
        ![first, second, third].iter().any(|work| work.gave_up())
    })
}

type LimitedShell<C, S> = truck_topology::Shell<Point3, Limited<C>, Limited<S>>;

fn limited<C: Clone, S: Clone>(
    shell: &truck_topology::Shell<Point3, C, S>,
    loosest: f64,
) -> (Arc<Work>, LimitedShell<C, S>) {
    let work = Arc::new(Work {
        asked: AtomicUsize::new(0),
        most: AtomicUsize::new(MAX_OUTLINE),
        loosest,
    });
    let shell = shell.mapped(
        |p| *p,
        |c| Limited::new(c, &work),
        |s| Limited::new(s, &work),
    );
    (work, shell)
}

/// What the mesh of one face takes.
struct Work {
    /// Points asked for so far. truck divides a face's outline before its surface.
    asked: AtomicUsize,
    /// Most that may be asked for.
    most: AtomicUsize,
    /// How far the outline may be off the surface.
    loosest: f64,
}

impl Work {
    fn gave_up(&self) -> bool {
        self.asked.load(Relaxed) > self.most.load(Relaxed)
    }

    /// Counts a point; false when there have been too many.
    fn another(&self) -> bool {
        self.asked.fetch_add(1, Relaxed) < self.most.load(Relaxed)
    }
}

/// Whether truck's usual division of a surface stays within the limit. It halves the rows and the
/// columns that have a field which isn't flat, at one place near its middle, until all are.
fn grid_fits(
    surface: &impl ParametricSurface<Point = Point3>,
    (us, vs): ((f64, f64), (f64, f64)),
    tol: f64,
) -> bool {
    let middle = |ends: &[f64]| 0.5 * (ends[0] + ends[1]);
    let (mut us, mut vs) = (vec![us.0, us.1], vec![vs.0, vs.1]);
    while us.len() * vs.len() <= MAX_GRID {
        let (mut halve_u, mut halve_v) = (vec![false; us.len() - 1], vec![false; vs.len() - 1]);
        for (u, halve_u) in us.windows(2).zip(&mut halve_u) {
            for (v, halve_v) in vs.windows(2).zip(&mut halve_v) {
                if *halve_u && *halve_v {
                    continue;
                }
                let part = 0.4 + 0.2 * HashGen::hash1(surface.subs(middle(u), middle(v)));
                let between = |ends: &[f64]| ends[0] + (ends[1] - ends[0]) * part;
                let along = |v: f64| {
                    let (a, b) = (surface.subs(u[0], v), surface.subs(u[1], v));
                    a + (b - a) * part
                };
                let (a, b) = (along(v[0]), along(v[1]));
                let off = surface
                    .subs(between(u), between(v))
                    .distance2(a + (b - a) * part);
                if off > tol * tol {
                    (*halve_u, *halve_v) = (true, true);
                }
            }
        }
        if !halve_u.contains(&true) {
            return true;
        }
        for (line, halve) in [(&mut us, halve_u), (&mut vs, halve_v)] {
            let halves = line.windows(2).zip(halve).filter(|(_, halve)| *halve);
            let halves: Vec<f64> = halves.map(|(ends, _)| middle(ends)).collect();
            line.extend(halves);
            line.sort_by(f64::total_cmp);
        }
    }
    false
}

/// A curve or a surface with a limit to how finely it is divided.
#[derive(Clone)]
struct Limited<T> {
    shape: T,
    work: Arc<Work>,
}

impl<T: Clone> Limited<T> {
    fn new(shape: &T, work: &Arc<Work>) -> Self {
        Self {
            shape: shape.clone(),
            work: Arc::clone(work),
        }
    }
}

impl<C: ParametricCurve<Point = Point3, Vector = Vector3>> ParametricCurve for Limited<C> {
    type Point = Point3;
    type Vector = Vector3;

    fn subs(&self, t: f64) -> Point3 {
        if self.work.another() {
            self.shape.subs(t)
        } else {
            Point3::origin()
        }
    }

    fn der(&self, t: f64) -> Vector3 {
        self.shape.der(t)
    }

    fn der2(&self, t: f64) -> Vector3 {
        self.shape.der2(t)
    }

    fn parameter_range(&self) -> ParameterRange {
        self.shape.parameter_range()
    }

    fn period(&self) -> Option<f64> {
        self.shape.period()
    }
}

impl<C: BoundedCurve + ParametricCurve<Point = Point3, Vector = Vector3>> BoundedCurve
    for Limited<C>
{
}

impl<C> ParameterDivision1D for Limited<C>
where
    C: ParametricCurve<Point = Point3, Vector = Vector3> + ParameterDivision1D<Point = Point3>,
{
    type Point = Point3;

    fn parameter_division(&self, range: (f64, f64), tol: f64) -> (Vec<f64>, Vec<Point3>) {
        // The shape's own way of dividing itself is counted as if it were truck's usual one.
        let usual = algo::curve::parameter_division(self, range, tol);
        if self.work.gave_up() {
            usual
        } else {
            self.shape.parameter_division(range, tol)
        }
    }
}

impl<S: ParametricSurface<Point = Point3, Vector = Vector3>> ParametricSurface for Limited<S> {
    type Point = Point3;
    type Vector = Vector3;

    fn subs(&self, u: f64, v: f64) -> Point3 {
        if self.work.another() {
            self.shape.subs(u, v)
        } else {
            Point3::origin()
        }
    }

    fn uder(&self, u: f64, v: f64) -> Vector3 {
        self.shape.uder(u, v)
    }

    fn vder(&self, u: f64, v: f64) -> Vector3 {
        self.shape.vder(u, v)
    }

    fn uuder(&self, u: f64, v: f64) -> Vector3 {
        self.shape.uuder(u, v)
    }

    fn uvder(&self, u: f64, v: f64) -> Vector3 {
        self.shape.uvder(u, v)
    }

    fn vvder(&self, u: f64, v: f64) -> Vector3 {
        self.shape.vvder(u, v)
    }

    fn parameter_range(&self) -> (ParameterRange, ParameterRange) {
        self.shape.parameter_range()
    }

    fn u_period(&self) -> Option<f64> {
        self.shape.u_period()
    }

    fn v_period(&self) -> Option<f64> {
        self.shape.v_period()
    }
}

impl<S: ParametricSurface3D> ParametricSurface3D for Limited<S> {
    fn normal(&self, u: f64, v: f64) -> Vector3 {
        self.shape.normal(u, v)
    }
}

impl<S> ParameterDivision2D for Limited<S>
where
    S: ParametricSurface<Point = Point3, Vector = Vector3> + ParameterDivision2D,
{
    fn parameter_division(
        &self,
        range: ((f64, f64), (f64, f64)),
        tol: f64,
    ) -> (Vec<f64>, Vec<f64>) {
        if self.work.gave_up() || !grid_fits(&self.shape, range, tol) {
            self.work.most.store(0, Relaxed);
            return (vec![range.0.0, range.0.1], vec![range.1.0, range.1.1]);
        }
        self.work.most.store(usize::MAX, Relaxed);
        self.shape.parameter_division(range, tol)
    }
}

impl<S: SearchParameter<D2, Point = Point3>> SearchParameter<D2> for Limited<S> {
    type Point = Point3;

    fn search_parameter<H: Into<SPHint2D>>(
        &self,
        point: Point3,
        hint: H,
        trials: usize,
    ) -> Option<(f64, f64)> {
        self.shape.search_parameter(point, hint, trials)
    }
}

impl<S> SearchNearestParameter<D2> for Limited<S>
where
    S: ParametricSurface<Point = Point3> + SearchNearestParameter<D2, Point = Point3>,
{
    type Point = Point3;

    fn search_nearest_parameter<H: Into<SPHint2D>>(
        &self,
        point: Point3,
        hint: H,
        trials: usize,
    ) -> Option<(f64, f64)> {
        let found = self.shape.search_nearest_parameter(point, hint, trials)?;
        if self.shape.subs(found.0, found.1).distance(point) > self.work.loosest {
            self.work.most.store(0, Relaxed);
        }
        (!self.work.gave_up()).then_some(found)
    }
}
