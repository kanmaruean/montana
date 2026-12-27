//! Edges on hyperbolas and parabolas, written out as splines before truck reads them.
//!
//! truck's reader takes a parabola for a hyperbola, mixes up the parameters of both, and looks
//! for an edge's ends on them with a solver that never stops for some points far from the middle,
//! as where a plane cuts a cone close to its tip. Arcs of either are exact rational splines.

use super::*;

/// A chain of rational Bezier arcs of degree 2: a pole for each end and one between them.
struct Chain {
    poles: Vec<DVec3>,
    weights: Vec<f64>,
    /// Where the arcs start and end.
    knots: Vec<f64>,
}

/// Puts every edge that lies on a hyperbola or a parabola on a spline from its start to its end.
pub(super) fn as_splines(entities: &mut Vec<EntityInstance>) {
    let ents = Entities::new(entities);
    let mut next = ents.by_id.keys().next_back().map_or(0, |id| *id);
    let mut new_id = || {
        next = next.checked_add(1)?;
        Some(next)
    };
    let mut splines = BTreeMap::new();
    let mut added = Vec::new();
    for &edge in ents.by_id.keys() {
        let Some(chain) = ents.open_conic(edge) else {
            continue;
        };
        let poles: Option<Vec<u64>> = chain.poles.iter().map(|_| new_id()).collect();
        let (Some(poles), Some(id)) = (poles, new_id()) else {
            break;
        };
        added.extend(poles.iter().zip(&chain.poles).map(|(id, p)| point(*id, *p)));
        added.push(spline(id, &poles, &chain));
        splines.insert(edge, id);
    }
    for entity in entities.iter_mut() {
        if let EntityInstance::Simple { id, record } = entity
            && let Some(&spline) = splines.get(id)
            && let Parameter::List(p) = &mut record.parameter
        {
            p[3] = Parameter::Ref(Name::Entity(spline));
            p[4] = Parameter::Enumeration("T".into());
        }
    }
    entities.extend(added);
}

impl Entities<'_> {
    /// The part of a hyperbola or a parabola that an `EDGE_CURVE` lies on.
    fn open_conic(&self, edge: u64) -> Option<Chain> {
        let edge = params(self.simple(edge).filter(|r| r.name == "EDGE_CURVE")?);
        edge.get(4)?;
        let corner = |k: usize| {
            let vertex = self.simple(as_ref(edge.get(k)?)?);
            let vertex = vertex.filter(|r| r.name == "VERTEX_POINT")?;
            self.point(as_ref(params(vertex).get(1)?)?)
        };
        let ends = [corner(1)?, corner(2)?];
        let mut curve = self.simple(as_ref(edge.get(3)?)?)?;
        if matches!(
            curve.name.as_str(),
            "SURFACE_CURVE" | "SEAM_CURVE" | "INTERSECTION_CURVE"
        ) {
            curve = self.simple(as_ref(params(curve).get(1)?)?)?;
        }
        let p = params(curve);
        let size = |k: usize| p.get(k).and_then(as_real).filter(|size| *size > 0.0);
        let hyperbola = match curve.name.as_str() {
            "HYPERBOLA" => true,
            "PARABOLA" => false,
            _ => return None,
        };
        let sizes = [size(2)?, size(if hyperbola { 3 } else { 2 })?];
        let frame = self.placement(as_ref(p.get(1)?)?)?;
        let place = |[x, y]: [f64; 2]| {
            let p = frame.transform_point(Point3::new(x * sizes[0], y * sizes[1], 0.0));
            DVec3::new(p.x, p.y, p.z)
        };
        // The unit hyperbola is (cosh t, sinh t) and the unit parabola (t², 2t), so how far an
        // end lies off the axis tells its parameter.
        let [from, to] = ends.map(|p| {
            let off = Vector3::new(p.x, p.y, p.z) - frame.w.truncate();
            let y = off.dot(frame.y.truncate()) / sizes[1];
            if hyperbola { y.asinh() } else { y / 2.0 }
        });
        let on = |t: f64| {
            if hyperbola {
                [t.cosh(), t.sinh()]
            } else {
                [t * t, 2.0 * t]
            }
        };
        // Where the tangents at both ends of an arc meet, and the weight of that pole.
        let between = |a: f64, b: f64| {
            if hyperbola {
                let weight = (0.5 * (b - a)).cosh();
                (on(0.5 * (a + b)).map(|x| x / weight), weight)
            } else {
                ([a * b, a + b], 1.0)
            }
        };
        let span = (to - from).abs();
        let arcs = (span / std::f64::consts::FRAC_PI_2).ceil().clamp(1.0, 64.0) as usize;
        let step = (to - from) / arcs as f64;
        let mut chain = Chain {
            poles: vec![ends[0]],
            weights: vec![1.0],
            knots: vec![from.min(to)],
        };
        for k in 1..=arcs {
            let (a, b) = (from + step * (k - 1) as f64, from + step * k as f64);
            let (middle, weight) = between(a, b);
            let end = if k == arcs { ends[1] } else { place(on(b)) };
            chain.poles.extend([place(middle), end]);
            chain.weights.extend([weight, 1.0]);
            chain.knots.push(from.min(to) + step.abs() * k as f64);
        }
        let sound = chain.poles.iter().all(|p| p.is_finite())
            && chain.knots.windows(2).all(|k| k[0] < k[1]);
        sound.then_some(chain)
    }
}

fn reals(of: impl IntoIterator<Item = f64>) -> Parameter {
    Parameter::List(of.into_iter().map(Parameter::Real).collect())
}

fn point(id: u64, p: DVec3) -> EntityInstance {
    let name = Parameter::String(String::new());
    let record = Record {
        name: "CARTESIAN_POINT".into(),
        parameter: Parameter::List(vec![name, reals(p.to_array())]),
    };
    EntityInstance::Simple { id, record }
}

fn spline(id: u64, poles: &[u64], chain: &Chain) -> EntityInstance {
    let flag = |name: &str| Parameter::Enumeration(name.into());
    let poles = poles.iter().map(|p| Parameter::Ref(Name::Entity(*p)));
    let last = chain.knots.len() - 1;
    let times = (0..=last).map(|k| Parameter::Integer(if k == 0 || k == last { 3 } else { 2 }));
    let of = vec![
        Parameter::Integer(2),
        Parameter::List(poles.collect()),
        flag("UNSPECIFIED"),
        flag("F"),
        flag("F"),
    ];
    let knots = vec![
        Parameter::List(times.collect()),
        reals(chain.knots.iter().copied()),
        flag("UNSPECIFIED"),
    ];
    let name = vec![Parameter::String(String::new())];
    let parts = [
        ("BOUNDED_CURVE", vec![]),
        ("B_SPLINE_CURVE", of),
        ("B_SPLINE_CURVE_WITH_KNOTS", knots),
        ("CURVE", vec![]),
        ("GEOMETRIC_REPRESENTATION_ITEM", vec![]),
        (
            "RATIONAL_B_SPLINE_CURVE",
            vec![reals(chain.weights.iter().copied())],
        ),
        ("REPRESENTATION_ITEM", name),
    ];
    let record = |(name, p): (&str, Vec<Parameter>)| Record {
        name: name.into(),
        parameter: Parameter::List(p),
    };
    EntityInstance::Complex {
        id,
        subsuper: parts.into_iter().map(record).collect(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arcs_lie_on_their_conic_and_go_from_start_to_end() {
        for (curve, on) in [
            (
                "HYPERBOLA('',#4,3.,2.)",
                (|x, y| (x / 3.0).powi(2) - (y / 2.0).powi(2) - 1.0) as fn(f64, f64) -> f64,
            ),
            ("PARABOLA('',#4,0.5)", |x, y| y * y / 2.0 - x),
        ] {
            let x = |y: f64| {
                if curve.starts_with('H') {
                    3.0 * (y / 2.0).hypot(1.0)
                } else {
                    y * y / 2.0
                }
            };
            for (from, to) in [(-20.0, 1.0), (30.0, -4.0), (0.0, 0.5)] {
                // The frame lies on its side: its x is the file's y, and its y the file's z.
                let mut entities: Vec<EntityInstance> = [
                    "#1=CARTESIAN_POINT('',(5.,6.,7.));".to_string(),
                    "#2=DIRECTION('',(1.,0.,0.));".into(),
                    "#3=DIRECTION('',(0.,1.,0.));".into(),
                    "#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);".into(),
                    format!("#5={curve};"),
                    format!(
                        "#6=CARTESIAN_POINT('',(5.,{:.15E},{:.15E}));",
                        6.0 + x(from),
                        7.0 + from
                    ),
                    format!(
                        "#7=CARTESIAN_POINT('',(5.,{:.15E},{:.15E}));",
                        6.0 + x(to),
                        7.0 + to
                    ),
                    "#8=VERTEX_POINT('',#6);".into(),
                    "#9=VERTEX_POINT('',#7);".into(),
                    "#10=EDGE_CURVE('',#8,#9,#5,.F.);".into(),
                ]
                .iter()
                .map(|text| text.parse().unwrap())
                .collect();
                let chain = Entities::new(&entities).open_conic(10).unwrap();
                let arcs = chain.knots.len() - 1;
                assert_eq!(chain.poles.len(), 2 * arcs + 1);
                for k in 0..arcs {
                    let [a, b, c] = [0, 1, 2].map(|i| chain.poles[2 * k + i]);
                    let w = chain.weights[2 * k + 1];
                    for t in [0.0, 0.2, 0.5, 0.9, 1.0] {
                        let s = 1.0 - t;
                        let part = [s * s, 2.0 * s * t * w, t * t];
                        let p =
                            (a * part[0] + b * part[1] + c * part[2]) / part.iter().sum::<f64>();
                        let off = on(p.y - 6.0, p.z - 7.0) / (1.0 + p.length_squared());
                        assert!(
                            (p.x - 5.0).abs() < 1e-12 && off.abs() < 1e-12,
                            "{curve} {off}"
                        );
                    }
                }
                assert!((chain.poles[0].z - 7.0 - from).abs() < 1e-12);
                assert!((chain.poles[2 * arcs].z - 7.0 - to).abs() < 1e-12);

                as_splines(&mut entities);
                let ents = Entities::new(&entities);
                let edge = params(ents.simple(10).unwrap());
                let spline = as_ref(&edge[3]).unwrap();
                assert!(ents.record(spline, "RATIONAL_B_SPLINE_CURVE").is_some());
                assert_eq!(edge[4], Parameter::Enumeration("T".into()));
            }
        }
    }
}
