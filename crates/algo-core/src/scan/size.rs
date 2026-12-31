//! The true size of a scan, from distances somebody knows.

use glam::DVec3;

use super::{bad, fit};
use crate::error::Result;

/// How far apart two places of a scan are.
#[derive(Debug, Clone, Copy)]
pub struct Measured {
    pub distance: f64,
    /// Measured square between the two surfaces around the places, rather than from place to place.
    pub square: bool,
    /// How far the places are out of line with each other, seen square to the surfaces. The planes
    /// are only as exact as the points around the places tell, so far aside they may be off.
    pub aside: f64,
}

/// Measure between two places. With a `radius`, a plane is laid through the points of the scan
/// within it around each place, and the distance is measured square between the two planes: that
/// evens out the noise of thousands of points, and it doesn't matter exactly where on two facing
/// surfaces the places are, as long as they are about opposite each other.
pub fn measure(points: &[DVec3], from: DVec3, to: DVec3, radius: f64) -> Result<Measured> {
    if !from.is_finite() || !to.is_finite() {
        return Err(bad("from and to must have finite coordinates"));
    }
    if !radius.is_finite() || radius < 0.0 {
        return Err(bad(format!("fit_radius must be 0 or more, got {radius}")));
    }
    if radius == 0.0 {
        return Ok(Measured {
            distance: from.distance(to),
            square: false,
            aside: 0.0,
        });
    }
    let plane = |at: DVec3, name: &str| {
        let near: Vec<DVec3> = points
            .iter()
            .copied()
            .filter(|p| p.distance_squared(at) <= radius * radius)
            .collect();
        if near.len() < 10 {
            return Err(bad(format!(
                "only {} points of the scan lie within fit_radius {radius} of `{name}` ({:.4}, {:.4}, {:.4}); move it onto the surface, or use a bigger fit_radius",
                near.len(),
                at.x,
                at.y,
                at.z
            )));
        }
        let fit = fit::plane_of_most(&near).filter(|f| f.off < 0.35 * f.reach[0]);
        fit.ok_or_else(|| bad(format!("the points within fit_radius {radius} of `{name}` don't lie on a flat surface; use another place, or fit_radius 0 to measure from point to point")))
    };
    let (a, b) = (plane(from, "from")?, plane(to, "to")?);
    let along = a.normal.dot(b.normal);
    let apart = along.abs().min(1.0).acos().to_degrees();
    if apart > 5.0 {
        return Err(bad(format!(
            "the surfaces at `from` and `to` are {apart:.1} degrees out of parallel, so there is no one distance between them; pick two that face each other, or use fit_radius 0 to measure from point to point"
        )));
    }
    // Square to both, through the middle between them, where a small angle matters least.
    let across = (a.normal + b.normal * along.signum()).normalize();
    let middle = 0.5 * (a.center + b.center);
    let reach = |f: &fit::PlaneFit| (f.center - middle).dot(f.normal) / across.dot(f.normal);
    let between = a.center - b.center;
    let aside = (between - across * between.dot(across)).length();
    Ok(Measured {
        distance: (reach(&a) - reach(&b)).abs(),
        square: true,
        aside,
    })
}

/// What to multiply a scan by so that `measured` distances come closest to the `real` ones.
pub fn true_scale(measured: &[f64], real: &[f64]) -> Result<f64> {
    if measured.is_empty() || measured.len() != real.len() {
        return Err(bad(format!(
            "{} measured and {} real distances don't go together",
            measured.len(),
            real.len()
        )));
    }
    for (i, (&m, &r)) in measured.iter().zip(real).enumerate() {
        if !r.is_finite() || r <= 0.0 {
            return Err(bad(format!(
                "distance {} must be more than 0, got {r}",
                i + 1
            )));
        }
        if !m.is_finite() || m <= 0.0 {
            return Err(bad(format!(
                "the places of distance {} are the same, so nothing can be measured between them",
                i + 1
            )));
        }
    }
    let (top, bottom) = measured
        .iter()
        .zip(real)
        .fold((0.0, 0.0), |(t, b), (m, r)| (t + m * r, b + m * m));
    let scale = top / bottom;
    if !scale.is_finite() || scale <= 0.0 {
        return Err(bad("no scale can be worked out from these distances"));
    }
    Ok(scale)
}
