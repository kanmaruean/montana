//! What devices cover of a room: loudspeakers, lights, sensors, cameras, screens. Everything is
//! geometry seen from above: a beam with a full angle, cut by the level that is to be covered,
//! by a range, and by walls, which nothing passes.
//!
//! `layout` puts devices that look straight down in a grid and fills what walls cut off;
//! `coverage` gives the outline each device covers, aimed any way, and the gaps between them.

mod layout;
mod overlay;
mod room;
mod sight;

use glam::DVec3;

pub use layout::{Layout, Overlap, Pattern, layout};
use overlay::{Loop, total};
pub use room::Room;
use room::Misplaced;
use sight::{Beam, CHORD, Opening};

use crate::error::{CoreError, Result};
use crate::geometry::Polyline;

fn bad(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

/// Shape of a beam.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BeamShape {
    /// A cone, oval when its two angles differ.
    Round,
    /// A pyramid, as of a camera's picture.
    Rectangular,
}

/// One device.
#[derive(Debug, Clone, PartialEq)]
pub struct Device {
    pub at: DVec3,
    /// Where it looks, of any length.
    pub aim: DVec3,
    pub shape: BeamShape,
    /// The full angle from edge to edge, level across the beam: up to 180, or 360 for all round.
    pub angle_deg: f64,
    /// The full angle square to it; None for the same.
    pub vertical_angle_deg: Option<f64>,
    /// Turned about its own axis.
    pub roll_deg: f64,
    /// Nothing nearer to the device than this counts.
    pub min_distance: f64,
    /// Nor farther; None for no limit.
    pub max_distance: Option<f64>,
}

/// The coverage of a room.
#[derive(Debug, Clone)]
pub struct Coverage {
    /// For each device its outlines, holes included.
    pub outlines: Vec<Vec<Polyline>>,
    /// The area each covers, in square units.
    pub areas: Vec<f64>,
    /// Outlines of what no device covers, holes included; empty without an area.
    pub gaps: Vec<Polyline>,
    /// The share of the area that is covered; None without an area.
    pub covered_percent: Option<f64>,
    /// What to know about it.
    pub notes: Vec<String>,
}

/// The radius a device covers that looks straight down from `drop` above the level, with the
/// full angle `angle_deg` and a range measured from the device itself.
pub fn spot_radius(drop: f64, angle_deg: f64, max_distance: Option<f64>) -> Result<f64> {
    if !(drop.is_finite() && drop > 0.0) {
        return Err(bad(format!("the device must be higher than the level it covers; it is {drop} above it")));
    }
    if !(angle_deg > 0.0 && angle_deg < 180.0) {
        return Err(bad(format!("angle_deg is the full angle from edge to edge, more than 0 and less than 180, got {angle_deg}")));
    }
    let beam = drop * (0.5 * angle_deg).to_radians().tan();
    match max_distance {
        None => Ok(beam),
        Some(d) if d > drop => Ok(beam.min((d * d - drop * drop).sqrt())),
        Some(d) => Err(bad(format!("max_distance {d} doesn't reach the level to cover, {drop} below the device"))),
    }
}

/// What `devices` cover of the level `height` above the floor of `room`.
pub fn coverage(room: &Room, devices: &[Device], height: f64) -> Result<Coverage> {
    if !height.is_finite() {
        return Err(CoreError::NonFiniteCoordinate { context: "target height" });
    }
    let level = room.level + height;
    let polylines = |shape: &[Loop]| -> Result<Vec<Polyline>> {
        shape.iter().map(|l| Polyline::new(l.iter().map(|p| (*p + room.middle).extend(level)).collect(), true)).collect()
    };
    let mut out = Coverage { outlines: Vec::new(), areas: Vec::new(), gaps: Vec::new(), covered_percent: None, notes: Vec::new() };
    let mut shapes: Vec<Vec<Loop>> = Vec::with_capacity(devices.len());
    // The finest device sets what counts as a gap.
    let mut finest = f64::INFINITY;
    for (i, d) in devices.iter().enumerate() {
        let name = format!("device {} (counted from 1)", i + 1);
        let foot = d.at.truncate() - room.middle;
        match room.misplaced(foot) {
            None => {}
            Some(Misplaced::Outside) => return Err(bad(format!("{name} stands outside `area`: move it in, or onto the wall's face"))),
            Some(Misplaced::InSolid) => return Err(bad(format!("{name} stands inside an obstacle: move it to the face"))),
            Some(Misplaced::OnScreen) => return Err(bad(format!("{name} stands on an open curve of `obstacles`: move it to the side it is on"))),
        }
        let drop = d.at.z - level;
        let shape = match beam(d, foot, drop).map_err(|e| bad(format!("{name}: {e}")))? {
            Some(b) => b.region(room).map_err(|_| {
                bad(format!("{name} looks over the horizon, so what it covers has no end: give it a max_distance, or an `area` whose walls stop it"))
            })?,
            None => Vec::new(),
        };
        let area = total(&shape);
        if shape.is_empty() {
            out.notes.push(format!("{name} covers nothing at this level: {}", why_nothing(d, drop)));
        } else {
            let far = shape.iter().flatten().map(|p| p.distance(foot)).fold(0.0, f64::max);
            finest = finest.min(far);
        }
        out.outlines.push(polylines(&shape)?);
        out.areas.push(area);
        shapes.push(shape);
    }
    if room.outline.is_some() {
        let floor = total(&room.floor()?);
        let thin = if finest.is_finite() { 4.0 * CHORD * finest } else { 0.0 };
        let covered: Vec<&[Loop]> = shapes.iter().map(|s| &s[..]).collect();
        let gaps = room.floor_within(None, &covered, thin)?;
        out.covered_percent = Some((100.0 * (1.0 - total(&gaps) / floor)).clamp(0.0, 100.0));
        out.gaps = polylines(&gaps)?;
    }
    Ok(out)
}

fn beam(d: &Device, foot: glam::DVec2, drop: f64) -> std::result::Result<Option<Beam>, String> {
    if !d.at.is_finite() || !d.aim.is_finite() || !d.roll_deg.is_finite() {
        return Err("its place, direction and roll must be finite".into());
    }
    if d.aim.length() < 1e-12 {
        return Err("it has no direction: it is aimed at itself".into());
    }
    let up = d.vertical_angle_deg.unwrap_or(d.angle_deg);
    let opening = if d.angle_deg == 360.0 {
        if d.vertical_angle_deg.is_some_and(|v| v != 360.0) {
            return Err("angle_deg 360 is all round, up and down too, so it takes no vertical_angle_deg".into());
        }
        Opening::AllRound
    } else {
        for (name, angle) in [("angle_deg", d.angle_deg), ("vertical_angle_deg", up)] {
            if !(angle > 0.0 && angle <= 180.0) {
                return Err(format!("{name} is the full angle from edge to edge, more than 0 and at most 180 (or `angle_deg` 360 for all round), got {angle}"));
            }
        }
        match d.shape {
            BeamShape::Round => Opening::Round(d.angle_deg, up),
            BeamShape::Rectangular => Opening::Rectangular(d.angle_deg, up),
        }
    };
    let far = d.max_distance.unwrap_or(f64::INFINITY);
    if !(d.min_distance >= 0.0 && d.min_distance.is_finite() && far > d.min_distance) {
        return Err(format!("min_distance {} and max_distance {far} leave no range between them", d.min_distance));
    }
    Ok(Beam::new(foot, drop, d.aim, d.roll_deg.to_radians(), opening, (d.min_distance, far)))
}

fn why_nothing(d: &Device, drop: f64) -> String {
    match d.max_distance {
        Some(far) if far <= drop.abs() => format!("its max_distance {far} ends before it, {} away", drop.abs()),
        _ if drop * d.aim.z > 0.0 => format!("it looks away from it, being {} it", if drop > 0.0 { "above" } else { "below" }),
        _ => "its beam misses it, or a wall is in the way".into(),
    }
}


#[cfg(test)]
mod tests;
