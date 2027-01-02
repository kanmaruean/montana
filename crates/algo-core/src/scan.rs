//! Scans of real things: points measured by a laser scanner or worked out from photos, and what it
//! takes to draw over them. [`read_scan`] reads PLY and E57 files, [`measure`] and [`true_scale`]
//! give a scan its true size, [`find_level`] stands it upright, [`slice()`] cuts it and [`picture`]
//! draws it from one side.
//!
//! Real scans have noise, holes, stray points and millions of points, and photo reconstructions
//! have neither a size nor an up of their own. The same scan always gives the same result.

use std::collections::{HashMap, HashSet};
use std::fmt;
use std::hash::{BuildHasherDefault, Hasher};
use std::sync::Arc;

use glam::DVec3;

use crate::error::{CoreError, Result};
use crate::geometry::{BBox, Mesh};
use crate::stop;

mod e57;
mod fit;
mod level;
mod picture;
mod ply;
mod size;
mod slice;
#[cfg(test)]
mod tests;

pub use level::{Level, LevelSpec, find_level};
pub use picture::{PictureSpec, ScanPicture, picture, surface_points};
pub use size::{Measured, measure, true_scale};
pub use slice::{Slice, SliceSpec, slice};

/// Most points a cloud holds. Bigger files are read with `thin`.
pub const MAX_POINTS: usize = 30_000_000;
/// Coordinates beyond this are taken for rubbish in the file.
const MAX_COORD: f64 = 1e12;

fn bad(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

/// Measured points, with their colours when they have any. Copies share the points.
///
/// Invariant: all points are finite, and there is a colour for each point or none at all.
#[derive(Clone, PartialEq)]
pub struct PointCloud {
    points: Arc<Vec<DVec3>>,
    colors: Option<Arc<Vec<[u8; 3]>>>,
}

impl fmt::Debug for PointCloud {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "PointCloud({} points, colours: {})",
            self.points.len(),
            self.colors.is_some()
        )
    }
}

impl PointCloud {
    pub fn new(points: Vec<DVec3>, colors: Option<Vec<[u8; 3]>>) -> Result<Self> {
        if points.iter().any(|p| !p.is_finite()) {
            return Err(CoreError::NonFiniteCoordinate {
                context: "point cloud",
            });
        }
        if let Some(c) = colors.as_ref().filter(|c| c.len() != points.len()) {
            return Err(bad(format!(
                "a point cloud of {} points has {} colours",
                points.len(),
                c.len()
            )));
        }
        Ok(Self {
            points: Arc::new(points),
            colors: colors.map(Arc::new),
        })
    }

    pub fn points(&self) -> &[DVec3] {
        &self.points
    }

    pub fn colors(&self) -> Option<&[[u8; 3]]> {
        self.colors.as_ref().map(|c| c.as_slice())
    }

    pub fn len(&self) -> usize {
        self.points.len()
    }

    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    pub fn bbox(&self) -> Option<BBox> {
        let first = *self.points.first()?;
        let (lo, hi) = self
            .points
            .iter()
            .fold((first, first), |(lo, hi), &p| (lo.min(p), hi.max(p)));
        Some(BBox {
            min: lo.to_array(),
            max: hi.to_array(),
        })
    }

    /// The box around all but the outermost points: one in a thousand each way may be stray.
    pub fn main_bbox(&self) -> Option<BBox> {
        if self.is_empty() {
            return None;
        }
        let sides = level::main_box(&self.points, [DVec3::X, DVec3::Y, DVec3::Z], 0.001);
        Some(BBox {
            min: sides.map(|s| s[0]),
            max: sides.map(|s| s[1]),
        })
    }

    /// Every point changed by `f`, colours kept.
    pub fn map(&self, f: impl Fn(DVec3) -> DVec3) -> Result<Self> {
        let points: Vec<DVec3> = self.points.iter().map(|&p| f(p)).collect();
        if points.iter().any(|p| !p.is_finite()) {
            return Err(CoreError::NonFiniteCoordinate {
                context: "point cloud",
            });
        }
        Ok(Self {
            points: Arc::new(points),
            colors: self.colors.clone(),
        })
    }

    /// The points that `keep` says yes to, asked in order.
    pub fn filter(&self, mut keep: impl FnMut(DVec3) -> bool) -> Self {
        let kept: Vec<usize> = (0..self.len()).filter(|&i| keep(self.points[i])).collect();
        if kept.len() == self.len() {
            return self.clone();
        }
        Self {
            points: Arc::new(kept.iter().map(|&i| self.points[i]).collect()),
            colors: self
                .colors
                .as_ref()
                .map(|c| Arc::new(kept.iter().map(|&i| c[i]).collect())),
        }
    }

    /// One point for each cube of `size`: the first in the cloud's order.
    pub fn thinned(&self, size: f64) -> Self {
        let mut thinner = Thinner::new(size);
        self.filter(|p| thinner.keep(p))
    }

    /// At most `most` points, taken evenly from the cloud's order.
    pub fn at_most(&self, most: usize) -> Self {
        if most == 0 {
            return self.filter(|_| false);
        }
        let step = self.len().div_ceil(most).max(1);
        let mut i = 0;
        self.filter(|_| {
            i += 1;
            (i - 1) % step == 0
        })
    }

    /// Several clouds as one. Points of clouds without colours become grey when others have them.
    pub fn merged(clouds: &[&PointCloud]) -> Result<Self> {
        if let [one] = clouds {
            return Ok((*one).clone());
        }
        let total: usize = clouds.iter().map(|c| c.len()).sum();
        if total > MAX_POINTS {
            return Err(bad(format!(
                "together the scans have {total} points, more than the {MAX_POINTS} a cloud holds; thin them with `scan_crop`"
            )));
        }
        let points = clouds.iter().flat_map(|c| c.points()).copied().collect();
        let colors = clouds.iter().any(|c| c.colors.is_some()).then(|| {
            let of = |c: &&PointCloud| {
                c.colors()
                    .map_or_else(|| vec![PLAIN; c.len()], <[_]>::to_vec)
            };
            clouds.iter().flat_map(of).collect()
        });
        Self::new(points, colors)
    }
}

/// The colour of a point without one, among others that have theirs.
const PLAIN: [u8; 3] = [150, 150, 150];

/// Which cube of a grid a point is in.
type Cell = [i64; 3];

/// Largest grid index we allow, well below `i64::MAX` and within `f64` integer precision, so
/// neighbour lookups (`x ± 1`) never overflow.
pub(super) const MAX_CELL: f64 = 1e15;

fn cell(p: DVec3, origin: DVec3, size: f64) -> Option<Cell> {
    let q = ((p - origin) / size).floor();
    (q.is_finite() && q.abs().max_element() <= MAX_CELL).then(|| q.to_array().map(|v| v as i64))
}

/// A quick hash for cells. Nothing depends on the order of a map that uses it.
#[derive(Default)]
struct CellHasher(u64);

impl Hasher for CellHasher {
    fn finish(&self) -> u64 {
        // The top bits are mixed best, and a map takes its places from the bottom ones.
        self.0 ^ (self.0 >> 32)
    }

    fn write(&mut self, bytes: &[u8]) {
        for part in bytes.chunks(8) {
            let mut word = [0; 8];
            word[..part.len()].copy_from_slice(part);
            self.write_u64(u64::from_le_bytes(word));
        }
    }

    fn write_u64(&mut self, v: u64) {
        self.0 = (self.0.rotate_left(26) ^ v).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    }

    fn write_i64(&mut self, v: i64) {
        self.write_u64(v as u64);
    }

    fn write_usize(&mut self, v: usize) {
        self.write_u64(v as u64);
    }
}

type CellMap<K, T> = HashMap<K, T, BuildHasherDefault<CellHasher>>;
type CellSet<K> = HashSet<K, BuildHasherDefault<CellHasher>>;

/// Lets through the first point in each cube of a grid.
struct Thinner {
    size: f64,
    origin: Option<DVec3>,
    taken: CellSet<Cell>,
}

impl Thinner {
    fn new(size: f64) -> Self {
        Self {
            size,
            origin: None,
            taken: CellSet::default(),
        }
    }

    fn keep(&mut self, p: DVec3) -> bool {
        stop::check();
        if !self.size.is_finite() || self.size <= 0.0 {
            return true;
        }
        let origin = *self.origin.get_or_insert_with(|| {
            if (p / self.size).abs().max_element() <= 1e14 {
                DVec3::ZERO
            } else {
                p
            }
        });
        cell(p, origin, self.size).is_none_or(|c| self.taken.insert(c))
    }
}

/// How a scan file is read.
#[derive(Debug, Clone, Copy)]
pub struct ReadSpec {
    /// Multiplies every coordinate, after E57's metres have become millimetres.
    pub scale: f64,
    /// Keep one point for each cube of this size, in millimetres after scaling; 0 keeps them all.
    pub thin: f64,
}

/// What was in a scan file.
#[derive(Debug, Clone)]
pub struct ScanFile {
    /// `PLY` or `E57`.
    pub format: &'static str,
    /// The points; of a file with a surface, its corners.
    pub cloud: PointCloud,
    /// The surface, when the file has one.
    pub mesh: Option<Mesh>,
    /// Where the scanner stood, when the file says so.
    pub stations: Vec<DVec3>,
    /// How many points with a place the file has, before thinning.
    pub measured: u64,
    /// Things worth knowing: what the file holds, and what of it was left out.
    pub notes: Vec<String>,
}

/// Collects a file's points: scaled, thinned and counted.
struct Collector {
    spec: ReadSpec,
    thinner: Thinner,
    points: Vec<DVec3>,
    colors: Vec<[u8; 3]>,
    /// Whether any point came with a colour.
    colored: bool,
    measured: u64,
    skipped: u64,
}

impl Collector {
    fn new(spec: ReadSpec) -> Self {
        Self {
            spec,
            thinner: Thinner::new(spec.thin),
            points: Vec::new(),
            colors: Vec::new(),
            colored: false,
            measured: 0,
            skipped: 0,
        }
    }

    /// `p` in millimetres, when it is a place at all.
    fn place(&self, p: DVec3) -> Option<DVec3> {
        let p = p * self.spec.scale;
        (p.is_finite() && p.abs().max_element() <= MAX_COORD).then_some(p)
    }

    /// Take in a point. Says whether it was kept.
    fn add(&mut self, p: DVec3, color: Option<[u8; 3]>) -> Result<bool> {
        let Some(p) = self.place(p) else {
            self.skipped += 1;
            return Ok(false);
        };
        self.measured += 1;
        if !self.thinner.keep(p) {
            return Ok(false);
        }
        if self.points.len() == MAX_POINTS {
            return Err(bad(format!(
                "the scan has more than {MAX_POINTS} points; set `thin` to keep one for each cube of that size, such as 5 for 5 mm"
            )));
        }
        self.points.push(p);
        self.colored |= color.is_some();
        self.colors.push(color.unwrap_or(PLAIN));
        Ok(true)
    }

    fn cloud(self) -> Result<PointCloud> {
        PointCloud::new(self.points, self.colored.then_some(self.colors))
    }
}

/// How bright points came back to the scanner, as greys: stretched so that all but the darkest and
/// brightest hundredth differ, since most scanners use a small part of their range.
fn greys(intensity: &[f32]) -> Vec<[u8; 3]> {
    let step = intensity.len().div_ceil(200_000).max(1);
    let mut some: Vec<f32> = intensity
        .iter()
        .step_by(step)
        .copied()
        .filter(|v| v.is_finite())
        .collect();
    some.sort_by(f32::total_cmp);
    let at = |share: f64| {
        some.get(((some.len().max(1) - 1) as f64 * share).round() as usize)
            .copied()
            .unwrap_or(0.0)
    };
    let (lo, hi) = (f64::from(at(0.01)), f64::from(at(0.99)));
    let range = if hi > lo { hi - lo } else { 1.0 };
    let grey = |v: &f32| {
        let t = if v.is_finite() {
            ((f64::from(*v) - lo) / range).clamp(0.0, 1.0)
        } else {
            0.5
        };
        [(30.0 + 210.0 * t) as u8; 3]
    };
    intensity.iter().map(grey).collect()
}

/// Whether a file is one of the kinds read here.
pub fn is_scan(bytes: &[u8]) -> bool {
    ply::is_ply(bytes) || e57::is_e57(bytes)
}

/// Read a PLY or E57 file.
pub fn read_scan(bytes: &[u8], spec: ReadSpec) -> Result<ScanFile> {
    if !spec.scale.is_finite() || spec.scale <= 0.0 {
        return Err(bad(format!(
            "scale must be a finite number > 0, got {}",
            spec.scale
        )));
    }
    if !spec.thin.is_finite() || spec.thin < 0.0 {
        return Err(bad(format!("thin must be 0 or more, got {}", spec.thin)));
    }
    let file = if ply::is_ply(bytes) {
        ply::read(bytes, spec)?
    } else if e57::is_e57(bytes) {
        e57::read(bytes, spec)?
    } else {
        return Err(bad(
            "this is neither a PLY nor an E57 file; other scan formats, such as LAS, LAZ, PTS, XYZ or RCP, can be saved as one of these with CloudCompare or the scanner's own program",
        ));
    };
    if file.cloud.is_empty() {
        let notes = file.notes.join("; ");
        return Err(bad(format!(
            "the {} file has no points{}{notes}",
            file.format,
            if notes.is_empty() { "" } else { ": " }
        )));
    }
    Ok(file)
}
