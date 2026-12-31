//! Reading E57 files, the open format laser scanners' programs exchange scans in, with the `e57`
//! crate. A file holds one scan for each place the scanner stood, each with its own position; they
//! come out as one cloud in the file's coordinates. E57 is always in metres.

use std::io::Cursor;
use std::panic::{AssertUnwindSafe, catch_unwind};

use e57::{CartesianCoordinate, E57Reader, PointCloud as Scan, RecordName};
use glam::DVec3;

use super::{Collector, ReadSpec, ScanFile, bad, greys};
use crate::error::{CoreError, Result};

const MM_PER_M: f64 = 1000.0;
/// Most scans listed one by one in the notes.
const MOST_LISTED: usize = 20;
/// A page of an E57 file, of which the last four bytes check the others.
const MAX_PAGE: u64 = 1 << 20;

pub(super) fn is_e57(bytes: &[u8]) -> bool {
    bytes.starts_with(b"ASTM-E57")
}

fn wrong(why: impl std::fmt::Display) -> CoreError {
    bad(format!("cannot read the E57 file: {why}"))
}

/// The sizes in the file's header have to be those of the file, before anything makes room for them.
fn check_header(bytes: &[u8]) -> Result<()> {
    let number = |at: usize| {
        bytes
            .get(at..at + 8)
            .map(|b| u64::from_le_bytes(b.try_into().expect("8 bytes")))
    };
    let (Some(length), Some(xml), Some(page)) = (number(16), number(32), number(40)) else {
        return Err(wrong("it is cut off in its header"));
    };
    let have = bytes.len() as u64;
    if length > have {
        return Err(wrong(format!(
            "it is cut off: it should have {length} bytes and has {have}"
        )));
    }
    if xml > have || page > MAX_PAGE {
        return Err(wrong("its header is damaged"));
    }
    Ok(())
}

pub(super) fn read(bytes: &[u8], spec: ReadSpec) -> Result<ScanFile> {
    check_header(bytes)?;
    // The file is untrusted, and a mistake in the reader must not end the program.
    match catch_unwind(AssertUnwindSafe(|| read_checked(bytes, spec))) {
        Ok(result) => result,
        Err(_) => Err(wrong(
            "it is damaged, or made in a way that isn't understood",
        )),
    }
}

fn read_checked(bytes: &[u8], spec: ReadSpec) -> Result<ScanFile> {
    let mut reader = E57Reader::new(Cursor::new(bytes)).map_err(wrong)?;
    let spec = ReadSpec {
        scale: spec.scale * MM_PER_M,
        ..spec
    };
    let mut collector = Collector::new(spec);
    let (mut notes, mut stations, mut listed) = (Vec::new(), Vec::new(), Vec::new());
    let mut without_distance = 0u64;
    let mut all_grey = true;
    let scans = reader.pointclouds();
    for (i, scan) in scans.iter().enumerate() {
        let name = scan
            .name
            .as_deref()
            .map(str::trim)
            .filter(|n| !n.is_empty());
        let name = name.map_or_else(
            || format!("scan {}", i + 1),
            |n| format!("scan {} '{n}'", i + 1),
        );
        // Each point has some bits in the file, so a damaged count can't make this go on for ever.
        if scan.records > bytes.len() as u64 * 8 {
            return Err(wrong(format!(
                "{name} says it has {} points, more than fit in the file",
                scan.records
            )));
        }
        if !has_places(scan) {
            notes.push(format!(
                "{name} has points without coordinates and was left out"
            ));
            continue;
        }
        let before = (collector.measured, collector.points.len());
        let mut points = reader.pointcloud_simple(scan).map_err(wrong)?;
        points.intensity_to_color(false);
        points.normalize_intensity(false);
        let mut intensities: Vec<f32> = Vec::new();
        let mut colored = false;
        for point in points {
            let point = point.map_err(|e| wrong(format!("{name}: {e}")))?;
            let CartesianCoordinate::Valid { x, y, z } = point.cartesian else {
                without_distance += 1;
                continue;
            };
            let color = point
                .color
                .map(|c| [c.red, c.green, c.blue].map(|v| (v * 255.0).round() as u8));
            colored |= color.is_some();
            if collector.add(DVec3::new(x, y, z), color)? && !colored {
                intensities.push(point.intensity.unwrap_or(f32::NAN));
            }
        }
        let start = before.1;
        if !colored && intensities.iter().any(|v| v.is_finite()) {
            collector.colors.splice(start.., greys(&intensities));
            collector.colored = true;
        } else if colored {
            all_grey = false;
        }
        let mut line = format!("{name}: {} points", collector.measured - before.0);
        if let Some(model) = scan
            .sensor_model
            .as_deref()
            .map(str::trim)
            .filter(|m| !m.is_empty())
        {
            line += &format!(", {model}");
        }
        listed.push(line);
        if let Some(pose) = &scan.transform {
            let t = &pose.translation;
            stations.extend(collector.place(DVec3::new(t.x, t.y, t.z)));
        }
    }
    if collector.colored && all_grey {
        notes.push("the points have no colours: how strongly each sent the scanner's light back is shown as grey".into());
    }
    if listed.len() > MOST_LISTED {
        let more = listed.len() - MOST_LISTED;
        listed.truncate(MOST_LISTED);
        listed.push(format!("and {more} more scans"));
    }
    notes.splice(0..0, listed);
    if without_distance > 0 {
        notes.push(format!(
            "{without_distance} directions the scanner got no distance for were left out"
        ));
    }
    if collector.skipped > 0 {
        notes.push(format!(
            "{} points without a place were left out",
            collector.skipped
        ));
    }
    let images = reader.images().len();
    if images > 0 {
        notes.push(format!("{images} pictures in the file were not read"));
    }
    let measured = collector.measured;
    Ok(ScanFile {
        format: "E57",
        cloud: collector.cloud()?,
        mesh: None,
        stations,
        measured,
        notes,
    })
}

fn has_places(scan: &Scan) -> bool {
    let has = |name| scan.prototype.iter().any(|r| r.name == name);
    [
        RecordName::CartesianX,
        RecordName::CartesianY,
        RecordName::CartesianZ,
    ]
    .into_iter()
    .all(has)
        || [
            RecordName::SphericalRange,
            RecordName::SphericalAzimuth,
            RecordName::SphericalElevation,
        ]
        .into_iter()
        .all(has)
}
