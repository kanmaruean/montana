//! Reading PLY files: a header that says what is in the file, then its elements one after another,
//! as text or as numbers of either byte order. COLMAP, MeshLab, CloudCompare, Open3D and most photo
//! and hand-held scanning programs write them. Points, surfaces and colours are read; everything
//! else in a file (normals, texture coordinates, a program's own numbers) is passed over.

use glam::DVec3;

use super::{Collector, ReadSpec, ScanFile, bad, greys};
use crate::error::{CoreError, Result};
use crate::geometry::Mesh;
use crate::import::triangulate_polygon;
use crate::stop;

/// Most corners of one face; more is a broken file.
const MAX_CORNERS: usize = 4_096;

pub(super) fn is_ply(bytes: &[u8]) -> bool {
    bytes.starts_with(b"ply\n") || bytes.starts_with(b"ply\r")
}

fn wrong(why: impl std::fmt::Display) -> CoreError {
    bad(format!("cannot read the PLY file: {why}"))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    F32,
    F64,
}

impl Kind {
    fn from_name(name: &str) -> Option<Self> {
        Some(match name {
            "char" | "int8" => Self::I8,
            "uchar" | "uint8" => Self::U8,
            "short" | "int16" => Self::I16,
            "ushort" | "uint16" => Self::U16,
            "int" | "int32" => Self::I32,
            "uint" | "uint32" => Self::U32,
            "float" | "float32" => Self::F32,
            "double" | "float64" => Self::F64,
            _ => return None,
        })
    }

    fn size(self) -> usize {
        match self {
            Self::I8 | Self::U8 => 1,
            Self::I16 | Self::U16 => 2,
            Self::I32 | Self::U32 | Self::F32 => 4,
            Self::F64 => 8,
        }
    }

    /// The number at the start of `b`, which holds at least [`Kind::size`] bytes.
    fn get(self, b: &[u8], big_endian: bool) -> f64 {
        fn take<const N: usize>(b: &[u8], big_endian: bool) -> [u8; N] {
            let mut a = [0; N];
            a.copy_from_slice(&b[..N]);
            if big_endian {
                a.reverse();
            }
            a
        }
        match self {
            Self::I8 => f64::from(b[0] as i8),
            Self::U8 => f64::from(b[0]),
            Self::I16 => f64::from(i16::from_le_bytes(take(b, big_endian))),
            Self::U16 => f64::from(u16::from_le_bytes(take(b, big_endian))),
            Self::I32 => f64::from(i32::from_le_bytes(take(b, big_endian))),
            Self::U32 => f64::from(u32::from_le_bytes(take(b, big_endian))),
            Self::F32 => f64::from(f32::from_le_bytes(take(b, big_endian))),
            Self::F64 => f64::from_le_bytes(take(b, big_endian)),
        }
    }
}

struct Property {
    name: String,
    kind: Kind,
    /// What a list's length is written as.
    counted_by: Option<Kind>,
}

struct Element {
    name: String,
    count: usize,
    properties: Vec<Property>,
}

impl Element {
    fn index(&self, names: &[&str]) -> Option<usize> {
        self.properties
            .iter()
            .position(|p| names.contains(&p.name.as_str()))
    }

    /// The places of three numbers that belong together, under the first of the names that fit.
    fn three(&self, sets: &[[&str; 3]]) -> Option<[usize; 3]> {
        sets.iter().find_map(|set| {
            let found = set.map(|name| {
                self.index(&[name])
                    .filter(|&i| self.properties[i].counted_by.is_none())
            });
            Some([found[0]?, found[1]?, found[2]?])
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Format {
    Text,
    Little,
    Big,
}

struct Header {
    format: Format,
    elements: Vec<Element>,
    /// Pictures the file says its surface is covered with.
    textures: bool,
    /// Where the elements start.
    body: usize,
}

fn header(bytes: &[u8]) -> Result<Header> {
    let (mut format, mut elements, mut textures) = (None, Vec::<Element>::new(), false);
    let mut at = 0;
    loop {
        let rest = &bytes[at..];
        let end = rest
            .iter()
            .take(100_000)
            .position(|&b| b == b'\n' || b == b'\r');
        let Some(end) = end else {
            return Err(wrong("its header has no end"));
        };
        // A line ends in \n, \r\n, or, in files from old Macs, \r.
        let line = String::from_utf8_lossy(&rest[..end]);
        at += end
            + if rest[end..].starts_with(b"\r\n") {
                2
            } else {
                1
            };
        let words: Vec<&str> = line.split_whitespace().collect();
        match words[..] {
            ["end_header"] => break,
            ["format", name, ..] => {
                format = Some(match name {
                    "ascii" => Format::Text,
                    "binary_little_endian" => Format::Little,
                    "binary_big_endian" => Format::Big,
                    _ => return Err(wrong(format!("unknown format '{name}'"))),
                });
            }
            ["element", name, count] => {
                let count = count
                    .parse()
                    .map_err(|_| wrong(format!("'{line}' has no count")))?;
                elements.push(Element {
                    name: name.to_string(),
                    count,
                    properties: Vec::new(),
                });
            }
            ["property", ref of @ ..] => {
                let kind = |name: &str| {
                    Kind::from_name(name)
                        .ok_or_else(|| wrong(format!("unknown number type '{name}'")))
                };
                let (counted_by, kind, name) = match *of {
                    ["list", count, item, name] => (Some(kind(count)?), kind(item)?, name),
                    [item, name] => (None, kind(item)?, name),
                    _ => return Err(wrong(format!("'{line}' in its header can't be understood"))),
                };
                let Some(element) = elements.last_mut() else {
                    return Err(wrong("a property comes before any element"));
                };
                element.properties.push(Property {
                    name: name.to_ascii_lowercase(),
                    kind,
                    counted_by,
                });
            }
            ["comment", first, ..] => textures |= first.eq_ignore_ascii_case("TextureFile"),
            _ => {}
        }
    }
    let format = format.ok_or_else(|| wrong("its header names no format"))?;
    Ok(Header {
        format,
        elements,
        textures,
        body: at,
    })
}

/// The numbers of a file, one after another.
struct Numbers<'a> {
    bytes: &'a [u8],
    at: usize,
    format: Format,
}

impl Numbers<'_> {
    fn next(&mut self, kind: Kind) -> Option<f64> {
        if self.format == Format::Text {
            let start = self.at
                + self.bytes[self.at..]
                    .iter()
                    .position(|b| !b.is_ascii_whitespace())?;
            let word = &self.bytes[start..];
            let end = word
                .iter()
                .position(u8::is_ascii_whitespace)
                .unwrap_or(word.len());
            self.at = start + end;
            return std::str::from_utf8(&word[..end]).ok()?.parse().ok();
        }
        let b = self.bytes.get(self.at..self.at + kind.size())?;
        self.at += kind.size();
        Some(kind.get(b, self.format == Format::Big))
    }

    /// Read one element: single numbers into `row`, by the place of their property, and the list
    /// that is property `wanted` into `list`.
    fn row(
        &mut self,
        element: &Element,
        row: &mut [f64],
        wanted: Option<usize>,
        list: &mut Vec<f64>,
    ) -> Option<()> {
        for (i, p) in element.properties.iter().enumerate() {
            let Some(counted_by) = p.counted_by else {
                row[i] = self.next(p.kind)?;
                continue;
            };
            let n = self
                .next(counted_by)
                .filter(|&n| n >= 0.0 && n <= MAX_CORNERS as f64)? as usize;
            if wanted == Some(i) {
                list.clear();
            }
            for _ in 0..n {
                let v = self.next(p.kind)?;
                if wanted == Some(i) {
                    list.push(v);
                }
            }
        }
        Some(())
    }
}

/// Red, green and blue as 0 to 255, from whole numbers of 8 or 16 bits or from parts of 1.
struct Colors {
    at: [usize; 3],
    times: f64,
}

const COLORS: [[&str; 3]; 4] = [
    ["red", "green", "blue"],
    ["r", "g", "b"],
    ["diffuse_red", "diffuse_green", "diffuse_blue"],
    ["scalar_r", "scalar_g", "scalar_b"],
];

impl Colors {
    fn of(element: &Element) -> Option<Self> {
        let at = element.three(&COLORS)?;
        let times = match element.properties[at[0]].kind {
            Kind::F32 | Kind::F64 => 255.0,
            Kind::U16 => 1.0 / 257.0,
            Kind::I16 => 255.0 / 32767.0,
            Kind::I8 | Kind::U8 | Kind::I32 | Kind::U32 => 1.0,
        };
        Some(Self { at, times })
    }

    fn get(&self, row: &[f64]) -> [u8; 3] {
        self.at
            .map(|i| (row[i] * self.times).round().clamp(0.0, 255.0) as u8)
    }
}

pub(super) fn read(bytes: &[u8], spec: ReadSpec) -> Result<ScanFile> {
    let header = header(bytes)?;
    let mut numbers = Numbers {
        bytes,
        at: header.body,
        format: header.format,
    };
    let mut collector = Collector::new(spec);
    let mut notes = Vec::new();
    // With a surface, every point of the file is kept for its corners.
    let has_faces = |e: &&Element| {
        e.name == "face" && e.count > 0 && e.index(&["vertex_indices", "vertex_index"]).is_some()
    };
    let surface = header.elements.iter().any(|e| has_faces(&e));
    let mut corners: Vec<Option<DVec3>> = Vec::new();
    let mut corner_colors: Vec<[u8; 3]> = Vec::new();
    let mut has_corner_colors = false;
    let mut faces: Vec<[u32; 3]> = Vec::new();
    let mut face_colors: Vec<[u8; 3]> = Vec::new();
    let mut has_face_colors = false;
    let mut unread = Vec::new();
    let mut lost_faces = 0u64;
    let mut intensities: Vec<f32> = Vec::new();

    for element in &header.elements {
        let mut row = vec![0.0; element.properties.len()];
        let mut list = Vec::new();
        let cut_off = |i: usize| {
            wrong(format!(
                "it stops after {i} of its {} {} elements; the file is cut off or damaged",
                element.count, element.name
            ))
        };
        match element.name.as_str() {
            "vertex" => {
                let xyz = element
                    .three(&[["x", "y", "z"]])
                    .ok_or_else(|| wrong("its points have no x, y and z"))?;
                let colors = Colors::of(element);
                let intensity = element
                    .index(&[
                        "intensity",
                        "scalar_intensity",
                        "reflectance",
                        "scalar_reflectance",
                    ])
                    .filter(|&i| colors.is_none() && element.properties[i].counted_by.is_none());
                for i in 0..element.count {
                    stop::check();
                    numbers
                        .row(element, &mut row, None, &mut list)
                        .ok_or_else(|| cut_off(i))?;
                    let p = DVec3::from_array(xyz.map(|k| row[k]));
                    let color = colors.as_ref().map(|c| c.get(&row));
                    if surface {
                        if corners.len() == super::MAX_POINTS {
                            return Err(bad(format!(
                                "the scan's surface has more than {} corners",
                                super::MAX_POINTS
                            )));
                        }
                        corners.push(collector.place(p));
                        has_corner_colors |= color.is_some();
                        corner_colors.push(color.unwrap_or(super::PLAIN));
                    }
                    if collector.add(p, color)?
                        && let Some(k) = intensity
                    {
                        intensities.push(row[k] as f32);
                    }
                }
            }
            "face" if has_faces(&element) => {
                let wanted = element.index(&["vertex_indices", "vertex_index"]);
                let colors = Colors::of(element);
                let mut ids: Vec<u32> = Vec::new();
                for i in 0..element.count {
                    stop::check();
                    numbers
                        .row(element, &mut row, wanted, &mut list)
                        .ok_or_else(|| cut_off(i))?;
                    ids.clear();
                    for &v in &list {
                        if !(v >= 0.0 && v < corners.len() as f64) {
                            return Err(wrong(format!(
                                "face {i} uses point {v}, and there are {}",
                                corners.len()
                            )));
                        }
                        ids.push(v as u32);
                    }
                    let places: Option<Vec<DVec3>> =
                        ids.iter().map(|&v| corners[v as usize]).collect();
                    let Some(places) = places.filter(|p| p.len() > 2) else {
                        lost_faces += 1;
                        continue;
                    };
                    for t in triangulate_polygon(&places) {
                        let t = t.map(|k| ids[k]);
                        faces.push(t);
                        if let Some(c) = &colors {
                            has_face_colors = true;
                            face_colors.push(c.get(&row));
                        } else if has_corner_colors {
                            has_face_colors = true;
                            let sum = t.map(|v| corner_colors[v as usize].map(u32::from));
                            face_colors.push(
                                [0, 1, 2].map(|k| ((sum[0][k] + sum[1][k] + sum[2][k]) / 3) as u8),
                            );
                        } else {
                            face_colors.push(super::PLAIN);
                        }
                    }
                }
            }
            _ => {
                if element.count > 0 {
                    unread.push(format!("{} '{}'", element.count, element.name));
                }
                for i in 0..element.count {
                    stop::check();
                    // Elements of no size would go on for as long as the file says.
                    if element.properties.is_empty() {
                        break;
                    }
                    numbers
                        .row(element, &mut row, None, &mut list)
                        .ok_or_else(|| cut_off(i))?;
                }
            }
        }
    }

    if intensities.len() == collector.points.len()
        && !intensities.is_empty()
        && intensities.iter().any(|v| v.is_finite())
    {
        collector.colors = greys(&intensities);
        collector.colored = true;
        notes.push("the points have no colours: how strongly each sent the scanner's light back is shown as grey".into());
    }
    if collector.skipped > 0 {
        notes.push(format!(
            "{} points without a place were left out",
            collector.skipped
        ));
    }
    if lost_faces > 0 {
        notes.push(format!(
            "{lost_faces} faces with fewer than three corners that have a place were left out"
        ));
    }
    if !unread.is_empty() {
        notes.push(format!("not read: {}", unread.join(", ")));
    }
    if header.textures {
        notes.push("the surface's colours are in a picture file, which is not read".into());
    }
    let measured = collector.measured;
    let mesh = (!faces.is_empty())
        .then(|| {
            let colors = if has_face_colors {
                face_colors
            } else {
                Vec::new()
            };
            surface_of(&corners, faces, colors)
        })
        .transpose()?;
    Ok(ScanFile {
        format: "PLY",
        cloud: collector.cloud()?,
        mesh,
        stations: Vec::new(),
        measured,
        notes,
    })
}

/// The surface, with only the corners its faces use.
fn surface_of(
    corners: &[Option<DVec3>],
    mut faces: Vec<[u32; 3]>,
    colors: Vec<[u8; 3]>,
) -> Result<Mesh> {
    let mut new = vec![u32::MAX; corners.len()];
    let mut vertices = Vec::new();
    for v in faces.iter_mut().flatten() {
        let old = *v as usize;
        if new[old] == u32::MAX {
            new[old] = vertices.len() as u32;
            vertices.push(corners[old].unwrap_or_default());
        }
        *v = new[old];
    }
    let mesh = Mesh::new(vertices, faces)?;
    if colors.is_empty() {
        Ok(mesh)
    } else {
        mesh.with_face_colors(colors)
    }
}
