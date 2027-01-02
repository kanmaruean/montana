//! A picture of a scan seen straight on, at a known size: a floor from above, a wall from the
//! front. Each pixel gets the colour of the nearest point behind it.

use glam::{DVec2, DVec3};

use super::{CellSet, PointCloud, bad, level::main_box};
use crate::drawing::ViewFrame;
use crate::error::{CoreError, Result};
use crate::geometry::Mesh;
use crate::stop;

#[derive(Debug, Clone)]
pub struct PictureSpec {
    pub frame: ViewFrame,
    /// Only what lies behind the plane through this point is shown, or everything.
    pub origin: Option<DVec3>,
    /// How far behind it; 0 shows everything.
    pub depth: f64,
    /// The size of a pixel; 0 picks one that suits how close the points are.
    pub pixel: f64,
}

/// The picture and where it lies in the coordinates of its view.
#[derive(Debug, Clone)]
pub struct ScanPicture {
    /// A PNG file, clear where there are no points.
    pub png: Vec<u8>,
    pub at: DVec2,
    pub size: DVec2,
    pub pixel: f64,
    pub pixels: [usize; 2],
    /// How many points it shows or has behind others.
    pub points: usize,
}

/// Longest side of a picture when its pixels are picked here, and at most.
const USUAL_SIDE: f64 = 2400.0;
const MOST_SIDE: f64 = 12_000.0;
const MOST_PIXELS: usize = 40_000_000;

#[derive(Clone, Copy)]
struct Pixel {
    /// Height towards the viewer.
    height: f32,
    color: [u8; 3],
}

const EMPTY: Pixel = Pixel {
    height: f32::NEG_INFINITY,
    color: [0; 3],
};

/// 1, 2 or 5 times a power of ten, no smaller than `v`.
fn round_up(v: f64) -> f64 {
    let ten = 10f64.powf(v.log10().floor());
    [1.0, 2.0, 5.0, 10.0]
        .into_iter()
        .map(|k| k * ten)
        .find(|&r| r >= v * (1.0 - 1e-9))
        .unwrap_or(v)
}

pub fn picture(cloud: &PointCloud, spec: &PictureSpec) -> Result<ScanPicture> {
    if !spec.depth.is_finite() || spec.depth < 0.0 || !spec.pixel.is_finite() || spec.pixel < 0.0 {
        return Err(bad("depth and pixel_mm must be 0 or more"));
    }
    let shown = match spec.origin {
        None => cloud.clone(),
        Some(o) => cloud.filter(|p| {
            let h = (p - o).dot(spec.frame.eye);
            h <= 0.0 && (spec.depth == 0.0 || h >= -spec.depth)
        }),
    };
    if shown.is_empty() {
        return Err(bad(
            "no points of the scan lie behind the plane, within `depth`; `direction` is the way you look, and what lies on your side of `origin` is cut away",
        ));
    }
    // Stray points far away would make everything else tiny.
    let [[x0, x1], [y0, y1], [z0, z1]] = main_box(
        shown.points(),
        [spec.frame.right, spec.frame.up, spec.frame.eye],
        0.001,
    );
    let rim = 0.02 * (x1 - x0).max(y1 - y0);
    let whole = main_box(
        shown.points(),
        [spec.frame.right, spec.frame.up, spec.frame.eye],
        0.0,
    );
    let lo = DVec2::new((x0 - rim).max(whole[0][0]), (y0 - rim).max(whole[1][0]));
    let hi = DVec2::new((x1 + rim).min(whole[0][1]), (y1 + rim).min(whole[1][1]));
    let side = (hi - lo).max_element();
    if side <= 0.0 {
        return Err(bad("all points shown are in one place"));
    }
    let flat: Vec<DVec3> = shown
        .points()
        .iter()
        .map(|&p| {
            stop::check();
            spec.frame.project(p)
        })
        .collect();
    let pixel = if spec.pixel > 0.0 {
        spec.pixel
    } else {
        fitting_pixel(&flat, side)
    };
    if side / pixel > MOST_SIDE {
        return Err(bad(format!(
            "a picture {side:.0} mm across with pixels of {pixel} mm is too big; use pixel_mm {} or more",
            round_up(side / MOST_SIDE)
        )));
    }
    // Pixels lie on a grid that doesn't depend on the scan, so that pictures of it line up.
    let first = (lo / pixel).floor();
    let count = ((hi / pixel).floor() - first + 1.0).max(DVec2::ONE);
    let (w, h) = (count.x as usize, count.y as usize);
    if w * h > MOST_PIXELS {
        return Err(bad(format!(
            "a picture of {w} by {h} pixels is too big; use a larger pixel_mm"
        )));
    }

    let mut image = vec![EMPTY; w * h];
    let span = (z1 - z0).max(1e-9);
    for (i, p) in flat.iter().enumerate() {
        let at = (p.truncate() / pixel).floor() - first;
        if at.x < 0.0 || at.y < 0.0 || at.x >= count.x || at.y >= count.y {
            continue;
        }
        let place = &mut image[at.y as usize * w + at.x as usize];
        // From the front of the box, so that f32 is fine for scans far from the origin.
        let height = (p.z - z1) as f32;
        if height > place.height {
            // A scan without colours is shaded by how near it is.
            let near = (70.0 + 170.0 * ((p.z - z0) / span).clamp(0.0, 1.0)) as u8;
            *place = Pixel {
                height,
                color: shown.colors().map_or([near; 3], |c| c[i]),
            };
        }
    }
    for _ in 0..2 {
        image = seen_through_cleared(&image, w, h, (12.0 * pixel) as f32);
    }
    for _ in 0..3 {
        image = holes_filled(&image, w, h);
    }

    Ok(ScanPicture {
        png: png_of(&image, w, h)?,
        at: first * pixel,
        size: count * pixel,
        pixel,
        pixels: [w, h],
        points: shown.len(),
    })
}

/// Points all over some surfaces, close enough together for pixels of `pixel`, or, when that is 0,
/// of a usual picture. They have the colours of the triangles.
pub fn surface_points(meshes: &[&Mesh], pixel: f64) -> Result<PointCloud> {
    let corners: Vec<DVec3> = meshes.iter().flat_map(|m| m.vertices()).copied().collect();
    if corners.is_empty() {
        return PointCloud::new(Vec::new(), None);
    }
    let size = main_box(&corners, [DVec3::X, DVec3::Y, DVec3::Z], 0.001).map(|[lo, hi]| hi - lo);
    let side = size.into_iter().fold(0.0, f64::max);
    let mut step = 0.7
        * if pixel > 0.0 {
            pixel
        } else {
            side / USUAL_SIDE
        };
    if !step.is_finite() || step <= 0.0 {
        return Err(bad("the surface has no size"));
    }
    // How many points each side of a triangle is divided by, and how many that makes.
    let parts = |m: &Mesh, f: [u32; 3], step: f64| {
        let [a, b, c] = f.map(|i| m.vertices()[i as usize]);
        (a.distance(b).max(b.distance(c)).max(c.distance(a)) / step)
            .ceil()
            .clamp(1.0, 1e5) as usize
    };
    loop {
        let points: usize = meshes
            .iter()
            .flat_map(|m| m.faces().iter().map(|&f| parts(m, f, step)))
            .map(|n| (n + 1) * (n + 2) / 2)
            .sum();
        if points <= super::MAX_POINTS {
            break;
        }
        step *= 1.4;
        if step > side {
            return Err(bad("the surface has too many triangles for a picture"));
        }
    }
    let colored = meshes.iter().any(|m| m.face_colors().is_some());
    let (mut points, mut colors) = (Vec::new(), Vec::new());
    for m in meshes {
        for (k, &f) in m.faces().iter().enumerate() {
            let n = parts(m, f, step);
            let [a, b, c] = f.map(|i| m.vertices()[i as usize]);
            let (u, v) = ((b - a) / n as f64, (c - a) / n as f64);
            for i in 0..=n {
                points.extend((0..=n - i).map(|j| a + u * i as f64 + v * j as f64));
            }
            colors.resize(points.len(), m.face_colors().map_or(super::PLAIN, |c| c[k]));
        }
    }
    PointCloud::new(points, colored.then_some(colors))
}

/// The smallest pixels most of which have a point where there is a surface.
fn fitting_pixel(flat: &[DVec3], side: f64) -> f64 {
    let step = flat.len().div_ceil(4_000_000).max(1);
    // Taking every other point makes them that much sparser.
    let sparser = (step as f64).sqrt();
    let filled = |size: f64| {
        let cells: CellSet<[i64; 2]> = flat
            .iter()
            .step_by(step)
            .map(|p| {
                stop::check();
                (p.truncate() / size).floor().to_array().map(|v| v as i64)
            })
            .collect();
        cells.len() as f64
    };
    let mut pixel = round_up(side / USUAL_SIDE);
    // Pixels twice as big are a quarter as many when all of them are filled, and holes of a pixel
    // or two are closed later.
    while pixel < side / 100.0 && filled(pixel * sparser) < 1.9 * filled(2.0 * pixel * sparser) {
        pixel = round_up(pixel * 1.01);
    }
    pixel
}

/// The pixels around one, itself left out.
fn around(x: usize, y: usize, w: usize, h: usize) -> impl Iterator<Item = usize> {
    let (xs, ys) = (
        x.saturating_sub(1)..=(x + 1).min(w - 1),
        y.saturating_sub(1)..=(y + 1).min(h - 1),
    );
    ys.flat_map(move |j| xs.clone().map(move |i| (i, j)))
        .filter(move |&p| p != (x, y))
        .map(move |(i, j)| j * w + i)
}

/// Without the points seen through the gaps between nearer ones.
fn seen_through_cleared(image: &[Pixel], w: usize, h: usize, far: f32) -> Vec<Pixel> {
    let mut out = image.to_vec();
    for y in 0..h {
        stop::check();
        for x in 0..w {
            let here = image[y * w + x].height;
            if here.is_finite()
                && around(x, y, w, h)
                    .filter(|&i| image[i].height > here + far)
                    .count()
                    >= 4
            {
                out[y * w + x] = EMPTY;
            }
        }
    }
    out
}

/// Empty pixels with points on most sides get the colour of those around them.
fn holes_filled(image: &[Pixel], w: usize, h: usize) -> Vec<Pixel> {
    let mut out = image.to_vec();
    for y in 0..h {
        stop::check();
        for x in 0..w {
            if image[y * w + x].height.is_finite() {
                continue;
            }
            let (mut n, mut sum, mut height) = (0u32, [0u32; 3], 0.0);
            for p in around(x, y, w, h)
                .map(|i| image[i])
                .filter(|p| p.height.is_finite())
            {
                n += 1;
                height += p.height;
                sum = [0, 1, 2].map(|k| sum[k] + u32::from(p.color[k]));
            }
            if n >= 4 {
                out[y * w + x] = Pixel {
                    height: height / n as f32,
                    color: sum.map(|s| (s / n) as u8),
                };
            }
        }
    }
    out
}

fn png_of(image: &[Pixel], w: usize, h: usize) -> Result<Vec<u8>> {
    let mut rows = Vec::with_capacity(w * h * 4);
    for y in (0..h).rev() {
        for p in &image[y * w..(y + 1) * w] {
            let [r, g, b] = p.color;
            rows.extend(if p.height.is_finite() {
                [r, g, b, 255]
            } else {
                [255, 255, 255, 0]
            });
        }
    }
    let mut file = Vec::new();
    let failed = |e: png::EncodingError| {
        CoreError::InvalidParameter(format!("the picture could not be written: {e}"))
    };
    let mut encoder = png::Encoder::new(&mut file, w as u32, h as u32);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    encoder
        .write_header()
        .and_then(|mut w| w.write_image_data(&rows))
        .map_err(failed)?;
    Ok(file)
}
