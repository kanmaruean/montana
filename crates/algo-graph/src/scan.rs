//! Scan operators: read a laser scan or a photo reconstruction, give it its true size, stand it
//! upright, take a part of it, cut it and draw it straight on. The work is done by
//! `algo_core::scan`.
//!
//! A scan travels as a `cloud` (points), or as a mesh when its file holds a surface; every node
//! here takes both, and what moves or scales them takes several things at once and treats them
//! alike, so a cloud and its mesh stay together.

use std::collections::BTreeMap;
use std::sync::Arc;

use algo_core::drawing::{Drawing, Fill, Image, Layer, Linetype, Path, Picture, Shape, ViewFrame};
use algo_core::import::file_bytes;
use algo_core::plane::{Plane, RigidMove};
use algo_core::scan::{self, LevelSpec, PictureSpec, PointCloud, ReadSpec, ScanFile, SliceSpec};
use algo_core::{CoreError, DataTree, Mesh, Polyline, Value, ValueType};
use glam::{DVec2, DVec3};
use serde_json::json;

use crate::drawing::{bad, flag, number};
use crate::finish::{per_branch, per_branch_with};
use crate::import::{Cache, file_text, scale_of};
use crate::nodes::single_item;
use crate::registry::{NodeMeta, NodeOp, ParamAccess, PortSpec, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

const SCAN: &str = "The scan: `cloud` or `mesh` of `import_scan`, or both with `merge_lists`";

static SCANS: Cache<ScanFile> = Cache::new();

fn scan_port() -> PortSpec {
    port("scan", ValueType::Any, ParamAccess::List, None, SCAN)
}

/// The clouds and meshes of a scan.
fn parts(items: &[Value]) -> Result<(Vec<&PointCloud>, Vec<&Mesh>), CoreError> {
    let (mut clouds, mut meshes) = (Vec::new(), Vec::new());
    for item in items {
        match item {
            Value::Cloud(c) => clouds.push(c),
            Value::Mesh(m) => meshes.push(m),
            other => {
                return Err(bad(format!(
                    "a scan is a cloud or a mesh, got a {}",
                    other.value_type()
                )));
            }
        }
    }
    if clouds.iter().all(|c| c.is_empty()) && meshes.iter().all(|m| m.faces().is_empty()) {
        return Err(bad("nothing is wired to `scan`, or it is empty"));
    }
    Ok((clouds, meshes))
}

/// All points of the clouds; without clouds, the corners of the meshes.
fn all_points(items: &[Value]) -> Result<PointCloud, CoreError> {
    let (clouds, meshes) = parts(items)?;
    if clouds.iter().any(|c| !c.is_empty()) {
        return PointCloud::merged(&clouds);
    }
    PointCloud::new(
        meshes.iter().flat_map(|m| m.vertices()).copied().collect(),
        None,
    )
}

/// A length with as many digits as say something at its size.
fn length(v: f64) -> String {
    let digits = (3 - v.abs().max(1e-9).log10().floor() as i32).clamp(0, 9) as usize;
    let text = format!("{v:.digits$}");
    if text.contains('.') {
        text.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        text
    }
}

fn count(n: usize) -> String {
    let digits = n.to_string();
    let mut out = String::new();
    for (i, c) in digits.chars().enumerate() {
        if i > 0 && (digits.len() - i).is_multiple_of(3) {
            out.push(',');
        }
        out.push(c);
    }
    out
}

pub(crate) struct ImportScanNode;
impl NodeOp for ImportScanNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "import_scan".into(),
            category: "import".into(),
            description: "Read a 3D scan of something real as a point cloud: PLY (what COLMAP, MeshLab, CloudCompare and most photo and hand-held scanning programs write; text or binary, points or a surface, with colours) or E57 (what laser scanners' programs exchange; every scan in the file, put where its scanner stood). E57 is in metres and comes in as millimetres. PLY has no unit: coordinates are taken as millimetres, so set `scale` (1000 for a file in metres), or leave it at 1 for a photo reconstruction, which has no true size at all, and use `scan_scale`. Then `scan_level` stands it upright, `scan_section` cuts plans and sections to draw over, and `scan_picture` shows a floor or wall straight on. For a big scan set `thin`: 5 keeps one point for every 5 mm, which a plan needs no more than. Give the file with `--file NODE.file=room.e57` on `montana eval`, `validate`, `render` or `preview`, the MCP `files` argument, or the Open file button in the preview.".into(),
            inputs: vec![
                port("file", ValueType::Text, ParamAccess::Item, Some(json!("")), "The PLY or E57 file's contents (as `--file` gives it)"),
                port("scale", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Multiplies every coordinate: 1000 for a PLY file in metres. E57 files are converted from metres before this, so they need none"),
                port("thin", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Keep one point for each cube of this size in mm (after `scale`); 0 keeps them all, up to 30 million. A surface is never thinned"),
            ],
            outputs: vec![
                out_port("cloud", ValueType::Cloud, "The points, with their colours; of a file with a surface, its corners"),
                out_port("mesh", ValueType::Mesh, "The surface, when the file has one (such as COLMAP's `meshed-poisson.ply`)"),
                out_port("stations", ValueType::Point, "Where the scanner stood for each scan of an E57 file that says so"),
                out_port("report", ValueType::Text, "What was read: points, size, scans, and anything left out"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(
            inputs,
            &["file", "scale", "thin"],
            &[],
            &["cloud", "mesh", "stations", "report"],
            |b, _| {
                let text = file_text(single_item(b[0], "file")?)?;
                let spec = ReadSpec {
                    scale: scale_of(single_item(b[1], "scale")?)?,
                    thin: number(b[2], "thin")?,
                };
                let file =
                    SCANS.get_or(text, &format!("{:e}|{:e}", spec.scale, spec.thin), || {
                        scan::read_scan(&file_bytes(text)?, spec)
                    })?;
                let mut lines = vec![format!(
                    "{}: {} points",
                    file.format,
                    count(file.measured as usize)
                )];
                if file.cloud.len() as u64 != file.measured {
                    lines[0] += &format!(", thinned to {}", count(file.cloud.len()));
                }
                if let Some(m) = &file.mesh {
                    lines[0] += &format!(", and a surface of {} triangles", count(m.faces().len()));
                }
                if let Some(b) = file.cloud.bbox() {
                    let [x, y, z] = b.size();
                    let far = b.center().iter().fold(0.0f64, |m, c| m.max(c.abs()));
                    let size = x.max(y).max(z);
                    lines.push(format!(
                        "{} x {} x {} across",
                        length(x),
                        length(y),
                        length(z)
                    ));
                    if file.format == "PLY" && spec.scale == 1.0 && size < 500.0 {
                        lines.push("PLY files don't say what they are measured in: if this one is in metres, set `scale` to 1000; if it was made from photos, use `scan_scale`".into());
                    }
                    if far > 1e6 && far > 20.0 * size {
                        lines.push(format!("the scan lies {} km from the origin, as in survey coordinates; `scan_level` brings it to the origin, which keeps drawings and exports precise", length(far * 1e-6)));
                    }
                }
                lines.extend(file.notes.iter().cloned());
                Ok(vec![
                    vec![Value::Cloud(file.cloud.clone())],
                    file.mesh.iter().cloned().map(Value::Mesh).collect(),
                    file.stations.iter().copied().map(Value::Point).collect(),
                    vec![Value::Text(lines.join("\n"))],
                ])
            },
        )
    }
}

/// Anything with a size made `k` times as big, about the origin.
fn scaled(v: &Value, k: f64) -> Result<Value, CoreError> {
    let factor = DVec3::splat(k);
    Ok(match v {
        Value::Cloud(c) => Value::Cloud(c.map(|p| p * k)?),
        Value::Mesh(m) => Value::Mesh(m.scale_about(DVec3::ZERO, factor)?),
        Value::Curve(c) => Value::Curve(c.scale_about(DVec3::ZERO, factor)?),
        Value::Point(p) => Value::Point(*p * k),
        Value::Plane(p) => Value::Plane(Plane::new(p.origin() * k, p.normal(), Some(p.x_axis()))?),
        other => {
            return Err(bad(format!(
                "`scan` takes clouds, meshes, curves, points and planes, got a {}",
                other.value_type()
            )));
        }
    })
}

pub(crate) struct ScanScaleNode;
impl NodeOp for ScanScaleNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "scan_scale".into(),
            category: "scan".into(),
            description: "Give a scan its true size from a distance you know: the width of a door, a wall, two marks on the floor. Say where it is in the scan (`from`, `to`) and how long it really is (`distance`), and everything wired to `scan` is made that much bigger or smaller about the origin. Photo reconstructions, as from COLMAP, always need this. Several distances (lists of the same length) give the size that fits them best, and `report` says how far each is off, which shows a wrong one. With `fit_radius` a distance is measured square between the two surfaces around `from` and `to`, such as two facing walls: that evens out the scan's noise and doesn't depend on hitting an exact spot, so it is the more precise way; pick places about opposite each other. To check a laser scan's size, look at `factor`: it should be close to 1. In `montana preview`, turn on Read points and click the scan to get a place's coordinates.".into(),
            inputs: vec![
                port("scan", ValueType::Any, ParamAccess::List, None, "What to scale: `cloud` or `mesh` of `import_scan`, and points, curves or planes that belong to it, in one list (use `merge_lists` to join wires)"),
                port("from", ValueType::Point, ParamAccess::List, None, "Where the known distance begins, in the scan's coordinates; one for each distance"),
                port("to", ValueType::Point, ParamAccess::List, None, "Where it ends; one for each distance"),
                port("distance", ValueType::Number, ParamAccess::List, None, "How long it really is, in mm; one for each pair of places"),
                port("fit_radius", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "0 measures from point to point. More measures square between the flat surfaces found within this radius of `from` and `to`, in the scan's units before scaling: a hand's width or more, with nothing else in it"),
            ],
            outputs: vec![
                out_port("scan", ValueType::Any, "Everything from `scan` at its true size, in the same order"),
                out_port("factor", ValueType::Number, "What it was multiplied by"),
                out_port("report", ValueType::Text, "Each distance as measured after scaling, and how far it is off"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = ["scan", "from", "to", "distance", "fit_radius"];
        per_branch(
            inputs,
            &ports,
            &[],
            &["scan", "factor", "report"],
            |b, _| {
                let places = |items: &[Value]| {
                    items
                        .iter()
                        .map(Value::as_point)
                        .collect::<Result<Vec<DVec3>, _>>()
                };
                let (from, to) = (places(b[1])?, places(b[2])?);
                let real: Vec<f64> = b[3]
                    .iter()
                    .map(Value::as_number)
                    .collect::<Result<_, _>>()?;
                if from.is_empty() || from.len() != to.len() || from.len() != real.len() {
                    return Err(bad(format!(
                        "`from`, `to` and `distance` need as many items each, got {}, {} and {}",
                        from.len(),
                        to.len(),
                        real.len()
                    )));
                }
                let radius = number(b[4], "fit_radius")?;
                let scan: Vec<Value> = b[0]
                    .iter()
                    .filter(|v| matches!(v, Value::Cloud(_) | Value::Mesh(_)))
                    .cloned()
                    .collect();
                let points = if radius > 0.0 {
                    all_points(&scan)?
                } else {
                    PointCloud::new(Vec::new(), None)?
                };
                let places: Vec<scan::Measured> = from
                    .iter()
                    .zip(&to)
                    .map(|(&a, &z)| scan::measure(points.points(), a, z, radius))
                    .collect::<Result<_, CoreError>>()?;
                let measured: Vec<f64> = places.iter().map(|m| m.distance).collect();
                let factor = scan::true_scale(&measured, &real)?;
                let mut lines = vec![format!("made {} times as big", length(factor))];
                for (i, (m, r)) in measured.iter().zip(&real).enumerate() {
                    let now = m * factor;
                    let off = now - r;
                    lines.push(if real.len() == 1 {
                        format!("{} in the scan is {} mm", length(*m), length(*r))
                    } else {
                        format!(
                            "distance {}: {now:.1} mm, should be {} ({off:+.1} mm, {:+.2}%)",
                            i + 1,
                            length(*r),
                            100.0 * off / r
                        )
                    });
                    if places[i].aside > radius.max(0.1 * m) {
                        lines.push(format!(
                            "the places of distance {} are {:.0} mm out of line with each other; opposite each other they measure more closely",
                            i + 1,
                            places[i].aside * factor
                        ));
                    }
                }
                Ok(vec![
                    b[0].iter()
                        .map(|v| scaled(v, factor))
                        .collect::<Result<_, _>>()?,
                    vec![Value::Number(factor)],
                    vec![Value::Text(lines.join("\n"))],
                ])
            },
        )
    }
}

pub(crate) struct ScanLevelNode;
impl NodeOp for ScanLevelNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "scan_level".into(),
            category: "scan".into(),
            description: "Stand a scan upright, ready for plans: the floor level at height 0, the walls along x and y, the middle of the scan at the origin. The floor is found by itself as the lowest big level surface; a photo reconstruction lies any way round, so say roughly which way is up in `up` (from COLMAP often [0, -1, 0], as its first picture decides), or give three places on the floor. A laser scanner levels itself, and real floors slope: set `tilt` to false for its scans, and the floor only gives the height. Everything wired to `scan` moves together. `report` says what was found; check it, and look at the result, before drawing over it.".into(),
            inputs: vec![
                port("scan", ValueType::Any, ParamAccess::List, None, "What to move: `cloud` or `mesh` of a scan, and points, curves or planes that belong to it, in one list (use `merge_lists` to join wires)"),
                port("up", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Roughly up in the scan's own coordinates; up to 30 degrees off is fine. With `tilt` off it is taken as exact"),
                optional_port("floor_points", ValueType::Point, ParamAccess::List, "Three or more places on the floor, not on one line, in the scan's coordinates; without them it is looked for"),
                port("tilt", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Turn the floor level. Off for a scan that is upright already"),
                port("turn", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Turn the walls along x and y, the shorter way round"),
                port("add_turn_deg", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Turn it by this as well, counterclockwise seen from above: 90 to stand a plan the other way"),
                port("to_origin", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Put the floor at z = 0 and the middle of the scan at x = y = 0. Off turns it in place, about the floor under its middle"),
            ],
            outputs: vec![
                out_port("scan", ValueType::Any, "Everything from `scan`, moved, in the same order"),
                out_port("plane", ValueType::Plane, "The floor in the scan's old coordinates, with x along the walls: `orient` from it to XY moves other things the same way"),
                out_port("report", ValueType::Text, "How far the scan was tilted and turned, and how flat the floor is"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = ["scan", "up", "tilt", "turn", "add_turn_deg", "to_origin"];
        per_branch(
            inputs,
            &ports,
            &["floor_points"],
            &["scan", "plane", "report"],
            |b, floor| {
                let scan: Vec<Value> = b[0]
                    .iter()
                    .filter(|v| matches!(v, Value::Cloud(_) | Value::Mesh(_)))
                    .cloned()
                    .collect();
                let spec = LevelSpec {
                    up: single_item(b[1], "up")?.as_vector()?,
                    floor: floor
                        .iter()
                        .map(Value::as_point)
                        .collect::<Result<_, _>>()?,
                    tilt: flag(b[2], "tilt")?,
                    turn: flag(b[3], "turn")?,
                    add_turn_deg: number(b[4], "add_turn_deg")?,
                };
                let level = scan::find_level(all_points(&scan)?.points(), &spec)?;
                let to = if flag(b[5], "to_origin")? {
                    DVec3::ZERO
                } else {
                    level.plane.origin()
                };
                let to = Plane::new(to, DVec3::Z, Some(DVec3::X))?;
                let onto = RigidMove::between(&level.plane, &to);
                let mut lines = Vec::new();
                lines.push(if spec.tilt {
                    format!(
                        "it was {:.2} degrees from level, seen from `up`",
                        level.tilt_deg
                    )
                } else {
                    "not tilted".into()
                });
                if level.floor_points > 0 {
                    lines.push(format!(
                        "the floor's {} points lie within {} of its plane (root mean square)",
                        count(level.floor_points),
                        length(level.floor_off)
                    ));
                }
                if let Some(t) = level.turn_deg {
                    lines.push(format!(
                        "the walls were {:.2} degrees from x and y",
                        t.abs()
                    ));
                }
                lines.extend(level.notes);
                Ok(vec![
                    b[0].iter()
                        .map(|v| onto.value(v))
                        .collect::<Result<_, _>>()?,
                    vec![Value::Plane(level.plane)],
                    vec![Value::Text(lines.join("\n"))],
                ])
            },
        )
    }
}

pub(crate) struct ScanCropNode;
impl NodeOp for ScanCropNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "scan_crop".into(),
            category: "scan".into(),
            description: "Take the part of a scan inside a box, such as one room, or everything outside it, to take something away; or only thin a scan out. Of a surface, triangles with all three corners inside stay.".into(),
            inputs: vec![
                scan_port(),
                optional_port("corner_a", ValueType::Point, ParamAccess::Item, "One corner of the box; without both corners nothing is cut off"),
                optional_port("corner_b", ValueType::Point, ParamAccess::Item, "The corner opposite"),
                port("outside", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Keep what is outside the box instead"),
                port("thin", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Keep one point for each cube of this size in mm; 0 keeps them all. Surfaces are not thinned"),
            ],
            outputs: vec![
                out_port("scan", ValueType::Any, "What is left, in the same order"),
                out_port("points", ValueType::Int, "How many points are left"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch_with(
            inputs,
            &["scan", "outside", "thin"],
            &["corner_a", "corner_b"],
            &["scan", "points"],
            |b, corners| {
                parts(b[0])?;
                let outside = flag(b[1], "outside")?;
                let thin = number(b[2], "thin")?;
                if !thin.is_finite() || thin < 0.0 {
                    return Err(bad(format!("thin must be 0 or more, got {thin}")));
                }
                let space = match corners {
                    [[], []] if outside => {
                        return Err(bad("`outside` needs a box: give `corner_a` and `corner_b`"));
                    }
                    [[], []] => None,
                    [a, z] if !a.is_empty() && !z.is_empty() => {
                        let (a, z) = (
                            single_item(a, "corner_a")?.as_point()?,
                            single_item(z, "corner_b")?.as_point()?,
                        );
                        Some((a.min(z), a.max(z)))
                    }
                    _ => return Err(bad("a box needs both `corner_a` and `corner_b`")),
                };
                let keep = |p: DVec3| {
                    space.is_none_or(|(lo, hi)| (p.cmpge(lo).all() && p.cmple(hi).all()) != outside)
                };
                let mut left = 0;
                let mut out = Vec::new();
                for item in b[0] {
                    match item {
                        Value::Cloud(c) => {
                            let part = c.filter(keep);
                            let part = if thin > 0.0 { part.thinned(thin) } else { part };
                            left += part.len();
                            out.push(Value::Cloud(part));
                        }
                        Value::Mesh(m) => out.push(Value::Mesh(mesh_part(m, keep)?)),
                        other => out.push(other.clone()),
                    }
                }
                Ok(vec![out, vec![Value::Int(left as i64)]])
            },
        )
    }
}

/// The triangles with all corners where `keep` says yes.
fn mesh_part(m: &Mesh, keep: impl Fn(DVec3) -> bool) -> Result<Mesh, CoreError> {
    let kept: Vec<bool> = m.vertices().iter().map(|&p| keep(p)).collect();
    let stays: Vec<bool> = m
        .faces()
        .iter()
        .map(|f| f.iter().all(|&i| kept[i as usize]))
        .collect();
    let mut new = vec![u32::MAX; kept.len()];
    let mut vertices = Vec::new();
    let mut faces = Vec::new();
    for (f, _) in m.faces().iter().zip(&stays).filter(|(_, s)| **s) {
        faces.push(f.map(|i| {
            let place = &mut new[i as usize];
            if *place == u32::MAX {
                *place = vertices.len() as u32;
                vertices.push(m.vertices()[i as usize]);
            }
            *place
        }));
    }
    let out = Mesh::new(vertices, faces)?;
    match m.face_colors() {
        Some(c) => out.with_face_colors(
            c.iter()
                .zip(&stays)
                .filter(|(_, s)| **s)
                .map(|(c, _)| *c)
                .collect(),
        ),
        None => Ok(out),
    }
}

pub(crate) struct ScanSectionNode;
impl NodeOp for ScanSectionNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "scan_section".into(),
            category: "scan".into(),
            description: "Cut a scan with a plane, to draw over: a plan or section with the points of a thin slice as grey marks, and the straight lines they lie on as real lines that end in shared corners, which CAD programs can snap to. `origin` and `direction` work as in `drawing_section`: the default looks down from 1200 above the floor, `[0, 1, 0]` looks at a section from the front. Drawing coordinates are the scan's own (a plan keeps x and y), so `drawing_sheet` with `arrange: \"overlay\"` lays your own drawing over it, or `scan_picture` under it. Lines are drawn only where the scan has points: a wall behind a cupboard stays open, and furniture gives lines too. They follow the wall as it was measured, plaster and all; they are not cleaned up to right angles or round sizes. For curves and terrain use the marks, or `section_curves` on a scan's `mesh`.".into(),
            inputs: vec![
                scan_port(),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 1200.0])), "Any point on the cutting plane"),
                port("direction", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, -1.0])), "The direction you look in, square to the plane"),
                port("thickness", ValueType::Number, ParamAccess::Item, Some(json!(20.0)), "How thick a slice of points to take, in mm, half on each side of the plane. More for a sparse scan; a slice that is too thick blurs anything that isn't upright. A surface is cut exactly"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(10.0)), "How far points may lie from a line, in mm: 5 to 10 for a laser scan, 15 to 40 for photo and hand-held scans, whose points are noisier"),
                port("gap", ValueType::Number, ParamAccess::Item, Some(json!(150.0)), "The longest stretch without points that a line goes on across, and how far lines are drawn out to meet at a corner, in mm. Keep it narrower than a door"),
                port("min_length", ValueType::Number, ParamAccess::Item, Some(json!(100.0)), "Leave out lines shorter than this, in mm"),
                port("dot", ValueType::Number, ParamAccess::Item, Some(json!(5.0)), "Size of the marks where the scan has points, in mm"),
                port("layer_prefix", ValueType::Text, ParamAccess::Item, Some(json!("SCAN")), "Put before the layer names: `SCAN` gives `SCAN-POINTS` and `SCAN-LINES`"),
            ],
            outputs: vec![
                out_port("drawing", ValueType::Drawing, "Marks and lines, at real size; export it with `--out plan.dxf`, or go on with it on a `drawing_sheet`"),
                out_port("lines", ValueType::Curve, "The lines, in space on the cutting plane"),
                out_port("slice", ValueType::Cloud, "The points of the slice"),
                out_port("report", ValueType::Text, "How many points and lines there are, how far the points lie from the lines, and how much of the slice has a line"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = [
            "scan",
            "origin",
            "direction",
            "thickness",
            "tolerance",
            "gap",
            "min_length",
            "dot",
            "layer_prefix",
        ];
        per_branch(
            inputs,
            &ports,
            &[],
            &["drawing", "lines", "slice", "report"],
            |b, _| {
                let (clouds, meshes) = parts(b[0])?;
                // A surface is cut exactly, without the thickness blur of its vertex cloud.
                let clouds = if meshes.iter().any(|m| !m.faces().is_empty()) {
                    Vec::new()
                } else {
                    clouds
                };
                let frame = ViewFrame::looking(single_item(b[2], "direction")?.as_vector()?)?;
                let spec = SliceSpec {
                    origin: single_item(b[1], "origin")?.as_point()?,
                    frame,
                    thickness: number(b[3], "thickness")?,
                    tolerance: number(b[4], "tolerance")?,
                    gap: number(b[5], "gap")?,
                    min_length: number(b[6], "min_length")?,
                    dot: number(b[7], "dot")?,
                };
                let cut = scan::slice(&clouds, &meshes, &spec)?;
                if cut.cloud.is_empty() {
                    return Err(bad(format!(
                        "the plane through ({}, {}, {}) meets no points of the scan; it lies {}",
                        spec.origin.x,
                        spec.origin.y,
                        spec.origin.z,
                        extent(b[0], &frame)?
                    )));
                }
                let prefix = single_item(b[8], "layer_prefix")?.as_text()?.trim();
                let layer = |name: &str| {
                    if prefix.is_empty() {
                        name.to_string()
                    } else {
                        format!("{prefix}-{name}")
                    }
                };
                let mut drawing = Drawing {
                    frame: Some(frame),
                    ..Drawing::default()
                };
                let marks = drawing.layer(Layer::new(layer("POINTS"), 8, Linetype::Continuous, 0));
                let lines = drawing.layer(Layer::new(layer("LINES"), 1, Linetype::Continuous, 25));
                for region in cut.marks {
                    let path = |l: Vec<DVec2>| Path {
                        vertices: l.into_iter().map(|p| (p, 0.0)).collect(),
                        closed: true,
                    };
                    drawing.push(
                        marks,
                        Shape::Fill(Fill::solid(region.into_iter().map(path).collect())),
                    );
                }
                for [a, z] in &cut.lines {
                    drawing.push(lines, Shape::Line(*a, *z));
                }
                let total: f64 = cut.lines.iter().map(|[a, z]| a.distance(*z)).sum();
                let mut report = vec![format!(
                    "{} points in the slice, {} lines, {} mm in all",
                    count(cut.cloud.len()),
                    cut.lines.len(),
                    length(total)
                )];
                if !cut.lines.is_empty() {
                    report.push(format!(
                    "the points lie {} mm from their lines (root mean square), and {:.0}% of the slice lies along a line",
                    length(cut.off),
                    100.0 * cut.on_lines
                ));
                }
                if cut.on_lines < 0.4 {
                    report.push("much of the slice has no line; a noisy scan needs more `tolerance`, a sparse one more `thickness` and `gap`".into());
                }
                if cut.dot > spec.dot {
                    report.push(format!(
                        "the marks were made {} mm wide, as there would have been too many at {}",
                        length(cut.dot),
                        length(spec.dot)
                    ));
                }
                let height = spec.origin.dot(frame.eye);
                let place = |p: DVec2| frame.right * p.x + frame.up * p.y + frame.eye * height;
                Ok(vec![
                    vec![Value::Drawing(drawing)],
                    cut.lines
                        .iter()
                        .map(|l| Ok(Value::Curve(Polyline::new(l.map(place).to_vec(), false)?)))
                        .collect::<Result<_, CoreError>>()?,
                    vec![Value::Cloud(cut.cloud)],
                    vec![Value::Text(report.join("\n"))],
                ])
            },
        )
    }
}

/// How far a scan reaches along the way a view looks, for saying where a plane should be.
fn extent(items: &[Value], frame: &ViewFrame) -> Result<String, CoreError> {
    let along = all_points(items)?
        .points()
        .iter()
        .map(|p| p.dot(frame.eye))
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), h| {
            (a.min(h), b.max(h))
        });
    let eye = frame.eye;
    let axis = [(eye.x, "x"), (eye.y, "y"), (eye.z, "z")]
        .into_iter()
        .find(|(c, _)| c.abs() > 1.0 - 1e-9);
    Ok(match axis {
        Some((c, name)) if c > 0.0 => format!(
            "between {name} = {} and {}",
            length(along.0),
            length(along.1)
        ),
        Some((_, name)) => format!(
            "between {name} = {} and {}",
            length(-along.1),
            length(-along.0)
        ),
        None => format!(
            "{} to {} from the origin along that direction",
            length(-along.1),
            length(-along.0)
        ),
    })
}

pub(crate) struct ScanPictureNode;
impl NodeOp for ScanPictureNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "scan_picture".into(),
            category: "scan".into(),
            description: "A picture of a scan seen straight on, at true size on a drawing: a floor from above, a wall from the front, to trace sockets, tiles, stairs or cracks from. Without perspective, so it can be measured. `origin` and `depth` cut away what is in front and behind: the default looks down and shows everything, and an `origin` 1200 above the floor takes the ceiling off. Lay lines over it with `drawing_sheet` and `arrange: \"overlay\"`: `scan_section`'s lie in the same place. A scan without colours is shaded by how near things are. As with `drawing_image`, SVG, PDF and PNG hold the picture itself, and `--out plan.dxf` writes a PNG file next to the DXF: keep the two together.".into(),
            inputs: vec![
                scan_port(),
                optional_port("origin", ValueType::Point, ParamAccess::Item, "Show only what lies behind the plane through this point; without it, everything"),
                port("direction", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, -1.0])), "The direction you look in: `[0, 0, -1]` for a plan, `[0, 1, 0]` for a wall seen from the front"),
                port("depth", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "How far behind `origin` to show, in mm; 0 shows everything"),
                port("pixel_mm", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Size of a pixel at real size; 0 picks one that suits how close the points are"),
                port("path", ValueType::Text, ParamAccess::Item, Some(json!("")), "What a DXF calls the picture file, such as `floor.png`. Empty makes up a name from the contents"),
                port("layer", ValueType::Text, ParamAccess::Item, Some(json!("SCAN-PICTURE")), "Layer it goes on"),
            ],
            outputs: vec![
                out_port("drawing", ValueType::Drawing, "The picture, where the scan is"),
                out_port("pixel_mm", ValueType::Number, "The size of its pixels"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = ["scan", "direction", "depth", "pixel_mm", "path", "layer"];
        per_branch(
            inputs,
            &ports,
            &["origin"],
            &["drawing", "pixel_mm"],
            |b, origin| {
                let (clouds, meshes) = parts(b[0])?;
                let frame = ViewFrame::looking(single_item(b[1], "direction")?.as_vector()?)?;
                let origin = match origin {
                    [] => None,
                    o => Some(single_item(o, "origin")?.as_point()?),
                };
                let pixel = number(b[3], "pixel_mm")?;
                // A surface shows its own colours, without the holes of a cloud.
                let cloud = if meshes.iter().any(|m| !m.faces().is_empty()) {
                    scan::surface_points(&meshes, pixel)?
                } else {
                    PointCloud::merged(&clouds)?
                };
                let shown = scan::picture(
                    &cloud,
                    &PictureSpec {
                        frame,
                        origin,
                        depth: number(b[2], "depth")?,
                        pixel,
                    },
                )?;
                let image = Image::read(single_item(b[4], "path")?.as_text()?, shown.png)?;
                let mut d = Drawing {
                    frame: Some(frame),
                    ..Drawing::default()
                };
                let layer = d.layer(Layer::new(
                    single_item(b[5], "layer")?.as_text()?,
                    7,
                    Linetype::Continuous,
                    0,
                ));
                d.push(
                    layer,
                    Shape::Image(Picture {
                        image: Arc::new(image),
                        at: shown.at,
                        across: DVec2::new(shown.size.x, 0.0),
                        up: DVec2::new(0.0, shown.size.y),
                        window: None,
                        look: None,
                        fade: 0,
                    }),
                );
                Ok(vec![
                    vec![Value::Drawing(d)],
                    vec![Value::Number(shown.pixel)],
                ])
            },
        )
    }
}

#[cfg(test)]
mod tests;
