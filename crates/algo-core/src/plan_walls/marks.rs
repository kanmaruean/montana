//! What was found, drawn to lie over the plan: walls and openings with their names, numbers where
//! something is unsure, and the lines left over.

use glam::DVec2;

use super::{Doubt, PlanOpening, PlanWall};
use crate::drawing::{Align, Drawing, Fill, Layer, Linetype, Path, Shape, VAlign};

/// Heights of names and numbers on paper, in mm.
const NAME: f64 = 1.8;
const NUMBER: f64 = 2.5;
/// From the wall's face to the middle of a name.
const OFF_WALL: f64 = 1.6;

fn ring(points: &[DVec2]) -> Path {
    Path {
        vertices: points.iter().map(|p| (*p, 0.0)).collect(),
        closed: true,
    }
}

pub(super) fn draw(
    walls: &[PlanWall],
    openings: &[PlanOpening],
    doubts: &[Doubt],
    left: &[[DVec2; 2]],
    outlines: &[Vec<DVec2>],
) -> Drawing {
    let mut out = Drawing::default();
    let mut layer = |name: &str, color: u8, weight: u16| {
        out.layer(Layer::new(
            format!("FOUND-{name}"),
            color,
            Linetype::Continuous,
            weight,
        ))
    };
    let fill = layer("WALLS", 3, 35);
    let doors = layer("DOORS", 5, 35);
    let windows = layer("WINDOWS", 4, 35);
    let gaps = layer("OPENINGS", 6, 35);
    let names = layer("NAMES", 3, 18);
    let rest = layer("LEFT-OVER", 30, 35);
    let unsure = layer("UNSURE", 1, 50);
    for o in outlines {
        out.push(fill, Shape::Fill(Fill::lines(vec![ring(o)], 60.0)));
        out.push(fill, Shape::Path(ring(o)));
    }
    // Names stay near what they name at the scale the whole plan needs.
    let plot = out.resolved_scale().max(50.0);
    out.plot_scale = plot;
    let text = |at: DVec2, height: f64, text: &str, along: DVec2| {
        let way = if along.x < -1e-9 || along.x.abs() <= 1e-9 && along.y < 0.0 {
            -along
        } else {
            along
        };
        Shape::Text {
            at,
            height,
            text: text.to_string(),
            angle: way.to_angle(),
            align: Align::Center,
            valign: VAlign::Middle,
        }
    };
    for w in walls {
        let k = w.line.len() / 2;
        let (a, b) = (w.line[k - 1], w.line[k]);
        let along = (b - a).normalize_or(DVec2::X);
        out.push(
            names,
            text(
                a.midpoint(b) + along.perp() * (0.5 * w.thickness + OFF_WALL * plot),
                NAME,
                &w.name,
                along,
            ),
        );
    }
    for o in openings {
        let w = &walls[o.wall];
        let along = (w.line[w.line.len() - 1] - w.line[0]).normalize_or(DVec2::X);
        let (left_way, half, t) = (along.perp(), 0.5 * o.width, 0.5 * w.thickness);
        let corner = |x: f64, y: f64| o.at + along * x + left_way * y;
        let on = match o.kind {
            k if k.starts_with("door") => doors,
            k if k.starts_with("window") => windows,
            _ => gaps,
        };
        out.push(
            on,
            Shape::Path(ring(&[
                corner(-half, -t),
                corner(half, -t),
                corner(half, t),
                corner(-half, t),
            ])),
        );
        let side = if o.opens_left { 1.0 } else { -1.0 };
        let mut leaf = |hinge: f64, size: f64| {
            // From the hinge, at the face the door opens to.
            let h = corner(hinge, side * t);
            let shut = if hinge < 0.0 { along } else { -along };
            let open = left_way * side;
            let (from, to) = if shut.perp_dot(open) > 0.0 {
                (shut, open)
            } else {
                (open, shut)
            };
            let start = from.to_angle();
            out.push(on, Shape::Line(h, h + open * size));
            out.push(
                on,
                Shape::Arc {
                    center: h,
                    radius: size,
                    start,
                    end: start + from.angle_to(to),
                },
            );
        };
        match o.kind {
            // Who pushes the door open sees the hinge on their left.
            "door_left" => leaf(-half * side, o.width),
            "door_right" => leaf(half * side, o.width),
            "door_double" => {
                leaf(-half, half);
                leaf(half, half);
            }
            _ => {}
        }
        if on == windows {
            out.push(on, Shape::Line(corner(-half, 0.0), corner(half, 0.0)));
        }
        out.push(
            on,
            text(
                corner(0.0, -side * (t + OFF_WALL * plot)),
                NAME,
                &o.name,
                along,
            ),
        );
    }
    for l in left {
        out.push(rest, Shape::Line(l[0], l[1]));
    }
    for (i, d) in doubts.iter().enumerate() {
        out.push(
            unsure,
            Shape::Circle {
                center: d.at,
                radius: 2.4 * plot,
            },
        );
        out.push(unsure, text(d.at, NUMBER, &(i + 1).to_string(), DVec2::X));
    }
    out
}
