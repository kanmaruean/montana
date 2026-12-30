//! Revision clouds: which changes share one, and how they are drawn.

use glam::DVec2;

use super::super::{Align, Layer, Linetype, Path, Shape, VAlign};
use super::things::Rect;

/// From one arc of a cloud to the next, in millimetres on paper.
const ARC: f64 = 5.0;
/// How round the arcs are, as the bulge of a polyline: a bit more than a quarter turn.
const BULGE: f64 = 0.5;
/// Room between a cloud and what it goes round.
const CLEAR: f64 = 1.5;
/// Changes nearer to each other than this share a cloud.
const JOIN: f64 = 6.0;
/// Capital height of the revision in its triangle, and the triangle's side.
const LETTER: f64 = 2.5;
const SIDE: f64 = 8.0;

/// The layer clouds go on.
pub(super) fn layer(name: &str) -> Layer {
    Layer::new(super::super::layer_name(name), 1, Linetype::Continuous, 35)
}

/// Boxes for clouds round the places of all changes, near ones in one.
pub(super) fn joined(places: impl IntoIterator<Item = Rect>, paper: &Rect) -> Vec<Rect> {
    let least = |r: Rect| {
        let more = (DVec2::splat(ARC) - r.size()).max(DVec2::ZERO) / 2.0;
        Rect::new(r.lo - more - CLEAR, r.hi + more + CLEAR)
    };
    let mut open: Vec<Rect> = places.into_iter().filter(|r| r.lo.cmple(r.hi).all()).map(least).collect();
    let mut out: Vec<Rect> = Vec::new();
    while let Some(mut r) = open.pop() {
        // One cloud for two far corners would go round everything between them.
        let one = |a: &Rect, b: &Rect| {
            let both = a.with(b);
            a.common(b).size().min_element() > 0.0 && a.common(b).lo.cmplt(a.common(b).hi).all()
                || a.gap(b) < JOIN && both.area() <= 2.0 * (a.area() + b.area()) + 100.0
        };
        while let Some(k) = open.iter().position(|o| one(&r, o)) {
            r = r.with(&open.swap_remove(k));
            // Bigger than before, it can reach one that is done.
            while let Some(k) = out.iter().position(|o| one(&r, o)) {
                r = r.with(&out.swap_remove(k));
            }
        }
        while let Some(k) = out.iter().position(|o| one(&r, o)) {
            open.push(r.with(&out.swap_remove(k)));
            r = Rect::new(DVec2::INFINITY, DVec2::NEG_INFINITY);
        }
        if r.lo.is_finite() {
            out.push(r);
        }
    }
    let edge = paper.grown(-(0.5 * ARC * BULGE + 0.5));
    let mut out: Vec<Rect> = out.into_iter().map(|r| r.common(&edge)).filter(|r| r.lo.cmplt(r.hi).all()).collect();
    out.sort_by(|a, b| b.hi.y.total_cmp(&a.hi.y).then(a.lo.x.total_cmp(&b.lo.x)));
    out
}

/// A cloud round a box, its arcs bent outwards.
pub(super) fn cloud(r: &Rect) -> Shape {
    let corners = [r.lo, DVec2::new(r.hi.x, r.lo.y), r.hi, DVec2::new(r.lo.x, r.hi.y)];
    let mut vertices = Vec::new();
    for (k, a) in corners.into_iter().enumerate() {
        let b = corners[(k + 1) % 4];
        let n = (a.distance(b) / ARC).round().max(2.0) as usize;
        vertices.extend((0..n).map(|i| (a.lerp(b, i as f64 / n as f64), BULGE)));
    }
    Shape::Path(Path { vertices, closed: true })
}

/// The revision in a triangle at a corner of a cloud, where `is_free` finds room, or else at the first.
pub(super) fn mark(r: &Rect, revision: &str, paper: &Rect, is_free: impl Fn(&Rect) -> bool) -> [Shape; 2] {
    let high = SIDE * 0.75f64.sqrt();
    let wide = SIDE.max(revision.chars().count() as f64 * LETTER + 4.0);
    let half = DVec2::new(0.5 * wide, 0.5 * high);
    let out = 0.5 * ARC * BULGE + 0.5;
    let at = [
        DVec2::new(r.hi.x + out + half.x, r.hi.y - half.y),
        DVec2::new(r.lo.x - out - half.x, r.hi.y - half.y),
        DVec2::new(r.hi.x - half.x, r.hi.y + out + half.y),
        DVec2::new(r.hi.x - half.x, r.lo.y - out - half.y),
        DVec2::new(r.hi.x + out + half.x, r.lo.y + half.y),
        DVec2::new(r.lo.x - out - half.x, r.lo.y + half.y),
    ];
    let sheet = paper.grown(-1.0);
    let place = |c: &DVec2| Rect::new(*c - half, *c + half);
    let on_paper = |c: &&DVec2| place(c).within(&sheet);
    let c = at.iter().filter(on_paper).find(|c| is_free(&place(c))).or_else(|| at.iter().find(on_paper));
    let c = c.copied().unwrap_or_else(|| r.middle());
    let corners = [c - half, c + DVec2::new(half.x, -half.y), c + DVec2::new(0.0, half.y)];
    let triangle = Shape::Path(Path { vertices: corners.iter().map(|p| (*p, 0.0)).collect(), closed: true });
    let at = c - DVec2::Y * (high / 6.0 + 0.2);
    let text = Shape::Text { at, height: LETTER, text: revision.to_string(), angle: 0.0, align: Align::Center, valign: VAlign::Middle };
    [triangle, text]
}
