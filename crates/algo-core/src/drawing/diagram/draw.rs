//! The diagram as lines and texts on layers.

use glam::DVec2;

use super::super::table::text;
use super::super::text::Set;
use super::super::{Align, Drawing, Entity, Layer, Letters, Linetype, Path, Pen, Shape, VAlign, layer_name, text::LINE_PITCH};
use super::list::{End, Lists, Side};
use super::{DiagramSpec, PAD, Plan, Sizes, TITLE, Way};

/// Length of the dashes, beside those line types usually have: the pieces between bends are short.
const DASHES: f64 = 0.35;

fn path(points: impl IntoIterator<Item = DVec2>, closed: bool) -> Shape {
    Shape::Path(Path { vertices: points.into_iter().map(|p| (p, 0.0)).collect(), closed })
}

fn rectangle(a: DVec2, b: DVec2) -> [DVec2; 4] {
    [DVec2::new(a.x, b.y), b, DVec2::new(b.x, a.y), a]
}

struct Sheet {
    drawing: Drawing,
    step: f64,
}

impl Sheet {
    fn at(&self, x: f64, y: f64) -> DVec2 {
        DVec2::new(x * self.step, 0.0 - y * self.step)
    }

    /// A line whose dashes are short enough to follow round its bends.
    fn line(&mut self, layer: usize, points: impl IntoIterator<Item = DVec2>, closed: bool) {
        let dashed = self.drawing.layers[layer].linetype != Linetype::Continuous;
        let pen = Pen { dashes: dashed.then_some(DASHES), ..Pen::default() };
        self.drawing.entities.push(Entity { pen, ..Entity::new(layer, path(points, closed)) });
    }

    fn write(&mut self, layer: usize, letters: Letters, at: DVec2, line: &str, height: f64, align: Align) {
        if line.is_empty() {
            return;
        }
        let set = Set { lines: vec![line.into()], height };
        let shape = text(at, &set, align, VAlign::Middle);
        self.drawing.entities.push(Entity { letters: letters.unless(Letters::default()), ..Entity::new(layer, shape) });
    }

    /// A filled arrowhead that points right or left.
    fn arrow(&mut self, layer: usize, tip: DVec2, right: bool, long: f64) {
        let back = DVec2::new(if right { -long } else { long }, 0.0);
        let half = DVec2::new(0.0, 0.3 * long);
        if long > 0.0 {
            self.drawing.push(layer, Shape::Solid([tip, tip + back + half, tip + back - half]));
        }
    }
}

/// The drawing, and its size.
pub(super) fn draw(lists: &Lists, plan: &Plan, sizes: &Sizes, spec: &DiagramSpec) -> (Drawing, DVec2) {
    let mut s = Sheet { drawing: Drawing { plot_scale: 1.0, ..Drawing::default() }, step: sizes.step };
    let pad = PAD * sizes.text;
    let named = |what: &str| layer_name(&format!("{}-{what}", spec.layer));
    let devices = s.drawing.layer(Layer::new(named("DEVICES"), spec.device_color, Linetype::Continuous, 35));
    let ports = s.drawing.layer(Layer::new(named("PORTS"), spec.device_color, Linetype::Continuous, 18));
    let mut far = DVec2::ZERO;
    let mut reach = |x: i32, y: i32| far = far.max(DVec2::new(f64::from(x), f64::from(y)));

    if plan.frames.iter().any(Option::is_some) {
        let groups = s.drawing.layer(Layer::new(named("GROUPS"), spec.group_color, Linetype::Dashed, 25));
        for (name, f) in lists.groups.iter().zip(&plan.frames).filter_map(|(n, f)| f.map(|f| (n, f))) {
            // Half a step off the grid, where no cable runs along it.
            let [x0, y0, x1, y1] = f.map(f64::from);
            let shape = rectangle(s.at(x0 + 0.5, y1 - 0.5), s.at(x1 - 0.5, y0 + 0.5));
            s.line(groups, shape, true);
            let at = s.at(x0 + 0.5, y0 + 0.5 + 0.5 * f64::from(TITLE)) + DVec2::new(pad, 0.0);
            s.write(groups, sizes.bold(), at, name, sizes.id, Align::Left);
            reach(f[2], f[3]);
        }
    }

    for (d, b) in lists.devices.iter().zip(&plan.bodies) {
        let [x, y, w, h, head] = [b.x, b.y, b.width, b.height, b.head].map(f64::from);
        let shape = rectangle(s.at(x, y + h), s.at(x + w, y));
        s.line(devices, shape, true);
        if b.height > b.head {
            let line = Shape::Line(s.at(x, y + head), s.at(x + w, y + head));
            s.drawing.push(ports, line);
        }
        // The ID with the name under it, in the middle of the head.
        let pitch = LINE_PITCH * sizes.text;
        let high = sizes.id + b.name.len() as f64 * pitch;
        let mut at = s.at(x + 0.5 * w, y + 0.5 * head) + DVec2::new(0.0, 0.5 * high - 0.5 * sizes.id);
        s.write(devices, sizes.bold(), at, &d.id, sizes.id, Align::Center);
        at.y -= 0.5 * sizes.id - 0.5 * sizes.text;
        for line in &b.name {
            at.y -= pitch;
            s.write(devices, sizes.letters, at, line, sizes.text, Align::Center);
        }
        for p in &d.ports {
            let row = y + head + 1.0 + 2.0 * p.row as f64;
            let (at, align) = match p.side {
                Side::Left => (s.at(x, row) + DVec2::new(pad, 0.0), Align::Left),
                Side::Right => (s.at(x + w, row) - DVec2::new(pad, 0.0), Align::Right),
            };
            s.write(ports, sizes.letters, at, &p.name, sizes.text, align);
        }
        let around = b.around();
        reach(around[2], around[3]);
    }

    let kinds: Vec<usize> = lists.kinds.iter().map(|k| s.drawing.layer(k.layer.clone())).collect();
    for (c, way) in lists.cables.iter().zip(&plan.ways) {
        let layer = kinds[c.kind];
        // Words over a line: their middle, half a step up and clear of it.
        let over = DVec2::new(0.0, 0.5 * sizes.label + 0.3 * sizes.text);
        match way {
            Way::Line { points, labels } => {
                points.iter().for_each(|p| reach(p.0, p.1));
                let line: Vec<DVec2> = points.iter().map(|p| s.at(f64::from(p.0), f64::from(p.1))).collect();
                let n = line.len();
                s.line(layer, line.iter().copied(), false);
                let into_right = line[n - 1].x > line[n - 2].x;
                s.arrow(layer, line[n - 1], into_right, sizes.arrow);
                let straight = n == 2 && !labels[1];
                if labels[0] {
                    let (at, align) = if straight {
                        let free = DVec2::new(if into_right { sizes.arrow } else { -sizes.arrow }, 0.0);
                        (0.5 * (line[0] + line[1] - free), Align::Center)
                    } else {
                        beside(line[0], line[1], 0.5 * pad)
                    };
                    s.write(layer, sizes.letters, at + over, &c.label, sizes.label, align);
                }
                if labels[1] {
                    let (at, align) = beside(line[n - 1], line[n - 2], sizes.arrow + 0.25 * pad);
                    s.write(layer, sizes.letters, at + over, &c.label, sizes.label, align);
                }
            }
            Way::Words => {
                for (end, other, arrives) in [(&c.from, &c.to, false), (&c.to, &c.from, true)] {
                    let End::Port { device, port } = end else { continue };
                    let (b, p) = (&plan.bodies[*device], &lists.devices[*device].ports[*port]);
                    let (x, y) = (b.edge(p.side), b.y + b.head + 1 + 2 * p.row as i32);
                    let right = p.side == Side::Right;
                    let out = if right { 1 } else { -1 };
                    let a = s.at(f64::from(x), f64::from(y));
                    let z = s.at(f64::from(x + out * b.stub[p.side as usize]), f64::from(y));
                    s.line(layer, [a, z], false);
                    s.arrow(layer, if arrives { a } else { z }, right != arrives, sizes.arrow);
                    let (at, align) = beside(a, z, if arrives { sizes.arrow + 0.25 * pad } else { 0.5 * pad });
                    s.write(layer, sizes.letters, at + over, &c.label, sizes.label, align);
                    let (at, align) = beside(z, z + DVec2::new(f64::from(out), 0.0), pad);
                    s.write(layer, sizes.letters, at, &lists.words(other), sizes.text, align);
                }
            }
        }
    }
    (s.drawing, far * sizes.step)
}

/// Where a text goes that starts `off` from `a` towards `b`, and which way it is aligned.
fn beside(a: DVec2, b: DVec2, off: f64) -> (DVec2, Align) {
    if b.x >= a.x { (a + DVec2::new(off, 0.0), Align::Left) } else { (a - DVec2::new(off, 0.0), Align::Right) }
}
