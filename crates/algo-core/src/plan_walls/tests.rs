use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

use glam::DVec2;

use super::*;
use crate::drawing::{Block, Drawing, Fill, Insert, Layer, Linetype, Path, Shape};

fn v(x: f64, y: f64) -> DVec2 {
    DVec2::new(x, y)
}

/// A plan put together from lines on named layers.
#[derive(Default)]
struct Sketch(Drawing);

impl Sketch {
    fn on(&mut self, layer: &str) -> usize {
        self.0.layer(Layer::new(layer, 7, Linetype::Continuous, 25))
    }

    fn put(mut self, layer: &str, shape: Shape) -> Self {
        let l = self.on(layer);
        self.0.push(l, shape);
        self
    }

    fn lines(mut self, layer: &str, lines: &[[f64; 4]]) -> Self {
        let l = self.on(layer);
        lines
            .iter()
            .for_each(|&[a, b, c, d]| self.0.push(l, Shape::Line(v(a, b), v(c, d))));
        self
    }

    fn ring(self, layer: &str, points: &[[f64; 2]]) -> Self {
        self.put(layer, Shape::Path(path(points)))
    }

    /// The swing of a door: hinge, end of the closed leaf and end of the open one.
    fn swing(self, layer: &str, hinge: DVec2, shut: DVec2, open: DVec2) -> Self {
        let radius = hinge.distance(shut);
        let (a, b) = ((shut - hinge).to_angle(), (open - hinge).to_angle());
        let (start, end) = if (shut - hinge).perp_dot(open - hinge) > 0.0 {
            (a, b)
        } else {
            (b, a)
        };
        self.put(
            layer,
            Shape::Arc {
                center: hinge,
                radius,
                start,
                end,
            },
        )
        .put(layer, Shape::Line(hinge, open))
    }

    fn find(&self, spec: PlanSpec) -> FoundPlan {
        plan_walls(Some(&self.0), &[], &spec).unwrap()
    }
}

fn path(points: &[[f64; 2]]) -> Path {
    Path {
        vertices: points.iter().map(|p| (DVec2::from(*p), 0.0)).collect(),
        closed: true,
    }
}

fn spec() -> PlanSpec {
    PlanSpec::default()
}

fn fixed(fixes: &[&str]) -> PlanSpec {
    PlanSpec {
        fixes: fixes.iter().map(|f| f.to_string()).collect(),
        ..spec()
    }
}

/// A room of 6 x 4 m inside, walls 200 thick, with a door 1000 wide in the lower wall from x = 2000.
fn room() -> Sketch {
    Sketch::default().lines(
        "A-WALL",
        &[
            [-200.0, -200.0, 2000.0, -200.0],
            [3000.0, -200.0, 6200.0, -200.0],
            [6200.0, -200.0, 6200.0, 4200.0],
            [6200.0, 4200.0, -200.0, 4200.0],
            [-200.0, 4200.0, -200.0, -200.0],
            [0.0, 0.0, 2000.0, 0.0],
            [3000.0, 0.0, 6000.0, 0.0],
            [6000.0, 0.0, 6000.0, 4000.0],
            [6000.0, 4000.0, 0.0, 4000.0],
            [0.0, 4000.0, 0.0, 0.0],
            [2000.0, -200.0, 2000.0, 0.0],
            [3000.0, -200.0, 3000.0, 0.0],
        ],
    )
}

fn ends(w: &PlanWall) -> [DVec2; 2] {
    let (a, b) = (w.line[0], w.line[w.line.len() - 1]);
    if (a.x, a.y) <= (b.x, b.y) {
        [a, b]
    } else {
        [b, a]
    }
}

/// That there is a wall like this one.
fn has(found: &FoundPlan, from: [f64; 2], to: [f64; 2], thickness: f64) {
    let (a, b) = (DVec2::from(from), DVec2::from(to));
    let is = |w: &&PlanWall| {
        let e = ends(w);
        e[0].distance(a) < 0.5 && e[1].distance(b) < 0.5 && (w.thickness - thickness).abs() < 0.01
    };
    assert!(
        found.walls.iter().any(|w| is(&w)),
        "no wall {from:?} to {to:?} of {thickness}: {:#?}",
        found.walls
    );
}

fn says(found: &FoundPlan, text: &str) {
    let all = found.doubts.iter().map(|d| &d.text).chain(&found.report);
    assert!(
        all.clone().any(|t| t.contains(text)),
        "nothing says `{text}`: {:#?}",
        all.collect::<Vec<_>>()
    );
}

fn says_nothing_of(found: &FoundPlan, text: &str) {
    assert!(
        !found.doubts.iter().any(|d| d.text.contains(text)),
        "{:#?}",
        found.doubts
    );
}

#[test]
fn a_room_has_four_walls_that_meet() {
    let found = room().find(spec());
    assert_eq!((found.walls.len(), found.openings.len()), (4, 1));
    has(&found, [-100.0, -100.0], [6100.0, -100.0], 200.0);
    has(&found, [-100.0, 4100.0], [6100.0, 4100.0], 200.0);
    has(&found, [-100.0, -100.0], [-100.0, 4100.0], 200.0);
    has(&found, [6100.0, -100.0], [6100.0, 4100.0], 200.0);
    let o = &found.openings[0];
    assert!(
        (o.at - v(2500.0, -100.0)).length() < 0.01
            && (o.width - 1000.0).abs() < 0.01
            && o.kind == "opening"
    );
    says(
        &found,
        "a gap of 1000 mm with nothing drawn in it, taken as an empty opening",
    );
    says(&found, "100.0% of the lines on those layers");
    // From the top left on.
    assert_eq!(
        found
            .walls
            .iter()
            .map(|w| w.name.as_str())
            .collect::<Vec<_>>(),
        ["Wall 1", "Wall 2", "Wall 3", "Wall 4"]
    );
    assert!(
        found.walls[0]
            .line
            .iter()
            .all(|p| (p.y - 4100.0).abs() < 0.01)
    );
    assert!(found.left.is_empty());
}

#[test]
fn swings_tell_hinges_and_sides() {
    // The wall's line runs along x, so left of it is up. Hinges are left or right for who pushes.
    for (hinge, shut, up, kind) in [
        (2000.0, 3000.0, true, "door_left"),
        (3000.0, 2000.0, true, "door_right"),
        (2000.0, 3000.0, false, "door_right"),
        (3000.0, 2000.0, false, "door_left"),
    ] {
        let (y, open) = if up { (0.0, 1000.0) } else { (-200.0, -1200.0) };
        let found = room()
            .swing("A-DOOR", v(hinge, y), v(shut, y), v(hinge, open))
            .find(spec());
        let o = &found.openings[0];
        let line = &found.walls[o.wall].line;
        let along_x = line[1].x > line[0].x;
        assert_eq!(
            (o.kind, o.opens_left == along_x),
            (kind, up),
            "hinge {hinge}, up {up}"
        );
        assert!(found.doubts.is_empty(), "{:?}", found.doubts);
    }
    // Two leaves.
    let found = room()
        .swing("A-DOOR", v(2000.0, 0.0), v(2500.0, 0.0), v(2000.0, 500.0))
        .swing("A-DOOR", v(3000.0, 0.0), v(2500.0, 0.0), v(3000.0, 500.0))
        .find(spec());
    assert_eq!(
        found
            .openings
            .iter()
            .map(|o| (o.kind, o.width.round()))
            .collect::<Vec<_>>(),
        [("door_double", 1000.0)]
    );
    // A leaf without its arc.
    let found = room()
        .lines("A-DOOR", &[[2000.0, 0.0, 2000.0, 1000.0]])
        .find(spec());
    assert_eq!(found.openings[0].kind, "door_left");
    let found = room()
        .lines(
            "A-DOOR",
            &[[2000.0, 0.0, 2000.0, 500.0], [3000.0, 0.0, 3000.0, 500.0]],
        )
        .find(spec());
    assert_eq!(found.openings[0].kind, "door_double");
    // A swing in the middle of the room hangs in no wall.
    let found = room()
        .swing(
            "A-DOOR",
            v(3000.0, 2000.0),
            v(4000.0, 2000.0),
            v(3000.0, 3000.0),
        )
        .find(spec());
    says(
        &found,
        "a door swing is drawn, but no wall was found that it hangs in",
    );
}

#[test]
fn doors_on_the_layer_of_the_walls_are_doors() {
    // Everything on one layer, as many plans have it, named like walls or not.
    for layer in ["A-WALL", "0"] {
        let mut sketch = Sketch::default();
        for e in room().0.entities {
            sketch = sketch.put(layer, e.shape);
        }
        let found = sketch
            .swing(layer, v(2000.0, 0.0), v(3000.0, 0.0), v(2000.0, 1000.0))
            .find(spec());
        let kinds: Vec<&str> = found.openings.iter().map(|o| o.kind).collect();
        assert_eq!(
            (found.walls.len(), kinds),
            (4, vec!["door_left"]),
            "{layer}"
        );
        assert!(found.doubts.is_empty(), "{layer}: {:?}", found.doubts);
    }
    // The faces of a tight round wall are no swings, so a line to its centre is no leaf.
    let arc = |radius: f64| Shape::Arc {
        center: v(0.0, 0.0),
        radius,
        start: 0.0,
        end: FRAC_PI_2,
    };
    let found = Sketch::default()
        .put("WALL", arc(1000.0))
        .put("WALL", arc(1200.0))
        .lines("WALL", &[[0.0, 0.0, 1000.0, 0.0]])
        .find(spec());
    assert_eq!(found.walls.len(), 1);
    assert_eq!(found.left.len(), 1);
    assert!(found.left[0][0].distance(found.left[0][1]) > 900.0);
}

#[test]
fn doors_are_known_as_blocks_too() {
    // A leaf 1 wide, put in 1000 times larger and mirrored.
    let mut block = Sketch::default();
    block = block.swing("0", v(0.0, 0.0), v(1.0, 0.0), v(0.0, 1.0));
    let block = Arc::new(Block::new("Leaf", DVec2::ZERO, block.0, Vec::new()));
    let insert = |scale: DVec2| {
        Shape::Insert(Insert {
            block: block.clone(),
            at: v(2000.0, 0.0),
            scale,
            angle: 0.0,
            on_paper: false,
            values: Vec::new(),
            own: Vec::new(),
            clip: None,
        })
    };
    let found = room().put("A-DOOR", insert(v(1000.0, 1000.0))).find(spec());
    assert_eq!(
        (found.openings.len(), found.openings[0].kind),
        (1, "door_left")
    );
    let found = room()
        .put("A-DOOR", insert(v(1000.0, -1000.0)))
        .find(spec());
    assert_eq!(
        (found.openings.len(), found.openings[0].kind),
        (1, "door_right")
    );
}

#[test]
fn plain_gaps_are_what_you_say() {
    let with = |plain_gaps| {
        room().find(PlanSpec {
            plain_gaps,
            ..spec()
        })
    };
    let found = with(PlainGaps::Wall);
    assert_eq!((found.walls.len(), found.openings.len()), (4, 0));
    says(&found, "was closed, as `plain_gaps` says");
    let found = with(PlainGaps::Open);
    assert_eq!((found.walls.len(), found.openings.len()), (5, 0));
    has(&found, [-100.0, -100.0], [2000.0, -100.0], 200.0);
    has(&found, [3000.0, -100.0], [6100.0, -100.0], 200.0);
    // One wider than openings are parts the wall.
    let found = room().find(PlanSpec {
        max_opening: 900.0,
        ..spec()
    });
    assert_eq!((found.walls.len(), found.openings.len()), (5, 0));
}

#[test]
fn windows_are_lines_along_the_wall() {
    let panes = [
        [2000.0, -200.0, 3000.0, -200.0],
        [2000.0, -110.0, 3000.0, -110.0],
        [2000.0, -90.0, 3000.0, -90.0],
        [2000.0, 0.0, 3000.0, 0.0],
    ];
    let found = room().lines("A-GLAZ", &panes).find(spec());
    assert_eq!(
        (found.openings[0].kind, found.openings[0].width.round()),
        ("window", 1000.0)
    );
    // On a layer that says nothing they still are: the wall has the outside on one side.
    let found = room().lines("THIN", &panes[1..3]).find(spec());
    assert_eq!(found.openings[0].kind, "window");
    assert!(found.doubts.is_empty(), "{:?}", found.doubts);
    // In a wall drawn right through them.
    let mut whole = room();
    whole = whole
        .lines(
            "A-WALL",
            &[[2000.0, -200.0, 3000.0, -200.0], [2000.0, 0.0, 3000.0, 0.0]],
        )
        .lines("A-GLAZ", &panes[1..3]);
    let found = whole.find(spec());
    assert_eq!(
        (
            found.walls.len(),
            found.openings.len(),
            found.openings[0].kind
        ),
        (4, 1, "window")
    );
    assert!(
        (found.openings[0].at.x - 2500.0).abs() < 0.01
            && (found.openings[0].width - 1000.0).abs() < 0.01
    );
}

#[test]
fn a_wall_can_be_all_window() {
    // Two walls with a window from the one to the other, and nothing of the wall between them.
    let sketch = Sketch::default()
        .lines(
            "WALLS",
            &[
                [0.0, 0.0, 0.0, 5000.0],
                [300.0, 0.0, 300.0, 4700.0],
                [0.0, 5000.0, 300.0, 5000.0],
                [0.0, 0.0, 300.0, 0.0],
                [4300.0, 0.0, 4300.0, 5000.0],
                [4000.0, 0.0, 4000.0, 4700.0],
                [4300.0, 5000.0, 4000.0, 5000.0],
                [4300.0, 0.0, 4000.0, 0.0],
            ],
        )
        .lines(
            "WINDOWS",
            &[
                [300.0, 4700.0, 4000.0, 4700.0],
                [300.0, 4850.0, 4000.0, 4850.0],
                [300.0, 5000.0, 4000.0, 5000.0],
            ],
        );
    let found = sketch.find(spec());
    has(&found, [150.0, 4850.0], [4150.0, 4850.0], 300.0);
    assert_eq!(
        (
            found.walls.len(),
            found.openings.len(),
            found.openings[0].kind
        ),
        (3, 1, "window")
    );
    assert!((found.openings[0].width - 3700.0).abs() < 0.01);
    says(&found, "all window from end to end");
    // One that is as thin as a pane is no wall, and that is said.
    let found = room()
        .lines(
            "WINDOWS",
            &[
                [1000.0, 2000.0, 3000.0, 2000.0],
                [1000.0, 2010.0, 3000.0, 2010.0],
            ],
        )
        .find(spec());
    assert_eq!(found.walls.len(), 4);
    says(
        &found,
        "a window is drawn, but no wall was found that it stands in",
    );
}

#[test]
fn sliding_doors_are_openings_with_a_word() {
    let inner = |layer: &str| {
        room()
            .lines(
                "A-WALL",
                &[
                    [3950.0, 0.0, 3950.0, 1000.0],
                    [4050.0, 0.0, 4050.0, 1000.0],
                    [3950.0, 1000.0, 4050.0, 1000.0],
                    [3950.0, 2600.0, 3950.0, 4000.0],
                    [4050.0, 2600.0, 4050.0, 4000.0],
                    [3950.0, 2600.0, 4050.0, 2600.0],
                ],
            )
            .lines(
                layer,
                &[
                    [3980.0, 1000.0, 3980.0, 1850.0],
                    [4020.0, 1750.0, 4020.0, 2600.0],
                ],
            )
            .find(spec())
    };
    for (layer, says_so) in [
        ("A-DOOR", "named as a door, but no swing is drawn"),
        ("0", "a sliding door or an inner window?"),
    ] {
        let found = inner(layer);
        has(&found, [4000.0, -100.0], [4000.0, 4100.0], 100.0);
        let slide = found
            .openings
            .iter()
            .find(|o| (o.at.x - 4000.0).abs() < 1.0)
            .unwrap();
        assert_eq!((slide.kind, slide.width.round()), ("opening", 1600.0));
        says(&found, says_so);
    }
    // In an outer wall those are windows.
    let found = room()
        .lines(
            "0",
            &[
                [2000.0, -120.0, 2550.0, -120.0],
                [2450.0, -80.0, 3000.0, -80.0],
            ],
        )
        .find(spec());
    assert_eq!(found.openings[0].kind, "window");
}

#[test]
fn walls_come_in_many_ways_of_drawing() {
    let whole: [[f64; 2]; 4] = [
        [-200.0, -200.0],
        [6200.0, -200.0],
        [6200.0, 4200.0],
        [-200.0, 4200.0],
    ];
    let within: [[f64; 2]; 4] = [[0.0, 0.0], [6000.0, 0.0], [6000.0, 4000.0], [0.0, 4000.0]];
    let check = |sketch: Sketch, how: &str| {
        let found = sketch.find(spec());
        assert_eq!(found.walls.len(), 4, "{how}: {:#?}", found.walls);
        has(&found, [-100.0, -100.0], [6100.0, -100.0], 200.0);
        has(&found, [-100.0, -100.0], [-100.0, 4100.0], 200.0);
        assert!(found.doubts.is_empty(), "{how}: {:?}", found.doubts);
    };
    check(
        Sketch::default().ring("WALL", &whole).ring("WALL", &within),
        "two outlines",
    );
    check(
        Sketch::default().put("WALL", Shape::Hatch(vec![path(&whole), path(&within)])),
        "a hatch",
    );
    check(
        Sketch::default().put(
            "WALL",
            Shape::Fill(Fill::solid(vec![path(&whole), path(&within)])),
        ),
        "a fill",
    );
    let mut four = Sketch::default();
    for [a, b, c, d] in [
        [-200.0, -200.0, 6200.0, 0.0],
        [-200.0, 4000.0, 6200.0, 4200.0],
        [-200.0, 0.0, 0.0, 4000.0],
        [6000.0, 0.0, 6200.0, 4000.0],
    ] {
        four = four.ring("WALL", &[[a, b], [c, b], [c, d], [a, d]]);
    }
    check(four, "a rectangle for each wall");
    let mut triangles = Sketch::default();
    for [a, b, c, d] in [
        [-200.0, -200.0, 6200.0, 0.0],
        [-200.0, 4000.0, 6200.0, 4200.0],
        [-200.0, 0.0, 0.0, 4000.0],
        [6000.0, 0.0, 6200.0, 4000.0],
    ] {
        triangles = triangles
            .put("WALL", Shape::Solid([v(a, b), v(c, b), v(c, d)]))
            .put("WALL", Shape::Solid([v(a, b), v(c, d), v(a, d)]));
    }
    check(triangles, "filled triangles");
    // Turned, and far from the origin.
    let turned =
        |p: [f64; 2]| (DVec2::from_angle(0.3).rotate(DVec2::from(p)) + v(6.8e8, 2.4e8)).to_array();
    let found = Sketch::default()
        .ring("WALL", &whole.map(turned))
        .ring("WALL", &within.map(turned))
        .find(spec());
    assert_eq!(found.walls.len(), 4);
    let corner = DVec2::from(turned([-100.0, -100.0]));
    assert_eq!(
        found
            .walls
            .iter()
            .flat_map(|w| &w.line)
            .filter(|p| p.distance(corner) < 0.1)
            .count(),
        2
    );
}

#[test]
fn single_lines_are_walls_when_asked() {
    let axes = || {
        Sketch::default()
            .ring(
                "WALL",
                &[[0.0, 0.0], [6000.0, 0.0], [6000.0, 4000.0], [0.0, 4000.0]],
            )
            .lines("WALL", &[[3000.0, 0.0, 3000.0, 4000.0]])
    };
    let found = axes().find(PlanSpec {
        drawn_as: DrawnAs::Middles,
        line_thickness: 150.0,
        ..spec()
    });
    assert_eq!(found.walls.len(), 5);
    has(&found, [3000.0, 0.0], [3000.0, 4000.0], 150.0);
    has(&found, [0.0, 0.0], [6000.0, 0.0], 150.0);
    let err = plan_walls(
        Some(&axes().0),
        &[],
        &PlanSpec {
            drawn_as: DrawnAs::Middles,
            ..spec()
        },
    )
    .unwrap_err()
    .to_string();
    assert!(err.contains("give it in `line_thickness_mm`"), "{err}");
    // The inside of a room, as a scanner sees it: the walls stand outside of it.
    let inside = Sketch::default().ring(
        "WALL",
        &[[0.0, 0.0], [6000.0, 0.0], [6000.0, 4000.0], [0.0, 4000.0]],
    );
    let one_sided = PlanSpec {
        line_thickness: 100.0,
        rooms: vec![v(3000.0, 2000.0)],
        ..spec()
    };
    for rooms in [one_sided.rooms.clone(), Vec::new()] {
        let found = inside.find(PlanSpec {
            rooms,
            ..one_sided.clone()
        });
        assert_eq!(found.walls.len(), 4);
        has(&found, [-50.0, -50.0], [6050.0, -50.0], 100.0);
        has(&found, [6050.0, -50.0], [6050.0, 4050.0], 100.0);
    }
    // Without a thickness they stay lines.
    let found = inside.find(spec());
    assert_eq!((found.walls.len(), found.left.len()), (0, 4));
}

#[test]
fn thick_walls_and_lone_lines_are_named() {
    let two = |apart: f64| {
        Sketch::default().lines(
            "WALL",
            &[[0.0, 0.0, 8000.0, 0.0], [0.0, apart, 8000.0, apart]],
        )
    };
    assert_eq!(two(500.0).find(spec()).walls.len(), 1);
    let found = two(640.0).find(spec());
    assert_eq!((found.walls.len(), found.left.len()), (0, 2));
    says(
        &found,
        "two lines 640 mm apart that became no wall: if it is one, `max_thickness_mm` has to be 640 or more",
    );
    let found = two(640.0).find(PlanSpec {
        max_thickness: 640.0,
        ..spec()
    });
    has(&found, [0.0, 320.0], [8000.0, 320.0], 640.0);
    let found = room()
        .lines("A-WALL", &[[1000.0, 2000.0, 3000.0, 2000.0]])
        .find(spec());
    says(
        &found,
        "a line of 2000 mm with no second face within 500 mm",
    );
    assert_eq!(found.left, [[v(1000.0, 2000.0), v(3000.0, 2000.0)]]);
    // A column free in the room.
    let found = room()
        .ring(
            "A-WALL",
            &[
                [3000.0, 1500.0],
                [3400.0, 1500.0],
                [3400.0, 1900.0],
                [3000.0, 1900.0],
            ],
        )
        .find(spec());
    says(
        &found,
        "a shape of about 400 x 400 mm on a wall layer that is no wall: a column or pier?",
    );
}

#[test]
fn layers_are_chosen_by_name() {
    let layers = |names: [&str; 2]| {
        let mut out = Sketch::default();
        for (name, y) in names.into_iter().zip([0.0, 3000.0]) {
            out = out.lines(
                name,
                &[[0.0, y, 8000.0, y], [0.0, y + 200.0, 8000.0, y + 200.0]],
            );
        }
        out
    };
    for name in [
        "A-WALL-FULL",
        "Wände tragend",
        "xref|muro exterior",
        "MURS",
        "plan$0$A-WALL",
        "ผนัง",
    ] {
        let found = layers([name, "SHELVES"]).find(spec());
        assert_eq!(found.walls.len(), 1, "{name}");
        says(&found, "walls from the layers named like walls");
    }
    // Wall footings are no walls, and patterns of walls are.
    assert_eq!(
        layers(["WALL", "S-WALL-FOOTING"]).find(spec()).walls.len(),
        1
    );
    let given = |wall: &[&str], skip: &[&str]| {
        let texts = |t: &[&str]| t.iter().map(|t| t.to_string()).collect();
        layers(["ONE", "TWO"]).find(PlanSpec {
            wall_layers: texts(wall),
            skip_layers: texts(skip),
            ..spec()
        })
    };
    assert_eq!(
        (
            given(&["o*"], &[]).walls.len(),
            given(&[], &["TWO"]).walls.len(),
            given(&[], &[]).walls.len()
        ),
        (1, 1, 2)
    );
    let err = plan_walls(
        Some(&layers(["ONE", "TWO"]).0),
        &[],
        &PlanSpec {
            wall_layers: vec!["WALL".into()],
            ..spec()
        },
    )
    .unwrap_err();
    assert!(
        err.to_string().contains("the layers are: ONE, TWO"),
        "{err}"
    );
}

#[test]
fn one_plan_of_several_is_taken_by_its_area() {
    let sketch = || {
        let mut both = room();
        let l = both.on("A-WALL");
        for e in room().0.entities {
            if let Shape::Line(a, b) = e.shape {
                both.0
                    .push(l, Shape::Line(a + v(20_000.0, 0.0), b + v(20_000.0, 0.0)));
            }
        }
        both
    };
    let found = sketch().find(spec());
    assert_eq!(found.walls.len(), 8);
    says(
        &found,
        "the walls stand in 2 places with more than 3 m between them",
    );
    let area = [
        [-1000.0, -1000.0],
        [7000.0, -1000.0],
        [7000.0, 5000.0],
        [-1000.0, 5000.0],
    ]
    .map(DVec2::from)
    .to_vec();
    assert_eq!(
        sketch().find(PlanSpec { area, ..spec() }).walls,
        room().find(spec()).walls
    );
}

#[test]
fn corrections_change_what_was_found() {
    let kinds = |found: &FoundPlan| {
        found
            .openings
            .iter()
            .map(|o| format!("{} {} {:.0}", o.name, o.kind, o.width))
            .collect::<Vec<_>>()
    };
    let sketch = || room().swing("A-DOOR", v(2000.0, 0.0), v(3000.0, 0.0), v(2000.0, 1000.0));
    let door = |fix: &str| {
        let found = sketch().find(fixed(&[fix]));
        let o = found.openings[0].clone();
        (o.kind, o.opens_left, o.width.round())
    };
    let left = sketch().find(spec()).openings[0].opens_left;
    // The hinge stays at its end of the opening when the door opens to the other side.
    assert_eq!(door("Door 1: other side"), ("door_right", !left, 1000.0));
    assert_eq!(door("door 1: other hinge"), ("door_right", left, 1000.0));
    assert_eq!(
        door("Door 1: width 900, other hinge"),
        ("door_right", left, 900.0)
    );
    assert_eq!(door("Door 1: window"), ("window", left, 1000.0));
    assert_eq!(
        door("2500, -100: door_double"),
        ("door_double", left, 1000.0)
    );

    let found = room().find(fixed(&[
        "Opening 1: door_right",
        "3000, 4100: add window 1500",
        "Wall 1: thickness 300",
    ]));
    assert_eq!(
        kinds(&found),
        ["Door 1 door_right 1000", "Window 1 window 1500"]
    );
    has(&found, [-100.0, 4100.0], [6100.0, 4100.0], 300.0);
    says(&found, "corrected: Wall 1: thickness 300");
    // One after the other, by the name it has by then.
    let found = room().find(fixed(&[
        "Opening 1: door_right",
        "Door 1: other hinge",
        "Opening 1: width 800",
    ]));
    assert_eq!(kinds(&found), ["Door 1 door_left 800"]);
    let found = room().find(fixed(&["Opening 1: remove", "Wall 2: remove"]));
    assert_eq!((found.walls.len(), found.openings.len()), (3, 0));
    // The others keep their names.
    assert_eq!(
        found
            .walls
            .iter()
            .map(|w| w.name.as_str())
            .collect::<Vec<_>>(),
        ["Wall 1", "Wall 3", "Wall 4"]
    );

    for (fix, why) in [
        ("Wall 9: remove", "there is no `Wall 9`"),
        ("Wall 1 remove", "there is no `:`"),
        ("Wall 1: door_left", "can't be done to a wall"),
        ("Opening 1: thickness 100", "can't be done to an opening"),
        ("3000, 2000: add window 900", "no wall is within 300 mm"),
        ("3000, 4100: add window", "say how wide it is"),
        ("Wall 1: add window 900", "say where with a place"),
        ("3000, 2000: keep", "nothing that was left out"),
    ] {
        let err = plan_walls(Some(&room().0), &[], &fixed(&[fix]))
            .unwrap_err()
            .to_string();
        assert!(err.contains(why) && err.contains(fix), "{fix}: {err}");
    }
}

#[test]
fn furniture_on_unnamed_layers_is_left_out_and_can_be_kept() {
    let sketch = || {
        let mut out = Sketch::default();
        for e in room().0.entities {
            out = out.put("0", e.shape);
        }
        out.lines(
            "0",
            &[
                [1000.0, 2000.0, 3000.0, 2000.0],
                [1000.0, 2100.0, 3000.0, 2100.0],
                [1000.0, 2000.0, 1000.0, 2100.0],
                [3000.0, 2000.0, 3000.0, 2100.0],
            ],
        )
    };
    let found = sketch().find(spec());
    assert_eq!(found.walls.len(), 4);
    says(&found, "no layer is named like walls");
    says(
        &found,
        "two lines 100 mm apart and 2000 mm long stand away from all other walls",
    );
    let found = sketch().find(fixed(&["2000, 2050: keep"]));
    assert_eq!(found.walls.len(), 5);
    has(&found, [1000.0, 2050.0], [3000.0, 2050.0], 100.0);
}

#[test]
fn round_and_crossing_walls() {
    let arc = |radius: f64| Shape::Arc {
        center: v(0.0, 0.0),
        radius,
        start: 0.0,
        end: FRAC_PI_2,
    };
    let found = Sketch::default()
        .put("WALL", arc(5000.0))
        .put("WALL", arc(5200.0))
        .find(spec());
    assert_eq!(found.walls.len(), 1);
    let w = &found.walls[0];
    assert!((w.thickness - 200.0).abs() < 0.01 && w.line.len() > 5);
    for p in w.line.windows(2) {
        assert!(
            (p[0].length() - 5100.0).abs() < 0.01
                && (p[0].midpoint(p[1]).length() - 5100.0).abs() <= 5.0
        );
    }
    says(&found, "a round wall, made of");
    let length: f64 = w.line.windows(2).map(|p| p[0].distance(p[1])).sum();
    assert!((length - 5100.0 * PI / 2.0).abs() < 10.0);

    // A cross: the lines of both walls stop at the other's faces.
    let cross = Sketch::default().lines(
        "WALL",
        &[
            [0.0, 0.0, 3000.0, 0.0],
            [0.0, 200.0, 3000.0, 200.0],
            [3100.0, 0.0, 6000.0, 0.0],
            [3100.0, 200.0, 6000.0, 200.0],
            [3000.0, 0.0, 3000.0, -2000.0],
            [3100.0, 0.0, 3100.0, -2000.0],
            [3000.0, 200.0, 3000.0, 2200.0],
            [3100.0, 200.0, 3100.0, 2200.0],
        ],
    );
    let found = cross.find(spec());
    has(&found, [0.0, 100.0], [6000.0, 100.0], 200.0);
    has(&found, [3050.0, -2000.0], [3050.0, 100.0], 100.0);
    has(&found, [3050.0, 100.0], [3050.0, 2200.0], 100.0);
    assert_eq!(
        found.walls.iter().filter(|w| w.name.contains('.')).count(),
        2
    );
    assert!(found.left.is_empty());
}

#[test]
fn an_open_leaf_beside_a_wall_is_no_door_in_it() {
    // The door in the lower wall stands open along the inner wall.
    let sketch = room()
        .lines(
            "A-WALL",
            &[[3050.0, 0.0, 3050.0, 4000.0], [3150.0, 0.0, 3150.0, 4000.0]],
        )
        .swing("A-DOOR", v(3000.0, 0.0), v(2000.0, 0.0), v(3000.0, 1000.0));
    let found = sketch.find(spec());
    assert_eq!(found.openings.len(), 1, "{:?}", found.openings);
    assert!((found.openings[0].at - v(2500.0, -100.0)).length() < 0.01);
    says_nothing_of(&found, "swing");
}

#[test]
fn units_and_limits_are_checked() {
    let small = Sketch::default()
        .lines("WALL", &[[0.0, 0.0, 800.0, 0.0], [0.0, 60.0, 800.0, 60.0]])
        .find(spec());
    says(&small, "CHECK THE UNIT");
    for (wrong, why) in [
        (
            PlanSpec {
                min_thickness: 0.0,
                ..spec()
            },
            "min_thickness_mm must be at least 1",
        ),
        (
            PlanSpec {
                max_thickness: 40.0,
                ..spec()
            },
            "max_thickness_mm must be at least 50",
        ),
        (
            PlanSpec {
                tolerance: 30.0,
                ..spec()
            },
            "tolerance_mm 30 is too much",
        ),
        (
            PlanSpec {
                max_opening: f64::NAN,
                ..spec()
            },
            "max_opening_mm must be",
        ),
    ] {
        let err = plan_walls(Some(&room().0), &[], &wrong)
            .unwrap_err()
            .to_string();
        assert!(err.contains(why), "{err}");
    }
    assert!(
        plan_walls(None, &[], &spec())
            .unwrap_err()
            .to_string()
            .contains("no lines to find walls among")
    );
}

#[test]
fn scribbles_give_the_same_twice_and_never_fail() {
    for seed in 0..60u64 {
        // A small generator of its own (splitmix64).
        let mut state = seed;
        let mut below = |n: u64| {
            state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
            let mut z = state;
            z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
            (z ^ (z >> 31)) % n
        };
        let mut sketch = Sketch::default();
        for _ in 0..1 + below(80) {
            // Often on a coarse grid, so that ends meet and lines run side by side.
            let step = if below(5) > 0 { 100.0 } else { 0.37 };
            let mut p = || {
                v(
                    (below(80) as f64 - 40.0) * step,
                    (below(80) as f64 - 40.0) * step,
                )
            };
            let (a, b) = (p(), p());
            let b = if a.x as i64 % 3 == 0 {
                v(a.x, b.y)
            } else if a.x as i64 % 3 == 1 {
                v(b.x, a.y)
            } else {
                b
            };
            let shape = match below(12) {
                0 => Shape::Arc {
                    center: a,
                    radius: a.distance(b),
                    start: below(18) as f64 - 9.0,
                    end: below(18) as f64 - 9.0,
                },
                1 => Shape::Solid([a, b, a + (b - a).perp() * 0.1]),
                2 => Shape::Line(a, v(f64::NAN, b.y)),
                3 => Shape::Hatch(vec![Path {
                    vertices: vec![(a, 0.0), (b, 0.5), (a + (b - a).perp() * 0.1, 0.0)],
                    closed: true,
                }]),
                _ => Shape::Line(a, b),
            };
            sketch = sketch.put(
                ["WALL", "WALL", "WALL", "WINDOW", "DOOR"][below(5) as usize],
                shape,
            );
        }
        let spec = PlanSpec {
            line_thickness: if seed % 2 == 0 { 100.0 } else { 0.0 },
            ..spec()
        };
        let run = || plan_walls(Some(&sketch.0), &[], &spec).map_err(|e| e.to_string());
        let found = run();
        assert_eq!(found, run(), "seed {seed}");
        for w in found.iter().flat_map(|f| &f.walls) {
            assert!(
                w.line.len() > 1 && w.line.iter().all(|p| p.is_finite()) && w.thickness.is_finite(),
                "seed {seed}"
            );
        }
    }
}

#[test]
fn openings_on_perpendicular_walls_do_not_cancel_each_other() {
    // Vertical wall along x = 0 with a 4 m window centered at (0, 2000), and a horizontal wall
    // along y = 2000 across a 1.3 m corridor with a 900 mm door centered at (2250, 2000).
    let sketch = Sketch::default()
        .lines(
            "A-WALL",
            &[
                [-100.0, -1000.0, -100.0, 0.0],
                [100.0, -1000.0, 100.0, 0.0],
                [-100.0, 0.0, 100.0, 0.0],
                [-100.0, 4000.0, -100.0, 5000.0],
                [100.0, 4000.0, 100.0, 5000.0],
                [-100.0, 4000.0, 100.0, 4000.0],
                // Horizontal wall starting at x = 1400 (1300 mm corridor from vertical wall)
                [1400.0, 1900.0, 1800.0, 1900.0],
                [1400.0, 2100.0, 1800.0, 2100.0],
                [1400.0, 1900.0, 1400.0, 2100.0],
                [2700.0, 1900.0, 5000.0, 1900.0],
                [2700.0, 2100.0, 5000.0, 2100.0],
                [1800.0, 1900.0, 1800.0, 2100.0],
                [2700.0, 1900.0, 2700.0, 2100.0],
            ],
        )
        .lines(
            "A-GLAZ",
            &[[-20.0, 0.0, -20.0, 4000.0], [20.0, 0.0, 20.0, 4000.0]],
        )
        .swing(
            "A-DOOR",
            v(1800.0, 2100.0),
            v(2700.0, 2100.0),
            v(1800.0, 3000.0),
        );
    let found = sketch.find(spec());
    assert_eq!(found.openings.len(), 2, "{:#?}", found.openings);
    assert!(found.openings.iter().any(|o| o.kind == "window"));
    assert!(found.openings.iter().any(|o| o.kind == "door_left"));
    says_nothing_of(&found, "two openings lie on each other");
}

#[test]
fn overlapping_double_door_leaves_in_continuous_wall_merge() {
    // Wall drawn right through a double door whose two leaves overlap by 20 mm at the middle.
    let sketch = Sketch::default()
        .lines(
            "A-WALL",
            &[[0.0, 0.0, 6000.0, 0.0], [0.0, 200.0, 6000.0, 200.0]],
        )
        .swing(
            "A-DOOR",
            v(2000.0, 200.0),
            v(2760.0, 200.0),
            v(2000.0, 960.0),
        )
        .swing(
            "A-DOOR",
            v(3500.0, 200.0),
            v(2740.0, 200.0),
            v(3500.0, 960.0),
        );
    let found = sketch.find(spec());
    assert_eq!(found.openings.len(), 1, "{:#?}", found.openings);
    assert_eq!(found.openings[0].kind, "door_double");
    assert!((found.openings[0].width - 1500.0).abs() < 1.0);
}

#[test]
fn extreme_arcs_lines_and_rooms_never_panic_or_hang() {
    // Huge-radius arc in DrawnAs::Middles (used to cancel acos(1 - 5/r) to 0 and OOM).
    let huge_arc = Sketch::default().put(
        "WALL",
        Shape::Arc {
            center: v(0.0, 0.0),
            radius: 1e18,
            start: 0.0,
            end: 1e-3,
        },
    );
    let found = huge_arc.find(PlanSpec {
        drawn_as: DrawnAs::Middles,
        line_thickness: 200.0,
        ..spec()
    });
    assert!(found.walls.iter().all(|w| w.line.len() <= 2049));

    // Faraway room point (used to loop forever in single::hit) and huge stray window line
    // (used to OOM Near::add_line).
    let single_room = Sketch::default()
        .ring(
            "WALL",
            &[[0.0, 0.0], [6000.0, 0.0], [6000.0, 4000.0], [0.0, 4000.0]],
        )
        .lines("A-GLAZ", &[[0.0, 1e12, 1e12, 1e12]]);
    let found = single_room.find(PlanSpec {
        line_thickness: 150.0,
        rooms: vec![v(1e20, 1e20)],
        ..spec()
    });
    assert!(found.walls.iter().all(|w| w.thickness.is_finite()));

    // Non-finite room/area inputs are rejected cleanly.
    assert!(
        plan_walls(
            Some(&room().0),
            &[],
            &PlanSpec {
                rooms: vec![v(f64::NAN, 0.0)],
                ..spec()
            },
        )
        .is_err()
    );

    // Huge-coordinate arc center relative to origin (debug overflow guard in strips.rs).
    let far_arc = Sketch::default()
        .lines(
            "WALL",
            &[[0.0, 0.0, 4000.0, 0.0], [0.0, 200.0, 4000.0, 200.0]],
        )
        .put(
            "WALL",
            Shape::Arc {
                center: v(1e25, 1e25),
                radius: 500.0,
                start: 0.0,
                end: 1.0,
            },
        );
    assert!(plan_walls(Some(&far_arc.0), &[], &spec()).is_ok());

    // Non-finite ellipse end angle does not poison the wall with NaN.
    let nan_ellipse = Sketch::default()
        .lines(
            "WALL",
            &[[0.0, 0.0, 4000.0, 0.0], [0.0, 200.0, 4000.0, 200.0]],
        )
        .put(
            "WALL",
            Shape::Ellipse {
                center: v(0.0, 0.0),
                major: v(1000.0, 0.0),
                ratio: 1.0,
                start: 0.0,
                end: f64::NAN,
            },
        );
    let found = nan_ellipse.find(spec());
    assert_eq!(found.walls.len(), 1);
}

#[test]
fn filled_plan_with_stairs_and_round_wall_in_middles_work() {
    // Two filled walls with 6 evenly-spaced stair treads in the same vertical stack.
    let mut sketch = Sketch::default()
        .put(
            "WALL",
            Shape::Fill(Fill::solid(vec![path(&[
                [0.0, 0.0],
                [6000.0, 0.0],
                [6000.0, 200.0],
                [0.0, 200.0],
            ])])),
        )
        .put(
            "WALL",
            Shape::Fill(Fill::solid(vec![path(&[
                [0.0, 1200.0],
                [6000.0, 1200.0],
                [6000.0, 1400.0],
                [0.0, 1400.0],
            ])])),
        );
    for k in 0..6 {
        let y = 300.0 + k as f64 * 150.0;
        sketch = sketch.lines("WALL", &[[1000.0, y, 3000.0, y]]);
    }
    let found = sketch.find(spec());
    has(&found, [0.0, 100.0], [6000.0, 100.0], 200.0);
    has(&found, [0.0, 1300.0], [6000.0, 1300.0], 200.0);

    // Single arc in DrawnAs::Middles becomes a round wall.
    let round_mid = Sketch::default().put(
        "WALL",
        Shape::Arc {
            center: v(0.0, 0.0),
            radius: 3000.0,
            start: 0.0,
            end: FRAC_PI_2,
        },
    );
    let found = round_mid.find(PlanSpec {
        drawn_as: DrawnAs::Middles,
        line_thickness: 200.0,
        ..spec()
    });
    assert_eq!(found.walls.len(), 1);
    assert!((found.walls[0].thickness - 200.0).abs() < 0.01);
}

#[test]
fn glazed_wall_works_at_zero_tolerance() {
    let sketch = Sketch::default()
        .lines(
            "WALLS",
            &[
                [0.0, 0.0, 0.0, 5000.0],
                [300.0, 0.0, 300.0, 4700.0],
                [0.0, 5000.0, 300.0, 5000.0],
                [0.0, 0.0, 300.0, 0.0],
                [4300.0, 0.0, 4300.0, 5000.0],
                [4000.0, 0.0, 4000.0, 4700.0],
                [4300.0, 5000.0, 4000.0, 5000.0],
                [4300.0, 0.0, 4000.0, 0.0],
            ],
        )
        .lines(
            "WINDOWS",
            &[
                [300.0, 4700.0, 4000.0, 4700.0],
                [300.0, 4850.0, 4000.0, 4850.0],
                [300.0, 5000.0, 4000.0, 5000.0],
            ],
        );
    let found = sketch.find(PlanSpec {
        tolerance: 0.0,
        ..spec()
    });
    assert_eq!((found.walls.len(), found.openings.len()), (3, 1));
    assert_eq!(found.openings[0].kind, "window");
}
