use std::sync::Arc;

use glam::DVec2;

use super::super::{
    Align, Along, AttributeDef, Block, DimStyle, Drawing, Ends, Entity, Insert, Layer, Layout, Linetype, LinearSpec, Link, Paper, Path, Shape, Side, Sizes,
    VAlign, Viewport, write_dxf,
};
use super::things::Rect;
use super::*;

fn at(x: f64, y: f64) -> DVec2 {
    DVec2::new(x, y)
}

fn outline(lo: DVec2, hi: DVec2) -> Shape {
    let corners = [lo, at(hi.x, lo.y), hi, at(lo.x, hi.y)];
    Shape::Path(Path { vertices: corners.map(|p| (p, 0.0)).to_vec(), closed: true })
}

fn text(p: DVec2, height: f64, words: &str) -> Shape {
    Shape::Text { at: p, height, text: words.into(), angle: 0.0, align: Align::Left, valign: VAlign::Base }
}

fn layer(d: &mut Drawing, name: &str, color: u8) -> usize {
    d.layer(Layer::new(name, color, Linetype::Continuous, 25))
}

/// A lamp 400 mm across with its number under it.
fn lamp() -> Arc<Block> {
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    let zero = layer(&mut d, "0", 7);
    d.push(zero, Shape::Circle { center: DVec2::ZERO, radius: 200.0 });
    d.push(zero, Shape::Line(at(-200.0, 0.0), at(200.0, 0.0)));
    let tag = AttributeDef { align: Align::Center, valign: VAlign::Top, ..AttributeDef::new("ID", at(0.0, -250.0), 2.0) };
    Arc::new(Block::new("LAMP", DVec2::ZERO, d, vec![tag]))
}

/// What there is in the room: its lamps, and its name.
#[derive(Clone)]
struct Room {
    lamps: Vec<(&'static str, DVec2)>,
    name: &'static str,
    width: f64,
}

impl Default for Room {
    fn default() -> Self {
        let lamps = [("L-1", 1500.0, 1500.0), ("L-2", 4500.0, 1500.0), ("L-3", 1500.0, 4500.0), ("L-4", 4500.0, 4500.0)];
        Self { lamps: lamps.map(|(id, x, y)| (id, at(x, y))).to_vec(), name: "STORE", width: 6000.0 }
    }
}

impl Room {
    fn model(&self) -> Drawing {
        let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
        let walls = layer(&mut d, "WALLS", 7);
        let lamps = layer(&mut d, "LAMPS", 30);
        let names = layer(&mut d, "NAMES", 7);
        d.push(walls, outline(DVec2::ZERO, at(self.width, 6000.0)));
        for (id, p) in &self.lamps {
            d.push(lamps, Shape::Insert(Insert { values: vec![("ID".into(), id.to_string())], ..Insert::new(lamp(), *p) }));
        }
        d.push(names, text(at(2400.0, 2900.0), 3.0, self.name));
        let points = [at(0.0, 0.0), at(self.width, 0.0)].map(|p| p.extend(0.0)).to_vec();
        d.add_linear(&LinearSpec { points, along: Along::Horizontal, side: Side::Below, sizes: Sizes::Chain, offset: 0.0, at: None, texts: Vec::new(), style: DimStyle { text_height: 2.5, decimals: 0, ends: Ends::Tick, cad: None } }).unwrap();
        d
    }
}

/// A sheet with one view of the room and a title block on the right.
struct Sheet<'a> {
    name: &'a str,
    title: &'a str,
    scale: f64,
    corner: DVec2,
    look_at: DVec2,
    frozen: &'a [&'a str],
}

fn plan(name: &'static str) -> Sheet<'static> {
    Sheet { name, title: "PLAN", scale: 50.0, corner: at(20.0, 20.0), look_at: at(3000.0, 3000.0), frozen: &[] }
}

impl Sheet<'_> {
    fn on(&self, mut d: Drawing) -> Drawing {
        let mut paper = Drawing { plot_scale: 1.0, ..Drawing::default() };
        let border = layer(&mut paper, "BORDER", 7);
        paper.push(border, outline(at(10.0, 10.0), at(410.0, 287.0)));
        let block = layer(&mut paper, "TITLE-BLOCK", 7);
        paper.push(block, outline(at(340.0, 10.0), at(410.0, 60.0)));
        let words = layer(&mut paper, "TEXT", 7);
        paper.push(words, text(at(345.0, 45.0), 3.0, self.title));
        paper.push(words, text(at(345.0, 20.0), 4.0, self.name));
        paper.push(words, text(at(20.0, 270.0), 3.0, "SEE THE LAMP LIST"));
        let view = Viewport {
            at: self.corner,
            size: at(300.0, 240.0),
            look_at: self.look_at,
            scale: self.scale,
            turn: 0.0,
            frozen: self.frozen.iter().map(|f| f.to_string()).collect(),
            border: false,
            edge: None,
        };
        d.add_layout(Layout::new(self.name, Paper::from_name("A3").unwrap(), None, &[&paper], vec![view]).unwrap()).unwrap();
        d
    }
}

fn by_file(d: &Drawing) -> Issue {
    let mut file = Vec::new();
    write_dxf(d, &mut file).unwrap();
    Issue::from_dxf(&file).unwrap()
}

/// The new issue against the one before as a drawing, and again as a file: both have to say the same.
fn compare(new: &Drawing, old: &Drawing) -> IssueChanges {
    let new = Issue::new(new.clone());
    let found = [Issue::new(old.clone()), by_file(old)].map(|old| compare_issues(&new, &old, &IssueSpec::default()).unwrap());
    let [a, b] = found;
    assert_eq!(a.sheets, b.sheets);
    a
}

fn said(s: &SheetChanges) -> Vec<&str> {
    s.changes.iter().map(|c| c.what.as_str()).collect()
}

/// Where a point of the room is on the sheet of `plan`.
fn on_sheet(x: f64, y: f64) -> DVec2 {
    at(170.0, 140.0) + (at(x, y) - 3000.0) / 50.0
}

fn goes_round(cloud: &[DVec2; 2], what: [DVec2; 2]) {
    let c = Rect::new(cloud[0], cloud[1]);
    assert!(c.holds(what[0]) && c.holds(what[1]), "{cloud:?} round {what:?}");
    let room = c.size() - (what[1] - what[0]);
    assert!(room.max_element() < 12.0, "{cloud:?} is too big for {what:?}");
}

#[test]
fn drawings_that_look_the_same_have_no_changes() {
    let old = plan("P-1").on(Room::default().model());
    // Drawn in another order, with the outline of the room in four lines, one of them twice.
    let mut new = old.clone();
    new.entities.reverse();
    let n = new.entities.iter().position(|e| matches!(e.shape, Shape::Path(_))).unwrap();
    let walls = new.entities.remove(n);
    let corners = [at(0.0, 0.0), at(6000.0, 0.0), at(6000.0, 6000.0), at(0.0, 6000.0), at(0.0, 0.0), at(6000.0, 0.0)];
    for w in corners.windows(2) {
        new.entities.insert(1, Entity { shape: Shape::Line(w[1], w[0]), ..walls.clone() });
    }
    new.layouts[0].sheet.entities.reverse();
    for new in [&old, &new] {
        let found = compare(new, &old);
        assert_eq!((said(&found.sheets[0]), found.sheets[0].clouds.len()), (vec![], 0));
        assert_eq!(found.sheets[0].status(), "P-1: nothing changed");
        assert_eq!((found.notes.len(), found.drawing.layouts[0].sheet.entities.len()), (0, new.layouts[0].sheet.entities.len()));
        assert!(!found.sheets[0].is_changed());
    }
}

#[test]
fn each_change_is_told_and_has_a_cloud_round_it() {
    let old = Room::default();
    let mut new = old.clone();
    new.lamps[1].1.x += 500.0;
    new.lamps.remove(2);
    new.name = "OFFICE";
    let found = compare(&plan("P-1").on(new.model()), &plan("P-1").on(old.model()));
    let s = &found.sheets[0];
    assert_eq!(said(s), ["LAMP L-2 moved 500 mm to the right", "LAMP L-3 removed", "text 'STORE' is now 'OFFICE'"]);
    assert!(s.changes.iter().all(|c| c.clouded));
    assert_eq!(s.summary(), "LAMP L-2 moved 500 mm to the right; LAMP L-3 removed; text 'STORE' is now 'OFFICE'");
    // From top to bottom: where the lamp was, the name, and the lamp that moved with its old place.
    assert_eq!(s.clouds.len(), 3);
    goes_round(&s.clouds[0], [on_sheet(1300.0, 4150.0), on_sheet(1700.0, 4700.0)]);
    goes_round(&s.clouds[1], [on_sheet(2400.0, 2900.0), on_sheet(3000.0, 3050.0)]);
    goes_round(&s.clouds[2], [on_sheet(4300.0, 1150.0), on_sheet(5200.0, 1700.0)]);
    // They are on the paper of the sheet, on a layer of their own, and nothing of the model changed.
    let sheet = &found.drawing.layouts[0].sheet;
    let clouds = sheet.entities.iter().filter(|e| sheet.layers[e.layer].name == "REVISION-CLOUDS").count();
    assert_eq!((clouds, found.drawing.entities.len()), (3, new.model().entities.len()));
}

#[test]
fn a_part_that_went_far_has_its_cloud_where_it_is_now() {
    let mut new = Room::default();
    new.lamps[0].1 = at(3000.0, 5400.0);
    let found = compare(&plan("P-1").on(new.model()), &plan("P-1").on(Room::default().model()));
    assert_eq!(said(&found.sheets[0]), ["LAMP L-1 moved 1500 mm to the right and 3900 mm up"]);
    assert_eq!(found.sheets[0].clouds.len(), 1);
    goes_round(&found.sheets[0].clouds[0], [on_sheet(2800.0, 5050.0), on_sheet(3200.0, 5600.0)]);
}

#[test]
fn another_size_shows_in_the_lines_and_the_dimension() {
    let wide = Room { width: 6400.0, ..Room::default() };
    let found = compare(&plan("P-1").on(wide.model()), &plan("P-1").on(Room::default().model()));
    assert_eq!(said(&found.sheets[0]), ["lines on layer WALLS changed", "dimension 6000 is now 6400"]);
    assert_eq!(found.sheets[0].clouds.len(), 2);
}

#[test]
fn every_sheet_that_shows_a_change_has_a_cloud_at_its_own_scale() {
    let sheets = |room: &Room| {
        let small = Sheet { name: "P-2", title: "KEY PLAN", scale: 100.0, frozen: &["NAMES"], ..plan("P-2") };
        small.on(plan("P-1").on(room.model()))
    };
    let mut room = Room { name: "OFFICE", ..Room::default() };
    room.lamps[0].1.y += 1000.0;
    let found = compare(&sheets(&room), &sheets(&Room::default()));
    assert_eq!(said(&found.sheets[0]), ["LAMP L-1 moved 1000 mm up", "text 'STORE' is now 'OFFICE'"]);
    // The name of the room is hidden there.
    assert_eq!(said(&found.sheets[1]), ["LAMP L-1 moved 1000 mm up"]);
    let high = |s: usize| found.sheets[s].clouds.iter().map(|c| c[1].y - c[0].y).fold(0.0, f64::max);
    assert!((high(0) - high(1) - 0.5 * 1000.0 / 50.0).abs() < 6.0, "{} and {}", high(0), high(1));
}

#[test]
fn sheets_are_found_again_under_another_number() {
    let room = Room::default().model();
    let old = Sheet { title: "LAMPS", scale: 25.0, frozen: &["WALLS"], ..plan("P-2") }.on(plan("P-1").on(room.clone()));
    let mut lower = Room { name: "CELLAR", width: 5000.0, ..Room::default() };
    lower.lamps = vec![("L-9", at(2500.0, 1000.0))];
    // The cellar comes in between, so the lamps are on the third sheet now.
    let model = super::super::model_space(&[(&room, None), (&lower.model(), None)], Some(5000.0)).unwrap();
    let cellar = Sheet { title: "CELLAR", look_at: model.1[1], ..plan("P-2") };
    let new = Sheet { title: "LAMPS", scale: 25.0, frozen: &["WALLS"], ..plan("P-3") }.on(cellar.on(plan("P-1").on(model.0)));
    let found = compare(&new, &old);
    let status: Vec<String> = found.sheets.iter().map(SheetChanges::status).collect();
    assert_eq!(status, ["P-1: nothing changed", "P-2: new sheet", "P-3: was P-2, nothing changed"]);
    assert_eq!(found.sheets.iter().map(SheetChanges::summary).collect::<Vec<_>>(), ["", "New sheet", "Was sheet P-2"]);
    assert!(found.sheets.iter().all(|s| s.clouds.is_empty()));
    // The other way round the cellar has gone.
    let back = compare(&old, &new);
    assert_eq!(back.sheets.iter().map(SheetChanges::status).collect::<Vec<_>>(), ["P-1: nothing changed", "P-2: was P-3, nothing changed", "P-2: no longer in the set"]);
    // Unless someone says otherwise.
    let spec = IssueSpec { renumbered: vec![("p-3".into(), String::new()), ("P-2".into(), "P-2".into())], ..IssueSpec::default() };
    let told = compare_issues(&Issue::new(new.clone()), &Issue::new(old.clone()), &spec).unwrap();
    assert_eq!((&told.sheets[2].state, &told.sheets[1].state), (&SheetState::New, &SheetState::Compared { was: None }));
    let wrong = IssueSpec { renumbered: vec![("P-3".into(), "P-7".into())], ..IssueSpec::default() };
    let e = compare_issues(&Issue::new(new), &Issue::new(old), &wrong).unwrap_err().to_string();
    assert!(e.contains("the earlier issue has no sheet 'P-7'; its sheets are P-1, P-2"), "{e}");
}

#[test]
fn a_sheet_with_nothing_left_of_it_is_not_clouded_all_over() {
    let old = plan("P-1").on(Room::default().model());
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    let pipes = layer(&mut d, "PIPES", 3);
    for k in 0..8 {
        d.push(pipes, outline(at(300.0, 700.0 * f64::from(k)), at(5000.0, 700.0 * f64::from(k) + 90.0)));
    }
    let found = compare(&plan("P-1").on(d.clone()), &old);
    let s = &found.sheets[0];
    assert_eq!((&s.state, s.clouds.len(), s.summary().as_str()), (&SheetState::Redrawn, 0, "Drawn anew"));
    // The same things at another scale are not other things.
    let s = &compare(&Sheet { scale: 100.0, ..plan("P-1") }.on(d.clone()), &plan("P-1").on(d)).sheets[0];
    assert_eq!((&s.state, s.clouds.len(), s.summary().as_str()), (&SheetState::Compared { was: None }, 0, "The view was at 1:50"));
}

#[test]
fn a_view_shown_another_way_is_told_and_only_real_changes_have_clouds() {
    let old = plan("P-1").on(Room::default().model());
    let mut moved = Room::default();
    moved.lamps[3].1.x -= 600.0;
    let other = [
        (Sheet { scale: 40.0, ..plan("P-1") }, "the view was at 1:50"),
        (Sheet { corner: at(30.0, 25.0), ..plan("P-1") }, "the view stands elsewhere on the sheet"),
        (Sheet { look_at: at(3400.0, 2900.0), ..plan("P-1") }, "the view shows another part of the model"),
    ];
    for (sheet, says) in other {
        let found = compare(&sheet.on(Room::default().model()), &old);
        assert_eq!((said(&found.sheets[0]), found.sheets[0].clouds.len()), (vec![says], 0));
        let found = compare(&sheet.on(moved.model()), &old);
        assert_eq!((said(&found.sheets[0]), found.sheets[0].clouds.len()), (vec![says, "LAMP L-4 moved 600 mm to the left"], 1));
    }
    // Where the drawing lies in the model shows nowhere.
    let far = Sheet { look_at: at(93000.0, 3000.0), ..plan("P-1") }.on(moved.model().at(at(90000.0, 0.0)));
    assert_eq!(said(&compare(&far, &old).sheets[0]), ["LAMP L-4 moved 600 mm to the left"]);
}

#[test]
fn title_blocks_are_told_without_clouds() {
    let old = plan("P-1").on(Room::default().model());
    let new = Sheet { title: "FLOOR PLAN", ..plan("P-1") }.on(Room::default().model());
    let found = compare(&new, &old);
    let s = &found.sheets[0];
    assert_eq!((said(s), s.clouds.len()), (vec!["title block: 'PLAN' is now 'FLOOR PLAN'"], 0));
    assert_eq!((s.status().as_str(), s.is_changed()), ("P-1: only its title block changed", false));
    // A template of someone else's, which has no layer to know it by.
    let other = |mut d: Drawing| {
        d.layouts[0].sheet.layers.iter_mut().filter(|l| l.name == "TITLE-BLOCK").for_each(|l| l.name = "KOPF".into());
        Issue::new(d)
    };
    let (new, old) = (other(new), other(old));
    assert_eq!(compare_issues(&new, &old, &IssueSpec::default()).unwrap().sheets[0].clouds.len(), 1);
    let spec = IssueSpec { title_area: Some([at(410.0, 60.0), at(340.0, 10.0)]), ..IssueSpec::default() };
    assert_eq!(compare_issues(&new, &old, &spec).unwrap().sheets[0].clouds.len(), 0);
}

#[test]
fn clouds_of_the_issue_before_are_not_compared() {
    let a = plan("P-1").on(Room::default().model());
    let mut room = Room::default();
    room.lamps[0].1.x += 600.0;
    let spec = IssueSpec { revision: "B".into(), ..IssueSpec::default() };
    let b = compare_issues(&Issue::new(plan("P-1").on(room.model())), &by_file(&a), &spec).unwrap().drawing;
    let sheet = &b.layouts[0].sheet;
    let marks: Vec<&str> = sheet.entities.iter().filter_map(|e| match &e.shape {
        Shape::Text { text, .. } if sheet.layers[e.layer].name == "REVISION-CLOUDS" => Some(text.as_str()),
        _ => None,
    }).collect();
    assert_eq!(marks, ["B"]);
    // Issue C starts without them.
    room.name = "OFFICE";
    let c = plan("P-1").on(room.model());
    let found = compare(&c, &b);
    assert_eq!((said(&found.sheets[0]), found.notes.len()), (vec!["text 'STORE' is now 'OFFICE'"], 0));
    // Someone drew theirs on another layer.
    let mut by_hand = a.clone();
    let layer = by_hand.layouts[0].sheet.layers.iter().position(|l| l.name == "TEXT").unwrap();
    by_hand.layouts[0].sheet.push(layer, clouds::cloud(&Rect::new(at(60.0, 60.0), at(90.0, 80.0))));
    let found = compare(&a, &by_hand);
    assert_eq!((said(&found.sheets[0]), found.notes.len()), (vec![], 1));
    assert!(found.notes[0].starts_with("1 outlines that look like revision clouds"), "{:?}", found.notes);
}

#[test]
fn a_layer_in_another_colour_has_no_clouds_but_a_part_in_another_does() {
    let old = plan("P-1").on(Room::default().model());
    let mut new = old.clone();
    new.layers.iter_mut().filter(|l| l.name == "WALLS").for_each(|l| l.color = 3);
    let found = compare(&new, &old);
    assert_eq!(said(&found.sheets[0]), Vec::<&str>::new());
    assert_eq!(found.notes, ["these layers have another colour or line type now, which has no clouds: WALLS"]);
    let mut new = old.clone();
    let walls = new.entities.iter_mut().find(|e| matches!(e.shape, Shape::Path(_))).unwrap();
    walls.ink = super::super::Ink::Index(1);
    let found = compare(&new, &old);
    assert_eq!((said(&found.sheets[0]), found.sheets[0].clouds.len()), (vec!["lines on layer WALLS in another colour or line type"], 1));
}

#[test]
fn drawings_without_sheets_get_their_clouds_in_the_model() {
    let mut new = Room::default();
    new.lamps[0].1.x += 500.0;
    let found = compare(&new.model(), &Room::default().model());
    assert_eq!(said(&found.sheets[0]), ["LAMP L-1 moved 500 mm to the right"]);
    let d = &found.drawing;
    let cloud = d.entities.iter().find(|e| d.layers[e.layer].name == "REVISION-CLOUDS").unwrap();
    let (lo, hi) = cloud.shape.bounds(50.0).unwrap();
    let round = Rect::new(lo, hi);
    assert!(round.holds(at(1300.0, 1300.0)) && round.holds(at(2200.0, 1700.0)) && round.size().max_element() < 2000.0, "{round:?}");
    let e = compare_issues(&Issue::new(new.model()), &by_file(&plan("P-1").on(new.model())), &IssueSpec::default()).unwrap_err();
    assert!(e.to_string().contains("the earlier issue has sheets and the new one has none"), "{e}");
}

#[test]
fn linked_drawings_are_compared_where_both_are_known() {
    let with = |shown: bool, width: f64, at_x: f64| {
        let mut d = Room::default().model();
        let mut plan = Drawing { plot_scale: 50.0, ..Drawing::default() };
        if shown {
            let grid = layer(&mut plan, "GRID", 8);
            plan.push(grid, outline(at(-500.0, -500.0), at(width, 6500.0)));
        }
        let block = Block::new("SITE", DVec2::ZERO, plan, Vec::new()).linked(Link { path: "../site.dwg".into(), ..Link::default() });
        let on = layer(&mut d, "XREF", 7);
        d.push(on, Shape::Insert(Insert::new(Arc::new(block), at(at_x, 0.0))));
        Issue::new(plan_with(d))
    };
    fn plan_with(d: Drawing) -> Drawing {
        plan("P-1").on(d)
    }
    let run = |new: &Issue, old: &Issue| compare_issues(new, old, &IssueSpec::default()).unwrap();
    let same = run(&with(true, 6500.0, 0.0), &with(false, 0.0, 0.0));
    assert_eq!((said(&same.sheets[0]), same.notes.len()), (vec![], 1));
    assert!(same.notes[0].ends_with("only their path: site.dwg"), "{:?}", same.notes);
    let wider = run(&with(true, 6800.0, 0.0), &with(true, 6500.0, 0.0));
    assert_eq!(said(&wider.sheets[0]), ["linked drawing site.dwg changed"]);
    assert_eq!(wider.sheets[0].clouds.len(), 1);
    let moved = run(&with(false, 0.0, 300.0), &with(false, 0.0, 0.0));
    assert_eq!((said(&moved.sheets[0]), moved.sheets[0].clouds.len()), (vec!["linked drawing site.dwg moved 300 mm to the right"], 0));
}

#[test]
fn clouds_share_what_lies_together_and_stay_on_the_paper() {
    let paper = Rect::new(DVec2::ZERO, at(420.0, 297.0));
    let r = |x: f64, y: f64, w: f64, h: f64| Rect::new(at(x, y), at(x + w, y + h));
    let count = |all: &[Rect]| clouds::joined(all.iter().copied(), &paper).len();
    assert_eq!(count(&[r(50.0, 50.0, 10.0, 10.0), r(66.0, 50.0, 10.0, 10.0)]), 1);
    assert_eq!(count(&[r(50.0, 50.0, 10.0, 10.0), r(90.0, 50.0, 10.0, 10.0)]), 2);
    // Two long ones that only come near each other at their ends would make one round a lot of nothing.
    assert_eq!(count(&[r(50.0, 50.0, 100.0, 2.0), r(155.0, 55.0, 2.0, 100.0)]), 2);
    // Chains join whatever order they come in.
    let row: Vec<Rect> = [4, 0, 2, 3, 1].iter().map(|k| r(50.0 + 14.0 * f64::from(*k), 50.0, 8.0, 8.0)).collect();
    assert_eq!(count(&row), 1);
    let edge = clouds::joined([r(0.0, 100.0, 5.0, 5.0), r(415.0, 0.0, 5.0, 5.0)], &paper);
    for c in &edge {
        let (lo, hi) = clouds::cloud(c).bounds(1.0).unwrap();
        assert!(Rect::new(lo, hi).within(&paper), "{lo} {hi}");
        let mark = clouds::mark(c, "B", &paper, |_| true);
        let (lo, hi) = mark[0].bounds(1.0).unwrap();
        assert!(Rect::new(lo, hi).within(&paper) && !Rect::new(lo, hi).meets(c), "{lo} {hi}");
    }
}

#[test]
fn settings_that_make_no_sense_are_refused() {
    let d = Issue::new(Room::default().model());
    let e = compare_issues(&d, &d, &IssueSpec { tolerance: 0.0, ..IssueSpec::default() }).unwrap_err();
    assert!(e.to_string().contains("from 0.01 to 5 mm on paper, got 0"), "{e}");
}

#[test]
fn anagram_attribute_edits_rotated_views_and_paper_xrefs_are_reported() {
    // Swapping digits in a block attribute at the same place must still be caught.
    let with_id = |id: &str| {
        let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
        let on = layer(&mut d, "EQUIP", 7);
        let mut b = Drawing { plot_scale: 50.0, ..Drawing::default() };
        let z = layer(&mut b, "0", 7);
        b.push(z, crate::drawing::sheet::rectangle(at(-200.0, -200.0), at(200.0, 200.0)));
        let block = Block::new("UNIT", DVec2::ZERO, b, vec![AttributeDef::new("TAG", at(0.0, -300.0), 2.5)]);
        d.push(on, Shape::Insert(Insert { values: vec![("TAG".into(), id.into())], ..Insert::new(Arc::new(block), at(1000.0, 1000.0)) }));
        Issue::new(plan("P-1").on(d))
    };
    let swapped = compare_issues(&with_id("D-10"), &with_id("D-01"), &IssueSpec::default()).unwrap();
    assert_eq!(swapped.sheets[0].clouds.len(), 1, "{:?}", swapped.sheets[0].changes);
    assert!(swapped.sheets[0].changes.iter().any(|c| c.what.contains("D-01") && c.what.contains("D-10")), "{:?}", swapped.sheets[0].changes);

    // Paper-space XREFs without content produce an unread note.
    let paper_xref = |with_lines: bool| {
        let mut d = plan("P-1").on(Room::default().model());
        let mut p = Drawing { plot_scale: 1.0, ..Drawing::default() };
        if with_lines {
            let l = layer(&mut p, "0", 7);
            p.push(l, crate::drawing::sheet::rectangle(at(0.0, 0.0), at(40.0, 20.0)));
        }
        let block = Block::new("BORDER", DVec2::ZERO, p, Vec::new()).linked(Link { path: "border.dwg".into(), ..Link::default() });
        let mut stamp = Drawing { plot_scale: 1.0, ..Drawing::default() };
        let l = layer(&mut stamp, "XREF", 7);
        stamp.push(l, Shape::Insert(Insert::new(Arc::new(block), at(300.0, 20.0))));
        d.put_on_sheet(0, &stamp).unwrap();
        Issue::new(d)
    };
    let xref_cmp = compare_issues(&paper_xref(true), &paper_xref(false), &IssueSpec::default()).unwrap();
    assert!(xref_cmp.notes.iter().any(|n| n.contains("border.dwg")), "{:?}", xref_cmp.notes);

    // Large-box `any_in` on 1:1 unframed drawings returns quickly without hanging.
    let lines = ink::Lines::new([], &Rect::new(DVec2::ZERO, at(100.0, 100.0)), 0.1);
    assert!(!lines.any_in(&Rect::new(at(-1e6, -1e6), at(1e6, 1e6))));
}
