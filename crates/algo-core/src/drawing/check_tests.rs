use std::sync::Arc;

use super::super::layout_tests::viewport;
use super::super::*;
use super::*;

const LAYER: &str = "NOTES";

fn model() -> Drawing {
    Drawing { plot_scale: 50.0, ..Drawing::default() }
}

fn layer(d: &mut Drawing, name: &str) -> usize {
    d.layer(Layer::new(name, 7, Linetype::Continuous, 25))
}

/// Text 2.5 mm high on paper, its middle at a point.
fn text(d: &mut Drawing, on: &str, at: (f64, f64), words: &str) {
    let on = layer(d, on);
    let shape = Shape::Text { at: at.into(), height: 2.5, text: words.into(), angle: 0.0, align: Align::Center, valign: VAlign::Middle };
    d.push(on, shape);
}

/// A box 400 wide with an ID.
fn device(name: &str) -> Block {
    let mut d = model();
    let zero = layer(&mut d, "0");
    d.push(zero, sheet::rectangle(DVec2::splat(-200.0), DVec2::splat(200.0)));
    Block::new(name, DVec2::ZERO, d, vec![AttributeDef { valign: VAlign::Top, ..AttributeDef::new("ID", DVec2::new(-200.0, -260.0), 2.0) }])
}

fn put(d: &mut Drawing, name: &str, at: (f64, f64), id: &str) {
    let on = layer(d, "EQUIPMENT");
    let values = if id.is_empty() { Vec::new() } else { vec![("ID".into(), id.into())] };
    d.push(on, Shape::Insert(Insert { values, ..Insert::new(Arc::new(device(name)), at.into()) }));
}

fn mark(d: &mut Drawing, at: (f64, f64), number: &str, on: &str) {
    let symbol = elevation_symbol(&[Pointer { number, sheet: on, angle_deg: 90.0 }], 6.0, MarkSizes::default(), Letters::default()).unwrap();
    d.add_symbol(symbol, at.into(), &symbol_layer("SYMBOLS"));
}

fn title(d: &mut Drawing, at: (f64, f64), number: &str, on: &str) {
    let symbol = title_symbol(number, on, "FRONT WALL", "SCALE 1:50", &TitleSizes::of(4.0), Letters::default()).unwrap();
    d.add_symbol(symbol, at.into(), &symbol_layer("SYMBOLS"));
}

/// An A3 sheet with a viewport of 200 x 200 mm at a scale, looking at a point.
fn sheet_of(d: &mut Drawing, name: &str, look_at: (f64, f64), scale: f64, frozen: &[&str]) {
    let hidden = frozen.iter().map(|f| f.to_string()).collect();
    let window = Viewport { frozen: hidden, ..viewport(DVec2::splat(20.0), DVec2::splat(200.0), look_at.into(), scale) };
    d.add_layout(Layout::new(name, Paper::from_name("A3").unwrap(), None, &[], vec![window]).unwrap()).unwrap();
}

fn check(d: &Drawing, spec: &CheckSpec) -> DrawingCheck {
    check_drawing(&[d], spec).unwrap()
}

fn problems(c: &DrawingCheck) -> Vec<(Problem, &str, &str)> {
    c.findings.iter().map(|f| (f.problem, f.what.as_str(), f.with.as_str())).collect()
}

fn lines(c: &DrawingCheck) -> Vec<String> {
    c.findings.iter().map(|f| c.line(f)).collect()
}

fn words(w: &[&str]) -> Vec<String> {
    w.iter().map(|w| w.to_string()).collect()
}

#[test]
fn text_is_held_against_marks_equipment_and_other_text() {
    let mut d = model();
    put(&mut d, "SPEAKER", (0.0, 0.0), "SP-01");
    text(&mut d, LAYER, (300.0, 100.0), "ON BRACKET");
    mark(&mut d, (3000.0, 0.0), "2", "");
    text(&mut d, LAYER, (3000.0, 200.0), "KEEP CLEAR");
    title(&mut d, (2000.0, -3000.0), "2", "");
    text(&mut d, LAYER, (-3000.0, 0.0), "FIRST NOTE");
    text(&mut d, LAYER, (-2900.0, 60.0), "SECOND NOTE");
    let c = check(&d, &CheckSpec::default());
    use Problem::*;
    let expected = [(TextOverMark, "KEEP CLEAR", "2"), (TextOverEquipment, "ON BRACKET", "SPEAKER SP-01"), (TextOverText, "FIRST NOTE", "SECOND NOTE")];
    assert_eq!(problems(&c), expected, "{:?}", lines(&c));
    assert!(c.not_checked.is_empty(), "{:?}", c.not_checked);
    // The boxes round them are on the drawing, at its scale.
    let boxes = c.marked.entities.iter().filter(|e| c.marked.layers[e.layer].name == MARKED).count();
    assert_eq!((boxes, c.marked.entities.len()), (6, d.entities.len() + 6));
    let (lo, hi) = c.marked.bounds().unwrap();
    let (was_lo, was_hi) = d.bounds().unwrap();
    assert!((lo - was_lo).abs().max_element() < 500.0 && (hi - was_hi).abs().max_element() < 500.0);
}

#[test]
fn a_good_drawing_gives_nothing() {
    let mut d = model();
    // A name in the middle of what it names, beside another, and an ID close under its block.
    put(&mut d, "DESK", (0.0, 0.0), "");
    text(&mut d, LAYER, (0.0, 0.0), "D");
    put(&mut d, "SPEAKER", (1000.0, 0.0), "SP-01");
    put(&mut d, "RACK", (2000.0, 0.0), "");
    text(&mut d, LAYER, (2700.0, 0.0), "RACK 1");
    // Lines of text as close as in a paragraph, and one text twice.
    text(&mut d, LAYER, (0.0, 3000.0), "ONE");
    text(&mut d, LAYER, (0.0, 3000.0 - 2.5 * 5.0 / 3.0 * 50.0), "TWO");
    text(&mut d, LAYER, (5000.0, 0.0), "SAME");
    text(&mut d, LAYER, (5000.0, 0.0), "SAME");
    // Only the box round this turned text reaches the next.
    let on = layer(&mut d, LAYER);
    d.push(on, Shape::Text { at: DVec2::new(-3000.0, 0.0), height: 2.5, text: "ALONG THE STAIR".into(), angle: 0.8, align: Align::Center, valign: VAlign::Middle });
    text(&mut d, LAYER, (-2300.0, -300.0), "UP");
    let c = check(&d, &CheckSpec::default());
    assert!(c.findings.is_empty() && c.not_checked.is_empty(), "{:?} {:?}", lines(&c), c.not_checked);
    assert!(c.report.iter().any(|r| r.starts_with("1 text lies on one that says the same")), "{:?}", c.report);
}

#[test]
fn sheets_are_looked_at_as_they_plot() {
    let mut d = model();
    put(&mut d, "SPEAKER", (0.0, 0.0), "SP-01");
    text(&mut d, "CEILING", (150.0, 0.0), "PENDANT");
    // One text for 1:50 and one for 1:200, apart on their own sheets.
    text(&mut d, LAYER, (0.0, 2000.0), "LOW VOLTAGE");
    sheet_of(&mut d, "A-1", (0.0, 0.0), 50.0, &["CEILING"]);
    assert_eq!(lines(&check(&d, &CheckSpec::default())), [""; 0]);
    sheet_of(&mut d, "A-2", (0.0, 0.0), 50.0, &[]);
    sheet_of(&mut d, "A-3", (0.0, 0.0), 25.0, &["NOTES"]);
    sheet_of(&mut d, "A-4", (90000.0, 0.0), 50.0, &[]);
    // Found where it shows, once, on the paper of the first sheet that has it.
    let c = check(&d, &CheckSpec::default());
    assert_eq!(lines(&c), ["A-2 at 120, 120 mm: \"PENDANT\" runs over SPEAKER SP-01 (also on A-3)"]);
    let at = &c.findings[0].at;
    assert_eq!((at[0].sheet, at[1].sheet), (1, 2));
    // The middle of the viewport is the model's origin.
    assert!(at.iter().all(|a| a.model.unwrap().length() < 100.0), "{at:?}");
    let on = |n: usize| c.marked.layouts[n].sheet.entities.len();
    assert_eq!([on(0), on(1), on(2), on(3)], [0, 2, 2, 0]);
    // What is on the paper covers what is seen through the viewport.
    let mut stamp = Drawing { plot_scale: 1.0, ..Drawing::default() };
    text(&mut stamp, LAYER, (120.0, 123.0), "FOR APPROVAL");
    d.put_on_sheet(0, &stamp).unwrap();
    let c = check(&d, &CheckSpec::default());
    assert_eq!(c.line(&c.findings[0]), "A-1 at 120, 123 mm: \"FOR APPROVAL\" runs over SPEAKER SP-01");
    assert_eq!(c.findings.len(), 2);
}

#[test]
fn a_turned_view_is_checked_as_it_lies_on_the_paper() {
    let mut d = model();
    put(&mut d, "SPEAKER", (4000.0, 0.0), "SP-01");
    text(&mut d, LAYER, (4000.0, 180.0), "BRACKET");
    let window = Viewport { turn: 0.5 * std::f64::consts::PI, ..viewport(DVec2::splat(20.0), DVec2::splat(200.0), DVec2::ZERO, 50.0) };
    d.add_layout(Layout::new("A-1", Paper::from_name("A3").unwrap(), None, &[], vec![window]).unwrap()).unwrap();
    let c = check(&d, &CheckSpec::default());
    // 80 mm to the right of the middle is now 80 mm above it.
    let [f] = &c.findings[..] else { panic!("{:?}", lines(&c)) };
    let at = f.at[0].middle();
    assert!((at - DVec2::new(116.0, 200.0)).abs().max_element() < 1.0, "{at}");
}

#[test]
fn marks_have_to_point_to_a_view_that_is_there() {
    let mut d = model();
    for (n, (number, sheet)) in [("1", "A-201"), ("01", "a-201"), ("3", "A-201"), ("1", "A-301"), ("5", "-"), ("7", ""), ("8", "A-900"), ("1", "A-20")].into_iter().enumerate() {
        mark(&mut d, (1000.0 * n as f64 - 4000.0, 0.0), number, sheet);
    }
    title(&mut d, (-4000.0, -3000.0), "5", "A-101");
    title(&mut d, (50000.0, 0.0), "1", "A-201");
    title(&mut d, (50000.0, 2000.0), "2", "A-102");
    sheet_of(&mut d, "A-101 Plan", (0.0, 0.0), 50.0, &[]);
    sheet_of(&mut d, "A-201", (50000.0, 0.0), 50.0, &[]);
    sheet_of(&mut d, "A-900", (90000.0, 0.0), 50.0, &[]);
    use Problem::*;
    let c = check(&d, &CheckSpec::default());
    let expected = [(NoSheet, "1/A-301", "A-301"), (NoSheet, "1/A-20", "A-20"), (NoView, "3/A-201", "A-201"), (NoView, "7", "A-101 Plan"), (NoSheet, "2/A-102", "A-102")];
    assert_eq!(problems(&c), expected, "{:?}", lines(&c));
    assert!(c.findings[2].words.ends_with("points to a view that A-201 doesn't have; it has 1, 2"), "{}", c.findings[2].words);
    assert!(c.findings[4].words.contains("the view title \"FRONT WALL\" gives its sheet as A-102"), "{}", c.findings[4].words);
    // A sheet without titles can't tell.
    assert_eq!(c.not_checked, ["whether what the mark 8/A-900 points to is there: sheet A-900 has no view titles with numbers"]);
    // Sheets of others are taken as they are said to be.
    let spec = CheckSpec { other_sheets: words(&["A-3*", "A-20", "A-102"]), ..CheckSpec::default() };
    assert_eq!(problems(&check(&d, &spec)), [(NoView, "3/A-201", "A-201"), (NoView, "7", "A-101 Plan")]);
}

#[test]
fn both_ends_of_a_section_are_one_finding() {
    let mut d = model();
    let section = SectionMark {
        from: DVec2::new(-1000.0, 0.0),
        to: DVec2::new(1000.0, 0.0),
        look: None,
        number: "A",
        sheet: "A-301",
        radius: 6.0,
        sizes: MarkSizes::default(),
        letters: Letters::default(),
    };
    d.add_section_mark(&section, &symbol_layer("SYMBOLS")).unwrap();
    sheet_of(&mut d, "A-101", (0.0, 0.0), 50.0, &[]);
    let c = check(&d, &CheckSpec::default());
    assert_eq!(lines(&c), ["A-101 at 94, 121 mm: the mark A/A-301 points to sheet A-301, which isn't there (and 1 more place there)"]);
    assert_eq!(c.table().lines().count(), 3);
}

#[test]
fn a_sheet_goes_by_the_number_in_its_title_block_too() {
    let mut d = model();
    mark(&mut d, (0.0, 0.0), "1", "A-101");
    title(&mut d, (0.0, -2000.0), "1", "A-101");
    sheet_of(&mut d, "Layout1", (0.0, 0.0), 50.0, &[]);
    assert_eq!(problems(&check(&d, &CheckSpec::default())), [(Problem::NoSheet, "1/A-101", "A-101")]);
    let mut frame = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let zero = layer(&mut frame, "0");
    frame.push(zero, sheet::rectangle(DVec2::ZERO, DVec2::new(50.0, 20.0)));
    let tags = ["DRAWING_NO", "PROJECT", "DATE"].map(|t| AttributeDef::new(t, DVec2::splat(5.0), 3.0));
    let block = Block::new("FRAME", DVec2::ZERO, frame, tags.to_vec());
    let mut stamp = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let zero = layer(&mut stamp, "0");
    let values = vec![("DRAWING_NO".into(), "A-101".into())];
    stamp.push(zero, Shape::Insert(Insert { values, ..Insert::new(Arc::new(block), DVec2::new(300.0, 20.0)) }));
    d.put_on_sheet(0, &stamp).unwrap();
    assert_eq!(lines(&check(&d, &CheckSpec::default())), [""; 0]);
}

#[test]
fn numbers_are_compared_as_people_do() {
    let same = |a: &str, b: &str| plainly(a) == plainly(b);
    assert!(same("A 01", "a-1") && same("AV-101", "AV101") && same("3", "03") && same("0", "00") && same("S_2", "S-2"));
    assert!(!same("A-10", "A-101") && !same("A-1.2", "A-12") && !same("A-1-2", "A-12") && !same("A", "B") && !same("1", "A1"));
}

/// Two kinds on two sheets, one of them noted on the first.
fn unnoted() -> Drawing {
    let mut d = model();
    put(&mut d, "SENSOR", (0.0, 0.0), "");
    put(&mut d, "SENSOR", (2000.0, 0.0), "");
    put(&mut d, "CAMERA-FRONT", (0.0, 2000.0), "");
    put(&mut d, "SENSOR", (50000.0, 0.0), "");
    let on = layer(&mut d, LAYER);
    d.push(on, Shape::Leader { tip: DVec2::new(2200.0, 0.0), out: DVec2::splat(10.0), height: 2.5, text: "SMOKE SENSOR, 2 OFF".into() });
    sheet_of(&mut d, "A-1", (0.0, 0.0), 50.0, &[]);
    sheet_of(&mut d, "A-2", (50000.0, 0.0), 50.0, &[]);
    d
}

#[test]
fn equipment_needs_a_note_where_it_is_asked_for() {
    let d = unnoted();
    let with = |notes_for: NotesFor| {
        let c = check(&d, &CheckSpec { notes_for, ..CheckSpec::default() });
        assert!(c.findings.iter().all(|f| f.problem == Problem::NoNote));
        c.findings.iter().map(|f| format!("{} {}", c.sheets[f.at[0].sheet], f.what)).collect::<Vec<_>>()
    };
    assert_eq!(with(NotesFor::Sheet), ["A-1 CAMERA", "A-2 SENSOR"]);
    assert_eq!(with(NotesFor::View), ["A-1 CAMERA", "A-2 SENSOR"]);
    assert_eq!(with(NotesFor::Set), ["A-1 CAMERA"]);
    assert_eq!(with(NotesFor::Each), ["A-1 CAMERA", "A-1 SENSOR", "A-2 SENSOR"]);
    assert_eq!(with(NotesFor::Nothing), [""; 0]);
    // The symbol in a legend says what it is, on whichever sheet that is.
    let mut d = d;
    let mut legend = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let on = layer(&mut legend, "TABLE");
    let small = Insert { scale: DVec2::splat(0.02), ..Insert::new(Arc::new(device("CAMERA-TOP")), DVec2::new(300.0, 100.0)) };
    legend.push(on, Shape::Insert(small));
    text(&mut legend, LAYER, (330.0, 100.0), "CAMERA");
    d.put_on_sheet(1, &legend).unwrap();
    assert_eq!(problems(&check(&d, &CheckSpec::default())), [(Problem::NoNote, "SENSOR", "")]);
}

/// One note can say what several things are, though its leader leads to one of them.
#[test]
fn a_note_that_names_the_model_is_one_wherever_it_stands() {
    let mut d = model();
    put(&mut d, "ACME CAM-12 FRONT", (0.0, 0.0), "");
    put(&mut d, "SCREEN", (0.0, -2000.0), "");
    text(&mut d, LAYER, (4000.0, 0.0), "SCREEN WALL:\n(1X) CAMERA\nMODEL: ACME CAM-12, WHITE");
    assert_eq!(problems(&check(&d, &CheckSpec::default())), [(Problem::NoNote, "SCREEN", "")]);
    let each = CheckSpec { notes_for: NotesFor::Each, ..CheckSpec::default() };
    assert_eq!(check(&d, &each).findings.len(), 2);
}

#[test]
fn blocks_that_are_not_known_to_be_equipment_are_named() {
    let mut d = model();
    let on = layer(&mut d, "0");
    let mut door = device("DOOR");
    door.attributes.clear();
    d.push(on, Shape::Insert(Insert::new(Arc::new(door), DVec2::ZERO)));
    text(&mut d, LAYER, (200.0, 0.0), "EXIT");
    let c = check(&d, &CheckSpec::default());
    assert!(c.findings.is_empty());
    assert!(matches!(&c.not_checked[..], [line] if line.contains(": DOOR (1);")), "{:?}", c.not_checked);
    let c = check(&d, &CheckSpec { equipment: words(&["DOOR*"]), ..CheckSpec::default() });
    assert_eq!((problems(&c), c.not_checked.len()), (vec![(Problem::TextOverEquipment, "EXIT", "DOOR")], 0));
    let c = check(&d, &CheckSpec { equipment: words(&["WINDOW"]), ..CheckSpec::default() });
    assert_eq!(c.not_checked, ["no block on the sheets is called WINDOW"]);
}

#[test]
fn findings_that_are_all_right_can_be_left_out() {
    let mut d = model();
    put(&mut d, "SPEAKER", (0.0, 0.0), "SP-01");
    text(&mut d, LAYER, (300.0, 0.0), "WALL A");
    put(&mut d, "SPEAKER", (3000.0, 0.0), "SP-02");
    text(&mut d, LAYER, (3300.0, 0.0), "WALL B");
    let with = |ignore: &[&str]| check(&d, &CheckSpec { ignore: words(ignore), ..CheckSpec::default() });
    assert_eq!(with(&[]).findings.len(), 2);
    let c = with(&["*SP-01 | wall *", "NOTHING"]);
    assert_eq!(problems(&c), [(Problem::TextOverEquipment, "WALL B", "SPEAKER SP-02")]);
    assert!(c.report.contains(&"`*SP-01 | wall *` left out 1 finding".to_string()) && c.report.contains(&"`NOTHING` left out 0 findings".to_string()), "{:?}", c.report);
    assert!(with(&["WALL*"]).findings.is_empty());
    let bad = check_drawing(&[&d], &CheckSpec { ignore: words(&["A | B | C"]), ..CheckSpec::default() });
    assert!(bad.unwrap_err().to_string().contains("two names with `|` between them"));
}

/// A reference is somebody else's drawing: what is wrong in it is theirs, but notes over it are not.
#[test]
fn references_are_not_checked_themselves() {
    let mut plan = model();
    text(&mut plan, "TEXT", (0.0, 0.0), "HALL");
    text(&mut plan, "TEXT", (50.0, 30.0), "ROOM 1");
    mark(&mut plan, (3000.0, 0.0), "1", "S-9");
    let plan = Block::new("PLAN", DVec2::ZERO, plan, Vec::new()).linked(Link { path: "plan.dwg".into(), ..Link::default() });
    let mut d = model();
    let on = layer(&mut d, "0");
    d.push(on, Shape::Insert(Insert::new(Arc::new(plan), DVec2::ZERO)));
    sheet_of(&mut d, "A-1", (0.0, 0.0), 50.0, &[]);
    let c = check(&d, &CheckSpec::default());
    assert!(c.findings.is_empty(), "{:?}", lines(&c));
    assert!(c.report.contains(&"1 mark is in external references; where those point was not looked at".to_string()), "{:?}", c.report);
    text(&mut d, LAYER, (3000.0, 150.0), "NEW DOOR");
    assert_eq!(problems(&check(&d, &CheckSpec::default())), [(Problem::TextOverMark, "NEW DOOR", "1/S-9")]);
}

/// Every shape of a sheet is known by where it comes from, blocks that are clipped included.
#[test]
fn clipped_blocks_keep_their_origins() {
    let mut d = model();
    let clip = Some(vec![DVec2::splat(-250.0), DVec2::new(0.0, -250.0), DVec2::new(0.0, 250.0), DVec2::new(-250.0, 250.0)]);
    let on = layer(&mut d, "EQUIPMENT");
    for (n, x) in [0.0, 3000.0].into_iter().enumerate() {
        let values = vec![("ID".into(), format!("P-{n}"))];
        d.push(on, Shape::Insert(Insert { values, clip: clip.clone(), ..Insert::new(Arc::new(device("PANEL")), DVec2::new(x, 0.0)) }));
    }
    let (flat, origins) = d.flat_with_origins(&|_| false, None);
    assert_eq!((flat.entities.len(), &flat), (origins.of.len(), &*d.flat()));
    // On the half that is cut away, and on the one that shows.
    text(&mut d, LAYER, (200.0, 100.0), "A");
    text(&mut d, LAYER, (2800.0, 100.0), "B");
    let c = check(&d, &CheckSpec { notes_for: NotesFor::Nothing, ..CheckSpec::default() });
    assert_eq!(problems(&c), [(Problem::TextOverEquipment, "B", "PANEL P-1")]);
}

#[test]
fn drawings_without_sheets_are_checked_alone() {
    let d = unnoted();
    let error = |drawings: &[&Drawing]| check_drawing(drawings, &CheckSpec::default()).unwrap_err().to_string();
    assert!(error(&[&d, &model()]).contains("only when all have sheets"));
    let bad = check_drawing(&[&d], &CheckSpec { tolerance: f64::NAN, ..CheckSpec::default() });
    assert!(bad.unwrap_err().to_string().contains("tolerance_mm"));
    // Two sets with sheets are one, and marks find their way across.
    let (mut plan, mut wall) = (model(), model());
    mark(&mut plan, (0.0, 0.0), "1", "A-2");
    title(&mut wall, (0.0, 0.0), "1", "A-2");
    sheet_of(&mut plan, "A-1", (0.0, 0.0), 50.0, &[]);
    sheet_of(&mut wall, "A-2", (0.0, 0.0), 50.0, &[]);
    assert_eq!(check(&plan, &CheckSpec::default()).findings.len(), 1);
    assert_eq!(lines(&check_drawing(&[&plan, &wall], &CheckSpec::default()).unwrap()), [""; 0]);
}

#[test]
fn bare_legend_symbols_and_large_texts_and_model_views_behave_cleanly() {
    // A bare legend symbol (as made by `equipment_list` with attributes suppressed) still counts.
    let mut d = unnoted();
    let mut legend = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let on = layer(&mut legend, "TABLE");
    let cam = Arc::new(device("CAMERA-TOP"));
    let own = (0..cam.attributes.len()).map(|n| (n, None)).collect();
    legend.push(on, Shape::Insert(Insert { scale: DVec2::splat(0.02), own, ..Insert::new(cam, DVec2::new(300.0, 100.0)) }));
    d.put_on_sheet(1, &legend).unwrap();
    assert_eq!(problems(&check(&d, &CheckSpec::default())), [(Problem::NoNote, "SENSOR", "")]);

    // Model-space `NoView` lists only views belonging to the target sheet.
    let mut m = model();
    title(&mut m, (0.0, 0.0), "1", "A-101");
    title(&mut m, (0.0, -2000.0), "2", "A-201");
    mark(&mut m, (6000.0, 0.0), "9", "A-101");
    let c = check(&m, &CheckSpec::default());
    assert_eq!(c.findings.len(), 1, "{:?}", lines(&c));
    assert!(c.findings[0].words.ends_with("A-101 doesn't have; it has 1"), "{}", c.findings[0].words);

    // Huge 1:1 text and zero-height text don't hang, overflow or false-positive.
    let mut big = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let l = layer(&mut big, LAYER);
    big.push(l, Shape::Text { at: DVec2::ZERO, height: 50_000.0, text: "SITE PLAN".into(), angle: 0.0, align: Align::Left, valign: VAlign::Base });
    big.push(l, Shape::Text { at: DVec2::new(100.0, 100.0), height: 0.0, text: "ZERO".into(), angle: 0.0, align: Align::Left, valign: VAlign::Base });
    assert!(check(&big, &CheckSpec::default()).findings.is_empty());

    // A text-only mark uses its text position rather than (0, 0).
    let mut tm = model();
    let attrs = [AttributeDef::new("NUMBER", DVec2::ZERO, 2.5), AttributeDef::new("SHEET", DVec2::new(0.0, -150.0), 2.5)];
    let blk = Block::new("TEXT-MARK", DVec2::ZERO, model(), attrs.to_vec());
    let l = layer(&mut tm, "SYMBOLS");
    tm.push(l, Shape::Insert(Insert { values: vec![("NUMBER".into(), "4".into()), ("SHEET".into(), "Z-9".into())], ..Insert::new(Arc::new(blk), DVec2::new(2000.0, 1000.0)) }));
    sheet_of(&mut tm, "A-1", (0.0, 0.0), 50.0, &[]);
    let c = check(&tm, &CheckSpec::default());
    assert_eq!(c.findings.len(), 1);
    assert!(c.findings[0].at[0].middle().x > 100.0, "{:?}", c.findings[0].at[0]);
}
