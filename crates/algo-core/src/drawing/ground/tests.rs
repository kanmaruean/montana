use std::sync::Arc;

use super::*;
use crate::drawing::{
    Block, Fill, Ink, Insert, Layer, Layout, LeaderEnd, LeaderMeets, Letters, Linetype, NotePlace, NotesSpec, Paper, read_dxf,
    render_drawing_png, write_dxf, write_pdf, write_svg,
};

const V: fn(f64, f64) -> DVec2 = DVec2::new;

fn text(at: DVec2, words: &str) -> Shape {
    Shape::Text { at, height: 2.5, text: words.into(), angle: 0.0, align: Align::Center, valign: VAlign::Middle }
}

/// A line across a text, drawn after it, and another text.
fn crossed() -> Drawing {
    let mut d = Drawing { plot_scale: 10.0, ..Drawing::default() };
    let notes = d.layer(Layer::new("NOTES", 7, Linetype::Continuous, 18));
    let walls = d.layer(Layer::new("WALLS", 1, Linetype::Continuous, 25));
    d.push(notes, text(V(0.0, 0.0), "HALL"));
    d.push(walls, Shape::Line(V(-500.0, 0.0), V(500.0, 0.0)));
    d
}

fn notes(points: &[[f64; 2]], texts: &[&str], meets: LeaderMeets, end: LeaderEnd) -> NotesSpec {
    NotesSpec {
        points: points.iter().map(|p| glam::DVec3::new(p[0], p[1], 0.0)).collect(),
        texts: texts.iter().map(|t| t.to_string()).collect(),
        bare: false,
        counts: Vec::new(),
        via: Vec::new(),
        place: NotePlace::Offset(vec![V(20.0, 15.0)]),
        leftward: None,
        flush_left: false,
        lean_deg: 60.0,
        end,
        arrow: 0.0,
        meets,
        gap: None,
        landing: None,
        ink: Ink::ByLayer,
        lineweight: None,
        width: 0.0,
        height: 2.5,
        letters: Letters::default(),
    }
}

fn all() -> Vec<String> {
    vec!["*".into()]
}

fn dxf(d: &Drawing) -> String {
    let mut out = Vec::new();
    write_dxf(d, &mut out).unwrap();
    String::from_utf8(out).unwrap()
}

/// A line without the points in the middle of its straights.
fn corners(line: &[DVec2]) -> Vec<DVec2> {
    let straight = |i: usize| i > 0 && i + 1 < line.len() && (line[i] - line[i - 1]).normalize_or_zero().perp_dot((line[i + 1] - line[i]).normalize_or_zero()).abs() < 1e-9;
    (0..line.len()).filter(|&i| !straight(i)).map(|i| line[i]).collect()
}

/// The entities and objects of a file with their groups.
fn items(file: &str) -> Vec<(String, Vec<(i32, String)>)> {
    let lines: Vec<&str> = file.lines().collect();
    let mut out: Vec<(String, Vec<(i32, String)>)> = Vec::new();
    for [code, value] in lines.as_chunks::<2>().0 {
        let code = code.trim().parse().unwrap();
        if code == 0 {
            out.push((value.to_string(), Vec::new()));
        } else if let Some(last) = out.last_mut() {
            last.1.push((code, value.to_string()));
        }
    }
    out
}

fn first(item: &(String, Vec<(i32, String)>), code: i32) -> &str {
    item.1.iter().find(|g| g.0 == code).map_or("", |g| g.1.as_str())
}

fn read(file: &str) -> Drawing {
    read_dxf(file.as_bytes()).unwrap().drawing
}

#[test]
fn a_background_goes_over_the_drawing_and_under_marks() {
    let mut d = crossed();
    // A mark and a dimension's worth of text that were there first.
    let plain = d.layer(Layer::new("MARKS", 3, Linetype::Continuous, 18));
    d.entities.insert(0, Entity::new(plain, text(V(5.0, 0.0), "2")));
    assert_eq!(d.set_ground(&["note*".into()], Some(Ground::new(None, 0.5).unwrap())), 1);
    let order: Vec<char> = d
        .in_order()
        .iter()
        .map(|e| match &e.shape {
            Shape::Line(..) => 'l',
            _ if e.ground.is_some() => 'g',
            _ => 'm',
        })
        .collect();
    assert_eq!(order, ['l', 'g', 'm']);
    // Taken apart: the line, the background, its text, the mark.
    let flat = d.flat();
    let kinds: Vec<bool> = flat.entities.iter().map(|e| e.ground.is_some()).collect();
    assert_eq!(kinds, [false, true, false, false]);
    let Shape::Fill(Fill { loops, .. }) = &flat.entities[1].shape else { panic!() };
    // Half a letter wider than the text all round.
    let size = text_size("HALL") * 25.0;
    let half = 0.5 * size + 12.5;
    let corners: Vec<DVec2> = loops[0].vertices.iter().map(|v| v.0).collect();
    let want = [-half, V(half.x, -half.y), half, V(-half.x, half.y)];
    assert!(corners.iter().zip(want).all(|(a, b)| a.distance(b) < 1e-9), "{corners:?}");
    // Those of a file stay where they are.
    d.entities.iter_mut().filter_map(|e| e.ground.as_mut()).for_each(|g| g.in_place = true);
    assert!(d.in_order().iter().zip(&d.entities).all(|(a, b)| std::ptr::eq(*a, b)));
    assert!(Ground::new(None, 4.5).is_err() && Ground::new(None, -0.1).is_err());
}

#[test]
fn every_format_hides_the_line_behind_the_words() {
    let line_shows = |d: &Drawing| {
        let mut file = Vec::new();
        render_drawing_png(d, 400, 100, &mut file).unwrap();
        let mut reader = png::Decoder::new(std::io::Cursor::new(file)).read_info().unwrap();
        let mut rgb = vec![0; reader.output_buffer_size()];
        reader.next_frame(&mut rgb).unwrap();
        // The line is the only red on it.
        let red = |x: usize| (0..100).any(|y| rgb[3 * (y * 400 + x)] > rgb[3 * (y * 400 + x) + 1].saturating_add(20));
        [red(40), red(200), red(360)]
    };
    let ground = Some(Ground::new(None, 0.5).unwrap());
    let mut on_sheet = crossed();
    on_sheet.page = Some((V(-500.0, -125.0), V(100.0, 25.0)));
    for mut d in [crossed(), on_sheet] {
        assert_eq!(line_shows(&d), [true; 3]);
        assert_eq!(d.display().lines.len(), 1);
        assert_eq!(d.set_ground(&all(), ground), 1);
        assert_eq!(line_shows(&d), [true, false, true]);
        // The preview has the line in two pieces, up to the background.
        let lines = d.display().lines;
        let x = 0.5 * text_size("HALL").x * 25.0 + 12.5;
        assert_eq!(lines.len(), 2);
        assert!((lines[0].0[1].x + x).abs() < 1e-9 && (lines[1].0[0].x - x).abs() < 1e-9, "{lines:?}");
        // In the SVG and the PDF the white comes after the line and before the words.
        let mut svg = Vec::new();
        write_svg(&d, &mut svg).unwrap();
        let svg = String::from_utf8(svg).unwrap();
        let body = &svg[svg.find("<g ").unwrap()..];
        let (line, white, words) = (body.find("<path d=\"M").unwrap(), body.find("fill=\"#ffffff\"").unwrap(), body.find(">HALL<").unwrap());
        assert!(line < white && white < words);
        let mut pdf = Vec::new();
        write_pdf(&d, "Hall", &mut pdf).unwrap();
        assert!(!pdf.is_empty());
        // And away again.
        d.set_ground(&all(), None);
        assert!(d.entities.iter().zip(&crossed().entities).all(|(a, b)| a == b));
    }
}

#[test]
fn only_what_needs_it_is_written_in_the_newer_format() {
    let mut d = crossed();
    let plain = dxf(&d);
    assert!(plain.contains("AC1015") && !plain.contains("MLEADER"));
    d.set_ground(&all(), Some(Ground::new(None, 0.5).unwrap()));
    let file = dxf(&d);
    assert!(file.contains("AC1024") && !file.contains("MLEADER"));
    assert_eq!(d.newer_texts(), [1, 0]);
    let all_items = items(&file);
    let text = all_items.iter().find(|i| i.0 == "MTEXT").unwrap();
    // A colour of its own would be 1; 3 is that of the drawing area.
    let codes = [90, 63, 45, 441].map(|c| first(text, c));
    assert_eq!(codes, ["3", "256", "1.5", "0"]);
    let place = |kind: &str| all_items.iter().position(|i| i.0 == kind).unwrap();
    assert!(place("LINE") < place("MTEXT"));
    // In a block too, and only once however often that is used.
    let block = Arc::new(Block::new("ROOM", DVec2::ZERO, d.clone(), Vec::new()));
    let mut host = Drawing { plot_scale: 10.0, ..Drawing::default() };
    let zero = host.layer(Layer::new("0", 7, Linetype::Continuous, 25));
    for x in [0.0, 2000.0] {
        host.push(zero, Shape::Insert(Insert::new(Arc::clone(&block), V(x, 0.0))));
    }
    assert_eq!(host.newer_texts(), [1, 0]);
    assert!(dxf(&host).contains("AC1024"));
    assert_eq!(host.flat().entities.iter().filter(|e| e.ground.is_some()).count(), 2);
    // Letters that aren't ASCII are UTF-8 there, and a backslash someone typed stays one.
    let mut d = crossed();
    d.entities[0].shape = self::text(V(0.0, 0.0), "ห้อง Ø5 A\\B");
    assert!(dxf(&d).contains("\\U+0E2B"));
    d.set_ground(&all(), Some(Ground::new(Some(2), 1.0).unwrap()));
    let file = dxf(&d);
    assert!(file.contains("ห้อง %%c5 A\\\\B") && file.contains("Microsoft Sans Serif"), "{file}");
    let back = read(&file);
    let Shape::Styled(t) = &back.entities.iter().find(|e| e.ground.is_some()).unwrap().shape else { panic!() };
    assert_eq!(t.words(), "ห้อง Ø5 A\\B");
}

#[test]
fn notes_are_multileaders_that_come_back_as_they_were() {
    let kinds = [
        (LeaderMeets::FirstLine, LeaderEnd::Arrow, "1"),
        (LeaderMeets::Middle, LeaderEnd::Dot, "2"),
        (LeaderMeets::Underline, LeaderEnd::Plain, "5"),
        (LeaderMeets::Between, LeaderEnd::Arrow, "6"),
    ];
    for (meets, end, level) in kinds {
        for out in [V(20.0, 15.0), V(-20.0, 15.0)] {
            let mut d = Drawing { plot_scale: 10.0, ..Drawing::default() };
            let mut spec = notes(&[[0.0, 0.0], [90.0, 0.0]], &["FIRST LINE\nAND A LONGER SECOND"], meets, end);
            spec.counts = vec![2];
            spec.place = NotePlace::Offset(vec![out]);
            d.add_notes(&spec).unwrap();
            let before = d.flat().into_owned();
            assert_eq!(d.set_multileaders(&["NOTES".into()], true), 1);
            assert_eq!(d.newer_texts(), [0, 1]);
            // Nothing looks different.
            assert_eq!(d.flat().entities.len(), before.entities.len());
            let file = dxf(&d);
            let all_items = items(&file);
            assert!(!all_items.iter().any(|i| i.0 == "LEADER" || i.0 == "MTEXT"));
            let leader = all_items.iter().find(|i| i.0 == "MULTILEADER").unwrap();
            let left = &leader.1.iter().rfind(|g| g.0 == 173).unwrap().1;
            assert_eq!([left.as_str(), first(leader, 95)], [level; 2]);
            // Its style is in the file, and says the same.
            let style = first(leader, 343);
            assert!(!style.is_empty() && file.contains("ACAD_MLEADERSTYLE"));
            let styles: Vec<_> = all_items.iter().filter(|i| i.0 == "MLEADERSTYLE").collect();
            assert_eq!(styles.len(), 2);
            assert_eq!([first(styles[1], 174), first(styles[1], 342)], [level, style]);

            // Back again: the same leaders, tip by tip, and the text in the same place.
            let back = read(&file);
            let Shape::Note(n) = &back.entities[0].shape else { panic!("{:?}", back.entities[0].shape) };
            assert!(n.is_multileader() && n.tips.len() == 2 && n.end == end);
            let Shape::Note(old) = &d.entities[0].shape else { panic!() };
            let laid = old.laid_out(10.0, Letters::default());
            let given = n.given.as_ref().unwrap();
            for (a, b) in given.leaders.iter().zip(&laid.leaders).skip(1) {
                let (a, b) = (corners(a), corners(b));
                assert!(a.len() == b.len() && a.iter().zip(&b).all(|(p, q)| p.distance(*q) < 1e-6), "{a:?} {b:?}");
            }
            assert!(given.joint.unwrap().end.distance(laid.end) < 1e-6);
            assert_eq!(n.text, "FIRST LINE\nAND A LONGER SECOND");
            let (lo, hi) = given.text.as_ref().unwrap().bounds().unwrap();
            let room = before.entities.iter().find_map(|e| Room::of(&e.shape, 10.0, Letters::default()));
            let room = room.unwrap_or_else(|| Room::of(&d.entities[0].shape.drawn_in(10.0, Letters::default())[..].iter().find(|s| matches!(s, Shape::Text { .. })).unwrap().clone(), 10.0, Letters::default()).unwrap());
            assert!((lo.y - room.lo.y).abs() < 1.0 && (hi.y - room.hi.y).abs() < 1.0, "{lo} {hi} {room:?}");
            // Written and read once more nothing changes, landing and dogleg direction survive, and it can be a text beside its leaders again.
            let second = dxf(&back);
            assert_eq!(dxf(&read(&second)), second);
            let second_items = items(&second);
            let second_ml = second_items.iter().find(|i| i.0 == "MULTILEADER").unwrap();
            let second_landing: f64 = second_ml.1.iter().find(|g| g.0 == 41).unwrap().1.parse().unwrap();
            assert!(second_landing > 20.0, "{meets:?} {end:?} landing collapsed to {second_landing}");
            assert_eq!(second_ml.1.iter().rfind(|g| g.0 == 291).unwrap().1, "1");
            let mut apart = back.clone();
            assert_eq!(apart.set_multileaders(&all(), false), 1);
            let file = dxf(&apart);
            assert!(file.contains("AC1015") && file.contains("LEADER") && !file.contains("MULTILEADER"));
        }
    }
}

#[test]
fn in_place_backgrounds_stay_in_place_and_leftward_underline_keeps_dogleg() {
    // Leftward underlined multileader preserves landing and -X dogleg direction across round-trip.
    let mut d = Drawing { plot_scale: 10.0, ..Drawing::default() };
    let mut spec = notes(&[[0.0, 0.0]], &["LEFT NOTE"], LeaderMeets::Underline, LeaderEnd::Arrow);
    spec.place = NotePlace::Offset(vec![V(-20.0, 15.0)]);
    d.add_notes(&spec).unwrap();
    assert_eq!(d.set_multileaders(&["NOTES".into()], true), 1);
    let back = read(&dxf(&d));
    let second = dxf(&back);
    let second_items = items(&second);
    let ml = second_items.iter().find(|i| i.0 == "MULTILEADER").unwrap();
    let landing: f64 = ml.1.iter().find(|g| g.0 == 41).unwrap().1.parse().unwrap();
    assert!(landing > 15.0, "landing={landing}");
    // Inside LEADER{, group 11 is the dogleg direction x-component (-1.0 for leftward).
    let leader_start = ml.1.iter().position(|g| g.0 == 302 && g.1 == "LEADER{").unwrap();
    let dogleg_x: f64 = ml.1[leader_start..].iter().find(|g| g.0 == 11).unwrap().1.parse().unwrap();
    assert!(dogleg_x < -0.9, "expected leftward dogleg, got {dogleg_x}");

    // Imported in_place background stays at level 0 when another entity gets a background.
    let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let layer = d.layer(Layer::new("NOTES", 7, Linetype::Continuous, 25));
    let mut imported = Entity::new(layer, Shape::Text { at: V(0.0, 0.0), height: 3.0, text: "IMPORTED".into(), angle: 0.0, align: Align::Left, valign: VAlign::Base });
    imported.ground = Some(Ground { in_place: true, ..Ground::new(None, Ground::USUAL).unwrap() });
    d.entities.push(imported);
    d.push(layer, Shape::Line(V(0.0, 0.0), V(20.0, 0.0)));
    let mut added = Entity::new(layer, Shape::Text { at: V(50.0, 0.0), height: 3.0, text: "NEW".into(), angle: 0.0, align: Align::Left, valign: VAlign::Base });
    added.ground = Some(Ground::new(None, Ground::USUAL).unwrap());
    d.entities.push(added);
    let order = d.in_order();
    assert!(matches!(order[0].shape, Shape::Text { ref text, .. } if text == "IMPORTED"));
    assert!(matches!(order[1].shape, Shape::Line(..)));
    assert!(matches!(order[2].shape, Shape::Text { ref text, .. } if text == "NEW"));
}

#[test]
fn a_simple_arrow_note_looks_the_same_as_a_multileader() {
    for out in [V(12.0, 12.0), V(-12.0, 8.0), V(0.0, 15.0)] {
        for words in ["STEEL", "STEEL\nPAINTED"] {
            let shape = Shape::Leader { tip: V(10.0, 20.0), out, height: 4.0, text: words.into() };
            let note = Shape::Note(Box::new(shape.as_note().unwrap()));
            let (a, b) = (shape.drawn_in(5.0, Letters::default()), note.drawn_in(5.0, Letters::default()));
            let lines = |all: &[Shape]| -> Vec<DVec2> { all.iter().filter(|s| !matches!(s, Shape::Text { .. })).flat_map(|s| s.outlines(0.0)).flat_map(|o| o.0).collect() };
            let (la, lb) = (lines(&a), lines(&b));
            assert!(la.len() == lb.len() && la.iter().zip(&lb).all(|(p, q)| p.distance(*q) < 1e-9), "{la:?} {lb:?}");
            let room = |all: &[Shape]| all.iter().find_map(|s| Room::of(s, 5.0, Letters::default())).unwrap();
            let (ra, rb) = (room(&a), room(&b));
            assert!(ra.lo.distance(rb.lo) < 1e-9 && ra.hi.distance(rb.hi) < 1e-9);
        }
    }
}

#[test]
fn dimensions_keep_their_line_over_the_background() {
    let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let on = d.layer(Layer::new("DIMENSIONS", 7, Linetype::Continuous, 18));
    let style = crate::drawing::DimStyle { ends: crate::drawing::Ends::Tick, decimals: 0, text_height: 2.5, cad: None };
    let dimension = Dimension::Linear {
        stations: vec![V(0.0, 0.0), V(40.0, 0.0), V(90.0, 0.0)],
        dir: DVec2::X,
        line: V(0.0, 0.0),
        out: V(0.0, 10.0),
        times: 1.0,
        texts: Vec::new(),
        style,
    };
    d.push(on, Shape::Dimension(dimension));
    d.set_ground(&all(), Some(Ground::new(None, 2.0).unwrap()));
    let flat = d.flat();
    let line = flat.entities.iter().find_map(|e| match &e.shape {
        Shape::Line(a, b) if a.y == b.y => Some(a.y),
        _ => None,
    });
    for e in flat.entities.iter().filter(|e| e.ground.is_some()) {
        let (lo, _) = e.shape.bounds(1.0).unwrap();
        assert!(lo.y >= line.unwrap() - 1e-9, "{lo} {line:?}");
    }
    let file = dxf(&d);
    let all_items = items(&file);
    let style = all_items.iter().find(|i| i.0 == "DIMSTYLE" && first(i, 69) == "1").unwrap();
    assert!(first(style, 2).ends_with("-BACKGROUND"), "{style:?}");
    let users = all_items.iter().filter(|i| i.0 == "DIMENSION" && first(i, 3) == first(style, 2)).count();
    // The text first, in the block that shows it, so that its background is under the line.
    let blocks: Vec<usize> = (0..all_items.len()).filter(|&k| all_items[k].0 == "BLOCK" && first(&all_items[k], 2).starts_with("*D")).collect();
    assert_eq!((users, blocks.len()), (2, 2));
    assert!(blocks.iter().all(|&k| all_items[k + 1].0 == "MTEXT" && first(&all_items[k + 1], 90) == "3"));
    // They come back as what they show, backgrounds included.
    assert_eq!(read(&file).entities.iter().filter(|e| e.ground.is_some()).count(), 2);
}

#[test]
fn what_a_background_hides_is_said() {
    let mut d = Drawing { plot_scale: 10.0, ..Drawing::default() };
    let on = d.layer(Layer::new("NOTES", 7, Linetype::Continuous, 18));
    d.push(on, text(V(0.0, 0.0), "FLOOR SLAB"));
    d.push(on, text(V(150.0, 20.0), "TOP"));
    let ground = Some(Ground::new(None, 0.5).unwrap());
    assert!(d.hidden_by_grounds().is_empty());
    d.set_ground(&all(), ground);
    assert_eq!(d.hidden_by_grounds(), ["the background of `TOP` hides part of the text `FLOOR SLAB`"]);
    // Without a background the other is drawn over it, and nothing is lost.
    d.entities[0].ground = None;
    assert!(d.hidden_by_grounds().is_empty());
    // A leader that ends on a label goes over the label's background, but not over another note's.
    let mut d = Drawing { plot_scale: 10.0, ..Drawing::default() };
    d.push(0, text(V(0.0, 0.0), "FLOOR SLAB"));
    d.layer(Layer::new("NOTES", 7, Linetype::Continuous, 18));
    d.add_notes(&notes(&[[0.0, 0.0], [150.0, 60.0]], &["MESH", "SCREED"], LeaderMeets::FirstLine, LeaderEnd::Dot)).unwrap();
    d.set_ground(&all(), ground);
    let said = d.hidden_by_grounds();
    assert!(said.iter().all(|s| !s.contains("`FLOOR SLAB` hides")), "{said:?}");
    // Texts on the drawing's sheets are looked at on their own.
    let sheet = Layout { name: "S-1".into(), paper: Paper::from_name("A4").unwrap(), sheet: Drawing::default(), viewports: Vec::new(), plotting: None };
    let mut sheets = Drawing { layouts: vec![sheet], ..Drawing::default() };
    let sheet = &mut sheets.layouts[0].sheet;
    let on = sheet.layer(Layer::new("NOTES", 7, Linetype::Continuous, 18));
    sheet.push(on, text(V(20.0, 20.0), "ONE"));
    sheet.push(on, text(V(22.0, 20.0), "TWO"));
    assert_eq!(sheets.set_ground(&all(), ground), 2);
    assert_eq!(sheets.hidden_by_grounds().len(), 1);
    assert_eq!(sheets.text_layers(), ["NOTES"]);
}

#[test]
fn a_line_of_a_file_becomes_a_paragraph_in_its_place() {
    let line = |more: &str| format!("0\nSECTION\n2\nENTITIES\n0\nTEXT\n8\nROOMS\n10\n5\n20\n7\n30\n0\n40\n3\n1\nROOM {{2}} %%c5\n50\n30\n41\n0.8\n51\n10\n{more}0\nENDSEC\n0\nEOF\n");
    for more in ["", "72\n1\n11\n40\n21\n50\n31\n0\n73\n2\n", "72\n2\n11\n40\n21\n50\n31\n0\n"] {
        let before = read(&line(more));
        let mut after = before.clone();
        assert_eq!(after.set_ground(&all(), Some(Ground::new(None, 0.5).unwrap())), 1);
        let (Shape::Styled(a), Shape::Styled(b)) = (&before.entities[0].shape, &after.entities[0].shape) else { panic!() };
        assert!(!a.is_paragraph() && b.is_paragraph() && a.words() == b.words());
        let (ra, rb) = (Room::of_styled(a).unwrap(), Room::of_styled(b).unwrap());
        assert!(ra.lo.distance(rb.lo) < 0.3 && ra.hi.distance(rb.hi) < 0.3, "{more}: {ra:?} {rb:?}");
        let (x, y) = (&a.runs()[0], &b.runs()[0]);
        assert_eq!((x.oblique, x.letters.width, x.height), (y.oblique, y.letters.width, y.height));
        assert!(dxf(&after).contains("ROOM \\{2\\} %%c5"));
    }
}

#[test]
fn backgrounds_of_files_keep_their_colour_and_place() {
    let text = |x: f64, more: &str| format!("0\nMTEXT\n8\n0\n10\n{x}\n20\n0\n30\n0\n40\n2\n41\n30\n71\n1\n1\nHALL\n7\nStandard\n{more}");
    let line = "0\nLINE\n8\n0\n10\n0\n20\n0\n11\n90\n21\n0\n";
    let bodies = [
        text(0.0, "90\n3\n63\n256\n45\n1.2\n441\n0\n"),
        text(40.0, "90\n1\n63\n2\n45\n1.5\n"),
        text(80.0, "90\n1\n63\n7\n421\n16711680\n45\n9\n"),
        line.to_string(),
        text(120.0, "90\n0\n"),
    ];
    let file = format!("0\nSECTION\n2\nENTITIES\n{}0\nENDSEC\n0\nEOF\n", bodies.concat());
    let d = read(&file);
    let got: Vec<Option<(Option<u8>, f64)>> = d.entities.iter().map(|e| e.ground.map(|g| (g.color, (g.margin * 1e6).round() / 1e6))).collect();
    assert_eq!(got, [Some((None, 0.2)), Some((Some(2), 0.5)), Some((Some(1), 0.5)), None, None]);
    // The line after them still runs over them, as in the file.
    assert!(matches!(d.in_order()[3].shape, Shape::Line(..)));
    // One that is wrapped is as wide as it is wrapped to.
    let flat = d.flat();
    let (lo, hi) = flat.entities.iter().find(|e| e.ground.is_some()).unwrap().shape.bounds(1.0).unwrap();
    assert!((lo.x + 0.4).abs() < 0.3 && (hi.x - 30.4).abs() < 1e-9, "{lo} {hi}");
    let again = read(&dxf(&d));
    assert_eq!(dxf(&again), dxf(&read(&dxf(&again))));
}

#[test]
fn a_line_is_cut_at_a_background() {
    let square = [V(0.0, 0.0), V(2.0, 0.0), V(2.0, 2.0), V(0.0, 2.0)];
    assert_eq!(inside(&square, V(-1.0, 1.0), V(3.0, 1.0)), Some([0.25, 0.75]));
    assert_eq!(inside(&square, V(1.0, 1.0), V(3.0, 1.0)), Some([0.0, 0.5]));
    assert_eq!(inside(&square, V(0.5, 0.5), V(1.5, 0.5)), Some([0.0, 1.0]));
    assert_eq!(inside(&square, V(-1.0, 3.0), V(3.0, 3.0)), None);
    assert_eq!(inside(&square, V(-1.0, 1.5), V(1.0, 3.5)), None);
    assert!(overlap(&square, &square.map(|p| p + V(1.9, 0.0))));
    assert!(!overlap(&square, &square.map(|p| p + V(2.0, 0.0))));
}
