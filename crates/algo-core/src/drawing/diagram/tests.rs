//! The drawings are checked from their lines and texts alone, not by the grid they were made on.

use glam::DVec2;

use super::super::{Align, Shape, text::text_size};
use super::*;
use crate::random::Rng;

fn rows(lines: &[&str]) -> Vec<Vec<String>> {
    lines.iter().map(|l| l.split('|').map(|c| c.trim().to_string()).collect()).collect()
}

fn spec(devices: &[&str], cables: &[&str]) -> DiagramSpec {
    DiagramSpec { devices: rows(devices), cables: rows(cables), ..DiagramSpec::default() }
}

fn wrong(spec: &DiagramSpec) -> String {
    signal_diagram(spec).unwrap_err().to_string()
}

type Rect = (DVec2, DVec2);

/// What is drawn, by what it is.
#[derive(Default)]
struct Seen {
    boxes: Vec<Rect>,
    /// Each cable's line.
    lines: Vec<Vec<DVec2>>,
    texts: Vec<(String, Rect)>,
    labels: Vec<(String, Rect)>,
}

fn seen(d: &Diagram) -> Seen {
    let mut out = Seen::default();
    for e in &d.drawing.entities {
        let layer = d.drawing.layers[e.layer].name.as_str();
        let part = layer.rsplit('-').next().unwrap();
        match &e.shape {
            Shape::Path(p) => {
                let points: Vec<DVec2> = p.vertices.iter().map(|v| v.0).collect();
                let lo = points.iter().copied().reduce(DVec2::min).unwrap();
                let hi = points.iter().copied().reduce(DVec2::max).unwrap();
                match part {
                    "DEVICES" => out.boxes.push((lo, hi)),
                    "GROUPS" => {}
                    _ => out.lines.push(points),
                }
            }
            Shape::Text { at, height, text, align, .. } => {
                let size = text_size(text) * *height * e.letters.unwrap_or_default().stretch_of(text);
                let left = match align {
                    Align::Left => 0.0,
                    Align::Center => -0.5 * size.x,
                    Align::Right => -size.x,
                };
                let lo = *at + DVec2::new(left, -0.5 * height);
                // Frames can lie over each other where devices were put by hand, and a note says so.
                if part == "GROUPS" && d.notes.iter().any(|n| n.contains("the frame")) {
                    continue;
                }
                let to = if matches!(part, "DEVICES" | "PORTS" | "GROUPS") { &mut out.texts } else { &mut out.labels };
                to.push((text.clone(), (lo, lo + DVec2::new(size.x, *height))));
            }
            _ => {}
        }
    }
    out
}

fn meet(a: Rect, b: Rect) -> bool {
    a.0.x < b.1.x - 1e-6 && b.0.x < a.1.x - 1e-6 && a.0.y < b.1.y - 1e-6 && b.0.y < a.1.y - 1e-6
}

/// Whether each cable can be followed: nothing on top of anything else but plain crossings. Gives
/// the number of those.
fn check(d: &Diagram, about: &str) -> usize {
    let s = seen(d);
    let pieces: Vec<(usize, Rect, bool)> = s
        .lines
        .iter()
        .enumerate()
        .flat_map(|(i, l)| {
            l.windows(2).map(move |w| {
                assert!(w[0].x == w[1].x || w[0].y == w[1].y, "{about}: a slanted line");
                (i, (w[0].min(w[1]), w[0].max(w[1])), w[0].y == w[1].y)
            })
        })
        .collect();
    for (i, a) in s.boxes.iter().enumerate() {
        assert!(s.boxes[..i].iter().all(|b| !meet(*a, *b)), "{about}: devices on top of each other");
        for (_, p, _) in &pieces {
            // A line has no width: it is inside when it is strictly between two sides.
            let inside = p.0.x < a.1.x - 1e-6 && p.1.x > a.0.x + 1e-6 && p.0.y < a.1.y - 1e-6 && p.1.y > a.0.y + 1e-6;
            assert!(!inside, "{about}: a cable runs through a device at {a:?}");
        }
    }
    let mut crossings = 0;
    for (n, (i, a, level)) in pieces.iter().enumerate() {
        for (_, b, other) in pieces[..n].iter().filter(|p| p.0 != *i) {
            let touch = a.0.x <= b.1.x + 1e-6 && b.0.x <= a.1.x + 1e-6 && a.0.y <= b.1.y + 1e-6 && b.0.y <= a.1.y + 1e-6;
            if !touch {
                continue;
            }
            assert!(level != other, "{about}: two cables along one line at {a:?} and {b:?}");
            let (h, v) = if *level { (a, b) } else { (b, a) };
            let plain = h.0.x < v.0.x - 1e-6 && h.1.x > v.0.x + 1e-6 && v.0.y < h.0.y - 1e-6 && v.1.y > h.0.y + 1e-6;
            assert!(plain, "{about}: a cable bends or ends on another at {h:?} and {v:?}");
            crossings += 1;
        }
    }
    for (n, (text, a)) in s.labels.iter().enumerate() {
        for (_, p, _) in &pieces {
            assert!(!(p.0.x < a.1.x && p.1.x > a.0.x && p.0.y < a.1.y && p.1.y > a.0.y), "{about}: a line through '{text}'");
        }
        for (other, b) in s.labels[..n].iter().chain(&s.texts) {
            assert!(!meet(*a, *b), "{about}: '{text}' on top of '{other}'");
        }
        assert!(s.boxes.iter().all(|b| !meet(*a, *b)), "{about}: '{text}' on a device");
    }
    for (n, (text, a)) in s.texts.iter().enumerate() {
        assert!(s.texts[..n].iter().all(|b| !meet(*a, b.1)), "{about}: '{text}' on another text");
        assert!(pieces.iter().all(|(_, p, _)| !(p.0.x < a.1.x && p.1.x > a.0.x && p.0.y < a.1.y && p.1.y > a.0.y)), "{about}: a line through '{text}'");
    }
    let (lo, hi) = d.drawing.bounds().unwrap();
    assert!(lo.x >= -1e-6 && hi.y <= 1e-6 && hi.x <= d.size.x + 1e-6 && -lo.y <= d.size.y + 1e-6, "{about}: larger than it says");
    crossings
}

const HALL: ([&str; 10], [&str; 11]) = (
    [
        "CAM-1..2 | Camera | HALL | | SDI, LAN",
        "MIC-1..2 | Table microphone | HALL | | AUDIO",
        "PC-1 | Computer | HALL | USB | HDMI, LAN",
        "SW-1 | Video switcher | RACK | SDI 1..2, HDMI | OUT 1..2, STREAM",
        "DSP-1 | Audio processor | RACK | MIC 1..4 | OUT 1..2, USB, LAN",
        "AMP-1 | Amplifier | RACK | IN 1..2 | SPK 1..2",
        "NET-1 | Network switch | RACK | LAN 1..8 | UPLINK",
        "DIS-1 | Display | FRONT | HDMI",
        "PRJ-1 | Projector | FRONT | HDMI",
        "SPK-1..2 | Loudspeaker | FRONT | LINE",
    ],
    [
        "CAM-1..2/SDI | SW-1/SDI 1..2 | video | V-01..02",
        "PC-1/HDMI | SW-1/HDMI | video | V-03",
        "SW-1/OUT 1 | DIS-1/HDMI | video | V-04",
        "SW-1/OUT 2 | PRJ-1/HDMI | video | V-05",
        "MIC-1..2/AUDIO | DSP-1/MIC 1..2 | audio | A-01..02",
        "DSP-1/OUT 1..2 | AMP-1/IN 1..2 | audio | A-03..04",
        "AMP-1/SPK 1..2 | SPK-1..2/LINE | speaker | A-05..06",
        "CAM-1..2/LAN | NET-1/LAN 1..2 | network | N-01..02",
        "SW-1/STREAM | NET-1/LAN 4 | network | N-04",
        "DSP-1/USB | PC-1/USB | usb | U-01",
        "NET-1/UPLINK | > BUILDING NETWORK | network | N-06",
    ],
);

#[test]
fn a_hall_is_drawn_from_left_to_right() {
    let d = signal_diagram(&spec(&HALL.0, &HALL.1)).unwrap();
    assert_eq!(check(&d, "hall"), d.crossings);
    let x = |id: &str| d.places.iter().find(|p| p.0 == id).unwrap().1;
    assert!(x("CAM-1") < x("SW-1") && x("SW-1") < x("DIS-1") && x("DSP-1") < x("AMP-1") && x("AMP-1") < x("SPK-2"));
    assert_eq!((x("CAM-1"), x("SW-1"), x("DIS-1")), (x("PC-1"), x("DSP-1"), x("SPK-1")));
    assert_eq!(d.places.len(), 13);
    let s = seen(&d);
    assert_eq!((s.boxes.len(), s.lines.len()), (13, 16));
    // Each cable has its label at both ends, or once when it is short and straight.
    let labels = |l: &str| s.labels.iter().filter(|t| t.0 == l).count();
    assert!(["V-01", "V-05", "N-02", "U-01"].iter().all(|l| (1..=2).contains(&labels(l))));
    assert_eq!((labels("V-03"), labels("N-06"), labels("BUILDING NETWORK")), (2, 1, 1));
    // One layer for each kind, and nothing said about the lists.
    let layers: Vec<&str> = d.drawing.layers.iter().map(|l| l.name.as_str()).collect();
    assert_eq!(layers, ["SIGNAL-DEVICES", "SIGNAL-PORTS", "SIGNAL-GROUPS", "SIGNAL-VIDEO", "SIGNAL-AUDIO", "SIGNAL-SPEAKER", "SIGNAL-NETWORK", "SIGNAL-USB"]);
    assert_eq!(d.notes, Vec::<String>::new());
}

#[test]
fn lines_end_at_the_ports_the_list_names() {
    let d = signal_diagram(&spec(&HALL.0, &HALL.1)).unwrap();
    let s = seen(&d);
    let place = |id: &str| d.places.iter().find(|p| p.0 == id).map(|p| DVec2::new(p.1, -p.2)).unwrap();
    let owner = |p: DVec2| {
        let b = s.boxes.iter().find(|b| (p.x == b.0.x || p.x == b.1.x) && p.y > b.0.y && p.y < b.1.y).unwrap();
        d.places.iter().find(|w| place(&w.0) == DVec2::new(b.0.x, b.1.y)).unwrap().0.clone()
    };
    // The port's name stands level with the line's end, inside the box.
    let port = |p: DVec2| {
        let near = |r: &Rect| (0.5 * (r.0.y + r.1.y) - p.y).abs() < 1e-6;
        s.texts.iter().filter(|t| near(&t.1)).min_by(|a, b| {
            let off = |r: &Rect| (r.0.x - p.x).abs().min((r.1.x - p.x).abs());
            off(&a.1).total_cmp(&off(&b.1))
        }).unwrap().0.clone()
    };
    // The lines are drawn in the order of the list.
    let ends: Vec<String> = s.lines.iter().take(15).map(|l| {
        let (a, b) = (l[0], *l.last().unwrap());
        format!("{}/{} {}/{}", owner(a), port(a), owner(b), port(b))
    }).collect();
    assert_eq!(ends, [
        "CAM-1/SDI SW-1/SDI 1", "CAM-2/SDI SW-1/SDI 2", "PC-1/HDMI SW-1/HDMI", "SW-1/OUT 1 DIS-1/HDMI", "SW-1/OUT 2 PRJ-1/HDMI",
        "MIC-1/AUDIO DSP-1/MIC 1", "MIC-2/AUDIO DSP-1/MIC 2", "DSP-1/OUT 1 AMP-1/IN 1", "DSP-1/OUT 2 AMP-1/IN 2",
        "AMP-1/SPK 1 SPK-1/LINE", "AMP-1/SPK 2 SPK-2/LINE", "CAM-1/LAN NET-1/LAN 1", "CAM-2/LAN NET-1/LAN 2",
        "SW-1/STREAM NET-1/LAN 4", "DSP-1/USB PC-1/USB",
    ]);
}

#[test]
fn a_device_added_at_the_end_moves_no_other() {
    let before = signal_diagram(&spec(&HALL.0, &HALL.1)).unwrap();
    let (mut devices, mut cables) = (HALL.0.to_vec(), HALL.1.to_vec());
    devices.push("MIC-3 | Table microphone | STAGE | | AUDIO");
    cables.push("MIC-3/AUDIO | DSP-1/MIC 3 | audio | A-07");
    let after = signal_diagram(&spec(&devices, &cables)).unwrap();
    assert_eq!(after.places[..13], before.places[..]);
    check(&after, "one more");
}

#[test]
fn every_mistake_is_named_at_once() {
    let mut s = spec(
        &["CAM-1 | Camera | | | SDI", "SW-1 | Switcher | | IN 1..2 | OUT", "SW-1 | Another", "MON-1 | Monitor | | IN, IN | "],
        &[
            "CAM-1/SDI | SW-1/IN 1 | video | V-01",
            "CAM-1/SDI | SW-1/IN 2 | video | V-02",
            "SW-1/OUT | MON-7/IN | video | V-03",
            "SW-1/OUT 2 | MON-1/IN | video | V-04",
            "SW-1/OUT | MON-1/IN | vidoe | V-05",
            "> LOBBY | > ROOF | video | V-06",
            "SW-1..2/IN 1..3 | MON-1 | video | V-07",
            " | MON-1 | video | V-08",
        ],
    );
    s.kinds = rows(&["video | blue | wavy | 3", "audio | 1 | | | AUDIO*"]);
    s.places = rows(&["MON-2 | 10 | 10", "MON-1 | here"]);
    let all = wrong(&s);
    for part in [
        "14 mistakes in the lists",
        "row 3 of `devices`: 'SW-1' is there twice",
        "row 4 of `devices`: 'MON-1' has two ports 'IN' on the left; number them, such as `IN 1..2`",
        "row 1 of `kinds`: the colour is a colour index from 1 to 255 (1 red, 3 green, 5 blue, 7 black), got 'blue'",
        "unknown line type 'wavy'",
        "0 to 2.11 mm, got '3'",
        "port 'SDI' of 'CAM-1' is used twice: by cable 'V-01' and by cable 'V-02' (row 2)",
        "cable 'V-03' (row 3) goes to 'MON-7', and there is no such device (did you mean 'MON-1'?)",
        "cable 'V-04' (row 4) goes to port 'OUT 2' of 'SW-1', which has IN 1, IN 2, OUT (did you mean 'OUT'?)",
        "cable 'V-05' (row 5) is of kind 'vidoe', which `kinds` doesn't list (did you mean 'video'?)",
        "cable 'V-06' (row 6) has no end at a device",
        "row 7 of `cables`: the ranges in 'SW-1..2/IN 1..3' are not equally long",
        "cable 'V-08' (row 8) has an empty end",
        "row 1 of `places`: there is no device 'MON-2' (did you mean 'MON-1'?)",
        "row 2 of `places`: write `MON-1 | 120 | 45`",
    ] {
        assert!(all.contains(part), "no '{part}' in {all}");
    }
}

#[test]
fn what_is_right_is_drawn_when_asked_to_go_on() {
    let mut s = spec(
        &["CAM-1 | Camera | | | SDI", "SW-1 | Switcher | | IN 1..2 | OUT", "MON-1 | Monitor | | IN"],
        &["CAM-1/SDI | SW-1/IN 1 | video | V-01", "SW-1/OUT | MON-1/IN | audio | V-02", "SW-1/OUT 3 | MON-1/IN | video | V-03"],
    );
    s.kinds = rows(&["video", "audio | 1 | | | AUDIO*"]);
    s.strict = false;
    let d = signal_diagram(&s).unwrap();
    // A cable in the wrong kind of port can be drawn; one to no port can't.
    assert_eq!(seen(&d).lines.len(), 2);
    assert_eq!(d.notes.len(), 3, "{:?}", d.notes);
    assert!(d.notes[0].contains("is audio, which doesn't go into port 'OUT' of 'SW-1'; `kinds` says it goes into AUDIO*"));
    assert!(d.notes[2].contains("port 'OUT 3'"));
}

#[test]
fn devices_go_where_they_are_put() {
    let mut s = spec(&HALL.0, &HALL.1);
    let auto = signal_diagram(&s).unwrap();
    s.places = rows(&["net-1 | 180 | 101"]);
    let moved = signal_diagram(&s).unwrap();
    for (a, b) in auto.places.iter().zip(&moved.places) {
        if a.0 == "NET-1" {
            // On the grid of 2.5 mm.
            assert_eq!((b.1, b.2), (180.0, 100.0));
        } else {
            assert_eq!(a, b);
        }
    }
    check(&moved, "moved");
    // Whoever is in the way moves down.
    s.places = rows(&["NET-1 | 30 | 12"]);
    let pushed = signal_diagram(&s).unwrap();
    check(&pushed, "pushed");
    assert!(pushed.places[0].2 > auto.places[0].2);
    assert!(pushed.notes.iter().any(|n| n.contains("frames of 'HALL' and 'RACK' lie over each other")), "{:?}", pushed.notes);
    // All places given back keep all where they are, with a device more.
    s.places = auto.places.iter().map(|(id, x, y)| vec![id.clone(), x.to_string(), y.to_string()]).collect();
    s.devices.extend(rows(&["PC-2 | Laptop with a rather long name that takes several lines | HALL | | HDMI"]));
    let kept = signal_diagram(&s).unwrap();
    assert_eq!(kept.places[..13], auto.places[..]);
    check(&kept, "kept");
    s.places = rows(&["NET-1 | 30 | 12", "CAM-1 | 40 | 20"]);
    assert!(wrong(&s).contains("`places` puts 'CAM-1' and 'NET-1' on top of each other"));
}

#[test]
fn long_cables_can_end_in_words() {
    let mut s = spec(&HALL.0, &HALL.1);
    s.longest_line = 100.0;
    let d = signal_diagram(&s).unwrap();
    check(&d, "words");
    let texts = |d: &Diagram, t: &str| seen(d).labels.iter().filter(|l| l.0 == t).count();
    assert_eq!((texts(&d, "PC-1/USB"), texts(&d, "DSP-1/USB")), (1, 1));
    assert_eq!(texts(&d, "SW-1/SDI 1"), 0);
    // One cable at a time, whatever the others do.
    s.cables[9].push("line".into());
    s.cables[0].push("text".into());
    let d = signal_diagram(&s).unwrap();
    check(&d, "words by choice");
    assert_eq!((texts(&d, "PC-1/USB"), texts(&d, "SW-1/SDI 1"), texts(&d, "CAM-2/SDI")), (0, 1, 1));
}

#[test]
fn untangling_takes_crossings_away() {
    let devices = ["A | | | | 1..6", "F | | | IN", "E | | | IN", "D | | | IN", "C | | | IN", "B | | | IN"];
    let cables = ["A/1 | B/IN", "A/2 | C/IN", "A/3 | D/IN", "A/4 | E/IN", "A/5 | F/IN"];
    let mut s = spec(&devices, &cables);
    let listed = signal_diagram(&s).unwrap();
    s.untangle = true;
    let untangled = signal_diagram(&s).unwrap();
    assert_eq!((check(&listed, "listed"), check(&untangled, "untangled")), (listed.crossings, 0));
    assert!(listed.crossings >= 4, "{}", listed.crossings);
}

#[test]
fn devices_alone_and_circles_are_drawn() {
    // No ports named, cables back and to itself, and a device nothing goes to.
    let d = signal_diagram(&spec(&["A", "B", "C | Spare", "I/O-1 | | | IN | OUT"], &["A | B", "B | A", "I/O-1/OUT | I/O-1/IN | loop | L", "B | I/O-1 | | L"])).unwrap();
    check(&d, "circle");
    assert_eq!(seen(&d).lines.len(), 4);
    assert_eq!(d.notes, ["2 cables have the label 'L'", "no cable goes to C"]);
    let one = signal_diagram(&spec(&["A"], &[])).unwrap();
    assert_eq!(seen(&one).boxes.len(), 1);
    assert!(wrong(&spec(&[], &[])).contains("`devices` is empty"));
}

#[test]
fn ranges_run_side_by_side() {
    let all = |t: &str| list::spread(t);
    assert_eq!(all("CAM-08..10/SDI").unwrap(), ["CAM-08/SDI", "CAM-09/SDI", "CAM-10/SDI"]);
    assert_eq!(all("A1..2 to 7..8").unwrap(), ["A1 to 7", "A2 to 8"]);
    assert_eq!(all("0-10V, 1.5").unwrap(), ["0-10V, 1.5"]);
    assert!(all("4..1").unwrap_err().contains("counts down"));
    assert!(all("1..99999").unwrap_err().contains("5000 is the most"));
    assert!(all("1..99999999999999999999999").unwrap_err().contains("too big"));
}

/// Made-up systems of any shape: every cable can be followed, whatever the lists are like.
#[test]
fn any_system_can_be_followed() {
    let runs: u64 = std::env::var("DIAGRAMS").ok().and_then(|n| n.parse().ok()).unwrap_or(6);
    for seed in 0..runs {
        let mut rng = Rng::new(seed);
        let mut pick = |n: usize| (rng.next_u64() % n as u64) as usize;
        let n = 2 + pick(14);
        let groups = pick(4);
        let mut devices = Vec::new();
        let mut free: [Vec<String>; 2] = Default::default();
        for i in 0..n {
            let group = if groups > 0 { format!("G{}", pick(groups + 1)) } else { String::new() };
            let group = if group == "G0" { String::new() } else { group };
            let sides: [Vec<String>; 2] = [0, 1].map(|s| (0..pick(7)).map(|k| format!("{}{k}", ["IN ", "OUT "][s])).collect());
            for (s, names) in sides.iter().enumerate() {
                free[s].extend(names.iter().map(|p| format!("D{i}/{p}")));
            }
            devices.push(vec![format!("D{i}"), "Thing ".repeat(pick(5)), group, sides[0].join(","), sides[1].join(",")]);
        }
        let mut cables = Vec::new();
        while !free[0].is_empty() && !free[1].is_empty() && pick(12) > 0 {
            for _ in 0..3 {
                if free[0].is_empty() || free[1].is_empty() {
                    break;
                }
                let (a, b) = (pick(free[1].len()), pick(free[0].len()));
                let (a, b) = (free[1].swap_remove(a), free[0].swap_remove(b));
                let b = if pick(12) == 0 { format!("> PLACE {}", cables.len()) } else { b };
                cables.push(vec![a, b, ["one", "two", "three"][pick(3)].into(), format!("C-{}", cables.len()), if pick(10) == 0 { "text".into() } else { String::new() }]);
            }
        }
        let mut s = DiagramSpec { devices, cables, untangle: seed % 2 == 1, ..DiagramSpec::default() };
        let d = signal_diagram(&s).unwrap();
        assert_eq!(check(&d, &format!("seed {seed}")), d.crossings);
        assert_eq!(d, signal_diagram(&s).unwrap());
        // The same with all devices kept where they are, and one of them moved.
        s.places = d.places.iter().map(|(id, x, y)| vec![id.clone(), x.to_string(), y.to_string()]).collect();
        let kept = signal_diagram(&s).unwrap();
        assert_eq!(kept.places, d.places);
        check(&kept, &format!("seed {seed}, kept"));
        s.places = vec![vec![format!("D{}", pick(n)), pick(150).to_string(), pick(150).to_string()]];
        check(&signal_diagram(&s).unwrap(), &format!("seed {seed}, moved"));
    }
}

#[test]
fn u64_range_overflow_and_repeated_typo_kinds_are_caught() {
    // Full u64 range does not overflow in spread().
    let err = list::spread("A0..18446744073709551615").unwrap_err();
    assert!(err.contains("is the most"), "{err}");

    // Repeated unlisted cable kinds are each reported and never suggested by meant().
    let spec = DiagramSpec {
        devices: vec![
            vec!["A".into(), "".into(), "".into(), "".into(), "OUT 1..3".into()],
            vec!["B".into(), "".into(), "".into(), "IN 1..3".into(), "".into()],
        ],
        kinds: vec![vec!["video".into(), "5".into()]],
        cables: vec![
            vec!["A/OUT 1".into(), "B/IN 1".into(), "vdeo".into(), "C1".into()],
            vec!["A/OUT 2".into(), "B/IN 2".into(), "vdeo".into(), "C2".into()],
            vec!["A/OUT 3".into(), "B/IN 3".into(), "vde".into(), "C3".into()],
        ],
        ..DiagramSpec::default()
    };
    let err = signal_diagram(&spec).unwrap_err().to_string();
    assert!(err.contains("3 mistakes") && err.contains("did you mean 'video'?") && !err.contains("did you mean 'vdeo'?"), "{err}");
}
