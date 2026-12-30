use std::collections::BTreeSet;

use super::*;
use crate::building::equipment_for_tests as item;
use crate::ifc::write_ifc;
use crate::ifc_import::{IfcObject, IfcOptions, read_ifc};
use crate::plane::Plane;

fn file(b: &Building) -> String {
    let mut out = Vec::new();
    write_ifc(b, "Test", &mut out).unwrap();
    String::from_utf8(out).unwrap()
}

fn lines<'a>(file: &'a str, entity: &str) -> Vec<&'a str> {
    let start = format!("={entity}(");
    file.lines().filter(|l| l.contains(&start)).collect()
}

fn read(b: &Building) -> Vec<IfcObject> {
    let read = read_ifc(&file(b), &IfcOptions::default()).unwrap();
    assert_eq!(read.notes, Vec::<String>::new());
    read.objects
}

fn building(equipment: Vec<Equipment>) -> Building {
    Building { unit_m: 1.0, equipment, ..Default::default() }
}

fn colored(mesh: &Mesh, color: impl Fn(usize) -> [u8; 3]) -> Mesh {
    mesh.clone().with_face_colors((0..mesh.faces().len()).map(color).collect()).unwrap()
}

#[test]
fn copies_share_one_shape_and_their_type() {
    let speaker = item("speaker", [200.0, 200.0, 150.0], [1.0, 1.0, 2.5], "s0");
    let mut all: Vec<Equipment> = (0..50)
        .map(|i| Equipment {
            place: Plane::new(DVec3::new(f64::from(i), 1.0, 2.5), DVec3::Z, None).unwrap(),
            key: format!("s{i}"),
            ..speaker.clone()
        })
        .collect();
    // Equal shapes made on their own are found too, and a single one stays by itself.
    all.push(item("speaker", [200.0, 200.0, 150.0], [0.0, 2.0, 2.5], "t"));
    all.push(item("duct", [400.0, 3000.0, 200.0], [0.0, 2.0, 2.5], "d"));
    let f = file(&building(all.clone()));
    let count = |e: &str| lines(&f, e).len();
    assert_eq!(["IFCAUDIOVISUALAPPLIANCE", "IFCDUCTSEGMENT", "IFCTRIANGULATEDFACESET", "IFCREPRESENTATIONMAP"].map(count), [51, 1, 2, 1]);
    assert_eq!(["IFCMAPPEDITEM", "IFCAUDIOVISUALAPPLIANCETYPE", "IFCDUCTSEGMENTTYPE"].map(count), [51, 1, 0]);
    assert!(lines(&f, "IFCAUDIOVISUALAPPLIANCETYPE")[0].contains("'Speaker 200 x 200 x 150 mm'"));
    assert!(lines(&f, "IFCAUDIOVISUALAPPLIANCETYPE")[0].ends_with(",$,$,.SPEAKER.);"));
    assert!(lines(&f, "IFCDUCTSEGMENT")[0].contains("'Duct 1',$,$,") && lines(&f, "IFCDUCTSEGMENT")[0].ends_with("'EQ52',.RIGIDSEGMENT.);"));
    let ids: Vec<&str> = f.lines().filter_map(|l| l.split_once("('")?.1.split_once("',$,").map(|p| p.0)).filter(|s| s.len() == 22).collect();
    assert_eq!(ids.iter().collect::<BTreeSet<_>>().len(), ids.len());

    // Products share a type whatever their shapes, which is theirs only when they have one.
    for e in &mut all {
        e.product = Some("Example X".into());
    }
    all[0].shape = item("speaker", [300.0, 200.0, 150.0], [0.0; 3], "").shape;
    let f = file(&building(all));
    let types = lines(&f, "IFCAUDIOVISUALAPPLIANCETYPE");
    assert!(types.len() == 1 && types[0].contains("'Example X',$,$,$,$,$,$,"), "{types:?}");
    assert!(lines(&f, "IFCDUCTSEGMENTTYPE")[0].contains("'Example X',$,$,$,(#"));
}

#[test]
fn what_is_written_reads_back_the_same() {
    let mut a = item("speaker", [300.0, 200.0, 150.0], [0.0; 3], "a");
    a.place = Plane::new(DVec3::new(12.345, -6.0, 2.5), DVec3::new(1.0, 2.0, -0.5), Some(DVec3::new(0.0, 0.3, 1.0))).unwrap();
    a.name = Some("Left; 'main' ä".into());
    a.product = Some("Example WS-6".into());
    a.material = Some("ABS".into());
    a.properties = [["", "ID", "SP-01"], ["Pset_X", "Weight", "3 kg"], ["", "Note", "ok"]].map(|p| p.map(String::from)).to_vec();
    a.shape = Arc::new(EquipmentShape { mesh: colored(&a.shape.mesh, |i| if i < 4 { [200, 40, 30] } else { [20, 20, 25] }), unit_m: 1e-3 });
    let mut b = item("IfcSign", [600.0, 10.0, 300.0], [3.0, 3.0, 3.0], "b");
    b.shape = Arc::new(EquipmentShape { mesh: b.shape.mesh.scale_about(DVec3::ZERO, DVec3::splat(1e-3)).unwrap(), unit_m: 1.0 });
    let model = building(vec![a.clone(), b]);
    let got = read(&model);
    let want = model.clone().in_unit(1e-3);
    for (got, e) in got.iter().zip(&want.equipment) {
        for (p, q) in [(got.place.origin(), e.place.origin()), (got.place.x_axis(), e.place.x_axis()), (got.place.normal(), e.place.normal())] {
            assert!(p.distance(q) < 1e-5, "{p} for {q}");
        }
        assert!(got.size.distance(e.shape.size_mm().into()) < 1e-3, "{}", got.size);
        assert!(got.mesh.stats().is_watertight);
        assert_eq!(got.mesh.face_colors(), e.placed_mesh(1e-3).unwrap().face_colors());
    }
    let [a, b] = &got[..] else { panic!("two objects") };
    assert_eq!((a.name.as_str(), a.kind.as_str(), a.type_name.as_str()), ("Left; 'main' ä", "IfcAudioVisualAppliance", "Example WS-6"));
    assert_eq!(a.materials, ["ABS"]);
    let properties: Vec<(&str, &str)> = a.properties.iter().map(|(k, v)| (k.as_str(), v.as_str())).collect();
    assert_eq!(properties, [("Montana_Equipment.ID", "SP-01"), ("Montana_Equipment.Note", "ok"), ("Pset_X.Weight", "3 kg")]);
    assert_eq!((b.name.as_str(), b.kind.as_str(), b.type_name.as_str()), ("Object 1", "IfcBuildingElementProxy", "IfcSign"));
}

#[test]
fn colors_gaps_and_faces_turned_in() {
    let one = item("light", [100.0, 100.0, 100.0], [0.0; 3], "0");
    let with = |mesh: Mesh| Equipment { shape: Arc::new(EquipmentShape { mesh, unit_m: 1e-3 }), ..one.clone() };
    let cube = &one.shape.mesh;
    // Two bodies of a colour each are two closed sets, one body of two colours a set with a map.
    let far = cube.translate(DVec3::X * 500.0).unwrap();
    let pair = Mesh::merge(&[&colored(cube, |_| [9, 9, 9]), &colored(&far, |_| [8, 8, 8])]).unwrap();
    let f = file(&building(vec![with(pair)]));
    assert_eq!([lines(&f, "IFCTRIANGULATEDFACESET").len(), lines(&f, "IFCINDEXEDCOLOURMAP").len()], [2, 0]);
    let f = file(&building(vec![with(colored(cube, |i| [i as u8 / 6, 0, 0]))]));
    assert_eq!([lines(&f, "IFCTRIANGULATEDFACESET").len(), lines(&f, "IFCINDEXEDCOLOURMAP").len()], [1, 1]);
    assert!(lines(&f, "IFCINDEXEDCOLOURMAP")[0].ends_with("(1,1,1,1,1,1,2,2,2,2,2,2));"));

    let faces = |f: &str| lines(f, "IFCTRIANGULATEDFACESET")[0].split_once(',').unwrap().1.to_string();
    let closed = faces(&file(&building(vec![with(cube.clone())])));
    assert!(closed.starts_with("$,.T.,"));
    // Triangles that share no points close once joined.
    let loose: Vec<DVec3> = cube.faces().iter().flatten().map(|&i| cube.vertices()[i as usize]).collect();
    let soup = Mesh::new(loose, (0..12).map(|i| [3 * i, 3 * i + 1, 3 * i + 2]).collect()).unwrap();
    assert!(faces(&file(&building(vec![with(soup)]))).starts_with("$,.T.,"));
    // A face missing leaves it open; all of them turned in are turned back.
    let gap = Mesh::new(cube.vertices().to_vec(), cube.faces()[1..].to_vec()).unwrap();
    assert!(faces(&file(&building(vec![with(gap)]))).starts_with("$,.F.,"));
    let inside_out = Mesh::new(cube.vertices().to_vec(), cube.faces().iter().map(|&[a, b, c]| [a, c, b]).collect()).unwrap();
    let volume = |m: &Mesh| m.faces().iter().map(|t| t.map(|i| m.vertices()[i as usize])).map(|[a, b, c]| a.dot(b.cross(c)) / 6.0).sum::<f64>();
    assert!((volume(&read(&building(vec![with(inside_out)]))[0].mesh) - 1e6).abs() < 1e-3);
}

#[test]
fn every_class_has_the_arguments_its_schema_wants() {
    // Counted from the schema: what comes after the tag of the object and of its type.
    let after = |kind: &str| {
        let k = EquipmentKind::parse(kind).unwrap();
        predefined(&k).map(|a| a.matches(',').count())
    };
    assert_eq!(after("IfcValve"), [1, 1]);
    assert_eq!(after("IfcFlowTerminal"), [0, 0]);
    assert_eq!(after("IfcDoor"), [5, 4]);
    assert_eq!(after("IfcStairFlight"), [5, 1]);
    assert_eq!(after("IfcMechanicalFastener"), [3, 3]);
    assert_eq!(after("chair"), [1, 2]);
    // A general class has no type to share, but its copies still share a shape.
    let mut terminals = vec![item("IfcFlowTerminal", [10.0; 3], [0.0; 3], "0"), item("IfcFlowTerminal", [10.0; 3], [1.0; 3], "1")];
    terminals.iter_mut().for_each(|e| e.product = Some("Example T".into()));
    let f = file(&building(terminals));
    assert!(!f.contains("IFCFLOWTERMINALTYPE") && lines(&f, "IFCMAPPEDITEM").len() == 2);
    assert!(lines(&f, "IFCFLOWTERMINAL")[1].contains("'Example T'"));
    let mut long = item("valve", [10.0; 3], [0.0; 3], "0");
    long.product = Some("x".repeat(256));
    assert!(write_ifc(&building(vec![long]), "", &mut Vec::new()).unwrap_err().to_string().contains("255"));
}
