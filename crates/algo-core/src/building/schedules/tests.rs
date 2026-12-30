use std::collections::BTreeMap;
use std::sync::Arc;

use super::*;
use crate::building::{
    BuildingMember, MaterialKind, MemberKind, Slab, SlabFace, SlabOpening, StairShape, Wall, WallOpening, WallSide,
    equipment_for_tests, stair_for_tests,
};
use crate::ifc::write_ifc;

fn material(name: &str, density_kg_m3: f64) -> Material {
    Material { name: name.into(), kind: MaterialKind::Other, density_kg_m3, e_modulus_pa: None, yield_pa: None }
}

fn wall(a: [f64; 2], b: [f64; 2], z: f64, thickness_mm: f64) -> Wall {
    Wall {
        ends: [a, b].map(|[x, y]| DVec3::new(x, y, z)),
        height: 3.0,
        thickness_mm,
        side: WallSide::Center,
        openings: Vec::new(),
        under: Vec::new(),
        material: material("Brick", 1800.0),
        load_bearing: true,
        external: false,
        name: None,
        key: format!("{a:?}{b:?}{z}"),
    }
}

fn opening(at: f64, sill: f64, [width_mm, height_mm]: [f64; 2], kind: Option<FillingKind>, name: Option<&str>) -> WallOpening {
    WallOpening {
        at,
        sill,
        width_mm,
        height_mm,
        filling: kind.map(|kind| Filling { kind, frame: MaterialKind::Wood }),
        name: name.map(String::from),
        key: format!("{at}/{sill}"),
    }
}

fn room(x: [f64; 2], z: f64, number: Option<&str>, name: &str) -> Room {
    Room {
        outline: [[x[0], 0.1], [x[1], 0.1], [x[1], 3.9], [x[0], 3.9]].map(|[x, y]| DVec3::new(x, y, z)).to_vec(),
        holes: Vec::new(),
        height: Some(2.7),
        under: Vec::new(),
        name: Some(name.into()),
        number: number.map(String::from),
        external: false,
        key: format!("{x:?}{z}"),
    }
}

const DOOR: FillingKind = FillingKind::Door { leaves: DoorLeaves::HingedLeft, opens_to: OpensTo::Left };
const WINDOW: FillingKind = FillingKind::Window { panes: WindowPanes::Two };

/// Two rooms of 4.8 x 3.8 m side by side with a wall of 200 mm between them, on two floors.
fn house() -> Building {
    let mut b = Building { unit_m: 1.0, ..Default::default() };
    for (i, z) in [0.0, 3.2].into_iter().enumerate() {
        let mut ring = [
            wall([0.0, 0.0], [10.0, 0.0], z, 200.0),
            wall([10.0, 0.0], [10.0, 4.0], z, 200.0),
            wall([10.0, 4.0], [0.0, 4.0], z, 200.0),
            wall([0.0, 4.0], [0.0, 0.0], z, 200.0),
        ];
        ring[0].openings = vec![
            opening(2.5, 0.9, [1200.0, 1300.0], Some(WINDOW), None),
            opening(7.5, 0.9, [1200.0, 1300.0], Some(WINDOW), None),
        ];
        let mut middle = wall([5.0, 0.0], [5.0, 4.0], z, 200.0);
        // Looking from y = 0 to y = 4, left is where x is smaller.
        middle.openings = vec![opening(1.0, 0.0, [900.0, 2100.0], Some(DOOR), Some(&format!("D{i}")))];
        b.walls.extend(ring);
        b.walls.push(middle);
        b.rooms.push(room([0.1, 4.9], z, Some(&format!("{i}.10")), "Office"));
        b.rooms.push(room([5.1, 9.9], z, Some(&format!("{i}.02")), "Hall"));
        b.slabs.push(Slab {
            outline: [[-0.1, -0.1], [10.1, -0.1], [10.1, 4.1], [-0.1, 4.1]].map(|[x, y]| DVec3::new(x, y, z)).to_vec(),
            openings: Vec::new(),
            thickness_mm: 200.0,
            face: SlabFace::Top,
            kind: SlabKind::Floor,
            material: material("Concrete", 2400.0),
            load_bearing: true,
            external: false,
            name: None,
            key: z.to_string(),
        });
    }
    b
}

/// The cells of a column, with the first ones as keys.
fn column(list: &Schedule, name: &str) -> BTreeMap<String, String> {
    let i = list.columns.iter().position(|c| c == name).unwrap_or_else(|| panic!("no column {name} in {:?}", list.columns));
    list.rows.iter().map(|r| (r[0].clone(), r[i].clone())).collect()
}

fn cells(list: &Schedule, row: usize) -> String {
    list.rows[row].join("|")
}

#[test]
fn every_list_says_what_is_there() {
    let s = house().schedules().unwrap();
    assert_eq!(cells(&s.doors, 0), "D0|Level 0|Door hinged left 900 x 2100 mm - Wood|900|2100|left|Wood|1.89|Wall 5|200|no|0.02 Hall|0.10 Office");
    assert_eq!(cells(&s.windows, 0), "Window 1|Level 0|Window with 2 panes 1200 x 1300 mm - Wood|1200|1300|2|Wood|900|1.56|Wall 1|200|no|0.10 Office");
    assert_eq!(cells(&s.windows, 3), "Window 4|Level 1|Window with 2 panes 1200 x 1300 mm - Wood|1200|1300|2|Wood|900|1.56|Wall 6|200|no|1.02 Hall");
    assert_eq!(cells(&s.rooms, 0), "0.02|Hall|Level 0|18.24|17200|2700|49.248|no");
    // The outer walls run on to the corners; the one between them stops at their faces.
    assert_eq!(cells(&s.walls, 0), "Wall 1|Level 0|200 mm - Brick|10000|200|3000|30.00|26.88|5.376|9676.8|Brick|2|yes|no");
    assert_eq!(cells(&s.walls, 4), "Wall 5|Level 0|200 mm - Brick|3800|200|3000|11.40|9.51|1.902|3423.6|Brick|1|yes|no");
    assert_eq!(cells(&s.slabs, 1), "Floor 2|Level 1|200 mm - Concrete|floor|200|0|28800|42.84|42.84|8.568|20563.2|Concrete|0|yes|no");
    assert_eq!(cells(&s.door_types, 0), "Door hinged left 900 x 2100 mm - Wood|900|2100|left|Wood|2|3.78|Level 0: 1; Level 1: 1|D0; D1");
    assert_eq!(cells(&s.window_types, 0).split_once("Wood|4|").unwrap().1, "6.24|Level 0: 2; Level 1: 2|Window 1 to Window 4");
    assert_eq!(cells(&s.wall_types, 0), "200 mm - Brick|200|Brick|10|63600|190.80|180.78|36.156|65080.8|Level 0: 5; Level 1: 5|Wall 1 to Wall 10");
    assert_eq!(cells(&s.storeys, 0), "Level 0|0|2|36.48|98.496|1|2|3.12|90.39|42.84|0");
    assert_eq!(cells(&s.storeys, 2), "Total||4|72.96|196.992|2|4|6.24|180.78|85.68|0");
    // Every row has a cell per column.
    for (name, list) in s.all() {
        assert!(list.rows.iter().all(|r| r.len() == list.columns.len()), "{name}");
    }
    assert!(s.equipment.rows.is_empty() && s.equipment.to_csv().lines().count() == 1);
}

#[test]
fn types_stay_the_same_when_something_is_added() {
    let before = house().schedules().unwrap();
    let mut b = house();
    // A wider window and another wall, in front of all others.
    b.walls[0].openings.insert(0, opening(5.5, 1.2, [500.0, 500.0], Some(WINDOW), None));
    let mut own = wall([20.0, 0.0], [24.0, 0.0], 0.0, 300.0);
    own.material = material("Brick", 1200.0);
    b.walls.insert(0, own);
    let after = b.schedules().unwrap();
    for (old, new) in [(&before.window_types, &after.window_types), (&before.door_types, &after.door_types)] {
        assert!(old.rows.iter().all(|r| new.rows.iter().any(|n| n[..7] == r[..7])), "{old:?} in {new:?}");
    }
    assert_eq!(after.wall_types.rows.len(), 2);
    // Numbers of unnamed parts move on, as in the IFC file, and the notes say so.
    assert_eq!(column(&after.windows, "width_mm")["Window 1"], "500");
    assert!(after.notes.iter().any(|n| n.contains("moves the numbers on: 5 windows, 11 walls, 2 slabs. ")), "{:?}", after.notes);
}

#[test]
fn walls_of_one_name_and_different_weight_are_two_types() {
    let mut b = house();
    b.walls[0].material = material("Brick", 1200.0);
    let s = b.schedules().unwrap();
    let kinds: Vec<_> = s.wall_types.rows.iter().map(|r| (r[0].as_str(), r[3].as_str())).collect();
    assert_eq!(kinds, [("200 mm - Brick", "1"), ("200 mm - Brick", "9")]);
}

#[test]
fn equipment_knows_its_room_and_its_type() {
    let mut b = house();
    let mut add = |kind: &str, size: [f64; 3], at: [f64; 3], product: Option<&str>, properties: &[[&str; 3]]| {
        let mut e = equipment_for_tests(kind, size, at, &format!("{at:?}"));
        e.product = product.map(String::from);
        e.properties = properties.iter().map(|p| p.map(String::from)).collect();
        b.equipment.push(e);
    };
    // Its box reaches 40 mm into the ceiling above the room, and hangs 20 mm under it.
    add("light", [600.0, 600.0, 60.0], [2.0, 2.0, 2.68], Some("L-60"), &[["", "Power", "30 W"], ["", "ID", "L1"]]);
    add("light", [600.0, 600.0, 60.0], [7.0, 2.0, 5.88], Some("L-60"), &[["", "Power", "30 W"], ["", "ID", "L2"]]);
    add("table", [1200.0, 800.0, 740.0], [6.0, 2.0, 0.0], None, &[["Pset_X", "ID", "9"], ["", "material", "red"]]);
    add("table", [1200.0, 800.0, 740.0], [8.0, 2.0, 0.0], None, &[]);
    add("table", [1200.0, 800.0, 740.0], [30.0, 2.0, 0.0], Some("Plain, 3\"\nlong"), &[]);
    // The same size with another shape.
    b.equipment[3].material = Some("Oak".into());
    let bigger = b.equipment[4].shape.mesh.clone();
    let turned = crate::Mesh::new(bigger.vertices().to_vec(), bigger.faces().iter().rev().copied().collect()).unwrap();
    let mut other = b.equipment[2].clone();
    (other.shape, other.key) = (Arc::new(crate::building::EquipmentShape { mesh: turned, unit_m: 1e-3 }), "other".into());
    b.equipment.push(other);
    let s = b.schedules().unwrap();
    assert_eq!(s.equipment.columns[9..], ["Power", "Montana_Equipment.ID", "Pset_X.ID", "Montana_Equipment.material"]);
    let rooms = column(&s.equipment, "room");
    let want = [("Light 1", "0.10 Office"), ("Light 2", "1.02 Hall"), ("Table 1", "0.02 Hall"), ("Table 2", "0.02 Hall"), ("Table 3", "")];
    for (name, room) in want {
        assert_eq!(rooms[name], room, "{name}");
    }
    assert_eq!(column(&s.equipment, "above_storey_mm")["Light 2"], "2680");
    assert_eq!(cells(&s.equipment_types, 0), "L-60|light|L-60||600 x 600 x 60|30 W|varies|||2|Level 0: 1; Level 1: 1|Light 1; Light 2");
    let names: Vec<_> = s.equipment_types.rows.iter().map(|r| r[0].as_str()).collect();
    assert_eq!(names, ["L-60", "Plain, 3\"\nlong", "Table 1200 x 800 x 740 mm", "Table 1200 x 800 x 740 mm (2)"]);
    assert_eq!(column(&s.equipment_types, "material")["Table 1200 x 800 x 740 mm"], VARIES);
    // The types the file has go by the same names.
    let mut file = Vec::new();
    write_ifc(&b, "", &mut file).unwrap();
    let file = String::from_utf8(file).unwrap();
    assert_eq!(file.matches("IFCFURNITURETYPE(").count(), 2);
    assert!(file.lines().any(|l| l.contains("IFCFURNITURETYPE(") && l.contains(",'Table 1200 x 800 x 740 mm',")));
    assert!(s.equipment.to_csv().contains(",\"Plain, 3\"\"\nlong\","));
}

#[test]
fn the_notes_say_what_is_missing_or_misleading() {
    let mut b = house();
    b.walls[2].openings = vec![opening(5.0, 0.0, [1000.0, 2000.0], None, None)];
    b.walls[9].openings[0].name = Some("D0".into());
    b.rooms[3].number = Some("1-2".into());
    b.stairs = vec![stair_for_tests(StairShape::Straight, 17, 0)];
    b.members = vec![BuildingMember {
        ends: [DVec3::ZERO, DVec3::Z * 3.0],
        up: DVec3::X,
        shape: "circle 100".parse().unwrap(),
        material: material("Steel", 7850.0),
        kind: MemberKind::Column,
        name: None,
        key: "0".into(),
    }];
    let notes = b.schedules().unwrap().notes;
    let says = [
        "Not listed: 1 beam, column or brace and 1 stair; `parts_list` lists the members",
        "Not listed: 1 wall opening with no door or window in it",
        "Numbered in the building's order, so that a new one before them moves the numbers on: 4 windows, 10 walls, 2 slabs. Those with a name of their own keep it",
        "More than one door has the name D0 (2 times)",
        "Spreadsheets can turn room numbers into other numbers or dates when they open the file, here 0.10, 1.10, 1-2: import the column `room` as text",
    ];
    assert_eq!(notes, says);
}

#[test]
fn what_a_roof_cuts_off_has_no_height() {
    let mut b = house();
    let mut roof = b.slabs[1].clone();
    // From 6.6 m at x = 0 down to 5.6 m at x = 10.
    roof.outline.iter_mut().for_each(|p| p.z = 6.6 - 0.1 * p.x);
    (roof.kind, roof.key) = (SlabKind::Roof, "roof".into());
    let cover = roof.cover(1.0).unwrap();
    b.walls[5].under = vec![cover.clone()];
    b.rooms[3].under = vec![cover];
    b.slabs.push(roof);
    b.slabs[1].openings = vec![SlabOpening {
        outline: [[1.0, 1.0], [2.0, 1.0], [2.0, 2.0], [1.0, 2.0]].map(|[x, y]| DVec3::new(x, y, 3.2)).to_vec(),
        name: None,
        key: "o".into(),
    }];
    let s = b.schedules().unwrap();
    let heights = column(&s.walls, "height_mm");
    assert_eq!((heights["Wall 6"].as_str(), heights["Wall 7"].as_str()), ("", "3000"));
    assert_eq!(column(&s.rooms, "height_mm")["1.02"], "");
    assert_eq!(column(&s.slabs, "slope_deg")["Roof 1"], "5.71");
    assert_eq!([&s.slabs.rows[1][7], &s.slabs.rows[1][8], &s.slabs.rows[1][12]], ["42.84", "41.84", "1"]);
    assert!(s.notes[0].starts_with("No height is given for 1 wall and 1 room, as"), "{:?}", s.notes);
}

#[test]
fn units_change_nothing_but_the_model() {
    let in_mm = house().in_unit(0.001);
    assert_eq!(in_mm.schedules().unwrap(), house().schedules().unwrap());
}

#[test]
fn names_are_sorted_and_put_in_short_by_their_numbers() {
    let mut names = ["D10", "D2", "D1", "D3", "A", "D1.10", "D1.9"];
    names.sort_by_key(|n| by_number(n));
    assert_eq!(names, ["A", "D1", "D1.9", "D1.10", "D2", "D3", "D10"]);
    let short = |names: &[&str]| names_in_short(names);
    assert_eq!(short(&["D1", "D2", "D3", "D5", "D6", "Hall", "E08", "E09", "E10", "E11"]), "D1 to D3; D5; D6; Hall; E08 to E11");
    assert_eq!(short(&["7", "8", "9", "9", "99999999999999999999999"]), "7 to 9; 9; 99999999999999999999999");
    assert_eq!(short(&["E1", "E02", "E03", "ห้อง 1", "ห้อง 2", "ห้อง 3"]), "E1; E02; E03; ห้อง 1 to ห้อง 3");
    assert_eq!((number(-0.00001, 1), m2(-0.0), mm(1.2345678)), ("0".into(), "0.00".into(), "1234.6".into()));
}

#[test]
fn columns_are_picked_in_order_with_their_headings() {
    let s = house().schedules().unwrap();
    let picked = s.rooms.pick(&[("area_m2", "Area"), ("frame", "Frame"), ("room", "No."), ("name", "name"), ("area_m2", "Again")]);
    assert_eq!((picked.columns.join("|"), cells(&picked, 0)), ("No.|Area|name".into(), "0.02|18.24|Hall".into()));
    assert_eq!(s.rooms.pick(&[("name", "Name")]).columns, ["room", "Name"]);
    assert_eq!(s.rooms.pick(&[("frame", "Frame")]), s.rooms);
}
