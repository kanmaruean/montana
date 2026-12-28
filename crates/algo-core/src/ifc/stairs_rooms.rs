//! Stairs and rooms in an IFC file.
//!
//! A stair is an `IfcStair` without a shape of its own, put together (`IfcRelAggregates`) from an
//! `IfcStairFlight` for each flight, its side swept across its width, and an `IfcSlab` for the
//! landing. A room is an `IfcSpace` that belongs to its storey, its floor swept up to the ceiling
//! and cut off by the slabs above it. IFC calls a room's number `Name` and its name `LongName`.

use std::collections::BTreeMap;

use glam::{DVec2, DVec3};

use super::walls_slabs::{Plate, PlateTypes, label, logical};
use super::{File, Id, Level, MAX_LABEL, Materials, Seen, Shared, mm, real, refs, rounded, text};
use crate::building::{Building, FlightBody, RoomBody, Stair, StairShape};
use crate::error::Result;

/// How rooms are shown: light blue, mostly seen through.
const ROOM_COLOR: [f64; 3] = [0.73, 0.83, 0.92];
const ROOM_TRANSPARENCY: f64 = 0.7;

/// What IFC and people call a stair of this shape.
fn words(shape: StairShape) -> (&'static str, &'static str) {
    match shape {
        StairShape::Straight => ("STRAIGHT_RUN_STAIR", "Straight stair"),
        StairShape::StraightLanding => ("TWO_STRAIGHT_RUN_STAIR", "Straight stair with a landing"),
        StairShape::QuarterLeft => ("QUARTER_TURN_STAIR", "Quarter turn stair to the left"),
        StairShape::QuarterRight => ("QUARTER_TURN_STAIR", "Quarter turn stair to the right"),
        StairShape::HalfLeft => ("HALF_TURN_STAIR", "Half turn stair to the left"),
        StairShape::HalfRight => ("HALF_TURN_STAIR", "Half turn stair to the right"),
    }
}

/// Stairs or flights that are alike.
struct StepsType {
    /// With `IFC` in front and `TYPE` behind the entity.
    entity: &'static str,
    predefined: &'static str,
    parts: Vec<Id>,
}

impl File {
    pub(super) fn stairs<'a>(
        &mut self,
        b: &'a Building,
        shared: &Shared,
        materials: &mut Materials<'a>,
        storeys: &mut [Level],
        on_storey: &[usize],
        plates: &mut PlateTypes,
    ) -> Result<()> {
        let bodies = b.stair_bodies()?;
        let mut seen = Seen::default();
        let mut types: BTreeMap<String, StepsType> = BTreeMap::new();
        for (i, ((stair, body), &on)) in b.stairs.iter().zip(&bodies).zip(on_storey).enumerate() {
            let (material, material_id, style) = materials.of(self, &stair.material);
            let storey = &mut storeys[on];
            let key = seen.key(&stair.key);
            let (name, tag) = label(&stair.name, "Stair", "ST", i + 1);
            let (predefined, title) = words(stair.shape);
            let [rise, going] = body.flights[0].step.map(|v| rounded(v * 1e3, 1e3));
            let steps = format!("{rise} x {going} mm");
            let designation = format!("{title}, {} risers {steps}", stair.risers);
            let place = self.placed(storey.place, stair.foot - DVec3::Z * storey.elevation, DVec3::Z, stair.axes()[0]);
            let id = self.guid("stair", &key);
            let element = self.add(
                "IFCSTAIR",
                format_args!("'{id}',$,{},$,{},#{place},$,{},.{predefined}.", text(&name), text(&designation), text(&tag)),
            );
            storey.parts.push(element);
            let treads = body.flights.iter().map(FlightBody::treads).sum();
            let own = [("IsExternal", logical(stair.external)), ("LoadBearing", logical(stair.load_bearing))];
            self.steps_properties("Stair", element, &designation, stair, [stair.risers, treads], body.flights[0].step, &own, &key);
            types
                .entry(designation)
                .or_insert_with(|| StepsType { entity: "STAIR", predefined, parts: Vec::new() })
                .parts
                .push(element);

            // Room for what tells the parts apart in the longest name a file takes.
            let short: String = name.chars().take(MAX_LABEL - 20).collect();
            let short_tag: String = tag.chars().take(MAX_LABEL - 20).collect();
            let mut parts = Vec::new();
            for (n, flight) in body.flights.iter().enumerate() {
                let key = format!("{key}/flight {n}");
                let place = self.placed(place, flight.foot, DVec3::Z, flight.along.extend(0.0));
                let shape = self.flight_shape(shared, flight, style);
                let designation = format!("Flight of {} risers {steps}, {} mm wide", flight.risers, rounded(flight.width * 1e3, 1e3));
                let id = self.guid("stair flight", &key);
                let part = self.add(
                    "IFCSTAIRFLIGHT",
                    format_args!(
                        "'{id}',$,{},$,{},#{place},#{shape},{},{},{},{},{},.STRAIGHT.",
                        text(&format!("{short}, flight {}", n + 1)),
                        text(&designation),
                        text(&format!("{short_tag}.{}", n + 1)),
                        flight.risers,
                        flight.treads(),
                        mm(flight.step[0]),
                        mm(flight.step[1])
                    ),
                );
                let count = [flight.risers, flight.treads()];
                self.steps_properties("StairFlight", part, &designation, stair, count, flight.step, &[], &key);
                let volume = flight.volume();
                let slope = flight.step[0].hypot(flight.step[1]) * flight.treads() as f64;
                let list = [("LENGTH", "Length", slope * 1e3), ("VOLUME", "GrossVolume", volume), ("VOLUME", "NetVolume", volume)];
                self.quantities("StairFlight", &list, part, "stair flight ", &key);
                types
                    .entry(designation)
                    .or_insert_with(|| StepsType { entity: "STAIRFLIGHT", predefined: "STRAIGHT", parts: Vec::new() })
                    .parts
                    .push(part);
                parts.push(part);
            }
            let id = self.guid("stair material", &key);
            self.add("IFCRELASSOCIATESMATERIAL", format_args!("'{id}',$,$,$,({}),#{material_id}", refs(&parts)));

            for (n, landing) in body.landings.iter().enumerate() {
                let key = format!("{key}/landing {n}");
                let place = self.placed(place, landing.corner, DVec3::Z, DVec3::X);
                let size = landing.size;
                let profile = self.outline(&[DVec2::ZERO, DVec2::new(size.x, 0.0), size, DVec2::new(0.0, size.y)]);
                let solid = self.swept(shared, profile, landing.thickness);
                self.add("IFCSTYLEDITEM", format_args!("#{solid},(#{style}),$"));
                let body = self.body(shared, &[solid]);
                let shape = self.add("IFCPRODUCTDEFINITIONSHAPE", format_args!("$,$,(#{body})"));
                let plate = Plate {
                    class: "Slab",
                    predefined: "LANDING",
                    label: (format!("{short}, landing"), format!("{short_tag}.L")),
                    key: &key,
                    place,
                    shape,
                    thickness: landing.thickness,
                    offset: 0.0,
                    material: &stair.material,
                    material_id: (material, material_id),
                    load_bearing: stair.load_bearing,
                    external: stair.external,
                };
                let part = self.plate(&plate, &[], plates);
                let area = size.x * size.y;
                let own = [
                    ("LENGTH", "Width", landing.thickness * 1e3),
                    ("LENGTH", "Perimeter", 2.0 * (size.x + size.y) * 1e3),
                    ("AREA", "GrossArea", area),
                    ("AREA", "NetArea", area),
                ];
                self.plate_quantities(&plate, part, &own, [area * landing.thickness; 2]);
                parts.push(part);
            }
            let id = self.guid("stair parts", &key);
            self.add("IFCRELAGGREGATES", format_args!("'{id}',$,$,$,#{element},({})", refs(&parts)));
        }
        for (designation, t) in &types {
            let id = self.guid("steps type", designation);
            let kind = self.add(
                &format!("IFC{}TYPE", t.entity),
                format_args!("'{id}',$,{},$,$,$,$,$,$,.{}.", text(designation), t.predefined),
            );
            let id = self.guid("steps type parts", designation);
            self.add("IFCRELDEFINESBYTYPE", format_args!("'{id}',$,$,$,({}),#{kind}", refs(&t.parts)));
        }
        Ok(())
    }

    /// What a stair or a flight has in common with others; `class` names the property set.
    #[allow(clippy::too_many_arguments)]
    fn steps_properties(
        &mut self,
        class: &str,
        element: Id,
        designation: &str,
        stair: &Stair,
        [risers, treads]: [usize; 2],
        [rise, going]: [f64; 2],
        more: &[(&str, &str)],
        key: &str,
    ) {
        let length = |v: f64| format!("IFCPOSITIVELENGTHMEASURE({})", mm(v));
        let count = |n: usize| format!("IFCCOUNTMEASURE({n})");
        let mut props = vec![
            self.property("Reference", &format!("IFCIDENTIFIER({})", text(designation))),
            self.property("NumberOfRiser", &count(risers)),
            self.property("NumberOfTreads", &count(treads)),
            self.property("RiserHeight", &length(rise)),
            self.property("TreadLength", &length(going)),
            self.property("WaistThickness", &length(stair.thickness_mm * 1e-3)),
        ];
        props.extend(more.iter().map(|(name, value)| self.property(name, value)));
        let id = self.guid(&format!("{class} properties"), key);
        let set = self.add("IFCPROPERTYSET", format_args!("'{id}',$,'Pset_{class}Common',$,({})", refs(&props)));
        self.attach(set, element, &format!("{class} has properties"), key);
    }

    /// The flight's line of climb and solid, in its own axes: x the way it climbs, from the foot
    /// of its first riser.
    fn flight_shape(&mut self, s: &Shared, flight: &FlightBody, style: Id) -> Id {
        let top = DVec3::new(flight.run(), 0.0, flight.treads() as f64 * flight.step[0]);
        let (start, end) = (self.point(DVec3::ZERO), self.point(top));
        let line = self.add("IFCPOLYLINE", format_args!("(#{start},#{end})"));
        let axis = self.add("IFCSHAPEREPRESENTATION", format_args!("#{},'Axis','Curve3D',(#{line})", s.axis_context));
        // Its side seen from the right, swept from the left edge toward the viewer.
        let profile = self.outline(&flight.outline);
        let at = self.axes(DVec3::Y * (0.5 * flight.width), -DVec3::Y, DVec3::X);
        let solid = self.add("IFCEXTRUDEDAREASOLID", format_args!("#{profile},#{at},#{},{}", s.z, mm(flight.width)));
        self.add("IFCSTYLEDITEM", format_args!("#{solid},(#{style}),$"));
        let body = self.body(s, &[solid]);
        self.add("IFCPRODUCTDEFINITIONSHAPE", format_args!("$,$,(#{axis},#{body})"))
    }

    pub(super) fn rooms(&mut self, b: &Building, shared: &Shared, storeys: &[Level], on_storey: &[usize]) -> Result<()> {
        let bodies = b.room_bodies()?;
        if bodies.is_empty() {
            return Ok(());
        }
        let [red, green, blue] = ROOM_COLOR.map(real);
        let color = self.add("IFCCOLOURRGB", format_args!("$,{red},{green},{blue}"));
        let clear = real(ROOM_TRANSPARENCY);
        let shading = self.add("IFCSURFACESTYLERENDERING", format_args!("#{color},{clear},$,$,$,$,$,$,.NOTDEFINED."));
        let style = self.add("IFCSURFACESTYLE", format_args!("'Room',.BOTH.,(#{shading})"));
        let mut seen = Seen::default();
        let mut by_storey: BTreeMap<usize, Vec<Id>> = BTreeMap::new();
        for (i, ((room, body), &on)) in b.rooms.iter().zip(&bodies).zip(on_storey).enumerate() {
            let storey = &storeys[on];
            let place = self.placed(storey.place, body.origin - DVec3::Z * storey.elevation, DVec3::Z, DVec3::X);
            let shape = self.room_shape(shared, body, style);
            let key = seen.key(&room.key);
            let number = room.number.clone().unwrap_or_else(|| (i + 1).to_string());
            let name = room.name.as_deref().map_or("$".to_string(), text);
            let id = self.guid("room", &key);
            let space = self.add(
                "IFCSPACE",
                format_args!("'{id}',$,{},$,$,#{place},#{shape},{name},.ELEMENT.,.SPACE.,$", text(&number)),
            );
            by_storey.entry(on).or_default().push(space);
            let props = [
                self.property("Reference", &format!("IFCIDENTIFIER({})", text(&number))),
                self.property("IsExternal", logical(room.external)),
            ];
            let id = self.guid("room properties", &key);
            let set = self.add("IFCPROPERTYSET", format_args!("'{id}',$,'Pset_SpaceCommon',$,({})", refs(&props)));
            self.attach(set, space, "room has properties", &key);
            let (area, volume) = (body.area(), body.volume());
            let mut list = vec![
                ("LENGTH", "GrossPerimeter", body.perimeter() * 1e3),
                ("AREA", "GrossFloorArea", area),
                ("AREA", "NetFloorArea", area),
                ("VOLUME", "GrossVolume", volume),
                ("VOLUME", "NetVolume", volume),
            ];
            // One height only where it is the same all over.
            if body.level {
                list.insert(0, ("LENGTH", "Height", body.height * 1e3));
            }
            self.quantities("Space", &list, space, "room ", &key);
        }
        for (on, rooms) in by_storey {
            let id = self.guid("storey rooms", &on.to_string());
            self.add("IFCRELAGGREGATES", format_args!("'{id}',$,$,$,#{},({})", storeys[on].storey, refs(&rooms)));
        }
        Ok(())
    }

    fn room_shape(&mut self, s: &Shared, body: &RoomBody, style: Id) -> Id {
        let outline = self.ring(&body.outline);
        let holes: Vec<Id> = body.holes.iter().map(|h| self.ring(h)).collect();
        let profile = if holes.is_empty() {
            self.add("IFCARBITRARYCLOSEDPROFILEDEF", format_args!(".AREA.,$,#{outline}"))
        } else {
            self.add("IFCARBITRARYPROFILEDEFWITHVOIDS", format_args!(".AREA.,$,#{outline},({})", refs(&holes)))
        };
        let body = if body.level {
            let solid = self.swept(s, profile, body.height);
            self.add("IFCSTYLEDITEM", format_args!("#{solid},(#{style}),$"));
            self.body(s, &[solid])
        } else {
            self.cut_off(s, profile, &body.top, style)
        };
        self.add("IFCPRODUCTDEFINITIONSHAPE", format_args!("$,$,(#{body})"))
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;

    use super::*;
    use crate::building::{Room, stair_for_tests};
    use crate::ifc::write_ifc;

    fn lines<'a>(file: &'a str, entity: &str) -> Vec<&'a str> {
        let start = format!("={entity}(");
        file.lines().filter(|l| l.contains(&start)).collect()
    }

    fn id(line: &str) -> &str {
        line.split('=').next().unwrap()
    }

    fn room(key: &str, x: f64, z: f64) -> Room {
        let outline = [[x, 0.0], [x + 4.0, 0.0], [x + 4.0, 3.0], [x, 3.0]].map(|[x, y]| DVec3::new(x, y, z)).to_vec();
        Room {
            outline,
            holes: Vec::new(),
            height: Some(2.5),
            under: Vec::new(),
            name: Some("Kitchen".into()),
            number: None,
            external: false,
            key: key.into(),
        }
    }

    #[test]
    fn stairs_and_rooms_hang_together_as_ifc_wants() {
        let long = "x".repeat(255);
        let mut b = Building { unit_m: 1.0, ..Default::default() };
        b.stairs = vec![stair_for_tests(StairShape::QuarterRight, 18, 10), stair_for_tests(StairShape::Straight, 17, 0)];
        b.stairs[1].name = Some(long.clone());
        b.rooms = vec![room("0", 10.0, 0.0), room("1", 20.0, 3.2), room("1", 30.0, 3.2)];
        b.rooms[1].number = Some("1.01".into());
        let mut out = Vec::new();
        write_ifc(&b, "Test", &mut out).unwrap();
        let f = String::from_utf8(out).unwrap();
        let count = |e: &str| lines(&f, e).len();
        assert_eq!(["IFCSTAIR", "IFCSTAIRFLIGHT", "IFCSLAB", "IFCSPACE", "IFCBUILDINGSTOREY"].map(count), [2, 3, 1, 3, 2]);
        assert_eq!(["IFCSTAIRTYPE", "IFCSTAIRFLIGHTTYPE", "IFCSLABTYPE"].map(count), [2, 3, 1]);
        assert!(lines(&f, "IFCSTAIR")[0].ends_with(",$,'ST1',.QUARTER_TURN_STAIR.);"));
        let step = 3200.0 / 18.0;
        assert!(lines(&f, "IFCSTAIRFLIGHT")[0].ends_with(&format!(",'ST1.1',10,9,{},270.,.STRAIGHT.);", mm(step * 1e-3))));
        assert!(lines(&f, "IFCSPACE")[0].contains(",'1',$,$,") && lines(&f, "IFCSPACE")[0].ends_with(",'Kitchen',.ELEMENT.,.SPACE.,$);"));
        assert!(lines(&f, "IFCSPACE")[1].contains(",'1.01',$,$,"));

        // Only the stairs stand on the storey: flights and landings are parts of theirs, rooms of
        // the storey itself.
        let on_storey = lines(&f, "IFCRELCONTAINEDINSPATIALSTRUCTURE");
        let stairs: Vec<&str> = lines(&f, "IFCSTAIR").into_iter().map(id).collect();
        assert!(on_storey.len() == 1 && on_storey[0].contains(&format!(",({}),", stairs.join(","))));
        let parts: Vec<&str> = lines(&f, "IFCSTAIRFLIGHT")[..2].iter().chain(&lines(&f, "IFCSLAB")).map(|l| id(l)).collect();
        let wholes = lines(&f, "IFCRELAGGREGATES");
        assert!(wholes.iter().any(|l| l.ends_with(&format!(",{},({}));", stairs[0], parts.join(",")))));
        let rooms: Vec<&str> = lines(&f, "IFCSPACE").into_iter().map(id).collect();
        let storeys: Vec<&str> = lines(&f, "IFCBUILDINGSTOREY").into_iter().map(id).collect();
        assert!(wholes.iter().any(|l| l.ends_with(&format!(",{},({}));", storeys[0], rooms[0]))));
        assert!(wholes.iter().any(|l| l.ends_with(&format!(",{},({}));", storeys[1], rooms[1..].join(",")))));

        // Names stay within what a label holds, and every id is its own.
        assert!(f.contains(&format!("'{}, flight 1'", &long[..235])));
        let ids: Vec<&str> = f.lines().filter_map(|l| l.split_once("('")?.1.split_once("',$,").map(|p| p.0)).filter(|s| s.len() == 22).collect();
        assert_eq!(ids.iter().collect::<BTreeSet<_>>().len(), ids.len());
        b.rooms[0].number = Some("9".repeat(256));
        assert!(write_ifc(&b, "", &mut Vec::new()).unwrap_err().to_string().contains("255"));
    }
}
