//! Equipment: what stands or hangs in a building and is no part of its structure, such as
//! loudspeakers, ducts, pipes, lights and furniture. Its shape is a mesh in the thing's own axes,
//! which copies share, and its kind one of IFC's.

use std::collections::BTreeMap;
use std::sync::{Arc, LazyLock};

use glam::DVec3;

use super::{Building, MaterialKind, invalid};
use crate::error::Result;
use crate::geometry::Mesh;
use crate::plane::Plane;

/// Words for the usual kinds, with the IFC class and predefined type (empty for none) they stand
/// for. The first word for a kind is the one Montana uses.
const WORDS: [(&str, &str, &str); 58] = [
    ("other", "IfcBuildingElementProxy", ""),
    ("speaker", "IfcAudioVisualAppliance", "SPEAKER"),
    ("loudspeaker", "IfcAudioVisualAppliance", "SPEAKER"),
    ("display", "IfcAudioVisualAppliance", "DISPLAY"),
    ("projector", "IfcAudioVisualAppliance", "PROJECTOR"),
    ("camera", "IfcAudioVisualAppliance", "CAMERA"),
    ("microphone", "IfcAudioVisualAppliance", "MICROPHONE"),
    ("amplifier", "IfcAudioVisualAppliance", "AMPLIFIER"),
    ("network_device", "IfcCommunicationsAppliance", "NETWORKAPPLIANCE"),
    ("light", "IfcLightFixture", ""),
    ("outlet", "IfcOutlet", ""),
    ("switch", "IfcSwitchingDevice", ""),
    ("junction_box", "IfcJunctionBox", ""),
    ("distribution_board", "IfcElectricDistributionBoard", "DISTRIBUTIONBOARD"),
    ("cable_tray", "IfcCableCarrierSegment", "CABLETRAYSEGMENT"),
    ("trunking", "IfcCableCarrierSegment", "CABLETRUNKINGSEGMENT"),
    ("conduit", "IfcCableCarrierSegment", "CONDUITSEGMENT"),
    ("cable", "IfcCableSegment", "CABLESEGMENT"),
    ("sensor", "IfcSensor", ""),
    ("smoke_detector", "IfcSensor", "SMOKESENSOR"),
    ("motion_sensor", "IfcSensor", "MOVEMENTSENSOR"),
    ("thermostat", "IfcUnitaryControlElement", "THERMOSTAT"),
    ("alarm", "IfcAlarm", ""),
    ("sprinkler", "IfcFireSuppressionTerminal", "SPRINKLER"),
    ("duct", "IfcDuctSegment", "RIGIDSEGMENT"),
    ("duct_fitting", "IfcDuctFitting", ""),
    ("air_terminal", "IfcAirTerminal", ""),
    ("diffuser", "IfcAirTerminal", "DIFFUSER"),
    ("damper", "IfcDamper", ""),
    ("fan", "IfcFan", ""),
    ("air_handler", "IfcUnitaryEquipment", "AIRHANDLER"),
    ("air_conditioner", "IfcUnitaryEquipment", "AIRCONDITIONINGUNIT"),
    ("chiller", "IfcChiller", ""),
    ("boiler", "IfcBoiler", ""),
    ("radiator", "IfcSpaceHeater", "RADIATOR"),
    ("pipe", "IfcPipeSegment", "RIGIDSEGMENT"),
    ("pipe_fitting", "IfcPipeFitting", ""),
    ("valve", "IfcValve", ""),
    ("pump", "IfcPump", ""),
    ("tank", "IfcTank", ""),
    ("sanitary", "IfcSanitaryTerminal", ""),
    ("toilet", "IfcSanitaryTerminal", "TOILETPAN"),
    ("washbasin", "IfcSanitaryTerminal", "WASHHANDBASIN"),
    ("sink", "IfcSanitaryTerminal", "SINK"),
    ("furniture", "IfcFurniture", ""),
    ("table", "IfcFurniture", "TABLE"),
    ("desk", "IfcFurniture", "DESK"),
    ("chair", "IfcFurniture", "CHAIR"),
    ("sofa", "IfcFurniture", "SOFA"),
    ("shelf", "IfcFurniture", "SHELF"),
    ("bed", "IfcFurniture", "BED"),
    ("elevator", "IfcTransportElement", "ELEVATOR"),
    ("escalator", "IfcTransportElement", "ESCALATOR"),
    ("railing", "IfcRailing", ""),
    ("ceiling", "IfcCovering", "CEILING"),
    ("bracket", "IfcDiscreteAccessory", "BRACKET"),
    ("machine", "IfcBuildingElementProxy", ""),
    ("object", "IfcBuildingElementProxy", ""),
];

/// An IFC4 class of things that can be placed in a building.
struct Class {
    name: &'static str,
    /// The predefined types it has; `None` for a class without that attribute (`-` in the file).
    predefined: Option<Vec<&'static str>>,
    /// Whether objects of it can share a type: some general classes have none (`--` in the file).
    has_type: bool,
}

/// The classes by their names in lower case.
type Classes = BTreeMap<String, Class>;
static CLASSES: LazyLock<Classes> = LazyLock::new(|| {
    let lines = include_str!("ifc_kinds.txt").lines();
    lines
        .filter_map(|line| {
            let mut words = line.split_whitespace();
            let name = words.next()?;
            let types: Vec<&str> = words.collect();
            let class = Class { name, has_type: types != ["--"], predefined: (!matches!(types[..], ["-" | "--"])).then_some(types) };
            Some((name.to_ascii_lowercase(), class))
        })
        .collect()
});

/// What a piece of equipment is, in IFC's words.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct EquipmentKind {
    /// An IFC4 class, such as `IfcDuctSegment`.
    pub class: &'static str,
    /// One of the predefined types of that class, such as `RIGIDSEGMENT`.
    pub predefined: Option<&'static str>,
    /// The class asked for, when IFC4 has none of that name and the general one,
    /// `IfcBuildingElementProxy`, stands in for it.
    pub stands_for: Option<String>,
}

impl EquipmentKind {
    /// The words [`EquipmentKind::parse`] knows, without the second ones for a kind.
    pub fn words() -> Vec<&'static str> {
        let first = |i: usize| WORDS[..i].iter().all(|w| (w.1, w.2) != (WORDS[i].1, WORDS[i].2));
        (0..WORDS.len()).filter(|&i| first(i)).map(|i| WORDS[i].0).collect()
    }

    /// A kind from a word (`speaker`), a class (`IfcDuctSegment`) or a class with a predefined
    /// type (`IfcSensor.SMOKESENSOR`), capitals or not. Nothing makes the general kind.
    pub fn parse(text: &str) -> Result<Self> {
        let text = text.trim();
        let word = if text.is_empty() { "other".into() } else { text.to_ascii_lowercase().replace([' ', '-'], "_") };
        if let Some(&(_, class, predefined)) = WORDS.iter().find(|w| w.0 == word) {
            let predefined = Some(predefined).filter(|p| !p.is_empty());
            return Ok(Self { class, predefined, stands_for: None });
        }
        let (name, predefined) = text.split_once('.').map_or((text, ""), |(c, p)| (c.trim(), p.trim()));
        let lower = name.to_ascii_lowercase();
        // Older files have a class of their own for simple walls and the like, and files that hold
        // products only have their types.
        let bare = ["standardcase", "elementedcase", "type", "style"].iter().find_map(|end| lower.strip_suffix(end));
        let known = [Some(lower.as_str()), bare].into_iter().flatten().find_map(|n| {
            CLASSES.get(n).or_else(|| CLASSES.get(&format!("ifc{n}")))
        });
        let Some(&Class { name: class, predefined: ref types, .. }) = known else {
            if lower.starts_with("ifc") {
                let proxy = Self::parse("other")?;
                return Ok(Self { stands_for: Some(name.to_string()), ..proxy });
            }
            return Err(invalid(format!(
                "unknown kind of equipment '{text}'; use one of {}, or an IFC class such as `IfcValve` or `IfcSensor.CO2SENSOR`",
                Self::words().join(", ")
            )));
        };
        let types = types.as_deref().unwrap_or_default();
        let predefined = match predefined.to_ascii_uppercase().as_str() {
            "" | "NOTDEFINED" => None,
            p => Some(*types.iter().find(|t| **t == p).ok_or_else(|| {
                invalid(if types.is_empty() {
                    format!("{class} has no predefined types, so '{text}' can only be `{class}`")
                } else {
                    format!("{class} has no predefined type '{p}'; it has {}", types.join(", "))
                })
            })?),
        };
        Ok(Self { class, predefined, stands_for: None })
    }

    /// Whether the class has an attribute for a predefined type.
    pub fn has_predefined(&self) -> bool {
        CLASSES.get(&self.class.to_ascii_lowercase()).is_some_and(|c| c.predefined.is_some())
    }

    /// Whether IFC has a type for things of this class.
    pub fn has_type(&self) -> bool {
        CLASSES.get(&self.class.to_ascii_lowercase()).is_some_and(|c| c.has_type)
    }

    fn word(&self) -> Option<&'static str> {
        let same = |w: &&(&str, &str, &str)| w.1 == self.class && w.2 == self.predefined.unwrap_or_default();
        WORDS.iter().find(same).map(|w| w.0)
    }

    /// The word for it, or its class where there is none.
    pub fn label(&self) -> &'static str {
        self.word().unwrap_or(self.class)
    }

    /// The colour things of this kind get when they have none: blue-grey for air, green for water,
    /// yellow for electricity, and so on.
    pub fn color(&self) -> [u8; 3] {
        let any = |words: &[&str]| words.iter().any(|w| self.class.contains(w));
        if any(&["Duct", "Air", "Damper", "Fan", "Unitary", "Chiller", "Coil", "Humidifier", "CooledBeam"]) {
            [122, 164, 200]
        } else if any(&["Pipe", "Valve", "Pump", "Tank", "Boiler", "Heater", "Waste", "Interceptor"]) {
            [98, 158, 122]
        } else if any(&["Cable", "Outlet", "Junction", "Electric", "Switching", "Light", "Lamp", "Protective", "Transformer", "Solar"]) {
            [222, 178, 78]
        } else if any(&["FireSuppression", "Alarm", "Sensor"]) {
            [200, 92, 82]
        } else if any(&["AudioVisual", "Communications"]) {
            [84, 92, 112]
        } else if any(&["Furni"]) {
            [190, 152, 112]
        } else {
            MaterialKind::Other.color()
        }
    }

    /// What to call one that has no name: `Speaker`, `Audio visual appliance`.
    pub fn title(&self) -> String {
        let word = match self.word() {
            Some("other") => "object".to_string(),
            Some(word) => word.replace('_', " "),
            None => {
                let mut out = String::new();
                for c in self.class.trim_start_matches("Ifc").chars() {
                    if c.is_ascii_uppercase() && !out.is_empty() {
                        out.push(' ');
                    }
                    out.push(c.to_ascii_lowercase());
                }
                out
            }
        };
        word[..1].to_ascii_uppercase() + &word[1..]
    }
}

/// The shape of a piece of equipment in its own axes, which any number of copies share.
#[derive(Debug, Clone, PartialEq)]
pub struct EquipmentShape {
    pub mesh: Mesh,
    /// Metres per unit of the mesh, whatever the building is measured in.
    pub unit_m: f64,
}

impl EquipmentShape {
    /// Width, depth and height along its own axes, in mm.
    pub fn size_mm(&self) -> [f64; 3] {
        let size = self.mesh.bbox().map_or([0.0; 3], |b| b.size());
        size.map(|v| v * self.unit_m * 1e3)
    }
}

/// One loudspeaker, length of duct, table or other thing in a building.
#[derive(Debug, Clone, PartialEq)]
pub struct Equipment {
    pub shape: Arc<EquipmentShape>,
    /// Where its own axes are, in the building's units.
    pub place: Plane,
    pub kind: EquipmentKind,
    /// The designer's own name for it.
    pub name: Option<String>,
    /// The product it is one of, which others may be too.
    pub product: Option<String>,
    pub material: Option<String>,
    /// Set (empty for Montana's own), name and value.
    pub properties: Vec<[String; 3]>,
    /// Where it comes from, the same each time a graph runs: its identity in a file.
    pub key: String,
}

impl Equipment {
    pub(super) fn check(&self) -> Result<()> {
        if self.shape.mesh.faces().is_empty() {
            return Err(invalid("its shape has no faces"));
        }
        if !(self.shape.unit_m.is_finite() && self.shape.unit_m > 0.0) {
            return Err(invalid(format!("the unit of its shape must be > 0 metres, got {}", self.shape.unit_m)));
        }
        Ok(())
    }

    fn points(&self, unit_m: f64) -> impl Iterator<Item = DVec3> {
        let k = self.shape.unit_m / unit_m;
        let [x, y, z] = [self.place.x_axis(), self.place.y_axis(), self.place.normal()];
        self.shape.mesh.vertices().iter().map(move |p| self.place.origin() + (x * p.x + y * p.y + z * p.z) * k)
    }

    /// Its mesh where it stands, in a building's units, grey where it has no colours.
    pub fn placed_mesh(&self, unit_m: f64) -> Result<Mesh> {
        let mesh = &self.shape.mesh;
        let colors = mesh.face_colors().map_or_else(|| vec![MaterialKind::Other.color(); mesh.faces().len()], <[_]>::to_vec);
        Mesh::new(self.points(unit_m).collect(), mesh.faces().to_vec())?.with_face_colors(colors)
    }

    /// The lowest and the highest corner of the box around it where it stands, along the world's
    /// axes and in a building's units.
    pub fn reach(&self, unit_m: f64) -> (DVec3, DVec3) {
        let far = DVec3::splat(f64::INFINITY);
        self.points(unit_m).fold((far, -far), |(low, high), p| (low.min(p), high.max(p)))
    }

    /// The heights it reaches from and to, in a building's units.
    pub fn heights(&self, unit_m: f64) -> [f64; 2] {
        let (low, high) = self.reach(unit_m);
        [low.z, high.z]
    }
}

impl Building {
    /// The name and the tag of each piece of equipment: its own name, or its kind and number
    /// (`Duct 3`).
    pub fn equipment_names(&self) -> Vec<(String, String)> {
        let mut counts: BTreeMap<String, usize> = BTreeMap::new();
        let named = |(i, e): (usize, &Equipment)| match &e.name {
            Some(name) => (name.clone(), name.clone()),
            None => {
                let title = e.kind.title();
                let n = counts.entry(title.clone()).or_insert(0);
                *n += 1;
                (format!("{title} {n}"), format!("EQ{}", i + 1))
            }
        };
        self.equipment.iter().enumerate().map(named).collect()
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::building::{Slab, SlabFace, SlabKind, Storey};

    pub(crate) fn item(kind: &str, size: [f64; 3], at: [f64; 3], key: &str) -> Equipment {
        let mesh = Mesh::box_centered(DVec3::Z * (size[2] / 2.0), size.into()).unwrap();
        Equipment {
            shape: Arc::new(EquipmentShape { mesh, unit_m: 1e-3 }),
            place: Plane::new(at.into(), DVec3::Z, None).unwrap(),
            kind: EquipmentKind::parse(kind).unwrap(),
            name: None,
            product: None,
            material: None,
            properties: Vec::new(),
            key: key.into(),
        }
    }

    #[test]
    fn kinds_come_from_words_and_from_ifc() {
        let kind = |t: &str| {
            let k = EquipmentKind::parse(t).unwrap();
            (k.class, k.predefined.unwrap_or("-"), k.label(), k.title())
        };
        assert_eq!(kind("Loudspeaker"), ("IfcAudioVisualAppliance", "SPEAKER", "speaker", "Speaker".into()));
        assert_eq!(kind("smoke detector").1, "SMOKESENSOR");
        assert_eq!(kind("ifcsensor.co2sensor"), ("IfcSensor", "CO2SENSOR", "IfcSensor", "Sensor".into()));
        assert_eq!(kind("IfcAudioVisualAppliance").3, "Audio visual appliance");
        assert_eq!(kind(" "), ("IfcBuildingElementProxy", "-", "other", "Object".into()));
        assert_eq!([kind("IfcWallStandardCase").0, kind("IfcDoorStyle").0, kind("PumpType").0], ["IfcWall", "IfcDoor", "IfcPump"]);
        // A class IFC4 doesn't have keeps its name.
        let sign = EquipmentKind::parse("IfcSign").unwrap();
        assert_eq!((sign.class, sign.stands_for.as_deref()), ("IfcBuildingElementProxy", Some("IfcSign")));
        let error = |t: &str| EquipmentKind::parse(t).unwrap_err().to_string();
        assert!(error("speker").contains("speaker, display"));
        assert!(error("IfcOutlet.SOCKET").contains("POWEROUTLET"));
        assert!(error("IfcFlowTerminal.LAMP").contains("no predefined types"));
        // Every word stands for something the schema has.
        for (word, class, predefined) in WORDS {
            assert_eq!(EquipmentKind::parse(word).unwrap(), EquipmentKind::parse(&format!("{class}.{predefined}")).unwrap());
        }
    }

    #[test]
    fn equipment_goes_on_the_floor_it_belongs_to_and_makes_none() {
        let floor = |z: f64| Slab {
            outline: [[0.0, 0.0], [8.0, 0.0], [8.0, 6.0], [0.0, 6.0]].map(|[x, y]| DVec3::new(x, y, z)).into(),
            openings: Vec::new(),
            thickness_mm: 200.0,
            face: SlabFace::Top,
            kind: SlabKind::Floor,
            material: crate::building::tests::steel(),
            load_bearing: true,
            external: false,
            name: None,
            key: format!("{z}"),
        };
        let mut b = Building { unit_m: 1.0, slabs: vec![floor(0.0), floor(3.2)], ..Default::default() };
        let without = b.levels();
        b.equipment = vec![
            item("table", [1600.0, 800.0, 750.0], [2.0, 2.0, 0.0], "0"),
            // Under the ceiling of the ground floor, and through both floors.
            item("speaker", [200.0, 200.0, 150.0], [2.0, 2.0, 2.85], "1"),
            item("duct", [400.0, 400.0, 6000.0], [5.0, 5.0, 0.4], "2"),
            // Let into the upper floor, standing on it, and in the ground.
            item("outlet", [200.0, 200.0, 90.0], [3.0, 3.0, 3.11], "3"),
            item("table", [1600.0, 800.0, 750.0], [2.0, 2.0, 3.2], "4"),
            item("pipe", [100.0, 100.0, 100.0], [2.0, 2.0, -1.0], "5"),
        ];
        assert_eq!(b.levels(), without);
        assert_eq!(b.on_storey(&without).equipment, [0, 0, 0, 1, 1, 0]);
        let names: Vec<String> = b.equipment_names().into_iter().map(|n| n.0).collect();
        assert_eq!(names, ["Table 1", "Speaker 1", "Duct 1", "Outlet 1", "Table 2", "Pipe 1"]);
        // Alone, it hangs over a ground floor.
        let alone = Building { unit_m: 1.0, equipment: vec![b.equipment[1].clone()], ..Default::default() };
        assert_eq!(alone.levels(), [Storey { name: "Level 0".into(), elevation: 0.0 }]);
    }

    #[test]
    fn shapes_keep_their_size_in_any_unit() {
        let mut turned = item("speaker", [300.0, 200.0, 100.0], [1.0, 2.0, 3.0], "0");
        turned.place = Plane::new(turned.place.origin(), DVec3::X, Some(DVec3::Y)).unwrap();
        let b = Building { unit_m: 1.0, equipment: vec![turned], ..Default::default() };
        let size = |b: &Building| b.to_mesh().unwrap().stats().size.unwrap();
        for (got, want) in size(&b).iter().zip([0.1, 0.3, 0.2]) {
            assert!((got - want).abs() < 1e-12);
        }
        for (got, want) in size(&b.clone().in_unit(1e-3)).iter().zip([100.0, 300.0, 200.0]) {
            assert!((got - want).abs() < 1e-9);
        }
        assert_eq!(b.mass_kg().unwrap(), 0.0);
        let parts = b.parts().unwrap();
        assert_eq!((parts[0].name.as_str(), parts[0].kind), ("Speaker 1", "speaker"));
        let empty = EquipmentShape { mesh: Mesh::empty(), unit_m: 1.0 };
        let mut b = b;
        b.equipment[0].shape = Arc::new(empty);
        assert!(b.check().unwrap_err().to_string().contains("no faces"));
    }
}
