//! A whole file: its model and all its sheets as one drawing, to be held against another.

use std::collections::BTreeSet;

use super::sheets::{NO_SHEETS, SheetOptions, sheet_of};
use super::{DxfOptions, model_of, pairs};
use crate::drawing::sheet::PAPER_EDGE;
use crate::drawing::{Drawing, Layout, Shape};
use crate::error::Result;

/// What a run of entities was in the file.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::drawing) enum RunKind {
    Dimension,
    /// Leaders, with their text when they have one of their own.
    Leader,
}

/// Entities next to each other that were one thing in the file, from `start` to before `end`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::drawing) struct Run {
    pub start: usize,
    pub end: usize,
    pub kind: RunKind,
}

impl Run {
    /// What an entity of the file came in as, from the entity `start` of the drawing on, when that is
    /// more than the shapes themselves say.
    pub(super) fn of(kind: &str, drawing: &Drawing, start: usize) -> Option<Self> {
        let kind = match kind {
            "DIMENSION" | "ARC_DIMENSION" | "LARGE_RADIAL_DIMENSION" => RunKind::Dimension,
            "LEADER" | "MULTILEADER" | "MLEADER" => RunKind::Leader,
            _ => return None,
        };
        let end = drawing.entities.len();
        // A note says itself what it is.
        let plain = drawing.entities.get(start..end)?.iter().all(|e| !matches!(e.shape, Shape::Note(_)));
        (end > start && plain).then_some(Self { start, end, kind })
    }
}

/// A file with its sheets.
#[derive(Debug, Clone)]
pub(in crate::drawing) struct DxfSet {
    pub drawing: Drawing,
    pub model: Vec<Run>,
    /// Those on the paper of each sheet.
    pub sheets: Vec<Vec<Run>>,
    pub notes: Vec<String>,
}

/// Read the model of a file and all its sheets with something on them.
pub(in crate::drawing) fn read_dxf_set(bytes: &[u8]) -> Result<DxfSet> {
    let sections = pairs::read(bytes)?;
    let model = model_of(&sections, &DxfOptions::default())?;
    let worth = |n: &String| n.contains("left out") && !n.contains("paper sheets");
    let mut notes: BTreeSet<String> = model.notes.into_iter().filter(worth).collect();
    let mut out = DxfSet { drawing: model.drawing, model: model.runs, sheets: Vec::new(), notes: Vec::new() };
    let read = |name: &str| sheet_of(&sections, &SheetOptions { sheet: name.to_string(), ..SheetOptions::default() });
    let first = match read("") {
        Err(e) if e.to_string().contains(NO_SHEETS) => None,
        sheet => Some(sheet?),
    };
    let others = first.iter().flat_map(|s| s.names.iter().skip(1).cloned()).collect::<Vec<_>>();
    for sheet in first.into_iter().map(Ok).chain(others.iter().map(|n| read(n))) {
        let sheet = sheet?;
        notes.extend(sheet.notes.iter().filter(|n| n.contains("viewport")).map(|n| format!("{}: {n}", sheet.name)));
        // CAD programs give every file a sheet or two, used or not.
        if sheet.viewports.is_empty() && sheet.drawing.entities.len() <= 1 {
            continue;
        }
        // The edge of the paper comes last, and does not go on the sheet.
        let edges = sheet.drawing.entities.iter().filter(|e| sheet.drawing.layers[e.layer].name == PAPER_EDGE).count();
        let layout = Layout::new(&sheet.name, sheet.paper, None, &[&sheet.drawing], sheet.viewports)?;
        match out.drawing.add_layout(layout) {
            Ok(()) => out.sheets.push(if edges == 1 { sheet.runs } else { Vec::new() }),
            Err(e) => {
                notes.insert(format!("sheet {} is left out: {e}", sheet.name));
            }
        }
    }
    out.notes = notes.into_iter().collect();
    Ok(out)
}
