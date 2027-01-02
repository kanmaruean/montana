pub mod annotate;
pub mod blocks;
pub mod building;
pub mod building_equipment;
pub mod clash;
pub mod climate;
pub mod compare_issues;
pub mod coverage;
pub mod curves;
pub mod diagram;
pub mod drawing;
pub mod drawing_check;
pub mod dxf;
pub mod dxf_sheet;
pub mod equipment_list;
pub mod error;
pub mod eval;
pub mod fabrication;
mod finish;
#[cfg(test)]
mod cad_style_tests;
mod fonts;
mod text_looks;
pub mod frame;
pub mod groups;
pub mod import;
pub mod import_ifc;
pub mod lattice;
pub mod layers;
pub mod layouts;
pub mod lists;
pub mod loops;
pub mod nodes;
pub mod optimize;
pub mod panel;
pub mod plan_walls;
pub mod planes;
pub mod random;
pub mod registry;
pub mod scan;
pub mod schedules;
pub mod schema;
pub mod script;
#[cfg(test)]
mod shop_drawing_tests;
pub mod symbols;
pub mod template;
pub mod vectors;
pub mod stairs_rooms;
pub mod walls_slabs;

pub use error::{GraphError, Result, ValidationIssue, ValidationReport};
pub use eval::{
    EvalCache, EvalOutput, InspectionReport, OutputSummary, evaluate, evaluate_cached, validate,
};
pub use nodes::default_registry;
pub use optimize::{OptimizeOutcome, OptimizeReport, OptimizeSpec, ParetoOutcome, ParetoReport, optimize, optimize_pareto};
pub use registry::{NodeMeta, NodeOp, NodeRegistry, OutputPortSpec, ParamAccess, PortSpec};
pub use schema::{Endpoint, GraphDoc, GroupDef, GroupInput, GroupOutput, NodeSpecDoc, WireDoc};
