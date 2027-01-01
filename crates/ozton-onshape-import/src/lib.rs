//! Onshape CAD snapshot converter for Ozton.
//!
//! Converts an Onshape assembly revision and GLB into the canonical `robot.ozton`
//! bundle storing meshes, explicit Onshape mates and
//! gear relations, Onshape origin vs. separate drivetrain origin, direct motor-to-revolute
//! auto-detection, and preserved Hub manual overrides.

pub mod assembly {
    //! Onshape response types used by the snapshot converter.
    pub use onshape_api::models::*;
}
mod bodies;
mod connectors;
mod derived;
pub mod geometry;
mod mass;
mod math;
mod mechanisms;
mod port_mates;
mod project_import;
pub mod sprocket;
mod traversal;
pub mod vex_catalog;

pub use assembly::{
    AssemblyFeature, AssemblyInstance, MassPropertiesBody, MateConnector, MateEntity,
    MateFeatureData, MateRelationData, Occurrence, OnshapeAssembly, OnshapeMassProperties,
    RootAssembly, SubAssembly,
};
pub use connectors::band_connector_studios;
pub use geometry::{Bounds, TriangleMesh, onshape_occurrence, resolve_node_occurrence};
use ozton_robot_model::RobotCadBundle;
pub use project_import::PreparedImport;
use serde::{Deserialize, Serialize};
use thiserror::Error;
pub use vex_catalog::clean_display_name;

#[derive(Debug, Error)]
pub enum ImportError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("JSON parse error: {0}")]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Onshape(#[from] onshape_api::Error),
    #[error("Invalid assembly input: {0}")]
    Invalid(String),
    #[error(transparent)]
    Spec(#[from] ozton_robot_model::SpecError),
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ImportReport {
    pub robot_name: String,
    pub total_occurrences: usize,
    pub rigid_bodies: usize,
    pub revolute_joints: usize,
    pub gear_relations: usize,
    pub recognized_motors: usize,
    pub auto_assigned_motors: usize,
    pub recognized_wheels: usize,
    pub recognized_sensors: usize,
    pub has_cad_brain: bool,
    pub has_cad_battery: bool,
    pub warnings: Vec<String>,
}

#[derive(Clone, Debug)]
pub struct ImportResult {
    pub bundle: RobotCadBundle,
    pub report: ImportReport,
}
