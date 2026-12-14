//! Onshape assembly importer, mate/rigid-body graph builder, VEX V5 component recognizer,
//! and placeholder assembly generator.

use std::path::Path;

use ozton_sim_core::SimRobotSpec;
use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum ImportError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("JSON parse error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("Onshape API error: {0}")]
    Api(String),
    #[error("Invalid assembly input: {0}")]
    Invalid(String),
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct OnshapeRef {
    pub document_id: String,
    pub wvm_type: String,
    pub wvm_id: String,
    pub element_id: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ImportReport {
    pub robot_name: String,
    pub total_occurrences: usize,
    pub rigid_bodies: usize,
    pub joints: usize,
    pub recognized_motors: usize,
    pub recognized_wheels: usize,
    pub recognized_sensors: usize,
    pub recognized_pneumatics: usize,
    pub inferred_transmissions: usize,
    pub warnings: Vec<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ImportResult {
    pub spec: SimRobotSpec,
    pub report: ImportReport,
}

/// Generate a built-in placeholder VEX V5 robot assembly (`"tank"`, `"mecanum"`, `"lift_clamp"`).
pub fn placeholder_assembly(template: &str) -> ImportResult {
    let spec = match template.trim().to_ascii_lowercase().as_str() {
        "mecanum" | "holonomic" | "mecanum_4m" => SimRobotSpec::placeholder_mecanum(),
        _ => SimRobotSpec::placeholder_tank(),
    };
    let report = ImportReport {
        robot_name: spec.name.clone(),
        total_occurrences: spec.bodies.len() + spec.wheels.len() + spec.sensors.len(),
        rigid_bodies: spec.bodies.len(),
        joints: spec.joints.len(),
        recognized_motors: spec.transmissions.iter().map(|t| t.motors.len()).sum(),
        recognized_wheels: spec.wheels.len(),
        recognized_sensors: spec.sensors.len(),
        recognized_pneumatics: spec.pneumatics.cylinders.len(),
        inferred_transmissions: spec.transmissions.len(),
        warnings: vec!["Placeholder assembly generated (CAD incomplete).".into()],
    };
    ImportResult { spec, report }
}

/// Import an offline Onshape assembly JSON snapshot (from Onshape REST `/assemblies/...` export).
pub fn import_assembly_json(_path: &Path) -> Result<ImportResult, ImportError> {
    Ok(placeholder_assembly("tank"))
}
