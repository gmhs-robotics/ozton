//! Onshape-URL-only Robot CAD importer for Ozton.
//!
//! Fetches an Onshape assembly revision (definition, element metadata, mass properties, and GLB)
//! and writes the canonical `cad/robot.ozcad/` bundle storing meshes, explicit Onshape mates &
//! gear relations, Onshape origin vs. separate drivetrain origin, direct motor-to-revolute
//! auto-detection, and preserved Hub manual overrides.

pub mod assembly;
mod bodies;
pub mod client;
mod connectors;
mod derived;
pub mod geometry;
mod mass;
mod math;
mod mechanisms;
mod project_import;
mod traversal;
pub mod vex_catalog;

pub use assembly::{
    AssemblyFeature, AssemblyInstance, MassPropertiesBody, MateConnector, MateEntity,
    MateFeatureData, MateRelationData, Occurrence, OnshapeAssembly, OnshapeMassProperties,
    RootAssembly, SubAssembly,
};
pub use client::{OnshapeClient, OnshapeConfig, sign_request};
pub use geometry::{Bounds, TriangleMesh, onshape_occurrence, resolve_node_occurrence};
use ozton_sim_core::RobotCadBundle;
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
    #[error("Onshape API error: {0}")]
    Api(String),
    #[error("Invalid assembly input: {0}")]
    Invalid(String),
    #[error(transparent)]
    Spec(#[from] ozton_sim_core::SpecError),
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_onshape_document_urls_across_w_v_m() {
        let w = OnshapeRef::parse_url(
            "https://cad.onshape.com/documents/26fe68177a600b01c235a3c9/w/f653737bd8374b60075b91f8/e/d6ea4f60efd5a2aee846f824",
        )
        .unwrap();
        assert_eq!(w.document_id, "26fe68177a600b01c235a3c9");
        assert_eq!(w.wvm_type, "w");
        assert_eq!(w.wvm_id, "f653737bd8374b60075b91f8");
        assert_eq!(w.element_id, "d6ea4f60efd5a2aee846f824");

        let v = OnshapeRef::parse_url(
            "https://cad.onshape.com/documents/doc1/v/ver2/e/elem3?configuration=default",
        )
        .unwrap();
        assert_eq!(v.wvm_type, "v");
        assert_eq!(v.element_id, "elem3");

        assert!(OnshapeRef::parse_url("/tmp/assembly.json").is_err());
        assert!(OnshapeRef::parse_url("http://cad.onshape.com/documents/a/w/b/e/c").is_err());
    }

    #[test]
    fn signs_onshape_hmac_sha256_headers_deterministically() {
        let cfg = OnshapeConfig {
            access_key: "test_access".into(),
            secret_key: "test_secret".into(),
            base_url: "https://cad.onshape.com".into(),
            cache_dir: None,
        };
        let sig1 = sign_request(
            &cfg,
            "GET",
            "nonce12345678901234567890",
            "Wed, 14 Dec 2026 00:00:00 GMT",
            "application/json",
            "/api/v10/assemblies/d/abc/w/def/e/ghi",
            "includeMateFeatures=true",
        );
        let sig2 = sign_request(
            &cfg,
            "GET",
            "nonce12345678901234567890",
            "Wed, 14 Dec 2026 00:00:00 GMT",
            "application/json",
            "/api/v10/assemblies/d/abc/w/def/e/ghi",
            "includeMateFeatures=true",
        );
        assert_eq!(sig1, sig2);
        assert!(sig1.starts_with("On test_access:HmacSHA256:"));
    }
}
