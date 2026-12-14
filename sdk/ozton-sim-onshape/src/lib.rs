//! Onshape assembly importer, mate/rigid-body graph builder, VEX V5 component recognizer,
//! and placeholder assembly generator.

pub mod assembly;
mod bodies;
pub mod client;
pub mod geometry;
mod mass;
mod math;
mod mechanisms;
pub mod placeholder;
mod traversal;
pub mod vex_catalog;

use std::{collections::BTreeMap, fs, path::Path};

use ozton_robot::Robot;
use ozton_sim_core::{CadModelSpec, SimRobotSpec, SpecSource};
use serde::{Deserialize, Serialize};
use thiserror::Error;

pub use assembly::{
    AssemblyFeature, AssemblyInstance, MassPropertiesBody, MateConnector, MateEntity,
    MateFeatureData, MateRelationData, Occurrence, OnshapeAssembly, OnshapeMassProperties,
    RootAssembly, SubAssembly,
};
pub use client::{sign_request, OnshapeClient, OnshapeConfig};
pub use geometry::{load_gltf, load_stl, parse_stl, Bounds, TriangleMesh};
pub use placeholder::{placeholder_assembly, synthetic_onshape_fixture};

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

/// Import an Onshape assembly directly via the Onshape REST API (with optional local cache,
/// `robot.yaml` port merge, and GLB export saved into `out_dir`).
pub fn import_from_onshape(
    cfg: &OnshapeConfig,
    r: &OnshapeRef,
    robot_yaml: Option<&Path>,
    out_dir: Option<&Path>,
) -> Result<ImportResult, ImportError> {
    let client = OnshapeClient::new(cfg);
    let mut doc = client.get_assembly(r)?;
    if let Ok(mp) = client.get_mass_properties(r) {
        doc.mass_properties = mp;
    }
    let mut meshes = Vec::new();
    let mut saved_glb = None;
    if let Ok(gltf_bytes) = client.export_gltf_bytes(r) {
        if let Ok(decoded) = geometry::decode_gltf(&gltf_bytes, None) {
            meshes = decoded;
        }
        if let Some(dir) = out_dir {
            fs::create_dir_all(dir)?;
            let glb_path = dir.join(format!("{}.glb", r.element_id));
            fs::write(&glb_path, &gltf_bytes)?;
            saved_glb = Some(glb_path);
        }
    }
    let ry = match robot_yaml {
        Some(p) => Some(Robot::read(p).map_err(|e| ImportError::Invalid(e.to_string()))?),
        None => None,
    };
    let mut res = import_assembly_inner(&doc, &meshes, ry.as_ref(), saved_glb.as_deref())?;
    res.spec.source = SpecSource::Onshape {
        document_id: r.document_id.clone(),
        wvm_type: r.wvm_type.clone(),
        wvm_id: r.wvm_id.clone(),
        element_id: r.element_id.clone(),
    };
    Ok(res)
}

/// Import an offline Onshape assembly JSON snapshot (from Onshape REST `/assemblies/...` export).
pub fn import_assembly_json(path: &Path) -> Result<ImportResult, ImportError> {
    import_assembly_json_with_robot_yaml(path, None, None)
}

/// Import an offline Onshape assembly JSON snapshot with optional `robot.yaml` port bindings
/// and optional companion GLB/STL geometry file.
pub fn import_assembly_json_with_robot_yaml(
    path: &Path,
    robot_yaml: Option<&Path>,
    mesh_path: Option<&Path>,
) -> Result<ImportResult, ImportError> {
    let text = fs::read_to_string(path)?;
    let doc: OnshapeAssembly = serde_json::from_str(&text)?;
    let meshes = match mesh_path {
        Some(mp) => {
            if mp
                .extension()
                .and_then(|e| e.to_str())
                .is_some_and(|e| e.eq_ignore_ascii_case("stl"))
            {
                vec![load_stl(mp, 0.001)?]
            } else {
                load_gltf(mp)?
            }
        }
        None => Vec::new(),
    };
    let ry = match robot_yaml {
        Some(p) => Some(Robot::read(p).map_err(|e| ImportError::Invalid(e.to_string()))?),
        None => None,
    };
    import_assembly_inner(&doc, &meshes, ry.as_ref(), mesh_path)
}

/// Convert an in-memory [`OnshapeAssembly`] + optional meshes & `robot.yaml` into a [`SimRobotSpec`].
pub fn import_assembly(
    doc: &OnshapeAssembly,
    meshes: &[TriangleMesh],
    robot_yaml: Option<&Robot>,
) -> Result<ImportResult, ImportError> {
    import_assembly_inner(doc, meshes, robot_yaml, None)
}

fn import_assembly_inner(
    doc: &OnshapeAssembly,
    meshes: &[TriangleMesh],
    robot_yaml: Option<&Robot>,
    glb_path: Option<&Path>,
) -> Result<ImportResult, ImportError> {
    let mut scene = traversal::traverse(doc, meshes)?;
    let name = if !doc.name.trim().is_empty() {
        doc.name.clone()
    } else if !doc.root_assembly.name.trim().is_empty() {
        doc.root_assembly.name.clone()
    } else if let Some(ry) = robot_yaml {
        ry.name.clone()
    } else {
        "Imported Onshape Robot".into()
    };

    let mut spec = SimRobotSpec {
        schema_version: ozton_sim_core::spec::SIM_SPEC_SCHEMA_VERSION,
        name,
        source: SpecSource::Custom,
        footprint: Default::default(),
        physics: Default::default(),
        bodies: Vec::new(),
        joints: Vec::new(),
        transmissions: Vec::new(),
        wheels: Vec::new(),
        intakes: Vec::new(),
        pneumatics: Default::default(),
        sensors: Vec::new(),
        cad: None,
        start_poses: BTreeMap::new(),
    };

    let (rebase, frames) = bodies::build(&mut scene, doc, meshes, &mut spec);
    let report = mechanisms::synthesize(&mut scene, doc, &frames, rebase, &mut spec, robot_yaml)?;

    if let Some(path) = glb_path {
        let mut body_nodes = BTreeMap::new();
        for b in &spec.bodies {
            if let Some(node) = &b.mesh_node {
                body_nodes.insert(b.id.clone(), node.clone());
            }
        }
        spec.cad = Some(CadModelSpec {
            glb_path: path.to_path_buf(),
            metres_per_unit: 1.0,
            translation_m: [0.0; 3],
            rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
            body_nodes,
        });
    }

    Ok(ImportResult { spec, report })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vex_catalog::{recognize, Component, Sensor, Wheel};
    use ozton_sim_core::{JointKind, MotorGearset, TransmissionTarget};

    #[test]
    fn parses_onshape_urls_and_signs_requests_deterministically() {
        let r = OnshapeRef::parse_url(
            "https://cad.onshape.com/documents/abc123/w/def456/e/ghi789",
        )
        .unwrap();
        assert_eq!(r.document_id, "abc123");
        assert_eq!(r.wvm_type, "w");
        assert_eq!(r.wvm_id, "def456");
        assert_eq!(r.element_id, "ghi789");

        let rv = OnshapeRef::parse_url("https://cad.onshape.com/documents/a1/v/v2/e/e3").unwrap();
        assert_eq!(rv.wvm_type, "v");
        assert!(OnshapeRef::parse_url("http://cad.onshape.com/documents/a/w/b/e/c").is_err());

        let cfg = OnshapeConfig {
            access_key: "TEST_ACCESS".into(),
            secret_key: "TEST_SECRET".into(),
            ..Default::default()
        };
        let auth1 = sign_request(
            &cfg,
            "GET",
            "nonce123",
            "Mon, 01 Jan 2026 00:00:00 GMT",
            "application/json",
            "/api/v10/documents",
            "limit=5",
        );
        let auth2 = sign_request(
            &cfg,
            "GET",
            "nonce123",
            "Mon, 01 Jan 2026 00:00:00 GMT",
            "application/json",
            "/api/v10/documents",
            "limit=5",
        );
        assert_eq!(auth1, auth2);
        assert!(auth1.starts_with("On TEST_ACCESS:HmacSHA256:"));
    }

    #[test]
    fn recognizes_standard_vex_components() {
        assert_eq!(
            recognize("V5 Smart Motor Blue 600", "276-4840", None),
            Component::Motor(MotorGearset::Blue)
        );
        assert_eq!(
            recognize("EXP 5.5W Motor", "276-7040", None),
            Component::Motor(MotorGearset::Exp)
        );
        assert_eq!(
            recognize("Inertial", "276-4855", None),
            Component::Sensor(Sensor::Imu)
        );
        assert_eq!(
            recognize("Range", "276-4852", None),
            Component::Sensor(Sensor::Distance)
        );
        assert_eq!(
            recognize("Rotation", "276-6050", None),
            Component::Sensor(Sensor::Rotation)
        );
        assert!(matches!(
            recognize("2.75 in Omni Wheel", "276-2185", None),
            Component::Wheel(Wheel::Omni, _)
        ));
        assert_eq!(recognize("48T High Strength Gear", "", None), Component::Gear(48));
        assert_eq!(recognize("50mm Pneumatic Cylinder", "", None), Component::Cylinder(0.05));
    }

    #[test]
    fn imports_synthetic_onshape_assembly_with_joints_and_gear_ratio() {
        let fixture = synthetic_onshape_fixture();
        let res = import_assembly(&fixture, &[], None).unwrap();

        // Chassis + lift_rail + pivot_arm = 3 rigid bodies.
        assert_eq!(res.spec.bodies.len(), 3);
        assert_eq!(res.spec.joints.len(), 2);
        assert!(res
            .spec
            .joints
            .iter()
            .any(|j| matches!(j.kind, JointKind::Prismatic { .. })));
        assert!(res
            .spec
            .joints
            .iter()
            .any(|j| matches!(j.kind, JointKind::Revolute { .. })));

        // Automatic 36T -> 48T spur gear mesh ratio inference = 0.75!
        let left_tx = res
            .spec
            .transmissions
            .iter()
            .find(|t| matches!(&t.target, TransmissionTarget::WheelGroup { group } if group == "left"))
            .expect("left drive transmission inferred");
        assert!((left_tx.motors[0].ratio_out_per_motor - 0.75).abs() < 1e-6);

        // Pneumatics & sensors recognized.
        assert_eq!(res.spec.pneumatics.cylinders.len(), 1);
        assert!(res.spec.sensors.len() >= 2);
        assert!(res.spec.validate().is_ok());
    }

    #[test]
    fn standalone_motors_are_addressable_and_port_exhaustion_is_an_error() {
        let mut doc = OnshapeAssembly::default();
        for i in 0..22 {
            let id = format!("motor_{i}");
            doc.root_assembly.instances.push(AssemblyInstance {
                id: id.clone(),
                name: "V5 Smart Motor Green".into(),
                instance_type: "Part".into(),
                part_id: id.clone(),
                part_number: Some("276-4840".into()),
                fixed: true,
                ..Default::default()
            });
            doc.root_assembly.occurrences.push(Occurrence {
                path: vec![id],
                fixed: true,
                ..Default::default()
            });
            if i == 0 {
                let result = import_assembly(&doc, &[], None).unwrap();
                assert!(matches!(result.spec.transmissions[0].target, TransmissionTarget::Auxiliary));
            }
        }
        let err = import_assembly(&doc, &[], None).unwrap_err();
        assert!(err.to_string().contains("no free V5 smart ports"));
    }

    #[test]
    fn parses_ascii_and_binary_stl_meshes() {
        let ascii = b"solid tri\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 100 0 0\nvertex 0 100 0\nendloop\nendfacet\nendsolid tri\n";
        let m1 = parse_stl(ascii, 0.001).unwrap();
        assert_eq!(m1.triangles.len(), 1);
        assert!((m1.vertices[1][0] - 0.1).abs() < 1e-9);

        let mut bin = vec![0u8; 84 + 50];
        bin[80..84].copy_from_slice(&1u32.to_le_bytes());
        bin[84 + 12..84 + 16].copy_from_slice(&0.0f32.to_le_bytes());
        bin[84 + 24..84 + 28].copy_from_slice(&1.0f32.to_le_bytes());
        bin[84 + 40..84 + 44].copy_from_slice(&1.0f32.to_le_bytes());
        let m2 = parse_stl(&bin, 1.0).unwrap();
        assert_eq!(m2.triangles.len(), 1);
    }

    #[test]
    fn merges_robot_yaml_ports_into_imported_assembly() {
        let yaml = r#"
name: CustomBot
geometry:
  left: 7.5 in
  right: 7.5 in
  rear: 7.5 in
  front: 7.5 in
  tracking_origin: [0 in, 0 in, 0 in]
devices:
  imu: { port: 15, kind: inertial }
  front_range: { port: 10, kind: distance, mount: { right: 0 in, forward: 7 in, up: 4 in, yaw: 0 deg } }
"#;
        let ry = Robot::parse(yaml).unwrap();
        let fixture = synthetic_onshape_fixture();
        let res = import_assembly(&fixture, &[], Some(&ry)).unwrap();
        let imu = res
            .spec
            .sensors
            .iter()
            .find(|s| matches!(s.kind, ozton_sim_core::SensorKind::Imu))
            .unwrap();
        assert_eq!(imu.port, 15);
    }
}
