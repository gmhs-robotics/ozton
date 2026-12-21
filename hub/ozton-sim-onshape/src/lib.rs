//! Onshape assembly importer, rigid-body & joint graph builder, and VEX V5 component recognizer.
//!
//! Derives bodies, revolute/prismatic joints, coaxial shafts, spur gear meshes, chain/sprocket
//! couplings, Onshape mate relations, motors, pneumatics, and sensors directly from Onshape CAD.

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
pub use placeholder::synthetic_onshape_fixture;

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
        schema_version: ozton_sim_core::SIM_SPEC_SCHEMA_VERSION,
        name,
        source: SpecSource::Custom,
        footprint: Default::default(),
        physics: Default::default(),
        bodies: Vec::new(),
        joints: Vec::new(),
        shafts: Vec::new(),
        motors: Vec::new(),
        connections: Vec::new(),
        pneumatics: Default::default(),
        sensors: Vec::new(),
        device_bindings: BTreeMap::new(),
        cad: None,
        brain_screen: None,
        start_poses: BTreeMap::new(),
    };

    let (rebase, frames, _split_wheels) = bodies::build(&mut scene, doc, meshes, &mut spec);
    let report = mechanisms::synthesize(&mut scene, doc, &frames, rebase, &mut spec, robot_yaml)?;

    let mut body_occurrences = BTreeMap::<_, Vec<_>>::new();
    for part in &scene.parts {
        let occurrences = body_occurrences
            .entry(spec.bodies[part.body].id.clone())
            .or_default();
        let glb_path = scene.glb_path(&part.path);
        if glb_path != part.path {
            occurrences.push(glb_path);
        }
        occurrences.push(part.path.clone());
    }
    spec.cad = Some(CadModelSpec {
        glb_path: glb_path
            .filter(|p| {
                p.extension()
                    .is_some_and(|ext| ext.eq_ignore_ascii_case("glb"))
            })
            .map(Path::to_path_buf)
            .unwrap_or_default(),
        metres_per_unit: 1.0,
        translation_m: math::pos(rebase),
        rotation_xyzw: math::quat(rebase),
        body_occurrences,
    });

    spec.validate()
        .map_err(|e| ImportError::Invalid(e.to_string()))?;
    Ok(ImportResult { spec, report })
}

#[cfg(test)]
mod tests {
    use super::*;
    use ozton_sim_core::{ConnectionKind, JointKind, MotorControlMode, MotorGearset, PhysicsWorld};

    #[test]
    fn parses_onshape_document_urls_across_w_v_m() {
        let w = OnshapeRef::parse_url(
            "https://cad.onshape.com/documents/abc123/w/def456/e/ghi789",
        )
        .unwrap();
        assert_eq!(w.document_id, "abc123");
        assert_eq!(w.wvm_type, "w");
        assert_eq!(w.wvm_id, "def456");
        assert_eq!(w.element_id, "ghi789");

        let v = OnshapeRef::parse_url(
            "https://cad.onshape.com/documents/doc1/v/ver2/e/elem3?configuration=default",
        )
        .unwrap();
        assert_eq!(v.wvm_type, "v");
        assert_eq!(v.element_id, "elem3");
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
            "/api/v6/assemblies/d/abc/w/def/e/ghi",
            "includeMateFeatures=true",
            "Wed, 14 Dec 2026 00:00:00 GMT",
            "nonce12345678901234567890",
            "application/json",
        );
        let sig2 = sign_request(
            &cfg,
            "GET",
            "/api/v6/assemblies/d/abc/w/def/e/ghi",
            "includeMateFeatures=true",
            "Wed, 14 Dec 2026 00:00:00 GMT",
            "nonce12345678901234567890",
            "application/json",
        );
        assert_eq!(sig1, sig2);
        assert!(sig1.starts_with("On test_access:HmacSHA256:"));
    }

    #[test]
    fn parses_ascii_and_binary_stl_geometry() {
        let ascii = b"solid tri\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 10 0 0\nvertex 0 10 0\nendloop\nendfacet\nendsolid tri\n";
        let m1 = parse_stl(ascii, 0.001).unwrap();
        assert_eq!(m1.triangles.len(), 1);
        let bb = m1.aabb().unwrap();
        assert!((bb.max[0] - 0.01).abs() < 1e-6);

        let mut bin = vec![0u8; 80];
        bin.extend_from_slice(&1u32.to_le_bytes());
        bin.extend_from_slice(&[0u8; 12]);
        for v in [[0.0f32, 0.0, 0.0], [20.0, 0.0, 0.0], [0.0, 30.0, 0.0]] {
            for f in v {
                bin.extend_from_slice(&f.to_le_bytes());
            }
        }
        bin.extend_from_slice(&0u16.to_le_bytes());
        let m2 = parse_stl(&bin, 0.001).unwrap();
        assert_eq!(m2.triangles.len(), 1);
        assert!((m2.aabb().unwrap().max[1] - 0.03).abs() < 1e-6);
    }

    #[test]
    fn imports_synthetic_onshape_assembly_with_gear_mesh_and_joints() {
        let fixture = synthetic_onshape_fixture();
        let result = import_assembly(&fixture, &[], None).unwrap();

        assert_eq!(result.report.recognized_motors, 2);
        assert_eq!(result.report.recognized_wheels, 2);
        assert_eq!(result.report.recognized_pneumatics, 1);
        assert!(result.spec.bodies.len() >= 5); // chassis + 2 split wheels + lift_rail + pivot_arm
        assert!(result.spec.joints.iter().any(|j| matches!(j.kind, JointKind::Prismatic { .. })));
        assert!(result.spec.joints.iter().any(|j| matches!(j.kind, JointKind::Revolute { .. })));

        // Verify 36T->48T spur gear meshes were automatically detected as pure GearMesh connections!
        let gear_meshes: Vec<_> = result
            .spec
            .connections
            .iter()
            .filter(|c| matches!(c.kind, ConnectionKind::GearMesh { teeth_a: 36, teeth_b: 48 } | ConnectionKind::GearMesh { teeth_a: 48, teeth_b: 36 }))
            .collect();
        assert_eq!(gear_meshes.len(), 2, "expected 2 36T:48T gear meshes, got {:?}", result.spec.connections);

        // Verify motors have Blue 600 RPM gearset.
        assert!(result.spec.motors.iter().all(|m| m.gearset == MotorGearset::Blue));

        // Verify the imported CAD robot actually drives in Rapier 3D!
        let mut world = PhysicsWorld::new(result.spec.clone(), "empty", (0.0, 0.0, 0.0), 1).unwrap();
        for m in &result.spec.motors {
            let st = &mut world.motors[usize::from(m.port - 1)];
            st.mode = MotorControlMode::Voltage;
            st.target_voltage_mv = 9000;
        }
        for _ in 0..400 {
            world.step(0.001, false);
        }
        let dist = world.chassis.x_m.hypot(world.chassis.y_m);
        assert!(dist > 0.10, "expected imported CAD robot to drive via gears & wheel contacts, moved {dist:.4} m");
    }

    #[test]
    fn imports_and_simulates_real_onshape_v5_clawbot() {
        let clawbot_path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/clawbot-v5/clawbot_onshape.json");
        assert!(
            clawbot_path.is_file(),
            "missing real Onshape V5 Clawbot snapshot at {}",
            clawbot_path.display()
        );
        let result = import_assembly_json(&clawbot_path).unwrap();
        let spec = &result.spec;

        // Real Onshape VEX V5 Clawbot: 4 V5 18:1 motors, 4x 4" wheels (2 traction + 2 omni),
        // real 3.16 kg CAD mass, 12T:84T arm gear mesh, and Claw V2 revolute + GEAR mate relations!
        assert_eq!(
            result.report.recognized_motors, 4,
            "report={:?}",
            result.report
        );
        assert_eq!(
            result.report.recognized_wheels, 4,
            "report={:?}",
            result.report
        );
        let occurrences = &spec.cad.as_ref().unwrap().body_occurrences;
        assert_eq!(occurrences.len(), spec.bodies.len());
        let replica = [
            "MQAIDB3ADnIeqwg78",
            "M4pQER4s9Q1NsHdUd",
            "Iu8sxA37b3XTKNhFZ",
        ];
        assert!(occurrences.values().flatten().any(|path| path == &replica));
        let screen = spec
            .brain_screen
            .as_ref()
            .expect("Clawbot Brain screen mount");
        assert_eq!(screen.body_id, "chassis");
        assert_eq!(
            vex_catalog::recognize("VEX Cortex Microcontroller", "", None),
            vex_catalog::Component::Brain
        );
        assert!(
            (spec.physics.mass_kg - 3.157).abs() < 0.05,
            "mass={}",
            spec.physics.mass_kg
        );
        assert!(
            spec.connections.iter().any(|c| matches!(
                c.kind,
                ConnectionKind::GearMesh { teeth_a: 12, teeth_b: 84 }
                    | ConnectionKind::GearMesh { teeth_a: 84, teeth_b: 12 }
            )),
            "expected 12T:84T spur gear mesh from Clawbot CAD, connections={:?}",
            spec.connections
        );
        assert!(
            spec.connections.iter().any(|c| matches!(c.kind, ConnectionKind::Ratio { .. })),
            "expected Claw V2 Onshape GEAR mate relations, connections={:?}",
            spec.connections
        );

        // Simulate the real imported Clawbot in Rapier 3D!
        let mut world = PhysicsWorld::new(spec.clone(), "empty", (0.0, 0.0, 0.0), 42).unwrap();
        let initial = world.truth_snapshot(0, 0).screen_plane.unwrap();
        world.reset_pose(0.0, 0.0, std::f64::consts::FRAC_PI_2);
        let turned = world.truth_snapshot(1, 0).screen_plane.unwrap();
        assert!((initial.right[0] - turned.right[1]).abs() < 1e-5);
        assert!((initial.right[1] + turned.right[0]).abs() < 1e-5);
        world.reset_pose(0.0, 0.0, 0.0);
        // Settle onto floor for 100 ms.
        for _ in 0..100 {
            world.step(0.001, true);
        }
        assert!(world.chassis.z_m.abs() < 0.05, "clawbot settled cleanly: z={:.3}", world.chassis.z_m);

        // Energize the wheel motors (ports 1 & 2) to drive, lift the arm upward (port 3 at -6V
        // through the 12T:84T gear mesh), and actuate the Claw V2 linkage (port 4 at +6V).
        for (port, mv) in [(1, 9000), (2, 9000), (3, -6000), (4, 6000)] {
            let st = &mut world.motors[port - 1];
            st.mode = MotorControlMode::Voltage;
            st.target_voltage_mv = mv;
        }
        for _ in 0..600 {
            world.step(0.001, false);
        }
        let travel = world.chassis.x_m.hypot(world.chassis.y_m);
        let moved_joints = world.joints.iter().filter(|j| j.position.abs() > 0.05).count();
        let arm_moved = world
            .joints
            .iter()
            .find(|j| j.id.starts_with("pivot_"))
            .is_some_and(|j| j.position.abs() > 0.15);
        let claw_moved = world
            .joints
            .iter()
            .filter(|j| j.id.starts_with("revolute_"))
            .filter(|j| j.position.abs() > 0.1)
            .count();
        assert!(
            travel > 0.15,
            "expected real Onshape Clawbot to drive purely from CAD wheel joints & contacts, travel={travel:.4} m, pose=({:.3}, {:.3}, {:.3})",
            world.chassis.x_m,
            world.chassis.y_m,
            world.chassis.heading_rad
        );
        assert!(arm_moved, "expected 12T:84T geared arm pivot to lift cleanly");
        assert!(claw_moved >= 2, "expected Claw V2 geared linkage to actuate, claw_moved={claw_moved}");
        assert!(
            moved_joints >= 5,
            "expected driven wheels + arm + claw joints to move, moved_joints={moved_joints}"
        );
    }

    #[test]
    fn merges_robot_yaml_ports_into_imported_assembly() {
        let fixture = synthetic_onshape_fixture();
        let yaml = r#"
name: CustomBot
geometry:
  left: 7 in
  right: 7 in
  front: 7 in
  rear: 7 in
  tracking_origin: [0 in, 0 in, 0 in]
devices:
  imu: { port: 15, kind: inertial }
  front_range: { port: 10, kind: distance }
"#;
        let hardware = Robot::parse(yaml).unwrap();
        let result = import_assembly(&fixture, &[], Some(&hardware)).unwrap();
        let distance_id = result
            .spec
            .device_bindings
            .iter()
            .find(|(_, name)| name.as_str() == "front_range")
            .unwrap()
            .0;
        assert!(result.spec.sensors.iter().any(|s| s.port == 15));
        assert!(
            result
                .spec
                .sensors
                .iter()
                .any(|sensor| &sensor.id == distance_id && sensor.port == 10)
        );

        // Changing the hardware after import should rewire the CAD components without a new import.
        let edited = yaml
            .replace(
                "front_range: { port: 10, kind: distance }",
                "front_range:
    port: 15
    kind: distance
    mount: { right: 0.04 m, forward: 0.17 m, up: 0.11 m, yaw: 30 deg }",
            )
            .replace("imu: { port: 15", "imu: { port: 10");
        let mut hardware = Robot::parse(&edited).unwrap();
        let resolved = result.spec.clone().with_project_devices(&hardware).unwrap();
        let distance = resolved
            .sensors
            .iter()
            .find(|sensor| &sensor.id == distance_id)
            .unwrap();
        assert_eq!(distance.port, 15);
        assert_eq!(distance.mount_m, [0.04, 0.17, 0.11]);
        assert!((distance.mount_rpy_rad[2] - std::f64::consts::FRAC_PI_6).abs() < 1e-12);
        assert!(resolved.sensors.iter().any(|sensor| {
            sensor.port == 10 && matches!(sensor.kind, ozton_sim_core::SensorKind::Imu)
        }));

        hardware.devices.remove("front_range");
        let error = result.spec.with_project_devices(&hardware).unwrap_err();
        assert!(error.to_string().contains("missing device 'front_range'"));
    }
}
