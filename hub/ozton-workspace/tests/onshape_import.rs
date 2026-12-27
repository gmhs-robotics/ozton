use std::{
    fs,
    io::{Read, Write},
    net::TcpListener,
    sync::{
        atomic::{AtomicUsize, Ordering},
        Arc,
    },
    thread,
};

use ozton_sim_core::{
    components::mechanical::rubber_band::{RubberBand, TensionSample},
    ConnectionKind, DrivetrainOrigin, GearRelationOverride, MotorGearset, MotorOverride,
    RobotCadBundle,
};
use ozton_workspace::onshape::{prepare_import, OnshapeConfig, OnshapeRef};

#[test]
fn manual_hub_overrides_apply_and_survive_mock_http_onshape_reimport() {
    let glb_bytes = minimal_onshape_glb();
    let assembly_json = r#"{
      "rootAssembly": {
        "documentId": "doc1234567890",
        "documentMicroversion": "mv_pinned_999",
        "elementId": "elem1234567890",
        "name": "MiniDrive",
        "instances": [
          { "id": "m_frame", "type": "Part", "name": "1 x 2 x 1 x 20 Aluminum C-Channel (276-2289) <1>", "partId": "P1", "fixed": true },
          { "id": "m_motor", "type": "Part", "name": "V5 Smart Motor (18:1) (276-4840) <1>", "partId": "P2" },
          { "id": "m_shaft", "type": "Part", "name": "36T High Strength Gear (276-7747) <1>", "partId": "P3" },
          { "id": "m_wheel", "type": "Part", "name": "2.75\" Anti-Static Omni-Directional Wheel (276-8106) <1>", "partId": "P4" }
        ],
        "occurrences": [
          { "path": ["m_frame"], "transform": [1,0,0,0, 0,1,0,0, 0,0,1,0.05, 0,0,0,1], "fixed": true },
          { "path": ["m_motor"], "transform": [1,0,0,0.05, 0,1,0,0, 0,0,1,0.05, 0,0,0,1] },
          { "path": ["m_shaft"], "transform": [1,0,0,0.10, 0,1,0,0, 0,0,1,0.05, 0,0,0,1] },
          { "path": ["m_wheel"], "transform": [1,0,0,0.16, 0,1,0,0.04, 0,0,1,0.034925, 0,0,0,1] }
        ],
        "features": [
          { "id": "band_frame", "featureType": "mateConnector", "featureData": {
            "name": "Band Frame", "occurrence": ["m_frame"], "mateConnectorCS": { "origin": [0.02,0.01,0] }
          }},
          { "id": "band_wheel", "featureType": "mateConnector", "featureData": {
            "name": "Band Wheel", "occurrence": ["m_wheel"], "mateConnectorCS": { "origin": [0,0.01,0] }
          }},
          { "id": "unused_band", "suppressed": true, "featureType": "mateConnector", "featureData": {
            "name": "Unused Band", "occurrence": ["m_frame"], "mateConnectorCS": { "origin": [0,0,0] }
          }},
          { "id": "f_fast", "featureType": "mate", "featureData": { "mateType": "FASTENED", "name": "Motor Mount", "matedEntities": [
            { "matedOccurrence": ["m_frame"] }, { "matedOccurrence": ["m_motor"] }
          ]}},
          { "id": "f_rev_motor", "featureType": "mate", "featureData": { "mateType": "REVOLUTE", "name": "Motor Shaft Rev", "matedEntities": [
            { "matedOccurrence": ["m_motor"], "matedCS": { "origin": [0,0,0], "xAxis": [0,1,0], "yAxis": [0,0,1], "zAxis": [1,0,0] } },
            { "matedOccurrence": ["m_shaft"], "matedCS": { "origin": [0,0,0], "xAxis": [0,1,0], "yAxis": [0,0,1], "zAxis": [1,0,0] } }
          ]}},
          { "id": "f_rev_wheel", "featureType": "mate", "featureData": { "mateType": "REVOLUTE", "name": "Wheel Rev", "matedEntities": [
            { "matedOccurrence": ["m_frame"], "matedCS": { "origin": [0.16,0.04,-0.015075], "xAxis": [0,1,0], "yAxis": [0,0,1], "zAxis": [1,0,0] } },
            { "matedOccurrence": ["m_wheel"], "matedCS": { "origin": [0,0,0], "xAxis": [0,1,0], "yAxis": [0,0,1], "zAxis": [1,0,0] } }
          ]}},
          { "id": "f_gear", "featureType": "mateRelation", "featureData": { "name": "Drive Gear", "relationType": "GEAR", "relationRatio": 0.75, "reverseDirection": false, "mates": [
            { "occurrence": [], "featureId": "f_rev_motor" },
            { "occurrence": [], "featureId": "f_rev_wheel" }
          ]}}
        ]
      }
    }"#;
    let elements_json = r#"[{"id":"elem1234567890","name":"MiniDrive"}]"#;
    let mass_json = r#"{"mass":[0.85],"massMissingCount":0,"hasMass":true}"#;

    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let requests = Arc::new(AtomicUsize::new(0));
    let req_counter = Arc::clone(&requests);
    let glb_clone = glb_bytes.clone();
    let renamed_assembly = assembly_json.replace("Band Wheel", "Renamed Wheel Connector");
    let server = thread::spawn(move || {
        // Expect 2 full imports = 8 HTTP requests total.
        for _ in 0..8 {
            let (mut stream, _) = listener.accept().unwrap();
            let mut buf = [0u8; 4096];
            let n = stream.read(&mut buf).unwrap_or(0);
            let req = String::from_utf8_lossy(&buf[..n]);
            let path = req
                .lines()
                .next()
                .and_then(|l| l.split_whitespace().nth(1))
                .unwrap_or("");
            let request = req_counter.fetch_add(1, Ordering::SeqCst);

            let (ct, body): (&str, &[u8]) = if path.contains("/gltf") {
                assert!(
                    path.contains("/m/mv_pinned_999/"),
                    "GLB must pin microversion: {path}"
                );
                ("model/gltf-binary", &glb_clone)
            } else if path.contains("/massproperties") {
                assert!(
                    path.contains("/m/mv_pinned_999/"),
                    "mass must pin microversion: {path}"
                );
                ("application/json", mass_json.as_bytes())
            } else if path.contains("/elements") {
                ("application/json", elements_json.as_bytes())
            } else if request < 4 {
                ("application/json", assembly_json.as_bytes())
            } else {
                ("application/json", renamed_assembly.as_bytes())
            };
            let header = format!(
                "HTTP/1.1 200 OK\r\nContent-Type: {ct}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                body.len()
            );
            stream.write_all(header.as_bytes()).unwrap();
            stream.write_all(body).unwrap();
        }
    });

    let cfg = OnshapeConfig {
        access_key: "test_ak".into(),
        secret_key: "test_sk".into(),
        base_url: format!("http://{addr}"),
        cache_dir: None,
    };
    let url = "https://cad.onshape.com/documents/doc1234567890/w/ws1234567890/e/elem1234567890";
    let reference = OnshapeRef::parse_url(url).unwrap();
    let tmp = tempfile::tempdir().unwrap();

    // 1. First Onshape URL import.
    let imported = prepare_import(&cfg, &reference, tmp.path())
        .unwrap()
        .save()
        .unwrap();
    assert_eq!(imported.report.robot_name, "MiniDrive");
    assert_eq!(imported.report.auto_assigned_motors, 1);
    let motor_id = imported.bundle.constraints.motors[0].id.clone();
    let wheel_joint_id = imported
        .bundle
        .constraints
        .joints
        .iter()
        .find(|j| j.name.contains("Wheel Rev"))
        .unwrap()
        .id
        .clone();
    let gear_id = imported.bundle.constraints.gear_relations[0].id.clone();

    // 2. Apply manual Hub overrides (reassign motor -> wheel joint, change gear ratio, custom origin, mock Brain+Battery).
    let mut bundle = RobotCadBundle::load_from_project(tmp.path()).unwrap();
    let [frame, wheel] = bundle.constraints.connectors.as_slice() else {
        panic!("expected two active mate connectors");
    };
    assert_eq!(frame.name, "Band Frame");
    assert_eq!(wheel.name, "Band Wheel");
    let wheel_joint = bundle
        .constraints
        .joints
        .iter()
        .find(|joint| joint.id == wheel_joint_id)
        .unwrap();
    assert_eq!(wheel.body_id, wheel_joint.child_body);
    assert_eq!(frame.body_id, wheel_joint.parent_body);
    for (actual, expected) in frame.position_body_m.into_iter().zip([0.02, 0.01, 0.05]) {
        assert!((actual - expected).abs() < 1e-9);
    }
    let band = RubberBand {
        route: None,
        anchors: [frame.id.clone(), wheel.id.clone()],
        spec: None,
        tension_curve: vec![
            TensionSample {
                spacing_m: 0.1,
                tension_n: 0.0,
            },
            TensionSample {
                spacing_m: 0.2,
                tension_n: 2.0,
            },
        ],
    };
    bundle
        .overrides
        .components
        .rubber_bands
        .insert("Pod band".into(), band.clone());
    bundle.overrides.include_brain = true;
    bundle.overrides.include_battery = true;
    bundle.overrides.drivetrain_origin = Some(DrivetrainOrigin {
        position_in_onshape_m: [0.01, 0.02, 0.0],
        yaw_in_onshape_rad: 0.1,
        manual_override: true,
    });
    bundle.overrides.motor_assignments.insert(
        motor_id.clone(),
        MotorOverride {
            joint_id: Some(Some(wheel_joint_id.clone())),
            reversed: Some(true),
        },
    );
    bundle.overrides.gear_relations.insert(
        gear_id.clone(),
        GearRelationOverride {
            ratio_b_per_a: Some(2.0),
            reverse_direction: Some(true),
            disabled: false,
        },
    );
    assert!(bundle.hardware.components.is_empty());
    let frame_position = frame.position_body_m;
    bundle.wire_cad_component(&motor_id, Some(7));
    bundle
        .hardware
        .components
        .get_mut(&motor_id)
        .unwrap()
        .gearset = Some(MotorGearset::Blue.robot_kind());
    bundle.groups.insert(
        "pod".into(),
        ozton_sim_core::CadGroup {
            label: "Wheel pod".into(),
            members: [
                ozton_sim_core::GroupMember::Component(motor_id.clone()),
                ozton_sim_core::GroupMember::Joint(wheel_joint_id.clone()),
            ]
            .into_iter()
            .collect(),
        },
    );
    bundle.save().unwrap();

    // Verify overrides take effect on compile.
    let compiled = bundle.compile().unwrap();
    let compiled_frame = &compiled.cad.as_ref().unwrap().connectors[0];
    assert_eq!(
        compiled_frame.position_body_m,
        compiled
            .drivetrain_origin
            .point_to_drivetrain(frame_position)
    );
    assert_eq!(
        compiled.motors[0].joint_id.as_deref(),
        Some(wheel_joint_id.as_str())
    );
    assert_eq!(compiled.motors[0].gearset, MotorGearset::Blue);
    assert_eq!(compiled.motors[0].port, 7);
    assert!(compiled.motors[0].reversed);
    assert_eq!(
        compiled.connections[0].kind,
        ConnectionKind::GearRelation {
            ratio_b_per_a: 2.0,
            reverse_direction: true
        }
    );
    assert!(compiled.drivetrain_origin.manual_override);

    // 3. Re-import the Onshape URL into the same project and confirm all manual overrides survive!
    let reimported = prepare_import(&cfg, &reference, tmp.path())
        .unwrap()
        .save()
        .unwrap();
    assert!(reimported.bundle.overrides.include_brain);
    assert!(reimported.bundle.overrides.include_battery);
    assert_eq!(
        reimported.bundle.overrides.components.rubber_bands["Pod band"],
        band
    );
    assert_eq!(
        reimported.bundle.constraints.connectors[1].name,
        "Renamed Wheel Connector"
    );
    assert_eq!(reimported.bundle.hardware, bundle.hardware);
    assert_eq!(reimported.bundle.groups, bundle.groups);
    reimported.bundle.compile().unwrap();
    assert_eq!(
        reimported
            .bundle
            .overrides
            .motor_assignments
            .get(&motor_id)
            .and_then(|o| o.joint_id.as_ref())
            .and_then(|j| j.as_deref()),
        Some(wheel_joint_id.as_str())
    );
    assert_eq!(
        reimported
            .bundle
            .overrides
            .gear_relations
            .get(&gear_id)
            .and_then(|o| o.ratio_b_per_a),
        Some(2.0)
    );
    assert!(reimported
        .bundle
        .overrides
        .drivetrain_origin
        .is_some_and(|o| o.manual_override && (o.position_in_onshape_m[0] - 0.01).abs() < 1e-9));
    let _ = fs::metadata(tmp.path().join("cad/robot.ozcad/bundle.json")).unwrap();

    server.join().unwrap();
    assert_eq!(requests.load(Ordering::SeqCst), 8);
}

/// Build a tiny valid binary glTF (.glb) with Onshape `PTC_onshape_metadata.id` container nodes
/// plus leaf `["JFD"]` mesh nodes to test occurrence preservation end-to-end.
fn minimal_onshape_glb() -> Vec<u8> {
    // 1 cube mesh (8 vertices, 12 triangles = 36 indices) referenced by 4 occurrence containers.
    let verts: [[f32; 3]; 8] = [
        [-0.01, -0.01, -0.01],
        [0.01, -0.01, -0.01],
        [0.01, 0.01, -0.01],
        [-0.01, 0.01, -0.01],
        [-0.01, -0.01, 0.01],
        [0.01, -0.01, 0.01],
        [0.01, 0.01, 0.01],
        [-0.01, 0.01, 0.01],
    ];
    let tris: [u16; 36] = [
        0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 2, 3, 7, 2, 7, 6, 0, 4, 7, 0, 7, 3,
        1, 2, 6, 1, 6, 5,
    ];
    let mut bin = Vec::new();
    for v in &verts {
        for &c in v {
            bin.extend_from_slice(&c.to_le_bytes());
        }
    }
    let idx_offset = bin.len();
    for &i in &tris {
        bin.extend_from_slice(&i.to_le_bytes());
    }
    while !bin.len().is_multiple_of(4) {
        bin.push(0);
    }

    let json = serde_json::json!({
        "asset": { "version": "2.0" },
        "scene": 0,
        "scenes": [{ "nodes": [0, 2, 4, 6] }],
        "nodes": [
            { "name": "frame_occ", "children": [1], "extensions": { "PTC_onshape_metadata": { "id": ["m_frame"] } } },
            { "name": "frame_mesh", "mesh": 0, "extensions": { "PTC_onshape_metadata": { "id": ["JFD"] } } },
            { "name": "motor_occ", "children": [3], "extensions": { "PTC_onshape_metadata": { "id": ["m_motor"] } } },
            { "name": "motor_mesh", "mesh": 0, "extensions": { "PTC_onshape_metadata": { "id": ["JFD"] } } },
            { "name": "shaft_occ", "children": [5], "extensions": { "PTC_onshape_metadata": { "id": ["m_shaft"] } } },
            { "name": "shaft_mesh", "mesh": 0, "extensions": { "PTC_onshape_metadata": { "id": ["JFD"] } } },
            { "name": "wheel_occ", "children": [7], "extensions": { "PTC_onshape_metadata": { "id": ["m_wheel"] } } },
            { "name": "wheel_mesh", "mesh": 0, "extensions": { "PTC_onshape_metadata": { "id": ["JFD"] } } }
        ],
        "meshes": [{
            "primitives": [{ "attributes": { "POSITION": 0 }, "indices": 1, "mode": 4 }]
        }],
        "accessors": [
            { "bufferView": 0, "componentType": 5126, "count": 8, "type": "VEC3", "min": [-0.01,-0.01,-0.01], "max": [0.01,0.01,0.01] },
            { "bufferView": 1, "componentType": 5123, "count": 36, "type": "SCALAR" }
        ],
        "bufferViews": [
            { "buffer": 0, "byteOffset": 0, "byteLength": idx_offset },
            { "buffer": 0, "byteOffset": idx_offset, "byteLength": tris.len() * 2 }
        ],
        "buffers": [{ "byteLength": bin.len() }]
    });
    let mut json_bytes = json.to_string().into_bytes();
    while !json_bytes.len().is_multiple_of(4) {
        json_bytes.push(b' ');
    }
    let total_len = 12 + 8 + json_bytes.len() + 8 + bin.len();
    let mut glb = Vec::with_capacity(total_len);
    glb.extend_from_slice(b"glTF");
    glb.extend_from_slice(&2u32.to_le_bytes());
    glb.extend_from_slice(&(total_len as u32).to_le_bytes());
    glb.extend_from_slice(&(json_bytes.len() as u32).to_le_bytes());
    glb.extend_from_slice(b"JSON");
    glb.extend_from_slice(&json_bytes);
    glb.extend_from_slice(&(bin.len() as u32).to_le_bytes());
    glb.extend_from_slice(b"BIN\0");
    glb.extend_from_slice(&bin);
    glb
}
