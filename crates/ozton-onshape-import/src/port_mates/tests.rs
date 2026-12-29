use std::borrow::Cow;

use ozton_robot_model::{OnshapeSource, RobotCadBundle};
use serde_json::json;

use crate::{AssemblyFeature, OnshapeAssembly, PreparedImport};

fn fixture() -> (OnshapeAssembly, Vec<u8>, OnshapeSource) {
    let doc = serde_json::from_value(json!({
        "rootAssembly": {
            "instances": [{"id": "module", "type": "Assembly", "elementId": "module", "fixed": true}]
        },
        "subAssemblies": [{
            "elementId": "module",
            "instances": [
                {"id": "motor", "type": "Part", "name": "V5 Smart Motor (6:1) (276-4840)"},
                {"id": "sensor", "type": "Part", "name": "V5 Distance Sensor"},
                {"id": "bracket", "type": "Part", "name": "Bracket"}
            ],
            "features": [
                {"id": "motor-port", "featureType": "mateConnector", "featureData": {
                    "name": "OZTON_PORT_1", "occurrence": ["motor"], "mateConnectorCS": {}
                }},
                {"id": "sensor-port", "name": "OZTON_PORT_21", "featureType": "mate", "featureData": {
                    "mateType": "FASTENED", "matedEntities": [
                        {"matedOccurrence": ["sensor"]}, {"matedOccurrence": ["bracket"]}
                    ]
                }},
                {"id": "suppressed-tag", "name": "OZTON_PORT_2", "featureType": "mateConnector",
                    "suppressed": true, "featureData": {"occurrence": ["motor"]}},
                {"id": "invalid-port", "name": "OZTON_PORT_22", "featureType": "mateConnector",
                    "featureData": {"occurrence": ["motor"]}}
            ]
        }]
    }))
    .unwrap();
    let mesh = json!({
        "asset": {"version": "2.0"},
        "nodes": [{"mesh": 0, "extensions": {"PTC_onshape_metadata": {"id": ["module", "motor"]}}}],
        "meshes": [{"primitives": [{"attributes": {"POSITION": 0}}]}],
        "accessors": [{"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3",
                       "min": [0, 0, 0], "max": [0.05, 0.05, 0]}],
        "bufferViews": [{"buffer": 0, "byteLength": 36}],
        "buffers": [{"byteLength": 36}]
    });
    let vertices = [0.0_f32, 0.0, 0.0, 0.05, 0.0, 0.0, 0.0, 0.05, 0.0];
    let glb = gltf::binary::Glb {
        header: gltf::binary::Header {
            magic: *b"glTF",
            version: 2,
            length: 0,
        },
        json: Cow::Owned(serde_json::to_vec(&mesh).unwrap()),
        bin: Some(Cow::Owned(
            vertices.into_iter().flat_map(f32::to_le_bytes).collect(),
        )),
    }
    .to_vec()
    .unwrap();
    let source = OnshapeSource {
        url: "https://cad.onshape.com/documents/doc/w/workspace/e/assembly".into(),
        document_id: "doc".into(),
        wvm_type: "w".into(),
        wvm_id: "workspace".into(),
        microversion: "revision".into(),
        element_id: "assembly".into(),
    };
    (doc, glb, source)
}

#[test]
fn imports_scoped_motor_and_sensor_ports_and_preserves_saved_wiring() {
    let (mut doc, glb, source) = fixture();
    let project = tempfile::tempdir().unwrap();
    let result =
        PreparedImport::from_onshape_snapshot(&doc, glb.clone(), source.clone(), project.path())
            .unwrap()
            .save()
            .unwrap();
    assert!(
        result
            .report
            .warnings
            .iter()
            .any(|w| w.contains("OZTON_PORT_22"))
    );
    let mut bundle = RobotCadBundle::load_from_dir(&result.bundle.bundle_dir, None).unwrap();
    let motor = bundle.constraints.motors[0].id.clone();
    let sensor = bundle.constraints.sensors[0].id.clone();
    assert_eq!(bundle.description().devices[&motor].port, 1);
    assert_eq!(bundle.description().devices[&sensor].port, 21);
    bundle.wire_cad_component(&motor, Some(9));
    bundle.save().unwrap();

    doc.sub_assemblies[0].features[0].feature_data.name = "OZTON_PORT_3".into();
    let result = PreparedImport::from_onshape_snapshot(&doc, glb, source, project.path())
        .unwrap()
        .save()
        .unwrap();
    assert_eq!(result.bundle.description().devices[&motor].port, 9);
    assert!(
        result
            .report
            .warnings
            .iter()
            .any(|w| w.contains("Kept saved wiring"))
    );
}

#[test]
fn duplicate_port_claims_leave_both_devices_unassigned() {
    let (mut doc, glb, source) = fixture();
    let features = &mut doc.sub_assemblies[0].features;
    features[1].name = "OZTON_PORT_1".into();
    let duplicate: AssemblyFeature = features[0].clone();
    features.push(duplicate);
    let project = tempfile::tempdir().unwrap();
    let result = PreparedImport::from_onshape_snapshot(&doc, glb, source, project.path())
        .unwrap()
        .save()
        .unwrap();
    assert!(result.bundle.description().devices.is_empty());
    assert_eq!(
        result
            .report
            .warnings
            .iter()
            .filter(|w| w.contains("claim Smart Port 1"))
            .count(),
        2
    );
}
