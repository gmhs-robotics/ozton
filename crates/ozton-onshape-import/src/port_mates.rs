//! Default Brain wiring from occurrence-specific Onshape assembly features.

use std::collections::{BTreeMap, BTreeSet};

use ozton_robot_model::RobotCadBundle;

use crate::traversal::Scene;

const PREFIX: &str = "OZTON_PORT_";

pub(crate) fn apply(bundle: &mut RobotCadBundle, scene: &Scene<'_>, warnings: &mut Vec<String>) {
    let devices: BTreeMap<&[String], (&str, &str)> = bundle
        .constraints
        .motors
        .iter()
        .map(|m| (m.occurrence.as_slice(), (m.id.as_str(), m.name.as_str())))
        .chain(
            bundle
                .constraints
                .sensors
                .iter()
                .map(|s| (s.occurrence.as_slice(), (s.id.as_str(), s.name.as_str()))),
        )
        .collect();

    let mut claims = BTreeMap::<_, BTreeSet<_>>::new();
    let mut claim_counts = BTreeMap::<_, usize>::new();
    for feature in &scene.features {
        let data = &feature.data.feature_data;
        let name = feature.name();
        let Some(number) = name.strip_prefix(PREFIX) else {
            continue;
        };
        let endpoints: Vec<&[String]> = if feature
            .data
            .feature_type
            .eq_ignore_ascii_case("mateConnector")
        {
            vec![&data.occurrence]
        } else if feature.data.feature_type.eq_ignore_ascii_case("mate") {
            data.mated_entities
                .iter()
                .map(|e| e.mated_occurrence.as_slice())
                .collect()
        } else {
            continue;
        };
        let label = if feature.scope_labels.is_empty() {
            name.to_owned()
        } else {
            format!("{} / {name}", feature.scope_labels.join(" / "))
        };
        let Some(port) = number
            .parse::<u8>()
            .ok()
            .filter(|p| (1..=21).contains(p) && number.bytes().all(|b| b.is_ascii_digit()))
        else {
            warnings.push(format!(
                "Ignored '{label}': expected a V5 Smart Port from 1 to 21"
            ));
            continue;
        };
        let targets: BTreeSet<_> = endpoints
            .into_iter()
            .filter(|path| !path.is_empty())
            .filter_map(|path| devices.get([feature.scope.as_slice(), path].concat().as_slice()))
            .copied()
            .collect();
        let Some(&(id, device_name)) = targets.first().filter(|_| targets.len() == 1) else {
            warnings.push(format!(
                "Ignored '{label}': expected exactly one recognized Smart Port device, found {}",
                targets.len()
            ));
            continue;
        };
        if claims
            .entry((id.to_owned(), device_name.to_owned()))
            .or_default()
            .insert(port)
        {
            *claim_counts.entry(port).or_default() += 1;
        }
    }

    for ((id, name), ports) in claims {
        let Some(&port) = ports.first().filter(|_| ports.len() == 1) else {
            warnings.push(format!("Multiple CAD port tags for '{name}': {ports:?}"));
            continue;
        };
        if claim_counts[&port] > 1 {
            warnings.push(format!(
                "Multiple CAD devices claim Smart Port {port}, including '{name}'"
            ));
        } else if let Some(saved) = bundle.hardware.components.get(&id) {
            if saved.smart_port != Some(port) {
                warnings.push(format!(
                    "Kept saved wiring for '{name}' instead of applying {PREFIX}{port}"
                ));
            }
        } else if bundle.can_wire_cad_port(&id, port) {
            bundle.wire_cad_component(&id, Some(port));
        } else {
            warnings.push(format!(
                "Could not wire '{name}' from {PREFIX}{port}: Smart Port {port} is already assigned"
            ));
        }
    }
}

#[cfg(test)]
mod tests {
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
        let result = PreparedImport::from_onshape_snapshot(
            &doc,
            glb.clone(),
            source.clone(),
            project.path(),
        )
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
        let mut bundle = RobotCadBundle::load_file(&result.bundle.document_path, None).unwrap();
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
}
