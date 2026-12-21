use ozton_robot::{Device, DeviceKind};

use super::*;

#[test]
fn reimport_preserves_reviewed_wiring_by_assembly_occurrence() {
    let directory = tempfile::tempdir().unwrap();
    let project = directory.path();
    let assembly = project.join("assembly.json");
    let path = project.join("sim_robot.json");
    let hardware = ozton_robot::source_path(project);
    let mut robot = Robot::draft("Wiring test".into());
    for (name, port) in [("front_range", 11), ("survey_range", 12)] {
        robot.devices.insert(
            name.into(),
            Device {
                port,
                kind: DeviceKind::Distance,
                gearset: None,
                reversed: false,
                label: None,
                mount: None,
            },
        );
    }
    fs::write(&hardware, robot.to_yaml().unwrap()).unwrap();

    let mut cad = synthetic_onshape_fixture();
    cad.root_assembly.document_id = "document".into();
    cad.root_assembly.element_id = "assembly".into();
    let save_assembly = |cad: &OnshapeAssembly| {
        fs::write(&assembly, serde_json::to_vec(cad).unwrap()).unwrap();
    };
    let prepare = || PreparedImport::from_files(&assembly, None, Some(&path)).unwrap();
    let range_id = |spec: &SimRobotSpec| {
        let (id, _) = spec
            .cad
            .as_ref()
            .unwrap()
            .component_occurrences
            .iter()
            .find(|(_, path)| *path == &["front_range"])
            .unwrap();
        id.clone()
    };
    save_assembly(&cad);
    let mut first = prepare().save().unwrap().spec;
    let original = range_id(&first);
    assert_eq!(first.device_bindings[&original], "front_range");
    first
        .device_bindings
        .insert(original.clone(), "survey_range".into());
    first.write_json(&path).unwrap();

    let range = cad
        .root_assembly
        .instances
        .iter_mut()
        .find(|instance| instance.id == "front_range")
        .unwrap();
    range.name = "Front V5 Distance Sensor, revised mount".into();
    cad.root_assembly.instances.reverse();
    save_assembly(&cad);
    robot.devices.get_mut("survey_range").unwrap().port = 18;
    fs::write(&hardware, robot.to_yaml().unwrap()).unwrap();

    let revised = prepare().save().unwrap().spec;
    let revised_id = range_id(&revised);
    assert_ne!(original, revised_id);
    assert_eq!(revised.device_bindings[&revised_id], "survey_range");
    let resolved = revised.clone().with_project_devices(&robot).unwrap();
    let sensor = resolved
        .sensors
        .iter()
        .find(|sensor| sensor.id == revised_id)
        .unwrap();
    assert_eq!(sensor.port, 18);

    let pending = prepare();
    let mut detached = revised.clone();
    detached.device_bindings.remove(&revised_id);
    detached.write_json(&path).unwrap();
    let saved_bytes = fs::read(&path).unwrap();
    assert!(
        pending
            .save()
            .unwrap_err()
            .to_string()
            .contains("changed during import")
    );
    assert_eq!(fs::read(&path).unwrap(), saved_bytes);
    assert!(
        !prepare()
            .save()
            .unwrap()
            .spec
            .device_bindings
            .contains_key(&revised_id)
    );

    revised.write_json(&path).unwrap();
    let root = &mut cad.root_assembly;
    for instance in &mut root.instances {
        if instance.id == "front_range" {
            instance.id = "new_front_range".into();
            instance.name = "Survey Range V5 Distance Sensor".into();
        }
    }
    for occurrence in &mut root.occurrences {
        if occurrence.path == ["front_range"] {
            occurrence.path = vec!["new_front_range".into()];
        }
    }
    for feature in &mut root.features {
        for entity in &mut feature.feature_data.mated_entities {
            if entity.mated_occurrence == ["front_range"] {
                entity.mated_occurrence = vec!["new_front_range".into()];
            }
        }
    }
    save_assembly(&cad);
    let replaced = prepare().save().unwrap();
    assert!(
        !replaced
            .spec
            .device_bindings
            .values()
            .any(|name| name == "survey_range")
    );
    assert!(
        replaced
            .report
            .warnings
            .iter()
            .any(|warning| warning.contains("'survey_range'"))
    );
}
