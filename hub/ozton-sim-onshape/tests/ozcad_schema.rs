use std::{fs, path::Path};

use ozton_sim_core::{
    Attachment, BUNDLE_MANIFEST_FILE, CadGroup, GroupMember, RobotCadBundle,
    load_project_description,
};

fn example() -> &'static Path {
    Path::new(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/drivetrain-28002a"
    ))
}

#[test]
fn direct_wiring_round_trips_and_keeps_unwired_component_settings() {
    let mut bundle = RobotCadBundle::load_from_project(example()).unwrap();
    let directory = tempfile::tempdir().unwrap();
    fs::copy(
        bundle.meshes_path(),
        directory.path().join(&bundle.manifest.meshes_file),
    )
    .unwrap();
    bundle.bundle_dir = directory.path().into();

    let before = bundle.compile().unwrap();
    assert_eq!(before.motors.len(), 6);
    assert!(before.sensors.iter().any(|sensor| sensor.port == 10));

    let id = before.motors[0].id.clone();
    let original = bundle.hardware.components[&id].clone();
    bundle.wire_cad_component(&id, None);
    bundle.save().unwrap();
    let mut reopened = RobotCadBundle::load_from_dir(directory.path(), None).unwrap();
    assert_eq!(reopened.hardware.components[&id].label, original.label);
    assert_eq!(reopened.groups, bundle.groups);
    let unwired = reopened.compile().unwrap();
    assert_eq!(unwired.motors.len(), 5);
    assert!(unwired.cad.unwrap().component_occurrences.contains_key(&id));

    reopened.wire_cad_component(&id, original.smart_port);
    assert_eq!(reopened.hardware.components[&id], original);
    reopened
        .hardware
        .components
        .get_mut(&id)
        .unwrap()
        .smart_port = Some(10);
    assert!(
        reopened
            .compile()
            .unwrap_err()
            .to_string()
            .contains("duplicate port 10")
    );

    reopened.hardware.components.insert(id, original);
    reopened.groups.insert(
        "stale".into(),
        CadGroup {
            label: "Stale references".into(),
            members: [GroupMember::Joint("missing".into())].into_iter().collect(),
        },
    );
    assert!(
        reopened
            .save()
            .unwrap_err()
            .to_string()
            .contains("references missing member")
    );
}

#[test]
fn save_upgrades_split_v1_and_ignores_old_files_after_conversion() {
    let original = RobotCadBundle::load_from_project(example()).unwrap();
    let root = tempfile::tempdir().unwrap();
    let directory = RobotCadBundle::bundle_dir_for_project(root.path());
    fs::create_dir_all(&directory).unwrap();
    fs::copy(
        original.meshes_path(),
        directory.join(&original.manifest.meshes_file),
    )
    .unwrap();

    let mut old_manifest = original.manifest.clone();
    old_manifest.schema_version = 1;
    fs::write(
        directory.join(BUNDLE_MANIFEST_FILE),
        serde_json::to_vec(&old_manifest).unwrap(),
    )
    .unwrap();
    fs::write(
        directory.join("constraints.json"),
        serde_json::to_vec(&original.constraints).unwrap(),
    )
    .unwrap();
    let mut old_overrides = serde_json::to_value(&original.overrides).unwrap();
    let mut old_robot = original.description();
    let old_devices = std::mem::take(&mut old_robot.devices);
    let mut bindings = serde_json::Map::new();
    for (id, device) in old_devices {
        let key = format!("device_{}", device.port);
        if original.hardware.components[&id].attachment == Attachment::Cad {
            bindings.insert(id, key.clone().into());
        }
        old_robot.devices.insert(key, device);
    }
    old_overrides["device_bindings"] = bindings.into();
    let motor = original.compile().unwrap().motors[0].clone();
    old_overrides["motor_assignments"] = serde_json::json!({
        &motor.id: {"gearset": "red", "joint_id": motor.joint_id, "reversed": motor.reversed}
    });
    fs::write(
        directory.join("overrides.json"),
        serde_json::to_vec(&old_overrides).unwrap(),
    )
    .unwrap();
    let yaml = ozton_robot::source_path(root.path());
    fs::write(&yaml, old_robot.to_yaml().unwrap()).unwrap();

    let migrated = RobotCadBundle::load_from_project(root.path()).unwrap();
    let spec = migrated.compile().unwrap();
    assert_eq!(spec.motors, original.compile().unwrap().motors);
    assert!(
        spec.sensors
            .iter()
            .any(|sensor| sensor.port == 10 && sensor.body_id == "chassis")
    );
    migrated.save().unwrap();

    fs::write(&yaml, "invalid yaml").unwrap();
    fs::remove_file(directory.join("constraints.json")).unwrap();
    fs::remove_file(directory.join("overrides.json")).unwrap();
    let reopened = RobotCadBundle::load_from_project(root.path()).unwrap();
    assert_eq!(reopened.hardware, migrated.hardware);
    assert_eq!(
        load_project_description(root.path()).unwrap(),
        reopened.description()
    );
}
