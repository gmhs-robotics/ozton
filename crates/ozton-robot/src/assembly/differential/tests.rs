use super::*;
fn example() -> FirmwareModel {
    let mut doc = FirmwareModel::read(
        &Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a/robot.ozton"),
    )
    .unwrap();
    // Exercise legacy Auto and Manual surfaces independently of example migration.
    doc.hardware.wiring = None;
    doc
}

#[test]
fn resolves_wheel_trains_and_mounts_from_the_example() {
    let drive = DifferentialHardware::resolve(&example(), Calibration::default()).unwrap();
    assert!((drive.track_width_m - 0.328012).abs() < 1e-6);
    assert!((drive.wheel_diameter_m - 0.06985).abs() < 1e-9);
    for (side, ports) in [(&drive.left, [1, 2, 3]), (&drive.right, [4, 5, 6])] {
        assert_eq!(side.iter().map(|m| m.port).collect::<Vec<_>>(), ports);
        for (m, expected) in side.iter().zip([4. / 3., 4. / 3., 4.]) {
            assert!((m.wheel_turns_per_motor_turn - expected).abs() < 1e-9);
        }
    }
    assert!(matches!(&drive.sensors[..], [TrackingSensor::Imu(10)]));
}

#[test]
fn measurements_replace_nominal_values_without_changing_gearing() {
    let profile = Calibration {
        track_width_m: Some(0.345),
        drive_diameter_m: Some(0.069),
        ..Calibration::default()
    };
    let drive = DifferentialHardware::resolve(&example(), profile).unwrap();
    assert_eq!(
        (drive.track_width_m, drive.wheel_diameter_m),
        (0.345, 0.069)
    );
    assert!((drive.right[2].wheel_turns_per_motor_turn - 4.).abs() < 1e-9);
}

#[test]
fn incomplete_or_inconsistent_drives_fail_at_build_time() {
    let mut doc = example();
    doc.hardware
        .components
        .retain(|_, p| !matches!(p.smart_port, Some(1..=3)));
    assert!(DifferentialHardware::resolve(&doc, Calibration::default()).is_err());

    let mut doc = example();
    doc.configuration.drive_wheels = Some([vec!["stale".into()]].into());
    assert!(DifferentialHardware::resolve(&doc, Calibration::default()).is_err());

    let mut doc = example();
    let wheels = &mut doc.constraints.as_mut().unwrap().wheels;
    doc.configuration.drive_wheels = Some(wheels.iter().map(|w| w.occurrence.clone()).collect());
    wheels[0].radius_m *= 1.5;
    assert!(DifferentialHardware::resolve(&doc, Calibration::default()).is_err());

    let mut doc = example();
    doc.constraints.as_mut().unwrap().wheels[0].spin_axis_onshape = [0., 1., 0.];
    assert!(DifferentialHardware::resolve(&doc, Calibration::default()).is_err());
}

#[test]
fn detached_motor_is_left_available_to_the_application() {
    let mut doc = example();
    let (id, _) = doc
        .hardware
        .components
        .iter()
        .find(|(_, p)| p.smart_port == Some(2))
        .unwrap();
    doc.configuration.assignments = serde_json::from_value(serde_json::json!({
        "motor_assignments":{(id):{"joint_id": null}}
    }))
    .unwrap();
    let drive = DifferentialHardware::resolve(&doc, Calibration::default()).unwrap();
    assert_eq!(
        drive.left.iter().map(|m| m.port).collect::<Vec<_>>(),
        [1, 3]
    );
    assert!(drive.robot.devices.contains_key("port_2"));
}

#[test]
fn a_mounted_pod_uses_its_own_wheel_and_skips_mechanism_encoders() {
    let mut data: serde_json::Value = crate::document::read(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/robot.ozton"),
    )
    .unwrap();
    data["constraints"]["joints"]
        .as_array_mut()
        .unwrap()
        .push(serde_json::json!({"id":"pod","child_body":"pod_wheel"}));
    data["constraints"]["wheels"].as_array_mut().unwrap().push(serde_json::json!({
        "body_id":"pod_wheel","occurrence":["pod"],"center_onshape_m":[0.,0.,0.0254],"radius_m":0.0254
    }));
    let mut doc: FirmwareModel = serde_json::from_value(data).unwrap();
    doc.hardware.wiring = None;
    let mount = doc
        .hardware
        .components
        .values()
        .find_map(|p| p.mount)
        .unwrap();
    for (port, joint) in [(7, Some("pod")), (8, None)] {
        doc.hardware.components.insert(
            format!("pod-{port}"),
            crate::assembly::HardwareComponent {
                attachment: Attachment::Surveyed {
                    body: "chassis".into(),
                    joint: joint.map(str::to_string),
                },
                smart_port: Some(port),
                kind: DeviceKind::Rotation,
                gearset: None,
                reversed: false,
                label: None,
                mount: Some(mount),
            },
        );
    }
    let drive = DifferentialHardware::resolve(&doc, Calibration::default()).unwrap();
    assert!(
        matches!(&drive.sensors[..],[TrackingSensor::Imu(10),TrackingSensor::Wheel{port:7,diameter_m}] if (*diameter_m-0.0508).abs()<1e-10)
    );
}

#[test]
fn automatic_detection_and_manual_wiring_are_selected_in_the_bundle() {
    use crate::assembly::{DriveMode, FirmwareHardware};
    let resolve = |doc| FirmwareHardware::resolve(doc, Calibration::default());
    assert!(matches!(
        resolve(example()),
        Ok(FirmwareHardware::Differential(_))
    ));

    let mut doc = example();
    doc.hardware.drivetrain.mode = DriveMode::Manual;
    let FirmwareHardware::Ports(robot, _) = resolve(doc).unwrap() else {
        panic!("manual mode must retain individual ports")
    };
    assert!(robot.devices.contains_key("port_1"));

    let incomplete = |mode| {
        let mut doc = example();
        doc.configuration.drive_wheels = Some(Default::default());
        doc.hardware.drivetrain.mode = mode;
        resolve(doc)
    };
    assert!(matches!(
        incomplete(DriveMode::Auto),
        Ok(FirmwareHardware::Ports(..))
    ));
    assert!(incomplete(DriveMode::Differential).is_err());
}
