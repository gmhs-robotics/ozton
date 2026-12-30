//! Exercise the actual entrypoint macro with the same application source across formats.
use std::{fs, path::Path};

use ozton_robot::{Robot, ozcad::FirmwareHardware};
use ozton_robot_model::RobotCadBundle;

#[path = "firmware_wiring/v5.rs"]
mod v5;

const ROBOT: &str = r#"
name: Wiring fixture
geometry:
  left: 1 m
  right: 1 m
  rear: 1 m
  front: 1 m
  tracking_origin: [0, 0, 0]
devices:
  motor-id: { port: 9, kind: motor, gearset: blue }
  sensor-id:
    port: 8
    kind: rotation
    mount: { right: 0, forward: 0, up: 1 cm, yaw: 0 }
  radio: { port: 21, kind: radio }
wiring:
  groups:
    score: { name: scoring }
    raise: { name: lift, group: score }
  devices:
    motor-id: { name: motor, group: raise }
    sensor-id: { name: sensor, group: raise }
"#;

fn example() -> RobotCadBundle {
    RobotCadBundle::load_from_dir(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/cad/robot.ozcad"),
        None,
    )
    .unwrap()
}

#[test]
fn group_paths_survive_explicit_replacement_and_rewiring() {
    let mut bundle = example();
    let old = bundle
        .hardware
        .components
        .iter()
        .find(|(_, p)| p.smart_port == Some(1))
        .unwrap()
        .0
        .clone();
    let name = bundle.hardware.wiring.as_ref().unwrap().devices[&old]
        .name
        .clone();
    let mut ambiguous = bundle.clone();
    ambiguous.hardware.components.remove(&old);
    assert!(
        ambiguous
            .validate_hardware()
            .unwrap_err()
            .to_string()
            .contains("Detach for reimport")
    );

    bundle.detach_for_reimport(&old);
    let replacement = "new-motor";
    let motor = bundle
        .constraints
        .motors
        .iter_mut()
        .find(|m| m.id == old)
        .unwrap();
    motor.id = replacement.into();
    assert!(!bundle.can_wire_cad_port(replacement, 1));
    assert!(bundle.can_assign_cad_port(replacement, 1));
    bundle.wire_cad_component(replacement, Some(1));
    bundle.wire_cad_component(replacement, None);
    bundle.wire_cad_component(replacement, Some(18));
    bundle
        .hardware
        .components
        .get_mut(replacement)
        .unwrap()
        .label = Some("Replacement".into());
    bundle.hardware.drivetrain.mode = ozton_robot::ozcad::DriveMode::Manual;
    let preview = bundle.firmware_hardware(Default::default()).unwrap();
    assert_eq!(preview.hardware().unwrap().ports[&18].path, name);
}

#[test]
fn equivalent_cad_and_yaml_have_identical_ownership() {
    let robot = Robot::parse(ROBOT).unwrap();
    let mut bundle = example();
    bundle.hardware = Default::default();
    bundle
        .import_legacy_hardware(robot.clone(), Default::default())
        .unwrap();
    let preview = bundle.firmware_hardware(Default::default()).unwrap();
    let layout = preview.hardware().unwrap();
    let yaml = robot.hardware(None).unwrap();
    assert_eq!(layout.groups, yaml.groups);
    for (port, claim) in &layout.ports {
        let source = &yaml.ports[port];
        assert_eq!(claim.path, source.path);
        assert_eq!(claim.device.kind, source.device.kind);
        assert_eq!(claim.device.mount, source.device.mount);
    }
    assert_eq!(layout.ports[&9].path, "scoring.lift.motor");
    assert_eq!(layout.groups["scoring.lift"], "ScoringLift");
    assert_eq!(layout.available().count(), 18);
    let dir = tempfile::tempdir().unwrap();
    let mesh = bundle.meshes_path();
    bundle.bundle_dir = dir.path().to_owned();
    fs::copy(mesh, bundle.meshes_path()).unwrap();
    bundle.save().unwrap();
    let reopened = RobotCadBundle::load_from_dir(dir.path(), None).unwrap();
    let firmware = FirmwareHardware::read(dir.path(), &dir.path().join("bundle.json")).unwrap();
    assert_eq!(
        layout,
        reopened
            .firmware_hardware(Default::default())
            .unwrap()
            .hardware()
            .unwrap()
    );
    assert_eq!(layout, firmware.hardware().unwrap());
}
