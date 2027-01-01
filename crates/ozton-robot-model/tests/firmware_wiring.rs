//! Exercise the firmware projection and entrypoint against saved assemblies.
use std::{fs, path::Path};

use ozton_robot::{Robot, assembly::FirmwareHardware};
use ozton_robot_model::RobotCadBundle;

#[path = "firmware_wiring/v5.rs"]
mod v5;

const ROBOT: &str = r#"
{
  "name": "Wiring fixture",
  "geometry": {
    "left": "1 m",
    "right": "1 m",
    "rear": "1 m",
    "front": "1 m",
    "tracking_origin": [
      0,
      0,
      0
    ]
  },
  "devices": {
    "motor-id": {
      "port": 9,
      "kind": "motor",
      "gearset": "blue"
    },
    "sensor-id": {
      "port": 8,
      "kind": "rotation",
      "mount": {
        "right": 0,
        "forward": 0,
        "up": "1 cm",
        "yaw": 0
      }
    },
    "radio": {
      "port": 21,
      "kind": "radio"
    }
  },
  "wiring": {
    "groups": {
      "score": {
        "name": "scoring"
      },
      "raise": {
        "name": "lift",
        "group": "score"
      }
    },
    "accessories": {
      "stop": {"name":"limit","group":"raise","kind":"adi","port":1,"device":"digital_in"}
    },
    "devices": {
      "motor-id": {
        "name": "motor",
        "group": "raise"
      },
      "sensor-id": {
        "name": "sensor",
        "group": "raise"
      }
    }
  }
}
"#;

fn nested_wiring_bundle() -> RobotCadBundle {
    let robot: Robot = serde_json::from_str(ROBOT).unwrap();
    let mut bundle = example();
    bundle.hardware = Default::default();
    bundle
        .update_description(&Robot {
            geometry: bundle.description().geometry,
            ..robot.clone()
        })
        .unwrap();
    bundle.hardware.wiring = robot.wiring;
    bundle
}

fn example() -> RobotCadBundle {
    RobotCadBundle::load_file(
        &Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a/robot.ozton"),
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
    bundle.hardware.drivetrain = None;
    let motor = bundle.hardware.components[&old].device().unwrap();
    bundle
        .hardware
        .wiring
        .as_mut()
        .unwrap()
        .add_device(&old, &motor);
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

    let preview = bundle.firmware_hardware(Default::default()).unwrap();
    assert_eq!(preview.hardware().unwrap().ports[&18].path, name);
}

#[test]
fn cad_ownership_survives_bundle_round_trip() {
    let mut bundle = nested_wiring_bundle();
    let preview = bundle.firmware_hardware(Default::default()).unwrap();
    let layout = preview.hardware().unwrap();
    assert_eq!(layout.ports[&9].path, "scoring.lift.motor");
    assert_eq!(layout.groups["scoring.lift"], "ScoringLift");
    assert_eq!(layout.ports.len(), 3);
    let dir = tempfile::tempdir().unwrap();
    let mesh = bundle.meshes_path();
    bundle.document_path = dir.path().join("robot.ozton");
    fs::copy(mesh, bundle.meshes_path()).unwrap();
    bundle.save().unwrap();
    let reopened = RobotCadBundle::load_file(&bundle.document_path, None).unwrap();
    let firmware = FirmwareHardware::read(dir.path(), &bundle.document_path).unwrap();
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

#[test]
fn wiring_a_port_never_creates_a_device_or_drive() {
    let mut bundle = example();
    bundle.hardware.drivetrain = None;
    let id = bundle.constraints.motors[0].id.clone();
    bundle.wire_cad_component(&id, Some(16));
    let firmware = bundle.firmware_hardware(Default::default()).unwrap();
    let hardware = firmware.hardware().unwrap();
    assert!(hardware.drive.is_none());
    assert_eq!(
        hardware.ports[&16].owner,
        ozton_robot::wiring::Owner::Unassigned
    );
    let wiring = bundle.hardware.wiring.as_mut().unwrap();
    wiring.accessories.insert(
        "color".into(),
        ozton_robot::wiring::Accessory {
            name: "color".into(),
            group: None,
            kind: ozton_robot::wiring::AccessoryKind::Optical { port: 17 },
        },
    );
    assert!(!bundle.can_assign_cad_port(&id, 17));
    assert!(bundle.can_assign_cad_port(&id, 18));
}
