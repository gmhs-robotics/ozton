use super::*;
use crate::{Robot, assembly::FirmwareHardware};

fn valid() -> Robot {
    serde_json::from_str::<Robot>(
        r#"
{
  "name": "Nested",
  "geometry": {
    "left": "1 m",
    "right": "1 m",
    "front": "1 m",
    "rear": "1 m",
    "tracking_origin": [
      0,
      0,
      0
    ]
  },
  "devices": {
    "left": {
      "port": 1,
      "kind": "motor",
      "gearset": "blue"
    },
    "right": {
      "port": 2,
      "kind": "motor",
      "gearset": "exp"
    }
  },
  "wiring": {
    "groups": {
      "a": {
        "name": "scoring"
      },
      "b": {
        "name": "lift",
        "group": "a"
      }
    },
    "devices": {
      "left": {
        "name": "motor",
        "group": "b"
      },
      "right": {
        "name": "motor",
        "group": "a"
      }
    }
  }
}
"#,
    )
    .unwrap()
}

#[test]
fn conflicting_paths_and_duplicate_ids_are_rejected() {
    let mut robot = valid();
    let wiring = robot.wiring.as_mut().unwrap();
    wiring.devices.get_mut("left").unwrap().group = Some("a".into());
    let error = robot.validate().unwrap_err().to_string();
    assert!(error.contains("scoring.motor") && error.contains("1 and 2"));
    let mut robot = valid();
    robot.devices.get_mut("right").unwrap().port = 1;
    let error = robot.validate().unwrap_err().to_string();
    for part in ["port 1", "scoring.lift.motor", "scoring.motor"] {
        assert!(error.contains(part), "{error}");
    }
    let error = serde_json::from_str::<Wiring>(
        r#"{"devices":{"m":{"name":"x","group":"a"},"m":{"name":"y","group":"b"}}}"#,
    )
    .unwrap_err();
    assert!(error.to_string().contains("duplicate hardware ID"));
}

#[test]
fn identifiers_owners_and_type_names_are_validated() {
    for (target, name, group) in [
        ("a", "scoring", Some("b")),
        ("a", "scoring", Some("gone")),
        ("b", "motor", Some("a")),
        ("c", "scoring_lift", None),
        ("c", "drivetrain", None),
        ("c", "gen", None),
        ("c", "peripherals", None),
        ("c", "_display", Some("missing")),
    ] {
        let mut robot = valid();
        robot.wiring.as_mut().unwrap().groups.insert(
            target.into(),
            Field {
                name: name.into(),
                group: group.map(str::to_owned),
            },
        );
        assert!(robot.validate().is_err(), "{name} in {group:?}");
    }
    let mut robot = valid();
    robot.devices.remove("left");
    assert!(robot.validate().unwrap_err().to_string().contains("left"));
}

#[test]
fn drive_conflict_does_not_trigger_auto_fallback() {
    let mut doc: serde_json::Value = crate::document::read(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/robot.ozton"),
    )
    .unwrap();
    let hardware = &mut doc["hardware"];
    let id = hardware["components"]
        .as_object()
        .unwrap()
        .iter()
        .find(|(_, p)| p["smart_port"] == 1)
        .unwrap()
        .0
        .clone();
    hardware["wiring"]["groups"] = serde_json::json!({"s":{"name":"scoring"}});
    hardware["wiring"]["devices"][id]["group"] = "s".into();
    let Err(error) = FirmwareHardware::preview(doc, Default::default()) else {
        panic!("duplicate drive claim")
    };
    let message = error.to_string();
    for part in ["port 1", "drivetrain.model", "scoring.left_rear"] {
        assert!(message.contains(part), "{message}");
    }
}

#[test]
fn ungrouped_wiring_and_suggestions_preserve_names() {
    let mut robot = valid();
    robot.wiring = None;
    assert_eq!(robot.hardware(None).unwrap().ports[&1].path, "left");
    let mut wiring = Wiring::default();
    let motor = robot.devices.get_mut("left").unwrap();
    motor.label = Some("Lift motor".into());
    wiring.suggest("left", motor);
    motor.label = Some("Renamed".into());
    motor.port = 11;
    wiring.suggest("left", motor);
    assert_eq!(wiring.devices["left"].name, "lift_motor");
}
