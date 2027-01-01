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
    hardware["wiring"]["devices"][id] = serde_json::json!({"name":"left_rear","group":"s"});
    let Err(error) = FirmwareHardware::preview(doc, Default::default()) else {
        panic!("duplicate drive claim")
    };
    let message = error.to_string();
    for part in ["port 1", "drivetrain.model", "scoring.left_rear"] {
        assert!(message.contains(part), "{message}");
    }
}

#[test]
fn only_explicit_devices_are_exposed() {
    let mut robot = valid();
    robot.wiring = None;
    assert_eq!(
        robot.hardware(None).unwrap().ports[&1].owner,
        Owner::Unassigned
    );
    let mut wiring = Wiring::default();
    let motor = robot.devices.get_mut("left").unwrap();
    motor.label = Some("Lift motor".into());
    wiring.add_device("left", motor);
    motor.label = Some("Renamed".into());
    motor.port = 11;
    wiring.add_device("left", motor);
    assert_eq!(wiring.devices["left"].name, "lift_motor");
}

#[test]
fn accessories_share_only_the_expander_not_its_ports() {
    use serde_json::json;
    let mut robot = valid();
    let wiring = robot.wiring.as_mut().unwrap();
    wiring.accessories = serde_json::from_value(json!({
        "driver":{"name":"controller","kind":"primary_controller"},
        "switch":{"name":"limit","kind":"adi","port":1,"device":"digital_in"},
        "lift":{"name":"lift","kind":"adi","port":1,"expander":7,"device":{"encoder":{"ticks":360}}},
        "flag":{"name":"flag","kind":"adi","port":3,"expander":7,"device":"servo"}
    })).unwrap();
    robot.validate().unwrap();
    for conflict in [
        json!({"kind":"optical","port":1}),
        json!({"kind":"vision","port":7}),
        json!({"kind":"primary_controller"}),
        json!({"kind":"adi","port":2,"expander":7,"device":"digital_in"}),
        json!({"kind":"adi","port":2,"device":"range_finder"}),
        json!({"kind":"adi","port":5,"device":{"addressable_led":{"length":65}}}),
        json!({"kind":"adi","port":3,"device":{"encoder":{"ticks":0}}}),
        json!({"kind":"adi","port":3,"expander":22,"device":"servo"}),
        json!({"kind":"radio_link","port":11,"manager":true,"link_id":"bad\0id"}),
        json!({"kind":"serial","port":12,"baud":0}),
        json!({"kind":"gps","port":12,"offset_m":[0.,0.],"position_m":[0.,0.],"heading_deg":361.}),
    ] {
        let mut conflict = conflict;
        conflict["name"] = json!("other");
        let accessory = serde_json::from_value(conflict.clone()).unwrap();
        robot
            .wiring
            .as_mut()
            .unwrap()
            .accessories
            .insert("test".into(), accessory);
        assert!(robot.validate().is_err(), "{conflict}");
    }
}

#[test]
fn physical_ports_and_devices_are_independent() {
    use serde_json::json;
    let mut robot = valid();
    robot.wiring = Some(
        serde_json::from_value(json!({"accessories":{
            "drive":{"name":"base","kind":"display"}
        }}))
        .unwrap(),
    );
    assert!(
        robot
            .hardware(None)
            .unwrap()
            .ports
            .values()
            .all(|claim| claim.owner == Owner::Unassigned)
    );
    let wiring = robot.wiring.as_mut().unwrap();
    wiring.devices.insert(
        "right".into(),
        Field {
            name: "base".into(),
            group: None,
        },
    );
    assert!(
        robot
            .validate()
            .unwrap_err()
            .to_string()
            .contains("duplicate field")
    );
    assert!(serde_json::from_value::<crate::assembly::DriveSetup>(json!({"mode":"auto"})).is_err());
}
