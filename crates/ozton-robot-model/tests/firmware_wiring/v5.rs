use std::process::Command;

use serde_json::json;

use super::*;

#[test]
#[ignore = "requires the V5 toolchain and Cargo build-std"]
fn v5_entrypoint_ownership() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .unwrap();
    let tmp = tempfile::tempdir().unwrap();
    let dir = tmp.path();
    fs::create_dir(dir.join("src")).unwrap();
    fs::write(
        dir.join("Cargo.toml"),
        format!(
            r#"[package]
name = "wiring-fixture"
version = "0.1.0"
edition = "2024"
[package.metadata.ozton]
game="override"
[workspace]
[dependencies]
ozton = {{ path = {:?} }}
"#,
            root.join("robot/ozton")
        ),
    )
    .unwrap();
    let check = |source: &str, body: &str, error: Option<&str>| {
        let (attribute, argument) = if source.is_empty() {
            ("#[ozton::main]".to_owned(), "hw: Hardware")
        } else {
            (format!("#[ozton::main({source:?})]"), "hw: Hardware")
        };
        fs::write(
            dir.join("src/main.rs"),
            format!(
                r#"use ozton::prelude::*;
#[allow(unused_imports)]
use ozton::vexide::{{math::Direction, prelude::Peripherals, smart::motor::{{Gearset, Motor}}}};
{attribute}
async fn main({argument}) -> InitResult<Runtime<()>> {{
    {body}
    Ok(Runtime::new(()))
}}"#
            ),
        )
        .unwrap();
        let result = Command::new(env!("CARGO"))
            .current_dir(root.join("robot"))
            .env("OZTON_APP_BUILD_TARGET", "thumbv7a-vex-v5")
            .args([
                "check",
                "--release",
                "--offline",
                "--target",
                "thumbv7a-vex-v5",
                "--manifest-path",
            ])
            .arg(dir.join("Cargo.toml"))
            .output()
            .unwrap();
        let stderr = String::from_utf8_lossy(&result.stderr);
        assert_eq!(result.status.success(), error.is_none(), "{stderr}");
        if let Some(error) = error {
            assert!(stderr.contains(error), "{stderr}");
        }
    };
    let application = r#"
        let scoring: HardwareScoring = hw.scoring;
        let lift: HardwareScoringLift = scoring.lift;
        let _: ozton::vexide::smart::motor::Motor = lift.motor;
        let _: ozton::vexide::adi::digital::AdiDigitalIn = lift.limit;
        let _: ozton::tracking::Mounted<ozton::vexide::smart::rotation::RotationSensor> = lift.sensor;
        let _ = (Hardware::ports(), Hardware::tracking_origin(), Hardware::footprint()?);
    "#;
    check("robot.yaml", "", Some("Use #[ozton::main]"));
    check("", "", Some("robot.ozton"));
    let mut bundle = nested_wiring_bundle();
    let file = dir.join("robot.ozton");
    let geometry = fs::read(bundle.meshes_path()).unwrap();
    bundle.document_path = file.clone();
    let save = |bundle: &RobotCadBundle| bundle.save_with_geometry(&geometry).unwrap();
    save(&bundle);
    check("", application, None);
    check(
        "",
        "let _a = hw.scoring.lift.motor; let _b = hw.scoring.lift.motor;",
        Some("E0382"),
    );
    check("", "let _radio = hw.peripherals.port_21;", Some("E0609"));
    let part = bundle.hardware.components.get_mut("motor-id").unwrap();
    part.label = Some("New label".into());
    part.smart_port = Some(15);
    save(&bundle);
    check("", application, None);
    let mut doc =
        ozton_robot::document::read(&root.join("examples/drivetrain-28002a/robot.ozton")).unwrap();
    let write = |doc: &serde_json::Value| {
        fs::write(
            &file,
            ozton_robot::document::encode(&geometry, doc.clone()).unwrap(),
        )
        .unwrap();
    };
    write(&doc);
    check(
        "",
        "let _drive: HardwareDrive = hw.drivetrain; let _ = (hw.controller,hw.display);",
        None,
    );
    check("", "let _ = hw.partner_controller;", Some("E0609"));
    doc["hardware"]["drivetrain"]["name"] = json!("base");
    write(&doc);
    check("", "let _drive: HardwareDrive = hw.base;", None);
    doc["hardware"]
        .as_object_mut()
        .unwrap()
        .remove("drivetrain");
    doc["hardware"].as_object_mut().unwrap().remove("wiring");
    write(&doc);
    check("", "let Hardware {} = hw;", None);
    for field in [
        "port_1",
        "port_16",
        "adi_a",
        "peripherals",
        "controller",
        "display",
        "drivetrain",
        "model",
        "ports",
    ] {
        check("", &format!("let _ = hw.{field};"), Some("E0609"));
    }
    let id = doc["hardware"]["components"]
        .as_object()
        .unwrap()
        .iter()
        .find(|(_, part)| part["smart_port"] == 1)
        .unwrap()
        .0
        .clone();
    doc["hardware"]["wiring"]["devices"][id] = json!({"name":"intake"});
    let devices = &mut doc["hardware"]["wiring"]["accessories"];
    *devices = json!({
        "optical":{"name":"color","kind":"optical","port":7},
        "vision":{"name":"vision","kind":"vision","port":8},
        "ai":{"name":"camera","kind":"ai_vision","port":9},
        "gps":{"name":"gps","kind":"gps","port":11,"offset_m":[0.0,0.0],"position_m":[0.0,0.0],"heading_deg":90.0},
        "magnet":{"name":"magnet","kind":"electromagnet","port":12},
        "link":{"name":"link","kind":"radio_link","port":13,"link_id":"fixture","manager":false},
        "serial":{"name":"uart","kind":"serial","port":14,"baud":115200},
        "partner":{"name":"partner","kind":"partner_controller"}
    });
    for (index, device) in [
        json!({"encoder":{"ticks":360}}),
        json!("range_finder"),
        json!("analog_in"),
        json!("digital_in"),
        json!({"digital_out":{"high":false}}),
        json!({"addressable_led":{"length":32}}),
        json!({"accelerometer":{"high":false}}),
        json!("gyroscope"),
        json!("light_sensor"),
        json!("line_tracker"),
        json!({"motor":{"slew":true}}),
        json!({"potentiometer":{"legacy":false}}),
        json!("pwm_out"),
        json!("servo"),
    ]
    .into_iter()
    .enumerate()
    {
        let slot = index + index.min(2);
        let expander = (slot >= 8).then_some(15);
        let name = format!("aux_{index}");
        devices[&name] =
            json!({"name":name,"kind":"adi","port":slot%8+1,"expander":expander,"device":device});
    }
    write(&doc);
    check(
        "",
        "let _: Motor = hw.intake; let _ = (hw.camera, hw.gps, hw.aux_0, hw.aux_13, hw.partner);",
        None,
    );
    check("", "let _ = hw.port_15;", Some("E0609"));
}
