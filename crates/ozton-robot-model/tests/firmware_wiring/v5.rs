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
    fs::create_dir(dir.join("test.ozcad")).unwrap();
    fs::write(
        dir.join("Cargo.toml"),
        format!(
            r#"[package]
name = "wiring-fixture"
version = "0.1.0"
edition = "2024"
[workspace]
[dependencies]
ozton = {{ path = {:?} }}
"#,
            root.join("robot/ozton")
        ),
    )
    .unwrap();
    let check = |source: &str, body: &str, error: Option<&str>| {
        fs::write(
            dir.join("src/main.rs"),
            format!(
                r#"use ozton::prelude::*;
#[ozton::main("{source}")]
async fn main(hw: Hardware) -> InitResult<Runtime<()>> {{
    {body}
    Ok(Runtime::new(()))
}}"#
            ),
        )
        .unwrap();
        let result = Command::new(env!("CARGO"))
            .current_dir(root.join("robot"))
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
        let _: ozton::tracking::Mounted<ozton::vexide::smart::rotation::RotationSensor> = lift.sensor;
        let _ = (hw.peripherals.port_1, hw.peripherals.adi_h, hw.controller, hw.ports);
    "#;
    fs::write(dir.join("robot.yaml"), ROBOT).unwrap();
    check("robot.yaml", application, None);
    check(
        "robot.yaml",
        "let _a = hw.scoring.lift.motor; let _b = hw.scoring.lift.motor;",
        Some("E0382"),
    );
    check(
        "robot.yaml",
        "let _radio = hw.peripherals.port_21;",
        Some("E0609"),
    );
    let legacy_yaml = ROBOT
        .split_once("wiring:")
        .unwrap()
        .0
        .replace("motor-id", "lift_motor")
        .replace("sensor-id", "lift_sensor");
    fs::write(dir.join("robot.yaml"), legacy_yaml).unwrap();
    check(
        "robot.yaml",
        "let _ = (hw.lift_motor, hw.lift_sensor, hw.footprint);",
        None,
    );
    let mut bundle = example();
    bundle.hardware = Default::default();
    bundle
        .import_legacy_hardware(Robot::parse(ROBOT).unwrap(), Default::default())
        .unwrap();
    let file = dir.join("test.ozcad/bundle.json");
    let save = |bundle: &RobotCadBundle| {
        fs::write(
            &file,
            serde_json::to_vec(&json!({
                "name":"fixture","schema_version":2,"hardware": bundle.hardware
            }))
            .unwrap(),
        )
        .unwrap()
    };
    save(&bundle);
    check("test.ozcad", application, None);
    let part = bundle
        .hardware
        .components
        .get_mut("surveyed:motor-id")
        .unwrap();
    part.label = Some("New label".into());
    part.smart_port = Some(15);
    save(&bundle);
    check("test.ozcad", application, None);
    let mut doc: serde_json::Value = serde_json::from_slice(
        &fs::read(root.join("examples/drivetrain-28002a/cad/robot.ozcad/bundle.json")).unwrap(),
    )
    .unwrap();
    let wiring = doc["hardware"]
        .as_object_mut()
        .unwrap()
        .remove("wiring")
        .unwrap();
    fs::write(&file, serde_json::to_vec(&doc).unwrap()).unwrap();
    check(
        "test.ozcad",
        "let _ = (hw.model, hw.tracking, hw.velocity);",
        None,
    );
    doc["hardware"]["drivetrain"] = json!({"mode":"manual"});
    fs::write(&file, serde_json::to_vec(&doc).unwrap()).unwrap();
    check(
        "test.ozcad",
        "let _ = (hw.port_1, hw.port_10, hw.footprint);",
        None,
    );
    doc["hardware"]["drivetrain"] = json!({"mode":"differential"});
    doc["hardware"]["wiring"] = wiring;
    fs::write(&file, serde_json::to_vec(&doc).unwrap()).unwrap();
    check(
        "test.ozcad",
        "let _drive: HardwareDrive = hw.drivetrain;",
        None,
    );
    check(
        "test.ozcad",
        "let _drive = hw.drivetrain; let _again = hw.peripherals.port_1;",
        Some("E0609"),
    );
}
