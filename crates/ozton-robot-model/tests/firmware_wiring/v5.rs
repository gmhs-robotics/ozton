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
        let _: ozton::tracking::Mounted<ozton::vexide::smart::rotation::RotationSensor> = lift.sensor;
        let _ = (hw.peripherals.port_1, hw.peripherals.adi_h, hw.controller, hw.ports);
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
    let wiring = doc["hardware"]
        .as_object_mut()
        .unwrap()
        .remove("wiring")
        .unwrap();
    fs::write(
        &file,
        ozton_robot::document::encode(&geometry, doc.clone()).unwrap(),
    )
    .unwrap();
    check("", "let _ = (hw.model, hw.tracking, hw.velocity);", None);
    doc["hardware"]["drivetrain"] = json!({"mode":"manual"});
    fs::write(
        &file,
        ozton_robot::document::encode(&geometry, doc.clone()).unwrap(),
    )
    .unwrap();
    check("", "let _ = (hw.port_1, hw.port_10, hw.footprint);", None);
    doc["hardware"]["drivetrain"] = json!({"mode":"differential"});
    doc["hardware"]["wiring"] = wiring;
    fs::write(
        &file,
        ozton_robot::document::encode(&geometry, doc.clone()).unwrap(),
    )
    .unwrap();
    check("", "let _drive: HardwareDrive = hw.drivetrain;", None);
    check(
        "",
        "let _drive = hw.drivetrain; let _again = hw.peripherals.port_1;",
        Some("E0609"),
    );
}
