//! Verify the real host build and SDK bridge with no Ozton dependency in the robot.
use std::{fs, path::Path, process::Command};

use serde_json::Value;

fn run(root: &Path, card: &Path, mode: &str, duration: &str) -> Value {
    let mut command = Command::new(env!("CARGO_BIN_EXE_ozton-cli"));
    command
        .arg("sim-run")
        .arg(root)
        .args(["default", "override_match", duration, "42"])
        .env("OZTON_SIM_MODE", mode)
        .env("OZTON_SIM_SD_DIRECTORY", card)
        .env_remove("OZTON_SIM_CONTROLLER_SCRIPT");
    if mode == "driver" {
        command.env("OZTON_SIM_CONTROLLER_SCRIPT", root.join("sticks.json"));
    }
    let out = command.output().unwrap();
    assert!(
        out.status.success(),
        "{} {}",
        String::from_utf8_lossy(&out.stderr),
        String::from_utf8_lossy(&out.stdout)
    );
    let json: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(json["result"]["completed"], true, "{json}");
    json["result"].clone()
}

#[test]
#[ignore = "compiles a separate vexide firmware project with the host toolchain"]
fn unmodified_firmware_and_native_ozton_telemetry() {
    let project = tempfile::tempdir().unwrap();
    let card = tempfile::tempdir().unwrap();
    let root = project.path();
    let repo = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .unwrap();
    let fixture = repo.join("examples/drivetrain-28002a");
    fs::create_dir_all(root.join("cad/robot.ozcad")).unwrap();
    for file in ["cad/robot.ozcad/bundle.json", "cad/robot.ozcad/meshes.glb"] {
        fs::copy(fixture.join(file), root.join(file)).unwrap();
    }
    fs::write(root.join("sticks.json"),r#"[{"at_s":0.1,"input":{"id":0,"connected":true,"left_x":0,"left_y":50,"right_x":16,"right_y":0,"buttons":0}}]"#).unwrap();
    fs::create_dir(root.join("src")).unwrap();
    let src = include_str!("fixtures/standalone.rs");
    let manifest = r#"[package]
name="standalone"
version="0.1.0"
edition="2024"

[workspace]

[profile.release]
opt-level = "s"

[dependencies]
vexide = { version = "=0.9.0-beta.1", features = ["full", "default-sdk"] }
vex-sdk = "0.29.0"
"#;
    fs::write(root.join("Cargo.toml"), manifest).unwrap();
    // A firmware project's size preference must not carry over to host simulation.
    fs::write(
        root.join("build.rs"),
        r#"fn main() {
    assert_eq!(std::env::var("PROFILE").unwrap(), "release");
    assert_eq!(std::env::var("OPT_LEVEL").unwrap(), "3");
}"#,
    )
    .unwrap();
    fs::write(root.join("src/main.rs"), src).unwrap();
    let auto = run(root, card.path(), "autonomous", "2");
    #[cfg(unix)]
    assert_eq!(fs::read(card.path().join("sd-test.txt")).unwrap(), b"robot");
    assert!(auto["final_true_pose"]["y_m"].as_f64().unwrap() > 0.1);
    assert_eq!(auto["route_completion_observed"], false);
    assert_eq!(auto["metrics"].get("max_loc_error_mm"), Some(&Value::Null));
    let driver = run(root, card.path(), "driver", "2");
    assert!(
        driver["final_true_pose"]["heading_deg"]
            .as_f64()
            .unwrap()
            .abs()
            > 1.
    );
    let short = run(root, card.path(), "driver", "0.125");
    assert_eq!(short["duration_s"], 0.125);
    assert!(!root.join("Cargo.lock").exists());

    let ozton = std::process::Command::new(env!("CARGO_BIN_EXE_ozton-cli"))
        .arg("sim-run")
        .arg(&fixture)
        .args(["default", "override_match", "15", "42"])
        .env("OZTON_SIM_MODE", "autonomous")
        .output()
        .unwrap();
    assert!(
        ozton.status.success(),
        "{}",
        String::from_utf8_lossy(&ozton.stderr)
    );
    let result: Value = serde_json::from_slice(&ozton.stdout).unwrap();
    assert_eq!(
        result["result"]["route_completion_observed"], true,
        "{result}"
    );
    let path = result["result"]["log_path"].as_str().unwrap();
    let log = ozton_analysis::log::read(Path::new(path)).unwrap();
    let streams = &log[0].streams;
    assert!(log[0].rows.iter().all(|row| !row.kind.starts_with("SIM_")));
    for id in [0, 1] {
        assert_eq!(
            log[0].stream_sources[&id],
            Some(ozton_log::Source::Simulation)
        );
    }
    for source in ["robot", "truth"] {
        assert!(
            streams.contains_key(&format!("ROBOT_POSE [source={source}]")),
            "{source}"
        );
    }
    assert!(log[0].rows.iter().any(|row| row.kind == "MOTOR"));
    assert!(log[0].rows.iter().any(|row| row.kind == "BATTERY"));
}
