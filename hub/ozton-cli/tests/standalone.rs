//! Verify the real host build and SDK bridge with no Ozton dependency in the robot.
use std::{fs, path::Path, process::Command};

use serde_json::Value;

fn run(root: &Path, mode: &str) -> Value {
    let mut command = Command::new(env!("CARGO_BIN_EXE_ozton-cli"));
    command
        .arg("sim-run")
        .arg(root)
        .args(["default", "empty", "2", "42"])
        .env("OZTON_SIM_MODE", mode)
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
fn unmodified_firmware_and_optional_observations() {
    let project = tempfile::tempdir().unwrap();
    let root = project.path();
    let repo = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .unwrap();
    let fixture = repo.join("examples/drivetrain-28002a");
    fs::create_dir_all(root.join("cad/robot.ozcad")).unwrap();
    for file in [
        "robot.yaml",
        "cad/robot.ozcad/bundle.json",
        "cad/robot.ozcad/constraints.json",
        "cad/robot.ozcad/overrides.json",
        "cad/robot.ozcad/meshes.glb",
    ] {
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

[dependencies]
vexide = { version = "=0.9.0-beta.1", features = ["full", "default-sdk"] }
"#;
    fs::write(root.join("Cargo.toml"), manifest).unwrap();
    fs::write(root.join("src/main.rs"), src).unwrap();
    let auto = run(root, "autonomous");
    assert!(auto["final_true_pose"]["y_m"].as_f64().unwrap() > 0.1);
    assert_eq!(auto["route_completion_observed"], false);
    assert_eq!(auto["metrics"].get("max_loc_error_mm"), Some(&Value::Null));
    let driver = run(root, "driver");
    assert!(
        driver["final_true_pose"]["heading_deg"]
            .as_f64()
            .unwrap()
            .abs()
            > 1.
    );
    assert!(!root.join("Cargo.lock").exists());

    // Add observations while leaving the same controller, drivetrain and firmware loop intact.
    let library = repo.join("robot/v5-sim");
    fs::write(
        root.join("Cargo.toml"),
        format!("{manifest}v5-sim = {{ path = {library:?} }}\n"),
    )
    .unwrap();
    let integrated = src
        .replace(
            "self.drive(0.45, 0.);",
            r#"
        v5_sim::expect_route();
        v5_sim::path_sample(1,0,v5_sim::Pose::default());
        v5_sim::path_sample(1,1,v5_sim::Pose{y_m:0.5,..Default::default()});
        self.drive(0.45, 0.);"#,
        )
        .replace(
            "sleep(Duration::from_millis(650)).await;",
            r#"
        sleep(Duration::from_millis(650)).await;
        v5_sim::report_pose(v5_sim::Pose::default());
        v5_sim::route_completed();"#,
        );
    // Compare identical time horizons. Explicit completion shortens the coasting interval.
    let reporting = integrated
        .replace("v5_sim::expect_route();", "")
        .replace("v5_sim::route_completed();", "");
    fs::write(root.join("src/main.rs"), reporting).unwrap();
    let full = run(root, "autonomous");
    assert_eq!(auto["final_true_pose"], full["final_true_pose"]);
    assert!(full["metrics"]["max_loc_error_mm"].as_f64().unwrap() > 1.);
    fs::write(root.join("src/main.rs"), integrated).unwrap();
    let observed = run(root, "autonomous");
    assert_eq!(observed["route_completion_observed"], true);
    assert!(observed["metrics"]["max_loc_error_mm"].as_f64().unwrap() > 1.);
    assert!(observed["duration_s"].as_f64().unwrap() < 2.);
    assert!(observed.to_string().contains("PATH_SAMPLE"));
}
