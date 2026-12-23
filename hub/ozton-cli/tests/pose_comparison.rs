use std::{
    fs,
    io::Write,
    path::Path,
    process::{Command, Stdio},
    time::{Duration, SystemTime, UNIX_EPOCH},
};

use ozton_log::{self as wire, Value as Wire};
use serde_json::{Value, json};

#[test]
fn cli_and_mcp_compare_independently_captured_pose_logs() {
    let nonce = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let directory = std::env::temp_dir().join(format!("ozton-pose-comparison-{nonce}"));
    fs::create_dir(&directory).unwrap();
    let left = directory.join("robot.log");
    let right = directory.join("camera.log");
    write_pose(&left, "robot", 2_000, 1.0, false);
    write_pose(&right, "camera", 30_000, 0.25, true);

    let cli = Command::new(env!("CARGO_BIN_EXE_ozton-cli"))
        .arg("compare-poses")
        .arg(&left)
        .args(["0", "robot"])
        .arg(&right)
        .args(["0", "camera:field-camera:201", "0.2", "0", "0"])
        .output()
        .unwrap();
    let mut mcp = Command::new(env!("CARGO_BIN_EXE_ozton-cli"))
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let request = json!({
        "jsonrpc": "2.0",
        "id": 1,
        "method": "tools/call",
        "params": {
            "name": "compare_poses",
            "arguments": {
                "left_log": left, "left_session": 0, "left_source": "robot",
                "right_log": right, "right_session": 0, "right_source": "camera:field-camera:201",
                "max_gap_s": 0.2, "left_origin_s": 0, "right_origin_s": 0
            }
        }
    });
    writeln!(mcp.stdin.take().unwrap(), "{request}").unwrap();
    let mcp = mcp.wait_with_output().unwrap();
    fs::remove_dir_all(directory).unwrap();

    assert!(
        cli.status.success(),
        "{}",
        String::from_utf8_lossy(&cli.stderr)
    );
    let cli: Value = serde_json::from_slice(&cli.stdout).unwrap();
    assert_eq!(cli["result"]["coverage"]["exact"], 1);
    assert_eq!(cli["result"]["residuals"]["translation_m"]["rms"], 0.75);
    assert_eq!(
        cli["result"]["residuals"]["peaks"]["translation_m"],
        json!({
            "left_time_s": 0.0,
            "right_time_s": 0.0,
            "left_untrusted": true,
            "right_untrusted": false,
            "right_interpolated": false
        })
    );
    assert_eq!(
        cli["result"]["right"]["clock"]["clock"],
        "unix_microseconds"
    );
    assert_eq!(
        cli["result"]["right"]["identity"]["publisher"],
        "field-camera"
    );
    assert_eq!(cli["result"]["right"]["identity"]["tag_id"], 201);

    assert!(mcp.status.success());
    let mcp: Value = serde_json::from_slice(&mcp.stdout).unwrap();
    assert_eq!(mcp["result"]["isError"], false);
    let mcp: Value =
        serde_json::from_str(mcp["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(mcp, cli);
}

fn write_pose(path: &Path, source: &str, timestamp_ms: u64, x_m: f64, trusted: bool) {
    let mut recording = fs::File::create(path).unwrap();
    recording.write_all(wire::FILE_HEADER).unwrap();
    let mut frame = Vec::new();
    let category = if source == "camera" {
        wire::Source::ExternalObservation
    } else {
        wire::Source::PhysicalHardware
    };
    category.encode(&mut frame, 0).unwrap();
    recording.write_all(&frame).unwrap();
    if source == "camera" {
        wire::encode(
            &mut frame,
            "STREAM_CONTEXT",
            None,
            [
                ("publisher", Wire::Text("field-camera")),
                ("clock", Wire::Text("unix_microseconds")),
            ],
        )
        .unwrap();
        recording.write_all(&frame).unwrap();
    }
    let mut fields = vec![
        (
            "method",
            Wire::Text(if source == "camera" {
                "observed"
            } else {
                "estimated"
            }),
        ),
        ("x_m", Wire::Number(x_m)),
        ("y_m", Wire::Number(0.0)),
        ("heading_rad", Wire::Number(0.0)),
    ];
    if source == "camera" {
        fields.push(("tag_id", Wire::Unsigned(201)));
    } else {
        fields.push(("registered", Wire::Bool(true)));
        fields.push(("trusted", Wire::Bool(trusted)));
    }
    wire::encode(
        &mut frame,
        "ROBOT_POSE",
        Some(Duration::from_millis(timestamp_ms)),
        fields,
    )
    .unwrap();
    recording.write_all(&frame).unwrap();
}

#[test]
fn session_commands_align_original_timestamps_and_store_fusion_lineage() {
    let nonce = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let directory = std::env::temp_dir().join(format!("ozton-pose-session-{nonce}"));
    fs::create_dir(&directory).unwrap();
    let brain = directory.join("brain.log");
    let reference = directory.join("reference.log");
    write_pose(&brain, "robot", 2_000, 1.0, true);
    write_pose(&reference, "camera", 30_000, 0.25, true);
    let manifest = directory.join("session.json");
    let anchor = json!({"first":{"elapsed_us":0,"session_us":-50}});
    fs::write(
        &manifest,
        json!({"inputs":{
            "brain":{"path":"brain.log","clock":anchor},
            "reference":{"path":"reference.log","clock":anchor}
        }})
        .to_string(),
    )
    .unwrap();
    let manifest = manifest.to_str().unwrap();
    let timeline = run_cli(&["session", manifest, "-50", "50"]);
    let rows = timeline["result"]["rows"].as_array().unwrap();
    assert_eq!(rows.len(), 2);
    assert_eq!(rows[0]["session_us"], -50);
    assert_eq!(rows[1]["session_us"], -50);
    assert_eq!(rows[0]["record"]["timestamp_us"], 2_000_000);
    assert_eq!(rows[1]["record"]["timestamp_us"], 30_000_000);

    let compare = run_cli(&[
        "session-compare",
        manifest,
        "brain",
        "robot",
        "reference",
        "camera",
        "0.2",
    ]);
    assert_eq!(compare["result"]["residuals"]["translation_m"]["rms"], 0.75);
    let mut mcp = Command::new(env!("CARGO_BIN_EXE_ozton-cli"))
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let request = json!({
        "jsonrpc":"2.0", "id":1, "method":"tools/call",
        "params":{"name":"session","arguments":{"manifest":manifest,"start_us":-50,"end_us":50}}
    });
    writeln!(mcp.stdin.take().unwrap(), "{request}").unwrap();
    let response: Value = serde_json::from_slice(&mcp.wait_with_output().unwrap().stdout).unwrap();
    let mcp_timeline: Value =
        serde_json::from_str(response["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(mcp_timeline, timeline);

    let original = fs::read(&brain).unwrap();
    let output = directory.join("fused.log");
    let options = json!({"left_variance":[1,1,1],"right_variance":[1,1,1],"left_weight":0.5,"offset":0,"limit":10});
    run_cli(&[
        "session-fuse",
        manifest,
        "brain",
        "robot",
        "reference",
        "camera",
        "0.2",
        &options.to_string(),
        output.to_str().unwrap(),
    ]);
    let fused = ozton_analysis::log::read(&output).unwrap();
    let rows = &fused[0].rows;
    assert!(rows.iter().any(|row| row.pose_role() == Some("fusion")));
    let categories: Vec<_> = rows
        .iter()
        .filter(|row| row.kind == "FUSION_INPUT")
        .map(|row| row.text("input_category"))
        .collect();
    assert_eq!(categories, ["physical_hardware", "external_observation"]);
    assert_eq!(fs::read(brain).unwrap(), original);
    fs::remove_dir_all(directory).unwrap();
}

fn run_cli(args: &[&str]) -> Value {
    let output = Command::new(env!("CARGO_BIN_EXE_ozton-cli"))
        .args(args)
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    serde_json::from_slice(&output.stdout).unwrap()
}
