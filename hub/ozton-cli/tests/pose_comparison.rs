use std::{
    fs,
    io::Write,
    path::Path,
    process::{Command, Stdio},
    time::{Duration, SystemTime, UNIX_EPOCH},
};

use ozton_diagnostics::wire::{self, Value as Wire};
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
    write_pose(&left, "robot", 2_000, 1.0);
    write_pose(&right, "camera", 30_000, 0.25);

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

fn write_pose(path: &Path, source: &str, timestamp_ms: u64, x_m: f64) {
    let mut recording = fs::File::create(path).unwrap();
    recording.write_all(wire::FILE_HEADER).unwrap();
    let mut frame = Vec::new();
    if source == "camera" {
        wire::encode(
            &mut frame,
            "RECORDING_SOURCE",
            None,
            [
                ("source", Wire::Text("camera")),
                ("publisher", Wire::Text("field-camera")),
                ("clock", Wire::Text("unix_microseconds")),
            ],
        )
        .unwrap();
        recording.write_all(&frame).unwrap();
    }
    let mut fields = vec![
        ("source", Wire::Text(source)),
        ("x_m", Wire::Number(x_m)),
        ("y_m", Wire::Number(0.0)),
        ("heading_rad", Wire::Number(0.0)),
    ];
    if source == "camera" {
        fields.push(("tag_id", Wire::Unsigned(201)));
    } else {
        fields.push(("registered", Wire::Bool(true)));
        fields.push(("trusted", Wire::Bool(false)));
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
