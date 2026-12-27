use std::{
    fs,
    io::Write,
    path::Path,
    time::{Duration, SystemTime, UNIX_EPOCH},
};

use ozton_log::{self as wire, Value as Wire};
use serde_json::{json, Value};

mod support;

#[test]
fn mcp_compares_independently_captured_pose_logs() {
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

    let mut client = support::Mcp::connect();
    let mcp = client.request(
        "tools/call",
        json!({
            "name": "compare_poses",
            "arguments": {
                "left_log": left, "left_session": 0, "left_source": "robot",
                "right_log": right, "right_session": 0, "right_source": "camera:field-camera:201",
                "max_gap_s": 0.2, "left_origin_s": 0, "right_origin_s": 0
            }
        }),
    );
    let inspected = client.request(
        "tools/call",
        json!({
            "name": "inspect", "arguments": {"log": left}
        }),
    );
    assert_eq!(inspected["isError"], false);
    let inspected: Value =
        serde_json::from_str(inspected["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(inspected["result"]["path"], json!(left));
    client.close();
    fs::remove_dir_all(directory).unwrap();
    assert_eq!(mcp["isError"], false);
    let mcp: Value = serde_json::from_str(mcp["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(mcp["result"]["coverage"]["exact"], 1);
    assert_eq!(mcp["result"]["residuals"]["translation_m"]["rms"], 0.75);
    assert_eq!(
        mcp["result"]["residuals"]["peaks"]["translation_m"],
        json!({
            "left_time_s": 0.0,
            "right_time_s": 0.0,
            "left_untrusted": true,
            "right_untrusted": false,
            "right_interpolated": false
        })
    );
    assert_eq!(
        mcp["result"]["right"]["clock"]["clock"],
        "unix_microseconds"
    );
    assert_eq!(
        mcp["result"]["right"]["identity"]["publisher"],
        "field-camera"
    );
    assert_eq!(mcp["result"]["right"]["identity"]["tag_id"], 201);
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
    let mut fields = Vec::new();
    let method = if source == "camera" {
        fields.push(("tag_id", Wire::Unsigned(201)));
        wire::PoseMethod::Observed
    } else {
        fields.push(("registered", Wire::Bool(true)));
        fields.push(("trusted", Wire::Bool(trusted)));
        wire::PoseMethod::Estimated
    };
    wire::RobotPose::new(method, [x_m, 0.0, 0.0])
        .encode(&mut frame, Duration::from_millis(timestamp_ms), fields)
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
    let mut client = support::Mcp::connect();
    let timeline = client.call(
        "session",
        json!({"manifest":manifest,"start_us":-50,"end_us":50}),
    );
    let rows = timeline["result"]["rows"].as_array().unwrap();
    assert_eq!(rows.len(), 2);
    assert_eq!(rows[0]["session_us"], -50);
    assert_eq!(rows[1]["session_us"], -50);
    assert_eq!(rows[0]["record"]["timestamp_us"], 2_000_000);
    assert_eq!(rows[1]["record"]["timestamp_us"], 30_000_000);

    let mut inputs = json!({"manifest":manifest,"left_input":"brain","left_source":"robot","right_input":"reference","right_source":"camera","max_gap_s":0.2});
    let compare = client.call("session_compare", inputs.clone());
    assert_eq!(compare["result"]["residuals"]["translation_m"]["rms"], 0.75);
    let original = fs::read(&brain).unwrap();
    let output = directory.join("fused.log");
    let options = json!({"left_variance":[1,1,1],"right_variance":[1,1,1],"left_weight":0.5,"offset":0,"limit":10});
    inputs["options"] = options;
    inputs["output_log"] = json!(output);
    client.call("session_fuse", inputs);
    client.close();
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
