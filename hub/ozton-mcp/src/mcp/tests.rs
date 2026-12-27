use serde_json::{json, Value};

use super::*;

fn result(params: Value) -> Value {
    let request = serde_json::from_value(params).expect("valid tools/call request");
    serde_json::to_value(invoke(
        request,
        Settings {
            standalone: true,
            ..Settings::default()
        },
        "test",
        &mut Backend::new(false),
    ))
    .expect("serializable result")
}

#[test]
fn workspace_state_accepts_omitted_arguments() {
    assert_eq!(result(json!({"name":"workspace_state"}))["isError"], false);
}

#[test]
fn tools_list_exposes_workspace_state_and_optional_log() {
    let definitions =
        serde_json::to_value(definitions(Settings::default())).expect("serializable definitions");
    let tools = definitions.as_array().expect("tools array");
    assert!(tools.iter().any(|t| t["name"] == "workspace_state"));
    assert!(tools.iter().any(|t| t["name"] == "sim_run"));
    assert!(tools.iter().any(|t| t["name"] == "sim_batch"));
    assert!(tools.iter().any(|t| t["name"] == "sim_import_onshape"));
    assert!(tools.iter().any(|t| t["name"] == "sim_fields"));
    let comparison = tools.iter().find(|t| t["name"] == "compare_poses").unwrap();
    assert_eq!(comparison["annotations"]["readOnlyHint"], true);
    assert_eq!(
        comparison["inputSchema"]["properties"]["max_gap_s"]["type"],
        "number"
    );
    let inspect = tools
        .iter()
        .find(|t| t["name"] == "inspect")
        .expect("inspect tool");
    assert!(inspect["inputSchema"]["required"]
        .as_array()
        .expect("required array")
        .is_empty());
}

#[test]
fn pose_comparison_requires_both_elapsed_origins() {
    let request = json!({
            "name": "compare_poses",
            "arguments": {
                "left_log": "robot.log", "left_session": 0, "left_source": "robot",
                "right_log": "camera.log", "right_session": 0, "right_source": "camera",
                "max_gap_s": 0.2, "right_origin_s": 1.25
            }
    });
    let response = result(request);
    assert_eq!(response["isError"], true);
    assert!(response["content"][0]["text"]
        .as_str()
        .unwrap()
        .contains("both elapsed origins"));
}

#[test]
fn mcp_sim_fields_and_import_onshape_rejects_local_files() {
    assert_eq!(result(json!({"name":"sim_fields"}))["isError"], false);
    let response = result(json!({
        "name": "sim_import_onshape",
        "arguments": { "url": "/tmp/local.json", "directory": "/tmp/project" }
    }));
    assert_eq!(response["isError"], true);
}
