//! Local stdio MCP adapter. Connects to the single running Ozton Hub instance
//! when available (zero re-parse, works on open logs and live USB captures) and
//! falls back cleanly to standalone CLI dispatch.
use serde_json::{json, Value};

mod call;
mod schema;
use call::call;
use schema::definitions;

use crate::commands::tools;
pub fn message(line: &str) -> Option<Value> {
    let v: Value = match serde_json::from_str(line) {
        Ok(v) => v,
        Err(_) => {
            crate::diagnostics::event("WARN", "invalid JSON-RPC request");
            return Some(json!({
                "jsonrpc": "2.0",
                "id": null,
                "error": {"code": -32700, "message": "Parse error"}
            }));
        }
    };
    let id = v.get("id")?.clone(); // Notifications have no response.
    let result = match v["method"].as_str() {
        Some("initialize") => {
            let requested = v["params"]["protocolVersion"]
                .as_str()
                .unwrap_or("2025-03-26");
            let version = if matches!(requested, "2024-11-05" | "2025-03-26" | "2025-06-18") {
                requested
            } else {
                "2025-06-18"
            };
            json!({
                "protocolVersion": version,
                "capabilities": {"tools": {}},
                "serverInfo": {"name": "ozton-hub", "version": env!("CARGO_PKG_VERSION")},
                "instructions": "Call workspace_state first to see the open project, recording, or live USB capture in the running Ozton Hub. Log analysis tools default to the currently open Hub log/session when 'log' is omitted."
            })
        }
        Some("ping") => json!({}),
        Some("tools/list") => json!({"tools": definitions()}),
        Some("tools/call") => {
            let params = &v["params"];
            let name = params["name"]
                .as_str()
                .filter(|name| tools().any(|(tool, _)| tool == *name))
                .unwrap_or("unknown-tool");
            match crate::diagnostics::operation(name, || call(params)) {
                Ok(r) => {
                    json!({"content": [{"type": "text", "text": r.to_string()}], "isError": false})
                }
                Err(e) => json!({"content": [{"type": "text", "text": e}], "isError": true}),
            }
        }
        _ => {
            crate::diagnostics::event("WARN", "unknown JSON-RPC method");
            return Some(json!({
                "jsonrpc": "2.0",
                "id": id,
                "error": {"code": -32601, "message": "Method not found"}
            }));
        }
    };
    Some(json!({"jsonrpc": "2.0", "id": id, "result": result}))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn workspace_state_accepts_omitted_arguments() {
        let response = message(
            r#"{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"workspace_state"}}"#,
        )
        .expect("expected json-rpc response");
        assert_eq!(response["id"], 1);
        assert_eq!(response["result"]["isError"], false);
    }

    #[test]
    fn tools_list_exposes_workspace_state_and_optional_log() {
        let response = message(r#"{"jsonrpc":"2.0","id":2,"method":"tools/list"}"#)
            .expect("expected tools/list response");
        let tools = response["result"]["tools"].as_array().expect("tools array");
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
            "jsonrpc": "2.0",
            "id": 5,
            "method": "tools/call",
            "params": {
                "name": "compare_poses",
                "arguments": {
                    "left_log": "robot.log", "left_session": 0, "left_source": "robot",
                    "right_log": "camera.log", "right_session": 0, "right_source": "camera",
                    "max_gap_s": 0.2, "right_origin_s": 1.25
                }
            }
        });
        let response = message(&request.to_string()).unwrap();
        assert_eq!(response["result"]["isError"], true);
        assert!(response["result"]["content"][0]["text"]
            .as_str()
            .unwrap()
            .contains("both elapsed origins"));
    }

    #[test]
    fn mcp_sim_fields_and_import_onshape_rejects_local_files() {
        let fields_resp = message(
            r#"{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"sim_fields"}}"#,
        )
        .expect("sim_fields response");
        assert_eq!(fields_resp["result"]["isError"], false);

        let req = json!({
            "jsonrpc": "2.0",
            "id": 4,
            "method": "tools/call",
            "params": {
                "name": "sim_import_onshape",
                "arguments": { "url": "/tmp/local.json", "directory": "/tmp/project" }
            }
        });
        let import_resp = message(&req.to_string()).expect("sim_import_onshape response");
        assert_eq!(import_resp["result"]["isError"], true);
    }
}
