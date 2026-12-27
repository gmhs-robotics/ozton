use serde_json::json;

mod support;

#[test]
fn negotiates_lists_tools_and_calls_over_stdio() {
    let mut client = support::Mcp::connect();
    let listed = client.request("tools/list", json!({}));
    let tools = listed["tools"].as_array().unwrap();
    assert!(tools.iter().any(|tool| tool["name"] == "inspect"));
    assert!(tools.iter().all(|tool| tool["name"] != "upload"));

    let called = client.request("tools/call", json!({"name":"workspace_state"}));
    assert_eq!(called["isError"], false);
    client.close();
}
