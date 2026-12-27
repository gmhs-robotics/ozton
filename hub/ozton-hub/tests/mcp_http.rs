use serde_json::json;

mod support;

#[test]
fn negotiates_lists_tools_and_calls_over_http() {
    let mut client = support::Mcp::connect();
    let listed = client.request("tools/list", json!({}));
    let tools = listed["tools"].as_array().unwrap();
    assert!(tools.iter().any(|tool| tool["name"] == "inspect"));
    assert!(tools.iter().all(|tool| tool["name"] != "upload"));

    let called = client.request("tools/call", json!({"name":"workspace_state"}));
    assert_eq!(called["isError"], false);
    client.close();
}

#[test]
#[ignore = "compiles both firmware profiles with the V5 toolchain"]
fn build_starter() {
    let folder = tempfile::tempdir().unwrap();
    let root = folder.path().join("CI Robot");
    let sdk = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robot/ozton");
    let mut command = std::process::Command::new(env!("CARGO_BIN_EXE_ozton"));
    command
        .args([
            "--mcp",
            "--mcp-standalone",
            "true",
            "--mcp-read-only",
            "false",
        ])
        .env("OZTON_FIRMWARE_PATH", sdk);
    let mut client = support::Mcp::launch(&mut command);
    client.call("init", json!({"directory":root,"name":"CI Robot"}));
    client.close();
    for logging in [false, true] {
        ozton_analysis::deploy::build(&root, logging, |msg| eprintln!("{msg}")).unwrap();
    }
}

#[test]
fn saved_settings_and_explicit_overrides() {
    let folder = tempfile::tempdir().unwrap();
    let settings = folder.path().join("ozton-hub");
    std::fs::create_dir(&settings).unwrap();
    let path = settings.join("settings.json");
    let saved = r#"{"mcp":{"standalone":true,"read_only":true}}"#;
    std::fs::write(&path, saved).unwrap();
    let mut command = std::process::Command::new(env!("CARGO_BIN_EXE_ozton"));
    command.arg("--mcp").env("XDG_CONFIG_HOME", folder.path());
    let mut client = support::Mcp::launch(&mut command);
    let list = client.request("tools/list", json!({}));
    assert!(list["tools"]
        .as_array()
        .unwrap()
        .iter()
        .all(|t| t["annotations"]["readOnlyHint"] == true));
    let denied = client.request(
        "tools/call",
        json!({"name":"init","arguments":{"name":"test","directory":folder.path()}}),
    );
    assert_eq!(denied["isError"], true);
    assert_eq!(
        client.call("workspace_state", json!({}))["result"]["running"],
        false
    );
    client.close();
    command.args(["--mcp-read-only", "false"]);
    let mut client = support::Mcp::launch(&mut command);
    assert!(client.request("tools/list", json!({}))["tools"]
        .as_array()
        .unwrap()
        .iter()
        .any(|t| t["name"] == "init"));
    client.close();
    assert_eq!(std::fs::read_to_string(path).unwrap(), saved);
}

#[test]
fn second_launch_forwards_and_each_mcp_connection_needs_approval() {
    use std::{
        process::Command,
        time::{Duration, Instant},
    };

    use ozton_workspace::instance::{HubServer, HubSnapshot};
    if std::env::var_os("OZTON_INSTANCE_TEST").is_none() {
        let folder = tempfile::tempdir().unwrap();
        let status = Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "second_launch_forwards_and_each_mcp_connection_needs_approval",
            ])
            .env("OZTON_INSTANCE_TEST", "1")
            .env("OZTON_RUNTIME_DIR", folder.path())
            .status()
            .unwrap();
        assert!(status.success());
        return;
    }
    let folder = tempfile::tempdir().unwrap();
    let runtime = ozton_workspace::instance::runtime_dir();
    let mut server = HubServer::start(&[]).unwrap().unwrap();
    let recording = folder.path().join("sample.log");
    std::fs::write(&recording, []).unwrap();
    let mut command = Command::new(env!("CARGO_BIN_EXE_ozton"));
    command
        .env("OZTON_RUNTIME_DIR", &runtime)
        .env("XDG_CONFIG_HOME", folder.path());
    assert!(command
        .args(["--mcp-standalone", "true"])
        .arg(&recording)
        .status()
        .unwrap()
        .success());
    let mut forwarded = Vec::new();
    server.poll(|paths| forwarded.extend(paths));
    assert_eq!(forwarded, vec![recording]);

    let mut snapshot = HubSnapshot::default();
    snapshot.summary.project_dir = Some(folder.path().to_owned());
    snapshot.active_session = Some(std::sync::Arc::new(Default::default()));
    server.update(snapshot);
    for allow in [false, true] {
        let mut command = Command::new(env!("CARGO_BIN_EXE_ozton"));
        command
            .env("OZTON_RUNTIME_DIR", &runtime)
            .env("XDG_CONFIG_HOME", folder.path())
            .args(["--mcp", "--mcp-read-only", "true"]);
        let mut client = support::Mcp::launch(&mut command);
        let call = std::thread::spawn(move || {
            let response = client.request("tools/call", json!({"name":"workspace_state"}));
            (client, response)
        });
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            server.poll(|_| panic!("unexpected launch"));
            if let Some(agent) = server.agents.iter_mut().find(|a| a.pending()) {
                assert!(agent.name.contains("ozton-test"));
                assert!(agent.read_only);
                assert!(!call.is_finished());
                agent.decide(allow);
                break;
            }
            assert!(Instant::now() < deadline);
            std::thread::sleep(Duration::from_millis(5));
        }
        let (mut client, response) = call.join().unwrap();
        assert_eq!(response["isError"], !allow, "{response}");
        if allow {
            let state = client.call("workspace_state", json!({}));
            assert_eq!(state["result"]["project_dir"], json!(folder.path()));
            let inspection = client.call("inspect", json!({}));
            assert_eq!(inspection["result"]["source"], "hub_live_memory");
        }
        client.close();
    }
}

#[test]
fn one_http_host_supports_multiple_independent_clients() {
    let dir = tempfile::tempdir().unwrap();
    let mut command = std::process::Command::new(env!("CARGO_BIN_EXE_ozton"));
    command
        .arg("--mcp")
        .env("OZTON_RUNTIME_DIR", dir.path())
        .env("XDG_CONFIG_HOME", dir.path());
    let host = support::http::TestHost::start(&mut command).unwrap();
    let mut first = host.connect().unwrap();
    let mut second = host.connect().unwrap();
    assert!(matches!(
        ureq::get(&host.url).call(),
        Err(ureq::Error::StatusCode(401))
    ));
    let duplicate = std::process::Command::new(env!("CARGO_BIN_EXE_ozton"))
        .args(["--mcp", "--mcp-port", "0"])
        .env("OZTON_RUNTIME_DIR", dir.path())
        .output()
        .unwrap();
    assert!(!duplicate.status.success());
    assert!(String::from_utf8_lossy(&duplicate.stderr).contains("already running"));
    assert_eq!(
        first.call("workspace_state", json!({})).unwrap()["result"]["running"],
        false
    );
    drop(first);
    assert_eq!(
        second.call("workspace_state", json!({})).unwrap()["result"]["running"],
        false
    );
}
