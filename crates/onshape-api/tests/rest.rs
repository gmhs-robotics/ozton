use std::{
    io::{BufRead, BufReader, Read, Write},
    net::TcpListener,
    thread,
};

use onshape_api::{OnshapeClient, OnshapeConfig, Operation, sign_request};
use serde_json::json;

#[test]
fn signed_post_delete_and_conditional_download() {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let cfg = OnshapeConfig {
        access_key: "fixture-key".into(),
        secret_key: "fixture-secret".into(),
        base_url: format!("http://{}", listener.local_addr().unwrap()),
        cache_dir: None,
    };
    let verifier = cfg.clone();
    let server = thread::spawn(move || {
        for (method, target, status, response) in [
            (
                "POST",
                "/api/v17/documents",
                "201 Created",
                r#"{"id":"created"}"#,
            ),
            ("DELETE", "/api/v17/documents/created", "204 No Content", ""),
            (
                "GET",
                "/api/v17/blobelements/d/doc/w/ws/e/element",
                "304 Not Modified",
                "",
            ),
        ] {
            let (stream, _) = listener.accept().unwrap();
            let mut stream = BufReader::new(stream);
            let mut line = String::new();
            stream.read_line(&mut line).unwrap();
            assert_eq!(line.trim_end(), format!("{method} {target} HTTP/1.1"));
            let mut headers = std::collections::BTreeMap::new();
            loop {
                line.clear();
                stream.read_line(&mut line).unwrap();
                if line.trim_end().is_empty() {
                    break;
                }
                let (name, value) = line.trim_end().split_once(':').unwrap();
                headers.insert(name.to_ascii_lowercase(), value.trim().to_owned());
            }
            assert_eq!(
                headers["authorization"],
                sign_request(
                    &verifier,
                    method,
                    &headers["on-nonce"],
                    &headers["date"],
                    &headers["content-type"],
                    target,
                    "",
                )
            );
            if method == "POST" {
                let mut body = vec![0; headers["content-length"].parse().unwrap()];
                stream.read_exact(&mut body).unwrap();
                assert_eq!(body, br#"{"name":"fixture"}"#);
            }
            if method == "GET" {
                assert_eq!(headers["if-none-match"], "\"etag-value\"");
            }
            write!(
                stream.get_mut(),
                "HTTP/1.1 {status}\r\nConnection: close\r\nContent-Length: {}\r\n\r\n{response}",
                response.len()
            )
            .unwrap();
        }
    });

    let client = OnshapeClient::new(&cfg);
    let created: serde_json::Value = Operation::CreateDocument
        .request()
        .json(&json!({"name":"fixture"}))
        .unwrap()
        .send(&client)
        .unwrap()
        .json()
        .unwrap();
    let deleted = Operation::DeleteDocument
        .request()
        .path("did", created["id"].as_str().unwrap())
        .send(&client)
        .unwrap()
        .into_success()
        .unwrap();
    assert_eq!(deleted.status, 204);
    assert!(deleted.body.is_empty());
    let cached = Operation::DownloadFileWorkspace
        .request()
        .path("did", "doc")
        .path("wid", "ws")
        .path("eid", "element")
        .header("If-None-Match", "\"etag-value\"")
        .unwrap()
        .send(&client)
        .unwrap();
    assert_eq!(cached.status, 304);
    server.join().unwrap();
}
