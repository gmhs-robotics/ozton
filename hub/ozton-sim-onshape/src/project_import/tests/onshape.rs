use std::{
    io::{BufRead, BufReader, Write},
    net::TcpListener,
    thread::{self, JoinHandle},
    time::Duration,
};

use super::{
    ImportError, OnshapeConfig, OnshapeRef, PreparedImport, SimRobotSpec, SpecSource, mesh_glb,
    synthetic_onshape_fixture,
};

const ASSEMBLY_QUERY: &str =
    "includeMateFeatures=true&includeMateConnectors=true&includeNonSolids=true";

#[test]
fn workspace_import_fetches_and_saves_one_revision_per_run() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("sim_robot.json");
    let (mut config, server) = serve(vec![
        workspace("first"),
        response("/m/first/e/assembly/massproperties", b"{}".to_vec()),
        response("/m/first/e/assembly/gltf", mesh_glb("pivot_arm")),
        workspace("second"),
        (
            "/m/second/e/assembly/massproperties".into(),
            "503 Service Unavailable",
            Vec::new(),
        ),
        response("/m/second/e/assembly/gltf", mesh_glb("lift_rail")),
    ]);
    config.cache_dir = Some(dir.path().join("cache"));
    let reference = workspace_ref();
    let mut models = Vec::new();
    for revision in ["first", "second"] {
        let result = PreparedImport::from_onshape(&config, &reference, Some(&path))
            .unwrap()
            .save()
            .unwrap();
        assert_eq!(
            SimRobotSpec::read(&path).unwrap().source,
            SpecSource::Onshape {
                document_id: "robot".into(),
                element_id: "assembly".into(),
                wvm_type: "m".into(),
                wvm_id: revision.into(),
            }
        );
        assert_eq!(
            result
                .report
                .warnings
                .iter()
                .any(|warning| warning.contains("HTTP 503")),
            revision == "second"
        );
        models.push(result.spec.cad.unwrap().glb_path);
    }
    assert_ne!(models[0], models[1]);
    server.join().unwrap();
}

#[test]
fn workspace_import_requires_a_reported_revision() {
    let (config, server) = serve(vec![workspace("")]);
    let result = PreparedImport::from_onshape(&config, &workspace_ref(), None);
    assert!(
        matches!(result, Err(ImportError::Api(message)) if message.contains("document microversion"))
    );
    server.join().unwrap();
}

fn workspace_ref() -> OnshapeRef {
    OnshapeRef::parse_url("https://cad.onshape.com/documents/robot/w/edit/e/assembly").unwrap()
}

type Response = (String, &'static str, Vec<u8>);

fn workspace(revision: &str) -> Response {
    let mut document = synthetic_onshape_fixture();
    document.root_assembly.document_microversion = revision.into();
    response(
        &format!("/w/edit/e/assembly?{ASSEMBLY_QUERY}"),
        serde_json::to_vec(&document).unwrap(),
    )
}

fn response(path: &str, bytes: Vec<u8>) -> Response {
    (path.into(), "200 OK", bytes)
}

fn serve(responses: Vec<Response>) -> (OnshapeConfig, JoinHandle<()>) {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let config = OnshapeConfig {
        base_url: format!("http://{}", listener.local_addr().unwrap()),
        ..OnshapeConfig::default()
    };
    let server = thread::spawn(move || {
        for (path, status, bytes) in responses {
            let (mut socket, _) = listener.accept().unwrap();
            socket
                .set_read_timeout(Some(Duration::from_secs(3)))
                .unwrap();
            let mut input = BufReader::new(&socket);
            let mut line = String::new();
            input.read_line(&mut line).unwrap();
            assert_eq!(
                line.trim_end(),
                format!("GET /api/v10/assemblies/d/robot{path} HTTP/1.1")
            );
            loop {
                line.clear();
                if input.read_line(&mut line).unwrap() == 0 || line == "\r\n" {
                    break;
                }
            }
            write!(
                socket,
                "HTTP/1.1 {status}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                bytes.len()
            )
            .unwrap();
            socket.write_all(&bytes).unwrap();
        }
    });
    (config, server)
}
