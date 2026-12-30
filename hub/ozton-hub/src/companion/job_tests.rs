//! Opt-in end-to-end check with a trusted host-buildable project and GPU.
use std::{
    io::{Read, Write},
    net::TcpStream,
};

use ozton_workspace::instance::{Connection, HubServer};
use serde_json::{json, Value};

use super::*;

fn request(listener: &Listener, path: &str, body: &str) -> Vec<u8> {
    let mut stream = TcpStream::connect(listener.address).unwrap();
    stream
        .set_read_timeout(Some(Duration::from_secs(10)))
        .unwrap();
    let method = if body.is_empty() { "GET" } else { "POST" };
    write!(stream,"{method} /v1/{path} HTTP/1.1\r\nHost: localhost\r\nAuthorization: Bearer {}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",listener.token,body.len()).unwrap();
    let mut response = Vec::new();
    stream.read_to_end(&mut response).unwrap();
    response
}

#[test]
#[ignore = "requires OZTON_TEST_JOB JSON, isolated OZTON_RUNTIME_DIR, a trusted project and WebGPU"]
fn approved_job_streams_to_its_project() {
    let args: Value = serde_json::from_str(&std::env::var("OZTON_TEST_JOB").unwrap()).unwrap();
    let root = Path::new(args["directory"].as_str().unwrap());
    let runtime = PathBuf::from(std::env::var_os("OZTON_RUNTIME_DIR").unwrap());
    assert!(
        !runtime.exists(),
        "Use a new directory so no real clients can connect"
    );
    let mut hub = HubServer::start(&[]).unwrap().unwrap();
    let phone = Listener::start_recording("127.0.0.1:0".parse().unwrap(), root).unwrap();
    let bundle = ozton_simulator::RobotCadBundle::load_from_project(root).unwrap();
    let model = crate::models::RobotModel::load_sim(
        &bundle.compile_for_project(root).unwrap(),
        &bundle.meshes_path(),
        None,
    )
    .unwrap();
    phone.publish(
        Some(RobotView {
            model: Arc::new(model),
            revision: 0,
            renderer: crate::render3d::Remote::headless().unwrap(),
            effects: crate::app::preferences::Preferences::default().effects(),
            field: Some(Arc::new(
                crate::models::Assets::bundled(
                    ozton_simulator::games::ProjectGame::default(),
                    3.6,
                    3.6,
                    true,
                )
                .unwrap(),
            )),
        }),
        vec![],
        vec![],
    );
    let client = std::thread::spawn(move || {
        let mut client = Connection::connect("Simulation job test", false, false)
            .unwrap()
            .unwrap();
        client
            .execute(ozton_workspace::Request {
                name: "sim_job_submit".into(),
                arguments: serde_json::from_value(args).unwrap(),
            })
            .unwrap()
    });
    let start = Instant::now();
    while !client.is_finished() {
        assert!(start.elapsed() < Duration::from_secs(20));
        hub.poll(|_| {});
        for agent in &mut hub.agents {
            if agent.pending() && agent.name == "Simulation job test" {
                agent.decide(true);
            }
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    let response = client.join().unwrap();
    let id = response["result"]["job_id"].as_str().unwrap();
    let read = |path: &str| {
        let response = request(&phone, path, "");
        let (_, body) = std::str::from_utf8(&response)
            .unwrap()
            .split_once("\r\n\r\n")
            .unwrap();
        serde_json::from_str::<Value>(body).unwrap()
    };
    let status = read("status");
    let revision = &status["robot_revision"];
    assert_eq!(status["jobs"][0]["id"], id);
    assert!(status["jobs"][0].get("runs").is_none());
    assert_eq!(read("jobs")[0]["id"], id);
    let mut images = 0;
    loop {
        assert!(start.elapsed() < Duration::from_secs(240));
        let job = read(&format!("jobs/{id}"));
        if job["state"] == "completed" {
            eprintln!("{}", job["runs"]);
            assert!(job["runs"][0]["completed"] == true);
            break;
        }
        assert_ne!(job["state"], "failed", "{}", job["last_error"]);
        if let Some(index) = job["workers"][0]["index"].as_u64().filter(|_| images < 3) {
            let body =
                json!({"job":id,"worker":index,"yaw":0.65,"pitch":0.65,"zoom":1,"follow":true});
            let bytes = request(&phone, &format!("robot/{revision}"), &body.to_string());
            if bytes.starts_with(b"HTTP/1.1 200") {
                let offset = bytes.windows(4).position(|v| v == b"\r\n\r\n").unwrap() + 4;
                assert_eq!(
                    image::load_from_memory(&bytes[offset..]).unwrap().width(),
                    robot::SIZE
                );
                if images == 0 {
                    phone.data.lock().unwrap().motion = true;
                    let mut body = body.clone();
                    body["motion"] = json!(true);
                    body["compact"] = json!(true);
                    let mut feed = stream::tests::client()
                        .post(format!("{}/v1/live/{revision}", phone.url()))
                        .header("Authorization", format!("Bearer {}", phone.token))
                        .header("Accept-Encoding", "gzip")
                        .header("Content-Type", "application/json")
                        .send(body.to_string())
                        .unwrap();
                    assert_eq!(feed.headers()["content-encoding"], "gzip");
                    let mut reader = flate2::read::GzDecoder::new(stream::tests::Meter::new(
                        feed.body_mut().as_reader(),
                    ));
                    let (first, mesh) = stream::tests::read_packet(&mut reader);
                    assert_eq!(first["geometry"], true);
                    let initial_bytes = reader.get_ref().bytes;
                    let ack = json!({"view": body, "sequence": 1, "stream":first["stream"]});
                    let result = request(&phone, "feedback", &ack.to_string());
                    assert!(result.starts_with(b"HTTP/1.1 204"));
                    let (second, poses) = stream::tests::read_packet(&mut reader);
                    assert_eq!(second["geometry"], false);
                    assert!(poses.len() < mesh.len());
                    assert_eq!(second["compact"], true);
                    let count = u32::from_le_bytes(poses[..4].try_into().unwrap()) as usize;
                    assert_eq!(poses.len(), 4 + 14 * count);
                    let mut raw = poses.len();
                    for _ in 1..8 {
                        let (info, next) = stream::tests::read_packet(&mut reader);
                        assert_eq!(info["geometry"], false);
                        raw += next.len();
                    }
                    let motion_bytes = reader.get_ref().bytes - initial_bytes;
                    eprintln!("Simulation with field: {} B geometry ({} B gzip), {} B motion ({} B gzip with metadata, mean over 8)",
                        mesh.len(), initial_bytes, raw/8, motion_bytes/8);
                    assert!(
                        second["frame"]["seconds"].as_f64().unwrap()
                            > first["frame"]["seconds"].as_f64().unwrap()
                    );
                }
                images += 1;
            }
        }
        std::thread::sleep(Duration::from_millis(250));
    }
    assert!(images >= 2);
}
