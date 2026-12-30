use std::{
    io::Read,
    time::{Duration, Instant},
};

use serde_json::{json, Value};

use crate::companion::{Control, FieldSnapshot, Listener, RobotView, SessionStatus};

pub(in crate::companion) fn client() -> ureq::Agent {
    ureq::Agent::config_builder()
        .proxy(None)
        .timeout_global(Some(Duration::from_secs(10)))
        .build()
        .into()
}

pub(in crate::companion) fn read_packet(reader: &mut impl Read) -> (Value, Vec<u8>) {
    let mut lengths = [0; 8];
    reader.read_exact(&mut lengths).unwrap();
    let mut json = vec![0; u32::from_be_bytes(lengths[..4].try_into().unwrap()) as usize];
    let mut image = vec![0; u32::from_be_bytes(lengths[4..].try_into().unwrap()) as usize];
    reader.read_exact(&mut json).unwrap();
    reader.read_exact(&mut image).unwrap();
    (serde_json::from_slice(&json).unwrap(), image)
}

pub(super) fn post(phone: &Listener, path: &str, body: Value) -> u16 {
    match client()
        .post(format!("{}/v1/{path}", phone.url()))
        .header("Authorization", format!("Bearer {}", phone.token))
        .header("Content-Type", "application/json")
        .send(body.to_string())
    {
        Ok(response) => response.status().as_u16(),
        Err(ureq::Error::StatusCode(code)) => code,
        Err(error) => panic!("{error}"),
    }
}

#[test]
fn one_connection_delivers_status_changes_and_controls_require_opt_in_and_ack() {
    let phone = Listener::start_live("127.0.0.1:0".parse().unwrap()).unwrap();
    let mut response = client()
        .get(format!("{}/v1/events", phone.url()))
        .header("Authorization", format!("Bearer {}", phone.token))
        .call()
        .unwrap();
    let mut stream = response.body_mut().as_reader();
    let (initial, bytes) = read_packet(&mut stream);
    assert!(bytes.is_empty());
    assert_eq!(initial["controls"], false);
    assert!(phone.set_controls(true).is_err());
    let seek = json!({"action":"seek","session":3,"seconds":1.25});
    assert_eq!(post(&phone, "control", seek.clone()), 403);
    let start = Instant::now();
    phone.data.lock().unwrap().controls = true;
    let (changed, _) = read_packet(&mut stream);
    assert_eq!(changed["controls"], true);
    eprintln!("loopback event delivery: {:?}", start.elapsed());
    assert_eq!(
        post(
            &phone,
            "control",
            json!({"action":"cancel","job":"foreign"})
        ),
        404
    );
    assert_eq!(post(&phone, "control", json!({"action":"drive"})), 400);
    std::thread::scope(|scope| {
        let reply = scope.spawn(|| post(&phone, "control", seek));
        let limit = Instant::now() + Duration::from_secs(2);
        loop {
            if let Some(request) = phone.next_control() {
                assert!(matches!(
                    request.command,
                    Control::Seek {
                        session: 3,
                        seconds: 1.25
                    }
                ));
                request.reply.send(true).unwrap();
                break;
            }
            assert!(Instant::now() < limit);
            std::thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(reply.join().unwrap(), 204);
    });
}

pub(in crate::companion) fn watch_session(phone: &Listener, revision: u64, model: &RobotView) {
    let publish = |seconds| {
        phone.publish(
            Some(model.clone()),
            vec![SessionStatus {
                id: 3,
                title: "Replay".into(),
                kind: "replay",
                playing: true,
                viewport: None,
                recording: None,
                frame: Some(FieldSnapshot {
                    entity: 0,
                    policy: Default::default(),
                    clockwise: false,
                    layout: crate::scene::FieldLayout::Match,
                    seconds,
                    duration: 10.,
                    pose: Some([seconds as f32 * 0.1, 0., 0.]),
                    source: Some("Estimate"),
                }),
            }],
            vec![],
        )
    };
    publish(0.);
    let mut view = json!({"session":3,"yaw":0.5,"pitch":0.6,"zoom":1,"follow":true});
    let mut response = client()
        .post(format!("{}/v1/live/{revision}", phone.url()))
        .header("Authorization", format!("Bearer {}", phone.token))
        .header("Content-Type", "application/json")
        .send(view.to_string())
        .unwrap();
    assert!(!response.headers().contains_key("Ozton-Subscription"));
    assert!(!response.headers().contains_key("Content-Encoding"));
    let mut reader = response.body_mut().as_reader();
    let (initial, jpeg) = read_packet(&mut reader);
    assert_eq!(image::load_from_memory(&jpeg).unwrap().width(), 512);
    let start = Instant::now();
    for sequence in 2..=9 {
        // Publishing and changing the camera independently can produce two valid frames.
        if sequence % 2 == 0 {
            view["yaw"] = json!(sequence as f32 * 0.1);
        } else {
            publish(f64::from(sequence));
        }
        let mut feedback = json!({"stream":initial["stream"],"sequence":sequence-1,"view":view});
        assert_eq!(post(phone, "feedback", feedback.clone()), 204);
        feedback["view"]["session"] = json!(4);
        assert_eq!(post(phone, "feedback", feedback), 400);
        let (meta, image) = read_packet(&mut reader);
        assert_eq!(meta["sequence"], sequence);
        if sequence % 2 == 0 {
            assert_ne!(meta["projection"], initial["projection"]);
        } else {
            assert_eq!(meta["frame"]["seconds"], f64::from(sequence));
        }
        assert!(!image.is_empty());
    }
    eprintln!("eight loopback 3D updates: {:?}", start.elapsed());

    // Withhold acknowledgments for frames 9–11, then advance the cursor twice.
    // Resuming must render the newest cursor without replaying the backlog.
    for seconds in [9.25, 9.5] {
        publish(seconds);
        let (meta, _) = read_packet(&mut reader);
        assert_eq!(meta["frame"]["seconds"], seconds);
    }
    publish(9.75);
    std::thread::sleep(Duration::from_millis(120));
    publish(10.);
    let feedback = json!({"stream":initial["stream"],"sequence":11,"view":view});
    assert_eq!(post(phone, "feedback", feedback), 204);
    let (meta, _) = read_packet(&mut reader);
    assert_eq!(meta["sequence"], 12);
    assert_eq!(meta["frame"]["seconds"], 10.);
    super::motion_tests::watch_motion(phone, revision, publish);
}

pub(in crate::companion) struct Meter<R> {
    inner: R,
    pub(in crate::companion) bytes: usize,
}
impl<R> Meter<R> {
    pub(in crate::companion) fn new(inner: R) -> Self {
        Self { inner, bytes: 0 }
    }
}
impl<R: Read> Read for Meter<R> {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        let count = self.inner.read(buf)?;
        self.bytes += count;
        Ok(count)
    }
}
