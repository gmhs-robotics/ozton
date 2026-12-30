use std::{io::Read, time::Instant};

use serde_json::json;

use super::tests::{client, post, read_packet};
use crate::companion::Listener;

pub(super) fn watch_motion(phone: &Listener, revision: u64, publish: impl Fn(f64)) {
    let view = json!({"session":3,"yaw":0.5,"pitch":0.6,"zoom":1,"motion":true});
    let path = format!("live/{revision}");
    assert_eq!(post(phone, &path, view.clone()), 403);
    assert!(phone.set_motion(true).is_err());
    phone.data.lock().unwrap().motion = true;
    assert!(!phone.has_motion_sessions());
    let agent = client();
    let mut response = agent
        .post(format!("{}/v1/{path}", phone.url()))
        .header("Authorization", format!("Bearer {}", phone.token))
        .header("Accept-Encoding", "gzip, deflate")
        .header("Content-Type", "application/json")
        .send(view.to_string())
        .unwrap();
    assert_eq!(response.headers()["content-encoding"], "gzip");
    let mut reader = flate2::read::GzDecoder::new(response.body_mut().as_reader());
    let (meta, geometry) = read_packet(&mut reader);
    assert_eq!(meta["geometry"], true);
    assert!(phone.has_motion_sessions());
    let count = u32::from_le_bytes(geometry[..4].try_into().unwrap()) as usize;
    let size = 4 + count * 28;
    assert!(geometry.len() > size);
    // Reopening the same scene avoids retransmitting the mesh. A stale
    // cache entry must instead install all batches, even for a newer phone.
    for hit in [true, false] {
        let mut reopen = view.clone();
        reopen["reuse"] = if hit {
            meta["mesh"].clone()
        } else {
            json!("stale")
        };
        let mut stream = agent
            .post(format!("{}/v1/{path}", phone.url()))
            .header("Authorization", format!("Bearer {}", phone.token))
            .header("Content-Type", "application/json")
            .send(reopen.to_string())
            .unwrap();
        let (info, body) = read_packet(&mut stream.body_mut().as_reader());
        assert_eq!(info["geometry"], !hit);
        assert_eq!(meta["mesh"], info["mesh"]);
        assert_eq!(body.len(), if hit { size } else { geometry.len() });
    }
    let ack = |sequence| json!({"view":view,"sequence":sequence,"stream":meta["stream"]});
    assert_eq!(post(phone, "feedback", ack(1)), 204);
    let mut start = Instant::now();
    // Return cumulative feedback with four updates of lag, at most once per
    // three samples. A stop-and-wait implementation would stall here.
    for n in 1..=121 {
        publish(f64::from(n) / 60.);
        let (tick, poses) = read_packet(&mut reader);
        if n == 1 {
            start = Instant::now();
        }
        assert_eq!(tick["geometry"], false);
        assert_eq!(tick["sequence"], n + 1);
        assert_eq!(poses.len(), size);
        let x = f32::from_le_bytes(poses[32..36].try_into().unwrap());
        assert!((x - n as f32 / 600.).abs() < 1e-5);
        if n >= 6 && n % 3 == 0 {
            assert_eq!(post(phone, "feedback", ack(n + 1 - 4)), 204);
        }
    }
    eprintln!(
        "Motion geometry {} B, pose {} B, 120 intervals with delayed feedback in {:?}",
        geometry.len(),
        size,
        start.elapsed()
    );
    phone.data.lock().unwrap().motion = false;
    assert_eq!(reader.read(&mut [0u8; 8]).unwrap(), 0);
    assert!(!phone.has_motion_sessions());
}
