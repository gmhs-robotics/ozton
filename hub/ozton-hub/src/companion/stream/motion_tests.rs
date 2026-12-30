use std::{io::Read, time::Instant};

use serde_json::json;
use sha2::{Digest, Sha256};

use super::tests::{client, post, read_packet, Meter};
use crate::companion::Listener;

pub(super) fn watch_motion(phone: &Listener, revision: u64, publish: impl Fn(f64)) {
    let legacy = watch_format(phone, revision, &publish, false);
    let native = watch_format(phone, revision, &publish, true);
    assert_eq!(legacy, native);
}

fn watch_format(
    phone: &Listener,
    revision: u64,
    publish: &impl Fn(f64),
    native: bool,
) -> serde_json::Value {
    let view = json!({"session":3,"yaw":0.5,"pitch":0.6,"zoom":1,"motion":true,"compact":true});
    let path = format!("live/{revision}");
    assert_eq!(post(phone, &path, view.clone()), 403);
    assert!(phone.set_motion(true).is_err());
    phone.data.lock().unwrap().motion = true;
    assert!(!phone.has_motion_sessions());
    let agent = client();
    let request = || {
        let builder = agent
            .post(format!("{}/v1/{path}", phone.url()))
            .header("Authorization", format!("Bearer {}", phone.token))
            .header("Content-Type", "application/json");
        if native {
            builder.header("Ozton-Subscription", "render/5")
        } else {
            builder
        }
    };
    if !native {
        assert!(matches!(
            request()
                .header("Ozton-Subscription", "telemetry/5")
                .send(view.to_string()),
            Err(ureq::Error::StatusCode(406))
        ));
    }
    let mut response = request()
        .header("Accept-Encoding", "gzip, deflate")
        .send(view.to_string())
        .unwrap();
    assert_eq!(response.headers()["content-encoding"], "gzip");
    assert_eq!(
        response
            .headers()
            .get("Ozton-Subscription")
            .map(|h| h.to_str().unwrap()),
        native.then_some("render/5")
    );
    let mut reader = flate2::read::GzDecoder::new(Meter::new(response.body_mut().as_reader()));
    let (meta, geometry) = read_packet(&mut reader);
    assert_eq!(meta["geometry"], true);
    assert!(phone.has_motion_sessions());
    let (count, batches) = if native {
        assert_eq!(meta["ozlog"], 5);
        let offset = meta["geometryBytes"].as_u64().unwrap() as usize;
        assert!(offset > 0);
        (
            unpack(&geometry[offset..], revision).len() / 28,
            &geometry[..offset],
        )
    } else {
        assert!(meta["ozlog"].is_null());
        assert!(meta["geometryBytes"].is_null());
        let count = u32::from_le_bytes(geometry[..4].try_into().unwrap()) as usize;
        (count, &geometry[4 + count * 28..])
    };
    let size = 4 + count * 28;
    assert!(!batches.is_empty());
    let digest = Sha256::new()
        .chain_update((count as u32).to_le_bytes())
        .chain_update(batches)
        .finalize();
    assert_eq!(meta["mesh"], hex::encode(digest));
    // Reopening the same scene avoids retransmitting the mesh. A stale
    // cache entry must instead install all batches, even for a newer phone.
    for hit in [true, false] {
        let mut reopen = view.clone();
        reopen["reuse"] = if hit {
            meta["mesh"].clone()
        } else {
            json!("stale")
        };
        let mut stream = request().send(reopen.to_string()).unwrap();
        let (info, body) = read_packet(&mut stream.body_mut().as_reader());
        assert_eq!(info["geometry"], !hit);
        assert_eq!(meta["mesh"], info["mesh"]);
        if native {
            let offset = info["geometryBytes"].as_u64().unwrap() as usize;
            assert_eq!(offset == 0, hit);
            assert_eq!(unpack(&body[offset..], revision).len(), count * 28);
        } else {
            assert_eq!(body.len(), if hit { size } else { geometry.len() });
        }
    }
    let ack = |sequence| json!({"view":view,"sequence":sequence,"stream":meta["stream"]});
    let mut wrong_mode = ack(1);
    wrong_mode["view"]["motion"] = json!(false);
    assert_eq!(post(phone, "feedback", wrong_mode), 400);
    assert_eq!(post(phone, "feedback", ack(1)), 204);
    let mut start = Instant::now();
    let mut baseline = 0;
    // Return cumulative feedback with four updates of lag, at most once per
    // three samples. A stop-and-wait implementation would stall here.
    for n in 1..=121 {
        publish(f64::from(n) / 60.);
        let (tick, poses) = read_packet(&mut reader);
        if n == 1 {
            start = Instant::now();
            baseline = reader.get_ref().bytes;
        }
        assert_eq!(tick["geometry"], false);
        assert_eq!(tick["sequence"], n + 1);
        assert_eq!(tick["compact"], true);
        let poses = if native {
            assert_eq!(tick["mesh"], meta["mesh"]);
            unpack(&poses, revision)
        } else {
            poses[4..].to_vec()
        };
        assert_eq!(poses.len(), count * 14);
        let x = f32::from(i16::from_le_bytes(poses[14..16].try_into().unwrap())) / 8192.;
        assert!((x - n as f32 / 600.).abs() <= 0.5 / 8192.);
        if n >= 6 && n % 3 == 0 {
            assert_eq!(post(phone, "feedback", ack(n + 1 - 4)), 204);
        }
    }
    eprintln!(
        "Motion native={native} install {} B, 120 gzip updates {} B with delayed feedback in {:?}",
        geometry.len(),
        reader.get_ref().bytes - baseline,
        start.elapsed()
    );
    phone.data.lock().unwrap().motion = false;
    assert_eq!(reader.read(&mut [0u8; 8]).unwrap(), 0);
    assert!(!phone.has_motion_sessions());
    meta["mesh"].clone()
}

fn unpack(bytes: &[u8], revision: u64) -> Vec<u8> {
    let mut decoder = ozton_log::Decoder::default();
    decoder.push(bytes);
    let mut poses = Vec::new();
    for packet in decoder.by_ref() {
        assert_eq!(packet.kind(), "RENDER_POSES");
        assert_eq!(packet.stream_id(), revision);
        for (name, value) in packet.fields() {
            if let ("xyz_xyzw", ozton_log::Value::Bytes(bytes)) = (name, value) {
                poses.extend_from_slice(bytes);
            }
        }
    }
    assert_eq!(decoder.discarded_bytes(), 0);
    assert!(!decoder.trailing());
    poses
}
