use super::*;
use crate::transport::Receiver;

#[test]
fn preview_samples_pose_without_throttling_control_or_reporting_false_gaps() {
    let mut queue = Queue::new();
    let mut poses = 0;
    for tick in 0..100 {
        let now = Duration::from_millis(10 * tick);
        assert!(queue.preview("COMPETITION_STATUS", true, now, 100));
        assert!(!queue.preview("MOTOR", false, now, 100));
        poses += usize::from(queue.preview("ROBOT_POSE", false, now, 100));
    }
    assert_eq!(poses, 10);
    assert_eq!(queue.dropped, 0);
    assert!(queue.preview("ROBOT_POSE", false, Duration::ZERO, 100));
}

#[test]
fn partial_writes_finish_before_motion_and_diagnostics_cannot_block_it() {
    let mut q = Queue::new();
    let mut frame = Vec::new();
    let mut send = |kind: &str, priority, queue: &mut Queue| {
        if kind == "ROBOT_POSE" {
            ozton_log::RobotPose::new(ozton_log::PoseMethod::Estimated, [0.; 3])
                .encode(&mut frame, Duration::ZERO, [])
                .unwrap();
        } else {
            ozton_log::encode(
                &mut frame,
                kind,
                Some(Duration::ZERO),
                [("data", Value::Bytes(&[0, 0xfe, 0xff, 1]))],
            )
            .unwrap();
        }
        queue.push(&frame, kind, priority, Duration::ZERO);
    };
    let mut wire = Vec::new();
    send("MCL", false, &mut q);
    q.drain(Duration::ZERO, 4096, |data| {
        wire.extend_from_slice(&data[..5]);
        5
    });
    for _ in 0..1000 {
        send("TRACKING_INPUT", false, &mut q);
    }
    send("SHAFTS", false, &mut q);
    send("ROBOT_POSE", false, &mut q);
    send("JOINT_POSITION", false, &mut q);
    send("EVENT", true, &mut q);
    q.drain(shaft::PERIOD, 2048, |data| {
        wire.extend_from_slice(data);
        data.len()
    });
    q.drain(Duration::from_secs(1), 2048, |data| {
        wire.extend_from_slice(data);
        data.len()
    });
    let mut rx = Receiver::default();
    let mut kinds = vec![];
    rx.push(&wire, |p| kinds.push(p.kind().to_owned()));
    assert_eq!(rx.rejected, 0);
    assert_eq!(
        &kinds[..5],
        ["MCL", "EVENT", "SHAFTS", "ROBOT_POSE", "JOINT_POSITION"]
    );
    assert!(kinds.contains(&"TELEMETRY_GAP".to_owned()));
}

#[test]
fn reconnect_keeps_startup_and_replaces_expired_motion_before_drain() {
    let mut q = Queue::new();
    let mut frame = Vec::new();
    ozton_log::Source::PhysicalHardware
        .encode(&mut frame, 0)
        .unwrap();
    q.push(&frame, "STREAM_SOURCE", true, Duration::ZERO);
    let mut count = 0;
    for t in [Duration::ZERO, Duration::from_secs(2)] {
        ozton_log::encode(
            &mut frame,
            shaft::KIND,
            Some(t),
            [("seq", Value::Unsigned(t.as_secs()))],
        )
        .unwrap();
        if t.is_zero() {
            count = MAX_FRAME_LEN / frame.len();
        }
        for _ in 0..if t.is_zero() { count } else { 1 } {
            q.push(&frame, shaft::KIND, false, t);
        }
    }
    let mut rx = Receiver::default();
    let mut packets = vec![];
    q.drain(Duration::from_secs(2), 4096, |bytes| {
        rx.push(bytes, |p| packets.push(p));
        bytes.len()
    });
    assert_eq!(packets.len(), 3);
    assert_eq!(packets[0].kind(), "STREAM_SOURCE");
    assert_eq!(packets[1].kind(), "TELEMETRY_GAP");
    assert!(
        packets[1].fields().any(
            |(k, v)| k == "dropped_rows" && matches!(v,Value::Unsigned(n) if n == count as u64)
        )
    );
    assert_eq!(packets[2].micros(), Some(2_000_000));
}

#[test]
fn hardware_snapshot_and_profile_survive_a_single_poll() {
    // Health records for every Smart Port arrive together before the next
    // drain. Each motor report in the Override capture was roughly 800 bytes.
    let mut queue = Queue::new();
    let mut bytes = Vec::new();
    let sample = [7; 640];
    let at = Duration::from_secs(1);
    for port in 1..=21 {
        ozton_log::encode(
            &mut bytes,
            "MOTOR",
            Some(at),
            [
                ("port", Value::Unsigned(port)),
                ("sample", Value::Bytes(&sample)),
            ],
        )
        .unwrap();
        queue.push(&bytes, "MOTOR", false, at);
    }
    ozton_log::encode(
        &mut bytes,
        "PROFILE",
        Some(at),
        [("count", Value::Unsigned(1))],
    )
    .unwrap();
    queue.push(&bytes, "PROFILE", false, at);
    let mut rx = Receiver::default();
    let mut received = Vec::new();
    for i in 0..25 {
        queue.drain(at + Duration::from_millis(2 * i), 2048, |chunk| {
            rx.push(chunk, |packet| received.push(packet.kind().to_owned()));
            chunk.len()
        });
    }
    assert_eq!(rx.rejected, 0);
    assert_eq!(received.iter().filter(|s| *s == "MOTOR").count(), 21);
    assert_eq!(received.last().unwrap(), "PROFILE");
}
