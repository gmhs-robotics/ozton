use super::*;

#[test]
fn streaming_capture_preserves_full_extension_frames_and_truncated_prefix() {
    let mut frame = vec![];
    wire::encode(
        &mut frame,
        "FUTURE",
        None,
        [
            ("x", Value::Signed(1)),
            ("x", Value::Signed(-2)),
            ("bytes", Value::Bytes(&[9; 7000])),
        ],
    )
    .unwrap();
    let mut builder = SessionBuilder::default();
    builder.push_bytes(&frame).unwrap();
    let session = builder.finish().unwrap().remove(0);
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("prefix.log");
    let mut writer = MixedWriter::create(&path).unwrap();
    let info = InputInfo::new("camera", "robot", None);
    let index = writer.attach(&info).unwrap();
    assert!(writer.attach(&info).is_err());
    writer.append(index, &session.rows[0]).unwrap();
    writer.flush().unwrap();
    let snapshot = SynchronizedSession::open(&path).unwrap();
    assert_eq!(snapshot.inputs().next().unwrap().1.rows.len(), 1);
    assert!(snapshot.rows(i64::MIN, i64::MAX).is_empty());
    assert!(snapshot.pose("camera", "camera").is_err());
    writer.append(index, &session.rows[0]).unwrap();
    writer.finish().unwrap();
    let bytes = std::fs::read(path).unwrap();
    let cut = log::parse(&bytes[..bytes.len() - 4]).unwrap().remove(0);
    assert!(cut.recording_integrity.unwrap().is_damaged());
    assert_eq!(cut.rows.len(), 1);
    assert_eq!(cut.rows[0].original.as_ref().unwrap().bytes(), frame);
    assert_eq!(cut.rows[0].num("x"), Some(-2.0));
}

#[test]
fn unsupported_required_version_and_duplicate_epoch_do_not_publish() {
    let mut bytes = vec![];
    wire::encode(
        &mut bytes,
        wire::mixed::SESSION,
        None,
        [("version", Value::Unsigned(2))],
    )
    .unwrap();
    assert!(SessionBuilder::default().push_bytes(&bytes).is_err());
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("bad.log");
    let session = source(Source::PhysicalHardware, "TEST");
    let inputs = [
        MixedInput::new("same", "one", clock(0), &session),
        MixedInput::new("same", "two", clock(0), &session),
    ];
    assert!(save_mixed(&path, &inputs).is_err());
    assert!(!path.exists());
}

#[test]
fn simulated_truth_cannot_be_bound_to_physical_hardware() {
    let brain = source(Source::PhysicalHardware, "NEW_SENSOR");
    let sim = simulation();
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("conflict.log");
    assert!(save_mixed(
        &path,
        &[
            MixedInput::new("brain", "real", clock(0), &brain),
            MixedInput::new("simulation", "real", clock(0), &sim),
        ]
    )
    .is_err());
    assert!(!path.exists());
}

#[test]
fn late_anchor_and_discontinuity_change_alignment_without_retiming_payloads() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("anchor.log");
    let session = source(Source::PhysicalHardware, "TEST");
    let mut writer = MixedWriter::create(&path).unwrap();
    let index = writer
        .append_input(&MixedInput {
            info: InputInfo::new("brain", "real", None),
            session: &session,
        })
        .unwrap();
    writer.flush().unwrap();
    assert!(SynchronizedSession::open(&path)
        .unwrap()
        .rows(0, 9000)
        .is_empty());
    writer
        .align(
            index,
            ClockSegment {
                start_elapsed_us: 0,
                clock: clock(100),
            },
        )
        .unwrap();
    writer
        .align(
            index,
            ClockSegment {
                start_elapsed_us: 1000,
                clock: clock(5000),
            },
        )
        .unwrap();
    assert!(writer
        .align(
            index,
            ClockSegment {
                start_elapsed_us: 2000,
                clock: clock(0)
            }
        )
        .is_err());
    writer.finish().unwrap();
    let synced = SynchronizedSession::open(&path).unwrap();
    let info = synced.inputs().next().unwrap().0;
    assert_eq!(info.elapsed_us(6000), Some(1000.0));
    assert_eq!(info.elapsed_us(3000), None);
    assert_eq!(synced.rows(100, 100)[0].row.timestamp_us, Some(42_000));
    assert_eq!(synced.rows(6000, 6000)[0].row.timestamp_us, Some(43_000));
}

#[test]
fn native_streams_interleave_in_arrival_order_and_keep_their_own_clocks() {
    use std::io::Read;
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("combined.log");
    let mut writer = MixedWriter::compact(&path).unwrap();
    for (name, offset) in [("phone", 0), ("usb", 50000)] {
        writer
            .attach(&InputInfo::new(name, "robot", Some(clock(offset))))
            .unwrap();
    }
    let mut frame = Vec::new();
    for (index, time) in [(0, 1000000), (1, 52), (0, 1000020), (0, 1000030), (1, 72)] {
        wire::encode(
            &mut frame,
            "EVENT",
            Some(Duration::from_micros(time)),
            [
                ("payload", Value::Bytes(&[9; 137])),
                ("index", Value::Unsigned(index as u64)),
                ("index", Value::Unsigned(2)),
            ],
        )
        .unwrap();
        writer.append_frames(index, &frame).unwrap();
    }
    writer.finish().unwrap();
    let mut bytes = Vec::new();
    log::RecordingReader::new(std::fs::File::open(&path).unwrap())
        .unwrap()
        .read_to_end(&mut bytes)
        .unwrap();
    let mut decoder = wire::Decoder::default();
    decoder.push(&bytes);
    let events = decoder
        .filter(|event| event.kind() == "EVENT")
        .map(|event| {
            assert_eq!(event.fields().count(), 3);
            (event.stream_id(), event.micros().unwrap())
        })
        .collect::<Vec<_>>();
    assert_eq!(
        events,
        [(1, 1000000), (2, 52), (1, 1000020), (1, 1000030), (2, 72)]
    );
    let mut builder = SessionBuilder::default();
    for chunk in bytes.chunks(13) {
        builder.push_bytes(chunk).unwrap();
    }
    let inputs = builder.finish().unwrap();
    let timeline = Session::timeline(&inputs).unwrap();
    assert_eq!(timeline.rows[3].time, Some(0.05));
    assert_eq!(timeline.rows[3].timestamp_us, Some(52));
    assert_eq!(timeline.rows[3].bytes("payload"), Some(&[9u8; 137][..]));
    assert!(inputs
        .iter()
        .all(|input| input.rows.iter().all(|row| row.stream_id == 0)));
}
