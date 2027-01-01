use std::{sync::atomic::AtomicBool, time::Duration};

use ozton_log::{self as wire, Source, Value};
use ozton_simulator::TruthSnapshot;

use super::*;
use crate::{
    log::{self, Session, SessionBuilder},
    synchronized::{Anchor, ClockMap, ClockSegment, SynchronizedSession},
};

fn clock(start: i64) -> ClockMap {
    ClockMap {
        first: Anchor {
            elapsed_us: 0,
            session_us: start,
            uncertainty_us: Some(3),
        },
        second: None,
    }
}

fn source(source: Source, kind: &str) -> Session {
    let mut builder = SessionBuilder::default();
    let mut bytes = vec![];
    source.encode(&mut bytes, 0).unwrap();
    builder.push_bytes(&bytes).unwrap();
    for at in [42_000, 43_000] {
        wire::encode(
            &mut bytes,
            kind,
            Some(Duration::from_micros(at)),
            [
                ("value", Value::Number(1.0 / 3.0)),
                ("count", Value::Unsigned(u64::MAX)),
                ("payload", Value::Bytes(&[0, 255])),
            ],
        )
        .unwrap();
        builder.push_bytes(&bytes).unwrap();
    }
    builder.finish().unwrap().remove(0)
}

fn simulation() -> Session {
    let mut builder = SessionBuilder::default();
    let mut bytes = vec![];
    SimulationClock::new(Some("test"))
        .unwrap()
        .encode_source(&mut bytes)
        .unwrap();
    builder.push_bytes(&bytes).unwrap();
    wire::encode(
        &mut bytes,
        "STREAM_CONTEXT",
        None,
        [("clock", Value::Text(wire::TRACKING_CLOCK))],
    )
    .unwrap();
    builder.push_bytes(&bytes).unwrap();
    let mut scene = SceneEncoder::default();
    for time_us in [100, 1100] {
        let frame = SceneFrame::Truth(TruthSnapshot {
            time_us,
            x_m: 2.25,
            ..Default::default()
        });
        builder.push_bytes(scene.encode(&frame).unwrap()).unwrap();
    }
    builder.finish().unwrap().remove(0)
}

#[test]
fn brain_phone_reconnect_and_paused_simulation_reopen_independently() {
    let brain = source(Source::PhysicalHardware, "NEW_SENSOR");
    let phone = source(Source::ExternalObservation, "APRILTAG");
    let sim = simulation();
    let mut inputs = [
        MixedInput::new("brain", "real", clock(0), &brain),
        MixedInput::new("phone", "real", clock(500), &phone),
        MixedInput::new("phone", "real", clock(4000), &phone).with_epoch(1),
        MixedInput::new("sim", "reference", clock(0), &sim),
    ];
    inputs[1].info.clock.as_mut().unwrap().second = Some(Anchor {
        elapsed_us: 1000,
        session_us: 1501,
        uncertainty_us: Some(8),
    });
    inputs[1]
        .info
        .references
        .insert("calibration".into(), "lock-1".into());
    inputs[3].info.segments.push(ClockSegment {
        start_elapsed_us: 1000,
        clock: clock(5000),
    });
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("mixed.log");
    save_mixed(&path, &inputs).unwrap();
    assert!(save_mixed(&path, &inputs).is_err());
    let sessions = log::read(&path).unwrap();
    assert_eq!(sessions.len(), inputs.len());
    let mut file_ids = std::collections::BTreeSet::new();
    for (original, decoded) in inputs.iter().zip(&sessions) {
        let info = decoded.input.as_ref().unwrap();
        assert_eq!(info.id, original.info.id);
        assert_eq!(info.entity, original.info.entity);
        assert_eq!(info.epoch, original.info.epoch);
        assert_eq!(info.references, original.info.references);
        assert_eq!(info.clock, original.info.clock);
        assert_eq!(info.segments, original.info.segments);
        assert!(file_ids.insert(info.streams[&0]));
        assert_eq!(decoded.stream_sources, original.session.stream_sources);
        assert_eq!(
            decoded.tracking_offset_ms,
            original.session.tracking_offset_ms
        );
        assert_eq!(decoded.series, original.session.series);
        assert_eq!(decoded.rows.len(), original.session.rows.len());
        for (a, b) in decoded.rows.iter().zip(&original.session.rows) {
            assert_eq!(
                (&a.kind, a.stream_id, a.timestamp_us, a.time),
                (&b.kind, b.stream_id, b.timestamp_us, b.time)
            );
            assert!(a.fields().eq(b.fields()));
        }
    }
    let synced = SynchronizedSession::open(&path).unwrap();
    let timeline = synced.rows(0, 6000);
    let times = |id| {
        timeline
            .iter()
            .filter(|e| e.input == id)
            .map(|e| (e.epoch, e.session_us))
            .collect::<Vec<_>>()
    };
    assert_eq!(times("phone"), [(0, 500), (0, 1501), (1, 4000), (1, 5000)]);
    assert_eq!(times("brain"), [(0, 0), (0, 1000)]);
    assert_eq!(synced.rows(1501, 1501)[0].uncertainty_us, Some(8));
    assert_eq!(
        synced.rows(6000, 6000)[0].row.robot_pose().unwrap().x_m,
        2.25
    );
    assert!(synced.pose("phone", "camera").is_err());
    assert!(synced.pose("sim", "truth").is_err());
    let mut completed = false;
    log::read_streaming(&path, &AtomicBool::new(false), |decoded, progress| {
        if progress.complete {
            assert_eq!(decoded.len(), 4);
            assert_eq!(decoded[3].series, sim.series);
            completed = true;
        }
    })
    .unwrap();
    assert!(completed);
}

mod camera {
    use super::*;

    #[test]
    fn camera_projection_survives_live_remapping_and_export() {
        use wire::Value;
        let mut frame = Vec::new();
        wire::encode_in(
            &mut frame,
            0,
            "CAMERA_POSE",
            Some(Duration::from_micros(5678)),
            [
                ("sequence", Value::Unsigned(10)),
                ("x_m", Value::Number(1.)),
                ("y_m", Value::Number(2.)),
                ("heading_rad", Value::Number(3.)),
                ("field_map_id", Value::Text("field")),
                ("field_map_revision", Value::Unsigned(42)),
                ("projection.fx", Value::Number(123.4)),
                ("projection.sequence", Value::Unsigned(7)),
            ],
        )
        .unwrap();
        let dir = tempfile::tempdir().unwrap();
        let raw = dir.path().join("raw.log");
        let mut writer = MixedWriter::compact(&raw).unwrap();
        let index = writer
            .attach(&InputInfo::new("phone", "real", Some(clock(234))))
            .unwrap();
        writer.append_frames(index, &frame).unwrap();
        writer.finish().unwrap();
        let original = SynchronizedSession::open(&raw).unwrap();
        let (id, session, map) = original.sources().next().unwrap();
        let mixed = dir.path().join("mixed.log");
        save_mixed(&mixed, &[MixedInput::new(id, "real", map, session)]).unwrap();
        let decoded = SynchronizedSession::open(&mixed).unwrap();
        let row = decoded.rows(234, 234)[0].row;
        assert_eq!(row.kind, "CAMERA_POSE");
        assert_eq!(row.unsigned("field_map_revision"), Some(42));
        assert_eq!(row.timestamp_us, Some(5678));
        assert_eq!(row.num("projection.fx"), Some(123.4));
        assert_eq!(row.unsigned("projection.sequence"), Some(7));
    }
}
mod capture;

#[test]
fn field_log_keeps_disabled_selection_and_only_observed_times() {
    use ozton_log::CompetitionStatus;
    use ozton_simulator::competition::{MatchTiming, Snapshot, AUTONOMOUS, DISABLED};
    let mut encoder = SceneEncoder::default();

    let mut decoder = ozton_log::Decoder::default();
    let timing = MatchTiming {
        ready_s: 1,
        autonomous_s: 1,
        intermission_s: 0,
        driver_s: 0,
    };
    for (time_us, competition) in [
        (0, Snapshot::from_flags(DISABLED)),
        (1000, Snapshot::from_flags(DISABLED | AUTONOMOUS)),
        (2000, timing.snapshot(0)),
        (3000, timing.snapshot(1)),
        (1_002_000, timing.snapshot(1000)),
        (2_002_000, timing.snapshot(2000)),
    ] {
        decoder.push(
            encoder
                .encode(&SceneFrame::Truth(TruthSnapshot {
                    time_us,
                    competition,
                    ..Default::default()
                }))
                .unwrap(),
        );
    }
    let rows: Vec<_> = decoder
        .filter(|p| p.kind() == CompetitionStatus::KIND)
        .map(|p| crate::log::Row::from_packet(&p, 0))
        .collect();
    assert_eq!(rows.len(), 5);
    assert_eq!(rows[1].text("mode"), "disabled");
    assert_eq!(rows[1].text("selected_mode"), "autonomous");
    assert_eq!(rows[1].num("remaining_ms"), None);
    assert_eq!(rows[2].num("remaining_ms"), Some(1000.));
    assert_eq!(rows[3].text("mode"), "autonomous");
    assert_eq!(rows[4].text("stage"), "complete");
    assert_eq!(rows[4].num("remaining_ms"), None);
}
