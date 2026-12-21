use std::time::Duration;

use ozton_diagnostics::wire::Value;

use super::*;

fn frame(bytes: &mut Vec<u8>, tick: u64) {
    wire::encode(
        bytes,
        "JOINT_POSITION",
        Some(Duration::from_millis(tick)),
        [
            ("name", Value::Text("lift")),
            ("position_m", Value::Number(tick as f64 * 0.001)),
        ],
    )
    .unwrap();
}

#[test]
fn reader_stops_at_the_flushed_checkpoint() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("live.log");
    let mut bytes = wire::FILE_HEADER.to_vec();
    let mut encoded = Vec::new();
    frame(&mut encoded, 0);
    bytes.extend_from_slice(&encoded);
    let checkpoint = Checkpoint {
        bytes: bytes.len() as u64,
        rejected: 2,
    };
    frame(&mut encoded, 1);
    bytes.extend_from_slice(&encoded);
    std::fs::write(&path, bytes).unwrap();
    let progress = Arc::new((
        Mutex::new(Progress {
            latest: checkpoint,
            closed: true,
        }),
        Condvar::new(),
    ));
    let view = Arc::new(Mutex::new(Arc::new(View::default())));
    follow(File::open(path).unwrap(), progress, view.clone()).unwrap();
    let view = view.lock().unwrap();
    assert_eq!(view.rows, 1);
    assert_eq!(view.bytes, checkpoint.bytes);
    assert_eq!(view.session.skipped, 2);
}

#[test]
fn producer_publishes_bursts_while_the_inspector_view_is_held() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("live.log");
    let view = Arc::new(Mutex::new(Arc::new(View::default())));
    let mut writer = Recording::open(&path, Arc::clone(&view), "test", &[]).unwrap();
    let held_view = view.lock().unwrap();
    let mut bytes = Vec::new();
    let count = 12_000;
    for tick in 0..count {
        bytes.clear();
        frame(&mut bytes, tick);
        writer.append(&bytes).unwrap();
        if tick % 100 == 0 {
            writer.publish().unwrap();
        }
    }
    writer.publish().unwrap();
    assert_eq!(std::fs::metadata(&path).unwrap().len(), writer.bytes());
    drop(held_view);
    writer.finish().unwrap();
    let published = view.lock().unwrap();
    assert_eq!(published.rows, count);
    assert_eq!(published.bytes, writer.bytes());
    let replay = crate::log::read(&path).unwrap();
    assert_eq!(published.session.rows.len(), replay[0].rows.len());
    for (live, saved) in published.session.rows.iter().zip(&replay[0].rows) {
        assert_eq!((live.line, live.time), (saved.line, saved.time));
        assert_eq!(live.num("position_m"), saved.num("position_m"));
    }
}
