use std::{path::PathBuf, sync::Arc};

use super::{Data, Source, Workspace};
use crate::{desktop_tasks::Loaded, log};

fn recording(name: &str, durations: &[f64]) -> Source {
    let sessions = durations
        .iter()
        .map(|&duration| {
            Arc::new(log::Session {
                duration,
                ..Default::default()
            })
        })
        .collect();
    Source::Replay {
        run: Arc::new(Loaded {
            path: PathBuf::from(name),
            sessions,
            reports: durations
                .iter()
                .map(|_| Arc::new(serde_json::Value::Null))
                .collect(),
        }),
        index: 0,
    }
}

#[test]
fn replay_sessions_keep_independent_cursors_and_selection() {
    let mut field = Workspace::default();
    let first = field.add(recording("first.log", &[8.0, 9.0]));
    let second = field.add(recording("second.log", &[4.0]));
    field.tab_mut(first).unwrap().replay.t = 7.0;
    field.tab_mut(second).unwrap().replay.t = 2.0;
    field.tab_mut(second).unwrap().pinned = false;
    field.focus(first);
    field.tab_mut(first).unwrap().select_recording_session(1);
    field.poll(None);
    let first_tab = field.tab_mut(first).unwrap();
    assert_eq!(first_tab.replay.t, 0.0);
    let Some(Data::Telemetry(data)) = &first_tab.data else {
        panic!("missing replay snapshot");
    };
    assert_eq!(data.session.as_ref().unwrap().duration, 9.0);
    assert_eq!(field.tab_mut(second).unwrap().replay.t, 2.0);
    assert!(!field.tab_mut(second).unwrap().pinned);
    assert_eq!(field.recording().unwrap().1, 1);
    field.close(first);
    assert_eq!(field.active, Some(second));
    assert_eq!(
        field.recording().unwrap().0.path,
        PathBuf::from("second.log")
    );
}
