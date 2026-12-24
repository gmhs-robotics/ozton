//! Serialize uploads per publisher while readers use the last committed snapshot.
use std::{
    collections::BTreeMap,
    path::Path,
    sync::{Arc, Mutex},
};

use axum::http::StatusCode;

use super::{Camera, Data, MAX_CAMERAS};

#[derive(Default)]
pub(super) struct CameraSlot {
    pub(super) snapshot: Camera,
    writer: Arc<Mutex<()>>,
}

impl Data {
    fn prune_cameras(&mut self) {
        self.cameras.retain(|_, slot| {
            // An upload holds the writer reference from lookup through publication.
            slot.snapshot.active()
                || slot.snapshot.recording_enabled
                || Arc::strong_count(&slot.writer) > 1
        });
    }

    pub(super) fn camera_snapshots(&mut self) -> BTreeMap<String, Camera> {
        self.prune_cameras();
        self.cameras
            .iter()
            .filter(|(_, slot)| slot.snapshot.active() || slot.snapshot.recording_path().is_some())
            .map(|(id, slot)| (id.clone(), slot.snapshot.clone()))
            .collect()
    }
}

pub(super) fn store(
    data: &Mutex<Data>,
    id: String,
    update: impl FnOnce(&mut Camera, Option<&Path>, &str) -> Result<StatusCode, StatusCode>,
) -> Result<StatusCode, StatusCode> {
    let lock_data = || data.lock().expect("companion data lock poisoned");
    let (writer, runs) = {
        let mut data = lock_data();
        data.prune_cameras();
        if data.cameras.len() >= MAX_CAMERAS && !data.cameras.contains_key(&id) {
            return Err(StatusCode::TOO_MANY_REQUESTS);
        }
        let slot = data.cameras.entry(id.clone()).or_default();
        (Arc::clone(&slot.writer), data.runs_dir.clone())
    };

    let _writing = writer
        .lock()
        .expect("companion camera writer lock poisoned");
    let mut camera = lock_data().cameras[&id].snapshot.clone();
    let result = update(&mut camera, runs.as_deref(), &id);
    lock_data()
        .cameras
        .get_mut(&id)
        .expect("slot retained through upload")
        .snapshot = camera;
    result
}

#[cfg(test)]
mod tests {
    use std::{
        sync::mpsc,
        thread,
        time::{Duration, Instant},
    };

    use super::*;
    use crate::companion::{Frame, Sample};

    fn frame(sequence: u64) -> Sample<Arc<Frame>> {
        Sample {
            received: Instant::now(),
            value: Arc::new(Frame {
                sequence,
                width: 1,
                height: 1,
                rgba: vec![0; 4],
            }),
        }
    }

    fn sequence(camera: &Camera) -> u64 {
        camera.frame.as_ref().unwrap().value.sequence
    }

    #[test]
    fn pending_recording_write_keeps_the_previous_sample_readable() {
        let data = &Mutex::new(Data::default());
        store(data, "front".into(), |camera, _, _| {
            camera.frame = Some(frame(1));
            Ok(StatusCode::NO_CONTENT)
        })
        .unwrap();

        thread::scope(|scope| {
            let (writing, started) = mpsc::channel();
            let (release, proceed) = mpsc::channel();
            let upload = scope.spawn(move || {
                store(data, "front".into(), |camera, _, _| {
                    camera.frame = Some(frame(2));
                    writing.send(()).unwrap();
                    proceed.recv_timeout(Duration::from_secs(5)).unwrap();
                    Ok(StatusCode::NO_CONTENT)
                })
            });
            started.recv_timeout(Duration::from_secs(5)).unwrap();

            let snapshots = data.try_lock().unwrap().camera_snapshots();
            assert_eq!(sequence(&snapshots["front"]), 1);
            store(data, "back".into(), |camera, _, _| {
                camera.frame = Some(frame(3));
                Ok(StatusCode::NO_CONTENT)
            })
            .unwrap();
            release.send(()).unwrap();
            upload.join().unwrap().unwrap();

            let snapshots = data.lock().unwrap().camera_snapshots();
            assert_eq!(sequence(&snapshots["front"]), 2);
            assert_eq!(sequence(&snapshots["back"]), 3);
        });
    }
}
