//! Serialize uploads per publisher while readers use the last committed snapshot.
use std::{
    collections::BTreeMap,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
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
            // Only explicit revocation can retire a slot during an upload.
            slot.snapshot.active()
                || slot.snapshot.recording_enabled()
                || Arc::strong_count(&slot.writer) > 1
        });
    }

    pub(super) fn camera_snapshots(&mut self) -> BTreeMap<String, Camera> {
        self.prune_cameras();
        self.cameras
            .iter()
            .filter(|(_, slot)| slot.snapshot.active() || slot.snapshot.recording_enabled())
            .map(|(id, slot)| (id.clone(), slot.snapshot.clone()))
            .collect()
    }
}

pub(super) fn store(
    data: &Mutex<Data>,
    id: String,
    revoked: Option<&AtomicBool>,
    update: impl FnOnce(&mut Camera, &str) -> Result<StatusCode, StatusCode>,
) -> Result<StatusCode, StatusCode> {
    let lock_data = || data.lock().expect("companion data lock poisoned");
    let writer = {
        let mut data = lock_data();
        // A request may have authenticated before revocation and finished uploading after it.
        if revoked.is_some_and(|flag| flag.load(Ordering::Acquire)) {
            return Err(StatusCode::UNAUTHORIZED);
        }
        data.prune_cameras();
        if data.cameras.len() >= MAX_CAMERAS && !data.cameras.contains_key(&id) {
            return Err(StatusCode::TOO_MANY_REQUESTS);
        }
        let slot = data.cameras.entry(id.clone()).or_default();
        Arc::clone(&slot.writer)
    };

    let _writing = writer
        .lock()
        .expect("companion camera writer lock poisoned");
    let current = |slot: &&mut CameraSlot| Arc::ptr_eq(&slot.writer, &writer);
    let mut camera = lock_data()
        .cameras
        .get_mut(&id)
        .filter(current)
        .ok_or(StatusCode::UNAUTHORIZED)?
        .snapshot
        .clone();
    let result = update(&mut camera, &id);
    lock_data()
        .cameras
        .get_mut(&id)
        .filter(current)
        .ok_or(StatusCode::UNAUTHORIZED)?
        .snapshot = camera;
    result
}
