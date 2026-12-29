use std::sync::{
    atomic::{AtomicBool, Ordering},
    Arc, Mutex,
};

use ozton_simulator::protocol::LiveScene;

/// The viewport requests a sample when drawing and uses the latest completed
/// response. Slow IPC can coalesce requests without blocking the renderer.
#[derive(Default)]
pub(crate) struct LiveViewport {
    requested: AtomicBool,
    latest: Mutex<Option<Arc<LiveScene>>>,
}

impl LiveViewport {
    pub fn sample(&self) -> Option<Arc<LiveScene>> {
        self.requested.store(true, Ordering::Relaxed);
        self.latest.lock().unwrap().clone()
    }

    pub(super) fn take_request(&self) -> bool {
        self.requested.swap(false, Ordering::Relaxed)
    }

    pub(super) fn receive(&self, body: &[u8]) {
        if let Some(scene) = LiveScene::decode(body) {
            *self.latest.lock().unwrap() = Some(Arc::new(scene));
        }
    }
}
