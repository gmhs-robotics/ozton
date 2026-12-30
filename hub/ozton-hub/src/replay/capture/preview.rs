//! Live rendering consumes the same frames as the recorder without waiting for disk.
use std::sync::{Arc, Mutex};

use ozton_log::Decoder;

use super::{live_scene::LiveScene, View};

pub(crate) struct Preview {
    view: Arc<Mutex<Arc<View>>>,
    decoder: Decoder,
    scene: LiveScene,
    line: usize,
    published: usize,
}

impl Preview {
    pub fn new(view: Arc<Mutex<Arc<View>>>, metadata: &[u8]) -> Self {
        let mut preview = Self {
            view,
            decoder: Decoder::default(),
            scene: LiveScene::default(),
            line: 0,
            published: 0,
        };
        preview.append(metadata);
        preview
    }

    pub fn append(&mut self, frames: &[u8]) {
        self.decoder.push(frames);
        for packet in self.decoder.by_ref() {
            self.line += 1;
            self.scene.push(&packet, self.line);
        }
    }

    /// USB already validated this packet while removing the transport envelope.
    pub fn push_usb(&mut self, packet: &ozton_log::Packet) {
        self.line += 1;
        self.scene.push_usb(packet, self.line);
    }

    pub fn publish(&mut self) {
        if self.published == self.line {
            return;
        }
        let session = Arc::new(self.scene.session());
        // An inspector reading the old view must never stall controller I/O.
        // The next update will include any sparse changes since that view.
        if let Ok(mut view) = self.view.try_lock() {
            let old = Arc::make_mut(&mut view).live_scene.replace(session);
            self.published = self.line;
            drop(view);
            drop(old);
        }
    }
}
