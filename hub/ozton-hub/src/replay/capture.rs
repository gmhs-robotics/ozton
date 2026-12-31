//! A bounded, memory-only inspection window independent of the session writer.
use std::{
    io,
    sync::{mpsc, Arc, Mutex},
    thread,
};

mod live_scene;
mod preview;

mod simulation;
mod window;

pub(crate) use preview::Preview;
pub(crate) use simulation::SimulationHistory;

#[derive(Clone, Default)]
pub struct View {
    pub rows: u64,

    pub bytes: u64,
    pub session: Arc<crate::log::Session>,
    pub report: Arc<serde_json::Value>,
    pub live_scene: Option<Arc<crate::log::Session>>,
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
struct Checkpoint {
    stored: u64,
    rejected: u64,
}

pub(crate) struct History {
    sender: Option<mpsc::SyncSender<(Vec<u8>, Checkpoint)>>,
    worker: Option<thread::JoinHandle<()>>,
    pending: Vec<u8>,
    progress: Checkpoint,
}

impl History {
    pub fn open(view: Arc<Mutex<Arc<View>>>, metadata: &[u8]) -> io::Result<Self> {
        let (sender, receiver) = mpsc::sync_channel::<(Vec<u8>, Checkpoint)>(1);
        let worker = thread::Builder::new()
            .name("ozton-live-history".into())
            .spawn(move || {
                let mut window = window::Window::default();
                let mut decoder = ozton_log::Decoder::default();
                for (frames, checkpoint) in receiver {
                    decoder.push(&frames);
                    for packet in decoder.by_ref() {
                        window.push(&packet);
                    }
                    let mut next = window.snapshot(checkpoint);
                    let mut current = view.lock().unwrap_or_else(|error| error.into_inner());
                    next.live_scene.clone_from(&current.live_scene);
                    let old = std::mem::replace(&mut *current, Arc::new(next));
                    drop(current);
                    drop(old);
                }
            })?;
        Ok(Self {
            sender: Some(sender),
            worker: Some(worker),
            pending: metadata.to_vec(),
            progress: Checkpoint::default(),
        })
    }

    pub fn append(&mut self, frames: &[u8]) -> io::Result<()> {
        self.progress.stored += frames.len() as u64;
        if self.pending.len() + frames.len() > 4 * 1024 * 1024 {
            self.publish()?;
        }
        self.pending.extend_from_slice(frames);
        Ok(())
    }

    pub fn bytes(&self) -> u64 {
        self.progress.stored
    }
    pub fn set_rejected(&mut self, rejected: u64) {
        self.progress.rejected = rejected;
    }
    pub fn publish(&mut self) -> io::Result<()> {
        if self.pending.is_empty() {
            return Ok(());
        }
        let sender = self
            .sender
            .as_ref()
            .ok_or_else(|| io::Error::other("History closed"))?;
        let batch = (std::mem::take(&mut self.pending), self.progress);
        match sender.try_send(batch) {
            Ok(()) => Ok(()),
            Err(mpsc::TrySendError::Full((bytes, _))) => {
                if bytes.len() < 4 * 1024 * 1024 {
                    self.pending = bytes;
                } else {
                    self.progress.rejected += 1;
                }
                Ok(())
            }
            Err(mpsc::TrySendError::Disconnected(_)) => {
                Err(io::Error::other("History worker stopped"))
            }
        }
    }
    pub fn finish(&mut self) -> io::Result<()> {
        if let Some(sender) = self.sender.take() {
            if !self.pending.is_empty() {
                sender
                    .send((std::mem::take(&mut self.pending), self.progress))
                    .map_err(|_| io::Error::other("History worker stopped"))?;
            }
        }
        if let Some(worker) = self.worker.take() {
            worker
                .join()
                .map_err(|_| io::Error::other("History worker failed"))?;
        }
        Ok(())
    }
}
