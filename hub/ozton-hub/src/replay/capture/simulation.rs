//! Keep scene decoding and history updates off the simulator command path.
use std::{
    io,
    sync::{mpsc, Arc, Mutex},
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use super::{preview::Preview, History, View};

// Coalesce history rebuilds independently of the live scene.
const HISTORY_INTERVAL: Duration = Duration::from_millis(250);

#[derive(Default)]
struct Batch {
    frames: Vec<u8>,
    rejected: u64,
}

pub(crate) struct SimulationHistory {
    pending: Batch,
    sender: Option<mpsc::SyncSender<Batch>>,
    worker: Option<JoinHandle<io::Result<()>>>,
}

impl SimulationHistory {
    pub fn open(view: Arc<Mutex<Arc<View>>>, metadata: &[u8]) -> io::Result<Self> {
        let mut history = History::open(Arc::clone(&view), metadata)?;
        let mut preview = Preview::new(view, metadata);
        let (sender, receiver) = mpsc::sync_channel::<Batch>(1);
        let worker = thread::Builder::new()
            .name("ozton-sim-history".into())
            .spawn(move || {
                let mut last_checkpoint = Instant::now();
                for batch in receiver {
                    preview.append(&batch.frames);
                    preview.publish();
                    history.set_rejected(batch.rejected);
                    history.append(&batch.frames)?;
                    if last_checkpoint.elapsed() >= HISTORY_INTERVAL {
                        history.publish()?;
                        last_checkpoint = Instant::now();
                    }
                }
                history.finish()?;
                preview.publish();
                Ok(())
            })?;
        Ok(Self {
            pending: Batch::default(),
            sender: Some(sender),
            worker: Some(worker),
        })
    }

    pub fn set_rejected(&mut self, count: u64) {
        self.pending.rejected = count;
    }

    pub fn append(&mut self, frames: &[u8]) -> io::Result<()> {
        // Keep bursts bounded even when the simulator runs faster than real time.
        // Never split one incoming group of native records.
        if !self.pending.frames.is_empty()
            && self.pending.frames.len() + frames.len()
                > ozton_analysis::log::RecordingFile::COMPACT_BLOCK_BYTES
        {
            self.publish()?;
        }
        self.pending.frames.extend_from_slice(frames);
        Ok(())
    }

    pub fn publish(&mut self) -> io::Result<()> {
        let batch = Batch {
            frames: std::mem::take(&mut self.pending.frames),
            rejected: self.pending.rejected,
        };
        let Some(sender) = &self.sender else {
            return Err(io::Error::other("Simulator preview is already closed"));
        };
        if sender.send(batch).is_err() {
            self.join()?;
            return Err(io::Error::other("Simulator preview stopped early"));
        }
        Ok(())
    }

    fn join(&mut self) -> io::Result<()> {
        drop(self.sender.take());
        if let Some(worker) = self.worker.take() {
            worker
                .join()
                .map_err(|_| io::Error::other("Simulator preview worker panicked"))??;
        }
        Ok(())
    }

    pub fn finish(&mut self) -> io::Result<()> {
        self.publish()?;
        self.join()
    }
}

impl Drop for SimulationHistory {
    fn drop(&mut self) {
        if self.worker.is_some() {
            if let Err(error) = self.finish() {
                crate::app::journal::event("ERROR", "sim", format!("Closing preview: {error}"));
            }
        }
    }
}
