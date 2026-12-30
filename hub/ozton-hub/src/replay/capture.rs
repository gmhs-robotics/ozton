//! A recording writer and a background inspector that follows its flushed bytes.

use std::{
    fs::File,
    io,
    path::Path,
    sync::{Arc, Condvar, Mutex},
    thread::{self, JoinHandle},
};

use ozton_analysis::log::RecordingFile;
use ozton_log as wire;

mod live_scene;
mod preview;
mod reader;
mod simulation;
mod window;

pub(crate) use preview::Preview;
pub(crate) use simulation::SimulationRecording;

#[derive(Clone, Default)]
pub struct View {
    pub rows: u64,
    pub native_bytes: u64,
    pub bytes: u64,
    pub session: Arc<crate::log::Session>,
    pub report: Arc<serde_json::Value>,
    pub live_scene: Option<Arc<crate::log::Session>>,
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
struct Checkpoint {
    bytes: u64,
    stored: u64,
    rejected: u64,
}

#[derive(Default)]
struct Progress {
    latest: Checkpoint,
    closed: bool,
}

type Publication = Arc<(Mutex<Progress>, Condvar)>;

pub(crate) struct Recording {
    file: RecordingFile,
    written: Checkpoint,
    publication: Publication,
    inspector: Option<JoinHandle<io::Result<()>>>,
    source: &'static str,
}

impl Recording {
    pub fn open(
        path: &Path,
        view: Arc<Mutex<Arc<View>>>,
        source: &'static str,
        metadata_frames: &[u8],
    ) -> io::Result<Self> {
        let file = RecordingFile::compact(path, metadata_frames)?;
        let stored = file.committed_bytes();
        let publication = Publication::default();
        let reader = File::open(path)?;
        let progress = Arc::clone(&publication);
        let recorded_path = path.to_path_buf();
        let inspector = thread::Builder::new()
            .name(format!("ozton-{source}-history"))
            .spawn(move || {
                reader::follow(reader, progress, view).inspect_err(|error| {
                    crate::app::journal::event(
                        "ERROR",
                        source,
                        format!("reading history of {}: {error}", recorded_path.display()),
                    );
                })
            })?;
        Ok(Self {
            file,
            written: Checkpoint {
                bytes: (wire::FILE_HEADER.len() + metadata_frames.len()) as u64,
                stored,
                rejected: 0,
            },
            publication,
            inspector: Some(inspector),
            source,
        })
    }

    pub fn append(&mut self, frames: &[u8]) -> io::Result<()> {
        self.file.append(frames)?;
        self.written.bytes += frames.len() as u64;
        Ok(())
    }

    pub fn append_now(&mut self, frames: &[u8]) -> io::Result<()> {
        self.file.append_now(frames)?;
        self.written.bytes += frames.len() as u64;
        self.notify();
        Ok(())
    }

    pub fn bytes(&self) -> u64 {
        self.file.committed_bytes()
    }

    pub fn set_rejected(&mut self, rejected: u64) {
        self.written.rejected = rejected;
    }

    pub fn publish(&mut self) -> io::Result<()> {
        self.file.flush()?;
        self.notify();
        Ok(())
    }

    fn notify(&mut self) {
        self.written.stored = self.file.committed_bytes();
        let (progress, changed) = &*self.publication;
        let mut progress = progress.lock().unwrap();
        if progress.latest != self.written {
            progress.latest = self.written;
            changed.notify_all();
        }
    }

    pub fn sync(&mut self) -> io::Result<()> {
        self.publish()?;
        self.file.sync()
    }

    pub fn finish(&mut self) -> io::Result<()> {
        let mut result = self.sync();
        self.close_reader();
        if let Some(inspector) = self.inspector.take() {
            let read = inspector
                .join()
                .unwrap_or_else(|_| Err(io::Error::other("recording reader panicked")));
            result = result.and(read);
        }
        result
    }

    fn close_reader(&self) {
        let (progress, changed) = &*self.publication;
        progress.lock().unwrap().closed = true;
        changed.notify_all();
    }
}

impl Drop for Recording {
    fn drop(&mut self) {
        if self.inspector.is_some() {
            if let Err(error) = self.sync() {
                crate::app::journal::event(
                    "ERROR",
                    self.source,
                    format!("final recording checkpoint: {error}"),
                );
            }
            self.close_reader();
        }
    }
}
