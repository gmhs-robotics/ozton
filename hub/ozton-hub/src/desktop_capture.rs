//! A recording writer and a background inspector that follows its flushed bytes.

use std::{
    fs::File,
    io,
    path::Path,
    sync::{Arc, Condvar, Mutex},
    thread::{self, JoinHandle},
    time::Duration,
};

use ozton_analysis::log::RecordingFile;
use ozton_log as wire;

mod live_scene;
mod reader;
mod window;

#[derive(Clone, Default)]
pub struct View {
    pub rows: u64,
    pub bytes: u64,
    pub session: Arc<crate::log::Session>,
    pub report: Arc<serde_json::Value>,
    pub live_scene: Option<Arc<crate::log::Session>>,
}

// Playback and diagnostic plots can coalesce updates independently of the live scene.
const SIM_HISTORY_INTERVAL: Duration = Duration::from_millis(250);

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

pub(super) struct Recording {
    file: RecordingFile,
    written: Checkpoint,
    publication: Publication,
    inspectors: Vec<JoinHandle<io::Result<()>>>,
    source: &'static str,
}

impl Recording {
    pub fn open(
        path: &Path,
        view: Arc<Mutex<Arc<View>>>,
        source: &'static str,
        metadata_frames: &[u8],
    ) -> io::Result<Self> {
        Self::start(path, view, source, metadata_frames, false)
    }

    pub fn open_simulation(
        path: &Path,
        view: Arc<Mutex<Arc<View>>>,
        metadata_frames: &[u8],
    ) -> io::Result<Self> {
        Self::start(path, view, "sim", metadata_frames, true)
    }

    fn start(
        path: &Path,
        view: Arc<Mutex<Arc<View>>>,
        source: &'static str,
        metadata_frames: &[u8],
        simulation: bool,
    ) -> io::Result<Self> {
        let file = if simulation {
            RecordingFile::compact(path, metadata_frames)?
        } else {
            RecordingFile::create(path, metadata_frames)?
        };
        let stored = file.committed_bytes();
        let mut recording = Self {
            file,
            written: Checkpoint {
                bytes: (wire::FILE_HEADER.len() + metadata_frames.len()) as u64,
                stored,
                rejected: 0,
            },
            publication: Publication::default(),
            inspectors: Vec::new(),
            source,
        };
        let interval = if simulation {
            SIM_HISTORY_INTERVAL
        } else {
            Duration::ZERO
        };
        recording.spawn_reader(path, "history", {
            let view = Arc::clone(&view);
            move |reader, progress| reader::follow(reader, progress, view, interval)
        })?;
        if simulation {
            recording.spawn_reader(path, "scene", move |reader, progress| {
                reader::follow_scene(reader, progress, view)
            })?;
        }
        Ok(recording)
    }

    fn spawn_reader(
        &mut self,
        path: &Path,
        role: &'static str,
        run: impl FnOnce(File, Publication) -> io::Result<()> + Send + 'static,
    ) -> io::Result<()> {
        // Each reader needs its own file offset.
        let reader = File::open(path)?;
        let progress = Arc::clone(&self.publication);
        let recorded_path = path.to_path_buf();
        let source = self.source;
        self.inspectors.push(
            thread::Builder::new()
                .name(format!("ozton-{source}-{role}"))
                .spawn(move || {
                    run(reader, progress).inspect_err(|error| {
                        crate::desktop_journal::event(
                            "ERROR",
                            source,
                            format!("reading {role} of {}: {error}", recorded_path.display()),
                        );
                    })
                })?,
        );
        Ok(())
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
        self.written.bytes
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
        self.close_readers();
        for inspector in self.inspectors.drain(..) {
            let read = inspector
                .join()
                .unwrap_or_else(|_| Err(io::Error::other("recording reader panicked")));
            result = result.and(read);
        }
        result
    }

    fn close_readers(&self) {
        let (progress, changed) = &*self.publication;
        progress.lock().unwrap().closed = true;
        changed.notify_all();
    }
}

impl Drop for Recording {
    fn drop(&mut self) {
        if !self.inspectors.is_empty() {
            if let Err(error) = self.sync() {
                crate::desktop_journal::event(
                    "ERROR",
                    self.source,
                    format!("final recording checkpoint: {error}"),
                );
            }
            self.close_readers();
        }
    }
}

#[cfg(test)]
mod tests;
