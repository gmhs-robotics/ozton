//! A recording writer and a background inspector that follows its flushed bytes.

use std::{
    fs::File,
    io::{self, Read},
    path::Path,
    sync::{Arc, Condvar, Mutex},
    thread::{self, JoinHandle},
};

use ozton_analysis::log::RecordingFile;
use ozton_log::{self as wire, Decoder};

mod window;
use window::Window;

#[derive(Default)]
pub struct View {
    pub rows: u64,
    pub bytes: u64,
    pub rejected: u64,
    pub session: Arc<crate::log::Session>,
    pub report: Arc<serde_json::Value>,
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
struct Checkpoint {
    bytes: u64,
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
    inspector: Option<JoinHandle<()>>,
    source: &'static str,
}

impl Recording {
    pub fn open(
        path: &Path,
        view: Arc<Mutex<Arc<View>>>,
        source: &'static str,
        metadata_frames: &[u8],
    ) -> io::Result<Self> {
        let file = RecordingFile::create(path, metadata_frames)?;
        // The inspector needs its own file offset. Cloning the writer handle shares its offset.
        let reader = File::open(path)?;
        let publication = Publication::default();
        let progress = Arc::clone(&publication);
        let recorded_path = path.to_path_buf();
        let inspector = thread::Builder::new()
            .name(format!("ozton-{source}-inspector"))
            .spawn(move || {
                if let Err(error) = follow(reader, progress, view) {
                    crate::desktop_journal::event(
                        "ERROR",
                        source,
                        format!("inspecting {}: {error}", recorded_path.display()),
                    );
                }
            })?;
        Ok(Self {
            file,
            written: Checkpoint {
                bytes: (wire::FILE_HEADER.len() + metadata_frames.len()) as u64,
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

    fn notify(&self) {
        let (progress, changed) = &*self.publication;
        let mut progress = progress.lock().unwrap();
        if progress.latest != self.written {
            progress.latest = self.written;
            changed.notify_one();
        }
    }

    pub fn sync(&mut self) -> io::Result<()> {
        self.publish()?;
        self.file.sync()
    }

    pub fn finish(&mut self) -> io::Result<()> {
        let result = self.sync();
        self.close_inspector();
        if let Some(inspector) = self.inspector.take() {
            let _ = inspector.join();
        }
        result
    }

    fn close_inspector(&self) {
        let (progress, changed) = &*self.publication;
        progress.lock().unwrap().closed = true;
        changed.notify_one();
    }
}

impl Drop for Recording {
    fn drop(&mut self) {
        if self.inspector.is_some() {
            if let Err(error) = self.sync() {
                crate::desktop_journal::event(
                    "ERROR",
                    self.source,
                    format!("final recording checkpoint: {error}"),
                );
            }
            self.close_inspector();
        }
    }
}

fn follow(
    mut reader: File,
    publication: Publication,
    view: Arc<Mutex<Arc<View>>>,
) -> io::Result<()> {
    let mut header = [0; wire::FILE_HEADER.len()];
    reader.read_exact(&mut header)?;
    if header != *wire::FILE_HEADER {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "invalid OZLOG header",
        ));
    }
    let mut published = Checkpoint::default();
    let mut offset = header.len() as u64;
    let mut decoder = Decoder::default();
    let mut history = Window::default();
    let mut buffer = [0; 16 * 1024];
    let (progress, changed) = &*publication;
    loop {
        let state = changed
            .wait_while(progress.lock().unwrap(), |p| {
                !p.closed && p.latest == published
            })
            .unwrap();
        let (checkpoint, closed) = (state.latest, state.closed);
        drop(state);

        if checkpoint != published {
            while offset < checkpoint.bytes {
                let len = (checkpoint.bytes - offset).min(buffer.len() as u64) as usize;
                reader.read_exact(&mut buffer[..len])?;
                offset += len as u64;
                decoder.push(&buffer[..len]);
                for packet in decoder.by_ref() {
                    history.push(&packet);
                }
            }
            if decoder.discarded_bytes() != 0 || decoder.trailing() {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "invalid OZLOG frame",
                ));
            }
            let next = Arc::new(history.snapshot(checkpoint));
            let old = std::mem::replace(&mut *view.lock().unwrap(), next);
            drop(old);
            published = checkpoint;
        }
        if closed {
            return Ok(());
        }
    }
}

#[cfg(test)]
mod tests;
