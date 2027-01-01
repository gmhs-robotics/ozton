//! A bounded, memory-only inspection window independent of the session writer.
use std::{
    io,
    sync::{mpsc, Arc, Mutex},
    thread,
};

mod live_scene;
mod preview {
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
}

mod simulation {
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
}
mod window {
    use std::{
        collections::{BTreeMap, VecDeque},
        sync::Arc,
    };

    use ozton_log::Packet;

    use super::{Checkpoint, View};
    use crate::log::{Row, Session};

    const VIEW_ROWS: usize = 120_000;
    const PATH_ROWS: usize = 256;
    const RANGE_STREAMS: usize = 24;

    #[derive(Default)]
    pub(super) struct Window {
        rows: VecDeque<Row>,
        registration: Option<Row>,
        path: Vec<Row>,
        range_setup: BTreeMap<String, Row>,
        clock_origin: Option<Row>,
        stream_sources: BTreeMap<ozton_log::StreamId, Vec<Row>>,
        other_recording_headers: BTreeMap<ozton_log::StreamId, Row>,
        total: usize,
    }

    impl Window {
        pub fn push(&mut self, packet: &Packet) {
            self.total += 1;
            let row = Row::from_packet(packet, self.total);
            if let Some(timestamp) = row.timestamp_us {
                if self
                    .clock_origin
                    .as_ref()
                    .and_then(|first| first.timestamp_us)
                    .is_none_or(|first| timestamp < first)
                {
                    self.clock_origin = Some(row.clone());
                }
            }
            match row.kind.as_str() {
                ozton_log::Source::KIND => {
                    let declarations = self.stream_sources.entry(row.stream_id).or_default();
                    if declarations.len() < 2
                        && !declarations.iter().any(|decl| {
                            decl.text("category") == row.text("category")
                                && decl.timestamp_us == row.timestamp_us
                        })
                    {
                        declarations.push(row.clone());
                    }
                }
                "STREAM_CONTEXT" => {
                    self.other_recording_headers
                        .entry(row.stream_id)
                        .or_insert_with(|| row.clone());
                }
                "LOCALIZATION_REGISTER" => {
                    self.registration = Some(row.clone());
                    self.path.clear();
                }
                "PATH_PLAN" | "MOTION_TARGET" => {
                    self.path.clear();
                    self.path.push(row.clone());
                }
                "PATH_SAMPLE" if self.path.len() < PATH_ROWS => self.path.push(row.clone()),
                "DISTANCE_PACKET" if self.range_setup.len() < RANGE_STREAMS => {
                    self.range_setup
                        .entry(row.identity())
                        .or_insert_with(|| row.clone());
                }
                _ => {}
            }
            if self.rows.len() == VIEW_ROWS {
                self.rows.pop_front();
            }
            self.rows.push_back(row);
        }

        pub fn snapshot(&self, checkpoint: Checkpoint) -> View {
            let first_line = self.rows.front().map_or(0, |r| r.line);
            let mut rows: Vec<_> = self
                .registration
                .iter()
                .chain(&self.path)
                .chain(self.range_setup.values())
                .chain(&self.clock_origin)
                .chain(self.other_recording_headers.values())
                .chain(self.stream_sources.values().flatten())
                .filter(|r| r.line < first_line)
                .cloned()
                .collect();
            rows.sort_by_key(|r| r.line);
            rows.dedup_by_key(|r| r.line);
            rows.extend(self.rows.iter().cloned());
            let session = Arc::new(Session::from_rows(rows, checkpoint.rejected as usize));
            let report = Arc::new(ozton_analysis::analysis::summary(&session));
            View {
                rows: self.total as u64,
                bytes: checkpoint.stored,

                session,
                report,
                live_scene: None,
            }
        }
    }
}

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
