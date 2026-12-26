use std::{
    fs,
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc, Arc,
    },
};

use ozton_analysis::log;

use super::Loaded;

pub(crate) enum StreamUpdate {
    Snapshot {
        run: Arc<Loaded>,
        bytes_read: u64,
        total_bytes: u64,
        complete: bool,
    },
    Failed(String),
}

pub(crate) enum StreamPoll {
    None,
    Updated { run: Arc<Loaded>, complete: bool },
    Failed(String),
}

pub(crate) struct StreamingRun {
    cancel: Arc<AtomicBool>,
    receiver: mpsc::Receiver<StreamUpdate>,
    pub bytes_read: u64,
    pub total_bytes: u64,
    pub autoplay: bool,
    pub received_data: bool,
}

impl StreamingRun {
    pub(crate) fn start(path: PathBuf, autoplay: bool) -> Self {
        let cancel = Arc::new(AtomicBool::new(false));
        let worker_cancel = Arc::clone(&cancel);
        let total_bytes = fs::metadata(&path).map(|m| m.len()).unwrap_or(0);
        let (sender, receiver) = mpsc::sync_channel(1);
        std::thread::spawn(move || {
            let mut sent_final = false;
            let result = log::read_streaming(&path, &worker_cancel, |sessions, progress| {
                if worker_cancel.load(Ordering::Relaxed) {
                    return;
                }
                if progress.complete {
                    sent_final = true;
                    match Loaded::from_complete(path.clone(), sessions) {
                        Ok(run) => {
                            let _ = sender.send(StreamUpdate::Snapshot {
                                run: Arc::new(run),
                                bytes_read: progress.bytes_read,
                                total_bytes: progress.total_bytes,
                                complete: true,
                            });
                        }
                        Err(error) => {
                            let _ = sender.send(StreamUpdate::Failed(error));
                        }
                    }
                } else if sessions.iter().any(|session| !session.rows.is_empty()) {
                    let run = Loaded::from_partial(path.clone(), sessions);
                    let _ = sender.try_send(StreamUpdate::Snapshot {
                        run: Arc::new(run),
                        bytes_read: progress.bytes_read,
                        total_bytes: progress.total_bytes,
                        complete: false,
                    });
                }
            });
            if let Err(error) = result {
                if !worker_cancel.load(Ordering::Relaxed) {
                    let _ =
                        sender.send(StreamUpdate::Failed(format!("{}: {error}", path.display())));
                }
            } else if !sent_final && !worker_cancel.load(Ordering::Relaxed) {
                let _ = sender.send(StreamUpdate::Failed(format!(
                    "{}: No complete records found",
                    path.display()
                )));
            }
        });
        Self {
            cancel,
            receiver,
            bytes_read: 0,
            total_bytes,
            autoplay,
            received_data: false,
        }
    }

    #[cfg(test)]
    pub(crate) fn from_parts(
        cancel: Arc<AtomicBool>,
        receiver: mpsc::Receiver<StreamUpdate>,
        total_bytes: u64,
        autoplay: bool,
    ) -> Self {
        Self {
            cancel,
            receiver,
            bytes_read: 0,
            total_bytes,
            autoplay,
            received_data: false,
        }
    }

    pub(crate) fn cancel(&self) {
        self.cancel.store(true, Ordering::Relaxed);
    }

    /// Drains all queued snapshots, retaining only the latest so the UI never falls behind.
    pub(crate) fn poll(&mut self) -> StreamPoll {
        let mut latest: Option<(Arc<Loaded>, u64, u64, bool)> = None;
        loop {
            match self.receiver.try_recv() {
                Ok(StreamUpdate::Snapshot {
                    run,
                    bytes_read,
                    total_bytes,
                    complete,
                }) => {
                    latest = Some((run, bytes_read, total_bytes, complete));
                    if complete {
                        break;
                    }
                }
                Ok(StreamUpdate::Failed(error)) => return StreamPoll::Failed(error),
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => {
                    if let Some((run, bytes_read, total_bytes, true)) = latest {
                        self.bytes_read = bytes_read;
                        self.total_bytes = total_bytes;
                        return StreamPoll::Updated {
                            run,
                            complete: true,
                        };
                    }
                    return StreamPoll::Failed("Recording loader stopped".into());
                }
            }
        }
        if let Some((run, bytes_read, total_bytes, complete)) = latest {
            self.bytes_read = bytes_read;
            self.total_bytes = total_bytes;
            return StreamPoll::Updated { run, complete };
        }
        StreamPoll::None
    }
}

impl Drop for StreamingRun {
    fn drop(&mut self) {
        self.cancel();
    }
}
