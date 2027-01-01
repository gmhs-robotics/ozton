use std::{
    collections::BTreeMap,
    num::NonZeroUsize,
    path::Path,
    sync::{
        mpsc::{self, SyncSender, TrySendError},
        Arc,
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use ozton_analysis::{
    log::{Row, Session},
    recording::{InputInfo, MixedInput, MixedWriter},
};

use crate::WorkspaceError;

type Initial = (usize, InputInfo, Arc<Session>);

enum Batch {
    Include(Box<Initial>),
    Observation(usize, Row),
    Frames(usize, std::time::Instant, Vec<u8>),
    Align(usize, ozton_analysis::synchronized::ClockSegment),
    Flush(mpsc::Sender<()>),
}

pub(super) struct Worker {
    tx: SyncSender<Batch>,
    task: JoinHandle<Result<(), String>>,
    last: BTreeMap<usize, Option<usize>>,
    failure: Option<&'static str>,
}

fn last_line(session: &Session) -> Option<usize> {
    session.rows.iter().map(|r| r.line).max()
}

impl Worker {
    pub(super) fn start(
        path: &Path,
        initial: Vec<Initial>,
        capacity: NonZeroUsize,
    ) -> Result<Self, WorkspaceError> {
        let file = MixedWriter::compact(path)?;
        let last = initial
            .iter()
            .map(|(index, _, session)| (*index, last_line(session)))
            .collect();
        let (tx, rx) = mpsc::sync_channel(capacity.get());
        let task = thread::Builder::new()
            .name("ozlog-capture".into())
            .spawn(move || run(file, initial, rx).map_err(|e| e.to_string()))?;
        Ok(Self {
            tx,
            task,
            last,
            failure: None,
        })
    }

    pub(super) fn include(
        &mut self,
        index: usize,
        info: InputInfo,
        session: Arc<Session>,
    ) -> Result<(), WorkspaceError> {
        if self.last.contains_key(&index) {
            return Err("Input already selected".into());
        }
        let last = last_line(&session);
        self.enqueue(Batch::Include(Box::new((index, info, session))))?;
        self.last.insert(index, last);
        Ok(())
    }

    pub(super) fn align(
        &mut self,
        index: usize,
        segment: ozton_analysis::synchronized::ClockSegment,
    ) -> Result<(), WorkspaceError> {
        if self.last.contains_key(&index) {
            self.enqueue(Batch::Align(index, segment))?;
        }
        Ok(())
    }

    pub(super) fn record(&mut self, index: usize, row: &Row) -> Result<(), WorkspaceError> {
        let Some(last) = self.last.get(&index) else {
            return Ok(());
        };
        if last.is_some_and(|line| line.checked_add(1) != Some(row.line)) {
            return self.fail("Capture input has a gap or repeated packet ordinal");
        }
        self.enqueue(Batch::Observation(index, row.clone()))?;
        self.last.insert(index, Some(row.line));
        Ok(())
    }

    pub(super) fn failed(&self) -> bool {
        self.failure.is_some() || self.task.is_finished()
    }

    pub(super) fn frames(&mut self, index: usize, frames: &[u8]) -> Result<(), WorkspaceError> {
        self.enqueue(Batch::Frames(
            index,
            std::time::Instant::now(),
            frames.to_vec(),
        ))
    }

    fn enqueue(&mut self, batch: Batch) -> Result<(), WorkspaceError> {
        if let Some(message) = self.failure {
            return Err(message.into());
        }
        match self.tx.try_send(batch) {
            Ok(()) => Ok(()),
            Err(TrySendError::Full(_)) => self.fail("Recording queue overflow"),
            Err(TrySendError::Disconnected(_)) => self.fail("Recording worker stopped"),
        }
    }

    fn fail(&mut self, reason: &'static str) -> Result<(), WorkspaceError> {
        Err((*self.failure.get_or_insert(reason)).into())
    }

    pub(super) fn checkpoint(&self) -> Result<mpsc::Receiver<()>, WorkspaceError> {
        if let Some(message) = self.failure {
            return Err(message.into());
        }
        let (tx, rx) = mpsc::channel();
        self.tx
            .try_send(Batch::Flush(tx))
            .map_err(|error| match error {
                TrySendError::Full(_) => "Checkpoint deferred because the recording queue is full",
                TrySendError::Disconnected(_) => "Recording worker stopped",
            })?;
        Ok(rx)
    }

    pub(super) fn stop(self) -> Result<(), WorkspaceError> {
        drop(self.tx);
        self.task
            .join()
            .map_err(|_| "Recording worker panicked")??;
        if let Some(message) = self.failure {
            return Err(message.into());
        }
        Ok(())
    }
}

fn run(
    mut file: MixedWriter,
    initial: Vec<Initial>,
    rx: mpsc::Receiver<Batch>,
) -> Result<(), WorkspaceError> {
    use ozton_analysis::synchronized::{ClockMap, ClockSegment};
    let mut inputs = BTreeMap::new();
    let mut clocks = BTreeMap::new();
    let mut native: BTreeMap<usize, (u64, i64)> = BTreeMap::new();
    let mut last: Option<(u64, std::time::Instant, i64)> = None;
    let mut epoch_start = None;
    let mut epoch_wall = None;

    // Bound the unwritten tail even for a sparse producer that goes idle.
    let mut initial = initial.into_iter();
    let mut flush_at: Option<Instant> = None;
    loop {
        let batch = if let Some(input) = initial.next() {
            Batch::Include(Box::new(input))
        } else if let Some(deadline) = flush_at {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                file.flush()?;
                flush_at = None;
                continue;
            }
            match rx.recv_timeout(remaining) {
                Ok(batch) => batch,
                Err(mpsc::RecvTimeoutError::Timeout) => continue,
                Err(mpsc::RecvTimeoutError::Disconnected) => break,
            }
        } else if let Ok(batch) = rx.recv() {
            batch
        } else {
            break;
        };
        flush_at.get_or_insert_with(|| Instant::now() + Duration::from_secs(1));
        match batch {
            Batch::Include(input) => {
                let (index, mut info, session) = *input;
                // A clean outer container cannot repair damage in the original input.
                info.source_integrity = info
                    .source_integrity
                    .filter(|original| original.is_damaged())
                    .or(session.recording_integrity)
                    .or(info.source_integrity);
                info.source_skipped = session.skipped;
                clocks.insert(index, (info.epoch, info.clock));
                let slot = file.append_input(&MixedInput {
                    info,
                    session: &session,
                })?;
                inputs.insert(index, slot);
                file.flush()?;
            }
            Batch::Frames(index, received, frames) => {
                let slot = *inputs.get(&index).ok_or("Unknown capture input")?;
                let Some((low, high)) = file.append_frames(slot, &frames)? else {
                    continue;
                };
                let Some(&(epoch, Some(clock))) = clocks.get(&index) else {
                    continue;
                };
                // An accelerated simulation can outrun wall time. A new epoch must
                // follow the last recorded event and preserve the actual pause.
                let micros = |start| {
                    i64::try_from(received.saturating_duration_since(start).as_micros())
                        .unwrap_or(i64::MAX)
                };
                let elapsed = micros(*epoch_wall.get_or_insert(received));
                if let Some((previous, arrival, end)) = last {
                    if epoch != previous {
                        epoch_start = Some(
                            clock
                                .first
                                .session_us
                                .max(end.saturating_add(micros(arrival))),
                        );
                        epoch_wall = Some(received);
                    }
                }
                let start = *epoch_start.get_or_insert(clock.first.session_us);
                let first = if epoch_wall == Some(received) {
                    start
                } else {
                    start.saturating_add(elapsed)
                };
                if let std::collections::btree_map::Entry::Vacant(entry) = native.entry(index) {
                    if clock.first.session_us != first {
                        let mut aligned = ClockMap::identity();
                        aligned.first.session_us = first;
                        file.align(
                            slot,
                            ClockSegment {
                                start_elapsed_us: 0,
                                clock: aligned,
                            },
                        )?;
                    }
                    entry.insert((low, first));
                }
                if let Some(&(origin, offset)) = native.get(&index) {
                    let end = offset.saturating_add(
                        i64::try_from(high.saturating_sub(origin)).unwrap_or(i64::MAX),
                    );
                    last = Some((
                        epoch,
                        received,
                        end.max(last.map_or(0, |(_, _, previous)| previous)),
                    ));
                }
            }
            Batch::Flush(ready) => {
                file.sync()?;
                flush_at = None;
                if ready.send(()).is_err() {
                    continue;
                }
            }
            Batch::Align(index, segment) => {
                let slot = inputs.get(&index).ok_or("Unknown capture input")?;
                file.align(*slot, segment)?;
            }
            Batch::Observation(index, row) => {
                let slot = inputs.get(&index).ok_or("Unknown capture input")?;
                file.append(*slot, &row)?;
            }
        }
    }
    file.finish()?;
    Ok(())
}

#[cfg(test)]
#[test]
fn overflow_is_terminal_even_if_the_queue_recovers() {
    let (tx, rx) = mpsc::sync_channel(1);
    let mut worker = Worker {
        tx,
        task: thread::spawn(|| Ok(())),
        last: BTreeMap::new(),
        failure: None,
    };
    let info = InputInfo::new("test", "robot", None);
    worker.include(0, info.clone(), Arc::default()).unwrap();
    let error = worker.include(1, info.clone(), Arc::default()).unwrap_err();
    assert!(error.to_string().contains("overflow"));
    rx.recv().unwrap();
    assert!(worker.include(1, info, Arc::default()).is_err());
    assert!(worker.stop().is_err());
}
