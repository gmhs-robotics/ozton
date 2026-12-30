use std::{
    collections::BTreeMap,
    num::NonZeroUsize,
    path::Path,
    sync::{
        mpsc::{self, SyncSender, TrySendError},
        Arc,
    },
    thread::{self, JoinHandle},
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
    Align(usize, ozton_analysis::synchronized::ClockSegment),
    Follow(usize, std::path::PathBuf, Option<u64>),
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
        let file = MixedWriter::create(path)?;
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

    pub(super) fn follow(
        &mut self,
        index: usize,
        path: std::path::PathBuf,
        end: Option<u64>,
    ) -> Result<(), WorkspaceError> {
        if self.last.get(&index) != Some(&None) {
            return Err("File capture needs an empty attached input".into());
        }
        self.enqueue(Batch::Follow(index, path, end))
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
    let mut inputs = BTreeMap::new();
    let mut readers = BTreeMap::new();
    for batch in initial
        .into_iter()
        .map(|input| Batch::Include(Box::new(input)))
        .chain(rx)
    {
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
                let slot = file.append_input(&MixedInput {
                    info,
                    session: &session,
                })?;
                inputs.insert(index, slot);
                file.flush()?;
            }
            Batch::Follow(index, path, end) => {
                let slot = *inputs.get(&index).ok_or("Unknown capture input")?;
                use std::collections::btree_map::Entry;
                let (opened, reader, line) = match readers.entry(index) {
                    Entry::Occupied(e) => e.into_mut(),
                    Entry::Vacant(e) => e.insert((
                        path.clone(),
                        ozton_analysis::log::Follower::open(std::fs::File::open(&path)?)?,
                        0usize,
                    )),
                };
                if *opened != path {
                    return Err("Capture input changed file during an epoch".into());
                }
                reader.through(end, |packet| {
                    *line += 1;
                    file.append(slot, &Row::from_packet(packet, *line))
                })?;
                file.flush()?;
            }
            Batch::Flush(ready) => {
                file.flush()?;
                let _ = ready.send(());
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
