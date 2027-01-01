//! Project-scoped live inputs. An input publishes bounded immutable view windows
//! independently of the reliable, arrival-ordered stream sent to disk.
use std::{
    collections::BTreeSet,
    num::NonZeroUsize,
    path::{Path, PathBuf},
    sync::{Arc, RwLock},
};

use ozton_analysis::{
    log::{Row, Session},
    synchronized::SynchronizedSession,
};

use crate::WorkspaceError;

mod worker;
pub use ozton_analysis::recording::{save_mixed, InputInfo, MixedInput, MixedWriter};
use worker::Worker;

#[derive(Clone)]
pub struct InputHandle {
    owner: Arc<()>,
    index: usize,
}

#[derive(Clone, Default)]
pub struct Subscription(Arc<RwLock<Arc<SynchronizedSession>>>);

impl Subscription {
    /// Readers hold the previous snapshot for as long as needed. No event backlog.
    pub fn latest(&self) -> Arc<SynchronizedSession> {
        self.0.read().unwrap_or_else(|e| e.into_inner()).clone()
    }
}

pub struct SessionOwner {
    project: PathBuf,
    identity: Arc<()>,
    disconnected: BTreeSet<usize>,
    inputs: Vec<(InputInfo, Arc<Session>)>,
    view: Subscription,
    recording: Option<Worker>,
}

impl SessionOwner {
    pub fn new(project: &Path) -> Result<Self, WorkspaceError> {
        Ok(Self {
            project: project.canonicalize()?,
            identity: Arc::new(()),
            disconnected: BTreeSet::new(),
            inputs: Vec::new(),
            view: Subscription::default(),
            recording: None,
        })
    }

    pub fn subscribe(&self) -> Subscription {
        self.view.clone()
    }

    /// A reconnect is a new attachment. Keep the previous epoch available for replay.
    pub fn attach(
        &mut self,
        info: InputInfo,
        session: Arc<Session>,
    ) -> Result<InputHandle, WorkspaceError> {
        info.validate()?;
        if self
            .inputs
            .iter()
            .any(|(other, _)| info.id == other.id && info.epoch == other.epoch)
        {
            return Err("Input already attached in this epoch".into());
        }
        let handle = InputHandle {
            owner: self.identity.clone(),
            index: self.inputs.len(),
        };
        self.inputs.push((info, session.clone()));
        if let Err(error) = self.publish(&handle, session) {
            self.inputs.pop();
            return Err(error);
        }
        Ok(handle)
    }

    fn index(&self, handle: &InputHandle) -> Result<usize, WorkspaceError> {
        if !Arc::ptr_eq(&self.identity, &handle.owner) {
            return Err("Input belongs to a different session".into());
        }
        if self.disconnected.contains(&handle.index) {
            return Err("Input disconnected".into());
        }
        Ok(handle.index)
    }

    /// Freeze the last snapshot and reject stale deliveries after a reconnect.
    pub fn disconnect(&mut self, handle: &InputHandle) -> Result<(), WorkspaceError> {
        let index = self.index(handle)?;
        self.disconnected.insert(index);
        Ok(())
    }

    /// Replace only this input's latest view, retaining no superseded windows.
    pub fn publish(
        &mut self,
        handle: &InputHandle,
        window: Arc<Session>,
    ) -> Result<(), WorkspaceError> {
        let index = self.index(handle)?;
        let (info, current) = &mut self.inputs[index];
        let mut next = self.view.latest();
        Arc::make_mut(&mut next).mount(info.clone(), String::new(), index, window.clone())?;
        *current = window;
        *self.view.0.write().unwrap_or_else(|e| e.into_inner()) = next;
        Ok(())
    }

    /// Begin with the retained context, then feed each newly arrived row via record().
    pub fn start(
        &mut self,
        selected: &[InputHandle],
        capacity: NonZeroUsize,
    ) -> Result<PathBuf, WorkspaceError> {
        if self.recording.is_some() || selected.is_empty() {
            return Err("Start one recording with at least one selected input".into());
        }
        let mut initial = Vec::new();
        for handle in selected {
            let index = self.index(handle)?;
            if initial.iter().any(|(i, _, _)| *i == index) {
                return Err("Duplicate capture selection".into());
            }
            let (info, session) = &self.inputs[index];
            initial.push((index, info.clone(), session.clone()));
        }
        let runs = crate::project::runs_dir(&self.project);
        std::fs::create_dir_all(&runs)?;
        let runs = runs.canonicalize()?;
        if runs == self.project || !runs.starts_with(&self.project) {
            return Err("Recording directory is outside the active project".into());
        }
        let prefix = match initial.as_slice() {
            [(_, info, _)] if info.id.starts_with("camera-") => "field-camera",
            [(_, info, _)] if info.id.starts_with("usb-") => "field-usb",
            [(_, info, _)] if info.id.starts_with("simulation-") => "field-simulation",
            _ => "field",
        };
        let source = prefix.strip_prefix("field-").unwrap_or("mixed");
        let revision = initial
            .iter()
            .flat_map(|(_, _, session)| &session.rows)
            .find(|row| row.kind == "BUILD")
            .map(|row| {
                crate::project::run_revision(row.text("commit"), row.text("tree") == "dirty")
            })
            .unwrap_or_else(|| "unknown".into());
        let dir = runs.join(source).join(revision);
        std::fs::create_dir_all(&dir)?;
        if !dir.canonicalize()?.starts_with(&runs) {
            return Err("Recording directory is outside the active project".into());
        }
        let path = dir.join(crate::capture_name(prefix));
        self.recording = Some(Worker::start(&path, initial, capacity)?);
        Ok(path)
    }

    /// Select a newly attached input (including a new connection epoch) mid-capture.
    pub fn include(&mut self, handle: &InputHandle) -> Result<(), WorkspaceError> {
        let index = self.index(handle)?;
        let (info, session) = &self.inputs[index];
        self.recording
            .as_mut()
            .ok_or("No recording in progress")?
            .include(index, info.clone(), session.clone())
    }

    /// Publish new timing evidence to both the preview and any active capture.
    pub fn align(
        &mut self,
        handle: &InputHandle,
        segment: ozton_analysis::synchronized::ClockSegment,
    ) -> Result<(), WorkspaceError> {
        let index = self.index(handle)?;
        let info = self.inputs[index].0.aligned(segment)?;
        if let Some(worker) = &mut self.recording {
            worker.align(index, segment)?;
        }
        self.inputs[index].0 = info;
        self.publish(handle, self.inputs[index].1.clone())
    }

    /// Never waits for storage or subscribers. A gap or queue overflow fails capture.
    pub fn record(&mut self, handle: &InputHandle, row: &Row) -> Result<(), WorkspaceError> {
        let index = self.index(handle)?;
        if let Some(worker) = &mut self.recording {
            worker.record(index, row)?;
        }
        Ok(())
    }

    pub(super) fn frames(
        &mut self,
        handle: &InputHandle,
        frames: &[u8],
    ) -> Result<(), WorkspaceError> {
        let index = self.index(handle)?;
        self.recording
            .as_mut()
            .ok_or("No active writer")?
            .frames(index, frames)
    }
    pub(super) fn worker_failed(&self) -> bool {
        self.recording.as_ref().is_some_and(Worker::failed)
    }

    /// Request a readable prefix without blocking a producer. After acknowledgement
    /// a replay worker can open the path returned by start(). Disconnection signals
    /// failure, with the underlying storage error available from stop().
    pub fn checkpoint(&self) -> Result<std::sync::mpsc::Receiver<()>, WorkspaceError> {
        self.recording
            .as_ref()
            .ok_or("No recording in progress")?
            .checkpoint()
    }

    /// Drain accepted observations and report any storage or producer failure.
    pub fn stop(&mut self) -> Result<(), WorkspaceError> {
        self.recording
            .take()
            .ok_or("No recording in progress")?
            .stop()
    }
}

#[cfg(test)]
mod tests;
