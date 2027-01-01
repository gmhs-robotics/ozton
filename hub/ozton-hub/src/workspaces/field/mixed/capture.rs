use std::{
    path::{Path, PathBuf},
    sync::mpsc,
};

use ozton_workspace::{
    capture::InputInfo,
    field::{Feed, Recorder},
};

use super::{anchor, Data, Source, Tab, Workspace};
use crate::HubError;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum CaptureStatus {
    Waiting,
    Recording,
    Saving,
    Paused,
    Saved,
    Failed,
}

impl CaptureStatus {
    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Waiting => "Waiting for data",
            Self::Recording => "Recording",
            Self::Saving => "Saving…",
            Self::Paused => "Paused · Saved",
            Self::Saved => "Saved",
            Self::Failed => "Recording failed",
        }
    }

    pub(crate) fn busy(self) -> bool {
        matches!(self, Self::Recording | Self::Saving)
    }
}

#[derive(Default)]
pub(super) struct Capture {
    pub(super) writer: Option<Recorder>,
    feeds: Vec<(u64, Feed)>,
    saving: Option<mpsc::Receiver<()>>,
    pub(super) failure: Option<String>,
    failed_path: Option<PathBuf>,
    pub(super) paused: bool,
}

impl Capture {
    pub(super) fn recording(&self) -> bool {
        !self.feeds.is_empty()
    }
    pub(super) fn busy(&self) -> bool {
        self.status().busy()
    }

    pub(super) fn path(&self) -> Option<&Path> {
        self.writer
            .as_ref()
            .map(|writer| writer.path.as_path())
            .or(self.failed_path.as_deref())
    }

    pub(super) fn status(&self) -> CaptureStatus {
        if self.failure.is_some() {
            CaptureStatus::Failed
        } else if self.saving.is_some() {
            CaptureStatus::Saving
        } else if self.recording() {
            CaptureStatus::Recording
        } else if self.writer.is_none() {
            CaptureStatus::Waiting
        } else if self.paused {
            CaptureStatus::Paused
        } else {
            CaptureStatus::Saved
        }
    }

    fn fail(&mut self, reason: impl ToString) -> HubError {
        self.feeds.clear();
        self.saving = None;
        let mut message = reason.to_string();
        if let Some(writer) = self.writer.take() {
            self.failed_path = Some(writer.path.clone());
            if let Err(error) = writer.finish() {
                message = error.to_string();
            }
        }
        let message = format!("Recording failed: {message}");
        self.failure = Some(message.clone());
        message.into()
    }

    pub(super) fn close(&mut self) -> Option<Result<&'static str, HubError>> {
        let writer = self.writer.take()?;
        match writer.finish() {
            Ok(()) => self
                .busy()
                .then_some(Ok("Recording saved to project recordings")),
            Err(error) => Some(Err(format!("Could not finish recording: {error}").into())),
        }
    }
}

impl Drop for Capture {
    fn drop(&mut self) {
        if let Some(writer) = self.writer.take() {
            if let Err(error) = writer.finish() {
                crate::app::journal::event(
                    "ERROR",
                    "session",
                    format!("Closing recording: {error}"),
                );
            }
        }
    }
}

impl Tab {
    pub(in crate::workspaces::field) fn connected(&self) -> bool {
        match (&self.source, &self.data) {
            (_, Some(Data::Camera(camera))) => camera.active(),
            (Source::Usb(live), _) => live.connected(),
            (source, _) => source.streaming(),
        }
    }
    pub(in crate::workspaces::field) fn feed(&self) -> Option<Feed> {
        match (&self.source, &self.data) {
            (Source::Usb(live), _) => live.feed(),
            (Source::Simulation(sim), _) => Some(sim.feed()),
            (_, Some(Data::Camera(camera))) if camera.active() || camera.recording_enabled() => {
                Some(camera.feed.clone())
            }
            _ => None,
        }
    }
}

impl Workspace {
    pub(in crate::workspaces::field) fn start_capture(
        &mut self,
        session: u64,
        root: &Path,
    ) -> Result<(), HubError> {
        let mut inputs = Vec::new();
        let mut feeds = Vec::new();
        let state = self.sessions.open.get(&session).ok_or("Session closed")?;
        if state.capture.saving.is_some() || state.capture.failed_path.is_some() {
            return Err("Recorder unavailable".into());
        }
        for &key in &state.sources {
            let tab = self.owner_view(key).ok_or("Missing source")?;
            if self.closing.contains(&tab.id)
                || state.capture.feeds.iter().any(|(source, _)| *source == key)
            {
                continue;
            }
            let Some(feed) = tab.feed() else { continue };
            let input = self.sessions.inputs.get(&key).ok_or("Missing input")?;
            let mut info = InputInfo::new(
                format!("{}-{key}", tab.source.kind()),
                format!("robot-{}", input.entity),
                Some(anchor(0, 0)),
            );
            info.references.insert("title".into(), tab.title());
            info.references
                .insert("operator_field".into(), state.layout.get().id().into());
            inputs.push((info, feed.clone()));
            feeds.push((key, feed));
        }
        if inputs.is_empty() {
            return Ok(());
        }
        let capture = &mut self
            .sessions
            .open
            .get_mut(&session)
            .ok_or("Session closed")?
            .capture;
        if let Some(writer) = &mut capture.writer {
            if capture.feeds.is_empty() {
                if let Err(error) = writer.resume(inputs) {
                    return Err(capture.fail(error));
                }
            } else {
                for (info, feed) in inputs {
                    if let Err(error) = writer.include(info, &feed) {
                        return Err(capture.fail(error));
                    }
                }
            }
        } else {
            match Recorder::start(root, inputs) {
                Ok(writer) => capture.writer = Some(writer),
                Err(error) => return Err(capture.fail(error)),
            }
            self.sessions
                .notices
                .push(Ok("Recording to project recordings"));
        }
        capture.failure = None;
        capture.paused = false;
        capture.feeds.extend(feeds);
        Ok(())
    }

    pub(crate) fn recording_sessions(&self) -> bool {
        self.sessions
            .open
            .values()
            .any(|state| state.capture.busy())
    }

    pub(crate) fn finish_sessions(&mut self) {
        for session in self.sessions.open.keys().copied().collect::<Vec<_>>() {
            self.pause_capture(session);
        }
    }

    pub(super) fn pause_capture(&mut self, session: u64) {
        if let Some(state) = self.sessions.open.get_mut(&session) {
            state.capture.paused = true;
        }
        self.finish_capture(session, None);
    }

    pub(in crate::workspaces::field) fn finish_capture(
        &mut self,
        session: u64,
        failure: Option<String>,
    ) {
        let Some(state) = self.sessions.open.get_mut(&session) else {
            return;
        };
        let capture = &mut state.capture;
        if !capture.recording() {
            return;
        }
        capture.feeds.clear();
        if let Some(error) = failure {
            self.sessions.notices.push(Err(capture.fail(error)));
        } else if let Some(writer) = &mut capture.writer {
            match writer.pause() {
                Ok(receiver) => capture.saving = Some(receiver),
                Err(error) => self.sessions.notices.push(Err(capture.fail(error))),
            }
        }
    }

    pub(in crate::workspaces::field) fn auto_record(
        &mut self,
        root: &Path,
        notices: &mut Vec<Result<&'static str, HubError>>,
    ) {
        let ready = self
            .sessions
            .open
            .iter()
            .filter_map(|(&id, session)| {
                let capture = &session.capture;
                if capture.paused
                    || capture.failure.is_some()
                    || capture.saving.is_some()
                    || capture.feeds.len() == session.sources.len()
                {
                    return None;
                }
                session
                    .sources
                    .iter()
                    .any(|key| {
                        !capture.feeds.iter().any(|(source, _)| source == key)
                            && self.owner_view(*key).is_some_and(|tab| {
                                !self.closing.contains(&tab.id) && tab.feed().is_some()
                            })
                    })
                    .then_some(id)
            })
            .collect::<Vec<_>>();
        for id in ready {
            if let Err(error) = self.start_capture(id, root) {
                notices.push(Err(error));
            }
        }
        notices.append(&mut self.sessions.notices);
    }

    pub(in crate::workspaces::field) fn poll_captures(
        &mut self,
        notices: &mut Vec<Result<&'static str, HubError>>,
    ) {
        let mut stop = Vec::new();
        for (&id, state) in &self.sessions.open {
            let capture = &state.capture;
            if capture.recording() {
                let failure = capture.writer.as_ref().and_then(Recorder::failure);
                if failure.is_some()
                    || capture.feeds.iter().any(|(key, feed)| {
                        self.owner_view(*key)
                            .and_then(Tab::feed)
                            .is_none_or(|active| !feed.same_stream(&active))
                    })
                {
                    stop.push((id, failure));
                }
            }
        }
        for (id, error) in stop {
            self.finish_capture(id, error);
        }
        notices.append(&mut self.sessions.notices);
        for state in self.sessions.open.values_mut() {
            let capture = &mut state.capture;
            if let Some(receiver) = &capture.saving {
                match receiver.try_recv() {
                    Ok(()) => notices.push(Ok("Recording saved to project recordings")),
                    Err(mpsc::TryRecvError::Empty) => continue,
                    Err(mpsc::TryRecvError::Disconnected) => {
                        notices.push(Err(capture.fail("Writer stopped while saving")));
                    }
                }
                capture.saving = None;
            }
        }
    }
}
