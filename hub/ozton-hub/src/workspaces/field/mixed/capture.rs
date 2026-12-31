use std::{path::Path, sync::mpsc};

use ozton_workspace::{
    capture::InputInfo,
    field::{Feed, Recorder},
};

use super::{anchor, Data, Source, Tab, Workspace};
use crate::HubError;

#[derive(Default)]
pub(super) struct Capture {
    pub(super) writer: Option<Recorder>,
    feeds: Vec<(u64, Feed)>,
    saving: Option<mpsc::Receiver<()>>,
    pub(super) failed: bool,
    pub(super) paused: bool,
}

impl Capture {
    pub(super) fn recording(&self) -> bool {
        !self.feeds.is_empty()
    }
    pub(super) fn busy(&self) -> bool {
        self.recording() || self.saving.is_some()
    }
    pub(super) fn status(&self) -> &'static str {
        if self.failed {
            "Recording failed"
        } else if self.saving.is_some() {
            "Saving…"
        } else if self.recording() {
            "● Recording"
        } else {
            "Not recording"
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
        if state.capture.saving.is_some() || state.capture.failed {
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
                    capture.failed = true;
                    return Err(error.into());
                }
            } else {
                for (info, feed) in inputs {
                    writer.include(info, &feed)?;
                }
            }
        } else {
            capture.writer = Some(Recorder::start(root, inputs)?);
        }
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
        if let Some(writer) = &mut capture.writer {
            match writer.pause() {
                Ok(receiver) => capture.saving = Some(receiver),
                Err(error) => {
                    capture.failed = true;
                    self.sessions.errors.push(error.to_string());
                }
            }
        }
        if let Some(error) = failure {
            capture.failed = true;
            self.sessions.errors.push(error);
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
                    || capture.failed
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
                self.finish_capture(id, None);
                if let Some(state) = self.sessions.open.get_mut(&id) {
                    state.capture.failed = true;
                }
                notices.push(Err(error));
            }
        }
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
        for state in self.sessions.open.values_mut() {
            let capture = &mut state.capture;
            if let Some(receiver) = &capture.saving {
                match receiver.try_recv() {
                    Ok(()) => notices.push(Ok("Session recording saved")),
                    Err(mpsc::TryRecvError::Empty) => continue,
                    Err(mpsc::TryRecvError::Disconnected) => {
                        capture.failed = true;
                        notices.push(Err("Session recording failed while saving".into()));
                    }
                }
                capture.saving = None;
            }
        }
        notices.extend(
            self.sessions
                .errors
                .drain(..)
                .map(|error| Err(error.into())),
        );
    }
}
