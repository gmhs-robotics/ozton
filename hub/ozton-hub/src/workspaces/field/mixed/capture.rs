//! A session follows each live input's published file offset. Immutable replays
//! are attached once. Neither scrolling nor the UI's retained window drives storage.
use std::{
    collections::BTreeMap,
    num::NonZeroUsize,
    path::{Path, PathBuf},
    sync::{mpsc, Arc},
};

use ozton_workspace::capture::{InputHandle, InputInfo, SessionOwner};

use super::{Data, Source, Tab, Workspace};
use crate::HubError;

struct Feed {
    handle: InputHandle,
    path: Option<PathBuf>,
    published: u64,
}

pub(super) struct Capture {
    owner: SessionOwner,
    path: PathBuf,
    feeds: BTreeMap<u64, Feed>,
    phones: Vec<(InputHandle, String)>,
}

pub(super) type Finished = mpsc::Receiver<Result<PathBuf, String>>;

impl Tab {
    fn preview_phone(&self) -> Option<&str> {
        match (&self.source, &self.data) {
            (Source::Camera(view), Some(Data::Camera(camera)))
                if !view.is_combined()
                    && !view.capture.started()
                    && camera.active()
                    && !camera.recording_enabled() =>
            {
                Some(&view.publisher)
            }
            _ => None,
        }
    }

    pub(super) fn capture_ready(&self) -> bool {
        if self.is_loading() {
            return false;
        }
        match &self.source {
            Source::Camera(view) if !view.capture.started() => self.preview_phone().is_some(),
            Source::Usb(live) => live.connected() && live.capture_path().is_some(),
            _ => self
                .history()
                .is_some_and(|session| !session.rows.is_empty()),
        }
    }
}

impl Workspace {
    pub(super) fn start_capture(&mut self, session: u64, root: &Path) -> Result<(), HubError> {
        if self.sessions.captures.contains_key(&session)
            || self.sessions.finishing.contains_key(&session)
        {
            return Err("Session is already recording".into());
        }
        let mut owner = SessionOwner::new(root)?;
        let mut phones = Vec::new();
        let mut feeds = BTreeMap::new();
        let mut selected = Vec::new();
        let mut names = super::identities::Identities::default();
        for (&key, input) in &self.sessions.inputs {
            if input.session != session || self.sessions.excluded.contains(&key) {
                continue;
            }
            let Some(tab) = self.owner_view(key) else {
                continue;
            };
            if !tab.capture_ready() {
                return Err(
                    format!("Connect {} or exclude it from the recording", tab.title()).into(),
                );
            }
            let history = tab.history().unwrap_or_default();
            let mut info = history.input.clone().unwrap_or_else(|| {
                InputInfo::new(
                    format!("{}-{key}", tab.source.kind()),
                    format!("robot-{}", input.entity),
                    input.clock,
                )
            });
            names.assign(&mut info, input.entity);
            if info.clock != input.clock {
                info.segments.clear();
            }
            info.clock = input.clock;
            info.references
                .entry("title".into())
                .or_insert_with(|| tab.title());
            let live = tab.source.streaming() || tab.preview_phone().is_some();
            let handle = owner.attach(info, if live { Arc::default() } else { history })?;
            if live {
                let path = if let Some(publisher) = tab.preview_phone() {
                    phones.push((handle.clone(), publisher.to_owned()));
                    None
                } else {
                    Some(
                        tab.recording_path()
                            .ok_or("Live source has no capture file")?
                            .to_owned(),
                    )
                };
                feeds.insert(
                    key,
                    Feed {
                        handle: handle.clone(),
                        path,
                        published: 0,
                    },
                );
            }
            selected.push(handle);
        }
        // Queue only file offsets. One slot per input per outstanding history checkpoint.
        let capacity = NonZeroUsize::new(selected.len().saturating_mul(64))
            .ok_or("Choose inputs to record")?;
        let path = owner.start(&selected, capacity)?;
        let mut capture = Capture {
            owner,
            path,
            feeds,
            phones: Vec::new(),
        };
        for (handle, publisher) in phones {
            let result = self
                .listener
                .as_ref()
                .ok_or_else(|| HubError::from("Connect the iPhone before recording"))
                .and_then(|listener| listener.start_camera(&publisher));
            if let Err(error) = result {
                self.sessions.captures.insert(session, capture);
                self.finish_capture(session, Some(error.to_string()));
                return Err(error);
            }
            capture.phones.push((handle, publisher));
        }
        let snapshot = capture.feeds.is_empty();
        self.sessions.captures.insert(session, capture);
        if snapshot {
            self.finish_capture(session, None);
        }
        Ok(())
    }

    fn checkpoint(&self, key: u64) -> Option<u64> {
        match &self.owner_view(key)?.source {
            Source::Usb(live) => Some(live.view()?.native_bytes),
            Source::Simulation(sim) => Some(sim.view()?.native_bytes),
            Source::Camera(view) => self.publishers.get(&view.publisher)?.recording_checkpoint(),
            _ => None,
        }
    }

    // The finish action may arrive between UI polls. Queue the latest published
    // checkpoint before closing the worker, even on an immediate start/stop.
    fn advance_capture(&self, capture: &mut Capture) -> Option<String> {
        let mut failure = None;
        capture.feeds.retain(|key, feed| {
            let Some(tab) = self.owner_view(*key) else {
                failure = Some("Recording input disappeared before finalization".to_owned());
                return false;
            };
            let done = matches!(tab.source, Source::Replay { .. });
            let offset = self.checkpoint(*key);
            if !done && offset.is_none_or(|n| n == feed.published) {
                return true;
            }
            // A preview creates its native log on the first pose after Record.
            if feed.path.is_none() {
                feed.path = tab.recording_path().map(Path::to_owned);
            }
            let Some(path) = &feed.path else {
                return true;
            };
            if let Err(e) = capture.owner.follow(&feed.handle, path, offset) {
                failure = Some(e.to_string());
            }
            feed.published = offset.unwrap_or_default();
            !done
        });
        failure
    }

    pub(in crate::workspaces::field) fn phone_capture_session(&self, id: u64) -> Option<u64> {
        let tab = self.tabs.iter().find(|tab| tab.id == id)?;
        let Source::Camera(view) = &tab.source else {
            return None;
        };
        let session = self.sessions.inputs.get(&tab.input)?.session;
        let capture = self.sessions.captures.get(&session)?;
        capture
            .phones
            .iter()
            .any(|(_, name)| name == &view.publisher)
            .then_some(session)
    }

    pub(crate) fn recording_sessions(&self) -> bool {
        !self.sessions.captures.is_empty() || !self.sessions.finishing.is_empty()
    }

    pub(crate) fn finish_sessions(&mut self) {
        for session in self.sessions.captures.keys().copied().collect::<Vec<_>>() {
            self.finish_capture(session, None);
        }
    }

    pub(in crate::workspaces::field) fn finish_phone_captures(&mut self) {
        let sessions = self
            .sessions
            .captures
            .iter()
            .filter(|(_, capture)| !capture.phones.is_empty())
            .map(|(&session, _)| session)
            .collect::<Vec<_>>();
        for session in sessions {
            self.finish_capture(session, None);
        }
    }

    pub(in crate::workspaces::field) fn finish_capture(
        &mut self,
        session: u64,
        failure: Option<String>,
    ) {
        let Some(mut capture) = self.sessions.captures.remove(&session) else {
            return;
        };
        let mut failure = failure.or_else(|| self.advance_capture(&mut capture));
        let mut closing = Vec::new();
        for (handle, publisher) in capture.phones {
            if let Some(listener) = &self.listener {
                closing.push((handle, listener.stop_camera(publisher)));
            } else {
                failure = Some(format!(
                    "Lost the connection to {publisher} while recording"
                ));
            }
        }
        let (tx, rx) = mpsc::channel();
        self.sessions.finishing.insert(session, rx);
        std::thread::spawn(move || {
            // Flush through the last accepted phone batch, including any that
            // arrived between the last UI checkpoint and stopping the writer.
            for (handle, receiver) in closing {
                let result = receiver
                    .recv()
                    .map_err(|error| error.to_string())
                    .and_then(|result| result.map_err(|error| error.to_string()))
                    .and_then(|path| {
                        path.ok_or_else(|| "No iPhone poses received during recording".to_owned())
                    })
                    .and_then(|path| {
                        capture
                            .owner
                            .follow(&handle, &path, None)
                            .map_err(|error| error.to_string())
                    });
                if let Err(error) = result {
                    failure.get_or_insert(error);
                }
            }
            let result = capture
                .owner
                .stop()
                .map_err(|e| e.to_string())
                .and(match failure {
                    Some(message) => Err(message),
                    None => Ok(capture.path),
                });
            if let Err(error) = tx.send(result) {
                crate::app::journal::event("ERROR", "session recording", error.to_string());
            }
        });
    }

    pub(in crate::workspaces::field) fn poll_captures(
        &mut self,
        notices: &mut Vec<Result<&'static str, HubError>>,
    ) {
        let ids: Vec<_> = self.sessions.captures.keys().copied().collect();
        for id in ids {
            let Some(mut capture) = self.sessions.captures.remove(&id) else {
                continue;
            };
            let failure = self.advance_capture(&mut capture);
            let stop = capture.feeds.is_empty() || failure.is_some();
            self.sessions.captures.insert(id, capture);
            if stop {
                self.finish_capture(id, failure);
            }
        }
        self.sessions.finishing.retain(|&session, rx| {
            match rx.try_recv() {
                Ok(Ok(path)) => {
                    let still_live = self.tabs.iter().any(|tab| {
                        self.sessions.inputs[&tab.input].session == session
                            && tab.needs_live_frames()
                    });
                    if still_live {
                        self.sessions.saved.insert(session, path);
                    } else {
                        self.pending_recordings.push_back(path);
                    }
                    notices.push(Ok("Session recording saved"));
                }
                Ok(Err(e)) => notices.push(Err(e.into())),
                Err(mpsc::TryRecvError::Empty) => return true,
                Err(mpsc::TryRecvError::Disconnected) => {
                    notices.push(Err("Session recorder stopped".into()))
                }
            }
            false
        });
    }
}
