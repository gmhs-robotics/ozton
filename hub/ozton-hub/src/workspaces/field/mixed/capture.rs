//! A session follows each live input's published file offset. Immutable replays
//! are attached once. Neither scrolling nor the UI's retained window drives storage.
use std::{
    collections::BTreeMap,
    num::NonZeroUsize,
    path::{Path, PathBuf},
    sync::{mpsc, Arc},
};

use ozton_workspace::capture::{InputHandle, InputInfo, SessionOwner};

use super::{Source, Workspace};
use crate::HubError;

struct Feed {
    handle: InputHandle,
    path: PathBuf,
    published: u64,
}

pub(super) struct Capture {
    owner: SessionOwner,
    path: PathBuf,
    feeds: BTreeMap<u64, Feed>,
}

pub(super) type Finished = mpsc::Receiver<Result<PathBuf, String>>;

impl Workspace {
    pub(super) fn start_capture(&mut self, session: u64, root: &Path) -> Result<(), HubError> {
        let mut owner = SessionOwner::new(root)?;
        let mut feeds = BTreeMap::new();
        let mut selected = Vec::new();
        let mut names = std::collections::BTreeSet::new();
        for (&key, input) in &self.sessions.inputs {
            if input.session != session || self.sessions.excluded.contains(&key) {
                continue;
            }
            let Some(tab) = self.owner_view(key) else {
                continue;
            };
            let history = tab
                .history()
                .filter(|h| !h.rows.is_empty() && !tab.is_loading())
                .ok_or_else(|| {
                    format!(
                        "Wait for {} to load or exclude it from the recording",
                        tab.title()
                    )
                })?;
            let mut info = history.input.clone().unwrap_or_else(|| {
                InputInfo::new(
                    format!("{}-{key}", tab.source.kind()),
                    format!("robot-{}", input.entity),
                    input.clock,
                )
            });
            let original = info.id.clone();
            let mut suffix = 2;
            while !names.insert((info.id.clone(), info.epoch)) {
                info.id = format!("{original}-{suffix}");
                suffix += 1;
            }
            if info.clock != input.clock {
                info.segments.clear();
            }
            info.clock = input.clock;
            info.entity = format!("robot-{}", input.entity);
            info.references
                .entry("title".into())
                .or_insert_with(|| tab.title());
            let live = tab.source.streaming();
            let handle = owner.attach(info, if live { Arc::default() } else { history })?;
            if live {
                let path = tab
                    .recording_path()
                    .ok_or("Live source has no capture file")?
                    .to_owned();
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
        let capture = Capture { owner, path, feeds };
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
            if let Err(e) = capture.owner.follow(&feed.handle, &feed.path, offset) {
                failure = Some(e.to_string());
            }
            feed.published = offset.unwrap_or_default();
            !done
        });
        failure
    }

    pub(super) fn finish_capture(&mut self, session: u64, failure: Option<String>) {
        let Some(mut capture) = self.sessions.captures.remove(&session) else {
            return;
        };
        let failure = failure.or_else(|| self.advance_capture(&mut capture));
        let (tx, rx) = mpsc::channel();
        self.sessions.finishing.push(rx);
        std::thread::spawn(move || {
            let result = capture
                .owner
                .stop()
                .map_err(|e| e.to_string())
                .and(match failure {
                    Some(message) => Err(message),
                    None => Ok(capture.path),
                });
            let _ = tx.send(result);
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
        self.sessions.finishing.retain(|rx| {
            match rx.try_recv() {
                Ok(Ok(path)) => {
                    self.pending_recordings.push_back(path);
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
