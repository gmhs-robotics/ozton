//! Input identities survive changes of view, split, and the handoff from capture to review.
mod alignment;
mod capture;
mod evidence;
mod identities;
mod inspector;
mod lanes;
mod options;
mod reopen;
#[cfg(test)]
mod tests;
mod views;

use std::{collections::BTreeMap, path::Path, sync::Arc};

use ozton_analysis::synchronized::{Anchor, ClockMap};

use super::{Data, Source, Tab, Workspace};
use crate::app::tasks::{Loaded, StreamingRun};

#[derive(Clone, Copy)]
struct Input {
    session: u64,
    entity: u64,
    clock: Option<ClockMap>,
}

#[derive(Default)]
pub(super) struct Sessions {
    inputs: BTreeMap<u64, Input>,
    captures: BTreeMap<u64, capture::Capture>,
    excluded: std::collections::BTreeSet<u64>,
    finishing: BTreeMap<u64, capture::Finished>,
    saved: BTreeMap<u64, std::path::PathBuf>,
    next: u64,
}

fn anchor(elapsed_us: i64, session_us: i64) -> ClockMap {
    ClockMap {
        first: Anchor {
            elapsed_us,
            session_us,
            uncertainty_us: None,
        },
        second: None,
    }
}

impl Sessions {
    pub(super) fn insert(&mut self, id: u64) {
        self.next += 1;
        self.inputs.insert(
            id,
            Input {
                session: self.next,
                entity: self.next,
                clock: Some(anchor(0, 0)),
            },
        );
    }

    pub(super) fn remove(&mut self, id: u64) {
        self.excluded.remove(&id);
        if let Some(input) = self.inputs.remove(&id) {
            self.ensure_origin(input.session);
            if !self
                .inputs
                .values()
                .any(|other| other.session == input.session)
            {
                self.saved.remove(&input.session);
            }
        }
    }

    fn ensure_origin(&mut self, session: u64) {
        if !self
            .inputs
            .values()
            .any(|i| i.session == session && i.clock.is_some())
        {
            if let Some(input) = self.inputs.values_mut().find(|i| i.session == session) {
                input.clock = Some(anchor(0, 0));
            }
        }
    }

    fn join(&mut self, primary: u64, other: u64) {
        let session = self.inputs[&primary].session;
        let Some(input) = self.inputs.get_mut(&other) else {
            return;
        };
        if input.session == session {
            return;
        }
        let old = input.session;
        self.next += 1;
        *input = Input {
            session,
            entity: self.next,
            clock: None,
        };
        self.ensure_origin(old);
    }
}

impl Workspace {
    pub(super) fn multi_source(&self, view: u64) -> bool {
        let Some(tab) = self.tabs.iter().find(|tab| tab.id == view) else {
            return false;
        };
        let session = self.sessions.inputs[&tab.input].session;
        self.sessions
            .inputs
            .iter()
            .any(|(&key, input)| key != tab.input && input.session == session)
    }

    pub(crate) fn live_targets(&self, view: u64) -> Vec<u64> {
        let Some(tab) = self.tabs.iter().find(|t| t.id == view) else {
            return Vec::new();
        };
        let Some(owner) = self.owner_view(tab.input) else {
            return Vec::new();
        };
        if matches!(owner.source, Source::Replay { .. }) {
            return Vec::new();
        }
        let Some(input) = self.sessions.inputs.get(&tab.input) else {
            return Vec::new();
        };
        self.tabs
            .iter()
            .filter(|other| {
                self.sessions
                    .inputs
                    .get(&other.input)
                    .is_some_and(|i| i.session == input.session)
                    && match &other.source {
                        Source::Simulation(sim) => sim.running(),
                        Source::Usb(live) => live.connected(),
                        _ => false,
                    }
            })
            .map(|t| t.id)
            .collect()
    }

    fn owner_view(&self, key: u64) -> Option<&Tab> {
        self.tabs
            .iter()
            .find(|t| t.input == key && !matches!(t.source, Source::Shared { .. }))
    }

    pub(super) fn review_in_place(&mut self, id: u64, path: &Path) -> bool {
        let Some(tab) = self.tabs.iter().find(|t| t.id == id) else {
            return false;
        };
        let input = tab.input;
        let session = self.sessions.inputs[&input].session;
        if !self.sessions.captures.contains_key(&session)
            && !self
                .tabs
                .iter()
                .any(|t| t.id != id && self.sessions.inputs[&t.input].session == session)
        {
            return false;
        }
        let Some(tab) = self.tab_mut(id) else {
            return false;
        };
        tab.source = Source::Replay {
            run: Arc::new(Loaded::placeholder(path.to_owned())),
            index: 0,
            loader: Some(StreamingRun::start(path.to_owned(), false)),
        };
        tab.data = None;
        tab.replay.seek(0.);
        self.last_replay = Some(id);
        true
    }

    pub(super) fn update_views(&mut self, dt: f64) {
        for index in 0..self.tabs.len() {
            let tab = &self.tabs[index];
            if !matches!(tab.source, Source::Shared { .. }) {
                continue;
            }
            let Some(owner) = self.owner_view(tab.input) else {
                continue;
            };
            let source = Source::Shared {
                title: owner.title(),
                live: owner.source.streaming(),
            };
            let snapshot = match &owner.data {
                Some(Data::Telemetry(data)) => Some(data.clone()),
                Some(Data::Camera(camera)) => {
                    camera.recording_session().map(super::Telemetry::camera)
                }
                None => None,
            };
            let tab = &mut self.tabs[index];
            tab.source = source;
            if let Some(data) = &snapshot {
                if let Some(history) = data.scene_session(tab.replay.follow_live) {
                    tab.replay.advance(history.duration, data.streaming, dt);
                    tab.replay.brain_screen.update(history, tab.replay.t);
                }
            }
            tab.data = snapshot.map(Data::Telemetry);
        }
        self.update_overlays();
    }
}

impl Tab {
    pub(crate) fn inspecting_history(&self) -> bool {
        self.source.streaming() && !self.replay.follow_live
    }
}
