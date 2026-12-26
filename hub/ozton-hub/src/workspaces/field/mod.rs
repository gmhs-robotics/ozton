//! Independent field sessions and the common view of their data.
pub(crate) mod brain_overlay;
mod camera;
mod comparison;
pub(crate) mod evidence;
pub(crate) mod field_controls;
pub(crate) mod field_preview;
pub(crate) mod gestures;
mod ipc;
mod poll;
mod render;
pub(crate) mod rulebook;
pub(crate) mod scoreboard;
pub(crate) mod sessions;
mod tab;
#[cfg(test)]
mod tests;
pub(crate) mod toolbar;
pub(crate) mod transport;
mod ui;
pub(crate) mod viewport;

use std::sync::Arc;

pub(crate) use poll::capture_name;
pub(crate) use tab::{Data, Source, Tab, Telemetry};

use crate::{
    app::tasks::Loaded,
    companion::{self, SessionStatus},
    geometry::Geometry,
    replay::Replay,
    sim::Sim,
};

#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub(crate) enum SplitMode {
    #[default]
    Single,
    SplitRight,
    SplitBelow,
}

#[derive(Default)]
pub(crate) struct Workspace {
    pub tabs: Vec<Tab>,
    pub effects: crate::render3d::Effects,
    pub active: Option<u64>,
    pub secondary: Option<u64>,
    pub last_replay: Option<u64>,
    next_id: u64,
    tiled: bool,
    pub split_mode: SplitMode,
    /// None follows the layout default until the user opens or closes the inspector.
    pub inspector_open: Option<bool>,
    pub hide_timeline: bool,
    pub inspector_tab: usize,
    listener: Option<companion::Listener>,
    pub(crate) pairing_code: Option<companion::PairingCode>,
    companion_project: Option<std::path::PathBuf>,
    listen_address: String,
    listener_error: String,
    publishers: std::collections::BTreeMap<String, companion::Camera>,
    pub pending_recordings: std::collections::VecDeque<std::path::PathBuf>,
    comparison: comparison::Comparison,
}

impl Workspace {
    pub(crate) fn companion_url(&self) -> Option<String> {
        self.listener.as_ref().map(companion::Listener::url)
    }

    pub(crate) fn companion_publisher_count(&self) -> usize {
        self.publishers.len()
    }

    pub(crate) fn add_phone(&mut self) -> u64 {
        self.add(Source::Camera(camera::CameraView::new(String::new())))
    }

    pub fn add(&mut self, source: Source) -> u64 {
        self.next_id += 1;
        let id = self.next_id;
        let follow_live = !matches!(&source, Source::Replay { .. });
        let mut replay = Replay::default();
        if matches!(source, Source::Simulation(_)) {
            replay.use_simulation_overlays();
            self.select_inspector(0);
        }
        replay.effects = self.effects;
        replay.follow_live = follow_live;
        self.tabs.push(Tab {
            id,
            source,
            replay,
            geometry: Geometry::default(),
            data: None,
            pinned: true,
            detached: false,
        });
        self.focus(id);
        id
    }

    pub fn focus(&mut self, id: u64) {
        if let Some(tab) = self.tabs.iter().find(|tab| tab.id == id) {
            // Keep the other viewport visible when focus moves to the second pane.
            if self.secondary == Some(id) && self.split_mode != SplitMode::Single {
                self.secondary = self.active.filter(|&active| active != id);
            }
            self.active = Some(id);
            if matches!(tab.source, Source::Replay { .. }) {
                self.last_replay = Some(id);
            }
        }
    }

    /// Opens an independent view sharing the same underlying replay source
    /// with its own camera viewport, selection, and overlays.
    pub fn new_view_of(&mut self, id: u64) -> Option<u64> {
        let source =
            self.tabs
                .iter()
                .find(|tab| tab.id == id)
                .and_then(|tab| match &tab.source {
                    Source::Replay { run, index } => Some(Source::Replay {
                        run: Arc::clone(run),
                        index: *index,
                    }),
                    _ => None,
                })?;
        let new_id = self.add(source);
        self.secondary = Some(id);
        if self.split_mode == SplitMode::Single {
            self.split_mode = SplitMode::SplitRight;
        }
        Some(new_id)
    }

    pub fn set_split(&mut self, mode: SplitMode) {
        self.split_mode = mode;
        if mode == SplitMode::Single {
            self.secondary = None;
            self.tiled = false;
        } else {
            self.tiled = false;
            if !self.tabs.iter().any(|tab| {
                Some(tab.id) == self.secondary && !tab.detached && self.secondary != self.active
            }) {
                self.secondary = self
                    .tabs
                    .iter()
                    .find(|tab| Some(tab.id) != self.active && !tab.detached)
                    .map(|tab| tab.id);
            }
        }
    }

    pub fn reset_layout(&mut self) {
        self.split_mode = SplitMode::Single;
        self.secondary = None;
        self.tiled = false;
        self.inspector_open = None;
        self.hide_timeline = false;
    }

    pub fn close(&mut self, id: u64) {
        let listener = self.listener.as_ref();
        if let Some(tab) = self.tabs.iter_mut().find(|tab| tab.id == id) {
            match &mut tab.source {
                Source::Usb(live) if live.active() => {
                    live.stop();
                    return;
                }
                Source::Simulation(sim) if sim.running() || sim.finishing() => {
                    if sim.running() {
                        sim.stop();
                    }
                    return;
                }
                Source::Camera(view) if view.capture.started() => {
                    if matches!(view.capture, camera::Capture::Recording) {
                        if let Some(listener) = listener {
                            view.capture = camera::Capture::Saving(
                                listener.stop_camera(view.publisher.clone()),
                            );
                        } else {
                            self.remove_tab(id);
                        }
                    }
                    return;
                }
                _ => {}
            }
        }
        self.remove_tab(id);
    }

    fn remove_tab(&mut self, id: u64) {
        let Some(index) = self.tabs.iter().position(|tab| tab.id == id) else {
            return;
        };
        self.tabs.remove(index);
        if self.last_replay == Some(id) {
            self.last_replay = self
                .tabs
                .iter()
                .rev()
                .find(|tab| matches!(tab.source, Source::Replay { .. }))
                .map(|tab| tab.id);
        }
        if self.secondary == Some(id) {
            self.secondary = self
                .tabs
                .iter()
                .find(|tab| Some(tab.id) != self.active)
                .map(|tab| tab.id);
            if self.secondary.is_none() {
                self.split_mode = SplitMode::Single;
            }
        }
        if self.active == Some(id) {
            self.active = None;
            if let Some(neighbor) = self.tabs.get(index.min(self.tabs.len().saturating_sub(1))) {
                self.focus(neighbor.id);
                if self.split_mode != SplitMode::Single {
                    self.set_split(self.split_mode);
                    if self.secondary.is_none() {
                        self.set_split(SplitMode::Single);
                    }
                }
            }
        }
    }

    pub fn tab_mut(&mut self, id: u64) -> Option<&mut Tab> {
        self.tabs.iter_mut().find(|tab| tab.id == id)
    }

    pub fn recording(&self) -> Option<(&Arc<Loaded>, usize)> {
        let tab = self
            .tabs
            .iter()
            .find(|tab| Some(tab.id) == self.last_replay)?;
        match &tab.source {
            Source::Replay { run, index } => Some((run, *index)),
            _ => None,
        }
    }

    pub fn usb_active(&self) -> bool {
        self.tabs
            .iter()
            .any(|tab| matches!(&tab.source, Source::Usb(live) if live.active()))
    }

    pub fn sims(&mut self) -> impl Iterator<Item = &mut Sim> {
        self.tabs
            .iter_mut()
            .filter_map(|tab| match &mut tab.source {
                Source::Simulation(sim) => Some(sim.as_mut()),
                _ => None,
            })
    }

    fn statuses(&self) -> Vec<SessionStatus> {
        self.tabs
            .iter()
            .map(|tab| SessionStatus {
                id: tab.id,
                title: tab.title(),
                kind: tab.source.kind(),
            })
            .collect()
    }
}
