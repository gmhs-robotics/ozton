//! Independent field sessions and the common view of their data.
pub(crate) mod brain_overlay;
mod camera;
pub(super) mod companion_network;
mod comparison;
mod display;
pub(crate) mod evidence;
pub(crate) mod field_controls;
pub(crate) mod field_preview;
pub(crate) mod gestures;
mod ipc;
mod particles;
mod poll;
mod render;
pub(crate) mod rulebook;
pub(crate) mod scoreboard;
pub(crate) mod sessions;
mod tab;
pub(crate) mod toolbar;
pub(crate) mod transport;
mod ui;
pub(crate) mod viewport;

use std::sync::Arc;

pub(crate) use ozton_workspace::capture_name;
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
    pub default_orthographic: Option<bool>,
    pub show_statistics: bool,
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
    checked_pairing: bool,
    last_snapshot: Option<std::time::Instant>,
    retry_pairing: Option<std::time::Instant>,
    publishers: std::collections::BTreeMap<String, companion::Camera>,
    pub(crate) devices: crate::workspaces::devices::DevicesState,
    pub pending_recordings: std::collections::VecDeque<std::path::PathBuf>,
    comparison: comparison::Comparison,
}

impl Workspace {
    pub(crate) fn listener(&self) -> Option<&companion::Listener> {
        self.listener.as_ref()
    }

    pub(crate) fn publishers(&self) -> &std::collections::BTreeMap<String, companion::Camera> {
        &self.publishers
    }

    pub(crate) fn companion_project(&self) -> Option<&std::path::Path> {
        self.companion_project.as_deref()
    }

    pub(crate) fn listen_address(&self) -> &str {
        &self.listen_address
    }

    pub(crate) fn set_listen_address(&mut self, addr: String) {
        self.listen_address = addr;
    }

    pub(crate) fn listener_error(&self) -> &str {
        &self.listener_error
    }

    pub(crate) fn start_companion_listener(&mut self) -> Result<&'static str, crate::HubError> {
        let address = self.listen_address.trim().parse::<std::net::SocketAddr>()?;
        let listener = match &self.companion_project {
            Some(project) => companion::Listener::start_recording(address, project),
            None => companion::Listener::start_live(address),
        };
        match listener {
            Ok(listener) => {
                self.retry_pairing = None;
                self.last_snapshot = None;
                self.listener = Some(listener);
                self.listener_error.clear();
                Ok(if self.companion_project.is_some() {
                    "Companion listener started"
                } else {
                    "Companion listener started (open a project to save recordings)"
                })
            }
            Err(error) => {
                self.listener_error = error.to_string();
                Err(error)
            }
        }
    }

    pub(crate) fn stop_companion_listener(&mut self) -> Result<(), crate::HubError> {
        self.retry_pairing = None;
        self.stop_listener();
        self.pairing_code = None;
        self.devices.show_qr = false;
        self.listener_error.clear();
        companion::forget()
    }

    pub(crate) fn hide_pairing_code(&mut self) {
        self.pairing_code = None;
        self.devices.show_qr = false;
    }

    pub(crate) fn ensure_pairing_code(&mut self) -> Result<(), crate::HubError> {
        if self.pairing_code.is_some() {
            return Ok(());
        }
        let Some(listener) = &self.listener else {
            return Err("Start the companion listener first".into());
        };
        match companion::PairingCode::for_listener(listener) {
            Ok(code) => {
                self.pairing_code = Some(code);
                self.listener_error.clear();
                Ok(())
            }
            Err(error) => {
                self.listener_error = error.to_string();
                Err(error)
            }
        }
    }

    pub(crate) fn select_phone_publisher(&mut self, id: u64, publisher: String) {
        if !self.publishers.contains_key(&publisher) {
            return;
        }
        if let Some(Tab {
            source: Source::Camera(view),
            ..
        }) = self.tab_mut(id)
        {
            if matches!(view.capture, camera::Capture::Setup) {
                view.publisher = publisher;
            }
        }
    }

    pub(crate) fn start_phone_recording(&mut self, id: u64) -> Result<(), crate::HubError> {
        let Some(tab) = self.tabs.iter_mut().find(|tab| tab.id == id) else {
            return Err("Camera session is no longer open".into());
        };
        let Source::Camera(view) = &mut tab.source else {
            return Err("Selected session is not a camera".into());
        };
        if !matches!(view.capture, camera::Capture::Setup) {
            return Err("Camera recording is already active".into());
        }
        let Some(listener) = self
            .listener
            .as_ref()
            .filter(|_| self.publishers.contains_key(&view.publisher))
        else {
            return Err("Connect the selected camera before recording".into());
        };
        listener.start_camera(&view.publisher)?;
        view.capture = camera::Capture::Recording;
        Ok(())
    }

    pub(crate) fn open_phone(&mut self, publisher: String) -> u64 {
        if let Some(id) = self.tabs.iter().find_map(|tab| match &tab.source {
            Source::Camera(view) if !view.is_combined() && view.publisher == publisher => {
                Some(tab.id)
            }
            _ => None,
        }) {
            self.focus(id);
            return id;
        }
        self.add(Source::Camera(camera::CameraView::new(publisher)))
    }

    pub(crate) fn open_combined_phones(&mut self, publishers: Vec<String>) -> u64 {
        let normalized = companion::fusion::normalize_selection(&publishers);
        if let Some(id) = self.tabs.iter().find_map(|tab| match &tab.source {
            Source::Camera(view) if view.is_combined() && view.publishers == normalized => {
                Some(tab.id)
            }
            _ => None,
        }) {
            self.focus(id);
            return id;
        }
        self.add(Source::Camera(camera::CameraView::combined(normalized)))
    }

    pub(crate) fn start_combined_recording(&mut self) -> Result<usize, crate::HubError> {
        if self.companion_project.is_none() {
            return Err("Open a robot project before recording and fusing iPhone sessions".into());
        }
        let Some(listener) = &self.listener else {
            return Err("Start the companion listener first".into());
        };
        let selected = companion::fusion::normalize_selection(&self.devices.selected_cameras);
        if selected.len() < 2 {
            return Err("Select at least 2 iPhones for a combined recording".into());
        }
        let started = listener.start_cameras(&selected)?;
        self.devices.begin_combined_recording(selected);
        Ok(started)
    }

    pub(crate) fn stop_and_fuse_combined_recording(&mut self) -> Result<(), crate::HubError> {
        let Some(listener) = &self.listener else {
            self.devices.reset_capture();
            return Err("Companion listener is not running".into());
        };
        let Some(project) = self.companion_project.clone() else {
            self.devices.reset_capture();
            return Err("Open a robot project to save fused recordings".into());
        };
        let Some(publishers) = self.devices.take_recording_publishers() else {
            return Err("No combined multi-iPhone recording is active".into());
        };
        let stop_rx = listener.stop_cameras(publishers);
        let runs_dir = project.join("runs");
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let outcome = match stop_rx.recv() {
                Ok(results) => {
                    let mut paths = Vec::new();
                    let mut errors = Vec::new();
                    for res in results {
                        match res {
                            Ok(Some(path)) => paths.push(path),
                            Ok(None) => {}
                            Err(err) => errors.push(err.to_string()),
                        }
                    }
                    if paths.len() >= 2 {
                        companion::fusion::fuse_recordings(&paths, &runs_dir)
                    } else if paths.len() == 1 {
                        Err(
                            "Only 1 iPhone captured poses during the run; open its recording in Recordings or ensure 2+ cameras see the robot tag."
                                .into(),
                        )
                    } else if !errors.is_empty() {
                        Err(errors.join(" · ").into())
                    } else {
                        Err("No poses were captured by the selected iPhones".into())
                    }
                }
                Err(_) => Err("Combined camera recording stopped before saving".into()),
            };
            let _ = tx.send(outcome);
        });
        self.devices.begin_fusing(rx);
        Ok(())
    }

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
            replay.gizmos = crate::scene::Gizmos::simulation();
            self.select_inspector(0);
        }
        replay.apply_render_prefs(
            self.default_orthographic,
            self.effects,
            self.show_statistics,
        );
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
                    Source::Replay { run, index, .. } => Some(Source::Replay {
                        run: Arc::clone(run),
                        index: *index,
                        loader: None,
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
                Source::Camera(view) if !view.is_combined() && view.capture.started() => {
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
                Source::Replay {
                    loader: Some(stream),
                    ..
                } => {
                    stream.cancel();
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
            Source::Replay { run, index, .. } => Some((run, *index)),
            _ => None,
        }
    }

    pub fn recording_loading(&self) -> bool {
        self.tabs
            .iter()
            .find(|tab| Some(tab.id) == self.last_replay)
            .is_some_and(Tab::is_loading)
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

    fn statuses(&self, sample_live: bool) -> Vec<SessionStatus> {
        self.tabs
            .iter()
            .map(|tab| SessionStatus {
                id: tab.id,
                title: tab.title(),
                kind: tab.source.kind(),
                frame: tab.companion_frame(sample_live),
            })
            .collect()
    }
}
