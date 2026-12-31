//! Independent field sessions and the common view of their data.
pub(crate) mod brain_overlay;
mod camera;
pub(super) mod companion_network;
mod comparison;
pub(crate) mod competition;
mod display;
pub(crate) mod evidence;
pub(crate) mod field_controls;
pub(crate) mod field_preview;
pub(crate) mod gestures;
mod groups;
mod ipc;
mod mixed;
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
    detached_controller: Option<u64>,
    split: Option<groups::Split>,
    pub last_replay: Option<u64>,
    next_id: u64,
    pub(crate) live_setup: bool,
    sessions: mixed::Sessions,
    tiled: bool,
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
    offline_phones: Vec<String>,
    last_snapshot: Option<std::time::Instant>,
    retry_pairing: Option<std::time::Instant>,
    publishers: std::collections::BTreeMap<String, companion::Camera>,
    pub(crate) devices: crate::workspaces::devices::DevicesState,
    pub pending_recordings: std::collections::VecDeque<std::path::PathBuf>,
    comparison: comparison::Comparison,
}

pub(crate) const SIM_SETTINGS_TAB: usize = 4;
pub(crate) const BEHAVIOR_PROFILES_TAB: usize = 5;

impl Workspace {
    pub(crate) fn active_is_simulation(&self) -> bool {
        self.tabs
            .iter()
            .any(|tab| Some(tab.id) == self.active && matches!(tab.source, Source::Simulation(_)))
    }

    pub(crate) fn visible_inspector_tab(&self) -> usize {
        if self.inspector_tab >= SIM_SETTINGS_TAB && !self.active_is_simulation() {
            0
        } else {
            self.inspector_tab
        }
    }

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

    pub(crate) fn paired_phones(&self) -> std::collections::BTreeMap<String, bool> {
        match &self.listener {
            Some(listener) => listener.paired_phones(),
            None => self
                .offline_phones
                .iter()
                .cloned()
                .map(|id| (id, false))
                .collect(),
        }
    }

    pub(crate) fn remove_phone(&mut self, id: &str) -> Result<(), crate::HubError> {
        if let Some(listener) = &self.listener {
            listener.remove_phone(id)?;
        } else {
            companion::remove_saved_phone(id)?;
        }
        self.publishers.remove(id);
        self.offline_phones.retain(|phone| phone != id);
        self.devices.selected_cameras.retain(|phone| phone != id);
        Ok(())
    }

    pub(crate) fn pause_companion_listener(&mut self) -> Result<(), crate::HubError> {
        if let Some(listener) = &self.listener {
            listener.pause()?;
        }
        self.retry_pairing = None;
        self.checked_pairing = true;
        self.stop_listener();
        self.hide_pairing_code();
        Ok(())
    }

    pub(crate) fn stop_companion_listener(&mut self) -> Result<(), crate::HubError> {
        self.retry_pairing = None;
        self.stop_listener();
        self.hide_pairing_code();
        self.listener_error.clear();
        companion::forget()?;
        self.offline_phones.clear();
        self.devices.selected_cameras.clear();
        Ok(())
    }

    pub(crate) fn hide_pairing_code(&mut self) {
        if let Some(listener) = &self.listener {
            listener.cancel_invitation();
        }
        self.pairing_code = None;
        self.devices.pairing = Default::default();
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

    pub(crate) fn start_phone_recording(&mut self, id: u64) -> Result<(), crate::HubError> {
        if self.companion_project.is_none() {
            return Err("Open a project to record iPhone poses".into());
        }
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
        self.publishers
            .values()
            .filter(|camera| camera.active())
            .count()
    }

    pub(crate) fn add_phone(&mut self, publisher: String) -> u64 {
        if let Some(id) = self.session_phone(&publisher) {
            self.focus(id);
            return id;
        }
        self.attach(Source::Camera(camera::CameraView::new(publisher)))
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
            controls: None,
            id,
            input: id,
            entity: id,
            overlays: Vec::new(),
            hidden: Default::default(),
            source,
            replay,
            geometry: Geometry::default(),
            data: None,
            pinned: true,
            detached: false,
            background: false,
        });
        self.sessions.insert(id);
        self.live_setup = false;
        self.join_focused_group(id);
        id
    }

    pub fn reset_layout(&mut self) {
        self.set_split(None, SplitMode::Single);
        self.inspector_open = None;
        self.hide_timeline = false;
    }

    pub fn close(&mut self, id: u64) {
        if self.release_view(id) {
            return;
        }
        if let Some(session) = self.phone_capture_session(id) {
            self.finish_capture(session, None);
        }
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
        if self.detached_controller == Some(id) {
            self.detached_controller = None;
        }
        let removed = self.tabs.remove(index);
        if !self.tabs.iter().any(|t| t.input == removed.input) {
            self.sessions.remove(removed.input);
        }
        if !removed.detached {
            self.leave_group(id);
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
                playing: tab.replay.is_playing(),
                viewport: match &tab.data {
                    Some(Data::Telemetry(data)) if data.streaming && tab.replay.follow_live => {
                        data.viewport.clone()
                    }
                    _ => None,
                },
                recording: match &tab.data {
                    Some(Data::Telemetry(data)) => {
                        data.scene_snapshot(tab.replay.follow_live).cloned()
                    }
                    _ => None,
                },
            })
            .collect()
    }
}
