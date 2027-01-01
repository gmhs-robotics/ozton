//! Independent field sessions and the common view of their data.
pub(crate) mod brain_overlay;
mod camera;
pub(crate) mod capabilities {
    use ozton_workspace::field::{Capabilities, World};

    use super::{Source, Workspace};
    use crate::{app::commands::Action, shell::commands::Command};

    #[derive(Clone, Copy)]
    pub(crate) struct Provider {
        pub label: &'static str,
        pub icon: &'static str,
        pub command: fn() -> Command,
        pub claims: Capabilities,
    }

    const PHYSICAL: Capabilities = Capabilities {
        world: World::Shared("physical"),
        robot: true,
        recordable: true,
    };
    const PRIVATE: Capabilities = Capabilities {
        world: World::Private,
        robot: true,
        recordable: true,
    };
    pub(crate) const USB: Provider = Provider {
        label: "USB",
        icon: "usb",
        command: || Command::AddUsb,
        claims: PHYSICAL,
    };
    pub(crate) const PHONE: Provider = Provider {
        label: "iPhone",
        icon: "camera",
        command: || Command::AddPhone,
        claims: Capabilities {
            robot: false,
            ..PHYSICAL
        },
    };
    pub(crate) const SIMULATION: Provider = Provider {
        label: "Simulation",
        icon: "sim",
        command: || Command::SetupSimulation,
        claims: PRIVATE,
    };
    pub(crate) const RECORDING: Provider = Provider {
        label: "Recording",
        icon: "record",
        command: || Command::Action(Action::OpenRecording),
        claims: Capabilities {
            robot: false,
            recordable: false,
            ..PRIVATE
        },
    };
    pub(crate) const PROVIDERS: &[Provider] = &[SIMULATION, USB, PHONE, RECORDING];

    impl Source {
        pub(super) fn locks_layout(&self) -> bool {
            matches!(self,Self::Simulation(sim) if sim.locked())
        }
        pub(super) fn set_layout(&mut self, layout: crate::scene::FieldLayout) {
            if let Self::Simulation(sim) = self {
                sim.set_field_layout(layout);
            }
        }

        pub(crate) fn provider(&self) -> Option<Provider> {
            match self {
                Self::Shared { .. } => None,
                Self::Usb(_) => Some(USB),
                Self::Camera(_) => Some(PHONE),
                Self::Simulation(_) => Some(SIMULATION),
                Self::Replay { .. } => Some(RECORDING),
            }
        }
        pub(crate) fn remote_control(&self) -> bool {
            self.has_field_control() && matches!(self, Self::Simulation(_))
        }
        pub(crate) fn has_field_control(&self) -> bool {
            match self {
                Self::Usb(live) => live.field_status().is_some_and(|status| status.controller),
                Self::Simulation(sim) => sim.running(),
                _ => false,
            }
        }
    }

    impl Workspace {
        pub(crate) fn admission(&self, provider: Provider) -> Result<(), &'static str> {
            let Some(session) = self.active.and_then(|view| self.session_id(view)) else {
                return Ok(());
            };
            provider.claims.admit(
                self.tabs
                    .iter()
                    .filter(|tab| self.session_id(tab.id) == Some(session))
                    .filter_map(|tab| tab.source.provider().map(|provider| provider.claims)),
            )
        }
    }
}
pub(super) mod companion_network {
    use std::net::{Ipv4Addr, SocketAddr};

    pub(in crate::workspaces) fn interface_target(ip: Ipv4Addr, address: &str) -> SocketAddr {
        const DEFAULT_PORT: u16 = 8710;
        let port = address
            .trim()
            .parse::<SocketAddr>()
            .map_or(DEFAULT_PORT, |addr| addr.port());
        SocketAddr::from((ip, port))
    }

    pub(in crate::workspaces) fn available_interfaces() -> Vec<(String, Ipv4Addr)> {
        let mut out = Vec::new();
        #[cfg(unix)]
        if let Ok(ifaces) = private_interfaces() {
            for (name, ip) in ifaces {
                let label = match name.as_str() {
                    "oztoniphone" => "iPhone USB tether".to_owned(),
                    _ if crate::companion::tailscale_range(ip) => "Tailscale".to_owned(),
                    _ => name,
                };
                out.push((label, ip));
            }
        }
        out.push(("This computer only".to_owned(), Ipv4Addr::LOCALHOST));
        out
    }

    #[cfg(unix)]
    fn private_interfaces() -> nix::Result<Vec<(String, Ipv4Addr)>> {
        use nix::{ifaddrs::getifaddrs, net::if_::InterfaceFlags};

        let mut interfaces: Vec<_> = getifaddrs()?
            .filter_map(|interface| {
                if !interface.flags.contains(InterfaceFlags::IFF_UP)
                    || interface.flags.contains(InterfaceFlags::IFF_LOOPBACK)
                {
                    return None;
                }
                let ip = interface.address?.as_sockaddr_in()?.ip();
                (ip.is_private() || crate::companion::tailscale_range(ip))
                    .then_some((interface.interface_name, ip))
            })
            .collect();
        interfaces
            .sort_unstable_by(|a, b| (a.0 != "oztoniphone", a).cmp(&(b.0 != "oztoniphone", b)));
        interfaces.dedup();
        Ok(interfaces)
    }
}
mod comparison;
pub(crate) mod competition;
mod display;
pub(crate) mod estimate;
pub(crate) mod evidence;
pub(crate) mod field_controls;
pub(crate) mod field_preview;
pub(crate) mod gestures;
mod groups;
mod ipc;
mod mixed;
mod particles;
mod poll;
mod render {
    //! Common field viewport for streamed and recorded telemetry, plus native detached OS windows.
    use std::path::Path;

    use ozton_simulator::ScoreRecord;

    use super::{tab::Telemetry, Source};
    use crate::{render3d::Camera, replay::Replay, scene, App};

    impl Replay {
        pub(crate) fn render_data(
            &self,
            rect: emath::Rect,
            entity: u64,
            data: &Telemetry,
            geometry: &crate::geometry::Geometry,
        ) -> Option<(glam::Mat4, Option<ScoreRecord>)> {
            let cfg = &geometry.cfg;
            let assets = geometry.assets.as_deref();
            let robot = geometry.robot();
            let session = data.scene_session(self.follow_live);
            if rect.width() < 2. || rect.height() < 2. {
                return None;
            }
            let live = data.sample_viewport(self);
            let resolved = ozton_scene::resolution::Query {
                entity,
                session,
                latest: live.as_deref(),
                seconds: self.t,
                policy: self.policy,
                model: robot.map(|r| &r.reconstruction),
                ..Default::default()
            }
            .resolve();
            let fallback = data
                .fallback_pose
                .filter(|_| session.is_none() && live.is_none());
            let position = resolved
                .chassis(cfg.clockwise_heading)
                .map(|m| m.w_axis.truncate())
                .or_else(|| fallback.map(|[x, y, _]| scene::ground(x, y, 0.)));
            let camera = self.build_camera(rect, self.field_camera_target(position), 1., true);
            self.set_scene_camera(&camera);
            let layout = self.field_layout();
            let estimate = self.estimate.borrow();
            let field =
                scene::FieldState::new(&resolved, layout).with_estimate(estimate.frame.as_deref());
            scene::draw(
                session,
                cfg,
                scene::Trail::new(resolved.seconds, self.gizmos.full_trail, self.gizmos.future),
                self.gizmos(),
                assets,
                robot,
                &field,
                &resolved,
                data.session.as_deref(),
            );
            if let Some(pose) = fallback {
                scene::draw_live_robot(pose, cfg, robot, self.gizmos(), None);
            }
            if let Some(plane) = resolved.screen {
                self.brain_screen.draw(plane);
            }
            Some((camera.matrix(), field.score.cloned()))
        }
    }

    impl App {
        pub(crate) fn prepare_field_geometry(&mut self) {
            let root = self
                .manifest
                .as_deref()
                .and_then(Path::parent)
                .unwrap_or(Path::new("."));
            let project = self.project.as_ref();
            let (spec, revision) =
                if project.is_some() && self.field.tabs.iter().any(|tab| tab.data.is_some()) {
                    self.sim_config.robot_spec(root)
                } else {
                    (None, 0)
                };
            for tab in &mut self.field.tabs {
                if tab.data.is_none() {
                    continue;
                }
                let recording = match &tab.source {
                    Source::Replay { run, index, .. } => {
                        run.sessions.get(*index).map(|s| (*index, s.as_ref()))
                    }
                    _ => None,
                };
                self.geometry_cache.prepare(
                    &mut tab.geometry,
                    root,
                    project,
                    spec,
                    if spec.is_some() { revision } else { 0 },
                    matches!(tab.data, Some(super::Data::Camera(_))),
                    recording,
                    &mut self.feedback,
                );
            }
            self.geometry_cache.prune();
        }
    }
}
pub(crate) mod rulebook;
pub(crate) mod scoreboard;
pub(crate) mod sessions;
mod tab;
pub(crate) mod toolbar;
pub(crate) mod transport;
mod ui;
pub(crate) mod viewport;

use std::sync::Arc;

pub(crate) use mixed::CaptureStatus;
pub(crate) use poll::{file_label, format_batch_summary, partition_recording_paths};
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
    closing: std::collections::BTreeSet<u64>,
    pub(crate) draft: Option<Source>,
    pub(crate) draft_layout: crate::scene::FieldLayout,
    draft_estimate: bool,
    choosing_sources: bool,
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
    recording_batches: Vec<poll::RecordingOpenBatch>,
    recording_batch_notices: Vec<Result<String, crate::HubError>>,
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

    pub(crate) fn open_phone(&mut self, publisher: String) -> u64 {
        let existing = self.session_phone(&publisher).or_else(|| {
            self.tabs.iter().find_map(|tab| match &tab.source {
                Source::Camera(view) if view.publisher == publisher => Some(tab.id),
                _ => None,
            })
        });
        if let Some(id) = existing {
            self.inspect_source(id);
            return id;
        }
        self.add(Source::Camera(camera::CameraView::new(publisher)))
    }

    pub(crate) fn open_combined_phones(
        &mut self,
        publishers: Vec<String>,
    ) -> Result<(), crate::HubError> {
        let names = companion::fusion::normalize_selection(&publishers);
        if names.iter().any(|name| {
            !self
                .publishers
                .get(name)
                .is_some_and(|camera| camera.active())
        }) {
            return Err("An iPhone disconnected".into());
        }
        self.begin_live();
        for name in names {
            self.add_phone(name)?;
        }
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

    pub(crate) fn add_phone(&mut self, publisher: String) -> Result<u64, crate::HubError> {
        if let Some(id) = self.session_phone(&publisher) {
            self.inspect_source(id);
            return Ok(id);
        }
        self.attach(Source::Camera(camera::CameraView::new(publisher)))
    }

    pub fn add(&mut self, source: Source) -> u64 {
        self.mount(source, None)
    }

    fn mount(&mut self, source: Source, session: Option<u64>) -> u64 {
        self.next_id += 1;
        let id = self.next_id;
        let follow_live = !matches!(&source, Source::Replay { .. });
        let simulation = matches!(source, Source::Simulation(_));
        let mut replay = Replay::default();
        if simulation {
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
        self.sessions.insert(id, session);
        if session.is_none() && self.active.is_none() && self.choosing_sources {
            self.sessions
                .configure_new(id, self.draft_layout, self.draft_estimate && !simulation);
            self.choosing_sources = false;
        }
        self.bind_layout(id);
        self.draft = None;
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
        if let Some(session) = self.session_id(id) {
            self.finish_capture(session, None);
        }
        self.closing.insert(id);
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
        self.closing.remove(&id);
        self.cancel_batch_tab(id);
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
        self.session_views()
            .map(|(id, tab)| SessionStatus {
                id,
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
