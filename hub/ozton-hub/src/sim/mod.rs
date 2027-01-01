//! Native host autonomous and driver physics simulator runner.

pub(crate) mod behaviors;
mod dashboard {
    use ozton_simulator::SimHardwareStats;

    use super::{
        field_control::{session, SimulationCommand},
        ipc::HardwareReadings,
        Sim,
    };
    use crate::Form;

    impl Sim {
        pub(crate) fn hardware_panel(&self, ui: &mut Form, id: u64) {
            let Some(status) = self.status() else { return };
            let Some(stats) = &status.stats else { return };
            let hardware = &status.hardware;
            let fault = stats.battery_dead
                || !stats.brain_powered
                || hardware
                    .motors
                    .values()
                    .any(|m| m.over_temp || m.current_limited)
                || stats
                    .cables
                    .iter()
                    .any(|(_, c)| c.broken || c.unresolved || !c.derailed.is_empty());
            if fault {
                self.dashboard(ui, id, stats, hardware);
            } else {
                ui.collapsing("Robot health", |ui| self.dashboard(ui, id, stats, hardware));
            }
        }

        fn dashboard(
            &self,
            ui: &mut Form,
            id: u64,
            stats: &SimHardwareStats,
            hardware: &HardwareReadings,
        ) {
            let p = ui.p;
            for (id, cable) in &stats.cables {
                ui.row(|ui| {
                    ui.strong(id);
                    if cable.broken {
                        ui.colored_label(p.red, "Broken");
                    } else if cable.unresolved {
                        ui.colored_label(p.red, "Cannot resolve string");
                    } else if cable.slack_m > 0.0 {
                        ui.colored_label(
                            p.yellow,
                            format!("{:.1} mm slack", cable.slack_m * 1000.0),
                        );
                    } else {
                        ui.monospace(format!("{:.2} N", cable.tension_n));
                    }
                    for n in &cable.derailed {
                        ui.colored_label(p.red, format!("Off pulley {n}"));
                    }
                });
            }
            let low = stats.battery_dead || !stats.brain_powered;
            let over_temp = hardware.motors.values().any(|m| m.over_temp);
            let limited = hardware.motors.values().any(|m| m.current_limited);
            if hardware.battery_capacity.is_none() && !low && !over_temp && !limited {
                return;
            }
            ui.stack(|ui| {
                if let Some(capacity) = hardware.battery_capacity {
                    let color = if low {
                        p.red
                    } else if capacity < 0.2 {
                        p.yellow
                    } else {
                        p.green
                    };
                    ui.row(|ui| {
                        ui.weak("Battery");
                        ui.colored_label(color, format!("{:.0}%", capacity * 100.0));
                    });
                    ui.progress(capacity as f32);
                }
                if low {
                    ui.colored_label(p.red, "Power off · Recharge to continue");
                } else if over_temp {
                    ui.colored_label(p.yellow, "Motor over-temp");
                } else if limited {
                    ui.colored_label(p.yellow, "Current limited");
                }
                if self.bridge.is_some() {
                    ui.row(|ui| {
                        ui.command_button(
                            self.running(),
                            false,
                            "Recharge",
                            session(id, SimulationCommand::Recharge),
                        );
                        ui.command_button(
                            self.running(),
                            false,
                            "Cool",
                            session(id, SimulationCommand::Cool),
                        );
                    });
                }
            });
        }
    }
}
mod demo;
pub(crate) mod field_actions;
mod field_control;
pub(crate) use field_control::SimulationCommand;
mod game_ui;
pub(crate) mod gamepad;
mod ipc;
mod lifecycle;
mod routines;
use ozton_simulation_runner::batch::jobs::{self, PreparedBinary, Routine};
use ozton_simulator::games::ProjectGame;
mod practice;
mod quality;
mod session_settings;
mod timing;

#[derive(Default)]
enum SdCard {
    #[default]
    Project,
    Folder(PathBuf),
    Ejected,
}

use std::{
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    sync::{mpsc, Arc},
    thread,
    time::{Duration, Instant},
};

pub(crate) use ipc::LiveViewport;
pub use ipc::{SimStatus, SimView};
use ozton_simulator::{
    protocol::{btn, ControllerInput, SimSpeed as ProtocolSpeed},
    FieldRegistry, SimRobotSpec,
};
use tokio_util::sync::{CancellationToken, DropGuard};

use crate::{
    build_progress::{BuildProgress, Phase},
    theme::Palette,
    Form,
};

const CONTROLLER_SEND_INTERVAL: Duration = Duration::from_millis(33);

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub enum SimMode {
    #[default]
    Autonomous,
    Driver,
    Disabled,
    Match,
}

impl SimMode {
    pub fn env_name(self) -> &'static str {
        match self {
            Self::Autonomous => "auton",
            Self::Driver => "driver",
            Self::Disabled => "disabled",
            Self::Match => "match",
        }
    }
}

#[derive(Clone, Copy, Default, PartialEq, Eq, Hash)]
pub enum SimSpeed {
    Half,
    #[default]
    Realtime,
    Fast2x,
    Fast4x,
    Sprint,
}

impl SimSpeed {
    pub const ALL: [Self; 5] = [
        Self::Half,
        Self::Realtime,
        Self::Fast2x,
        Self::Fast4x,
        Self::Sprint,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Half => "0.5x",
            Self::Realtime => "1x",
            Self::Fast2x => "2x",
            Self::Fast4x => "4x",
            Self::Sprint => "Sprint",
        }
    }

    pub fn env_name(self) -> &'static str {
        match self {
            Self::Half => "0.5",
            Self::Realtime => "1",
            Self::Fast2x => "2",
            Self::Fast4x => "4",
            Self::Sprint => "sprint",
        }
    }

    pub fn to_protocol(self) -> ProtocolSpeed {
        match self {
            Self::Half => ProtocolSpeed::Scaled(0.5),
            Self::Realtime => ProtocolSpeed::Realtime,
            Self::Fast2x => ProtocolSpeed::Scaled(2.0),
            Self::Fast4x => ProtocolSpeed::Scaled(4.0),
            Self::Sprint => ProtocolSpeed::Sprint,
        }
    }
}

enum SimBuildMessage {
    Line(String),
    Done(Result<routines::BuildResult, crate::HubError>),
}

struct SimBuild {
    cancel: DropGuard,
    rx: mpsc::Receiver<SimBuildMessage>,
    progress: BuildProgress,
}

pub struct Sim {
    layout_id: &'static str,
    catalog: Option<Vec<Routine>>,
    active_binary: Option<Arc<PreparedBinary>>,
    launched_with_route: bool,
    pub route: String,
    routes_root: Option<PathBuf>,
    pub mode: SimMode,
    pub speed: SimSpeed,
    pub seed: u64,
    build: Option<SimBuild>,
    host_features: Option<ozton_simulation_runner::HostFeatures>,
    child: Option<Child>,
    worker: Option<std::fs::File>,
    exit_error: Option<String>,
    stopping_since: Option<Instant>,
    bridge: Option<ipc::IpcBridge>,
    pub model_restart_pending: bool,
    socket_dir: Option<tempfile::TempDir>,
    last_error: Option<String>,
    pending_error: Option<String>,
    feed: ozton_workspace::field::Feed,
    pub(crate) behaviors: behaviors::Session,
    practice: practice::Practice,
    sd_card: SdCard,
    pub(crate) game: ProjectGame,
    load_plan: serde_json::Value,
    field_settings: serde_json::Value,
    pub(crate) pads: gamepad::Bindings,
    ui_controller: ControllerInput,
    last_sent_controllers: [ControllerInput; 2],
    last_controller_send: Instant,
}

impl Default for Sim {
    fn default() -> Self {
        Self {
            game: ProjectGame::default(),
            layout_id: crate::scene::FieldLayout::Empty.id(),
            catalog: None,
            active_binary: None,
            launched_with_route: false,
            route: "default".into(),
            routes_root: None,
            mode: SimMode::Match,
            speed: SimSpeed::Realtime,
            seed: 0x2800_2A00_CAFE_BABE,
            build: None,
            host_features: None,
            child: None,
            worker: None,
            exit_error: None,
            stopping_since: None,
            bridge: None,
            model_restart_pending: false,
            socket_dir: None,
            last_error: None,
            pending_error: None,
            feed: Default::default(),
            behaviors: Default::default(),
            practice: Default::default(),
            sd_card: SdCard::Project,
            load_plan: Default::default(),
            field_settings: Default::default(),
            pads: Default::default(),
            ui_controller: ControllerInput::default(),
            last_sent_controllers: [ControllerInput::idle(0), ControllerInput::idle(1)],
            last_controller_send: Instant::now(),
        }
    }
}

impl Sim {
    pub fn building_host(&self) -> bool {
        self.build.is_some()
    }

    pub fn building(&self) -> bool {
        self.build.is_some() || self.behaviors.batch.running()
    }

    pub fn cancel_build(&self) {
        if let Some(build) = &self.build {
            build.cancel.token().cancel();
        }
    }

    pub fn build_fraction(&self) -> Option<f32> {
        self.build.as_ref()?.progress.fraction()
    }

    pub fn build_stage_label(&self) -> String {
        let Some(build) = &self.build else {
            return String::new();
        };
        match build.progress.phase {
            Phase::Preparing => "Preparing simulator build".into(),
            Phase::Compiling => format!("Compiling simulator · {}", build.progress.counts()),
            _ => "Cargo finished · launching simulator".into(),
        }
    }

    pub fn take_pending_error(&mut self) -> Option<String> {
        self.pending_error.take()
    }

    pub fn touch(&self, x: i16, y: i16) {
        if let Some(bridge) = &self.bridge {
            bridge.send(ipc::SimCommand::Touch(x, y));
        }
    }

    pub fn effective_field_id(&self) -> &str {
        self.layout_id
    }

    pub fn west_side(&self) -> bool {
        self.game.item_node().is_some_and(|node| {
            (node.west_side)(
                self.effective_field_id(),
                &self.route,
                self.practice.alliance,
            )
        })
    }

    pub fn field_layout(&self) -> crate::scene::FieldLayout {
        crate::sim_events::field_layout(self.layout_id).unwrap_or_default()
    }

    pub(crate) fn set_field_layout(&mut self, layout: crate::scene::FieldLayout) {
        if !self.locked() {
            self.layout_id = layout.id();
        }
    }

    pub fn select_route(&mut self, route: &str) {
        self.route = route.to_owned();
    }

    pub fn trace_base(&self) -> Option<PathBuf> {
        Some(self.socket_dir.as_ref()?.path().join("live"))
    }

    pub(crate) fn feed(&self) -> ozton_workspace::field::Feed {
        self.feed.clone()
    }

    pub(crate) fn live_viewport(&self) -> Option<Arc<LiveViewport>> {
        Some(Arc::clone(&self.bridge.as_ref()?.viewport))
    }

    pub fn view(&self) -> Option<Arc<SimView>> {
        self.bridge
            .as_ref()
            .map(|bridge| &bridge.view)
            .and_then(|view| view.lock().ok().map(|view| Arc::clone(&view)))
    }

    pub fn status(&self) -> Option<SimStatus> {
        let s = self.bridge.as_ref()?.status.lock().ok()?.clone();
        s.received.then_some(s)
    }

    pub(crate) fn live_stats(&self) -> Option<Arc<ozton_simulator::SimHardwareStats>> {
        let status = self.bridge.as_ref()?.status.lock().ok()?;
        if status.stats_received_at?.elapsed() >= Duration::from_secs(2) {
            return None;
        }
        status.stats.clone()
    }

    pub fn is_driver_active(&self) -> bool {
        if !self.running() {
            return false;
        }
        if let Some(s) = self.status() {
            return s.competition.mode()
                == ozton_simulator::competition::CompetitionMode::DriverControl;
        }
        self.mode == SimMode::Driver
    }

    pub(crate) fn reset_run(&mut self) {
        self.feed = Default::default();
        self.practice.active = None;
        self.load_plan = Default::default();
        self.last_sent_controllers = [ControllerInput::idle(0), ControllerInput::idle(1)];
        self.ui_controller = ControllerInput::default();
    }

    fn start(&mut self, root: &Path, demo: Option<PathBuf>, discover: bool) {
        self.refresh_routes(Some(root));
        if let Err(error) = SimRobotSpec::discover(root) {
            let msg = error.to_string();
            self.last_error = Some(msg.clone());
            self.pending_error = Some(msg);
            return;
        }
        self.last_error = None;
        self.pending_error = None;
        let project_root = root.to_path_buf();

        let (tx, rx) = mpsc::channel();
        let cancel = CancellationToken::new();
        let cancel_worker = cancel.clone();
        self.build = Some(SimBuild {
            cancel: cancel.drop_guard(),
            rx,
            progress: BuildProgress::default(),
        });
        if let Some(binary) = demo {
            let _ = tx.send(SimBuildMessage::Done(Ok(routines::BuildResult::Demo(
                binary,
            ))));
            return;
        }
        thread::spawn(move || {
            crate::app::journal::event(
                "INFO",
                "build",
                format!("start simulation build project={}", project_root.display()),
            );
            let result = jobs::prepare_binary(&project_root, &cancel_worker, discover, |line| {
                crate::app::journal::event("INFO", "build", line);
                let _ = tx.send(SimBuildMessage::Line(line.to_owned()));
            })
            .map(|build| routines::BuildResult::Project { build, discover });
            let _ = tx.send(SimBuildMessage::Done(result.map_err(Into::into)));
        });
    }

    pub fn poll(
        &mut self,
        root: Option<&Path>,
        draft: &ozton_simulator::behavior::Library,
    ) -> Option<Result<&'static str, crate::HubError>> {
        self.refresh_routes(root);

        if let Some(result) = self.behaviors.batch.poll() {
            return Some(result);
        }
        self.poll_child();

        // Drain streamed build output and check completion
        let mut outcome = None;
        if let Some(build) = self.build.as_mut() {
            for _ in 0..1000 {
                match build.rx.try_recv() {
                    Ok(SimBuildMessage::Line(line)) => {
                        build.progress.observe(&line);
                    }
                    Ok(SimBuildMessage::Done(result)) => {
                        outcome = Some(result);
                        break;
                    }
                    Err(mpsc::TryRecvError::Empty) => break,
                    Err(mpsc::TryRecvError::Disconnected) => {
                        outcome = Some(Err("Simulator build thread stopped unexpectedly".into()));
                        break;
                    }
                }
            }
        }
        if let Some(result) = outcome {
            let cancelled = self
                .build
                .take()
                .is_some_and(|build| build.cancel.token().is_cancelled());
            return Some(match result {
                // A queued success can arrive after the user pressed Cancel.
                Ok(_) if cancelled => Err("Operation cancelled".into()),
                Ok(result) => {
                    let result = self.finish_build(result, root, draft);
                    if let Err(err) = &result {
                        self.last_error = Some(err.to_string());
                    }
                    result
                }
                Err(err) => {
                    let message = err.to_string();
                    if message != "Operation cancelled" {
                        self.last_error = Some(message);
                    }
                    Err(err)
                }
            });
        }
        let draft_changed = self
            .behaviors
            .last_draft
            .as_ref()
            .is_none_or(|last| !last.same_programs(draft));
        if self.running() {
            if let Some(status) = self.status() {
                if status.behavior_draft_ready {
                    if draft_changed {
                        return self.publish_behavior_draft(draft);
                    }
                } else if !self.behaviors.warned_legacy_sdk
                    && (draft_changed || !draft.assigned(&self.route).is_empty())
                {
                    self.behaviors.warned_legacy_sdk = true;
                    return Some(Err("The project SDK uses saved behavior profiles. Update the project SDK to use live profile edits.".into()));
                }
            }
        }
        None
    }

    fn publish_behavior_draft(
        &mut self,
        draft: &ozton_simulator::behavior::Library,
    ) -> Option<Result<&'static str, crate::HubError>> {
        self.behaviors.last_draft = Some(draft.clone());
        let update = draft
            .validate_route(&self.route)
            .map_err(crate::HubError::from)
            .and_then(|()| serde_json::to_vec(draft).map_err(crate::HubError::from));
        match update {
            Ok(json) => {
                if let Some(bridge) = &self.bridge {
                    bridge.send(ipc::SimCommand::LoadBehaviors(json));
                }
            }
            Err(error) => {
                return Some(Err(format!(
                    "Simulator is using the last valid profile draft. {error}"
                )
                .into()));
            }
        }
        None
    }

    /// Poll gamepad & interactive virtual controller inputs and stream `CMD_CONTROLLER`
    /// over IPC whenever state changes or at 30 Hz.
    pub fn poll_driver_input(
        &mut self,
        ctx: &crate::shell::Input,
        active_sim_source: bool,
        pads: &gamepad::Gamepads,
    ) {
        if !self.running() {
            return;
        }
        let enabled = self.is_driver_active() && active_sim_source && ctx.active;
        let inputs = self
            .pads
            .inputs(pads, std::mem::take(&mut self.ui_controller), enabled);
        let refresh = self.last_controller_send.elapsed() >= CONTROLLER_SEND_INTERVAL;
        if refresh || inputs != self.last_sent_controllers {
            if let Some(bridge) = &self.bridge {
                for input in inputs {
                    bridge.send(ipc::SimCommand::Controller(input));
                }
            }
            self.last_sent_controllers = inputs;
            self.last_controller_send = Instant::now();
        }
    }

    fn spawn_binary(
        &mut self,
        root: &Path,
        binary: &Path,
        profiles: &ozton_simulator::behavior::Library,
    ) -> Result<(), crate::HubError> {
        let mut selection = self.selection();
        let spec = SimRobotSpec::discover(root).map_err(|e| e.to_string())?;
        selection.resolve(
            self.game,
            &spec,
            self.catalog.as_deref().unwrap_or_default(),
        )?;
        profiles.validate_route(&self.route)?;
        let worker = ozton_simulation_runner::batch::jobs::try_worker()?
            .ok_or("All simulation workers are busy")?;
        let socket_dir = tempfile::Builder::new()
            .prefix("ozton-sim-")
            .tempdir_in(ozton_simulator::local_socket::temp_root())
            .map_err(|error| format!("Could not create simulator socket directory: {error}"))?;
        let socket_path = socket_dir.path().join("ipc.sock");

        let robot = ozton_simulator::load_project_description(root)
            .ok()
            .map(|manifest| manifest.name);
        let trace = ozton_simulator::behavior::Trace::path(&socket_dir.path().join("live"));
        let mut settings = ozton_simulator::launch::Settings::from_environment();
        settings.set(
            ozton_simulator::behavior::Library::LAUNCH_SETTING,
            serde_json::to_string(profiles)?,
        );
        settings.set(
            ozton_simulator::behavior::Trace::ENV,
            std::path::absolute(trace)?.to_string_lossy(),
        );
        self.practice.active = (self.mode == SimMode::Match).then_some(self.practice.timing);
        settings.remove("OZTON_SIM_TIMING");
        if let Some(timing) = self.practice.active {
            settings.set("OZTON_SIM_TIMING", serde_json::to_string(&timing)?);
        }
        settings.set(
            "OZTON_SIM_FIDELITY",
            serde_json::to_string(&self.fidelity())?,
        );
        settings.set_start(self.launch_start());
        settings.set("OZTON_SIM_SOCKET", socket_path.to_string_lossy());
        settings.set("OZTON_SIM_MODE", self.mode.env_name());
        settings.set("OZTON_SIM_SPEED", self.speed.env_name());
        settings.set("OZTON_SIM_SEED", self.seed.to_string());
        match &self.sd_card {
            SdCard::Project => settings.mount_project_sd(root)?,
            SdCard::Folder(path) => settings.mount_sd(path)?,
            SdCard::Ejected => settings.remove("OZTON_SIM_SD_DIRECTORY"),
        }
        let mut cmd = Command::new(binary);
        selection.configure(&mut settings);
        let start = selection
            .binding
            .is_some()
            .then(|| {
                let mode = ozton_simulator::competition::RunMode::resolve(self.game, |key| {
                    settings.get(key).map(str::to_owned)
                })?;
                Ok::<_, serde_json::Error>((selection, mode, self.speed.to_protocol()))
            })
            .transpose()?;
        settings.configure_child(&mut cmd)?;
        cmd.stdout(Stdio::null());
        let launched_with_route = start.is_some();
        let bridge = ipc::IpcBridge::bind(
            socket_path,
            self.feed.clone(),
            robot,
            self.game,
            self.layout_id,
            start,
        )?;
        let child = cmd
            .current_dir(root)
            .stderr(Stdio::null())
            .spawn()
            .map_err(|e| format!("Could not start simulated robot binary: {e}"))?;

        self.socket_dir = Some(socket_dir);
        self.launched_with_route = launched_with_route;
        self.model_restart_pending = false;
        self.bridge = Some(bridge);
        self.worker = Some(worker);
        self.child = Some(child);
        self.behaviors.last_draft = Some(profiles.clone());
        self.behaviors.warned_legacy_sdk = false;
        Ok(())
    }

    fn controller_widget(&mut self, ui: &mut Form, p: Palette) {
        let driver = self.is_driver_active();
        let Some(slot) = self.pads.screen_slot() else {
            return;
        };
        let active_input = self.last_sent_controllers[slot];
        ui.collapsing(
            if slot == 0 {
                "On-screen primary controller"
            } else {
                "On-screen partner controller"
            },
            |ui| {
                if !driver {
                    ui.label(
                        "Switch to Driver Control to drive with a gamepad or virtual controller.",
                    );
                }
                let mut next_ui = ControllerInput::default();
                ui.row(|ui| {
                    ui.stack(|ui| {
                        ui.row(|ui| {
                            if hold_button(ui, "L1", (active_input.buttons & btn::L1) != 0, p) {
                                next_ui.buttons |= btn::L1;
                            }
                            if hold_button(ui, "L2", (active_input.buttons & btn::L2) != 0, p) {
                                next_ui.buttons |= btn::L2;
                            }
                        });
                        let (lx, ly) =
                            stick_pad(ui, "L Stick", active_input.left_x, active_input.left_y, p);
                        next_ui.left_x = lx;
                        next_ui.left_y = ly;
                    });

                    ui.stack(|ui| {
                        ui.row(|ui| {
                            if hold_button(ui, "R1", (active_input.buttons & btn::R1) != 0, p) {
                                next_ui.buttons |= btn::R1;
                            }
                            if hold_button(ui, "R2", (active_input.buttons & btn::R2) != 0, p) {
                                next_ui.buttons |= btn::R2;
                            }
                        });
                        let (rx, ry) =
                            stick_pad(ui, "R Stick", active_input.right_x, active_input.right_y, p);
                        next_ui.right_x = rx;
                        next_ui.right_y = ry;
                    });
                });

                ui.row(|ui| {
                    for (label, mask) in [
                        ("Up", btn::UP),
                        ("Down", btn::DOWN),
                        ("Left", btn::LEFT),
                        ("Right", btn::RIGHT),
                        ("X", btn::X),
                        ("Y", btn::Y),
                        ("A", btn::A),
                        ("B", btn::B),
                    ] {
                        if hold_button(ui, label, (active_input.buttons & mask) != 0, p) {
                            next_ui.buttons |= mask;
                        }
                    }
                });
                self.ui_controller = next_ui;
            },
        );
    }
}

fn hold_button(ui: &mut Form, label: &str, active: bool, _: Palette) -> bool {
    ui.hold(label, active)
}
fn stick_pad(ui: &mut Form, title: &str, _: i8, _: i8, _: Palette) -> (i8, i8) {
    ui.stick(title)
}
fn field_display_name(id: &str) -> &str {
    FieldRegistry::builtin(id).map_or(id, |layout| layout.label)
}

fn route_display_name(route: &str) -> String {
    match route {
        "blue_right" => "Blue Right".into(),
        "red_left" => "Red Left".into(),
        "skills" => "Skills".into(),
        "default" => "Default".into(),
        other => other.replace('_', " "),
    }
}
