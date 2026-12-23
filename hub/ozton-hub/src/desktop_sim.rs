//! Native host autonomous and driver physics simulator runner.

mod behaviors;
mod dashboard;
mod gamepad;
mod ipc;
mod override_game;
mod practice;
mod referee;
mod timing;

use std::{
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    sync::{mpsc, Arc},
    thread,
    time::{Duration, Instant},
};

pub use ipc::{SimStatus, SimView};
use ozton_sim_core::{
    protocol::{btn, ControllerInput, SimSpeed as ProtocolSpeed},
    FieldRegistry, PhysicsBackend, PhysicsParams, SimRobotSpec,
};

use crate::{theme::Palette, Form};

const DEFAULT_ROUTES: [&str; 1] = ["default"];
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

#[derive(Clone, Copy, Default, PartialEq, Eq)]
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

pub struct Sim {
    pub field_id: String,
    pub use_custom_field: bool,
    pub custom_field_path: String,
    pub route: String,
    pub available_routes: Vec<String>,
    routes_root: Option<PathBuf>,
    pub mode: SimMode,
    pub speed: SimSpeed,
    backend: PhysicsBackend,
    pub seed: u64,
    build_rx: Option<mpsc::Receiver<Result<PathBuf, String>>>,
    child: Option<Child>,
    bridge: Option<ipc::IpcBridge>,
    socket_dir: Option<tempfile::TempDir>,
    last_capture: Option<PathBuf>,
    last_error: Option<String>,
    last_view: Option<Arc<std::sync::Mutex<Arc<SimView>>>>,
    behaviors: behaviors::Editor,
    practice: practice::Practice,
    load_plan: override_game::DropPlan,
    pads: gamepad::Gamepads,
    ui_controller: ControllerInput,
    last_sent_controllers: [ControllerInput; 2],
    last_controller_send: Instant,
}

impl Default for Sim {
    fn default() -> Self {
        Self {
            field_id: "empty".into(),
            use_custom_field: false,
            custom_field_path: String::new(),
            route: "default".into(),
            available_routes: DEFAULT_ROUTES.iter().map(|s| (*s).to_owned()).collect(),
            routes_root: None,
            mode: SimMode::Autonomous,
            speed: SimSpeed::Realtime,
            backend: PhysicsBackend::default(),
            seed: 0x2800_2A00_CAFE_BABE,
            build_rx: None,
            child: None,
            bridge: None,
            socket_dir: None,
            last_capture: None,
            last_error: None,
            last_view: None,
            behaviors: Default::default(),
            practice: Default::default(),
            load_plan: Default::default(),
            pads: Default::default(),
            ui_controller: ControllerInput::default(),
            last_sent_controllers: [ControllerInput::idle(0), ControllerInput::idle(1)],
            last_controller_send: Instant::now(),
        }
    }
}

impl Drop for Sim {
    fn drop(&mut self) {
        self.stop();
    }
}

impl Sim {
    pub fn building(&self) -> bool {
        self.build_rx.is_some() || self.behaviors.batch.running()
    }

    pub fn running(&self) -> bool {
        self.child.is_some()
    }

    pub fn touch(&self, x: i16, y: i16) {
        if let Some(bridge) = &self.bridge {
            bridge.send(ipc::SimCommand::Touch(x, y));
        }
    }

    pub fn effective_field_id(&self) -> &str {
        if self.use_custom_field && !self.custom_field_path.trim().is_empty() {
            self.custom_field_path.trim()
        } else {
            &self.field_id
        }
    }

    pub fn field_layout(&self) -> crate::scene::FieldLayout {
        crate::sim_events::field_layout(self.effective_field_id())
            .unwrap_or(crate::scene::FieldLayout::Match)
    }

    pub fn refresh_routes(&mut self, root: Option<&Path>) {
        let next_root = root.map(Path::to_path_buf);
        if self.routes_root == next_root {
            return;
        }
        self.force_refresh_routes(root);
    }

    pub fn force_refresh_routes(&mut self, root: Option<&Path>) {
        let changed_project = self.routes_root.as_deref() != root;
        if changed_project {
            self.behaviors = Default::default();
            self.practice = Default::default();
            // Discard the build result when switching to another project.
            self.build_rx = None;
        }
        self.routes_root = root.map(Path::to_path_buf);
        let discovered: Vec<String> = root
            .and_then(|r| SimRobotSpec::discover(r).ok())
            .map(|spec| {
                if changed_project {
                    self.practice.fidelity = spec.physics.fidelity;
                }
                self.behaviors.links = spec.bodies.iter().map(|b| b.id.clone()).collect();
                self.practice.starts = spec
                    .start_poses
                    .iter()
                    .map(|(name, sp)| (name.clone(), [sp.x_m, sp.y_m, sp.heading_rad]))
                    .collect();
                self.practice.starts.keys().cloned().collect()
            })
            .unwrap_or_default();
        self.available_routes = if discovered.is_empty() {
            DEFAULT_ROUTES.iter().map(|s| (*s).to_owned()).collect()
        } else {
            discovered
        };
        if !self.available_routes.iter().any(|r| r == &self.route) {
            if let Some(preferred) = ["default"]
                .into_iter()
                .find(|p| self.available_routes.iter().any(|r| r == p))
            {
                self.route = preferred.to_owned();
            } else if let Some(first) = self.available_routes.first() {
                self.route = first.clone();
            }
        }
    }

    pub fn capture_path(&self) -> Option<&Path> {
        if let Some(b) = &self.bridge {
            return Some(b.capture_path.as_path());
        }
        self.last_capture.as_deref()
    }

    pub fn view(&self) -> Option<Arc<SimView>> {
        self.bridge
            .as_ref()
            .map(|bridge| &bridge.view)
            .or(self.last_view.as_ref())
            .and_then(|view| view.lock().ok().map(|view| Arc::clone(&view)))
    }

    pub fn status(&self) -> Option<SimStatus> {
        let s = self.bridge.as_ref()?.status.lock().ok()?.clone();
        s.received.then_some(s)
    }

    pub fn load_params(&self, params: PhysicsParams) {
        if self.running() {
            if let Some(bridge) = &self.bridge {
                bridge.send(ipc::SimCommand::LoadParams(Box::new(params)));
            }
        }
    }

    pub fn is_driver_active(&self) -> bool {
        if !self.running() {
            return false;
        }
        if let Some(s) = self.status() {
            return (s.comp_status & 0x03) == 0;
        }
        self.mode == SimMode::Driver
    }

    pub fn stop(&mut self) {
        self.ui_controller = ControllerInput::default();
        self.last_sent_controllers = [ControllerInput::idle(0), ControllerInput::idle(1)];
        if let Some(bridge) = self.bridge.take() {
            self.last_capture = Some(bridge.capture_path.clone());
            self.last_view = Some(Arc::clone(&bridge.view));
            bridge.send(ipc::SimCommand::Quit);
        }
        {
            self.socket_dir = None;
        }
        if let Some(mut child) = self.child.take() {
            let _ = child.kill();
            let _ = child.wait();
        }
    }

    fn start(&mut self, root: &Path) {
        self.refresh_routes(Some(root));
        if let Err(error) = SimRobotSpec::discover(root) {
            self.last_error = Some(error.to_string());
            return;
        }
        self.last_error = None;
        self.stop();
        let project_root = root.to_path_buf();
        let (tx, rx) = mpsc::channel();
        self.build_rx = Some(rx);
        thread::spawn(move || {
            let res =
                ozton_sim_opt::build_host_sim_binary(&project_root).map_err(|e| e.to_string());
            let _ = tx.send(res);
        });
    }

    pub fn poll(&mut self, root: Option<&Path>) -> Option<Result<&'static str, String>> {
        self.refresh_routes(root);

        if let Some(result) = self.behaviors.batch.poll() {
            return Some(result);
        }
        // Check if child exited on its own
        if let Some(child) = self.child.as_mut() {
            if let Ok(Some(_status)) = child.try_wait() {
                self.child = None;
                if let Some(b) = &self.bridge {
                    self.last_capture = Some(b.capture_path.clone());
                }
                if let Some(error) = self
                    .socket_dir
                    .as_ref()
                    .and_then(|dir| ozton_sim_core::local_socket::child_failure(dir.path()))
                {
                    self.last_error = Some(error.clone());
                    return Some(Err(error));
                }
            }
        }

        // Check if build completed
        if let Some(rx) = &self.build_rx {
            match rx.try_recv() {
                Ok(Ok(bin)) => {
                    self.build_rx = None;
                    if let Some(root) = root {
                        match self.spawn_binary(root, &bin) {
                            Ok(()) => return Some(Ok("Simulation started")),
                            Err(err) => {
                                self.last_error = Some(err.clone());
                                return Some(Err(err));
                            }
                        }
                    }
                    return Some(Ok("Simulator binary built"));
                }
                Ok(Err(err)) => {
                    self.build_rx = None;
                    self.last_error = Some(err.clone());
                    return Some(Err(err));
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.build_rx = None;
                    return Some(Err("Simulator build thread stopped unexpectedly".into()));
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }
        None
    }

    /// Poll keyboard & interactive virtual controller inputs and stream `CMD_CONTROLLER`
    /// over IPC whenever state changes or at 30 Hz.
    pub fn poll_driver_input(&mut self, ctx: &crate::desktop_shell::Keys, active_sim_source: bool) {
        if !self.running() {
            return;
        }
        let mut inputs = self.pads.poll();
        if self.is_driver_active() && active_sim_source && ctx.active {
            let keyboard = if ctx.typing {
                ControllerInput::idle(0)
            } else {
                poll_keyboard_controller(ctx)
            };
            inputs[0] = combine_controller(
                combine_controller(inputs[0], keyboard),
                std::mem::take(&mut self.ui_controller),
            );
        } else {
            self.ui_controller = ControllerInput::idle(0);
            inputs = inputs.map(ControllerInput::released);
        }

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

    // A synchronous GPU readback can take longer than the 0.5 ms substep.
    // Keep firmware on the simulation clock and preserve the user's CPU speed.
    fn run_speed(&self) -> SimSpeed {
        match self.backend {
            PhysicsBackend::Cpu => self.speed,
            PhysicsBackend::Gpu => SimSpeed::Sprint,
        }
    }

    fn spawn_binary(&mut self, root: &Path, binary: &Path) -> Result<(), String> {
        let runs_dir = root.join("runs");
        std::fs::create_dir_all(&runs_dir)
            .map_err(|error| format!("Could not create runs folder: {error}"))?;
        let capture_path = runs_dir.join(crate::desktop_field::capture_name("sim"));
        let socket_dir = tempfile::Builder::new()
            .prefix("ozton-sim-")
            .tempdir_in(ozton_sim_core::local_socket::temp_root())
            .map_err(|error| format!("Could not create simulator socket directory: {error}"))?;
        let socket_path = socket_dir.path().join("ipc.sock");

        let robot = ozton_sim_core::load_project_description(root)
            .ok()
            .map(|manifest| manifest.name);
        let trace = ozton_sim_core::behavior::Trace::path(&capture_path);
        let profiles = ozton_sim_core::behavior::Library::load(root)?;
        let bridge = ipc::IpcBridge::bind(socket_path.clone(), capture_path, robot)?;
        let mut cmd = Command::new(binary);
        cmd.env_remove("OZTON_SIM_BEHAVIOR_STRESS")
            .env_remove(ozton_sim_core::behavior::Trace::ENV);
        if !profiles.assigned(&self.route).is_empty() {
            cmd.env(
                ozton_sim_core::behavior::Trace::ENV,
                std::path::absolute(trace).map_err(|e| e.to_string())?,
            );
            if self.behaviors.stress {
                cmd.env("OZTON_SIM_BEHAVIOR_STRESS", "1");
            }
        }
        self.practice.active = (self.mode == SimMode::Match).then_some(self.practice.timing);
        if let Some(timing) = self.practice.active {
            cmd.env(
                "OZTON_SIM_TIMING",
                serde_json::to_string(&timing).map_err(|e| e.to_string())?,
            );
        }
        cmd.env(
            "OZTON_SIM_FIDELITY",
            serde_json::to_string(&self.practice.fidelity).map_err(|e| e.to_string())?,
        );
        cmd.env_remove("OZTON_SIM_START_POSE");
        if self.practice.custom {
            let [x, y, h] = self.start_pose();
            cmd.env("OZTON_SIM_START_POSE", format!("{x},{y},{h}"));
        }
        let child = cmd
            .current_dir(root)
            .env(PhysicsBackend::ENV, self.backend.as_str())
            .env("OZTON_SIM_SOCKET", &socket_path)
            .env("OZTON_SIM_FIELD", self.effective_field_id())
            .env("OZTON_SIM_ROUTE", &self.route)
            .env(
                "OZTON_SIM_ALLIANCE",
                self.practice.alliance.unwrap_or("auto"),
            )
            .env("OZTON_SIM_MODE", self.mode.env_name())
            .env("OZTON_SIM_SPEED", self.run_speed().env_name())
            .env("OZTON_SIM_SEED", self.seed.to_string())
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .map_err(|e| format!("Could not start simulated robot binary: {e}"))?;

        self.last_view = None;
        self.socket_dir = Some(socket_dir);
        self.bridge = Some(bridge);
        self.child = Some(child);
        Ok(())
    }

    pub fn toolbar(&mut self, ui: &mut Form, root: Option<&Path>) -> Option<PathBuf> {
        self.refresh_routes(root);
        let p = ui.p;
        let mut review_capture = None;

        // 1. Live status + primary action card
        ui.panel(|ui| {
            if self.building() {
                ui.colored_label(p.yellow, "Building simulator…");
            } else if self.running() {
                if let Some(s) = self.status() {
                    if s.colliding {
                        ui.colored_label(p.yellow, "● Contact");
                    } else if (s.comp_status & 0x01) != 0 {
                        ui.colored_label(p.yellow, "● Disabled");
                    } else if (s.comp_status & 0x02) != 0 {
                        ui.colored_label(p.green, "● Autonomous");
                    } else {
                        ui.colored_label(p.blue, "● Driver control");
                    }
                    if let Some(left) = self.match_time_left_s(s.time_s) {
                        ui.strong(if left <= 0.0 {
                            "Match over".to_owned()
                        } else {
                            format!("{left:.0}s remaining")
                        });
                    }
                } else {
                    ui.colored_label(p.yellow, "Starting…");
                }
            } else {
                ui.weak("Ready to run");
            }

            let can_run = root.is_some() && !self.building();
            let run_label = if self.running() {
                "Restart"
            } else {
                match self.mode {
                    SimMode::Autonomous => "Start Auton",
                    SimMode::Driver => "Start Driver",
                    SimMode::Disabled => "Start Sim",
                    SimMode::Match => "Start Match",
                }
            };
            ui.row(|ui| {
                if ui.enabled(can_run, |ui| ui.primary(run_label)) {
                    if let Some(root) = root {
                        self.start(root);
                    }
                }
                if self.running() && ui.button("Stop") {
                    self.stop();
                }
            });

            // Live competition state switch when running — prominent and 1-click!
            if self.running() {
                if let Some(bridge) = &self.bridge {
                    let comp = self
                        .status()
                        .map_or(ozton_sim_core::competition::DISABLED, |s| s.comp_status);
                    let is_disabled = (comp & 0x01) != 0;
                    let is_auton = !is_disabled && (comp & 0x02) != 0;
                    let is_driver = !is_disabled && (comp & 0x02) == 0;
                    ui.segmented(|ui| {
                        if ui.seg_button("Off", is_disabled, p.yellow, gpui::rgb(0x121317)) {
                            self.practice.active = None;
                            bridge.send(ipc::SimCommand::SetCompetition(
                                ozton_sim_core::competition::DISABLED,
                            ));
                        }
                        if ui.seg_button("Auton", is_auton, p.green, gpui::rgb(0x121317)) {
                            self.practice.active = None;
                            bridge.send(ipc::SimCommand::SetCompetition(
                                ozton_sim_core::competition::AUTONOMOUS,
                            ));
                        }
                        if ui.seg_button("Driver", is_driver, p.blue, gpui::rgb(0xFFFFFF)) {
                            self.practice.active = None;
                            bridge.send(ipc::SimCommand::SetCompetition(
                                ozton_sim_core::competition::DRIVER,
                            ));
                        }
                    });
                    ui.row(|ui| {
                        if ui.button("Reset robot") {
                            let [x, y, h] = self.start_pose();
                            bridge.send(ipc::SimCommand::ResetPose(x, y, h));
                        }
                        if ui.button("Reset field") {
                            bridge.send(ipc::SimCommand::ResetWorld);
                        }
                    });
                }
            }
        });

        if let Some(root) = root {
            let capture = self.capture_path().map(Path::to_owned);
            let field = self.effective_field_id().to_string();
            self.behaviors.panel(
                ui,
                root,
                &self.route,
                &field,
                capture.as_deref(),
                self.running(),
            );
            review_capture = self.test_panel(ui, root, &field);
        }
        self.referee_panel(ui);

        // 2. When stopped, show clear Field, Mode, and Start Position cards!
        if !self.running() && !self.building() {
            ui.panel(|ui| {
                ui.weak("Field");
                ui.row(|ui| {
                    for &id in FieldRegistry::list_ids() {
                        let selected = !self.use_custom_field && self.field_id == id;
                        if ui.action(true, selected, field_display_name(id)) {
                            if !selected {
                                if let Some(layout) = FieldRegistry::builtin(id) {
                                    self.practice.timing = timing::preset(layout.mode);
                                }
                            }
                            self.use_custom_field = false;
                            self.field_id = id.to_owned();
                        }
                    }
                    if ui.action(true, self.use_custom_field, "Custom…") {
                        self.use_custom_field = true;
                        if let Some(path) = rfd::FileDialog::new()
                            .add_filter("Field spec", &["json", "yaml", "yml"])
                            .pick_file()
                        {
                            self.custom_field_path = path.display().to_string();
                        }
                    }
                });
                if self.use_custom_field {
                    ui.text(&mut self.custom_field_path, "Field JSON/YAML path…");
                }
            });
            self.mode_and_start(ui);
        }

        // 3. Sim settings (speed + physics) tucked cleanly into a collapsible card
        ui.card_section("Sim settings", false, |ui| {
            ui.weak("Physics backend");
            if self.running() || self.building() {
                ui.label(self.backend.as_str().to_uppercase());
            } else {
                ui.segmented(|ui| {
                    ui.seg(&mut self.backend, PhysicsBackend::Cpu, "CPU", p.accent, p.on_action);
                    ui.seg(&mut self.backend, PhysicsBackend::Gpu, "GPU", p.accent, p.on_action);
                });
            }
            if self.backend == PhysicsBackend::Gpu {
                ui.weak("Experimental GPU solver with CPU collision detection. Uses Sprint timing. Results and speed may differ.");
            } else {
                ui.weak("Speed");
                let prev_speed = self.speed;
                ui.segmented(|ui| {
                    for s in SimSpeed::ALL {
                        ui.seg(&mut self.speed, s, s.label(), p.accent, p.on_action);
                    }
                });
                if self.speed != prev_speed {
                    if let Some(bridge) = &self.bridge {
                        bridge.send(ipc::SimCommand::SetSpeed(self.speed.to_protocol()));
                    }
                }
            }
            ui.separator();
            ui.weak("Physics");
            self.physics_settings(ui);
            if !self.running() {
                if let Some(path) = self
                    .capture_path()
                    .filter(|p| p.is_file())
                    .map(Path::to_path_buf)
                {
                    ui.separator();
                    if ui.button("Open last log") {
                        review_capture = Some(path);
                    }
                }
            }
        });

        review_capture
    }

    /// Simulator-only interactive controls (error banner + battery + controller).
    pub fn controls_panel(&mut self, ui: &mut Form, has_session: bool) {
        let p = ui.p;
        if let Some(err) = &self.last_error {
            ui.colored_label(p.red, err);
        }
        if self.running() {
            if let Some(status) = self.status() {
                if let Some(stats) = &status.stats {
                    self.dashboard(ui, stats, &status.hardware);
                }
            }
            if self.is_driver_active() {
                ui.weak("Use a plugged-in controller, or WASD + Arrows to drive.");
            }
            ui.card_section("Controllers", false, |ui| {
                self.pads.controls(ui);
                self.controller_widget(ui, p);
            });
        } else if !has_session {
            ui.weak("Pick a field, mode, and start position above, then click Start.");
        }
    }

    fn controller_widget(&mut self, ui: &mut Form, p: Palette) {
        let driver = self.is_driver_active();
        let active_input = self.last_sent_controllers[0];
        ui.collapsing("Virtual primary controller", |ui| {
            if !driver {
                ui.label(
                    "Switch to Driver Control to drive with keyboard or virtual controller.",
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
                    let (lx, ly) = stick_pad(
                        ui,
                        "L Stick",
                        active_input.left_x,
                        active_input.left_y,
                        p,
                    );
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
                    let (rx, ry) = stick_pad(
                        ui,
                        "R Stick",
                        active_input.right_x,
                        active_input.right_y,
                        p,
                    );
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
            ui.label(
                "Keys: WASD = L stick · Arrows = R stick · Q/E = L1/L2 · U/O or Shift/Ctrl = R1/R2 · Space/B, X, Y, Z = B/X/Y/A",
            );
            self.ui_controller = next_ui;
        });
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

fn poll_keyboard_controller(ctx: &crate::desktop_shell::Keys) -> ControllerInput {
    let axis = |pos: &str, neg: &str| -> i8 {
        match (ctx.key_down(pos), ctx.key_down(neg)) {
            (true, false) => 127,
            (false, true) => -127,
            _ => 0,
        }
    };

    let mut buttons = 0u16;
    if ctx.key_down("q") {
        buttons |= btn::L1;
    }
    if ctx.key_down("e") {
        buttons |= btn::L2;
    }
    if ctx.key_down("u") || ctx.modifiers.shift {
        buttons |= btn::R1;
    }
    if ctx.key_down("o") || ctx.modifiers.control {
        buttons |= btn::R2;
    }
    if ctx.key_down("space") || ctx.key_down("b") {
        buttons |= btn::B;
    }
    if ctx.key_down("x") {
        buttons |= btn::X;
    }
    if ctx.key_down("y") {
        buttons |= btn::Y;
    }
    if ctx.key_down("z") {
        buttons |= btn::A;
    }

    ControllerInput {
        id: 0,
        connected: true,
        left_x: axis("d", "a"),
        left_y: axis("w", "s"),
        right_x: axis("right", "left"),
        right_y: axis("up", "down"),
        buttons,
    }
}

fn combine_controller(kb: ControllerInput, ui: ControllerInput) -> ControllerInput {
    let pick = |a: i8, b: i8| if b != 0 { b } else { a };
    ControllerInput {
        id: 0,
        connected: true,
        left_x: pick(kb.left_x, ui.left_x),
        left_y: pick(kb.left_y, ui.left_y),
        right_x: pick(kb.right_x, ui.right_x),
        right_y: pick(kb.right_y, ui.right_y),
        buttons: kb.buttons | ui.buttons,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn speed_conversion_and_controller_combine_work() {
        assert_eq!(SimSpeed::Half.to_protocol(), ProtocolSpeed::Scaled(0.5));
        assert_eq!(SimSpeed::Realtime.to_protocol(), ProtocolSpeed::Realtime);
        assert_eq!(SimSpeed::Fast2x.to_protocol(), ProtocolSpeed::Scaled(2.0));
        assert_eq!(SimSpeed::Fast4x.to_protocol(), ProtocolSpeed::Scaled(4.0));
        assert_eq!(SimSpeed::Sprint.to_protocol(), ProtocolSpeed::Sprint);

        let kb = ControllerInput {
            left_y: 127,
            buttons: btn::L1,
            ..ControllerInput::default()
        };
        let ui = ControllerInput {
            right_x: -90,
            buttons: btn::A,
            ..ControllerInput::default()
        };
        let combined = combine_controller(kb, ui);
        assert_eq!(combined.left_y, 127);
        assert_eq!(combined.right_x, -90);
        assert_eq!(combined.buttons, btn::L1 | btn::A);
    }
}
