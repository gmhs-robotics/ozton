//! Native host autonomous and driver physics simulator runner.

#[cfg(unix)]
mod dashboard;
mod gamepad;
#[cfg(unix)]
mod ipc;
mod practice;

use std::{
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    sync::{mpsc, Arc},
    thread,
    time::{Duration, Instant},
};

use eframe::egui as eg;
#[cfg(unix)]
pub use ipc::{SimStatus, SimView};
use ozton_sim_core::{
    protocol::{btn, ControllerInput, SimSpeed as ProtocolSpeed},
    FieldRegistry, PhysicsParams, SimRobotSpec,
};

use crate::{theme, theme::Palette};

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
    pub fn label(self) -> &'static str {
        match self {
            Self::Autonomous => "Autonomous",
            Self::Driver => "Driver Control",
            Self::Disabled => "Disabled",
            Self::Match => "Competition",
        }
    }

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
    pub seed: u64,
    build_rx: Option<mpsc::Receiver<Result<PathBuf, String>>>,
    child: Option<Child>,
    #[cfg(unix)]
    bridge: Option<ipc::IpcBridge>,
    #[cfg(unix)]
    socket_dir: Option<tempfile::TempDir>,
    last_capture: Option<PathBuf>,
    last_error: Option<String>,
    #[cfg(unix)]
    last_view: Option<Arc<std::sync::Mutex<Arc<SimView>>>>,
    practice: practice::Practice,
    pads: gamepad::Gamepads,
    ui_controller: ControllerInput,
    last_sent_controller: ControllerInput,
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
            seed: 0x2800_2A00_CAFE_BABE,
            build_rx: None,
            child: None,
            #[cfg(unix)]
            bridge: None,
            #[cfg(unix)]
            socket_dir: None,
            last_capture: None,
            last_error: None,
            #[cfg(unix)]
            last_view: None,
            practice: Default::default(),
            pads: Default::default(),
            ui_controller: ControllerInput::default(),
            last_sent_controller: ControllerInput::default(),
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
        self.build_rx.is_some()
    }

    pub fn running(&self) -> bool {
        self.child.is_some()
    }

    pub fn touch(&self, x: i16, y: i16) {
        #[cfg(unix)]
        if let Some(bridge) = &self.bridge {
            bridge.send(ipc::SimCommand::Touch(x, y));
        }
        #[cfg(not(unix))]
        let _ = (x, y);
    }

    pub fn effective_field_id(&self) -> &str {
        if self.use_custom_field && !self.custom_field_path.trim().is_empty() {
            self.custom_field_path.trim()
        } else {
            &self.field_id
        }
    }

    pub fn field_layout(&self) -> crate::scene::FieldLayout {
        match self.effective_field_id() {
            "empty" | "calibration_arena" => crate::scene::FieldLayout::Empty,
            "override_skills" => crate::scene::FieldLayout::Skills,
            _ => crate::scene::FieldLayout::Match,
        }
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
        #[cfg(unix)]
        if let Some(b) = &self.bridge {
            return Some(b.capture_path.as_path());
        }
        self.last_capture.as_deref()
    }

    #[cfg(unix)]
    pub fn view(&self) -> Option<Arc<SimView>> {
        self.bridge
            .as_ref()
            .map(|bridge| &bridge.view)
            .or(self.last_view.as_ref())
            .and_then(|view| view.lock().ok().map(|view| Arc::clone(&view)))
    }

    #[cfg(unix)]
    pub fn status(&self) -> Option<SimStatus> {
        let s = self.bridge.as_ref()?.status.lock().ok()?.clone();
        s.received.then_some(s)
    }

    #[cfg(unix)]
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
        #[cfg(unix)]
        if let Some(s) = self.status() {
            return (s.comp_status & 0x03) == 0;
        }
        self.mode == SimMode::Driver
    }

    pub fn stop(&mut self) {
        self.ui_controller = ControllerInput::default();
        self.last_sent_controller = ControllerInput::default();
        #[cfg(unix)]
        if let Some(bridge) = self.bridge.take() {
            self.last_capture = Some(bridge.capture_path.clone());
            self.last_view = Some(Arc::clone(&bridge.view));
            bridge.send(ipc::SimCommand::Quit);
        }
        #[cfg(unix)]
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

        // Check if child exited on its own
        if let Some(child) = self.child.as_mut() {
            if let Ok(Some(_status)) = child.try_wait() {
                self.child = None;
                #[cfg(unix)]
                if let Some(b) = &self.bridge {
                    self.last_capture = Some(b.capture_path.clone());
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
    pub fn poll_driver_input(&mut self, ctx: &eg::Context, active_sim_source: bool) {
        if !self.running() {
            return;
        }
        let gamepad = self.pads.poll();
        let active_sim_source = active_sim_source && ctx.input(|input| input.focused);
        if !self.is_driver_active() {
            self.ui_controller = ControllerInput::default();
            self.last_sent_controller = ControllerInput::default();
            return;
        }
        let kb = if active_sim_source && !ctx.wants_keyboard_input() {
            poll_keyboard_controller(ctx)
        } else {
            ControllerInput::default()
        };
        let combined = if active_sim_source {
            combine_controller(
                combine_controller(gamepad, kb),
                std::mem::take(&mut self.ui_controller),
            )
        } else {
            self.ui_controller = ControllerInput::default();
            ControllerInput::default()
        };
        if combined != self.last_sent_controller
            || self.last_controller_send.elapsed() >= CONTROLLER_SEND_INTERVAL
        {
            #[cfg(unix)]
            if let Some(bridge) = &self.bridge {
                bridge.send(ipc::SimCommand::Controller(combined));
            }
            self.last_sent_controller = combined;
            self.last_controller_send = Instant::now();
        }
    }

    fn spawn_binary(&mut self, root: &Path, binary: &Path) -> Result<(), String> {
        #[cfg(not(unix))]
        {
            let _ = (root, binary);
            return Err("Simulator IPC requires Unix sockets".into());
        }
        #[cfg(unix)]
        {
            let runs_dir = root.join("runs");
            std::fs::create_dir_all(&runs_dir)
                .map_err(|error| format!("Could not create runs folder: {error}"))?;
            let capture_path = runs_dir.join(crate::desktop_field::capture_name("sim"));
            let sock_dir = {
                let tmp = std::env::temp_dir();
                if tmp.as_os_str().len() <= 60 {
                    tmp
                } else {
                    PathBuf::from("/tmp")
                }
            };
            let socket_dir = tempfile::Builder::new()
                .prefix("ozton-sim-")
                .tempdir_in(sock_dir)
                .map_err(|error| format!("Could not create simulator socket directory: {error}"))?;
            let socket_path = socket_dir.path().join("ipc.sock");

            let bridge = ipc::IpcBridge::bind(socket_path.clone(), capture_path)?;
            let mut cmd = Command::new(binary);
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
                .env("OZTON_SIM_SOCKET", &socket_path)
                .env("OZTON_SIM_FIELD", self.effective_field_id())
                .env("OZTON_SIM_ROUTE", &self.route)
                .env("OZTON_SIM_MODE", self.mode.env_name())
                .env("OZTON_SIM_SPEED", self.speed.env_name())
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
    }

    pub fn toolbar(&mut self, ui: &mut eg::Ui, root: Option<&Path>) -> Option<PathBuf> {
        self.refresh_routes(root);
        let p = Palette::from_ui(ui);
        let mut review_capture = None;

        // 1. Field selector
        let field_label = if self.use_custom_field {
            "Custom field".to_owned()
        } else {
            field_display_name(&self.field_id).to_owned()
        };
        ui.add_enabled_ui(!self.running() && !self.building(), |ui| {
            eg::ComboBox::from_id_salt("sim_field")
                .width(120.0)
                .selected_text(field_label)
                .show_ui(ui, |ui| {
                    for &id in FieldRegistry::list_ids() {
                        let selected = !self.use_custom_field && self.field_id == id;
                        if ui
                            .selectable_label(selected, field_display_name(id))
                            .clicked()
                        {
                            self.use_custom_field = false;
                            self.field_id = id.to_owned();
                        }
                    }
                    if ui
                        .selectable_label(self.use_custom_field, "Custom JSON/YAML…")
                        .clicked()
                    {
                        self.use_custom_field = true;
                        if let Some(path) = rfd::FileDialog::new()
                            .add_filter("Field spec", &["json", "yaml", "yml"])
                            .pick_file()
                        {
                            self.custom_field_path = path.display().to_string();
                        }
                    }
                })
                .response
                .on_hover_text("Competition field or calibration arena");

            if self.use_custom_field {
                ui.add(
                    eg::TextEdit::singleline(&mut self.custom_field_path)
                        .hint_text("Path to field JSON/YAML…")
                        .desired_width(140.0),
                );
                if ui.small_button("Browse…").clicked() {
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter("Field spec", &["json", "yaml", "yml"])
                        .pick_file()
                    {
                        self.custom_field_path = path.display().to_string();
                    }
                }
            }
        });
        self.setup(ui);

        // 4. Speed selector
        let prev_speed = self.speed;
        eg::ComboBox::from_id_salt("sim_speed")
            .width(62.0)
            .selected_text(self.speed.label())
            .show_ui(ui, |ui| {
                for s in SimSpeed::ALL {
                    ui.selectable_value(&mut self.speed, s, s.label());
                }
            })
            .response
            .on_hover_text("Simulation clock rate (0.5x, 1x, 2x, 4x, or Sprint)");
        if self.speed != prev_speed {
            #[cfg(unix)]
            if let Some(bridge) = &self.bridge {
                bridge.send(ipc::SimCommand::SetSpeed(self.speed.to_protocol()));
            }
        }

        // 5. Run / Rebuild / Stop
        let can_run = root.is_some() && !self.building();
        let run_label = if self.running() {
            "Restart"
        } else {
            match self.mode {
                SimMode::Autonomous => "Run Auton",
                SimMode::Driver => "Run Driver",
                SimMode::Disabled => "Start Sim",
                SimMode::Match => "Run match",
            }
        };
        if ui
            .add_enabled_ui(can_run, |ui| theme::primary(ui, run_label))
            .inner
            .on_hover_text("Build the current firmware and launch the 3D simulation")
            .clicked()
        {
            if let Some(root) = root {
                self.start(root);
            }
        }

        if self.running() {
            if ui.button("Stop").clicked() {
                self.stop();
            }
            #[cfg(unix)]
            if let Some(bridge) = &self.bridge {
                let comp = self
                    .status()
                    .map_or(ozton_sim_core::competition::DISABLED, |s| s.comp_status);
                let is_disabled = (comp & 0x01) != 0;
                let is_auton = !is_disabled && (comp & 0x02) != 0;
                let is_driver = !is_disabled && (comp & 0x02) == 0;

                if ui
                    .selectable_label(is_disabled, "Disabled")
                    .on_hover_text("Put simulated V5 competition switch in Disabled")
                    .clicked()
                {
                    self.practice.active = None;
                    bridge.send(ipc::SimCommand::SetCompetition(
                        ozton_sim_core::competition::DISABLED,
                    ));
                }
                if ui
                    .selectable_label(is_auton, "Autonomous")
                    .on_hover_text("Switch simulated V5 competition switch to Autonomous")
                    .clicked()
                {
                    self.practice.active = None;
                    bridge.send(ipc::SimCommand::SetCompetition(
                        ozton_sim_core::competition::AUTONOMOUS,
                    ));
                }
                if ui
                    .selectable_label(is_driver, "Driver Control")
                    .on_hover_text("Switch simulated V5 competition switch to Driver Control")
                    .clicked()
                {
                    self.practice.active = None;
                    bridge.send(ipc::SimCommand::SetCompetition(
                        ozton_sim_core::competition::DRIVER,
                    ));
                }
                if ui
                    .button("Reset Pose")
                    .on_hover_text("Reset robot pose to the selected route's start pose")
                    .clicked()
                {
                    let [x, y, h] = self.start_pose();
                    bridge.send(ipc::SimCommand::ResetPose(x, y, h));
                }
                if ui
                    .button("Reset World")
                    .on_hover_text("Reset robot pose, field pieces, toggles, and score")
                    .clicked()
                {
                    bridge.send(ipc::SimCommand::ResetWorld);
                }
            }
        }

        if !self.running() {
            if let Some(path) = self
                .capture_path()
                .filter(|p| p.is_file())
                .map(Path::to_path_buf)
            {
                if ui
                    .button("Review log")
                    .on_hover_text("Open the simulated run recording to scrub the full timeline")
                    .clicked()
                {
                    review_capture = Some(path);
                }
            }
        }

        if self.building() {
            ui.spinner();
            ui.colored_label(p.yellow, "Building host sim binary…");
        } else if self.running() {
            #[cfg(unix)]
            if let Some(s) = self.status() {
                if s.colliding {
                    ui.colored_label(p.yellow, format!("CONTACT · {:.1}s", s.time_s));
                } else if (s.comp_status & 0x01) != 0 {
                    ui.colored_label(p.yellow, format!("DISABLED · {:.1}s", s.time_s));
                } else if (s.comp_status & 0x02) != 0 {
                    ui.colored_label(p.green, format!("AUTONOMOUS · {:.1}s", s.time_s));
                } else {
                    ui.colored_label(p.blue, format!("DRIVER · {:.1}s", s.time_s));
                }
            } else {
                ui.spinner();
                ui.colored_label(p.yellow, "Starting…");
            }
        }

        #[cfg(unix)]
        if let Some(v) = self.view() {
            if v.rows > 0 {
                ui.label(format!(
                    "{} records · {:.1} KiB",
                    v.rows,
                    v.bytes as f64 / 1024.0
                ));
            }
        }

        review_capture
    }

    /// Simulator-only interactive controls (error banner + Virtual V5 Controller).
    /// All telemetry, pose, joints, and scoreboard live in the unified `Replay::inspector`.
    pub fn controls_panel(&mut self, ui: &mut eg::Ui, has_session: bool) {
        let p = Palette::from_ui(ui);
        if let Some(err) = &self.last_error {
            ui.colored_label(p.red, err);
        }
        if self.running() {
            #[cfg(unix)]
            if let Some(stats) = self.status().and_then(|s| s.stats) {
                self.dashboard(ui, &stats);
            }
            self.pads.controls(ui);
            self.controller_widget(ui, p);
        } else if !has_session {
            theme::panel(ui).show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.heading("Simulation");
                ui.colored_label(
                    p.dim,
                    "Select a competition field, start pose, and mode above, then click Run to launch the 3D physics simulator.",
                );
            });
        }
    }

    fn controller_widget(&mut self, ui: &mut eg::Ui, p: Palette) {
        let driver = self.is_driver_active();
        let active_input = self.last_sent_controller;
        ui.collapsing("Virtual V5 Controller", |ui| {
            if !driver {
                ui.label(
                    eg::RichText::new("Switch to Driver Control to drive with keyboard or virtual controller.")
                        .small()
                        .color(p.dim),
                );
            }
            let mut next_ui = ControllerInput::default();
            ui.horizontal(|ui| {
                ui.vertical(|ui| {
                    ui.horizontal(|ui| {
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

                ui.add_space(8.0);

                ui.vertical(|ui| {
                    ui.horizontal(|ui| {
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

            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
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
                eg::RichText::new("Keys: WASD = L stick · Arrows = R stick · Q/E = L1/L2 · U/O or Shift/Ctrl = R1/R2 · Space/B, X, Y, Z = B/X/Y/A")
                    .small()
                    .color(p.dim),
            );
            self.ui_controller = next_ui;
        });
    }
}

fn hold_button(ui: &mut eg::Ui, label: &str, active: bool, p: Palette) -> bool {
    let text = eg::RichText::new(label).small();
    let btn = eg::Button::new(text)
        .selected(active)
        .fill(if active {
            p.accent.lerp_to_gamma(p.panel, 0.45)
        } else {
            p.raised
        })
        .sense(eg::Sense::click_and_drag());
    let resp = ui.add(btn);
    resp.is_pointer_button_down_on()
}

fn stick_pad(ui: &mut eg::Ui, title: &str, x: i8, y: i8, p: Palette) -> (i8, i8) {
    let size = eg::vec2(72.0, 72.0);
    let (rect, resp) = ui.allocate_exact_size(size, eg::Sense::click_and_drag());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 6.0, p.deep);
    painter.rect_stroke(
        rect,
        6.0,
        eg::Stroke::new(1.0_f32, p.border),
        eg::StrokeKind::Inside,
    );
    let center = rect.center();
    let radius = rect.width().min(rect.height()) * 0.42;
    painter.circle_stroke(center, radius, eg::Stroke::new(1.0_f32, p.dimmer));

    let mut out_x = 0i8;
    let mut out_y = 0i8;
    if resp.is_pointer_button_down_on() {
        if let Some(pos) = resp.interact_pointer_pos() {
            let nx = ((pos.x - center.x) / radius).clamp(-1.0, 1.0);
            let ny = ((center.y - pos.y) / radius).clamp(-1.0, 1.0);
            out_x = (nx * 127.0).round() as i8;
            out_y = (ny * 127.0).round() as i8;
        }
    }

    let knob = eg::pos2(
        center.x + (f32::from(x) / 127.0) * radius,
        center.y - (f32::from(y) / 127.0) * radius,
    );
    painter.line_segment([center, knob], eg::Stroke::new(1.5_f32, p.accent));
    painter.circle_filled(knob, 5.5, p.accent);
    ui.label(
        eg::RichText::new(format!("{title}: ({x}, {y})"))
            .small()
            .monospace(),
    );
    (out_x, out_y)
}

fn field_display_name(id: &str) -> &str {
    match id {
        "override_match" => "Override Match",
        "override_skills" => "Override Skills",
        "empty" => "Empty 12x12",
        "calibration_arena" => "Calibration Arena",
        other => other,
    }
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

fn poll_keyboard_controller(ctx: &eg::Context) -> ControllerInput {
    ctx.input(|i| {
        let axis = |pos: eg::Key, neg: eg::Key| -> i8 {
            match (i.key_down(pos), i.key_down(neg)) {
                (true, false) => 127,
                (false, true) => -127,
                _ => 0,
            }
        };

        let mut buttons = 0u16;
        if i.key_down(eg::Key::Q) {
            buttons |= btn::L1;
        }
        if i.key_down(eg::Key::E) {
            buttons |= btn::L2;
        }
        if i.key_down(eg::Key::U) || i.modifiers.shift {
            buttons |= btn::R1;
        }
        if i.key_down(eg::Key::O) || i.modifiers.ctrl {
            buttons |= btn::R2;
        }
        if i.key_down(eg::Key::Space) || i.key_down(eg::Key::B) {
            buttons |= btn::B;
        }
        if i.key_down(eg::Key::X) {
            buttons |= btn::X;
        }
        if i.key_down(eg::Key::Y) {
            buttons |= btn::Y;
        }
        if i.key_down(eg::Key::Z) {
            buttons |= btn::A;
        }

        ControllerInput {
            id: 0,
            connected: true,
            left_x: axis(eg::Key::D, eg::Key::A),
            left_y: axis(eg::Key::W, eg::Key::S),
            right_x: axis(eg::Key::ArrowRight, eg::Key::ArrowLeft),
            right_y: axis(eg::Key::ArrowUp, eg::Key::ArrowDown),
            buttons,
        }
    })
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
