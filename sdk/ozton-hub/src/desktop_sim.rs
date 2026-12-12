//! Native host autonomous physics simulator runner (`FieldSource::Sim`).

#[cfg(unix)]
mod ipc;

use std::{
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    sync::{mpsc, Arc},
    thread,
    time::{SystemTime, UNIX_EPOCH},
};

use egui_macroquad::egui as eg;

use crate::{theme, theme::Palette};

#[cfg(unix)]
pub use ipc::{SimPiece, SimTruth, SimView};

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub enum SimRoute {
    #[default]
    MatchBlueRight,
    MatchRedLeft,
    Skills,
}

impl SimRoute {
    pub fn label(self) -> &'static str {
        match self {
            Self::MatchBlueRight => "Match · Blue Right",
            Self::MatchRedLeft => "Match · Red Left",
            Self::Skills => "Skills",
        }
    }

    pub fn env_name(self) -> &'static str {
        match self {
            Self::MatchBlueRight => "blue_right",
            Self::MatchRedLeft => "red_left",
            Self::Skills => "skills",
        }
    }
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub enum SimSpeed {
    #[default]
    Realtime,
    Fast4x,
    Sprint,
}

impl SimSpeed {
    pub fn label(self) -> &'static str {
        match self {
            Self::Realtime => "1x",
            Self::Fast4x => "4x",
            Self::Sprint => "Sprint",
        }
    }

    pub fn env_name(self) -> &'static str {
        match self {
            Self::Realtime => "1",
            Self::Fast4x => "4",
            Self::Sprint => "sprint",
        }
    }

    pub fn wire_payload(self) -> Vec<u8> {
        match self {
            Self::Realtime => vec![0],
            Self::Fast4x => {
                let mut out = Vec::with_capacity(5);
                out.push(2);
                out.extend_from_slice(&4.0f32.to_le_bytes());
                out
            }
            Self::Sprint => vec![1],
        }
    }
}

pub struct Sim {
    pub route: SimRoute,
    pub speed: SimSpeed,
    pub seed: u64,
    build_rx: Option<mpsc::Receiver<Result<PathBuf, String>>>,
    built_binary: Option<PathBuf>,
    child: Option<Child>,
    #[cfg(unix)]
    bridge: Option<ipc::IpcBridge>,
    last_capture: Option<PathBuf>,
    last_error: Option<String>,
    run_counter: u64,
}

impl Default for Sim {
    fn default() -> Self {
        Self {
            route: SimRoute::MatchBlueRight,
            speed: SimSpeed::Realtime,
            seed: 0x2800_2A00_CAFE_BABE,
            build_rx: None,
            built_binary: None,
            child: None,
            #[cfg(unix)]
            bridge: None,
            last_capture: None,
            last_error: None,
            run_counter: 0,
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

    pub fn capture_path(&self) -> Option<&Path> {
        #[cfg(unix)]
        if let Some(b) = &self.bridge {
            return Some(b.capture_path.as_path());
        }
        self.last_capture.as_deref()
    }

    #[cfg(unix)]
    pub fn view(&self) -> Option<Arc<SimView>> {
        Some(self.bridge.as_ref()?.view.lock().ok()?.clone())
    }

    #[cfg(unix)]
    pub fn truth(&self) -> Option<SimTruth> {
        let t = *self.bridge.as_ref()?.truth.lock().ok()?;
        t.received.then_some(t)
    }

    #[cfg(unix)]
    pub fn trail(&self) -> Vec<[f32; 3]> {
        self.bridge
            .as_ref()
            .and_then(|b| b.trail.lock().ok().map(|v| v.clone()))
            .unwrap_or_default()
    }

    #[cfg(unix)]
    pub fn pieces(&self) -> Option<Vec<SimPiece>> {
        let v = self.bridge.as_ref()?.pieces.lock().ok()?.clone();
        (!v.is_empty()).then_some(v)
    }

    pub fn stop(&mut self) {
        #[cfg(unix)]
        if let Some(bridge) = self.bridge.take() {
            self.last_capture = Some(bridge.capture_path.clone());
            bridge.send(ipc::SimCommand::Quit);
        }
        if let Some(mut child) = self.child.take() {
            let _ = child.kill();
            let _ = child.wait();
        }
    }

    pub fn start_or_build(&mut self, root: &Path, force_rebuild: bool) {
        self.last_error = None;
        self.stop();
        if !force_rebuild {
            if let Some(bin) = self.built_binary.clone().filter(|p| p.is_file()) {
                if let Err(err) = self.spawn_binary(root, &bin) {
                    self.last_error = Some(err);
                }
                return;
            }
        }
        let project_root = root.to_path_buf();
        let (tx, rx) = mpsc::channel();
        self.build_rx = Some(rx);
        thread::spawn(move || {
            let res = build_host_binary(&project_root);
            let _ = tx.send(res);
        });
    }

    pub fn poll(&mut self, root: Option<&Path>) -> Option<Result<&'static str, String>> {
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
                    self.built_binary = Some(bin.clone());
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

    fn spawn_binary(&mut self, root: &Path, binary: &Path) -> Result<(), String> {
        #[cfg(not(unix))]
        {
            let _ = (root, binary);
            return Err("Simulator IPC requires Unix sockets".into());
        }
        #[cfg(unix)]
        {
            self.run_counter += 1;
            let stamp = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap_or_default()
                .as_millis();
            let runs_dir = root.join("runs");
            let _ = std::fs::create_dir_all(&runs_dir);
            let capture_path = runs_dir.join(format!("sim-{stamp}.log"));
            let socket_path = std::env::temp_dir().join(format!(
                "ozton-sim-{}-{}.sock",
                std::process::id(),
                self.run_counter
            ));

            let bridge = ipc::IpcBridge::bind(socket_path.clone(), capture_path)?;
            let child = Command::new(binary)
                .current_dir(root)
                .env("OZTON_SIM_SOCKET", &socket_path)
                .env("OZTON_SIM_ROUTE", self.route.env_name())
                .env("OZTON_SIM_SPEED", self.speed.env_name())
                .env("OZTON_SIM_SEED", self.seed.to_string())
                .stdin(Stdio::null())
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .spawn()
                .map_err(|e| format!("Could not start simulated robot binary: {e}"))?;

            self.bridge = Some(bridge);
            self.child = Some(child);
            Ok(())
        }
    }

    pub fn toolbar(&mut self, ui: &mut eg::Ui, root: Option<&Path>) -> Option<PathBuf> {
        let p = Palette::from_ui(ui);
        let mut review_capture = None;

        eg::ComboBox::from_id_salt("sim_route")
            .selected_text(self.route.label())
            .show_ui(ui, |ui| {
                for r in [
                    SimRoute::MatchBlueRight,
                    SimRoute::MatchRedLeft,
                    SimRoute::Skills,
                ] {
                    ui.selectable_value(&mut self.route, r, r.label());
                }
            });

        let prev_speed = self.speed;
        eg::ComboBox::from_id_salt("sim_speed")
            .width(64.0)
            .selected_text(self.speed.label())
            .show_ui(ui, |ui| {
                for s in [SimSpeed::Realtime, SimSpeed::Fast4x, SimSpeed::Sprint] {
                    ui.selectable_value(&mut self.speed, s, s.label());
                }
            })
            .response
            .on_hover_text("Simulation clock rate (1x realtime, 4x fast, or Sprint as fast as CPU allows)");
        if self.speed != prev_speed {
            #[cfg(unix)]
            if let Some(bridge) = &self.bridge {
                bridge.send(ipc::SimCommand::SetSpeed(self.speed));
            }
        }

        let can_run = root.is_some() && !self.building();
        if ui
            .add_enabled_ui(can_run, |ui| {
                theme::primary(ui, if self.running() { "Restart Auton" } else { "Run Auton" })
            })
            .inner
            .on_hover_text("Compile (if needed) and execute the real autonomous route in physics sim")
            .clicked()
        {
            if let Some(root) = root {
                self.start_or_build(root, false);
            }
        }

        if ui
            .add_enabled(can_run, eg::Button::new("Rebuild"))
            .on_hover_text("Recompile the robot code for host physics simulation and run")
            .clicked()
        {
            if let Some(root) = root {
                self.start_or_build(root, true);
            }
        }

        if self.running() {
            if ui.button("Stop").clicked() {
                self.stop();
            }
            #[cfg(unix)]
            if let Some(bridge) = &self.bridge {
                let comp = self.truth().map_or(0x0d, |t| t.comp_status);
                let is_disabled = (comp & 0x01) != 0;
                if ui
                    .button(if is_disabled { "Enable Auton" } else { "Disable" })
                    .clicked()
                {
                    let next = if is_disabled { 0x0e } else { 0x0d };
                    bridge.send(ipc::SimCommand::SetCompetition(next));
                }
            }
        }

        if !self.running() {
            if let Some(path) = self.capture_path().filter(|p| p.is_file()).map(Path::to_path_buf) {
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
            if let Some(t) = self.truth() {
                if t.colliding {
                    ui.colored_label(p.yellow, format!("CONTACT · {:.1}s", t.time_s));
                } else if (t.comp_status & 0x02) != 0 && (t.comp_status & 0x01) == 0 {
                    ui.colored_label(p.green, format!("AUTONOMOUS · {:.1}s", t.time_s));
                } else {
                    ui.colored_label(p.yellow, format!("DISABLED · {:.1}s", t.time_s));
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

    pub fn inspector(&self, ui: &mut eg::Ui, estimated: Option<(f32, f32, f32)>) {
        let p = Palette::from_ui(ui);
        theme::panel(ui).show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.heading("Physics Simulator");
            if let Some(err) = &self.last_error {
                ui.colored_label(p.red, err);
            }
            #[cfg(unix)]
            if let Some(t) = self.truth() {
                let status = if t.colliding {
                    ("Physical Contact (Wall / Goal)", p.yellow)
                } else if (t.comp_status & 0x02) != 0 && (t.comp_status & 0x01) == 0 {
                    ("Running Autonomous", p.green)
                } else {
                    ("Disabled (Calibrating / Ready)", p.yellow)
                };
                ui.colored_label(status.1, status.0);
                ui.separator();

                let err_pos_mm = estimated.map(|(ex, ey, _)| {
                    ((ex - t.x_m).hypot(ey - t.y_m) * 1000.0) as f64
                });
                let err_h_deg = estimated.map(|(_, _, eh)| {
                    let mut d = (eh - t.heading_rad).to_degrees();
                    while d > 180.0 {
                        d -= 360.0;
                    }
                    while d < -180.0 {
                        d += 360.0;
                    }
                    d
                });

                eg::Grid::new("sim_truth_grid")
                    .spacing([14.0, 6.0])
                    .show(ui, |ui| {
                        ui.label("True Pose");
                        ui.monospace(format!(
                            "({:.3}, {:.3}) m · {:.1}°",
                            t.x_m,
                            t.y_m,
                            t.heading_rad.to_degrees()
                        ));
                        ui.end_row();

                        ui.label("Loc Error");
                        ui.monospace(match (err_pos_mm, err_h_deg) {
                            (Some(mm), Some(deg)) => format!("{mm:.1} mm · {deg:+.2}°"),
                            _ => "—".into(),
                        });
                        ui.end_row();

                        ui.label("Velocity");
                        ui.monospace(format!(
                            "fwd {:.2} · lat {:.2} m/s · {:.1}°/s",
                            t.v_fwd_mps,
                            t.v_right_mps,
                            t.omega_radps.to_degrees()
                        ));
                        ui.end_row();

                        ui.label("Wheel Slip");
                        let slipping = t.slip_left_mps.abs() > 0.08 || t.slip_right_mps.abs() > 0.08;
                        let slip_text = format!(
                            "L {:+.2} · R {:+.2} m/s",
                            t.slip_left_mps, t.slip_right_mps
                        );
                        if slipping {
                            ui.colored_label(p.yellow, eg::RichText::new(slip_text).monospace());
                        } else {
                            ui.monospace(slip_text);
                        }
                        ui.end_row();

                        ui.label("Mechanisms");
                        ui.monospace(format!(
                            "Lift {:.0}° · Pivot {:.0}°",
                            t.lift_deg, t.pivot_deg
                        ));
                        ui.end_row();

                        if let Some(pieces) = self.pieces() {
                            let active = pieces.iter().filter(|p| p.active).count();
                            let moved = pieces.iter().filter(|p| p.active && p.moved).count();
                            ui.label("Field Pieces");
                            ui.monospace(format!("{moved} moved / {active} active"));
                            ui.end_row();
                        }
                    });
            } else {
                ui.colored_label(
                    p.dim,
                    "Click Run Auton to execute Override's real autonomous route inside the 14 lb rigid-body physics world (walls, goals, movable pins/cups, slip, and exact range raycasts).",
                );
            }
        });
    }
}

fn find_sim_sdk_dir() -> Result<PathBuf, String> {
    // 1. Compile-time path relative to ozton-hub's CARGO_MANIFEST_DIR (`sdk/ozton-hub` -> `sdk/ozton-sim`)
    let manifest_sibling = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .map(|sdk| sdk.join("ozton-sim"));
    if let Some(dir) = manifest_sibling.filter(|p| p.join("Cargo.toml").is_file()) {
        return Ok(dir);
    }
    // 2. Env var override
    if let Ok(env_dir) = std::env::var("OZTON_SIM_SDK_PATH") {
        let p = PathBuf::from(env_dir);
        if p.join("Cargo.toml").is_file() {
            return Ok(p);
        }
    }
    Err("Could not locate sdk/ozton-sim crate".into())
}

fn host_target_triple() -> &'static str {
    #[cfg(all(target_os = "linux", target_arch = "x86_64"))]
    {
        "x86_64-unknown-linux-gnu"
    }
    #[cfg(all(target_os = "linux", target_arch = "aarch64"))]
    {
        "aarch64-unknown-linux-gnu"
    }
    #[cfg(all(target_os = "macos", target_arch = "aarch64"))]
    {
        "aarch64-apple-darwin"
    }
    #[cfg(all(target_os = "macos", target_arch = "x86_64"))]
    {
        "x86_64-apple-darwin"
    }
    #[cfg(not(any(
        all(target_os = "linux", target_arch = "x86_64"),
        all(target_os = "linux", target_arch = "aarch64"),
        all(target_os = "macos", target_arch = "aarch64"),
        all(target_os = "macos", target_arch = "x86_64"),
    )))]
    {
        "x86_64-unknown-linux-gnu"
    }
}

fn build_host_binary(project_root: &Path) -> Result<PathBuf, String> {
    let sim_sdk = find_sim_sdk_dir()?;
    let target = host_target_triple();
    let target_dir = project_root.join(".ozton").join("sim-target");

    // Preserve Cargo.lock so patching vex-sdk-mock for sim never dirties the robot repo
    let lock_path = project_root.join("Cargo.lock");
    let saved_lock = std::fs::read(&lock_path).ok();

    let patch_arg = format!(
        "patch.crates-io.vex-sdk-mock.path=\"{}\"",
        sim_sdk.display()
    );
    let mut cmd = if std::env::var_os("IN_NIX_SHELL").is_some()
        && Command::new("cargo")
            .arg("--version")
            .output()
            .is_ok_and(|o| {
                o.status.success() && String::from_utf8_lossy(&o.stdout).contains("nightly")
            })
    {
        Command::new("cargo")
    } else if project_root.join("flake.nix").is_file()
        && Command::new("nix")
            .arg("--version")
            .output()
            .is_ok_and(|o| o.status.success())
    {
        let mut c = Command::new("nix");
        c.args(["develop", ".", "-c", "cargo"]);
        c
    } else {
        Command::new("cargo")
    };
    let output = cmd
        .current_dir(project_root)
        .args([
            "build",
            "--target",
            target,
            "--features",
            "logging",
            "--target-dir",
        ])
        .arg(&target_dir)
        .arg("--config")
        .arg(&patch_arg)
        .arg("--config")
        .arg("profile.dev.opt-level=2")
        .output();

    if let Some(bytes) = saved_lock {
        let _ = std::fs::write(&lock_path, bytes);
    }

    let output = output.map_err(|e| format!("Failed to invoke cargo: {e}"))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let tail: Vec<&str> = stderr.lines().rev().take(12).collect();
        let snippet = tail.into_iter().rev().collect::<Vec<_>>().join("\n");
        return Err(format!("Sim build failed:\n{snippet}"));
    }

    // Read package name from Cargo.toml to find binary path
    let cargo_toml = std::fs::read_to_string(project_root.join("Cargo.toml"))
        .map_err(|e| format!("Could not read Cargo.toml: {e}"))?;
    let bin_name = cargo_toml
        .lines()
        .find_map(|line| {
            let trimmed = line.trim();
            trimmed
                .strip_prefix("name")?
                .trim()
                .strip_prefix('=')?
                .trim()
                .trim_matches('"')
                .to_string()
                .into()
        })
        .unwrap_or_else(|| "override".into());

    let bin_path = target_dir.join(target).join("debug").join(&bin_name);
    if !bin_path.is_file() {
        return Err(format!("Built sim binary not found at {}", bin_path.display()));
    }
    Ok(bin_path)
}
