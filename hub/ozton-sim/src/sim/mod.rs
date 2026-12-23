//! Global physics simulator world driving the mock VEX V5 SDK.

pub mod clock;
pub mod ipc;
pub mod stats;
#[cfg(test)]
mod tests;

use std::{
    collections::{BTreeMap, VecDeque},
    path::Path,
    sync::{Mutex, OnceLock},
};

use ipc::IpcClient;
use ozton_sim_core::{
    PhysicsWorld,
    competition::{self, RunMode},
    field::Alliance,
    protocol::{
        COMP_AUTONOMOUS, COMP_CONNECTED, COMP_DISABLED, COMP_SYSTEM_FIELD, ControllerInput,
        HubCommand,
    },
    spec::{PhysicsParams, SensorKind, SimRobotSpec, StartPoseSpec},
};
use vex_sdk::{V5_DeviceT, V5_DeviceType, V5_TouchEvent, V5_TouchStatus, V5MotorEncoderUnits};

const FIXED_DT_S: f64 = 0.001; // 1000 Hz physics substep
pub const INTERNAL_ADI_PORT: usize = 22;

#[derive(Clone, Copy)]
struct PendingTouch {
    at_ms: f64,
    x: i16,
    y: i16,
}

#[derive(Clone, Copy, Debug)]
struct ControllerKeyframe {
    at_s: f64,
    input: ControllerInput,
}

#[derive(Clone, Copy, Debug)]
pub struct OpticalConfig {
    pub mode: u32,
    pub integration_time_ms: f64,
    pub proximity_threshold: i32,
    pub gesture_enabled: bool,
}

impl Default for OpticalConfig {
    fn default() -> Self {
        Self {
            mode: 0,
            integration_time_ms: 103.0,
            proximity_threshold: 0,
            gesture_enabled: false,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct GpsConfig {
    pub origin_x: f64,
    pub origin_y: f64,
    pub rotation_offset_deg: f64,
    pub mode: u32,
}

pub struct SimWorld {
    started_ns: u64,
    pub physics: PhysicsWorld,
    pub start_pose: (f64, f64, f64),
    pub motor_units: [V5MotorEncoderUnits; 21],
    pub controllers: [ControllerInput; 2],
    pub controller_lines: [[String; 3]; 2],
    pub optical_cfg: BTreeMap<u8, OpticalConfig>,
    pub gps_cfg: BTreeMap<u8, GpsConfig>,
    pub pneumatic_pwm: u8,
    pub pneumatic_compressor: bool,
    pub comp_status: u32,
    pub ipc: IpcClient,
    auto_start: Option<(f64, RunMode)>,
    max_duration_s: Option<f64>,
    verbose: bool,
    last_truth_ms: f64,
    last_score_ms: f64,
    last_stats_ms: f64,
    last_display_ms: f64,
    last_verbose_ms: f64,
    profiler: stats::ResourceProfiler,
    touch_queue: VecDeque<PendingTouch>,
    controller_script: VecDeque<ControllerKeyframe>,
    pub touch_status: V5_TouchStatus,
    touch_release_ms: Option<f64>,
}

static WORLD: OnceLock<Mutex<SimWorld>> = OnceLock::new();

pub fn world() -> &'static Mutex<SimWorld> {
    WORLD.get_or_init(|| Mutex::new(SimWorld::new()))
}

pub fn handle_from_index(index: u32) -> V5_DeviceT {
    ((index as usize) + 1) as V5_DeviceT
}

pub fn port_from_handle(device: V5_DeviceT) -> Option<usize> {
    let raw = device as usize;
    if (1..=21).contains(&raw) {
        Some(raw)
    } else {
        None
    }
}

/// Map a 1-based Smart Port (`1..=21`, or `22` for Brain built-in ADI) to its `V5_DeviceType`.
pub fn port_device_type_for_spec(robot: &SimRobotSpec, port_1based: usize) -> V5_DeviceType {
    if port_1based == INTERNAL_ADI_PORT {
        return V5_DeviceType::kDeviceTypeAdiSensor;
    }
    let Ok(port_u8) = u8::try_from(port_1based) else {
        return V5_DeviceType::kDeviceTypeNoSensor;
    };
    if !(1..=21).contains(&port_u8) {
        return V5_DeviceType::kDeviceTypeNoSensor;
    }
    if robot.motors.iter().any(|m| m.port == port_u8) {
        return V5_DeviceType::kDeviceTypeMotorSensor;
    }
    for s in &robot.sensors {
        if s.port == port_u8 {
            return match s.kind {
                SensorKind::Radio => V5_DeviceType::kDeviceTypeRadioSensor,
                SensorKind::Imu => V5_DeviceType::kDeviceTypeImuSensor,
                SensorKind::Distance => V5_DeviceType::kDeviceTypeDistanceSensor,
                SensorKind::Rotation { .. } => V5_DeviceType::kDeviceTypeAbsEncSensor,
            };
        }
    }
    V5_DeviceType::kDeviceTypeNoSensor
}

fn resolve_start_pose<'a>(
    robot: &'a SimRobotSpec,
    route: &str,
) -> ((f64, f64, f64), Option<&'a StartPoseSpec>) {
    let spec = robot
        .start_poses
        .get(route)
        .or_else(|| robot.start_poses.get("blue_right"))
        .or_else(|| robot.start_poses.get("default"))
        .or_else(|| robot.start_poses.values().next());
    let base = spec
        .map(|s| (s.x_m, s.y_m, s.heading_rad))
        .unwrap_or((0.0, 0.0, 0.0));
    (base, spec)
}

fn parse_pose_jitter(raw: &str) -> (f64, f64, f64) {
    let mut parts = raw.split(',').map(|s| s.trim().parse::<f64>().ok());
    let dx = parts
        .next()
        .flatten()
        .filter(|v| v.is_finite())
        .unwrap_or(0.0);
    let dy = parts
        .next()
        .flatten()
        .filter(|v| v.is_finite())
        .unwrap_or(0.0);
    let dh = parts
        .next()
        .flatten()
        .filter(|v| v.is_finite())
        .unwrap_or(0.0);
    (dx, dy, dh)
}

fn load_controller_script(path: &Path) -> VecDeque<ControllerKeyframe> {
    let Ok(bytes) = std::fs::read(path) else {
        return VecDeque::new();
    };
    let Ok(val) = serde_json::from_slice::<serde_json::Value>(&bytes) else {
        return VecDeque::new();
    };
    let Some(arr) = val.as_array() else {
        return VecDeque::new();
    };
    let mut frames = Vec::with_capacity(arr.len());
    for item in arr {
        let Some(at_s) = item.get("at_s").and_then(|v| v.as_f64()) else {
            continue;
        };
        let Some(input_val) = item.get("input") else {
            continue;
        };
        let Ok(input) = serde_json::from_value::<ControllerInput>(input_val.clone()) else {
            continue;
        };
        if at_s.is_finite() {
            frames.push(ControllerKeyframe { at_s, input });
        }
    }
    frames.sort_by(|a, b| a.at_s.total_cmp(&b.at_s));
    frames.into()
}

fn resolve_auto_start() -> Option<(f64, RunMode)> {
    let mode =
        RunMode::resolve(|key| std::env::var(key).ok()).expect("invalid OZTON_SIM_TIMING JSON");
    match mode {
        RunMode::Disabled => None,
        RunMode::Match(_) => Some((0.0, mode)),
        RunMode::Driver | RunMode::Autonomous => Some((360.0, mode)),
    }
}

impl SimWorld {
    fn new() -> Self {
        clock::init();
        let started_ns = clock::now_ns();

        let cwd = std::env::current_dir().unwrap_or_default();
        let robot = SimRobotSpec::discover(&cwd).unwrap_or_else(|e| {
            panic!("[ozton-sim] failed to load CAD robot spec: {e}");
        });

        let route = std::env::var("OZTON_SIM_ROUTE").unwrap_or_else(|_| "blue_right".to_string());
        let (mut start_pose, pose_spec) = resolve_start_pose(&robot, &route);
        if let Ok(custom_raw) = std::env::var("OZTON_SIM_START_POSE")
            && !custom_raw.trim().is_empty()
        {
            let mut parts = custom_raw.split(',').map(|s| s.trim().parse::<f64>().ok());
            if let (Some(Some(x)), Some(Some(y)), Some(Some(h))) =
                (parts.next(), parts.next(), parts.next())
                && x.is_finite()
                && y.is_finite()
                && h.is_finite()
            {
                start_pose = (x, y, h);
            }
        }
        if let Ok(jitter_raw) = std::env::var("OZTON_SIM_POSE_JITTER") {
            let (dx, dy, dh) = parse_pose_jitter(&jitter_raw);
            start_pose.0 += dx;
            start_pose.1 += dy;
            start_pose.2 += dh;
        }

        let mut touch_queue = VecDeque::new();
        if let Some(sp) = pose_spec {
            for &(at_ms, x, y) in &sp.startup_touches {
                touch_queue.push_back(PendingTouch { at_ms, x, y });
            }
        }

        let field_id = std::env::var("OZTON_SIM_FIELD")
            .ok()
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty())
            .or_else(|| pose_spec.and_then(|sp| sp.field_id.clone()))
            .unwrap_or_else(|| {
                if route == "skills" {
                    "override_skills".to_string()
                } else {
                    "override_match".to_string()
                }
            });

        let seed = std::env::var("OZTON_SIM_SEED")
            .ok()
            .and_then(|s| s.trim().parse::<u64>().ok())
            .unwrap_or(1);

        let mut physics = PhysicsWorld::new(robot.clone(), &field_id, start_pose, seed)
            .unwrap_or_else(|e| {
                eprintln!("[ozton-sim] warning: failed to resolve field '{field_id}' ({e}); falling back to empty field");
                PhysicsWorld::new(robot, "empty", start_pose, seed)
                    .expect("empty field always resolves")
            });

        if route.to_ascii_lowercase().contains("red") {
            physics.alliance = Alliance::Red;
        } else {
            physics.alliance = Alliance::Blue;
        }

        if let Ok(params_path) = std::env::var("OZTON_SIM_PARAMS_FILE")
            && !params_path.trim().is_empty()
            && let Ok(text) = std::fs::read_to_string(params_path.trim())
            && let Ok(params) = serde_json::from_str::<PhysicsParams>(&text)
        {
            physics.set_physics_params(params);
        }

        // Apply individual physical-limitation overrides from env (e.g., fast headless auton runs).
        let env_flag = |key: &str| {
            std::env::var(key).is_ok_and(|v| v != "0" && !v.eq_ignore_ascii_case("false"))
        };
        let mut fidelity = physics.robot.physics.fidelity;
        if env_flag("OZTON_SIM_NO_THERMAL") {
            fidelity.thermal_simulation = false;
        }
        if env_flag("OZTON_SIM_NO_BATTERY_SAG") {
            fidelity.battery_simulation = false;
        }
        if env_flag("OZTON_SIM_NO_WHEEL_SLIP") {
            fidelity.wheel_slip = false;
        }
        if env_flag("OZTON_SIM_NO_SENSOR_NOISE") {
            fidelity.sensor_noise = false;
        }
        if env_flag("OZTON_SIM_NO_CURRENT_LIMIT") {
            fidelity.motor_current_limit = false;
        }
        if env_flag("OZTON_SIM_NO_DRAG") {
            fidelity.drag_and_stiction = false;
        }
        if let Ok(raw) = std::env::var("OZTON_SIM_FIDELITY") {
            fidelity = serde_json::from_str(&raw).expect("invalid OZTON_SIM_FIDELITY JSON");
        }
        if fidelity != physics.robot.physics.fidelity {
            physics.set_fidelity(fidelity);
        }

        let controller_script = std::env::var("OZTON_SIM_CONTROLLER_SCRIPT")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .map(|p| load_controller_script(Path::new(p.trim())))
            .unwrap_or_default();

        let max_duration_s = std::env::var("OZTON_SIM_DURATION_S")
            .ok()
            .and_then(|s| s.parse::<f64>().ok());
        let verbose = std::env::var("OZTON_SIM_VERBOSE").is_ok();
        let auto_start = resolve_auto_start();
        let ipc = IpcClient::connect_from_env();

        Self {
            started_ns,
            physics,
            start_pose,
            motor_units: [V5MotorEncoderUnits::kMotorEncoderCounts; 21],
            controllers: [
                ControllerInput {
                    id: 0,
                    connected: true,
                    ..ControllerInput::default()
                },
                ControllerInput {
                    id: 1,
                    connected: false,
                    ..ControllerInput::default()
                },
            ],
            controller_lines: Default::default(),
            optical_cfg: BTreeMap::new(),
            gps_cfg: BTreeMap::new(),
            pneumatic_pwm: 100,
            pneumatic_compressor: true,
            // Start in Disabled | Connected | FieldControl so IMU calibrates & menu selects route
            comp_status: COMP_DISABLED | COMP_CONNECTED | COMP_SYSTEM_FIELD,
            ipc,
            auto_start,
            max_duration_s,
            verbose,
            last_truth_ms: -100.0,
            last_score_ms: -250.0,
            last_stats_ms: -250.0,
            last_display_ms: -100.0,
            last_verbose_ms: -1000.0,
            profiler: stats::ResourceProfiler::new(stats::real_wall_ns()),
            touch_queue,
            controller_script,
            touch_status: V5_TouchStatus {
                lastEvent: V5_TouchEvent::kTouchEventRelease,
                lastXpos: 0,
                lastYpos: 0,
                pressCount: 0,
                releaseCount: 0,
            },
            touch_release_ms: None,
        }
    }

    pub fn port_device_type(&self, port_1based: usize) -> V5_DeviceType {
        port_device_type_for_spec(&self.physics.robot, port_1based)
    }

    pub fn elapsed_us(&self) -> u64 {
        clock::now_ns().saturating_sub(self.started_ns) / 1_000
    }

    pub fn elapsed_ms(&self) -> u32 {
        (clock::now_ns().saturating_sub(self.started_ns) / 1_000_000) as u32
    }

    fn apply_controller_keyframes(&mut self) {
        let now_s = self.physics.sim_time_s;
        while let Some(front) = self.controller_script.front() {
            if now_s + 1e-9 >= front.at_s {
                let kf = self.controller_script.pop_front().expect("checked front");
                let idx = usize::from(kf.input.id.min(1));
                self.controllers[idx] = kf.input;
            } else {
                break;
            }
        }
    }

    fn update_competition(&mut self) {
        let Some((at_ms, target)) = self.auto_start else {
            return;
        };
        let now_ms = (self.physics.sim_time_s * 1000.0).round();
        if now_ms < at_ms {
            return;
        }
        self.comp_status = match target {
            RunMode::Match(timing) => timing.phase(now_ms as u64).0,
            RunMode::Autonomous => competition::AUTONOMOUS,
            RunMode::Driver => competition::DRIVER,
            RunMode::Disabled => competition::DISABLED,
        };
        if !matches!(target, RunMode::Match(_)) {
            self.auto_start = None;
        }
    }

    fn step_physics(&mut self) {
        self.update_competition();
        self.apply_controller_keyframes();
        let disabled = self.comp_status & COMP_DISABLED != 0;
        let t0 = stats::real_wall_ns();
        self.physics.step(FIXED_DT_S, disabled);
        self.profiler
            .record_step_duration_ns(stats::real_wall_ns().saturating_sub(t0));
    }

    /// Advance physics up to current simulation clock in fixed 1 ms substeps.
    /// In `sprint` mode, advances virtual time and physics by 1 ms per call as fast as CPU goes.
    pub fn step_to_now(&mut self) {
        if clock::is_sprint() {
            clock::advance_virtual_ns(1_000_000);
            self.step_physics();
        } else {
            let target_s = clock::now_ns().saturating_sub(self.started_ns) as f64 * 1e-9;
            let mut steps = 0;
            while self.physics.sim_time_s + FIXED_DT_S <= target_s && steps < 2000 {
                self.step_physics();
                steps += 1;
            }
            // Prevent runaway catch-up if host paused
            if target_s - self.physics.sim_time_s > 0.25 {
                self.physics.sim_time_s = target_s;
            }
        }

        let now_ms = self.physics.sim_time_s * 1000.0;

        self.update_competition();

        // Virtual touch tap delivery
        if let Some(release_at) = self.touch_release_ms
            && now_ms >= release_at
        {
            self.touch_release_ms = None;
            self.touch_status.lastEvent = V5_TouchEvent::kTouchEventRelease;
            self.touch_status.releaseCount += 1;
        }
        if self.touch_release_ms.is_none()
            && let Some(front) = self.touch_queue.front().copied()
            && now_ms >= front.at_ms
        {
            self.touch_queue.pop_front();
            self.touch_status.lastXpos = front.x;
            self.touch_status.lastYpos = front.y;
            self.touch_status.lastEvent = V5_TouchEvent::kTouchEventPress;
            self.touch_status.pressCount += 1;
            self.touch_release_ms = Some(now_ms + 35.0);
        }

        // Handle incoming Hub IPC commands
        let cmds = self.ipc.poll_commands();
        for cmd in cmds {
            match cmd {
                HubCommand::SetCompetition(flags) => {
                    self.auto_start = None;
                    if flags & (COMP_DISABLED | COMP_AUTONOMOUS) != 0 {
                        self.controllers[0] = ControllerInput::default();
                    }
                    self.comp_status = flags;
                }
                HubCommand::Touch(x, y) => {
                    self.touch_queue.push_back(PendingTouch {
                        at_ms: now_ms,
                        x,
                        y,
                    });
                }
                HubCommand::ResetPose(x, y, h) => {
                    self.start_pose = (x, y, h);
                    self.physics.reset_pose(x, y, h);
                }
                HubCommand::SetSpeed(speed) => {
                    clock::set_speed_mode(speed);
                }
                HubCommand::Controller(input) => {
                    let idx = usize::from(input.id.min(1));
                    self.controllers[idx] = input;
                }
                HubCommand::LoadParams(params) => {
                    self.physics.set_physics_params(*params);
                }
                HubCommand::SetFidelity(fidelity) => {
                    self.physics.set_fidelity(fidelity);
                }
                HubCommand::RechargeBattery => {
                    self.physics.recharge_battery();
                    self.last_stats_ms = now_ms - 250.0;
                }
                HubCommand::CoolMotors => {
                    self.physics.cool_motors();
                    self.last_stats_ms = now_ms - 250.0;
                }
                HubCommand::ResetWorld => {
                    // The running firmware and IPC clocks stay monotonic across a
                    // field reset. Avoid replaying elapsed physics in realtime mode.
                    let elapsed = self.physics.sim_time_s;
                    self.physics.reset_world(self.start_pose);
                    self.physics.sim_time_s = elapsed;
                    self.last_truth_ms = now_ms - 16.0;
                    self.last_score_ms = now_ms - 200.0;
                    self.last_stats_ms = now_ms - 250.0;
                }
                HubCommand::Quit => {
                    self.ipc.flush_serial();
                    std::process::exit(0);
                }
            }
        }

        // Emit 60 Hz truth pose, pieces, and joints over IPC
        let finished = self
            .max_duration_s
            .is_some_and(|limit| self.physics.sim_time_s + 1e-9 >= limit);
        if finished || now_ms - self.last_truth_ms >= 16.0 {
            self.last_truth_ms = now_ms;
            let time_us = self.elapsed_us();
            let snap = self.physics.truth_snapshot(time_us, self.comp_status);
            self.ipc.send_truth(snap);
            self.ipc.send_bodies(&self.physics);
            let pieces = self.physics.wire_pieces();
            self.ipc.send_pieces(&pieces);
            let joints = self.physics.wire_joints();
            self.ipc.send_joints(&joints);
        }

        // Emit 5 Hz score breakdown over IPC
        if finished || now_ms - self.last_score_ms >= 200.0 {
            self.last_score_ms = now_ms;
            let auton_phase = (self.comp_status & COMP_AUTONOMOUS) != 0;
            let score = self.physics.evaluate_score(auton_phase);
            self.ipc.send_score(&score);
        }

        // Emit 5 Hz live hardware & profiling stats (CPU, RAM, battery, motor temps/throttling)
        if finished || now_ms - self.last_stats_ms >= 200.0 {
            self.last_stats_ms = now_ms;
            let time_us = self.elapsed_us();
            let hw = self
                .profiler
                .sample(stats::real_wall_ns(), time_us, &self.physics);
            self.ipc.send_stats(&hw);
        }

        // Emit up to 30 Hz V5 Brain screen framebuffer updates when dirty (simulator-only IPC).
        if self.ipc.streams_display()
            && (finished || now_ms - self.last_display_ms >= 33.0)
            && let Some(frame) = crate::display::take_dirty_frame(
                self.elapsed_us(),
                self.physics.battery.capacity_pct(),
            )
        {
            self.last_display_ms = now_ms;
            self.ipc.send_display(&frame);
        }

        if self.verbose && now_ms - self.last_verbose_ms >= 500.0 {
            self.last_verbose_ms = now_ms;
            let c = &self.physics.chassis;
            let moved_pieces = self.physics.pieces.iter().filter(|p| p.moved).count();
            eprintln!(
                "[ozton-sim t={:.2}s mode=0x{:x}] pos=({:.3}, {:.3})m h={:.1}deg v_fwd={:.2}m/s omega={:.1}deg/s slip=({:.2},{:.2}) col={} moved_pieces={}",
                self.physics.sim_time_s,
                self.comp_status,
                c.x_m,
                c.y_m,
                c.heading_rad.to_degrees(),
                c.v_fwd_mps,
                c.omega_radps.to_degrees(),
                c.slip_left_mps,
                c.slip_right_mps,
                c.colliding,
                moved_pieces,
            );
        }

        if finished {
            self.ipc.flush_serial();
            std::process::exit(0);
        }
    }
}
