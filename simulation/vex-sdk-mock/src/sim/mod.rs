//! Global physics simulator world driving the mock VEX V5 SDK.

pub mod clock;
pub mod ipc;
pub mod stats;

mod behavior {
    use std::path::Path;

    use ozton_simulator::{
        ControllerInput, PhysicsWorld,
        behavior::{Library, Runner, Trace},
    };

    pub(super) struct Session {
        route: String,
        seed: u64,
        runner: Runner,
        trace: Option<Trace>,
        partner: Option<ControllerInput>,
    }
    impl Session {
        pub fn load(root: &Path, route: &str, seed: u64) -> Option<Self> {
            let settings = super::launch::settings();
            let draft = settings.get(Library::LAUNCH_SETTING);
            let doc = match draft {
                Some(json) => serde_json::from_str(json).expect("invalid Hub behavior draft"),
                None => Library::load(root).expect("invalid behavior graph"),
            };
            if draft.is_none() && doc.assigned(route).is_empty() {
                return None;
            }
            let runner = Runner::new(&doc, route, seed).expect("validated behaviors");
            let trace = super::launch::settings()
                .get(Trace::ENV)
                .map(|path| Trace::create(Path::new(path)).expect("create behavior trace"));
            Some(Self {
                route: route.to_owned(),
                seed,
                runner,
                trace,
                partner: None,
            })
        }
        pub fn replace(
            &mut self,
            doc: &Library,
            time_s: f64,
        ) -> Result<(), ozton_simulator::SimulationError> {
            let next = Runner::new(doc, &self.route, self.seed)?;
            self.runner.replace(next, time_s);
            Ok(())
        }
        pub fn owns_partner(&self) -> bool {
            self.partner.is_some()
        }
        pub fn reset(&mut self, time: f64, inputs: &mut [ControllerInput; 2]) {
            if self.partner.take().is_some() {
                inputs[1] = ControllerInput::idle(1)
            }
            self.runner.reset(time);
        }
        pub fn advance(&mut self, world: &mut PhysicsWorld, inputs: &mut [ControllerInput; 2]) {
            let previous = self.owns_partner();
            self.runner.tick(world, &mut self.partner);
            if let Some(input) = self.partner {
                inputs[1] = input
            } else if previous {
                inputs[1] = ControllerInput::idle(1)
            }
            for event in self.runner.drain() {
                if let Some(trace) = &mut self.trace {
                    trace.record(&event).expect("record behavior trace")
                }
            }
        }
    }
}
mod input;
pub(crate) mod launch {
    use std::{
        io::{self, BufRead, IsTerminal},
        sync::OnceLock,
    };

    use ozton_simulator::launch::Settings;

    pub(crate) fn settings() -> &'static Settings {
        static SETTINGS: OnceLock<Settings> = OnceLock::new();
        SETTINGS.get_or_init(|| {
            let stdin = io::stdin();
            if stdin.is_terminal() {
                return Settings::default();
            }
            let mut input = stdin.lock();
            if input
                .fill_buf()
                .expect("read simulator startup stream")
                .is_empty()
            {
                return Settings::default();
            }
            serde_json::from_reader(input).expect("invalid simulator startup configuration")
        })
    }
}
mod startup;
mod telemetry {
    use ozton_simulator::{
        PhysicsWorld, WirePiece,
        protocol::{DISPLAY_LCD_HEIGHT, DISPLAY_WIDTH, encode_display_rgb565},
        recording::SceneFrame,
    };

    use super::{SimWorld, ipc::IpcClient, stats};

    impl IpcClient {
        pub(super) fn publish_scene(&mut self, physics: &PhysicsWorld, time_us: u64) {
            self.observe(SceneFrame::Truth(physics.truth_snapshot(time_us)));
            if self.streams_scene() {
                if self.streams_display() {
                    match serde_json::to_vec(&physics.body_poses()) {
                        Ok(bytes) => self.observe(SceneFrame::Bodies(&bytes)),
                        Err(error) => return self.fail(error.into()),
                    }
                }
                self.observe(SceneFrame::Pieces(&WirePiece::encode_batch(
                    &physics.wire_pieces(),
                )));
                self.observe(SceneFrame::JointPositions(&physics.wire_joints()));
            }
        }
    }

    impl SimWorld {
        pub(super) fn publish_telemetry(&mut self, now_ms: f64, finished: bool) {
            // Publish field and referee state together on the transition tick.
            let transition = std::mem::take(&mut self.competition_dirty);
            if finished
                || transition
                || now_ms - self.last_truth_ms >= super::SCENE_INTERVAL.as_millis() as f64
            {
                self.last_truth_ms = now_ms;
                self.ipc.publish_scene(&self.physics, self.elapsed_us());
            }

            // Scores carry measured fixture poses. Increase their rate during motion.
            let since_score = now_ms - self.last_score_ms;
            if finished
                || transition
                || since_score >= 200.0
                || (since_score >= 33.0 && self.physics.field_in_motion())
            {
                self.last_score_ms = now_ms;
                if let Some(score) = self.physics.evaluate_score() {
                    self.ipc.observe(SceneFrame::Score(score));
                }
            }

            // Keep resource updates responsive even when physics falls behind.
            if self.ipc.streams_scene() {
                let wall_ns = stats::real_wall_ns();
                if finished || self.stats_dirty || self.profiler.sample_due(wall_ns) {
                    self.stats_dirty = false;
                    let time_us = self.elapsed_us();
                    let hw = self.profiler.sample(wall_ns, time_us, &self.physics);
                    self.ipc.observe(SceneFrame::Hardware(hw));
                }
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
                self.ipc.observe(SceneFrame::Display(&encode_display_rgb565(
                    DISPLAY_WIDTH,
                    DISPLAY_LCD_HEIGHT,
                    &frame,
                )));
            }

            if self.verbose && now_ms - self.last_verbose_ms >= 500.0 {
                self.last_verbose_ms = now_ms;
                let c = &self.physics.chassis;
                let moved_pieces = self.physics.pieces.iter().filter(|p| p.moved).count();
                eprintln!(
                    "[ozton-sim t={:.2}s mode=0x{:x}] pos=({:.3}, {:.3})m h={:.1}deg v_fwd={:.2}m/s omega={:.1}deg/s slip=({:.2},{:.2}) col={} moved_pieces={}",
                    self.physics.sim_time_s,
                    self.physics.competition().flags,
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
        }
    }
}

use std::{
    collections::{BTreeMap, VecDeque},
    sync::{Mutex, OnceLock},
};

use ipc::IpcClient;
use ozton_simulator::{
    PhysicsWorld,
    competition::{self, RunMode},
    physics::PHYSICS_TICK,
    protocol::ControllerInput,
    spec::{SensorKind, SimRobotSpec},
};
use vex_sdk::{V5_DeviceT, V5_DeviceType, V5_TouchStatus, V5MotorEncoderUnits};

const SCENE_INTERVAL: std::time::Duration = std::time::Duration::from_millis(16);
const STEP_NS: u64 = PHYSICS_TICK.as_nanos() as u64;
const FIXED_DT_S: f64 = PHYSICS_TICK.as_secs_f64();

#[derive(Clone, Copy)]
struct PendingTouch {
    at_ms: f64,
    x: i16,
    y: i16,
}

#[derive(Clone, Debug)]
struct ControllerKeyframe {
    at_s: f64,
    input: Option<ControllerInput>,
    game_action: Option<String>,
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
    pub(crate) next_step_ns: u64,
    pub(crate) idle: bool,
    pub physics: PhysicsWorld,
    _physics_workers: Vec<std::fs::File>,
    pub start_pose: (f64, f64, f64),
    pub motor_units: [V5MotorEncoderUnits; 21],
    behavior: Option<behavior::Session>,
    pub controllers: [ControllerInput; 2],
    pub controller_lines: [[String; 3]; 2],
    pub optical_cfg: BTreeMap<u8, OpticalConfig>,
    pub serial_ports: [bool; 21],
    pub adi_expanders: BTreeMap<usize, [ozton_simulator::physics::AdiPortState; 8]>,
    pub gps_cfg: BTreeMap<u8, GpsConfig>,
    pub pneumatic_pwm: u8,
    pub pneumatic_compressor: bool,
    pub ipc: IpcClient,
    auto_start: Option<(f64, RunMode)>,
    max_duration: Option<std::time::Duration>,
    waiting_for_route: bool,
    duration_start_ns: u64,
    verbose: bool,
    last_truth_ms: f64,
    last_score_ms: f64,
    stats_dirty: bool,
    competition_dirty: bool,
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

pub(crate) fn exit_request() -> ! {
    if let Some(world) = WORLD.get() {
        world.lock().unwrap_or_else(|e| e.into_inner()).exit();
    }
    std::process::exit(0)
}

impl SimWorld {
    fn exit(&mut self) -> ! {
        if let Err(error) = self.ipc.finish() {
            eprintln!("Failed to finish simulator telemetry: {error}");
            std::process::exit(1);
        }
        std::process::exit(0)
    }

    pub fn elapsed_us(&self) -> u64 {
        clock::now_ns().saturating_sub(self.started_ns) / 1_000
    }

    pub fn elapsed_ms(&self) -> u32 {
        (clock::now_ns().saturating_sub(self.started_ns) / 1_000_000) as u32
    }

    pub(crate) fn switch(&mut self, flags: u32) {
        self.begin_run();
        self.auto_start = None;
        self.apply_competition(competition::Snapshot::from_flags(flags));
    }

    fn begin_run(&mut self) {
        if self.waiting_for_route {
            self.waiting_for_route = false;
            self.duration_start_ns = self.next_step_ns.saturating_sub(STEP_NS);
        }
        self.ipc.usb_input.clear();
    }

    fn apply_competition(&mut self, state: competition::Snapshot) {
        let previous = self.physics.competition();
        self.competition_dirty |= previous.flags != state.flags
            || previous.clock.map(|c| c.stage) != state.clock.map(|c| c.stage);
        if previous.status() != state.status() {
            self.controllers = self.controllers.map(ControllerInput::released);
        }
        self.physics.set_competition(state);
    }

    fn update_competition(&mut self) {
        let Some((at_ms, target)) = self.auto_start else {
            return;
        };
        let now_ms = (self.physics.sim_time_s * 1000.0).round();
        if now_ms < at_ms {
            return;
        }
        // A practice launch requests an initialized robot. Explicit field
        // commands and scheduled matches keep their own timing.
        if matches!(target, RunMode::Autonomous | RunMode::Driver)
            && self
                .physics
                .sensors
                .imus
                .values()
                .any(|imu| now_ms < f64::from(imu.calib_until_ms))
        {
            return;
        }
        match target {
            RunMode::Match(timing) => {
                self.apply_competition(timing.snapshot((now_ms - at_ms) as u64))
            }
            RunMode::Autonomous => self.switch(competition::AUTONOMOUS),
            RunMode::Driver => self.switch(competition::DRIVER),
            RunMode::Disabled => self.switch(competition::DISABLED),
        }
    }

    fn step_physics(&mut self) {
        self.next_step_ns += STEP_NS;
        self.update_competition();
        self.apply_controller_keyframes();
        if let Some(session) = &mut self.behavior {
            session.advance(&mut self.physics, &mut self.controllers);
        }
        let t0 = stats::real_wall_ns();
        self.physics.step(FIXED_DT_S, false);
        self.profiler
            .record_step_duration_ns(stats::real_wall_ns().saturating_sub(t0));
    }

    /// Yield to firmware and service IPC between fixed steps, even under load.
    pub fn step_to_now(&mut self) {
        let deadline = self.next_step_ns;
        if clock::is_sprint() {
            clock::advance_virtual_ns(STEP_NS);
            self.step_physics();
        } else if clock::now_ns() >= self.next_step_ns {
            self.step_physics();
            clock::finish_step(self.next_step_ns);
        }

        let now_ms = self.physics.sim_time_s * 1000.0;

        self.update_competition();

        self.deliver_touch(now_ms);
        let received = self.process_commands(now_ms);
        self.idle = !received && self.next_step_ns == deadline;
        // The next deadline is one tick ahead. Summing floating-point seconds
        // can push a long run one tick beyond the requested stop time.
        let finished = self.max_duration.is_some_and(|limit| {
            let completed_ns = self
                .next_step_ns
                .saturating_sub(self.duration_start_ns + STEP_NS);
            if self.waiting_for_route {
                return false;
            }
            std::time::Duration::from_nanos(completed_ns) >= limit
        });

        if finished {
            self.physics.finish_step();
        }
        self.publish_telemetry(now_ms, finished);

        if finished {
            self.exit();
        }
    }
}

pub const INTERNAL_ADI_PORT: usize = 22;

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

impl SimWorld {
    pub fn port_device_type(&self, port_1based: usize) -> V5_DeviceType {
        if self.adi_expanders.contains_key(&port_1based) {
            return V5_DeviceType::kDeviceTypeAdiSensor;
        }
        if port_1based
            .checked_sub(1)
            .and_then(|index| self.serial_ports.get(index))
            == Some(&true)
        {
            return V5_DeviceType::kDeviceTypeGenericSerial;
        }
        port_device_type_for_spec(&self.physics.robot, port_1based)
    }
}
