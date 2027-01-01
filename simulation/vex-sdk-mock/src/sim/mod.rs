//! Global physics simulator world driving the mock VEX V5 SDK.

pub mod clock;
pub mod ipc;
pub mod stats;

mod behavior;
mod input;
pub(crate) mod launch;
mod ports;
mod startup;
mod telemetry;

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
};
pub use ports::{
    INTERNAL_ADI_PORT, handle_from_index, port_device_type_for_spec, port_from_handle,
};
use vex_sdk::{V5_TouchStatus, V5MotorEncoderUnits};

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
