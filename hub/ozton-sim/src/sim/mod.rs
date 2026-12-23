//! Global physics simulator world driving the mock VEX V5 SDK.

pub mod clock;
pub mod ipc;
pub mod stats;
#[cfg(test)]
mod tests;

mod behavior;
mod input;
mod ports;
mod startup;
mod telemetry;

use std::{
    collections::{BTreeMap, VecDeque},
    sync::{Mutex, OnceLock},
};

use ipc::IpcClient;
use ozton_sim_core::{
    PhysicsWorld,
    competition::{self, RunMode},
    protocol::{COMP_DISABLED, ControllerInput},
};
pub use ports::{
    INTERNAL_ADI_PORT, handle_from_index, port_device_type_for_spec, port_from_handle,
};
use vex_sdk::{V5_TouchStatus, V5MotorEncoderUnits};

fn physics_failed(error: String) -> ! {
    let message = format!("Simulation physics failed: {error}");
    if let Some(socket) = std::env::var_os("OZTON_SIM_SOCKET") {
        let path = std::path::Path::new(&socket)
            .with_file_name(ozton_sim_core::local_socket::FAILURE_FILE);
        let _ = std::fs::write(path, &message);
    }
    eprintln!("{message}");
    std::process::exit(1)
}

const FIXED_DT_S: f64 = 0.001; // 1000 Hz physics substep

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
    pub physics: PhysicsWorld,
    pub start_pose: (f64, f64, f64),
    pub motor_units: [V5MotorEncoderUnits; 21],
    behavior: Option<behavior::Session>,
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

impl SimWorld {
    pub fn elapsed_us(&self) -> u64 {
        clock::now_ns().saturating_sub(self.started_ns) / 1_000
    }

    pub fn elapsed_ms(&self) -> u32 {
        (clock::now_ns().saturating_sub(self.started_ns) / 1_000_000) as u32
    }

    fn update_competition(&mut self) {
        self.update_switch();
        let remaining = self.auto_start.and_then(|(_, mode)| match mode {
            RunMode::Match(timing) => {
                timing
                    .phase((self.physics.sim_time_s * 1000.).round() as u64)
                    .1
            }
            _ => None,
        });
        self.physics.set_competition(self.comp_status, remaining);
    }

    fn update_switch(&mut self) {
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
        if let Some(session) = &mut self.behavior {
            session.advance(&mut self.physics, &mut self.controllers);
        }
        let disabled = self.comp_status & COMP_DISABLED != 0;
        let t0 = stats::real_wall_ns();
        self.physics
            .try_step(FIXED_DT_S, disabled)
            .unwrap_or_else(|error| physics_failed(error));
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

        self.deliver_touch(now_ms);
        self.process_commands(now_ms);
        let finished = self
            .max_duration_s
            .is_some_and(|limit| self.physics.sim_time_s + 1e-9 >= limit);

        self.publish_telemetry(now_ms, finished);

        if finished {
            self.ipc.flush_serial();
            std::process::exit(0);
        }
    }
}
