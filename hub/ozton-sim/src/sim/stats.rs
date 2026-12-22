//! Linux process CPU usage, RSS memory, and physics step timing profiler
//! for `ozton-sim` live hardware statistics.

use ozton_sim_core::{PhysicsWorld, protocol::SimHardwareStats};

/// Tracks wall time, process CPU time, and physics step durations to report
/// live CPU utilization, memory RSS, and realtime speed factor.
pub struct ResourceProfiler {
    last_wall_ns: u64,
    last_cpu_us: u64,
    last_sim_s: f64,
    step_time_accum_ns: u64,
    step_count: u64,
    last_cpu_pct: f32,
    last_step_us: f32,
    last_realtime_ratio: f32,
}

impl ResourceProfiler {
    pub fn new(initial_wall_ns: u64) -> Self {
        Self {
            last_wall_ns: initial_wall_ns,
            last_cpu_us: read_process_cpu_us(),
            last_sim_s: 0.0,
            step_time_accum_ns: 0,
            step_count: 0,
            last_cpu_pct: 0.0,
            last_step_us: 0.0,
            last_realtime_ratio: 1.0,
        }
    }

    pub fn record_step_duration_ns(&mut self, dur_ns: u64) {
        self.step_time_accum_ns = self.step_time_accum_ns.saturating_add(dur_ns);
        self.step_count = self.step_count.saturating_add(1);
    }

    pub fn sample(
        &mut self,
        wall_ns: u64,
        time_us: u64,
        physics: &PhysicsWorld,
    ) -> SimHardwareStats {
        let wall_dt_ns = wall_ns.saturating_sub(self.last_wall_ns);
        if wall_dt_ns >= 50_000_000 {
            let cpu_us = read_process_cpu_us();
            let cpu_dt_us = cpu_us.saturating_sub(self.last_cpu_us);
            let wall_dt_us = (wall_dt_ns / 1_000).max(1);
            self.last_cpu_pct = ((cpu_dt_us as f64 / wall_dt_us as f64) * 100.0) as f32;

            let sim_dt_s = (physics.sim_time_s - self.last_sim_s).max(0.0);
            let wall_dt_s = (wall_dt_ns as f64 * 1e-9).max(1e-6);
            self.last_realtime_ratio = (sim_dt_s / wall_dt_s).clamp(0.0, 999.0) as f32;

            if self.step_count > 0 {
                self.last_step_us =
                    (self.step_time_accum_ns as f64 / (self.step_count as f64 * 1000.0)) as f32;
            }
            self.last_wall_ns = wall_ns;
            self.last_cpu_us = cpu_us;
            self.last_sim_s = physics.sim_time_s;
            self.step_time_accum_ns = 0;
            self.step_count = 0;
        }

        SimHardwareStats {
            time_us,
            cpu_usage_pct: self.last_cpu_pct,
            memory_rss_kib: read_process_rss_kib(),
            sim_step_us: self.last_step_us,
            realtime_ratio: self.last_realtime_ratio,
            battery_v: physics.battery.terminal_v,
            battery_current_a: physics.battery.current_a,
            battery_capacity_pct: physics.battery.capacity_pct(),
            battery_temp_c: physics.battery.temperature_c,
            battery_energy_wh: physics.battery.energy_used_wh,
            battery_dead: physics.battery.is_dead,
            brain_powered: physics.brain.is_powered,
            fidelity: physics.robot.physics.fidelity,
            motors: physics.motor_stats(),
        }
    }
}

/// Real monotonic wall-clock nanoseconds (unaffected by sprint/scaled virtual clock).
pub fn real_wall_ns() -> u64 {
    // Use clock::real_monotonic_ns() so sprint mode does not distort CPU% or wall time.
    super::clock::real_monotonic_ns()
}

#[cfg(target_os = "linux")]
fn read_process_cpu_us() -> u64 {
    // Parse user + sys ticks from /proc/self/stat (fields 14 and 15 after closing ')').
    let Ok(text) = std::fs::read_to_string("/proc/self/stat") else {
        return 0;
    };
    let Some((_, rest)) = text.rsplit_once(')') else {
        return 0;
    };
    let mut fields = rest.split_whitespace();
    // After ')': index 0 is state (field 3), so field 14 (utime) is index 11, field 15 (stime) is 12.
    let utime: u64 = fields.nth(11).and_then(|s| s.parse().ok()).unwrap_or(0);
    let stime: u64 = fields.next().and_then(|s| s.parse().ok()).unwrap_or(0);
    // Linux USER_HZ is 100 ticks/sec (10_000 us/tick).
    utime.saturating_add(stime).saturating_mul(10_000)
}

#[cfg(not(target_os = "linux"))]
fn read_process_cpu_us() -> u64 {
    0
}

#[cfg(target_os = "linux")]
fn read_process_rss_kib() -> u64 {
    let Ok(text) = std::fs::read_to_string("/proc/self/status") else {
        return 0;
    };
    for line in text.lines() {
        if let Some(rest) = line.strip_prefix("VmRSS:") {
            return rest
                .split_whitespace()
                .next()
                .and_then(|s| s.parse().ok())
                .unwrap_or_default();
        }
    }
    0
}

#[cfg(not(target_os = "linux"))]
fn read_process_rss_kib() -> u64 {
    0
}
