//! Linux process CPU usage, RSS memory, and physics step timing profiler
//! for `ozton-sim` live hardware statistics.

use ozton_simulator::{PhysicsWorld, physics::PHYSICS_TICK, protocol::SimHardwareStats};

/// Tracks wall time, process CPU time, and physics step durations to report
/// live CPU utilization, memory RSS, and realtime speed factor.
pub struct ResourceProfiler {
    last_wall_ns: u64,
    last_cpu_us: u64,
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
            step_time_accum_ns: 0,
            step_count: 0,
            last_cpu_pct: 0.0,
            last_step_us: 0.0,
            last_realtime_ratio: 0.0,
        }
    }

    pub fn record_step_duration_ns(&mut self, dur_ns: u64) {
        self.step_time_accum_ns = self.step_time_accum_ns.saturating_add(dur_ns);
        self.step_count = self.step_count.saturating_add(1);
    }

    pub(super) fn sample_due(&self, wall_ns: u64) -> bool {
        wall_ns.saturating_sub(self.last_wall_ns) >= 200_000_000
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

            let simulated_ns = self.step_count as f64 * PHYSICS_TICK.as_nanos() as f64;
            self.last_realtime_ratio = (simulated_ns / wall_dt_ns as f64) as f32;
            self.last_step_us = if self.step_count > 0 {
                (self.step_time_accum_ns as f64 / (self.step_count as f64 * 1000.0)) as f32
            } else {
                0.0
            };
            self.last_wall_ns = wall_ns;
            self.last_cpu_us = cpu_us;
            self.step_time_accum_ns = 0;
            self.step_count = 0;
        }

        SimHardwareStats {
            cables: physics.cable_states(),
            time_us,
            cpu_usage_pct: self.last_cpu_pct,
            memory_rss_kib: read_process_rss_kib(),
            sim_step_us: self.last_step_us,
            realtime_ratio: self.last_realtime_ratio,
            battery_energy_wh: physics.battery.energy_used_wh,
            battery_dead: physics.battery.is_dead,
            brain_powered: physics.brain.is_powered,
            fidelity: physics.robot.physics.fidelity,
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn physics_rate_counts_completed_ticks_per_wall_second() {
        let bundle = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/cad/robot.ozcad");
        let robot = ozton_simulator::RobotCadBundle::load_from_dir(&bundle, None)
            .unwrap()
            .compile()
            .unwrap();
        let world = PhysicsWorld::new(robot, "empty", (0., 0., 0.), 1).unwrap();
        let mut profiler = ResourceProfiler::new(0);
        for _ in 0..100 {
            profiler.record_step_duration_ns(1_500_000);
        }

        assert!(!profiler.sample_due(199_000_000));
        assert!(profiler.sample_due(200_000_000));
        let sample = profiler.sample(200_000_000, 100_000, &world);
        assert_eq!(sample.realtime_ratio, 0.5);
        assert_eq!(sample.sim_step_us, 1500.0);

        let stalled = profiler.sample(400_000_000, 100_000, &world);
        assert_eq!(stalled.realtime_ratio, 0.0);
        assert_eq!(stalled.sim_step_us, 0.0);
    }
}
