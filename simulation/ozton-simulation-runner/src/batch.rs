//! Headless parallel simulation runner.

use std::{
    collections::BTreeMap,
    io::{ErrorKind, Read, Write},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::atomic::{AtomicU64, Ordering},
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

/// Shared limit for interactive and agent-requested sweeps.
pub const MAX_SEEDS: usize = 512;

mod completion {
    //! A route finishing only ends a standalone autonomous run.
    use std::time::Duration;

    use ozton_simulator::{competition::RunMode, physics::PHYSICS_TICK};

    use crate::RunError;

    /// End at the first complete physics tick at or after the requested time.
    /// The simulated V5 SDK reports elapsed milliseconds as a u32.
    pub fn rollout_duration(seconds: f64) -> Result<Duration, RunError> {
        let requested = Duration::try_from_secs_f64(seconds)
            .ok()
            .filter(|d| !d.is_zero() && *d <= Duration::from_millis(u64::from(u32::MAX)))
            .ok_or_else(|| {
                RunError::Sim("Duration must be positive and fit the V5 millisecond clock".into())
            })?;
        let ticks = requested.as_nanos().div_ceil(PHYSICS_TICK.as_nanos());
        Ok(PHYSICS_TICK * ticks as u32)
    }

    pub(super) fn incomplete_reason(
        mode: RunMode,
        expects_route: bool,
        route_finished: bool,
        final_us: Option<u64>,
        duration_s: f64,
    ) -> Option<String> {
        if matches!(mode, RunMode::Autonomous) && (expects_route || route_finished) {
            return (!route_finished).then(|| "Timed out before route completion".into());
        }
        let target_us = (duration_s * 1e6).round() as u64;
        if final_us.is_none_or(|us| us < target_us) {
            return Some("Simulation ended before the requested duration".into());
        }
        if let RunMode::Match(timing) = mode
            && timing.phase(target_us / 1000).1.is_some()
        {
            return Some("Requested duration ended before the match finished".into());
        }
        None
    }
}
pub mod progress;
pub use completion::rollout_duration;
mod goal;
mod inputs {
    use ozton_simulator::{behavior::Library, games::ProjectGame};

    use super::*;

    pub(super) struct Inputs {
        pub game: ProjectGame,
        pub mode: RunMode,
        pub profiles: Library,
        pub goals: BTreeMap<String, goal::Goal>,
    }

    impl Inputs {
        pub fn load(
            root: &Path,
            game: ProjectGame,
            profiles: Option<&Library>,
            labels: impl Iterator<Item = impl AsRef<str>>,
            read: impl Fn(&str) -> Option<String>,
        ) -> Result<Self, RunError> {
            let mode = RunMode::resolve(game, read)
                .map_err(|err| RunError::Sim(format!("Invalid OZTON_SIM_TIMING: {err}")))?;
            let profiles = match profiles {
                Some(p) => p.clone(),
                None => Library::load(root)?,
            };
            let mut goals = if matches!(mode, RunMode::Autonomous) {
                goal::Goal::read(root)?
            } else {
                BTreeMap::new()
            };
            let mut selected = BTreeMap::new();
            for label in labels {
                let label = label.as_ref();
                profiles.validate_route(label)?;
                if let Some(goal) = goals.remove(label) {
                    goal.validate(label)?;
                    selected.insert(label.to_owned(), goal);
                }
            }
            Ok(Self {
                game,
                mode,
                profiles,
                goals: selected,
            })
        }
    }
}
use inputs::Inputs;
use ozton_analysis::log;
use ozton_log::Decoder;
use ozton_simulator::{
    FieldRegistry, PhysicsParams, ScoreRecord, SensorKind, SimRng, SimRobotSpec,
    competition::RunMode,
    protocol::{CMD_QUIT, FrameDecoder, MSG_SERIAL, TruthSnapshot, encode_frame},
};
use serde::Deserialize;

use crate::{BatchReport, BatchRolloutConfig, RolloutEvent, RolloutOutcome, RunError};

static UNIQUE_SEQ: AtomicU64 = AtomicU64::new(1);

// Detailed contacts and concurrent jobs can take several real seconds per
// simulated second. Only an advancing physics clock proves the child is alive.
struct ClockWatch {
    first_us: Option<u64>,
    latest_us: Option<u64>,
    advanced: Instant,
}

impl ClockWatch {
    fn observe(&mut self, time_us: u64, now: Instant) {
        self.first_us.get_or_insert(time_us);
        if self.latest_us.is_none_or(|previous| time_us > previous) {
            self.latest_us = Some(time_us);
            self.advanced = now;
        }
    }

    fn elapsed(&self) -> Duration {
        match (self.first_us, self.latest_us) {
            (Some(first), Some(latest)) => Duration::from_micros(latest.saturating_sub(first)),
            _ => Duration::ZERO,
        }
    }

    fn stalled(&self, now: Instant) -> bool {
        now.duration_since(self.advanced) >= Duration::from_secs(15)
    }
}

#[test]
fn slow_physics_keeps_running_but_a_frozen_clock_times_out() {
    let start = Instant::now();
    let mut clock = ClockWatch {
        first_us: None,
        latest_us: None,
        advanced: start,
    };
    assert!(clock.stalled(start + Duration::from_secs(15)));
    for second in 0..=8 {
        let now = start + Duration::from_secs(second * 4);
        assert!(!clock.stalled(now));
        clock.observe((second + 20) * 1_000_000, now);
        assert_eq!(clock.elapsed(), Duration::from_secs(second));
    }
    clock.observe(28_000_000, start + Duration::from_secs(40));
    clock.observe(27_000_000, start + Duration::from_secs(46));
    assert!(clock.stalled(start + Duration::from_secs(47)));
}

mod rollout;
pub use rollout::{SingleRolloutRequest, run_single_rollout};
mod ranges {
    use ozton_analysis::log::Row;

    use crate::RangeMetrics;

    impl RangeMetrics {
        pub(super) fn observe(&mut self, row: &Row) {
            match row.kind.as_str() {
                "DISTANCE" => {
                    self.raw_reads += 1;
                    if row
                        .num("raw_mm")
                        .is_some_and(|v| (20.0..=2000.0).contains(&v))
                    {
                        self.raw_in_range += 1;
                    }
                }
                "LOCALIZATION_RANGE" => match row.text("status") {
                    "accepted" => {
                        self.accepted += 1;
                        if let Some(res) = row.num("residual_m") {
                            let mm = res.abs() * 1000.;
                            self.max_accepted_residual_mm =
                                Some(self.max_accepted_residual_mm.map_or(mm, |old| old.max(mm)));
                        }
                    }
                    "rejected" => self.rejected += 1,
                    "inactive" => self.inactive += 1,
                    _ => self.other += 1,
                },
                "DSR" => {
                    *self
                        .reset_statuses
                        .entry(row.label("status").unwrap_or("unknown").to_owned())
                        .or_default() += 1
                }
                _ => {}
            }
        }
    }

    #[test]
    fn observations_and_resets_are_independent() {
        use ozton_log::{Decoder, Value::*};
        let mut metrics = RangeMetrics::default();
        let packet = |kind: &str, status: &str, res: f64| {
            let mut bytes = Vec::new();
            ozton_log::encode(
                &mut bytes,
                kind,
                None,
                [
                    ("status", Text(status)),
                    ("raw_mm", Unsigned(100)),
                    ("residual_m", Number(res)),
                ],
            )
            .unwrap();
            let mut decoder = Decoder::default();
            decoder.push(&bytes);
            Row::from_packet(&decoder.next().unwrap(), 0)
        };
        metrics.observe(&packet("DISTANCE", "", 0.));
        metrics.observe(&packet("LOCALIZATION_RANGE", "rejected", 0.2));
        assert_eq!(metrics.max_accepted_residual_mm, None);
        metrics.observe(&packet("LOCALIZATION_RANGE", "accepted", 0.));
        metrics.observe(&packet("LOCALIZATION_RANGE", "accepted", -0.125));
        assert_eq!(metrics.raw_in_range, 1);
        assert_eq!(metrics.accepted, 2);
        assert_eq!(metrics.max_accepted_residual_mm, Some(125.));
        assert!(metrics.reset_statuses.is_empty());
        metrics.observe(&packet("DSR", "applied", 0.));
        assert_eq!(metrics.reset_statuses["applied"], 1);
    }
}
/// Generate a deterministic per-seed initial pose perturbation `(dx_m, dy_m, dheading_rad)`
/// using `ozton_simulator::SimRng`.
pub fn pose_jitter_for_seed(
    seed: u64,
    pose_jitter_m: f64,
    heading_jitter_rad: f64,
) -> (f64, f64, f64) {
    if pose_jitter_m <= 0.0 && heading_jitter_rad <= 0.0 {
        return (0.0, 0.0, 0.0);
    }
    let mut rng = SimRng::new(seed);
    let dx = if pose_jitter_m > 0.0 {
        rng.uniform(-pose_jitter_m, pose_jitter_m)
    } else {
        0.0
    };
    let dy = if pose_jitter_m > 0.0 {
        rng.uniform(-pose_jitter_m, pose_jitter_m)
    } else {
        0.0
    };
    let dh = if heading_jitter_rad > 0.0 {
        rng.uniform(-heading_jitter_rad, heading_jitter_rad)
    } else {
        0.0
    };
    (dx, dy, dh)
}

pub mod jobs;

fn summarize_batch(
    features: crate::HostFeatures,
    inputs: serde_json::Value,
    readiness: Option<crate::Readiness>,
    outcomes: &[RolloutOutcome],
    field_id: &str,
    route: &str,
) -> BatchReport {
    let total_runs = outcomes.len();
    let completed_runs = outcomes.iter().filter(|o| o.completed).count();
    let completion_rate = if total_runs > 0 {
        completed_runs as f64 / total_runs as f64
    } else {
        0.0
    };
    let mean_duration_s = if total_runs > 0 {
        outcomes.iter().map(|o| o.duration_s).sum::<f64>() / total_runs as f64
    } else {
        0.0
    };
    let mean_score = if total_runs > 0 {
        outcomes
            .iter()
            .map(|o| extract_competition_score(o.score.as_ref(), field_id, route))
            .sum::<f64>()
            / total_runs as f64
    } else {
        0.0
    };

    BatchReport {
        host_features: Some(features),
        readiness,
        inputs,
        success_rate: goal::success_rate(outcomes),
        total_runs,
        completed_runs,
        completion_rate,
        mean_duration_s,
        mean_score,
        outcomes: outcomes.to_vec(),
    }
}

/// Extract the scalar competition score from a `ScoreRecord` given route & field context.
pub fn extract_competition_score(score: Option<&ScoreRecord>, field_id: &str, route: &str) -> f64 {
    let Some(sb) = score else {
        return 0.0;
    };
    let game = ozton_simulator::games::ProjectGame::find(&sb.game_id);
    // Older callers may only supply a layout alongside the totals.
    if game.is_none()
        && FieldRegistry::builtin(field_id).is_some_and(|layout| {
            matches!(
                layout.mode,
                ozton_simulator::MatchMode::DriverSkills | ozton_simulator::MatchMode::CodingSkills
            )
        })
    {
        return f64::from(sb.skills_score);
    }
    let points = game.map_or_else(|| sb.points_for_route(route), |g| g.objective(sb, route));
    f64::from(points)
}

#[allow(clippy::too_many_arguments)]
fn analyze_rollout_capture(
    seed: u64,
    field_id: &str,
    session: &log::Session,
    truth: &[TruthSnapshot],
    score: Option<ScoreRecord>,
    completed_event: Option<String>,
    execution_s: Option<f64>,
    stop_reason: Option<String>,
    duration_s: f64,
    log_path: Option<PathBuf>,
    robot_spec: Option<&SimRobotSpec>,
) -> RolloutOutcome {
    let mut max_slip_mps = 0.0_f64;
    let mut collision_time_s = 0.0_f64;
    let mut max_step_jump_mm = 0.0_f64;
    let mut yaw_reversals = 0u32;
    let mut last_omega_sign = 0i8;

    for pair in truth.windows(2) {
        let a = pair[0];
        let b = pair[1];
        let dt = ((b.time_us.saturating_sub(a.time_us)) as f64 * 1e-6).max(0.0);
        if b.colliding {
            collision_time_s += dt;
        }
        max_slip_mps = max_slip_mps
            .max(b.slip_left_mps.abs())
            .max(b.slip_right_mps.abs());
        if dt > 0.0 && dt < 0.1 {
            let actual_step = (b.x_m - a.x_m).hypot(b.y_m - a.y_m);
            let speed = |s: TruthSnapshot| s.vx_mps.hypot(s.vy_mps);
            let max_physical_step = (speed(a).max(speed(b)) + 0.5) * dt;
            let excess_mm = (actual_step - max_physical_step).max(0.0) * 1000.0;
            if excess_mm > max_step_jump_mm {
                max_step_jump_mm = excess_mm;
            }
        }
        if b.vy_mps > 0.25 && b.omega_radps.abs() > 0.45 {
            let sign = if b.omega_radps > 0.0 { 1 } else { -1 };
            if last_omega_sign != 0 && sign != last_omega_sign {
                yaw_reversals += 1;
            }
            last_omega_sign = sign;
        } else if b.vy_mps.abs() < 0.08 {
            last_omega_sign = 0;
        }
    }

    let truth_at = |time_s: f64| -> Option<TruthSnapshot> {
        if truth.is_empty() {
            return None;
        }
        let target_us = (time_s.max(0.0) * 1e6).round() as u64;
        let idx = truth
            .partition_point(|s| s.time_us < target_us)
            .min(truth.len() - 1);
        let mut b = truth[idx];
        if idx > 0 && target_us < b.time_us {
            let a = truth[idx - 1];
            let u = (target_us - a.time_us) as f64 / (b.time_us - a.time_us) as f64;
            b.x_m = a.x_m + (b.x_m - a.x_m) * u;
            b.y_m = a.y_m + (b.y_m - a.y_m) * u;
            // PhysicsWorld reports continuous, unwrapped yaw.
            b.heading_rad = a.heading_rad + (b.heading_rad - a.heading_rad) * u;
        }
        Some(b)
    };

    let mut max_loc_error_mm = 0.0_f64;
    let mut sum_loc_err_mm = 0.0_f64;
    let mut loc_count = 0usize;
    let mut max_heading_error_deg = 0.0_f64;
    let mut ranges = crate::RangeMetrics::default();
    let mut events = Vec::new();

    // General-purpose distance sensor mounts from SimRobotSpec & field half-extents.
    let sensors = robot_spec.map_or(&[][..], |s| s.sensors.as_slice());
    let mut distance_mounts = BTreeMap::new();
    let bounds = FieldRegistry::resolve(field_id)
        .ok()
        .map(|(_, f)| (f.half_extents_m[0] + 0.03, f.half_extents_m[1] + 0.03));

    // Firmware indices follow registration order, which can differ from YAML order.
    for row in session.rows.iter().filter(|r| r.kind == "DISTANCE_PACKET") {
        if let (Some(index), Some(port)) = (row.num("index"), row.num("port"))
            && let Some(sensor) = sensors
                .iter()
                .find(|s| s.port == port as u8 && matches!(s.kind, SensorKind::Distance))
        {
            distance_mounts.insert(index as usize, sensor);
        }
    }
    let origin_s = session.origin * 0.001;
    for row in &session.rows {
        ranges.observe(row);
        if matches!(row.kind.as_str(), "ROUTE_START" | "ROUTE_END") {
            events.push(RolloutEvent {
                t_s: row.time,
                source: "autonomous".into(),
                message: ozton_analysis::analysis::event_title(row),
            });
        } else if row.kind == "EVENT" {
            events.push(RolloutEvent {
                t_s: row.time,
                source: row.text("source").to_owned(),
                message: row
                    .label("message")
                    .or_else(|| row.label("text"))
                    .unwrap_or_default()
                    .to_owned(),
            });
        }

        if let Some(pose) = row
            .robot_pose()
            .filter(|pose| pose.method == ozton_log::PoseMethod::Estimated)
        {
            if let Some(tr) = row.time.and_then(|t_s| truth_at(t_s + origin_s)) {
                let err_mm = (pose.x_m - tr.x_m).hypot(pose.y_m - tr.y_m) * 1000.0;
                max_loc_error_mm = max_loc_error_mm.max(err_mm);
                sum_loc_err_mm += err_mm;
                loc_count += 1;
                let dh = ((pose.heading_rad - tr.heading_rad).to_degrees() + 180.0)
                    .rem_euclid(360.0)
                    - 180.0;
                max_heading_error_deg = max_heading_error_deg.max(dh.abs());
            }
        } else if row.kind == "LOCALIZATION_RANGE"
            && let (Some(idx), Some(d_m)) = (row.num("index"), row.num("distance_m"))
        {
            let st = row
                .num("sample_ms")
                .map(|ms| (ms + session.tracking_offset_ms.unwrap_or_default()) * 0.001)
                .or_else(|| row.time.map(|t| t + origin_s));
            if (0.02..=2.0).contains(&d_m)
                && let (Some(st), Some(sensor)) = (st, distance_mounts.get(&(idx as usize)))
                && let Some((field_hx, field_hy)) = bounds
                && let Some(tr) = truth_at(st)
            {
                let [mr, mf, _] = sensor.mount_m;
                let myaw = sensor.mount_rpy_rad[2];
                let (s, c) = tr.heading_rad.sin_cos();
                let ox = tr.x_m + mr * c - mf * s;
                let oy = tr.y_m + mr * s + mf * c;
                let (bs, bc) = (tr.heading_rad + myaw).sin_cos();
                let hx = ox - bs * d_m;
                let hy = oy + bc * d_m;
                ranges.projected_hits += 1;
                if hx.abs() > field_hx || hy.abs() > field_hy {
                    ranges.out_of_field += 1;
                }
            }
        }
    }

    let completed = stop_reason.is_none();

    let mean_loc_error_mm = if loc_count > 0 {
        sum_loc_err_mm / loc_count as f64
    } else {
        0.0
    };
    let final_pose = truth
        .last()
        .map(|t| [t.x_m, t.y_m, t.heading_rad.to_degrees()]);

    RolloutOutcome {
        trial: None,
        success: None,
        behavior: None,
        failed_criteria: vec![],
        seed,
        completed,
        duration_s,
        max_loc_error_mm: (loc_count > 0).then_some(max_loc_error_mm),
        mean_loc_error_mm: (loc_count > 0).then_some(mean_loc_error_mm),
        max_heading_error_deg: (loc_count > 0).then_some(max_heading_error_deg),
        max_step_jump_mm,
        max_slip_mps,
        yaw_reversals,
        collision_time_s,
        dsr_samples: ranges.raw_in_range,
        dsr_accepted: ranges.accepted,
        dsr_out_of_field: ranges.out_of_field,
        dsr_max_residual_mm: ranges.max_accepted_residual_mm,
        ranges: Some(ranges),
        final_pose,
        completed_event,
        execution_s,
        events,
        score,
        log_path,
        stop_reason,
    }
}
