//! Headless parallel simulation runner, host binary builder, and autonomous
//! parameter optimizer powered by Rayon and `ozton_sim_core::protocol`.

use std::{
    collections::BTreeMap,
    io::{ErrorKind, Read, Write},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::atomic::{AtomicU64, Ordering},
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

mod completion;
mod goal;
use ozton_analysis::log;
use ozton_log::Decoder;
use ozton_sim_core::{
    FieldRegistry, MatchMode, PhysicsParams, ScoreBreakdown, SensorKind, SimRng, SimRobotSpec,
    competition::RunMode,
    protocol::{
        CMD_QUIT, MSG_BODIES, MSG_DISPLAY, MSG_JOINTS, MSG_OZLOG, MSG_PIECES, MSG_SCORE, MSG_STATS,
        MSG_TRUTH, TruthSnapshot, WirePiece, decode_joints, decode_score, decode_stats,
        encode_frame,
    },
};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::{
    BatchReport, BatchRolloutConfig, OptError, RolloutEvent, RolloutOutcome, build_host_sim_binary,
};

static UNIQUE_SEQ: AtomicU64 = AtomicU64::new(1);

mod candidates;
pub use candidates::{
    AutonCandidateEval, AutonOptConfig, AutonOptReport, ParamAxis, expand_param_candidates,
    optimize_auton, rank_candidates,
};
mod rollout;
pub use rollout::{SingleRolloutRequest, run_single_rollout};
mod scoring;
pub use scoring::{extract_competition_score, score_rollout_objective};
mod capture;
use capture::analyze_rollout_capture;
#[cfg(test)]
mod tests;
/// Generate a deterministic per-seed initial pose perturbation `(dx_m, dy_m, dheading_rad)`
/// using `ozton_sim_core::SimRng`.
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

fn build_rayon_pool(workers: usize) -> Result<rayon::ThreadPool, OptError> {
    let num_threads = if workers == 0 {
        std::thread::available_parallelism()
            .map(usize::from)
            .unwrap_or(4)
    } else {
        workers
    };
    rayon::ThreadPoolBuilder::new()
        .num_threads(num_threads)
        .build()
        .map_err(|e| OptError::Sim(format!("Failed to build Rayon thread pool: {e}")))
}

/// Run a batch sweep across multiple seeds concurrently using Rayon.
pub fn run_parallel_batch(cfg: &BatchRolloutConfig) -> Result<BatchReport, OptError> {
    if cfg.seeds.is_empty() {
        return Err(OptError::Sim(
            "BatchRolloutConfig.seeds must not be empty".into(),
        ));
    }

    let spec =
        SimRobotSpec::discover(&cfg.project_root).map_err(|e| OptError::Sim(e.to_string()))?;
    let binary = build_host_sim_binary(&cfg.project_root)?;
    let pool = build_rayon_pool(cfg.workers)?;
    let empty_env = BTreeMap::new();

    let outcomes: Vec<RolloutOutcome> = pool.install(|| {
        cfg.seeds
            .par_iter()
            .map(|&seed| {
                let jitter = if cfg.pose_jitter_m > 0.0 || cfg.heading_jitter_rad > 0.0 {
                    Some(pose_jitter_for_seed(
                        seed,
                        cfg.pose_jitter_m,
                        cfg.heading_jitter_rad,
                    ))
                } else {
                    None
                };
                let req = SingleRolloutRequest {
                    binary: &binary,
                    project_root: &cfg.project_root,
                    field_id: &cfg.field_id,
                    route: &cfg.route,
                    duration_s: cfg.duration_s,
                    seed,
                    pose_jitter: jitter,
                    physics_params: None,
                    params_file: None,
                    save_log_path: None,
                    env_overrides: &empty_env,
                    robot_spec: Some(&spec),
                };
                run_single_rollout(&req)
            })
            .collect::<Result<Vec<_>, OptError>>()
    })?;

    Ok(summarize_batch(&outcomes, &cfg.field_id, &cfg.route))
}

fn summarize_batch(outcomes: &[RolloutOutcome], field_id: &str, route: &str) -> BatchReport {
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
        success_rate: goal::success_rate(outcomes),
        total_runs,
        completed_runs,
        completion_rate,
        mean_duration_s,
        mean_score,
        outcomes: outcomes.to_vec(),
    }
}
