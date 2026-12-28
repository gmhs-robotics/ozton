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
pub mod progress;
pub use completion::rollout_duration;
mod goal;
use ozton_analysis::log;
use ozton_log::Decoder;
use ozton_sim_core::{
    FieldRegistry, PhysicsParams, ScoreRecord, SensorKind, SimRng, SimRobotSpec,
    competition::RunMode,
    protocol::{
        CMD_QUIT, FrameDecoder, MSG_BODIES, MSG_DISPLAY, MSG_JOINTS, MSG_OZLOG, MSG_PIECES,
        MSG_SCORE, MSG_STATS, MSG_TRUTH, TruthSnapshot, decode_joints, decode_score, decode_stats,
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

fn build_rayon_pool(workers: usize, tasks: usize) -> Result<rayon::ThreadPool, OptError> {
    let num_threads = if workers == 0 {
        std::thread::available_parallelism()
            .map(usize::from)
            .unwrap_or(4)
    } else {
        workers
    };
    rayon::ThreadPoolBuilder::new()
        .num_threads(num_threads.min(tasks))
        .build()
        .map_err(|e| OptError::Sim(format!("Failed to build Rayon thread pool: {e}")))
}

/// Run a batch sweep across multiple seeds concurrently using Rayon.
pub fn run_parallel_batch(cfg: &BatchRolloutConfig) -> Result<BatchReport, OptError> {
    let profiles = ozton_sim_core::behavior::Library::load(&cfg.project_root)?;
    run_batch(cfg, &profiles, false, None)
}

/// Run all seeds with one validated snapshot of the caller's behavior library.
pub fn run_parallel_batch_with_profiles(
    cfg: &BatchRolloutConfig,
    profiles: &ozton_sim_core::behavior::Library,
) -> Result<BatchReport, OptError> {
    run_batch(cfg, profiles, true, None)
}

/// Run the selected physics settings on every seed. Parallel workers have no shared writable SD.
pub fn run_batch_with_fidelity(
    cfg: &BatchRolloutConfig,
    profiles: &ozton_sim_core::behavior::Library,
    fidelity: ozton_sim_core::SimFidelity,
) -> Result<BatchReport, OptError> {
    run_batch(cfg, profiles, true, Some(fidelity))
}

fn run_batch(
    cfg: &BatchRolloutConfig,
    profiles: &ozton_sim_core::behavior::Library,
    require_draft_support: bool,
    fidelity: Option<ozton_sim_core::SimFidelity>,
) -> Result<BatchReport, OptError> {
    profiles.validate_route(&cfg.route)?;
    rollout_duration(cfg.duration_s)?;
    if cfg.seeds.is_empty() {
        return Err(OptError::Sim(
            "BatchRolloutConfig.seeds must not be empty".into(),
        ));
    }

    let progress = progress::Progress::start(cfg);
    let spec =
        SimRobotSpec::discover(&cfg.project_root).map_err(|e| OptError::Sim(e.to_string()))?;
    let binary = build_host_sim_binary(&cfg.project_root)?;
    let pool = build_rayon_pool(cfg.workers, cfg.seeds.len())?;
    let mut env = BTreeMap::new();
    if let Some(f) = fidelity {
        env.insert("OZTON_SIM_FIDELITY".into(), serde_json::to_string(&f)?);
    }
    if let Some(mode) = &cfg.mode {
        env.insert("OZTON_SIM_MODE".into(), mode.clone());
    }
    if let Some(timing) = cfg.timing {
        env.insert("OZTON_SIM_TIMING".into(), serde_json::to_string(&timing)?);
    }
    if cfg.behavior_stress {
        env.insert("OZTON_SIM_BEHAVIOR_STRESS".into(), "1".into());
    }
    let captures = if profiles.assigned(&cfg.route).is_empty() {
        None
    } else {
        env.insert("OZTON_SIM_DISPLAY".into(), "0".into());
        let dir = cfg
            .project_root
            .join("runs")
            .join(format!("batch-{}", rollout::next_unique_tag()));
        std::fs::create_dir_all(&dir)?;
        Some(dir)
    };

    let outcomes: Vec<RolloutOutcome> = pool.install(|| {
        cfg.seeds
            .par_iter()
            .enumerate()
            .map(|(index, &seed)| {
                let jitter = if cfg.pose_jitter_m > 0.0 || cfg.heading_jitter_rad > 0.0 {
                    Some(pose_jitter_for_seed(
                        seed,
                        cfg.pose_jitter_m,
                        cfg.heading_jitter_rad,
                    ))
                } else {
                    None
                };
                let log = captures
                    .as_ref()
                    .map(|dir| dir.join(format!("{index}-{seed}.log")));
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
                    save_log_path: log.as_deref(),
                    env_overrides: &env,
                    robot_spec: Some(&spec),
                };
                rollout::run_rollout(&req, profiles, require_draft_support, false)
                    .inspect(|outcome| progress.record(index, outcome))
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
