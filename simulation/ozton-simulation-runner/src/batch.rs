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

mod completion;
pub mod progress;
pub use completion::rollout_duration;
mod goal;
mod inputs;
use inputs::Inputs;
use ozton_analysis::log;
use ozton_log::Decoder;
use ozton_simulator::{
    FieldRegistry, PhysicsParams, ScoreRecord, SensorKind, SimRng, SimRobotSpec,
    competition::RunMode,
    protocol::{
        CMD_QUIT, FrameDecoder, MSG_OZLOG, MSG_SCORE, MSG_TRUTH, TruthSnapshot, encode_frame,
    },
};
use rayon::prelude::*;
use serde::Deserialize;

use crate::{BatchReport, BatchRolloutConfig, RolloutEvent, RolloutOutcome, RunError};

static UNIQUE_SEQ: AtomicU64 = AtomicU64::new(1);

mod rollout;
pub use rollout::{SingleRolloutRequest, run_single_rollout};
mod scoring;
pub use scoring::extract_competition_score;
mod capture;
mod ranges;
use capture::analyze_rollout_capture;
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
pub fn run_parallel_batch(cfg: &BatchRolloutConfig) -> Result<BatchReport, RunError> {
    jobs::Plan::batch(cfg.clone()).wait(None)
}

pub fn run_draft_batch(
    cfg: &BatchRolloutConfig,
    profiles: &ozton_simulator::behavior::Library,
    fidelity: ozton_simulator::SimFidelity,
    start: ozton_simulator::launch::Start,
) -> Result<BatchReport, RunError> {
    let mut plan = jobs::Plan::batch(cfg.clone());
    plan.draft = Some((fidelity, start));
    plan.wait(Some(profiles))
}

fn summarize_batch(
    features: crate::HostFeatures,
    inputs: serde_json::Value,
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
