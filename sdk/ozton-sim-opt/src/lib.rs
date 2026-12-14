//! Physical parameter calibration against real robot logs and headless parallel
//! simulation runner for autonomous robustness and parameter optimization.

use std::path::{Path, PathBuf};

use ozton_sim_core::{PhysicsParams, ScoreBreakdown, SimRobotSpec};
use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum OptError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("Calibration error: {0}")]
    Calibration(String),
    #[error("Simulation error: {0}")]
    Sim(String),
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CalibrationConfig {
    pub max_iterations: usize,
    pub holdout_fraction: f64,
    pub seed: u64,
}

impl Default for CalibrationConfig {
    fn default() -> Self {
        Self {
            max_iterations: 120,
            holdout_fraction: 0.25,
            seed: 0x2800_2A00_CAFE_BABE,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CalibrationReport {
    pub initial_params: PhysicsParams,
    pub fitted_params: PhysicsParams,
    pub train_rmse_before: f64,
    pub train_rmse_after: f64,
    pub holdout_rmse_before: f64,
    pub holdout_rmse_after: f64,
    pub samples_used: usize,
    pub iterations: usize,
    pub notes: Vec<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BatchRolloutConfig {
    pub project_root: PathBuf,
    pub field_id: String,
    pub route: String,
    pub duration_s: f64,
    pub seeds: Vec<u64>,
    pub pose_jitter_m: f64,
    pub heading_jitter_rad: f64,
    pub workers: usize,
    pub rebuild: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RolloutOutcome {
    pub seed: u64,
    pub completed: bool,
    pub duration_s: f64,
    pub max_loc_error_mm: f64,
    pub collision_time_s: f64,
    pub score: Option<ScoreBreakdown>,
    pub log_path: Option<PathBuf>,
    pub stop_reason: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BatchReport {
    pub total_runs: usize,
    pub completed_runs: usize,
    pub completion_rate: f64,
    pub mean_duration_s: f64,
    pub mean_score: f64,
    pub outcomes: Vec<RolloutOutcome>,
}

/// Calibrate `PhysicsParams` against one or more real robot binary `.log` recordings.
pub fn calibrate_from_logs(
    spec: &SimRobotSpec,
    _log_paths: &[PathBuf],
    _cfg: &CalibrationConfig,
) -> Result<CalibrationReport, OptError> {
    Ok(CalibrationReport {
        initial_params: spec.physics,
        fitted_params: spec.physics,
        train_rmse_before: 0.0,
        train_rmse_after: 0.0,
        holdout_rmse_before: 0.0,
        holdout_rmse_after: 0.0,
        samples_used: 0,
        iterations: 0,
        notes: vec!["Calibration scaffold initialized".into()],
    })
}

/// Run a single headless rollout or batch sweep across multiple seeds/configs in parallel.
pub fn run_parallel_batch(_cfg: &BatchRolloutConfig) -> Result<BatchReport, OptError> {
    Ok(BatchReport {
        total_runs: 0,
        completed_runs: 0,
        completion_rate: 0.0,
        mean_duration_s: 0.0,
        mean_score: 0.0,
        outcomes: Vec::new(),
    })
}

pub fn save_calibrated_params(path: &Path, params: &PhysicsParams) -> Result<(), OptError> {
    let json = serde_json::to_string_pretty(params)
        .map_err(|e| OptError::Calibration(e.to_string()))?;
    std::fs::write(path, json)?;
    Ok(())
}
