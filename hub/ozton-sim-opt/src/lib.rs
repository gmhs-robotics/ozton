//! Physical parameter calibration against real robot logs and headless parallel
//! simulation runner for autonomous robustness and parameter optimization.

pub mod batch;
pub mod calibrate;
mod host_build;
pub mod recording;

use std::path::{Path, PathBuf};

pub use batch::{
    AutonCandidateEval, AutonOptConfig, AutonOptReport, ParamAxis, SingleRolloutRequest,
    optimize_auton, pose_jitter_for_seed, run_parallel_batch, run_single_rollout,
};
pub use calibrate::{calibrate_from_logs, calibrate_from_sessions};
pub use host_build::build_host_sim_binary;
use ozton_sim_core::{PhysicsParams, ScoreBreakdown};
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
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RolloutEvent {
    pub t_s: Option<f64>,
    pub source: String,
    pub message: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RolloutOutcome {
    #[serde(default)]
    pub success: Option<bool>,
    #[serde(default)]
    pub failed_criteria: Vec<String>,
    pub seed: u64,
    pub completed: bool,
    pub duration_s: f64,
    pub max_loc_error_mm: Option<f64>,
    #[serde(default)]
    pub mean_loc_error_mm: Option<f64>,
    #[serde(default)]
    pub max_heading_error_deg: Option<f64>,
    #[serde(default)]
    pub max_step_jump_mm: f64,
    #[serde(default)]
    pub max_slip_mps: f64,
    #[serde(default)]
    pub yaw_reversals: u32,
    pub collision_time_s: f64,
    #[serde(default)]
    pub dsr_samples: usize,
    #[serde(default)]
    pub dsr_accepted: usize,
    #[serde(default)]
    pub dsr_out_of_field: usize,
    #[serde(default)]
    pub dsr_max_residual_mm: f64,
    #[serde(default)]
    pub final_pose: Option<[f64; 3]>,
    #[serde(default)]
    pub completed_event: Option<String>,
    #[serde(default)]
    pub events: Vec<RolloutEvent>,
    pub score: Option<ScoreBreakdown>,
    pub log_path: Option<PathBuf>,
    pub stop_reason: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BatchReport {
    #[serde(default)]
    pub success_rate: Option<f64>,
    pub total_runs: usize,
    pub completed_runs: usize,
    pub completion_rate: f64,
    pub mean_duration_s: f64,
    pub mean_score: f64,
    pub outcomes: Vec<RolloutOutcome>,
}

pub fn save_calibrated_params(path: &Path, params: &PhysicsParams) -> Result<(), OptError> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent)?;
    }
    let json =
        serde_json::to_string_pretty(params).map_err(|e| OptError::Calibration(e.to_string()))?;
    std::fs::write(path, json)?;
    Ok(())
}
