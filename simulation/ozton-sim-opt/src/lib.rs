//! Headless simulation batches and autonomous parameter optimization.

pub mod batch;
mod host_build;
use std::path::{Path, PathBuf};

pub use batch::{
    AutonCandidateEval, AutonOptConfig, AutonOptReport, ParamAxis, SingleRolloutRequest,
    optimize_auton, pose_jitter_for_seed, run_parallel_batch, run_parallel_batch_with_profiles,
    run_single_rollout,
};
pub use host_build::{build_host_sim_binary, build_host_sim_binary_streaming, check_toolchain};
pub use ozton_analysis::recording;
use ozton_sim_core::{PhysicsParams, ScoreRecord};
use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum OptError {
    #[error(transparent)]
    Simulation(#[from] ozton_sim_core::SimulationError),
    #[error(transparent)]
    Game(#[from] ozton_sim_core::GameError),
    #[error(transparent)]
    Analysis(#[from] ozton_analysis::AnalysisError),
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("Physics parameter serialization error: {0}")]
    Parameters(#[from] serde_json::Error),
    #[error("Simulation error: {0}")]
    Sim(String),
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
    #[serde(default)]
    pub behavior_stress: bool,
    #[serde(default)]
    pub mode: Option<String>,
    #[serde(default)]
    pub timing: Option<ozton_sim_core::competition::MatchTiming>,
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
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub behavior: Option<ozton_sim_core::behavior::Report>,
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
    pub score: Option<ScoreRecord>,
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

fn save_physics_params(path: &Path, params: &PhysicsParams) -> Result<(), OptError> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent)?;
    }
    let json = serde_json::to_string_pretty(params)?;
    std::fs::write(path, json)?;
    Ok(())
}
