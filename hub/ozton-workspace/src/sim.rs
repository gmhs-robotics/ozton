//! Headless simulation sessions, batch runs, and competition field selection.

mod catalog;
pub(crate) mod jobs;
pub(crate) mod sweep;
use std::path::Path;

pub use catalog::fields;
use ozton_simulation_runner::{batch::jobs::Plan, run_parallel_batch, BatchRolloutConfig};
use ozton_simulator::{FieldRegistry, SimRng, SimRobotSpec};
use serde_json::{json, Value};

fn resolve_field_id(
    root: &Path,
    spec: &SimRobotSpec,
    route: &str,
    field: Option<&str>,
) -> Result<String, crate::WorkspaceError> {
    let game = ozton_simulator::games::ProjectGame::read(root)?;
    let start = spec
        .start_poses
        .get(route)
        .and_then(|p| p.field_id.as_deref());
    Ok(game.resolve(route, field, start)?.id.into())
}

pub fn default_route_for_project(project_root: &Path) -> String {
    if let Ok(spec) = SimRobotSpec::discover(project_root) {
        if spec.start_poses.contains_key("default") {
            return "default".into();
        }
        if let Some(first) = spec.start_poses.keys().next() {
            return first.clone();
        }
    }
    "default".into()
}

#[derive(Default)]
pub struct Options {
    mode: Option<String>,
}
impl Options {
    pub(crate) fn parse(mode: Option<&str>) -> Result<Self, crate::WorkspaceError> {
        let mode = match mode {
            None | Some("auto") => None,
            Some(
                m @ ("auton" | "driver" | "match" | "disabled" | "coding_skills" | "driver_skills"),
            ) => Some(m.to_string()),
            _ => {
                return Err(
                    "Use auto, auton, driver, match, coding_skills, driver_skills or disabled"
                        .into(),
                );
            }
        };
        Ok(Self { mode })
    }
}

/// General-purpose single headless rollout (`sim-run`).
pub fn run_with_options(
    project_root: &Path,
    route: &str,
    field_opt: Option<&str>,
    duration_s: f64,
    seed: u64,
    options: Options,
) -> Result<Value, crate::WorkspaceError> {
    ozton_simulation_runner::batch::rollout_duration(duration_s)?;
    let seed = if seed == 0 {
        SimRng::DEFAULT_SEED
    } else {
        seed
    };
    let spec = SimRobotSpec::discover(project_root)?;
    let field_id = resolve_field_id(project_root, &spec, route, field_opt)?;
    FieldRegistry::resolve(&field_id)?;

    let runs_dir = project_root.join("runs");
    std::fs::create_dir_all(&runs_dir)
        .map_err(|e| format!("Could not create runs directory: {e}"))?;
    let capture_path = runs_dir.join(crate::capture_name("sim"));

    let mut plan = Plan::batch(BatchRolloutConfig {
        project_root: project_root.into(),
        field_id: field_id.clone(),
        route: route.into(),
        seeds: vec![seed],
        duration_s,
        pose_jitter_m: 0.,
        heading_jitter_rad: 0.,
        workers: 1,
        mode: options.mode,
        timing: None,
    });
    plan.kind = "single";
    plan.single_log = Some(capture_path.clone());
    let mut report = plan.wait(None)?;
    let outcome = report.outcomes.pop().ok_or("No simulation result")?;

    let summary = crate::log::read(&capture_path)
        .ok()
        .and_then(|s| s.last().map(crate::analysis::summary))
        .unwrap_or_else(|| json!({}));

    let final_pose = outcome.final_pose.map(|[x_m, y_m, heading_deg]| {
        json!({
            "x_m": (x_m * 1000.0).round() / 1000.0,
            "y_m": (y_m * 1000.0).round() / 1000.0,
            "heading_deg": (heading_deg * 10.0).round() / 10.0,
        })
    });

    let ranges = outcome.ranges.as_ref().ok_or("Range metrics unavailable")?;
    let round1 = |v: f64| (v * 10.0).round() / 10.0;
    let round2 = |v: f64| (v * 100.0).round() / 100.0;

    Ok(json!({
        "robot": spec.name,
        "host_features":report.host_features,
        "inputs":report.inputs,
        "field_id": field_id,
        "route": route,
        "seed": outcome.seed,
        "completed": outcome.completed,
        "success":outcome.success,
        "behavior":outcome.behavior,
        "failed_criteria":outcome.failed_criteria,
        "route_completion_observed":outcome.completed_event.is_some(),
        "completed_event": outcome.completed_event,
        "stop_reason": outcome.stop_reason,
        "duration_s": outcome.duration_s,
        "execution_s": outcome.execution_s,
        "log_path": outcome.log_path,
        "final_true_pose": final_pose,
        "score": outcome.score,
        "metrics": {
            "max_loc_error_mm": outcome.max_loc_error_mm.map(round1),
            "mean_loc_error_mm": outcome.mean_loc_error_mm.map(round1),
            "max_heading_error_deg": outcome.max_heading_error_deg.map(round2),
            "max_step_jump_mm": round1(outcome.max_step_jump_mm),
            "max_slip_mps": round2(outcome.max_slip_mps),
            "collision_time_s": round2(outcome.collision_time_s),
            "yaw_reversals": outcome.yaw_reversals,
            "raw_distance":{"reads":ranges.raw_reads,"in_range":ranges.raw_in_range},
            "localization_range":{"accepted":ranges.accepted,"rejected":ranges.rejected,"inactive":ranges.inactive,"other":ranges.other,
                "max_accepted_residual_mm":ranges.max_accepted_residual_mm.map(round1),
                "projected_hits":ranges.projected_hits,"out_of_field":(ranges.projected_hits>0).then_some(ranges.out_of_field)},
            "stationary_resets":{"observed":ranges.reset_statuses.values().sum::<usize>(),"statuses":ranges.reset_statuses},
            "dsr_samples": outcome.dsr_samples,
            "dsr_accepted": outcome.dsr_accepted,
            "dsr_out_of_field": outcome.dsr_out_of_field,
            "dsr_max_residual_mm": outcome.dsr_max_residual_mm.map(round1),
        },
        "events": outcome.events,
        "summary": summary,
    }))
}

/// Parallel multi-seed simulation batch (`sim-batch`).
#[allow(clippy::too_many_arguments)]
pub fn batch(
    project_root: &Path,
    route: &str,
    field_opt: Option<&str>,
    count: usize,
    duration_s: f64,
    [jitter_mm, heading_deg]: [f64; 2],
    workers: usize,
    options: Options,
) -> Result<Value, crate::WorkspaceError> {
    let spec = SimRobotSpec::discover(project_root)?;
    let field_id = resolve_field_id(project_root, &spec, route, field_opt)?;
    FieldRegistry::resolve(&field_id)?;

    if ![jitter_mm, heading_deg]
        .into_iter()
        .all(|v| v.is_finite() && v >= 0.)
    {
        return Err("position and heading jitter must be finite and nonnegative".into());
    }
    let count = count.clamp(1, ozton_simulation_runner::batch::MAX_SEEDS);
    let mut rng = SimRng::new(SimRng::DEFAULT_SEED);
    let seeds: Vec<u64> = (0..count).map(|_| rng.next_u64()).collect();

    let cfg = BatchRolloutConfig {
        mode: options.mode,
        timing: None,
        project_root: project_root.to_path_buf(),
        field_id: field_id.clone(),
        route: route.to_owned(),
        duration_s,
        seeds,
        pose_jitter_m: (jitter_mm * 0.001).max(0.0),
        heading_jitter_rad: heading_deg.to_radians(),
        workers,
    };
    let report = run_parallel_batch(&cfg)?;
    Ok(json!({
        "robot": spec.name,
        "field_id": field_id,
        "route": route,
        "pose_jitter_mm": jitter_mm,
        "heading_jitter_deg": heading_deg,
        "report": report,
    }))
}
