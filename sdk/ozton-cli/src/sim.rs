//! General-purpose headless 3D physics simulator runner, batch sweep, log calibration,
//! Onshape/placeholder robot spec generators, and competition field registry helpers.

use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
    time::{SystemTime, UNIX_EPOCH},
};

use ozton_sim_core::{FieldRegistry, SimRng, SimRobotSpec};
use ozton_sim_opt::{
    build_host_sim_binary, calibrate_from_logs, run_parallel_batch, run_single_rollout,
    save_calibrated_params, BatchRolloutConfig, CalibrationConfig, SingleRolloutRequest,
};
use serde_json::{json, Value};

fn resolve_field_id(spec: &SimRobotSpec, route: &str, field_opt: Option<&str>) -> String {
    if let Some(f) = field_opt.map(str::trim).filter(|f| !f.is_empty() && !f.eq_ignore_ascii_case("auto")) {
        return if Path::new(f).is_file() {
            std::path::absolute(f).map_or_else(|_| f.to_owned(), |p| p.to_string_lossy().into_owned())
        } else {
            f.to_owned()
        };
    }
    if let Some(field_id) = spec.start_poses.get(route).and_then(|p| p.field_id.clone()) {
        return field_id;
    }
    if route.to_ascii_lowercase().contains("skills") {
        "override_skills".into()
    } else {
        "override_match".into()
    }
}

pub fn default_route_for_project(project_root: &Path) -> String {
    if let Ok(spec) = SimRobotSpec::discover(project_root) {
        if spec.start_poses.contains_key("blue_right") {
            return "blue_right".into();
        }
        if spec.start_poses.contains_key("default") {
            return "default".into();
        }
        if let Some(first) = spec.start_poses.keys().next() {
            return first.clone();
        }
    }
    "blue_right".into()
}

/// Backwards-compatible `run-sim` entrypoint.
pub fn run(
    project_root: &Path,
    route: &str,
    duration_s: f64,
    rebuild: bool,
) -> Result<Value, String> {
    run_with_options(
        project_root,
        route,
        None,
        duration_s,
        SimRng::DEFAULT_SEED,
        rebuild,
    )
}

/// General-purpose single headless rollout (`sim-run`).
pub fn run_with_options(
    project_root: &Path,
    route: &str,
    field_opt: Option<&str>,
    duration_s: f64,
    seed: u64,
    rebuild: bool,
) -> Result<Value, String> {
    if !cfg!(unix) {
        return Err("Physics simulator requires Unix sockets".into());
    }
    if !duration_s.is_finite() {
        return Err("duration must be finite".into());
    }
    let duration_s = duration_s.clamp(1.0, 120.0);
    let seed = if seed == 0 { SimRng::DEFAULT_SEED } else { seed };
    let spec = SimRobotSpec::discover(project_root).map_err(|e| e.to_string())?;
    let field_id = resolve_field_id(&spec, route, field_opt);
    FieldRegistry::resolve(&field_id)?;

    let binary = build_host_sim_binary(project_root, rebuild).map_err(|e| e.to_string())?;

    let stamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis();
    let runs_dir = project_root.join("runs");
    std::fs::create_dir_all(&runs_dir)
        .map_err(|e| format!("Could not create runs directory: {e}"))?;
    let capture_path = runs_dir.join(format!("sim-{stamp}.log"));

    let env_overrides = BTreeMap::new();
    let req = SingleRolloutRequest {
        binary: &binary,
        project_root,
        field_id: &field_id,
        route,
        duration_s,
        seed,
        pose_jitter: None,
        physics_params: None,
        params_file: None,
        save_log_path: Some(&capture_path),
        env_overrides: &env_overrides,
        robot_spec: Some(&spec),
    };
    let outcome = run_single_rollout(&req).map_err(|e| e.to_string())?;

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

    let round1 = |v: f64| (v * 10.0).round() / 10.0;
    let round2 = |v: f64| (v * 100.0).round() / 100.0;

    Ok(json!({
        "robot": spec.name,
        "field_id": field_id,
        "route": route,
        "seed": outcome.seed,
        "completed": outcome.completed,
        "completed_event": outcome.completed_event,
        "stop_reason": outcome.stop_reason,
        "duration_s": round2(outcome.duration_s),
        "log_path": outcome.log_path,
        "final_true_pose": final_pose,
        "score": outcome.score,
        "metrics": {
            "max_loc_error_mm": round1(outcome.max_loc_error_mm),
            "mean_loc_error_mm": round1(outcome.mean_loc_error_mm),
            "max_heading_error_deg": round2(outcome.max_heading_error_deg),
            "max_step_jump_mm": round1(outcome.max_step_jump_mm),
            "max_slip_mps": round2(outcome.max_slip_mps),
            "collision_time_s": round2(outcome.collision_time_s),
            "yaw_reversals": outcome.yaw_reversals,
            "dsr_samples": outcome.dsr_samples,
            "dsr_accepted": outcome.dsr_accepted,
            "dsr_out_of_field": outcome.dsr_out_of_field,
            "dsr_max_residual_mm": round1(outcome.dsr_max_residual_mm),
        },
        "events": outcome.events,
        "summary": summary,
    }))
}

/// Parallel multi-seed simulation batch (`sim-batch`).
pub fn batch(
    project_root: &Path,
    route: &str,
    field_opt: Option<&str>,
    count: usize,
    duration_s: f64,
    jitter_mm: f64,
    workers: usize,
) -> Result<Value, String> {
    if !cfg!(unix) {
        return Err("Physics simulator requires Unix sockets".into());
    }
    let spec = SimRobotSpec::discover(project_root).map_err(|e| e.to_string())?;
    let field_id = resolve_field_id(&spec, route, field_opt);
    FieldRegistry::resolve(&field_id)?;

    let count = count.clamp(1, 512);
    let mut rng = SimRng::new(SimRng::DEFAULT_SEED);
    let seeds: Vec<u64> = (0..count).map(|_| rng.next_u64()).collect();

    let cfg = BatchRolloutConfig {
        project_root: project_root.to_path_buf(),
        field_id: field_id.clone(),
        route: route.to_owned(),
        duration_s: duration_s.clamp(1.0, 120.0),
        seeds,
        pose_jitter_m: (jitter_mm * 0.001).max(0.0),
        heading_jitter_rad: 0.0,
        workers,
        rebuild: true,
    };
    let report = run_parallel_batch(&cfg).map_err(|e| e.to_string())?;
    Ok(json!({
        "robot": spec.name,
        "field_id": field_id,
        "route": route,
        "pose_jitter_mm": jitter_mm.max(0.0),
        "report": report,
    }))
}

/// Calibrate `PhysicsParams` against a real binary `.log` recording (`sim-calibrate`).
pub fn calibrate(
    project_root: &Path,
    log_path: &Path,
    max_iters: usize,
    out_params_json: Option<&Path>,
) -> Result<Value, String> {
    let spec = SimRobotSpec::discover(project_root).map_err(|e| e.to_string())?;
    let cfg = CalibrationConfig {
        max_iterations: max_iters.clamp(1, 2000),
        ..CalibrationConfig::default()
    };
    let report = calibrate_from_logs(&spec, &[log_path.to_path_buf()], &cfg)
        .map_err(|e| e.to_string())?;
    if let Some(out_path) = out_params_json {
        save_calibrated_params(out_path, &report.fitted_params).map_err(|e| e.to_string())?;
    }
    Ok(json!({
        "robot": spec.name,
        "log": log_path,
        "written_params_path": out_params_json.map(PathBuf::from),
        "report": report,
    }))
}

/// Import an Onshape assembly (local JSON snapshot or live Onshape URL via `ONSHAPE_ACCESS_KEY`/`ONSHAPE_SECRET_KEY`)
/// into a `SimRobotSpec` (`sim-import-onshape`).
pub fn import_onshape(source: &str, out_spec_json: Option<&Path>) -> Result<Value, String> {
    let path = Path::new(source);
    let res = if path.is_file() {
        ozton_sim_onshape::import_assembly_json(path).map_err(|e| e.to_string())?
    } else if source.starts_with("http://") || source.starts_with("https://") {
        let cfg = ozton_sim_onshape::OnshapeConfig::from_env().map_err(|e| e.to_string())?;
        let onshape_ref =
            ozton_sim_onshape::OnshapeRef::parse_url(source).map_err(|e| e.to_string())?;
        let out_dir = out_spec_json.and_then(Path::parent);
        ozton_sim_onshape::import_from_onshape(&cfg, &onshape_ref, None, out_dir)
            .map_err(|e| e.to_string())?
    } else {
        return Err(format!("Onshape assembly JSON file not found: {source}"));
    };
    if let Some(out_path) = out_spec_json {
        if let Some(parent) = out_path.parent() {
            if !parent.as_os_str().is_empty() {
                let _ = std::fs::create_dir_all(parent);
            }
        }
        res.spec.write_json(out_path).map_err(|e| e.to_string())?;
    }
    Ok(json!({
        "source": source,
        "written_spec_path": out_spec_json.map(PathBuf::from),
        "report": res.report,
        "spec": res.spec,
    }))
}

/// Generate a built-in placeholder VEX V5 robot spec (`sim-placeholder`).
pub fn placeholder(template: &str, out_spec_json: Option<&Path>) -> Result<Value, String> {
    let res = ozton_sim_onshape::placeholder_assembly(template);
    if let Some(out_path) = out_spec_json {
        if let Some(parent) = out_path.parent() {
            if !parent.as_os_str().is_empty() {
                let _ = std::fs::create_dir_all(parent);
            }
        }
        res.spec.write_json(out_path).map_err(|e| e.to_string())?;
    }
    Ok(json!({
        "template": template,
        "written_spec_path": out_spec_json.map(PathBuf::from),
        "report": res.report,
        "spec": res.spec,
    }))
}

/// List available competition fields from `FieldRegistry::list_ids()` (`sim-fields`).
pub fn fields() -> Value {
    let entries: Vec<Value> = FieldRegistry::list_ids()
        .iter()
        .map(|&id| match FieldRegistry::resolve(id) {
            Ok((_, spec)) => json!({
                "id": id,
                "spec_id": spec.id,
                "name": spec.name,
                "mode": spec.mode,
                "half_extents_m": spec.half_extents_m,
                "goals": spec.goals.len(),
                "toggles": spec.toggles.len(),
                "pieces": spec.pieces.len(),
            }),
            Err(err) => json!({
                "id": id,
                "error": err,
            }),
        })
        .collect();
    json!({
        "fields": entries,
    })
}
