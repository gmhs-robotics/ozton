use std::path::{Path, PathBuf};

use ozton_simulation_runner::{
    batch::{
        jobs::{self, Logs, Plan, Route},
        MAX_SEEDS,
    },
    BatchReport, BatchRolloutConfig, RolloutOutcome, UncertaintyConfig,
};
use ozton_simulator::{SimRng, SimRobotSpec};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use super::{sweep, Options};
use crate::{execute::Arguments, WorkspaceError};

#[derive(Deserialize, Serialize, schemars::JsonSchema)]
#[serde(untagged)]
pub enum Selection {
    Label(String),
    Binding(Binding),
}

#[derive(Deserialize, Serialize, schemars::JsonSchema, Default)]
#[serde(deny_unknown_fields)]
pub struct Binding {
    label: String,
    setup: Option<String>,
    alliance: Option<String>,
    side: Option<String>,
    placement: Option<String>,
    start_pose: Option<[f64; 3]>,
    field: Option<String>,
}

fn default_route_for_spec(spec: &SimRobotSpec) -> String {
    if spec.start_poses.contains_key("default") {
        return "default".into();
    }
    if let Some(first) = spec.start_poses.keys().next() {
        return first.clone();
    }
    "default".into()
}

fn selects_autonomous_route(mode: Option<&str>) -> bool {
    !matches!(mode, Some("driver" | "disabled" | "driver_skills"))
}

fn resolve_sync_target(
    root: &Path,
    input: &Value,
    mode: Option<&str>,
) -> Result<(SimRobotSpec, Route), WorkspaceError> {
    let spec = SimRobotSpec::discover(root)?;
    let requested = input
        .arg::<Option<String>>("route")?
        .filter(|label| !label.is_empty());
    let binding = selects_autonomous_route(mode).then(|| jobs::Choice {
        setup: "auto".into(),
        alliance: "blue".into(),
        side: "right".into(),
    });
    let label = requested.unwrap_or_else(|| {
        if binding.is_some() {
            String::new()
        } else {
            default_route_for_spec(&spec)
        }
    });
    let placement = (binding.is_some() && !spec.start_poses.contains_key(&label))
        .then(|| default_route_for_spec(&spec))
        .filter(|key| spec.start_poses.contains_key(key));
    let route = Route {
        label,
        field: input["field"].as_str().unwrap_or("auto").into(),
        placement,
        pose: None,
        binding,
    };
    Ok((spec, route))
}

fn variation(
    input: &Value,
    readiness: bool,
) -> Result<(Option<UncertaintyConfig>, [f64; 2]), WorkspaceError> {
    let uncertainty = input
        .arg::<Option<UncertaintyConfig>>("uncertainty")?
        .or_else(|| readiness.then(UncertaintyConfig::default));
    let defaults = if let Some(config) = uncertainty {
        config.validate()?;
        [
            UncertaintyConfig::JITTER_MM,
            UncertaintyConfig::HEADING_JITTER_DEG,
        ]
    } else {
        [0., 0.]
    };
    let jitter = [
        input
            .arg::<Option<f64>>("jitter_mm")?
            .unwrap_or(defaults[0]),
        input
            .arg::<Option<f64>>("heading_jitter_deg")?
            .unwrap_or(defaults[1]),
    ];
    if !jitter.into_iter().all(|v| v.is_finite() && v >= 0.) {
        return Err("Position and heading jitter must be finite and nonnegative".into());
    }
    Ok((uncertainty, jitter))
}

fn build_submit_plan(root: &Path, input: &Value) -> Result<Plan, WorkspaceError> {
    let kind = input["kind"].as_str().unwrap_or("batch");
    let kind = match kind {
        "single" => "single",
        "batch" => "batch",
        "readiness" => "readiness",
        "optimize_auton" | "sweep" => "optimize_auton",
        _ => return Err("Use single, batch, readiness or optimize_auton".into()),
    };
    let seeds = input.arg::<Option<Vec<u64>>>("seeds")?;
    let count = input.arg::<Option<usize>>("count")?;
    let seed = input.arg::<Option<u64>>("seed")?;
    if seeds.is_some() && (count.is_some() || seed.is_some()) {
        return Err("Use seeds or count and seed".into());
    }
    let count = count.unwrap_or(if kind == "single" { 1 } else { 8 });
    if !(1..=MAX_SEEDS).contains(&count) {
        return Err("Invalid run count".into());
    }
    let seeds = seeds.unwrap_or_else(|| match seed {
        Some(first) => (0..count).map(|i| first.wrapping_add(i as u64)).collect(),
        None => {
            let mut rng = SimRng::new(SimRng::DEFAULT_SEED);
            (0..count).map(|_| rng.next_u64()).collect()
        }
    });
    let selections = input.arg::<Option<Vec<Selection>>>("routes")?;
    if selections.is_some() && input["route"].is_string() {
        return Err("Use route or routes".into());
    }
    let explicit = selections.is_some() || input["route"].is_string();
    let selections = selections.unwrap_or_else(|| {
        vec![Selection::Label(
            input["route"].as_str().unwrap_or("default").into(),
        )]
    });
    let (uncertainty, [jitter_mm, heading_deg]) = variation(input, kind == "readiness")?;
    let runs = seeds
        .len()
        .saturating_mul(selections.len())
        .saturating_mul(if uncertainty.is_some() { 2 } else { 1 });
    if !(1..=MAX_SEEDS).contains(&runs) {
        return Err("Expected 1 to 512 runs including both halves of each pair".into());
    }
    let candidates = sweep::expand(
        input.arg::<Option<_>>("env_overrides")?.unwrap_or_default(),
        input.arg::<Option<_>>("candidates")?.unwrap_or_default(),
        input.arg::<Option<_>>("axes")?.unwrap_or_default(),
        MAX_SEEDS / runs,
    )?;
    if kind == "single" && runs * candidates.len() != 1 {
        return Err("single requires one run".into());
    }
    let mode = Options::parse(input["mode"].as_str().or(Some("auton")))?.mode;
    let direct = selects_autonomous_route(mode.as_deref());

    let mut routes = vec![];
    for selection in selections {
        let b = match selection {
            Selection::Label(label) => Binding {
                label,
                ..Default::default()
            },
            Selection::Binding(b) => b,
        };
        let field = b
            .field
            .or_else(|| input["field"].as_str().map(str::to_owned))
            .unwrap_or_else(|| "auto".into());
        let setup = b.setup.as_deref().unwrap_or("auto");
        let alliance = b.alliance.as_deref().unwrap_or("blue");
        let side = b.side.as_deref().unwrap_or("right");
        if !matches!(setup, "auto" | "match" | "skills")
            || !matches!(alliance, "red" | "blue")
            || !matches!(side, "left" | "right")
            || b.label.trim().is_empty()
            || b.label.len() > 128
        {
            return Err("Invalid route binding".into());
        }
        routes.push(Route {
            // Only the resolver can infer an omitted autonomous label.
            label: if direct && !explicit {
                String::new()
            } else {
                b.label
            },
            field,
            placement: b.placement.or(input.arg("placement")?),
            pose: b.start_pose.or(input.arg("start_pose")?),
            binding: direct.then(|| jobs::Choice {
                setup: setup.into(),
                alliance: alliance.into(),
                side: side.into(),
            }),
        });
    }
    let mut plan = Plan::batch(BatchRolloutConfig {
        project_root: root.into(),
        field_id: routes[0].field.clone(),
        route: routes[0].label.clone(),
        mode,
        timing: None,
        seeds,
        pose_jitter_m: jitter_mm * 0.001,
        heading_jitter_rad: heading_deg.to_radians(),
        workers: input.arg::<Option<usize>>("workers")?.unwrap_or_default(),
        duration_s: input["duration_s"].as_f64().unwrap_or(25.),
    });
    plan.uncertainty = uncertainty;
    plan.routes = routes;
    plan.kind = kind;
    if let Some(label) = input["label"].as_str() {
        plan.label = label.chars().take(100).collect();
    }
    plan.candidates = candidates;
    plan.logs = input
        .arg::<Option<Logs>>("save_logs")?
        .unwrap_or(if kind == "single" {
            Logs::All
        } else {
            Logs::Failures
        });
    plan.physics_overrides = input.arg("physics_params")?;
    Ok(plan)
}

fn build_single_plan(
    root: &Path,
    input: &Value,
    capture_path: PathBuf,
) -> Result<(SimRobotSpec, Plan), WorkspaceError> {
    let duration_s = input.arg::<Option<f64>>("duration_s")?.unwrap_or(25.0);
    ozton_simulation_runner::batch::rollout_duration(duration_s)?;
    let mode = Options::parse(input["mode"].as_str())?.mode;
    let raw_seed = input.arg::<Option<u64>>("seed")?.unwrap_or_default();
    let seed = if raw_seed == 0 {
        SimRng::DEFAULT_SEED
    } else {
        raw_seed
    };
    let (spec, route) = resolve_sync_target(root, input, mode.as_deref())?;

    let mut plan = Plan::batch(BatchRolloutConfig {
        project_root: root.into(),
        field_id: route.field.clone(),
        route: route.label.clone(),
        seeds: vec![seed],
        duration_s,
        pose_jitter_m: 0.,
        heading_jitter_rad: 0.,
        workers: 1,
        mode,
        timing: None,
    });
    plan.kind = "single";
    plan.single_log = Some(capture_path);
    plan.routes = vec![route];
    Ok((spec, plan))
}

fn build_batch_plan(
    root: &Path,
    input: &Value,
) -> Result<(SimRobotSpec, [f64; 2], Plan), WorkspaceError> {
    let duration_s = input.arg::<Option<f64>>("duration_s")?.unwrap_or(25.0);
    let mode = Options::parse(input["mode"].as_str())?.mode;
    let (uncertainty, [jitter_mm, heading_deg]) = variation(input, false)?;
    let workers = input.arg::<Option<usize>>("workers")?.unwrap_or_default();
    let (spec, route) = resolve_sync_target(root, input, mode.as_deref())?;

    let count = input
        .arg::<Option<usize>>("count")?
        .unwrap_or(8)
        .clamp(1, MAX_SEEDS);
    let mut rng = SimRng::new(SimRng::DEFAULT_SEED);
    let seeds: Vec<u64> = (0..count).map(|_| rng.next_u64()).collect();

    let mut plan = Plan::batch(BatchRolloutConfig {
        mode,
        timing: None,
        project_root: root.to_path_buf(),
        field_id: route.field.clone(),
        route: route.label.clone(),
        duration_s,
        seeds,
        pose_jitter_m: jitter_mm * 0.001,
        heading_jitter_rad: heading_deg.to_radians(),
        workers,
    });
    plan.uncertainty = uncertainty;
    plan.routes = vec![route];
    Ok((spec, [jitter_mm, heading_deg], plan))
}

fn format_single_response(
    robot: &str,
    field_id: &str,
    route: &str,
    report: &BatchReport,
    outcome: &RolloutOutcome,
    summary: Value,
) -> Result<Value, WorkspaceError> {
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
        "robot": robot,
        "host_features": report.host_features,
        "inputs": report.inputs,
        "field_id": field_id,
        "route": route,
        "seed": outcome.seed,
        "completed": outcome.completed,
        "success": outcome.success,
        "behavior": outcome.behavior,
        "failed_criteria": outcome.failed_criteria,
        "route_completion_observed": outcome.completed_event.is_some(),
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
            "raw_distance": {"reads": ranges.raw_reads, "in_range": ranges.raw_in_range},
            "localization_range": {
                "accepted": ranges.accepted,
                "rejected": ranges.rejected,
                "inactive": ranges.inactive,
                "other": ranges.other,
                "max_accepted_residual_mm": ranges.max_accepted_residual_mm.map(round1),
                "projected_hits": ranges.projected_hits,
                "out_of_field": (ranges.projected_hits > 0).then_some(ranges.out_of_field),
            },
            "stationary_resets": {
                "observed": ranges.reset_statuses.values().sum::<usize>(),
                "statuses": ranges.reset_statuses,
            },
            "dsr_samples": outcome.dsr_samples,
            "dsr_accepted": outcome.dsr_accepted,
            "dsr_out_of_field": outcome.dsr_out_of_field,
            "dsr_max_residual_mm": outcome.dsr_max_residual_mm.map(round1),
        },
        "events": outcome.events,
        "summary": summary,
    }))
}

fn format_batch_response(
    robot: &str,
    field_id: &str,
    route: &str,
    [jitter_mm, heading_deg]: [f64; 2],
    report: &BatchReport,
) -> Value {
    json!({
        "robot": robot,
        "field_id": field_id,
        "route": route,
        "pose_jitter_mm": jitter_mm,
        "heading_jitter_deg": heading_deg,
        "report": report,
    })
}

pub fn submit(root: &Path, input: &Value) -> Result<Value, WorkspaceError> {
    Ok(build_submit_plan(root, input)?.submit()?)
}

pub fn run_sync(root: &Path, input: &Value) -> Result<Value, WorkspaceError> {
    let (spec, mut plan) = build_single_plan(root, input, PathBuf::new())?;
    let route = if plan.cfg.route.is_empty() {
        "default"
    } else {
        &plan.cfg.route
    };
    let runs_dir =
        crate::project::simulation_directory(root, &crate::project::project_revision(root), route);
    let seed = plan.cfg.seeds.first().ok_or("Missing simulation seed")?;
    let name = crate::capture_name("sim");
    let capture_path = runs_dir.join(format!("{}-seed-{seed}.log", name.trim_end_matches(".log")));
    plan.single_log = Some(capture_path.clone());
    std::fs::create_dir_all(&runs_dir)
        .map_err(|e| format!("Could not create runs directory: {e}"))?;
    let mut report = plan.wait(None)?;
    let outcome = report.outcomes.pop().ok_or("No simulation result")?;
    let summary = crate::log::read(&capture_path)
        .ok()
        .and_then(|s| s.last().map(crate::analysis::summary))
        .unwrap_or_else(|| json!({}));
    let (route, field) = resolved_route(&report)?;
    format_single_response(&spec.name, field, route, &report, &outcome, summary)
}

pub fn batch_sync(root: &Path, input: &Value) -> Result<Value, WorkspaceError> {
    let (spec, jitter, plan) = build_batch_plan(root, input)?;
    let report = plan.wait(None)?;
    let (route, field) = resolved_route(&report)?;
    Ok(format_batch_response(
        &spec.name, field, route, jitter, &report,
    ))
}

fn resolved_route(report: &BatchReport) -> Result<(&str, &str), WorkspaceError> {
    let entry = &report.inputs["routes"][0];
    let route = entry["label"].as_str().ok_or("Missing simulated route")?;
    let field = entry["field"].as_str().ok_or("Missing simulated field")?;
    Ok((route, field))
}

pub fn query(cmd: &str, id: Option<&str>) -> Result<Value, WorkspaceError> {
    match (cmd, id) {
        ("sim-job-status", None) => Ok(json!(jobs::list(None, false))),
        ("sim-job-status", Some(id)) => {
            jobs::status(id, None).ok_or_else(|| "Unknown simulation job".into())
        }
        (_, Some(id)) => jobs::cancel(id).ok_or_else(|| "Unknown simulation job".into()),
        _ => Err("Missing job_id".into()),
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use ozton_simulation_runner::{RangeMetrics, RolloutEvent};

    use super::*;

    fn example_project() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a")
    }

    #[test]
    fn single_and_batch_plans_route_through_shared_job_builder() {
        let single = build_submit_plan(
            Path::new("/tmp/project"),
            &json!({
                "kind": "single",
                "route": "Right Quals",
                "seed": 42,
                "duration_s": 15.0,
                "mode": "auton"
            }),
        )
        .unwrap();
        assert_eq!(single.kind, "single");
        assert_eq!(single.cfg.seeds, vec![42]);
        assert_eq!(single.routes.len(), 1);
        assert_eq!(single.routes[0].label, "Right Quals");
        assert!(single.routes[0].binding.is_some());
        assert!(single.single_log.is_none());
        assert!(matches!(single.logs, Logs::All));

        let batch = build_submit_plan(
            Path::new("/tmp/project"),
            &json!({
                "kind": "batch",
                "count": 4,
                "seed": 100,
                "jitter_mm": 12.5,
                "heading_jitter_deg": 2.0,
                "workers": 2,
                "mode": "coding_skills"
            }),
        )
        .unwrap();
        assert_eq!(batch.kind, "batch");
        assert_eq!(batch.cfg.seeds, vec![100, 101, 102, 103]);
        assert_eq!(batch.cfg.workers, 2);
        assert_eq!(batch.cfg.mode.as_deref(), Some("coding_skills"));
        assert!((batch.cfg.pose_jitter_m - 0.0125).abs() < 1e-12);
        assert!(batch.single_log.is_none());
        assert!(matches!(batch.logs, Logs::Failures));

        assert!(build_submit_plan(
            Path::new("/tmp/project"),
            &json!({"kind": "single", "count": 2})
        )
        .is_err());
        assert!(build_submit_plan(Path::new("/tmp/project"), &json!({"jitter_mm": -1.0})).is_err());
    }

    #[test]
    fn readiness_defaults_and_limits_are_shared_by_job_and_batch_inputs() {
        let root = example_project();
        let ordinary = build_submit_plan(&root, &json!({})).unwrap();
        assert!(ordinary.uncertainty.is_none());
        assert_eq!(ordinary.cfg.pose_jitter_m, 0.);
        let plan = build_submit_plan(&root, &json!({"kind":"readiness"})).unwrap();
        assert_eq!(plan.uncertainty.unwrap().grip_scale, [0.8, 1.1]);
        assert!((plan.cfg.pose_jitter_m - 0.0127).abs() < 1e-12);
        assert_eq!(plan.cfg.heading_jitter_rad, 3_f64.to_radians());
        let input = json!({"jitter_mm":0., "uncertainty":{"imu_scale_error":[-0.01,0.]}});
        let (_, jitter, batch) = build_batch_plan(&root, &input).unwrap();
        assert_eq!(jitter, [0., 3.]);
        assert_eq!(batch.uncertainty.unwrap().imu_scale_error, [-0.01, 0.]);
        for invalid in [
            json!({"kind":"readiness","count":257}),
            json!({"kind":"single","uncertainty":{}}),
            json!({"uncertainty":{"grip_scale":[1.2,0.8]}}),
            json!({"uncertainty":{"battery_resistance_scale":[-0.05,0.1]}}),
            json!({"uncertainty":{"velocity_response_delta_s":[0.1,0.0]}}),
            json!({"uncertainty":{"unexpected":[1,2]}}),
        ] {
            assert!(build_submit_plan(&root, &invalid).is_err(), "{invalid}");
        }
        for (name, tool) in crate::commands::tools()
            .filter(|(name, _)| matches!(name.as_str(), "sim_job_submit" | "sim_batch"))
        {
            let schema = (tool.schema)();
            assert!(schema["properties"].get("uncertainty").is_some(), "{name}");
            let decoded = (tool.decode)(input.as_object().unwrap().clone()).unwrap();
            assert_eq!(decoded["uncertainty"]["grip_scale"], json!([0.8, 1.1]));
        }
    }

    #[test]
    fn sync_plans_preserve_defaults_and_storage_isolation() {
        let project = example_project();
        let capture = project.join("runs/sim-test.log");
        let (spec, single) = build_single_plan(&project, &json!({}), capture.clone()).unwrap();
        assert!(!spec.name.is_empty());
        assert_eq!(single.kind, "single");
        assert_eq!(single.cfg.route, "");
        assert_eq!(single.cfg.field_id, "auto");
        assert_eq!(single.cfg.duration_s, 25.0);
        assert_eq!(single.cfg.seeds, vec![SimRng::DEFAULT_SEED]);
        assert_eq!(single.cfg.workers, 1);
        assert_eq!(single.cfg.mode, None);
        assert_eq!(single.single_log.as_deref(), Some(capture.as_path()));
        assert!(single.routes[0].binding.is_some());

        let (_, explicit_seed) =
            build_single_plan(&project, &json!({"seed": 99, "mode": "match"}), capture).unwrap();
        assert_eq!(explicit_seed.cfg.seeds, vec![99]);
        assert_eq!(explicit_seed.cfg.mode.as_deref(), Some("match"));

        let (_, jitter, batch) = build_batch_plan(
            &project,
            &json!({"count": 0, "jitter_mm": 15.0, "heading_jitter_deg": 3.0, "workers": 2}),
        )
        .unwrap();
        assert_eq!(jitter, [15.0, 3.0]);
        assert_eq!(batch.kind, "batch");
        assert_eq!(batch.cfg.route, "");
        assert_eq!(batch.cfg.field_id, "auto");
        assert_eq!(batch.cfg.seeds.len(), 1);
        assert_eq!(batch.cfg.workers, 2);
        assert!((batch.cfg.pose_jitter_m - 0.015).abs() < 1e-12);
        assert!(batch.single_log.is_none());
        assert!(matches!(batch.logs, Logs::Assigned));
        assert!(batch.routes[0].binding.is_some());

        let (_, _, default_batch) = build_batch_plan(&project, &json!({})).unwrap();
        let mut expected_rng = SimRng::new(SimRng::DEFAULT_SEED);
        let expected_seeds: Vec<u64> = (0..8).map(|_| expected_rng.next_u64()).collect();
        assert_eq!(default_batch.cfg.seeds, expected_seeds);

        assert!(build_batch_plan(&project, &json!({"jitter_mm": -0.5})).is_err());
    }

    #[test]
    fn sync_responses_preserve_script_json_fields_and_rounding() {
        let mut reset_statuses = BTreeMap::new();
        reset_statuses.insert("ok".into(), 2);
        let outcome = RolloutOutcome {
            trial: None,
            behavior: None,
            success: Some(true),
            failed_criteria: vec![],
            seed: 42,
            completed: true,
            duration_s: 10.5,
            execution_s: Some(9.25),
            max_loc_error_mm: Some(12.34),
            mean_loc_error_mm: Some(4.56),
            max_heading_error_deg: Some(1.236),
            max_step_jump_mm: 2.34,
            max_slip_mps: 0.456,
            yaw_reversals: 1,
            collision_time_s: 0.126,
            dsr_samples: 5,
            dsr_accepted: 4,
            dsr_out_of_field: 1,
            dsr_max_residual_mm: Some(8.76),
            ranges: Some(RangeMetrics {
                raw_reads: 10,
                raw_in_range: 8,
                accepted: 6,
                rejected: 1,
                inactive: 1,
                other: 0,
                max_accepted_residual_mm: Some(3.46),
                projected_hits: 7,
                out_of_field: 1,
                reset_statuses,
            }),
            final_pose: Some([1.2346, -0.5674, 89.96]),
            completed_event: Some("done".into()),
            events: vec![RolloutEvent {
                t_s: Some(1.0),
                source: "route".into(),
                message: "done".into(),
            }],
            score: None,
            log_path: Some(PathBuf::from("/tmp/runs/sim-1.log")),
            stop_reason: None,
        };
        let report = BatchReport {
            readiness: None,
            inputs: json!({"mode": "auton"}),
            host_features: None,
            success_rate: Some(1.0),
            total_runs: 1,
            completed_runs: 1,
            completion_rate: 1.0,
            mean_duration_s: 10.5,
            mean_score: 0.0,
            outcomes: vec![outcome.clone()],
        };

        let single = format_single_response(
            "28002A",
            "override_match",
            "default",
            &report,
            &outcome,
            json!({"rows": 12}),
        )
        .unwrap();
        assert_eq!(single["robot"], "28002A");
        assert_eq!(single["field_id"], "override_match");
        assert_eq!(single["route"], "default");
        assert_eq!(single["seed"], 42);
        assert_eq!(single["route_completion_observed"], true);
        assert_eq!(single["inputs"], json!({"mode": "auton"}));
        assert_eq!(single["summary"], json!({"rows": 12}));
        assert_eq!(
            single["final_true_pose"],
            json!({"x_m": 1.235, "y_m": -0.567, "heading_deg": 90.0})
        );
        assert_eq!(single["metrics"]["max_loc_error_mm"], 12.3);
        assert_eq!(single["metrics"]["max_heading_error_deg"], 1.24);
        assert_eq!(single["metrics"]["localization_range"]["out_of_field"], 1);
        assert_eq!(single["metrics"]["stationary_resets"]["observed"], 2);
        assert_eq!(single["metrics"]["dsr_max_residual_mm"], 8.8);

        let batch =
            format_batch_response("28002A", "override_match", "default", [10.0, 2.5], &report);
        assert_eq!(batch["robot"], "28002A");
        assert_eq!(batch["field_id"], "override_match");
        assert_eq!(batch["route"], "default");
        assert_eq!(batch["pose_jitter_mm"], 10.0);
        assert_eq!(batch["heading_jitter_deg"], 2.5);
        assert_eq!(batch["report"]["total_runs"], 1);
        assert_eq!(batch["report"]["outcomes"][0]["seed"], 42);
    }
}
