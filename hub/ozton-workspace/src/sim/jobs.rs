use std::path::Path;

use ozton_simulation_runner::{
    batch::{
        jobs::{self, Logs, Plan, Route},
        MAX_SEEDS,
    },
    BatchRolloutConfig,
};
use ozton_simulator::SimRng;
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

fn build_plan(root: &Path, input: &Value) -> Result<Plan, WorkspaceError> {
    let kind = input["kind"].as_str().unwrap_or("batch");
    let kind = match kind {
        "single" => "single",
        "batch" => "batch",
        "optimize_auton" | "sweep" => "optimize_auton",
        _ => return Err("Use single, batch or optimize_auton".into()),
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
    let runs = seeds.len().saturating_mul(selections.len());
    if !(1..=MAX_SEEDS).contains(&runs) {
        return Err("Expected 1 to 512 route and seed combinations".into());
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
    let direct = !matches!(
        mode.as_deref(),
        Some("driver" | "disabled" | "driver_skills")
    );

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
    let pose_jitter_m = input["jitter_mm"].as_f64().unwrap_or_default() * 0.001;
    let heading_jitter_rad = input["heading_jitter_deg"]
        .as_f64()
        .unwrap_or_default()
        .to_radians();
    if pose_jitter_m < 0. || heading_jitter_rad < 0. {
        return Err("Jitter must be nonnegative".into());
    }
    let mut plan = Plan::batch(BatchRolloutConfig {
        project_root: root.into(),
        field_id: routes[0].field.clone(),
        route: routes[0].label.clone(),
        mode,
        timing: None,
        seeds,
        pose_jitter_m,
        heading_jitter_rad,
        workers: input.arg::<Option<usize>>("workers")?.unwrap_or_default(),
        duration_s: input["duration_s"].as_f64().unwrap_or(25.),
    });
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

pub fn submit(root: &Path, input: &Value) -> Result<Value, WorkspaceError> {
    Ok(build_plan(root, input)?.submit()?)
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
    use super::*;

    #[test]
    fn single_and_batch_plans_route_through_shared_job_builder() {
        let single = build_plan(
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
        assert!(matches!(single.logs, Logs::All));

        let batch = build_plan(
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
        assert!(matches!(batch.logs, Logs::Failures));

        assert!(build_plan(
            Path::new("/tmp/project"),
            &json!({"kind": "single", "count": 2})
        )
        .is_err());
        assert!(build_plan(Path::new("/tmp/project"), &json!({"jitter_mm": -1.0})).is_err());
    }
}
