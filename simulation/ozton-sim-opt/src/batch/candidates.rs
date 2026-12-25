use super::*;

/// Axis specification for autonomous parameter sweeps and optimization.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ParamAxis {
    pub env_var: String,
    pub min: f64,
    pub max: f64,
    pub steps: usize,
}

/// Configuration for parallel autonomous parameter optimization.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AutonOptConfig {
    pub project_root: PathBuf,
    pub field_id: String,
    pub route: String,
    pub duration_s: f64,
    #[serde(default)]
    pub axes: Vec<ParamAxis>,
    #[serde(default)]
    pub candidates: Vec<BTreeMap<String, String>>,
    pub seeds: Vec<u64>,
    pub pose_jitter_m: f64,
    pub heading_jitter_rad: f64,
    pub workers: usize,
    #[serde(default)]
    pub physics_params: Option<PhysicsParams>,
}

/// Aggregated evaluation of one candidate parameter set across robustness seeds.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AutonCandidateEval {
    #[serde(default)]
    pub success_rate: Option<f64>,
    pub candidate_index: usize,
    pub params: BTreeMap<String, String>,
    pub mean_objective: f64,
    pub completion_rate: f64,
    pub mean_score: f64,
    pub mean_duration_s: f64,
    pub mean_collision_time_s: f64,
    pub outcomes: Vec<RolloutOutcome>,
}

/// Ranked leaderboard and optimal parameter set from `optimize_auton`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AutonOptReport {
    pub best_params: BTreeMap<String, String>,
    pub best_objective: f64,
    pub total_evaluations: usize,
    pub leaderboard: Vec<AutonCandidateEval>,
}

/// Expand `ParamAxis` grids and explicit candidate maps into concrete env-var maps.
pub fn expand_param_candidates(
    axes: &[ParamAxis],
    explicit: &[BTreeMap<String, String>],
) -> Vec<BTreeMap<String, String>> {
    let mut out = explicit.to_vec();
    if !axes.is_empty() {
        let mut grid: Vec<BTreeMap<String, String>> = vec![BTreeMap::new()];
        for axis in axes {
            let steps = axis.steps.max(1);
            let vals: Vec<f64> = if steps == 1 {
                vec![0.5 * (axis.min + axis.max)]
            } else {
                (0..steps)
                    .map(|i| axis.min + (axis.max - axis.min) * (i as f64 / (steps - 1) as f64))
                    .collect()
            };
            let mut next = Vec::with_capacity(grid.len() * vals.len());
            for base in &grid {
                for &v in &vals {
                    let mut m = base.clone();
                    m.insert(axis.env_var.clone(), format!("{v:.6}"));
                    next.push(m);
                }
            }
            grid = next;
        }
        out.extend(grid);
    }
    if out.is_empty() {
        out.push(BTreeMap::new());
    }
    out
}

/// Aggregate per-candidate outcomes across seeds and sort descending by objective.
pub fn rank_candidates(
    candidates: &[BTreeMap<String, String>],
    per_candidate_outcomes: Vec<Vec<RolloutOutcome>>,
    field_id: &str,
    route: &str,
) -> Vec<AutonCandidateEval> {
    let mut evals: Vec<AutonCandidateEval> = candidates
        .iter()
        .zip(per_candidate_outcomes)
        .enumerate()
        .map(|(candidate_index, (params, outcomes))| {
            let n = outcomes.len().max(1) as f64;
            let mean_objective = outcomes
                .iter()
                .map(|o| score_rollout_objective(o, field_id, route))
                .sum::<f64>()
                / n;
            let completion_rate = outcomes.iter().filter(|o| o.completed).count() as f64 / n;
            let mean_score = outcomes
                .iter()
                .map(|o| extract_competition_score(o.score.as_ref(), field_id, route))
                .sum::<f64>()
                / n;
            let mean_duration_s = outcomes.iter().map(|o| o.duration_s).sum::<f64>() / n;
            let mean_collision_time_s =
                outcomes.iter().map(|o| o.collision_time_s).sum::<f64>() / n;

            AutonCandidateEval {
                success_rate: goal::success_rate(&outcomes),
                candidate_index,
                params: params.clone(),
                mean_objective,
                completion_rate,
                mean_score,
                mean_duration_s,
                mean_collision_time_s,
                outcomes,
            }
        })
        .collect();

    evals.sort_by(|a, b| {
        b.success_rate
            .partial_cmp(&a.success_rate)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| b.mean_objective.total_cmp(&a.mean_objective))
            .then_with(|| b.completion_rate.total_cmp(&a.completion_rate))
            .then_with(|| a.mean_duration_s.total_cmp(&b.mean_duration_s))
            .then_with(|| a.candidate_index.cmp(&b.candidate_index))
    });
    evals
}

/// Evaluate candidate parameter sets in parallel across `rayon` and rank by composite objective.
pub fn optimize_auton(cfg: &AutonOptConfig) -> Result<AutonOptReport, OptError> {
    if cfg.seeds.is_empty() {
        return Err(OptError::Sim(
            "AutonOptConfig.seeds must not be empty".into(),
        ));
    }

    let candidates = expand_param_candidates(&cfg.axes, &cfg.candidates);
    let spec =
        SimRobotSpec::discover(&cfg.project_root).map_err(|e| OptError::Sim(e.to_string()))?;
    let binary = build_host_sim_binary(&cfg.project_root)?;
    let tasks: Vec<(usize, u64)> = (0..candidates.len())
        .flat_map(|c_idx| cfg.seeds.iter().map(move |&seed| (c_idx, seed)))
        .collect();
    let total_evaluations = tasks.len();
    let pool = build_rayon_pool(cfg.workers, total_evaluations)?;
    let profiles =
        ozton_sim_core::behavior::Library::load(&cfg.project_root).map_err(OptError::Sim)?;

    let results: Vec<(usize, RolloutOutcome)> = pool.install(|| {
        tasks
            .par_iter()
            .map(|&(c_idx, seed)| {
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
                    physics_params: cfg.physics_params.as_ref(),
                    params_file: None,
                    save_log_path: None,
                    env_overrides: &candidates[c_idx],
                    robot_spec: Some(&spec),
                };
                let outcome = rollout::run_single_rollout_with_profiles(&req, &profiles)?;
                Ok((c_idx, outcome))
            })
            .collect::<Result<Vec<_>, OptError>>()
    })?;

    let mut grouped = vec![Vec::with_capacity(cfg.seeds.len()); candidates.len()];
    for (c_idx, outcome) in results {
        grouped[c_idx].push(outcome);
    }

    let leaderboard = rank_candidates(&candidates, grouped, &cfg.field_id, &cfg.route);
    let best = leaderboard
        .first()
        .ok_or_else(|| OptError::Sim("No candidates evaluated".into()))?;

    Ok(AutonOptReport {
        best_params: best.params.clone(),
        best_objective: best.mean_objective,
        total_evaluations,
        leaderboard,
    })
}
