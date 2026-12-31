use super::*;

#[derive(Default)]
pub(super) struct Results {
    pub inputs: Value,
    pub runs: Vec<Value>,
    pub passed: usize,
    pub readiness: Option<crate::Readiness>,
    pending: BTreeMap<usize, bool>,
    pub failed: usize,
    reasons: BTreeMap<String, usize>,
    pub logs: Vec<PathBuf>,
    ranks: BTreeMap<(usize, usize), Rank>,
}
#[derive(Default, Serialize)]
struct Rank {
    route: String,
    selection: usize,
    field: String,
    start_pose: Option<[f64; 3]>,
    #[serde(flatten)]
    binding: Option<Choice>,
    candidate: usize,
    params: BTreeMap<String, String>,
    runs: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    readiness: Option<crate::Readiness>,
    passed: usize,
    failed: usize,
    mean_score: Option<f64>,
    #[serde(skip)]
    scores: usize,
}
impl Results {
    pub fn record(
        &mut self,
        index: usize,
        selection: usize,
        candidate: usize,
        plan: &Plan,
        jitter: Option<(f64, f64, f64)>,
        o: &RolloutOutcome,
    ) {
        let route = &plan.routes[selection];
        let rank = self
            .ranks
            .entry((selection, candidate))
            .or_insert_with(|| Rank {
                route: route.label.clone(),
                selection,
                field: route.field.clone(),
                start_pose: route.pose,
                binding: route.binding.clone(),
                candidate,
                params: plan.candidates[candidate].clone(),
                ..Default::default()
            });
        if let Some(trial) = o.trial {
            let summary = self.readiness.get_or_insert_default();
            let route_summary = rank.readiness.get_or_insert_default();
            // A stopped run fails. A completed run without assertions is ungraded.
            let verdict = if o.completed { o.success } else { Some(false) };
            if let Some(passed) = verdict {
                if let Some(other) = self.pending.remove(&trial.pair_id) {
                    let (nominal, perturbed) = if trial.perturbed() {
                        (other, passed)
                    } else {
                        (passed, other)
                    };
                    summary.record(nominal, perturbed);
                    route_summary.record(nominal, perturbed);
                } else {
                    self.pending.insert(trial.pair_id, passed);
                }
            }
        }
        rank.runs += 1;
        if o.success == Some(true) && o.completed {
            rank.passed += 1;
            self.passed += 1;
        }
        if failed(o) {
            rank.failed += 1;
            self.failed += 1;
            for reason in o.failed_criteria.iter().chain(&o.stop_reason) {
                *self.reasons.entry(reason.clone()).or_default() += 1;
            }
        }
        let points = o
            .score
            .as_ref()
            .map(|score| match (&route.binding, score.mode) {
                (Some(choice), ozton_simulator::MatchMode::HeadToHead) => {
                    f64::from(score.points_for_route(&choice.alliance))
                }
                _ => extract_competition_score(Some(score), &route.field, &route.label),
            });
        if let Some(score) = points {
            rank.scores += 1;
            let mean = rank.mean_score.get_or_insert(0.);
            *mean += (score - *mean) / rank.scores as f64;
        }
        if let Some(log) = &o.log_path {
            self.logs.push(log.clone());
        }
        let behavior = o.behavior.as_ref();
        let mut run = json!({
            "id": index, "candidate": candidate, "selection": selection,
            "seed": o.seed, "route": route.label, "field": route.field,
            "completed": o.completed, "success": o.success, "seconds": o.duration_s, "execution_s": o.execution_s,
            "log_path": o.log_path, "pose_jitter": jitter, "points": points,
            "issues": o.failed_criteria.iter().chain(&o.stop_reason).collect::<Vec<_>>(),
            "pose": o.final_pose.map(|[x,y,h]| [x,y,h.to_radians()]),
            "contacts": behavior.map(|b| b.contacts),
            "releases": behavior.map(|b| b.releases),
            "captures": behavior.map(|b| b.captures)
        });
        if let Some(trial) = o.trial {
            run["trial"] = json!(trial);
        }
        self.runs.push(run);
    }

    fn ranked(&self) -> Vec<&Rank> {
        let mut ranks: Vec<_> = self.ranks.values().collect();
        ranks.sort_by(|a, b| {
            (b.passed * a.runs)
                .cmp(&(a.passed * b.runs))
                .then((a.failed * b.runs).cmp(&(b.failed * a.runs)))
                .then_with(|| {
                    b.mean_score
                        .partial_cmp(&a.mean_score)
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
        });
        ranks
    }
    pub fn best(&self) -> Value {
        self.ranked().first().map_or(Value::Null, |r| {
            json!({
                "route": r.route, "selection": r.selection, "candidate": r.candidate,
                "passed": r.passed, "runs": r.runs, "mean_score": r.mean_score
            })
        })
    }
    pub fn detail(&self, v: &mut Value) {
        v["inputs"] = self.inputs.clone();
        v["runs"] = json!(self.runs);
        v["leaderboard"] = json!(self.ranked());
        v["failure_counts"] = json!(self.reasons);
        v["saved_logs"] = json!(self.logs);
    }
}
