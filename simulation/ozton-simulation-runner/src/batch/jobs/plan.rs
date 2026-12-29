use super::*;

#[derive(Clone)]
pub struct Route {
    pub label: String,
    pub field: String,
    pub binding: Option<Choice>,
    pub pose: Option<[f64; 3]>,
}

#[derive(Clone, Serialize)]
pub struct Choice {
    pub setup: String,
    pub alliance: String,
    pub side: String,
}

#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Logs {
    None,
    Failures,
    All,
    #[serde(skip)]
    Assigned,
}

pub struct Plan {
    pub cfg: BatchRolloutConfig,
    pub routes: Vec<Route>,
    pub candidates: Vec<BTreeMap<String, String>>,
    pub(super) physics: Option<PhysicsParams>,
    pub physics_overrides: Option<serde_json::Map<String, Value>>,
    pub logs: Logs,
    pub label: String,
    pub kind: &'static str,
    pub single_log: Option<PathBuf>,
    pub draft: Option<(SimFidelity, Start)>,
}
impl Plan {
    pub fn batch(cfg: BatchRolloutConfig) -> Self {
        let label = cfg.route.clone();
        let route = Route {
            label: label.clone(),
            field: cfg.field_id.clone(),
            binding: None,
            pose: None,
        };
        Self {
            cfg,
            routes: vec![route],
            candidates: vec![BTreeMap::new()],
            physics: None,
            physics_overrides: None,
            logs: Logs::Assigned,
            label,
            kind: "batch",
            single_log: None,
            draft: None,
        }
    }
    pub(super) fn total(&self) -> usize {
        self.cfg
            .seeds
            .len()
            .saturating_mul(self.candidates.len())
            .saturating_mul(self.routes.len())
    }
    pub(super) fn validate(&self) -> Result<(), RunError> {
        rollout_duration(self.cfg.duration_s)?;
        if !(1..=MAX_SEEDS).contains(&self.total()) {
            return Err(RunError::Sim(format!("Expected 1 to {MAX_SEEDS} rollouts")));
        }
        Ok(())
    }
}
