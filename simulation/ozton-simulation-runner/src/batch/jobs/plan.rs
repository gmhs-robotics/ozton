use super::*;

#[derive(Clone, Debug, Serialize)]
pub struct Route {
    pub label: String,
    pub field: String,
    pub placement: Option<String>,
    pub binding: Option<Choice>,
    pub pose: Option<[f64; 3]>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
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

pub(super) struct RunInputs {
    pub selection: usize,
    pub candidate: usize,
    pub seed: u64,
    pub jitter: Option<(f64, f64, f64)>,
    pub trial: Option<crate::Trial>,
}

pub struct Plan {
    pub cfg: BatchRolloutConfig,
    pub uncertainty: Option<crate::UncertaintyConfig>,
    pub routes: Vec<Route>,
    pub candidates: Vec<BTreeMap<String, String>>,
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
            placement: None,
            binding: None,
            pose: None,
        };
        Self {
            cfg,
            uncertainty: None,
            routes: vec![route],
            candidates: vec![BTreeMap::new()],
            physics_overrides: None,
            logs: Logs::Assigned,
            label,
            kind: "batch",
            single_log: None,
            draft: None,
        }
    }
    pub(super) fn project_card<'a>(&self, root: &'a Path) -> Option<&'a Path> {
        self.single_log.as_ref().map(|_| root)
    }
    pub(super) fn total(&self) -> usize {
        self.cfg
            .seeds
            .len()
            .saturating_mul(self.candidates.len())
            .saturating_mul(self.routes.len())
            .saturating_mul(if self.uncertainty.is_some() { 2 } else { 1 })
    }
    pub(super) fn run_inputs(&self, index: usize) -> RunInputs {
        // Pair adjacent indices so duplicate seed values and out-of-order
        // completions cannot mix trials across routes or candidates.
        let paired = self.uncertainty.is_some();
        let group = if paired { index / 2 } else { index };
        let selection = group % self.routes.len();
        let candidate = group / self.routes.len() % self.candidates.len();
        let seed = self.cfg.seeds[group / self.routes.len() / self.candidates.len()];
        let nominal = paired && index.is_multiple_of(2);
        let jitter =
            (!nominal && (self.cfg.pose_jitter_m > 0. || self.cfg.heading_jitter_rad > 0.)).then(
                || pose_jitter_for_seed(seed, self.cfg.pose_jitter_m, self.cfg.heading_jitter_rad),
            );
        let trial = self.uncertainty.map(|config| crate::Trial {
            pair_id: group,
            pose_jitter: jitter,
            condition: if nominal {
                crate::Condition::Nominal
            } else {
                crate::Condition::Perturbed(config.sample(seed))
            },
        });
        RunInputs {
            selection,
            candidate,
            seed,
            jitter,
            trial,
        }
    }

    pub(super) fn validate(&self) -> Result<(), RunError> {
        rollout_duration(self.cfg.duration_s)?;
        if let Some(config) = self.uncertainty {
            config.validate()?;
            if self.kind == "single" {
                return Err(RunError::Sim("Uncertainty requires a paired batch".into()));
            }
        }
        for parameters in &self.candidates {
            validate_parameters(parameters)?;
        }
        if ![self.cfg.pose_jitter_m, self.cfg.heading_jitter_rad]
            .into_iter()
            .all(|v| v.is_finite() && v >= 0.)
        {
            return Err(RunError::Sim(
                "Jitter must be finite and nonnegative".into(),
            ));
        }
        if !(1..=MAX_SEEDS).contains(&self.total()) {
            return Err(RunError::Sim(format!("Expected 1 to {MAX_SEEDS} rollouts")));
        }
        if self.single_log.is_some() && self.total() != 1 {
            return Err(RunError::Sim(
                "Single-run capture requires exactly one rollout".into(),
            ));
        }
        Ok(())
    }
}

// A submitted parameter must never change the executable, dynamic loader, SD mount or IPC.
pub fn validate_parameters(params: &BTreeMap<String, String>) -> Result<(), RunError> {
    if params.len() > 32
        || params.iter().any(|(key, v)| {
            !key.starts_with("OZTON_PARAM_")
                || key.len() <= 12
                || key.len() > 80
                || !key
                    .bytes()
                    .all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == b'_')
                || v.len() > 256
                || v.contains('\0')
        })
    {
        return Err(RunError::Sim(
            "Use up to 32 OZTON_PARAM_NAME application variables (256 bytes per value)".into(),
        ));
    }
    Ok(())
}
