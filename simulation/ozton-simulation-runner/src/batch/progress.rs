//! Process-local batch progress for the companion v1 contract (`GET /v1/status`
//! `batches` and paginated `GET /v1/batches/{id}/{offset}`).
//!
//! Kept separate from `batch::jobs::HISTORY` because companion v1 requires
//! distinct semantics that cannot safely share the general job queue:
//! - Independent 8-batch retention (`RECENT_BATCHES`) so non-batch jobs
//!   (`single`, `optimize_auton`, multi-route) never evict recent batch results.
//! - Post-prepare `"running" | "finished" | "error"` lifecycle in start order
//!   (never `"queued"` or reordered on completion).
//! - Verdict-only `passed`/`failed` counts (`success == Some(true/false)`),
//!   leaving `success: None` ungraded even when `!completed`.
//! - Typed `Summary` and 32-item finish-order paginated `Run` payloads without
//!   retaining full recordings.
use std::{
    collections::VecDeque,
    path::{Path, PathBuf},
    sync::Mutex,
};

use serde::Serialize;

use crate::{BatchRolloutConfig, RolloutOutcome};

const RECENT_BATCHES: usize = 8;
const PAGE_SIZE: usize = 32;
static BATCHES: Mutex<VecDeque<Batch>> = Mutex::new(VecDeque::new());

#[derive(Clone, Serialize)]
pub struct Summary {
    id: String,
    route: String,
    field: String,
    state: &'static str,
    total: usize,
    finished: usize,
    passed: usize,
    failed: usize,
}

#[derive(Clone, Serialize)]
pub struct Run {
    id: usize,
    seed: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    trial: Option<crate::Trial>,
    completed: bool,
    success: Option<bool>,
    seconds: f64,
    issues: Vec<String>,
    captures: Option<u32>,
    releases: Option<u32>,
    contacts: Option<u32>,
    pose: Option<[f64; 3]>,
}

struct Batch {
    root: PathBuf,
    summary: Summary,
    runs: Vec<Run>,
}

pub fn summaries(project: &Path) -> Vec<Summary> {
    BATCHES
        .lock()
        .unwrap()
        .iter()
        .filter(|batch| batch.root == project)
        .map(|batch| batch.summary.clone())
        .collect()
}

/// Results are append-only in finish order, so offsets stay stable while workers run.
pub fn results(project: &Path, id: &str, offset: usize) -> Option<Vec<Run>> {
    let batches = BATCHES.lock().unwrap();
    let batch = batches
        .iter()
        .find(|b| b.root == project && b.summary.id == id)?;
    Some(
        batch
            .runs
            .get(offset..)?
            .iter()
            .take(PAGE_SIZE)
            .cloned()
            .collect(),
    )
}

pub(super) struct Progress(String);

impl Progress {
    pub(super) fn start(cfg: &BatchRolloutConfig, total: usize) -> Self {
        let id = super::rollout::next_unique_tag().to_string();
        let mut batches = BATCHES.lock().unwrap();
        batches.push_front(Batch {
            root: cfg.project_root.clone(),
            summary: Summary {
                id: id.clone(),
                route: cfg.route.clone(),
                field: cfg.field_id.clone(),
                state: "running",
                total,
                finished: 0,
                passed: 0,
                failed: 0,
            },
            runs: Vec::new(),
        });
        Self(id)
    }

    pub(super) fn record(&self, index: usize, outcome: &RolloutOutcome) {
        let behavior = outcome.behavior.as_ref();
        let run = Run {
            id: index,
            seed: outcome.seed,
            trial: outcome.trial,
            completed: outcome.completed,
            success: outcome.success,
            seconds: outcome.duration_s,
            issues: outcome
                .failed_criteria
                .iter()
                .chain(&outcome.stop_reason)
                .cloned()
                .collect(),
            captures: behavior.map(|b| b.captures),
            releases: behavior.map(|b| b.releases),
            contacts: behavior.map(|b| b.contacts),
            // Rollout reports use degrees. Companion positions use SI throughout.
            pose: outcome
                .final_pose
                .map(|[x, y, degrees]| [x, y, degrees.to_radians()]),
        };
        let mut batches = BATCHES.lock().unwrap();
        if let Some(batch) = batches.iter_mut().find(|b| b.summary.id == self.0) {
            batch.summary.finished += 1;
            batch.summary.passed += usize::from(run.success == Some(true));
            batch.summary.failed += usize::from(run.success == Some(false));
            batch.runs.push(run);
        }
    }
}

impl Drop for Progress {
    fn drop(&mut self) {
        let mut batches = BATCHES.lock().unwrap();
        if let Some(batch) = batches.iter_mut().find(|b| b.summary.id == self.0) {
            let s = &mut batch.summary;
            s.state = if s.finished == s.total {
                "finished"
            } else {
                "error"
            };
        }
        let mut retained = 0;
        batches.retain(|b| {
            if b.summary.state == "running" {
                return true;
            }
            retained += 1;
            retained <= RECENT_BATCHES
        });
    }
}

#[cfg(test)]
mod tests;
