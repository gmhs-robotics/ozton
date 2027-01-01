//! One scheduler for desktop drafts and approved workspace clients.
use std::sync::{Arc, Mutex};

use ozton_analysis::deploy::CancellationToken;
use ozton_simulator::{SimFidelity, behavior::Library, launch::Start};
use serde::Serialize;
use serde_json::{Value, json};

use super::*;
mod binary;
mod budget;
mod catalog;
mod history;
pub(super) mod live;
mod physics;
mod plan;
mod prepare;
mod resolve;
pub(super) use resolve::hold_for_route;
mod results;
mod snapshot;
mod worker;
pub use binary::{Binary, PreparedBinary, prepare as prepare_binary};
pub use budget::{capacity, try_worker};
pub use catalog::{Routine, routes, select_and_start};
use history::Job;
pub use history::{cancel, cancel_scoped, list, status, watch};
pub use plan::{Choice, Logs, Plan, Route, validate_parameters};

impl Plan {
    pub fn submit(self) -> Result<Value, RunError> {
        if self.single_log.is_some() {
            return Err(RunError::Sim(
                "Asynchronous jobs must use isolated storage".into(),
            ));
        }
        self.validate()?;
        let job = Job::register(&self)?;
        let response = json!({"job_id":job.id,"total_runs":self.total(),"state":"queued"});
        let task = job.clone();
        std::thread::Builder::new()
            .name(format!("simulation-{}", job.id))
            .spawn(move || {
                let _ = self.run(&task, None, false);
            })
            .inspect_err(|e| job.finish(Some(e.to_string())))?;
        Ok(response)
    }

    pub fn wait(self, profiles: Option<&Library>) -> Result<BatchReport, RunError> {
        self.validate()?;
        let job = Job::register(&self)?;
        self.run(&job, profiles, true)
    }

    fn run(
        mut self,
        job: &Job,
        profiles: Option<&Library>,
        retain: bool,
    ) -> Result<BatchReport, RunError> {
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            self.execute(job, profiles, retain)
        }))
        .unwrap_or_else(|_| Err(RunError::Sim("Simulation worker panicked".into())));
        job.finish(result.as_ref().err().map(ToString::to_string));
        result
    }

    fn execute(
        &mut self,
        job: &Job,
        profiles: Option<&Library>,
        retain: bool,
    ) -> Result<BatchReport, RunError> {
        check(&job.cancel)?;
        let build = prepare_binary(&job.root, &job.cancel, false, |_| {})?;
        let binary = &build.binary;
        let prepared = self.prepare(job, profiles, binary, &build.routes)?;
        let cfg = &self.cfg;
        job.data.lock().unwrap().results.inputs = prepared.metadata.clone();
        check(&job.cancel)?;
        let progress =
            (self.kind == "batch" && self.routes.len() == 1 && self.candidates.len() == 1)
                .then(|| progress::Progress::start(cfg, self.total()));
        let lanes = if cfg.workers == 0 {
            capacity()
        } else {
            cfg.workers.min(capacity())
        }
        .min(self.total());
        let next = std::sync::atomic::AtomicUsize::new(0);
        let worker = worker::Context {
            job,
            prepared: &prepared,
            binary,
            plan: self,
            progress,
        };
        let run_lane = || {
            let mut runs = Vec::new();
            loop {
                check(&job.cancel)?;
                let index = next.fetch_add(1, Ordering::Relaxed);
                if index >= self.total() {
                    break;
                }
                let result = worker.run(index).inspect_err(|_| {
                    next.store(self.total(), Ordering::Relaxed);
                })?;
                if retain {
                    runs.push((index, result));
                }
            }
            Ok(runs)
        };
        // Keep the coordinator off the shared pool. A worker joining a nested
        // parallel iterator can start an unrelated job and delay completion
        // of this one even after its last rollout has finished.
        let mut lanes = (0..lanes).map(|_| Ok(Vec::new())).collect::<Vec<_>>();
        budget::pool()?.in_place_scope_fifo(|scope| {
            for lane in &mut lanes {
                scope.spawn_fifo(|_| *lane = run_lane());
            }
        });
        let results = lanes.into_iter().collect::<Result<Vec<_>, RunError>>()?;
        let mut runs = results.into_iter().flatten().collect::<Vec<_>>();
        runs.sort_unstable_by_key(|r| r.0);
        let readiness = job.data.lock().unwrap().results.readiness;
        Ok(summarize_batch(
            binary.features.clone(),
            prepared.metadata,
            readiness,
            &runs.into_iter().map(|r| r.1).collect::<Vec<_>>(),
            &cfg.field_id,
            &cfg.route,
        ))
    }
}

fn failed(o: &RolloutOutcome) -> bool {
    !o.completed || o.success == Some(false)
}
pub(super) fn check(cancel: &CancellationToken) -> Result<(), RunError> {
    if cancel.is_cancelled() {
        Err(RunError::Sim("Simulation cancelled".into()))
    } else {
        Ok(())
    }
}

#[cfg(test)]
mod tests;
