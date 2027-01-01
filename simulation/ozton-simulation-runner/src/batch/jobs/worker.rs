use super::*;

pub(super) struct Context<'a> {
    pub job: &'a Job,
    pub plan: &'a Plan,
    pub prepared: &'a prepare::Prepared,
    pub binary: &'a Binary,
    pub progress: Option<progress::Progress>,
}

impl Context<'_> {
    pub fn run(&self, index: usize) -> Result<RolloutOutcome, RunError> {
        let job = self.job;
        let _permit = budget::acquire(&job.cancel)?;
        let frozen = self.prepared;
        frozen.model.verify(self.binary)?;
        check(&job.cancel)?;
        let plan = self.plan;
        let cfg = &plan.cfg;
        let plan::RunInputs {
            selection,
            candidate,
            seed,
            jitter,
            trial,
        } = plan.run_inputs(index);
        let route = &plan.routes[selection];
        let parameters = &plan.candidates[candidate];
        {
            let mut data = job.data.lock().unwrap();
            check(&job.cancel)?;
            data.state = "running";
            data.start.get_or_insert_with(|| {
                (
                    Instant::now(),
                    SystemTime::now()
                        .duration_since(UNIX_EPOCH)
                        .unwrap_or_default()
                        .as_millis(),
                )
            });
            data.workers.insert(
                index,
                live::Worker {
                    index,
                    selection,
                    seed,
                    route: route.label.clone(),
                    field: route.field.clone(),
                    candidate,
                    trial,
                    frame: None,
                    watched: None,
                    pose: None,
                    seconds: None,
                },
            );
        }
        let sample =
            |truth: TruthSnapshot, scene: Option<Arc<ozton_simulator::protocol::LiveScene>>| {
                let mut data = job.data.lock().unwrap();
                let Some(worker) = data.workers.get_mut(&index) else {
                    return false;
                };
                worker.pose = Some([truth.x_m, truth.y_m, truth.heading_rad]);
                worker.seconds = Some(truth.time_us as f64 * 1e-6);
                if scene.is_some() {
                    worker.frame = scene;
                }
                worker
                    .watched
                    .is_some_and(|t| t.elapsed() < Duration::from_secs(2))
            };
        let monitor = live::Monitor {
            cancel: &job.cancel,
            trial,
            route,
            binding: route.binding.as_ref(),
            parameters,
            sample: &sample,
        };
        let mut env = frozen.env.clone();
        let save = match plan.logs {
            Logs::Assigned => !frozen.inputs.profiles.assigned(&route.label).is_empty(),
            Logs::None => false,
            _ => true,
        };
        // Saved job replays need the body poses sent with display telemetry.
        if matches!(plan.logs, Logs::Assigned) && plan.single_log.is_none() {
            env.insert("OZTON_SIM_DISPLAY".into(), "0".into());
        }
        let log = plan.single_log.clone().or_else(|| {
            save.then(|| {
                ozton_analysis::project::simulation_directory(
                    &job.root,
                    &self.binary.revision,
                    &route.label,
                )
                .join(format!("batch-{}", job.id))
                .join(format!("{index:04}-{seed}.log"))
            })
        });
        let req = SingleRolloutRequest {
            binary: &self.binary.path,
            project_root: frozen.model.root(),
            field_id: &route.field,
            route: &route.label,
            duration_s: cfg.duration_s,
            seed,
            pose_jitter: jitter,
            physics_params: frozen.params.as_ref(),
            params_file: None,
            save_log_path: log.as_deref(),
            env_overrides: &env,
            robot_spec: Some(&frozen.model.spec),
        };
        let result = rollout::run_rollout(
            &req,
            &frozen.inputs,
            plan.draft.map(|(_, s)| s),
            plan.project_card(job.root.as_path()),
            Some(&monitor),
        );
        job.data.lock().unwrap().workers.remove(&index);
        if result.is_err()
            && let Some(path) = log.filter(|p| p.is_file())
        {
            job.data.lock().unwrap().results.logs.push(path);
        }
        let mut outcome = result.map_err(|error| match trial {
            Some(trial) => RunError::Sim(format!(
                "Run {index}, seed {seed}, selection {selection}, candidate {candidate}, {}: {error}",
                json!(trial)
            )),
            None => error,
        })?;
        outcome.trial = trial;
        if matches!(plan.logs, Logs::Failures)
            && !failed(&outcome)
            && let Some(path) = outcome.log_path.take()
        {
            std::fs::remove_file(&path)?;
            let trace = ozton_simulator::behavior::Trace::path(&path);
            if trace.try_exists()? {
                std::fs::remove_file(trace)?;
            }
        }
        if let Some(progress) = &self.progress {
            progress.record(index, &outcome);
        }
        job.data
            .lock()
            .unwrap()
            .results
            .record(index, selection, candidate, plan, jitter, &outcome);
        Ok(outcome)
    }
}
