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
        // Interleave routes and candidates within each common seed.
        let selection = index % plan.routes.len();
        let route = &plan.routes[selection];
        let group = index / plan.routes.len();
        let candidate = group % plan.candidates.len();
        let seed = cfg.seeds[group / plan.candidates.len()];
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
                job.root
                    .join("runs")
                    .join(format!("batch-{}", job.id))
                    .join(format!("{index}-{seed}.log"))
            })
        });
        let jitter = (cfg.pose_jitter_m > 0. || cfg.heading_jitter_rad > 0.)
            .then(|| pose_jitter_for_seed(seed, cfg.pose_jitter_m, cfg.heading_jitter_rad));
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
            plan.single_log.as_ref().map(|_| job.root.as_path()),
            Some(&monitor),
        );
        job.data.lock().unwrap().workers.remove(&index);
        if result.is_err()
            && let Some(path) = log.filter(|p| p.is_file())
        {
            job.data.lock().unwrap().results.logs.push(path);
        }
        let mut outcome = result?;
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
