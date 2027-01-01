//! One scheduler for desktop drafts and approved workspace clients.
use std::sync::{Arc, Mutex};

use ozton_analysis::deploy::CancellationToken;
use ozton_simulator::{SimFidelity, behavior::Library, launch::Start};
use serde::Serialize;
use serde_json::{Value, json};

use super::*;
mod binary;
mod budget {
    //! The process pool bounds threads. Advisory locks also cover independent headless hosts.
    use std::{
        fs::{File, TryLockError},
        sync::LazyLock,
    };

    use super::*;

    pub fn capacity() -> usize {
        static LIMIT: LazyLock<usize> = LazyLock::new(|| {
            let cpus = std::thread::available_parallelism()
                .map(usize::from)
                .unwrap_or(1);
            std::env::var("OZTON_SIM_WORKERS")
                .ok()
                .and_then(|s| s.parse::<usize>().ok())
                .filter(|&n| n > 0)
                .unwrap_or_else(|| cpus.saturating_sub(2).max(1))
                .min(MAX_SEEDS)
        });
        *LIMIT
    }

    pub(super) fn pool() -> Result<&'static rayon::ThreadPool, RunError> {
        static POOL: LazyLock<Result<rayon::ThreadPool, String>> = LazyLock::new(|| {
            rayon::ThreadPoolBuilder::new()
                .num_threads(capacity())
                .thread_name(|i| format!("sim-worker-{i}"))
                .build()
                .map_err(|e| e.to_string())
        });
        POOL.as_ref().map_err(|e| RunError::Sim(e.clone()))
    }

    fn try_slot(dir: &Path, limit: usize) -> std::io::Result<Option<File>> {
        std::fs::create_dir_all(dir)?;
        for i in 0..limit {
            let file = File::options()
                .read(true)
                .write(true)
                .create(true)
                .truncate(false)
                .open(dir.join(format!("sim-{i}.lock")))?;
            match file.try_lock() {
                Ok(()) => return Ok(Some(file)),
                Err(TryLockError::WouldBlock) => continue,
                Err(TryLockError::Error(e)) => return Err(e),
            }
        }
        Ok(None)
    }

    /// Hold the returned guard until the interactive simulator exits.
    pub fn try_worker() -> std::io::Result<Option<File>> {
        try_slot(&ozton_analysis::paths::runtime_dir(), capacity())
    }

    pub(super) fn acquire(cancel: &CancellationToken) -> Result<File, RunError> {
        loop {
            check(cancel)?;
            if let Some(file) = try_worker()? {
                return Ok(file);
            }
            std::thread::sleep(Duration::from_millis(25));
        }
    }

    #[test]
    fn independent_callers_share_slots() -> std::io::Result<()> {
        let root = tempfile::tempdir()?;
        let a = try_slot(root.path(), 2)?;
        let b = try_slot(root.path(), 2)?;
        assert!(a.is_some() && b.is_some() && try_slot(root.path(), 2)?.is_none());
        drop(a);
        assert!(try_slot(root.path(), 2)?.is_some());
        Ok(())
    }
}
mod catalog;
mod history;
pub(super) mod live {
    use ozton_simulator::protocol::{CMD_SAMPLE_SCENE, LiveScene};

    use super::*;

    #[derive(Serialize)]
    pub(super) struct Worker {
        pub index: usize,
        pub selection: usize,
        pub route: String,
        pub field: String,
        pub seed: u64,
        pub candidate: usize,
        #[serde(skip_serializing_if = "Option::is_none")]
        pub trial: Option<crate::Trial>,
        #[serde(skip)]
        pub frame: Option<Arc<LiveScene>>,
        #[serde(skip)]
        pub watched: Option<Instant>,
        pub seconds: Option<f64>,
        pub pose: Option<[f64; 3]>,
    }

    pub(crate) struct Monitor<'a> {
        pub cancel: &'a CancellationToken,
        pub trial: Option<crate::Trial>,
        pub route: &'a Route,
        pub parameters: &'a BTreeMap<String, String>,
        pub sample: &'a dyn Fn(TruthSnapshot, Option<Arc<LiveScene>>) -> bool,
    }

    /// Only request expensive CAD frames while the companion is following this worker.
    #[derive(Default)]
    pub(crate) struct Sampler {
        last: Option<Instant>,
        watched: bool,
    }

    impl Sampler {
        pub fn tick(
            &mut self,
            truth: TruthSnapshot,
            monitor: &Monitor<'_>,
            stream: &mut impl Write,
        ) {
            if self.last.is_none_or(|t| {
                t.elapsed()
                    >= if self.watched {
                        Duration::from_secs_f64(1. / 60.)
                    } else {
                        Duration::from_millis(150)
                    }
            }) {
                self.last = Some(Instant::now());
                self.watched = (monitor.sample)(truth, None);
                if self.watched {
                    let _ = stream.write_all(&encode_frame(CMD_SAMPLE_SCENE, &[]));
                }
            }
        }
    }
}
mod physics {
    use ozton_simulator::components::chassis;

    use super::*;

    /// Resolve requested defaults on top of the calibrated model. The chassis
    /// component owns the link subtraction and CAD inertia used by Rapier.
    pub(super) fn resolve(
        plan: &Plan,
        spec: &SimRobotSpec,
        settings: &ozton_simulator::launch::Settings,
    ) -> Result<(PhysicsParams, Value), RunError> {
        let mut physics = json!(spec.physics);
        let mut sources = serde_json::Map::new();
        for key in physics.as_object().into_iter().flat_map(|p| p.keys()) {
            sources.insert(key.clone(), json!("project_model"));
        }
        if let Some(overrides) = &plan.physics_overrides {
            for (key, v) in overrides {
                if physics.get(key).is_none() {
                    return Err(RunError::Sim(format!("Unknown physics parameter {key}")));
                }
                physics[key] = v.clone();
                sources.insert(key.clone(), json!("job_override"));
            }
        }
        let mut p: PhysicsParams = serde_json::from_value(physics)?;
        let fidelity = settings.fidelity(p.fidelity)?;
        if p.fidelity != fidelity {
            sources.insert("fidelity".into(), json!("environment"));
            p.fidelity = fidelity;
        }
        if let Some((fidelity, _)) = plan.draft {
            p.fidelity = fidelity;
            sources.insert("fidelity".into(), json!("session"));
        }
        if p.mass_kg <= 0. || p.inertia_diag_kg_m2.iter().any(|&x| x <= 0.) {
            return Err(RunError::Sim("Invalid simulation physics parameter".into()));
        }
        let balance = chassis::balance(spec, p);
        let requested = |key: &str| {
            plan.physics_overrides
                .as_ref()
                .is_some_and(|m| m.contains_key(key))
        };
        if requested("mass_kg") && balance.mass_clamped {
            return Err(RunError::Sim(
                "mass_kg leaves too little chassis mass after subtracting moving links".into(),
            ));
        }
        if requested("inertia_diag_kg_m2") {
            if balance.inertia_from_cad {
                return Err(RunError::Sim("Articulated chassis inertia is derived from CAD and cannot be overridden by inertia_diag_kg_m2".into()));
            }
            let mut moments = p.inertia_diag_kg_m2;
            moments.sort_by(f64::total_cmp);
            if moments[2] > moments[0] + moments[1] {
                return Err(RunError::Sim(
                    "Principal moments violate the inertia triangle inequality".into(),
                ));
            }
        }
        let props = balance.properties;
        if !props.local_com.is_finite()
            || !props.principal_inertia().is_finite()
            || props.mass() <= 0.
        {
            return Err(RunError::Sim(
                "Unrepresentable chassis mass properties".into(),
            ));
        }
        let mut effective = json!(p);
        if balance.inertia_from_cad {
            effective["inertia_diag_kg_m2"] = json!(props.principal_inertia().to_array());
            sources.insert(
                "inertia_diag_kg_m2".into(),
                json!("cad_chassis_scaled_by_mass"),
            );
        }
        Ok((
            p,
            json!({
                "requested":plan.physics_overrides,"effective":effective,"sources":sources,
                "chassis":{"mass_kg":props.mass(),"com_local_m":props.local_com.to_array(),
                    "inertia_diag_kg_m2":props.principal_inertia().to_array()}
            }),
        ))
    }
}
mod plan;
mod prepare {
    use snapshot::Snapshot;

    use super::*;

    pub(super) struct Prepared {
        pub model: Snapshot,
        pub inputs: Inputs,
        pub env: BTreeMap<String, String>,
        pub params: Option<PhysicsParams>,
        pub metadata: Value,
    }

    impl Plan {
        pub(super) fn prepare(
            &mut self,
            job: &Job,
            profiles: Option<&Library>,
            binary: &Binary,
            routes: &[Routine],
        ) -> Result<Prepared, RunError> {
            let mut model = Snapshot::capture(&job.root)?;
            check(&job.cancel)?;
            for route in &mut self.routes {
                route.resolve(model.game, &model.spec, routes)?;
            }
            binary.verify_project(&job.root)?;
            self.cfg.route.clone_from(&self.routes[0].label);
            self.cfg.field_id.clone_from(&self.routes[0].field);
            let settings = ozton_simulator::launch::Settings::from_environment();
            let mut env = BTreeMap::new();
            if self.draft.is_none() {
                for key in ["OZTON_SIM_ALLIANCE", "OZTON_SIM_START_POSE"] {
                    if let Some(value) = settings.get(key) {
                        env.insert(key.into(), value.to_owned());
                    }
                }
            }
            for key in [
                "OZTON_SIM_TIMING",
                "OZTON_SIM_SD_DIRECTORY",
                "OZTON_SIM_VERBOSE",
            ] {
                if let Some(value) = settings.get(key) {
                    env.insert(key.into(), value.to_owned());
                }
            }
            if let Some(script) = settings
                .get("OZTON_SIM_CONTROLLER_SCRIPT")
                .filter(|s| !s.trim().is_empty())
            {
                env.insert(
                    "OZTON_SIM_CONTROLLER_SCRIPT".into(),
                    model.freeze_script(&job.root.join(script.trim()))?,
                );
            }
            env.insert(
                "OZTON_SIM_MODE".into(),
                self.cfg
                    .mode
                    .clone()
                    .or_else(|| settings.get("OZTON_SIM_MODE").map(str::to_owned))
                    .unwrap_or_else(|| "auton".into()),
            );
            if let Some(timing) = self.cfg.timing {
                env.insert("OZTON_SIM_TIMING".into(), serde_json::to_string(&timing)?);
            }
            let inputs = Inputs::load(
                &job.root,
                model.game,
                profiles,
                self.routes.iter().map(|r| &r.label),
                |key| env.get(key).cloned(),
            )?;
            let (params, physics) = physics::resolve(self, &model.spec, &settings)?;
            if let Some(config) = self.uncertainty
                && (model.spec.components.wheels.values().any(|wheel| {
                    !(wheel.foam_grip_scale.unwrap_or(1.) * config.grip_scale[1]).is_finite()
                }) || model.spec.components.imus.values().any(|imu| {
                    let baseline = imu.scale_error.unwrap_or_default();
                    config.imu_scale_error.iter().any(|error| {
                        let gain = (1. + baseline).mul_add(*error, baseline);
                        !gain.is_finite() || gain <= -1.
                    })
                }))
            {
                return Err(RunError::Sim(
                    "Uncertainty range is invalid for the resolved physics".into(),
                ));
            }
            let timing = match inputs.mode {
                RunMode::Match(timing) => Some(timing),
                _ => None,
            };
            let metadata = json!({
                "executable_sha256":binary.sha256, "host_features":binary.features,
                "model_sha256":model.hashes, "game":inputs.game, "goals":inputs.goals,
                "behaviors":inputs.profiles,"routes":self.routes,"mode":env["OZTON_SIM_MODE"],
                "timing":timing,"duration_s":self.cfg.duration_s, "seeds":self.cfg.seeds,
                "pose_jitter_m":self.cfg.pose_jitter_m, "heading_jitter_rad":self.cfg.heading_jitter_rad,
                "candidates":self.candidates,"physics":physics,"uncertainty":self.uncertainty,
                "start_pose_default":env.get("OZTON_SIM_START_POSE"),"alliance_default":env.get("OZTON_SIM_ALLIANCE"),
                "draft_start":self.draft.map(|(_,s)|json!({"pose":s.pose,"alliance":s.alliance}))
            });
            Ok(Prepared {
                params: (self.uncertainty.is_some() || params != model.spec.physics)
                    .then_some(params),
                model,
                inputs,
                env,
                metadata,
            })
        }
    }
}
mod resolve;
pub(super) use resolve::hold_for_route;
mod results;
mod snapshot {
    //! Freeze only the project inputs used by the SDK. Never copy project code,
    //! live recordings, credentials or the SD directory into a worker.
    use std::fs;

    use ozton_simulator::{RobotCadBundle, games::ProjectGame};

    use super::*;

    pub(super) struct Snapshot {
        dir: tempfile::TempDir,
        pub hashes: BTreeMap<PathBuf, String>,
        pub game: ProjectGame,
        pub spec: SimRobotSpec,
    }

    impl Snapshot {
        pub fn capture(root: &Path) -> Result<Self, RunError> {
            let dir = tempfile::tempdir()?;
            let game = ProjectGame::read(root)?;
            let bundle = RobotCadBundle::load_from_project(root)
                .map_err(|e| RunError::Sim(e.to_string()))?;
            let mut hashes = BTreeMap::new();
            let robot = PathBuf::from("robot.ozton");
            let manifest = PathBuf::from("Cargo.toml");
            let setup = PathBuf::from(ozton_simulator::spec::SETUP_FILE);
            fs::write(
                dir.path().join(&manifest),
                format!(
                    "[package]\nname='snapshot'\n[package.metadata.ozton]\ngame='{}'\n",
                    game.id()
                ),
            )?;
            fs::copy(&bundle.document_path, dir.path().join(&robot))?;
            bundle
                .save_setup(dir.path())
                .map_err(|e| RunError::Sim(e.to_string()))?;
            for path in [manifest, robot, setup] {
                let file = dir.path().join(&path);
                if file.try_exists()? {
                    hashes.insert(path, binary::digest(&file)?);
                }
            }
            let spec = RobotCadBundle::load_from_project(dir.path())
                .and_then(|bundle| bundle.compile_for_project(dir.path()))
                .map_err(|error| RunError::Sim(error.to_string()))?;
            Ok(Self {
                dir,
                hashes,
                game,
                spec,
            })
        }

        pub fn freeze_script(&mut self, source: &Path) -> Result<String, RunError> {
            let target = self.root().join("controller.json");
            fs::copy(source, &target)?;
            self.hashes
                .insert("controller.json".into(), binary::digest(&target)?);
            Ok(target.to_string_lossy().into_owned())
        }

        pub fn root(&self) -> &Path {
            self.dir.path()
        }

        pub fn verify(&self, binary: &Binary) -> Result<(), RunError> {
            binary.verify()?;
            for (path, expected) in &self.hashes {
                if binary::digest(&self.root().join(path))? != *expected {
                    return Err(RunError::Sim(format!(
                        "Simulation input changed: {}",
                        path.display()
                    )));
                }
            }
            Ok(())
        }
    }
}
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
