//! Startup settings passed to the host SDK over standard input.

use std::{
    collections::BTreeMap,
    fs::{File, TryLockError},
    io::{self, Seek, SeekFrom},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::OnceLock,
};

use serde::{Deserialize, Serialize};

pub use crate::components::Perturbation;

#[derive(Deserialize, Serialize)]
pub struct SimLaunchOverrides {
    pub physics: crate::PhysicsParams,
    pub perturbation: Option<Perturbation>,
}

impl SimLaunchOverrides {
    pub fn apply(self, robot: &mut crate::SimRobotSpec) {
        robot.physics = self.physics;
        if let Some(sample) = self.perturbation {
            robot.perturb(sample);
        }
    }
}

#[derive(Default, Deserialize, Serialize)]
pub struct Settings {
    values: BTreeMap<String, String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    worker_budget: Option<WorkerBudget>,
}

pub const PHYSICS_THREADS_SETTING: &str = "OZTON_SIM_PHYSICS_THREADS";

#[derive(Clone, Deserialize, Serialize)]
pub struct WorkerBudget {
    directory: PathBuf,
    capacity: usize,
}

static WORKER_BUDGET: OnceLock<WorkerBudget> = OnceLock::new();

impl WorkerBudget {
    /// Register the same budget that will already hold one slot for each child.
    pub fn launcher(directory: &Path, capacity: usize) -> io::Result<&'static Self> {
        if let Some(budget) = WORKER_BUDGET.get() {
            return Ok(budget);
        }
        let directory = std::path::absolute(directory)?;
        Ok(WORKER_BUDGET.get_or_init(|| Self {
            directory,
            capacity,
        }))
    }

    pub fn try_worker(&self) -> io::Result<Option<File>> {
        std::fs::create_dir_all(&self.directory)?;
        for index in 0..self.capacity {
            let file = File::options()
                .read(true)
                .write(true)
                .create(true)
                .truncate(false)
                .open(self.directory.join(format!("sim-{index}.lock")))?;
            match file.try_lock() {
                Ok(()) => return Ok(Some(file)),
                Err(TryLockError::WouldBlock) => continue,
                Err(TryLockError::Error(error)) => return Err(error),
            }
        }
        Ok(None)
    }

    #[cfg(feature = "parallel-physics")]
    fn spare_workers(&self, count: usize) -> io::Result<Vec<File>> {
        let mut workers = Vec::with_capacity(count.min(self.capacity));
        for _ in 0..count {
            let Some(worker) = self.try_worker()? else {
                break;
            };
            workers.push(worker);
        }
        Ok(workers)
    }
}

/// Explicit choices from the interactive session, shared with behavior sweeps.
/// An absent pose or alliance selects the route default, even with CLI overrides.
#[derive(Clone, Copy, Default)]
pub struct Start {
    pub pose: Option<[f64; 3]>,
    pub alliance: Option<&'static str>,
}

const START_FAILURE: &str = "start-error.txt";

pub fn start_failure(directory: &std::path::Path) -> Option<String> {
    std::fs::read_to_string(directory.join(START_FAILURE))
        .ok()
        .filter(|s| !s.is_empty())
}

impl Settings {
    pub fn fidelity(
        &self,
        mut fidelity: crate::SimFidelity,
    ) -> Result<crate::SimFidelity, serde_json::Error> {
        // Apply individual physical-limitation overrides for fast headless runs.
        let env_flag = |key: &str| {
            self.get(key)
                .is_some_and(|v| v != "0" && !v.eq_ignore_ascii_case("false"))
        };
        if env_flag("OZTON_SIM_NO_THERMAL") {
            fidelity.thermal_simulation = false;
        }
        if env_flag("OZTON_SIM_NO_BATTERY_SAG") {
            fidelity.battery_simulation = false;
        }
        if env_flag("OZTON_SIM_NO_SENSOR_NOISE") {
            fidelity.sensor_noise = false;
        }
        if env_flag("OZTON_SIM_NO_CURRENT_LIMIT") {
            fidelity.motor_current_limit = false;
        }
        if env_flag("OZTON_SIM_NO_DRAG") {
            fidelity.drag_and_stiction = false;
        }
        if let Some(raw) = self.get("OZTON_SIM_FIDELITY") {
            fidelity = serde_json::from_str(raw)?;
        }
        Ok(fidelity)
    }

    pub fn set_start(&mut self, start: Start) {
        self.remove("OZTON_SIM_POSE_JITTER");
        self.remove("OZTON_SIM_START_POSE");
        if let Some([x, y, h]) = start.pose {
            self.set("OZTON_SIM_START_POSE", format!("{x},{y},{h}"));
        }
        self.set("OZTON_SIM_ALLIANCE", start.alliance.unwrap_or("auto"));
    }

    /// Read the caller's CLI overrides without forwarding their environment to firmware.
    pub fn from_environment() -> Self {
        let mut values: BTreeMap<_, _> = std::env::vars_os()
            .filter_map(|(key, value)| Some((key.into_string().ok()?, value.into_string().ok()?)))
            .filter(|(key, _)| key.starts_with("OZTON_SIM_"))
            .collect();
        // Single runs can overlap collision detection with one spare worker.
        // Isolated batch launches use Settings::default and stay single-slot.
        values
            .entry(PHYSICS_THREADS_SETTING.to_owned())
            .or_insert_with(|| "2".into());
        Self {
            values,
            worker_budget: None,
        }
    }

    pub fn get(&self, key: &str) -> Option<&str> {
        self.values.get(key).map(String::as_str)
    }

    pub fn set(&mut self, key: &str, value: impl Into<String>) {
        self.values.insert(key.to_owned(), value.into());
    }

    pub fn remove(&mut self, key: &str) {
        self.values.remove(key);
    }

    pub fn mount_project_sd(&mut self, project: &std::path::Path) -> io::Result<()> {
        let path = project.join("sd");
        if let Err(err) = std::fs::create_dir(&path)
            && err.kind() != io::ErrorKind::AlreadyExists
        {
            return Err(io::Error::new(
                err.kind(),
                format!("Cannot create {}: {err}", path.display()),
            ));
        }
        self.mount_sd(&path)
    }

    pub fn mount_sd(&mut self, directory: &std::path::Path) -> io::Result<()> {
        let path = std::path::absolute(directory)?;
        if !path.symlink_metadata()?.is_dir() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!(
                    "SD card must be a directory, not a link: {}",
                    path.display()
                ),
            ));
        }
        self.set(
            "OZTON_SIM_SD_DIRECTORY",
            path.to_str().ok_or(io::ErrorKind::InvalidInput)?,
        );
        Ok(())
    }

    /// Startup can fail before the SDK opens the telemetry socket. Leave the
    /// diagnostic next to the socket in the launcher's private run directory.
    pub fn report_start_failure(&self, message: &str) {
        use std::io::Write;
        if let Some(socket) = self.get("OZTON_SIM_SOCKET")
            && let Some(dir) = std::path::Path::new(socket).parent()
            && let Ok(mut file) = std::fs::File::create_new(dir.join(START_FAILURE))
        {
            let _ = file.write_all(message.as_bytes());
        }
    }

    pub fn physics_threads(&self) -> io::Result<usize> {
        self.get(PHYSICS_THREADS_SETTING).map_or(Ok(1), |value| {
            value
                .parse()
                .ok()
                .filter(|count| *count > 0)
                .ok_or_else(|| {
                    io::Error::new(
                        io::ErrorKind::InvalidInput,
                        "OZTON_SIM_PHYSICS_THREADS must be a positive integer",
                    )
                })
        })
    }

    /// Keep the returned guards alive for the entire rollout.
    #[cfg(feature = "parallel-physics")]
    pub fn configure_physics(&self, world: &mut crate::PhysicsWorld) -> io::Result<Vec<File>> {
        let requested = self.physics_threads()?;
        if requested == 1 {
            return Ok(Vec::new());
        }
        let budget = self.worker_budget.as_ref().ok_or_else(|| {
            io::Error::other("Parallel physics needs a simulation launcher with a worker budget")
        })?;
        let workers = budget.spare_workers(requested - 1)?;
        if !workers.is_empty() {
            world.configure_physics_threads(1 + workers.len())?;
        }
        Ok(workers)
    }

    #[cfg(not(feature = "parallel-physics"))]
    pub fn configure_physics(&self, _world: &mut crate::PhysicsWorld) -> io::Result<Vec<File>> {
        if self.physics_threads()? == 1
            || self
                .worker_budget
                .as_ref()
                .is_some_and(|budget| budget.capacity == 1)
        {
            return Ok(Vec::new());
        }
        Err(io::Error::other(
            "This simulator was built for serial physics. Rebuild the simulation with the current worker settings",
        ))
    }

    pub fn configure_child(&self, command: &mut Command) -> io::Result<()> {
        let mut input = tempfile::tempfile()?;
        if self.physics_threads()? > 1 {
            let settings = Self {
                values: self.values.clone(),
                worker_budget: WORKER_BUDGET.get().cloned(),
            };
            serde_json::to_writer(&mut input, &settings)?;
        } else {
            serde_json::to_writer(&mut input, self)?;
        }
        input.seek(SeekFrom::Start(0))?;
        for (key, _) in std::env::vars_os() {
            if key.to_string_lossy().starts_with("OZTON_SIM_") {
                command.env_remove(key);
            }
        }
        command.stdin(Stdio::from(input));
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn physics_thread_requests_accept_positive_counts() -> io::Result<()> {
        let mut settings = Settings::default();
        assert_eq!(settings.physics_threads()?, 1);
        settings.set(PHYSICS_THREADS_SETTING, "8");
        assert_eq!(settings.physics_threads()?, 8);
        settings.set(PHYSICS_THREADS_SETTING, "0");
        assert!(settings.physics_threads().is_err());
        Ok(())
    }

    #[test]
    fn independent_callers_share_slots() -> io::Result<()> {
        let root = tempfile::tempdir()?;
        let budget = WorkerBudget {
            directory: root.path().to_owned(),
            capacity: 2,
        };
        let first = budget.try_worker()?;
        let second = budget.try_worker()?;
        assert!(first.is_some() && second.is_some() && budget.try_worker()?.is_none());
        drop(first);
        assert!(budget.try_worker()?.is_some());
        Ok(())
    }

    #[test]
    #[cfg(feature = "parallel-physics")]
    fn physics_uses_only_spare_slots() -> io::Result<()> {
        let root = tempfile::tempdir()?;
        let budget = WorkerBudget {
            directory: root.path().to_owned(),
            capacity: 3,
        };
        let launcher = budget.try_worker()?.unwrap();
        let other_rollout = budget.try_worker()?.unwrap();
        let extra = budget.spare_workers(3)?;
        assert_eq!(extra.len(), 1);
        assert!(budget.try_worker()?.is_none());
        drop(extra);
        assert_eq!(budget.spare_workers(3)?.len(), 1);
        drop(other_rollout);
        assert_eq!(budget.spare_workers(3)?.len(), 2);
        drop(launcher);
        Ok(())
    }

    #[test]
    fn session_start_supersedes_environment_before_per_seed_jitter() {
        let mut settings = Settings::default();
        settings.set("OZTON_SIM_POSE_JITTER", "1,1,0");
        settings.set("OZTON_SIM_ALLIANCE", "red");
        settings.set_start(Start {
            pose: Some([0.25, -1., 0.5]),
            alliance: Some("blue"),
        });
        assert_eq!(settings.get("OZTON_SIM_START_POSE"), Some("0.25,-1,0.5"));
        assert_eq!(settings.get("OZTON_SIM_ALLIANCE"), Some("blue"));
        assert!(settings.get("OZTON_SIM_POSE_JITTER").is_none());
        settings.set_start(Start::default());
        assert_eq!(settings.get("OZTON_SIM_ALLIANCE"), Some("auto"));
        assert!(settings.get("OZTON_SIM_START_POSE").is_none());
    }

    #[test]
    fn project_card_is_persistent_and_can_be_ejected() {
        let root = tempfile::tempdir().unwrap();
        let mut settings = Settings::default();
        settings.mount_project_sd(root.path()).unwrap();
        let file = root.path().join("sd/test.log");
        std::fs::write(&file, b"test").unwrap();
        settings.remove("OZTON_SIM_SD_DIRECTORY");
        assert!(settings.get("OZTON_SIM_SD_DIRECTORY").is_none());
        settings.mount_project_sd(root.path()).unwrap();
        assert_eq!(std::fs::read(file).unwrap(), b"test");
    }
}
