//! Startup settings passed to the host SDK over standard input.

use std::{
    collections::BTreeMap,
    io::{self, Seek, SeekFrom},
    process::{Command, Stdio},
};

use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Deserialize, Serialize)]
pub struct Perturbation {
    pub grip_scale: f64,
    pub battery_resistance_scale: f64,
    pub motor_friction_scale: f64,
    pub velocity_response_delta_s: f64,
    pub imu_scale_error: f64,
}

// A pair cannot be mistaken for a bare PhysicsParams object by an older SDK,
// which would otherwise silently ignore the battery and motor overrides.
#[derive(Deserialize, Serialize)]
#[serde(untagged)]
pub enum PhysicsInput {
    Nominal(crate::PhysicsParams),
    Perturbed(crate::PhysicsParams, Perturbation),
}

impl PhysicsInput {
    pub fn apply(self, robot: &mut crate::SimRobotSpec) {
        let sample = match self {
            Self::Nominal(params) => {
                robot.physics = params;
                return;
            }
            Self::Perturbed(params, sample) => {
                robot.physics = params;
                sample
            }
        };
        robot.physics.tire_grip_scale *= sample.grip_scale;
        // Compose fractional gains. Adding the two errors could reverse a slow gyro.
        let perturbed = |baseline: f64| (1. + baseline).mul_add(sample.imu_scale_error, baseline);
        robot.physics.imu_scale_error = perturbed(robot.physics.imu_scale_error);
        for imu in robot.components.imus.values_mut() {
            if let Some(error) = &mut imu.scale_error {
                *error = perturbed(*error);
            }
        }
        robot
            .battery
            .get_or_insert_default()
            .model
            .internal_resistance_ohm *= sample.battery_resistance_scale;
        for motor in &robot.motors {
            let profile = robot.components.motors.entry(motor.id.clone()).or_default();
            let friction = profile
                .friction_current_a
                .unwrap_or_else(|| motor.gearset.no_load_current_a());
            profile.friction_current_a = Some(friction * sample.motor_friction_scale);
            let response =
                profile.velocity_response_s.unwrap_or_default() + sample.velocity_response_delta_s;
            // No extra reference filter is the fastest possible installed response.
            profile.velocity_response_s = (response > 0.).then_some(response);
        }
    }
}

#[derive(Default, Deserialize, Serialize)]
pub struct Settings {
    values: BTreeMap<String, String>,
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
        if env_flag("OZTON_SIM_NO_WHEEL_SLIP") {
            fidelity.wheel_slip = false;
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
        let values = std::env::vars_os()
            .filter_map(|(key, value)| Some((key.into_string().ok()?, value.into_string().ok()?)))
            .filter(|(key, _)| key.starts_with("OZTON_SIM_"))
            .collect();
        Self { values }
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

    pub fn configure_child(&self, command: &mut Command) -> io::Result<()> {
        let mut input = tempfile::tempfile()?;
        serde_json::to_writer(&mut input, self)?;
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

/// Separate reader for the robot's stdout. The SDK reports its committed offset
/// on the telemetry stream so firmware events stay ordered with physics frames.
pub struct Output {
    file: tempfile::NamedTempFile,
    reader: std::fs::File,
    offset: u64,
}

impl Output {
    pub fn redirect(command: &mut Command) -> io::Result<Self> {
        let file = tempfile::NamedTempFile::new()?;
        let reader = file.reopen()?;
        command.stdout(Stdio::from(file.reopen()?));
        Ok(Self {
            file,
            reader,
            offset: 0,
        })
    }

    pub fn read_until(&mut self, marker: &[u8], mut consume: impl FnMut(&[u8])) -> io::Result<()> {
        use io::Read;

        let end = u64::from_le_bytes(marker.try_into().map_err(|_| io::ErrorKind::InvalidData)?);
        if end < self.offset || end > self.file.as_file().metadata()?.len() {
            return Err(io::ErrorKind::InvalidData.into());
        }
        let mut buffer = [0; 8192];
        while self.offset < end {
            let len = (end - self.offset).min(buffer.len() as u64) as usize;
            let n = self.reader.read(&mut buffer[..len])?;
            if n == 0 {
                return Err(io::ErrorKind::UnexpectedEof.into());
            }
            self.offset += n as u64;
            consume(&buffer[..n]);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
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
