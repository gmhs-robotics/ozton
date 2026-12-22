use ozton_analysis::pose_comparison::{Alignment, CameraTrack, Recording};

use super::*;

/// Two observed events establish offset and relative clock rate for separate recordings.
#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CameraReference {
    pub log: PathBuf,
    pub source: String,
    pub robot_events_s: [f64; 2],
    pub camera_events_s: [f64; 2],
    pub max_gap_s: f64,
}
impl CameraReference {
    pub fn calibrate(
        &self,
        spec: &SimRobotSpec,
        log_path: &std::path::Path,
        cfg: &CalibrationConfig,
    ) -> Result<CalibrationReport, OptError> {
        let logs = log::read(log_path)?;
        let images = log::read(&self.log)?;
        let ([robot], [camera]) = (logs.as_slice(), images.as_slice()) else {
            return Err(OptError::Calibration(
                "provide one session in each recording".into(),
            ));
        };
        let track = CameraTrack::aligned(
            Recording {
                session: robot,
                path: &log_path.to_string_lossy(),
                session_index: 0,
                source: "robot",
            },
            Recording {
                session: camera,
                path: &self.log.to_string_lossy(),
                session_index: 0,
                source: &self.source,
            },
            Alignment::TwoEvents {
                left_s: self.robot_events_s,
                right_s: self.camera_events_s,
            },
            self.max_gap_s,
        )
        .map_err(OptError::Calibration)?;
        fit(spec, &logs, cfg, Some(&track))
    }
}

pub(super) fn encoder_speeds(
    world: &PhysicsWorld,
    motors: &[DriveMotorInfo],
    radius: f64,
) -> [f64; 2] {
    let mut sums = [0.; 2];
    let mut counts = [0u32; 2];
    for m in motors {
        let rpm = world.motors[usize::from(m.port - 1)].velocity_rpm;
        let speed = rpm * m.ratio_out_per_motor * std::f64::consts::TAU * radius / 60.;
        for (index, side) in [DriveSide::Left, DriveSide::Right].into_iter().enumerate() {
            if m.side == side || m.side == DriveSide::Other {
                sums[index] += speed;
                counts[index] += 1;
            }
        }
    }
    std::array::from_fn(|i| sums[i] / f64::from(counts[i].max(1)))
}
