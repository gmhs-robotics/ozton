//! Pair an independent robot-tag track with a physical run. Only time is fitted.
//! Spatial registration stays fixed so that localization errors remain visible.
use std::path::{Path, PathBuf};

use ozton_log::Value;

use super::{
    alignment::{estimate, residuals},
    Dataset, Run, MAX_GAP_S,
};
use crate::pose_comparison::{Alignment, CameraTrack, Recording};

pub(super) struct Reference {
    path: PathBuf,
    fingerprint: [u8; 32],
    track: CameraTrack,
    start: f64,
    pub summary: String,
}

impl Reference {
    pub fn disagreement(&self, simulation: &Run) -> Option<(f64, f64)> {
        let e = residuals(&simulation.truth, &self.track, self.start)?;
        Some((e.distance, e.angle))
    }

    pub fn straight_travel(&self, a: f64, b: f64) -> Option<f64> {
        if self.turn(a, b)?.abs() > 5_f64.to_radians() {
            return None;
        }
        let [_, forward] = self.track.velocity(self.start + a, self.start + b)?;
        Some(forward * (b - a))
    }

    pub fn turn(&self, a: f64, b: f64) -> Option<f64> {
        self.track.turn(self.start + a, self.start + b)
    }
}

impl Run {
    pub fn camera_path(&self) -> Option<&Path> {
        self.camera.as_ref().map(|r| r.path.as_path())
    }
}

impl Dataset {
    pub fn detach_camera(&mut self, index: usize) {
        if let Some(run) = self.runs.get_mut(index) {
            run.camera = None;
        }
    }

    /// Supply measured event times if known. Otherwise estimate a constant offset
    /// from the registered trajectory, rejecting ambiguous and partial matches.
    pub fn attach_camera(
        &mut self,
        index: usize,
        path: &Path,
        alignment: Option<Alignment>,
    ) -> Result<(), String> {
        let run = self
            .runs
            .get(index)
            .filter(|r| !r.simulation)
            .ok_or("Select a physical run.")?;
        let (camera, fingerprint) = Run::recording(path)?;
        if self.runs.iter().any(|r| {
            r.camera
                .as_ref()
                .is_some_and(|c| c.fingerprint == fingerprint)
        }) {
            return Err("This phone recording is already paired.".into());
        }
        let (robot, digest) = Run::recording(&run.path)?;
        if digest != run.fingerprint {
            return Err("Physical recording changed. Import it again.".into());
        }
        let track = CameraTrack::aligned(
            Recording {
                session: &robot,
                path: &run.path.to_string_lossy(),
                source: "robot",
                session_index: 0,
            },
            Recording {
                session: &camera,
                path: &path.to_string_lossy(),
                source: "camera",
                session_index: 0,
            },
            alignment.unwrap_or(Alignment::ElapsedOrigins {
                left_s: 0.,
                right_s: 0.,
            }),
            MAX_GAP_S,
        )
        .map_err(|e| e.to_string())?;
        let poses: Vec<_> = run
            .samples("ROBOT_POSE", None)
            .filter_map(|r| {
                if r.pose_role() != Some("robot")
                    || r.value("registered") != Some(Value::Bool(true))
                {
                    return None;
                }
                Some((r.time?, r.robot_pose()?))
            })
            .collect();
        let (start, basis) = match alignment {
            Some(_) => (run.begin, "provided clock"),
            None => (
                estimate(&poses, &track)?,
                "estimated phone time at route start",
            ),
        };
        let check = residuals(&poses, &track, start)
            .ok_or("Phone track needs the same start and at least 80% pose coverage.")?;
        let summary = format!(
            "{} · {basis} {start:.3} s · {} pairs · {:.1} mm RMS · {:.2}° RMS",
            run.path.file_name().unwrap_or_default().to_string_lossy(),
            check.count,
            check.distance * 1000.,
            check.angle.to_degrees()
        );
        self.runs[index].camera = Some(Reference {
            path: path.into(),
            fingerprint,
            track,
            start,
            summary,
        });
        self.dismiss_camera(path);
        Ok(())
    }
}
