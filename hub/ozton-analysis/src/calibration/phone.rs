//! Pair an independent robot-tag track with a physical run. Only time is fitted.
//! Spatial registration stays fixed so that localization errors remain visible.
use std::path::Path;

use ozton_log::Value;

use super::{
    alignment::{estimate, residuals},
    Run, MAX_GAP_S,
};
use crate::pose_comparison::{Alignment, PoseTrack, Recording};

pub(super) struct Reference {
    track: PoseTrack,
    start: f64,
    pub summary: String,
}

impl Run {
    pub(super) fn observed_pose(&self, time: f64) -> Option<[f64; 3]> {
        self.references
            .iter()
            .find_map(|reference| reference.track.pose(reference.start + time))
    }

    /// Independent right and forward travel (m) and turn (rad) in the starting frame.
    pub fn observed_motion(&self, start: f64, end: f64) -> Option<[f64; 3]> {
        let mut observations = self.references.iter().filter_map(|reference| {
            reference
                .track
                .displacement(reference.start + start, reference.start + end)
        });
        let first = observations.next()?;
        if self.references.len() == 1 {
            return Some(first);
        }
        // Unwrap around one observation so cameras straddling ±π agree on a half turn.
        let mut samples = vec![first];
        samples.extend(
            observations.map(|[x, y, turn]| [x, y, first[2] + super::run::wrap(turn - first[2])]),
        );
        let median =
            |axis: usize| super::fit::median(samples.iter().map(|sample| sample[axis]).collect());
        Some([median(0)?, median(1)?, super::run::wrap(median(2)?)])
    }
}

impl Reference {
    pub fn disagreement(&self, simulation: &Run) -> Option<(f64, f64)> {
        let e = residuals(&simulation.truth, &self.track, self.start)?;
        Some((e.distance, e.angle))
    }

    pub(super) fn align(
        run: &Run,
        robot: &crate::log::Session,
        camera: &crate::log::Session,
        path: &Path,
    ) -> Result<Self, String> {
        let track = PoseTrack::aligned(
            Recording {
                session: robot,
                path: &run.path.to_string_lossy(),
                source: "robot",
                session_index: 0,
            },
            Recording {
                session: camera,
                path: &path.to_string_lossy(),
                source: "camera",
                session_index: 0,
            },
            Alignment::ElapsedOrigins {
                left_s: 0.,
                right_s: 0.,
            },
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
        let start = estimate(&poses, &track)?;
        let basis = "observed route start";
        let check = residuals(&poses, &track, start)
            .ok_or("Phone track needs the same start and at least 80% pose coverage.")?;
        let summary = format!(
            "{} ↔ {} · {basis} {start:.3} s · {} pairs · {:.1} mm RMS · {:.2}° RMS",
            path.file_name().unwrap_or_default().to_string_lossy(),
            run.path.file_name().unwrap_or_default().to_string_lossy(),
            check.count,
            check.distance * 1000.,
            check.angle.to_degrees()
        );
        Ok(Self {
            track,
            start,
            summary,
        })
    }
}
