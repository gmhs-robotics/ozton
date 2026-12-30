//! Path telemetry shared by the plan, per-tick samples, and completion rows.
use std::{
    sync::atomic::{AtomicU32, Ordering},
    time::Instant,
};

use ozton_diagnostics::channel_enabled;

use super::*;

const TIMED: bool = channel_enabled("PATH_RESULT") || channel_enabled("PATH_TIMING");
const IDENTIFIED: bool = TIMED
    || channel_enabled("PATH_PLAN")
    || channel_enabled("PATH_SAMPLE")
    || channel_enabled("PATH_TICK")
    || channel_enabled("PATH_END");

pub(super) struct PathReport {
    pub(super) path_id: u64,
    started: Option<Instant>,
}

impl PathReport {
    pub(super) fn begin(
        path: &Path,
        follower: &ProfiledFollower<'_>,
        config: &MotionConfig,
        transform: FieldTransform,
        target_pose: Pose,
        reverse: bool,
    ) -> Self {
        static NEXT_PATH: AtomicU32 = AtomicU32::new(1);
        let path_id = if IDENTIFIED {
            u64::from(NEXT_PATH.fetch_add(1, Ordering::Relaxed))
        } else {
            0
        };
        log_event!(Info, "motion", "Path follower started");
        log_row!(
            Debug,
            "PATH_PLAN",
            "path_id={path_id},duration_s={:.5},length_m={:.5},reverse={reverse},x_m={:.5},y_m={:.5},heading_rad={:.5},samples={},lookahead_m={:.5},guidance={:?}",
            follower.planned_duration(),
            path.end().distance,
            target_pose.position.x,
            target_pose.position.y,
            target_pose.heading.value,
            path.samples().len(),
            config.path.lookahead.nominal().value,
            config.path.guidance
        );
        log_row!(
            Info,
            "MOTION_GUIDANCE",
            "index=0,guidance={:?},reverse={reverse},progress_m=0.00000",
            config.path.guidance
        );
        if const { channel_enabled("PATH_SAMPLE") }
            && ozton_diagnostics::serial::recording_enabled()
        {
            let samples = path.samples();
            let stride = samples.len().div_ceil(128).max(1);
            for (index, sample) in samples.iter().enumerate() {
                if index % stride != 0 && index + 1 != samples.len() {
                    continue;
                }
                let world_pose = transform.pose(sample.pose);
                let curvature = if transform.flips_chirality() {
                    -sample.curvature
                } else {
                    sample.curvature
                };
                log_fields!(
                    Debug,
                    "PATH_SAMPLE",
                    [
                        ("path_id", Value::Unsigned(path_id)),
                        ("sample_index", Value::Unsigned(index as u64)),
                        ("x_m", Value::measurement(world_pose.position.x)),
                        ("y_m", Value::measurement(world_pose.position.y)),
                        ("heading_rad", Value::measurement(world_pose.heading.value)),
                        ("progress_m", Value::measurement(sample.distance)),
                        ("speed_mps", Value::measurement(sample.speed)),
                        ("speed_cap_mps", Value::measurement(sample.speed_cap)),
                        ("curvature_inv_m", Value::measurement(curvature)),
                        ("planned_time_s", Value::measurement(sample.time)),
                    ]
                );
            }
        }

        Self {
            path_id,
            started: TIMED.then(Instant::now),
        }
    }

    pub(super) fn complete(
        self,
        localization: &impl LocalizationEstimate,
        target_pose: Pose,
        options: &DriveOptions,
        follower: &ProfiledFollower<'_>,
    ) {
        let path_id = self.path_id;
        log_row!(Info, "PATH_END", "path_id={path_id},state=complete");
        if !TIMED {
            return;
        }
        let Some(started) = self.started else {
            return;
        };
        let elapsed = started.elapsed();
        if const { channel_enabled("PATH_RESULT") }
            && let Some(pose) = localization.pose()
        {
            let error = pose.position.distance(target_pose.position);
            let heading_error = wrap_heading(target_pose.heading - pose.heading).value.abs();
            let passed = error <= options.position_tolerance.value
                && heading_error <= options.heading_tolerance.value;
            log_row!(
                Info,
                "PATH_RESULT",
                "path_id={path_id},elapsed_us={},target_x_m={:.6},target_y_m={:.6},target_heading_rad={:.6},actual_x_m={:.6},actual_y_m={:.6},actual_heading_rad={:.6},error_m={error:.6},heading_error_rad={heading_error:.6},passed={passed}",
                elapsed.as_micros(),
                target_pose.position.x,
                target_pose.position.y,
                target_pose.heading.value,
                pose.position.x,
                pose.position.y,
                pose.heading.value
            );
        }
        if const { channel_enabled("PATH_TIMING") } {
            let planned_duration = follower.planned_duration();
            if planned_duration > 0.0 {
                log_row!(
                    Info,
                    "PATH_TIMING",
                    "path_id={path_id},planned_s={:.5},actual_s={:.5},ratio={:.5}",
                    planned_duration,
                    elapsed.as_secs_f64(),
                    elapsed.as_secs_f64() / planned_duration
                );
            }
        }
    }
}
