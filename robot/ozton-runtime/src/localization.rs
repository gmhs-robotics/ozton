//! Background localization worker. Sleeps until `set_pose` activates localization;
//! preserves and tracks the registered pose across competition mode transitions.

use std::{
    rc::Rc,
    time::{Duration, Instant},
};

use ozton_localization::{Localization, field::Boundary};
use ozton_tracking::{ProvidesDriveEncoders, Tracking, TrackingSources, TrackingSystem};
use vexide::{
    competition::CompetitionMode,
    task::{Task, spawn},
};

use crate::clock::sleep;

/// Keeps the background localization task alive and coordinates mode transitions.
pub struct LocalizationWorker {
    _task: Task<()>,
    #[cfg(feature = "logging")]
    _diagnostics: Option<Rc<dyn Fn(crate::diagnostics::Frame)>>,
    mode_hook: Rc<dyn Fn(CompetitionMode)>,
}

impl LocalizationWorker {
    pub fn start<S: TrackingSources + 'static, B: Boundary + 'static>(
        tracking: Tracking<S>,
        localization: Localization<B>,
        period: Duration,
    ) -> Self
    where
        Tracking<S>: TrackingSystem + ProvidesDriveEncoders,
    {
        let mut obs_buf = Vec::new();
        #[cfg(feature = "logging")]
        let last_stamp = crate::diagnostics::LOCALIZATION_ENABLED
            .then(|| Rc::new(std::cell::Cell::new(None::<Duration>)));

        #[cfg(feature = "logging")]
        let diagnostics = last_stamp.clone().map(|stamp| {
            let tracking = tracking.clone();
            let localization = localization.clone();
            crate::diagnostics::register(move |frame| {
                if !localization.is_active() {
                    return;
                }
                if crate::diagnostics::claim_drive_sample(&stamp, frame.time) {
                    crate::diagnostics::report_localization(&localization, &tracking, frame);
                }
            })
        });

        let loc_mode = localization.clone();
        let mode_hook = Rc::new(move |mode: CompetitionMode| {
            if mode == CompetitionMode::Disabled {
                loc_mode.cancel_distance_reset();
                // Keep the pose and observation history across autonomous/driver handoff.
                loc_mode.release_wall_contact();
            }
        });

        let task = spawn(async move {
            loop {
                let started = Instant::now();
                if localization.is_active() {
                    let width = tracking.drive_track_width();
                    let span = crate::profile::Span::new(crate::profile::Stage::Tracking);
                    let sample = tracking.sample_into(localization.occluded(), &mut obs_buf);
                    drop(span);
                    let _span = crate::profile::Span::new(crate::profile::Stage::Localization);
                    let _ = localization.update(sample, width);
                    #[cfg(feature = "logging")]
                    if crate::diagnostics::LOCALIZATION_ENABLED
                        && let Some(stamp) = &last_stamp
                        && ozton_diagnostics::serial::recording_enabled()
                    {
                        let time = ozton_diagnostics::serial::now();
                        if crate::diagnostics::claim_drive_sample(stamp, time) {
                            crate::diagnostics::report_localization(
                                &localization,
                                &tracking,
                                crate::diagnostics::Frame::at(time),
                            );
                        }
                    }
                }
                sleep(
                    period
                        .saturating_sub(started.elapsed())
                        .max(Duration::from_millis(1)),
                )
                .await;
            }
        });

        Self {
            _task: task,
            #[cfg(feature = "logging")]
            _diagnostics: diagnostics,
            mode_hook,
        }
    }

    pub(crate) fn mode_changed(&self, mode: CompetitionMode) {
        (self.mode_hook)(mode);
    }
}
