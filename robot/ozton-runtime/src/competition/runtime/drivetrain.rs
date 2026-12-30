//! Register chassis cleanup separately from application-owned mechanism hooks.
use ozton_drivetrain::{BrakeMode, Drivetrain};
use ozton_motion::MotionDrive;

use super::*;

/// A configured estimator starts one worker. A bare drivetrain needs none.
pub trait StartLocalization<T> {
    fn starter(&self, tracking: &T) -> Option<LocStarter>;
}

impl<T> StartLocalization<T> for () {
    fn starter(&self, _: &T) -> Option<LocStarter> {
        None
    }
}

impl<S: TrackingSources + 'static, B: Boundary + 'static> StartLocalization<Tracking<S>>
    for Localization<B>
where
    Tracking<S>: TrackingSystem + ProvidesDriveEncoders,
{
    fn starter(&self, tracking: &Tracking<S>) -> Option<LocStarter> {
        let tracking = tracking.clone();
        let localization = self.clone();
        Some(Box::new(move |period| {
            LocalizationWorker::start(tracking, localization, period)
        }))
    }
}

type SelectDrive<R, M, T, L> = fn(&mut R) -> &mut Drivetrain<M, T, L>;
impl<R: 'static, E: Display + 'static> Runtime<R, E> {
    /// Register lifecycle stops and start localization when present.
    #[must_use]
    pub fn with_drivetrain<M: 'static, T: 'static, L: StartLocalization<T> + 'static>(
        mut self,
        select: SelectDrive<R, M, T, L>,
    ) -> Self
    where
        Drivetrain<M, T, L>: MotionDrive,
        <Drivetrain<M, T, L> as MotionDrive>::Fault: std::fmt::Debug,
    {
        let drive = select(&mut self.robot);
        self.localization_starter = drive.localization.starter(&drive.tracking);
        self.chassis_stop = Some(Box::new(move |robot, mode| {
            select(robot)
                .brake_drive(mode)
                .map_err(|e| format!("Chassis stop failed: {e:?}"))
        }));
        self
    }

    /// Choose the normal stop policy. Faults and driver handoff always brake.
    #[must_use]
    pub fn with_stop_mode(mut self, mode: BrakeMode) -> Self {
        self.stop_mode = mode;
        self
    }

    pub(in crate::competition) fn stop_chassis(&mut self, mode: BrakeMode) -> bool {
        let failed = ozton_motion::activation::take_stop_failure();
        if failed {
            self.selector
                .status("Emergency stop failed during cancellation");
        }
        let mode = if failed { BrakeMode::Brake } else { mode };
        if let Some(stop) = &self.chassis_stop
            && let Err(error) = stop(&mut self.robot, mode)
        {
            crate::log_event!(Error, "competition", "{error}");
            self.selector.status(&error);
            return false;
        }
        !failed
    }

    pub(in crate::competition) fn stop_robot(&mut self) -> bool {
        let stopped = self.stop_chassis(self.stop_mode);
        if let Some(hook) = &mut self.stop_hook {
            hook(&mut self.robot);
        }
        stopped
    }

    pub(in crate::competition) fn fault_stop_robot(&mut self) {
        self.stop_chassis(ozton_drivetrain::BrakeMode::Brake);
        if let Some(hook) = self.fault_stop_hook.as_mut().or(self.stop_hook.as_mut()) {
            hook(&mut self.robot);
        }
    }
}
