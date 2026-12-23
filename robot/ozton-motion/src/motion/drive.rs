use ozton_drivetrain::{BrakeMode, Drive, Drivetrain, HasBraking};
use ozton_localization::LocalizationEstimate;

/// Trait implemented by drivetrains that support safe motion braking and travel measurement.
pub trait MotionDrive {
    type Fault;
    fn brake_drive(&mut self, mode: BrakeMode) -> Result<(), Self::Fault>;
    fn motion_active(&self) -> bool;
    fn traveled_meters(&self) -> Option<f64>;
}

impl<M, T, L> MotionDrive for Drivetrain<M, T, L>
where
    M: Drive + HasBraking<BrakeError = M::Error>,
    L: LocalizationEstimate,
{
    type Fault = M::Error;

    fn brake_drive(&mut self, mode: BrakeMode) -> Result<(), Self::Fault> {
        if let Err(error) = self.model.apply_brake(mode) {
            let _ = self.model.stop_now();
            return Err(error);
        }
        Ok(())
    }

    fn motion_active(&self) -> bool {
        #[cfg(not(test))]
        {
            vexide::competition::mode() != vexide::competition::CompetitionMode::Disabled
        }
        #[cfg(test)]
        {
            true
        }
    }

    fn traveled_meters(&self) -> Option<f64> {
        self.localization
            .feedback()
            .ok()
            .flatten()
            .map(|fb| fb.forward_travel.value)
    }
}
