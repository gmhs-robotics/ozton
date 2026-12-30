use ozton_drivetrain::{BrakeMode, Drive, Drivetrain, HasBraking};
use ozton_localization::Travel;

/// Trait implemented by drivetrains that support safe motion braking and travel measurement.
pub trait MotionDrive {
    type Fault;
    fn output(
        &mut self,
        command: ozton_drivetrain::ChassisCommand,
    ) -> Result<(), ozton_drivetrain::ChassisFault<Self::Fault>>;
    fn brake_drive(&mut self, mode: BrakeMode) -> Result<(), Self::Fault>;
    fn motion_active(&self) -> bool;
    fn activation(&self) -> Option<crate::activation::Token> {
        None
    }
    fn still_active(&self, _token: Option<crate::activation::Token>) -> bool {
        self.motion_active()
    }
    fn traveled_meters(&self) -> Option<f64>;
}

impl<M, T, L> MotionDrive for Drivetrain<M, T, L>
where
    M: Drive + HasBraking<BrakeError = M::Error>,
    L: Travel,
{
    type Fault = M::Error;
    fn output(
        &mut self,
        command: ozton_drivetrain::ChassisCommand,
    ) -> Result<(), ozton_drivetrain::ChassisFault<Self::Fault>> {
        self.model.apply_command(command)
    }

    fn brake_drive(&mut self, mode: BrakeMode) -> Result<(), Self::Fault> {
        if let Err(error) = self.model.apply_brake(mode) {
            let _ = self.model.stop_now();
            return Err(error);
        }
        Ok(())
    }

    fn activation(&self) -> Option<crate::activation::Token> {
        Some(crate::activation::Token::capture(
            vexide::competition::mode(),
        ))
    }
    fn still_active(&self, token: Option<crate::activation::Token>) -> bool {
        token.is_some_and(|token| token.active()) && self.motion_active()
    }
    fn motion_active(&self) -> bool {
        vexide::competition::mode() != vexide::competition::CompetitionMode::Disabled
    }

    fn traveled_meters(&self) -> Option<f64> {
        self.localization.forward_meters()
    }
}
