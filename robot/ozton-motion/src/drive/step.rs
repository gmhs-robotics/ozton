use std::time::Duration;

use ozton_drivetrain::{ChassisCommand, Drive, Drivetrain, LateralDrive};
use ozton_math::{
    control::controller::deadzone,
    geometry::{DVec2, rotation},
};
use ozton_tracking::ProvidesHeading;

use super::{Arcade, Curvature, DriveAssist, DriveStep, Holonomic, Tank};
use crate::{Handoff, MotionError, MotionStep, StepStatus};

fn clean_axes<const N: usize>(input: [f64; N], deadband: f64) -> Option<[f64; N]> {
    if !deadband.is_finite()
        || !(0.0..1.0).contains(&deadband)
        || input.iter().any(|axis| !axis.is_finite())
    {
        return None;
    }
    Some(input.map(|axis| deadzone(axis.clamp(-1.0, 1.0), deadband)))
}

impl<M: Drive, T, L, A: DriveAssist<M, T, L>> MotionStep<Drivetrain<M, T, L>>
    for DriveStep<'_, Arcade, A>
{
    type Error = MotionError<M::Error>;

    fn step(
        &mut self,
        drive: &mut Drivetrain<M, T, L>,
        dt: Duration,
    ) -> Result<StepStatus, Self::Error> {
        let [mut forward, mut turn] =
            clean_axes([self.axes[1], self.axes[2]], self.controller.deadband)
                .ok_or(MotionError::Configuration)?;
        if let Some(assist) = self.assist.as_mut() {
            assist.apply(&mut forward, &mut turn, drive, dt);
        }
        drive
            .model
            .apply_command(ChassisCommand::effort(0.0, forward, -turn))?;
        Ok(StepStatus::Done)
    }

    fn handoff(&self) -> Handoff {
        Handoff::Continuous
    }
}

impl<M: Drive, T, L, A: DriveAssist<M, T, L>> MotionStep<Drivetrain<M, T, L>>
    for DriveStep<'_, Tank, A>
{
    type Error = MotionError<M::Error>;

    fn step(
        &mut self,
        drive: &mut Drivetrain<M, T, L>,
        dt: Duration,
    ) -> Result<StepStatus, Self::Error> {
        let [mut forward, mut turn] =
            clean_axes([self.axes[1], self.axes[2]], self.controller.deadband)
                .ok_or(MotionError::Configuration)?;
        if let Some(assist) = self.assist.as_mut() {
            assist.apply(&mut forward, &mut turn, drive, dt);
        }
        drive
            .model
            .apply_command(ChassisCommand::effort(0.0, forward, -turn))?;
        Ok(StepStatus::Done)
    }

    fn handoff(&self) -> Handoff {
        Handoff::Continuous
    }
}

impl<M: Drive, T, L, A: DriveAssist<M, T, L>> MotionStep<Drivetrain<M, T, L>>
    for DriveStep<'_, Curvature, A>
{
    type Error = MotionError<M::Error>;

    fn step(
        &mut self,
        drive: &mut Drivetrain<M, T, L>,
        dt: Duration,
    ) -> Result<StepStatus, Self::Error> {
        let [mut forward, raw_turn] =
            clean_axes([self.axes[1], self.axes[2]], self.controller.deadband)
                .ok_or(MotionError::Configuration)?;
        let mut turn = if forward.abs() > self.controller.quick_turn_threshold {
            raw_turn * forward.abs()
        } else {
            raw_turn
        };
        if let Some(assist) = self.assist.as_mut() {
            assist.apply(&mut forward, &mut turn, drive, dt);
        }
        drive
            .model
            .apply_command(ChassisCommand::effort(0.0, forward, -turn))?;
        Ok(StepStatus::Done)
    }

    fn handoff(&self) -> Handoff {
        Handoff::Continuous
    }
}

impl<M: LateralDrive, T: ProvidesHeading, L, A: DriveAssist<M, T, L>>
    MotionStep<Drivetrain<M, T, L>> for DriveStep<'_, Holonomic, A>
{
    type Error = MotionError<M::Error>;

    fn step(
        &mut self,
        drive: &mut Drivetrain<M, T, L>,
        dt: Duration,
    ) -> Result<StepStatus, Self::Error> {
        let [right, mut forward, mut turn] =
            clean_axes(self.axes, self.controller.deadband).ok_or(MotionError::Configuration)?;
        if let Some(assist) = self.assist.as_mut() {
            assist.apply(&mut forward, &mut turn, drive, dt);
        }
        let mut translation = DVec2::new(right, forward);
        if self.controller.field_centric {
            let heading = drive
                .tracking
                .heading()
                .ok_or(MotionError::InvalidFeedback)?;
            translation = rotation(-heading).rotate(translation);
        }
        drive
            .model
            .apply_command(ChassisCommand::effort(translation.x, translation.y, -turn))?;
        Ok(StepStatus::Done)
    }

    fn handoff(&self) -> Handoff {
        Handoff::Continuous
    }
}
