//! Driver motion controllers (`Arcade`, `Tank`, `Curvature`, `Holonomic`) and
//! independent composable assists (`HeadingHold`, `AntiTip`).
mod anti_tip;
mod controllers;
mod heading;
mod lift_slowdown;
mod speed_toggle;
mod step;

use std::time::Duration;

pub use anti_tip::{AntiTip, TiltAxis};
pub use controllers::{Arcade, Curvature, DriveStep, Holonomic, Tank};
pub use heading::{HeadingHold, HeadingLearningConfig};
pub use lift_slowdown::LiftSlowdown;
use ozton_drivetrain::Drivetrain;
use ozton_tracking::ProvidesHeading;
pub use speed_toggle::SpeedToggle;

/// Independent driver-assist filter applied to `(forward, turn)` commands.
pub trait DriveAssist<M, T, L> {
    fn apply(
        &mut self,
        forward: &mut f64,
        turn: &mut f64,
        drive: &Drivetrain<M, T, L>,
        dt: Duration,
    );
    fn reset(&mut self) {}
}

impl<M, T, L> DriveAssist<M, T, L> for () {
    fn apply(&mut self, _: &mut f64, _: &mut f64, _: &Drivetrain<M, T, L>, _: Duration) {}
}

impl<M, T: ProvidesHeading, L> DriveAssist<M, T, L> for HeadingHold {
    fn apply(
        &mut self,
        forward: &mut f64,
        turn: &mut f64,
        drive: &Drivetrain<M, T, L>,
        dt: Duration,
    ) {
        // Turn sign convention: `ChassisCommand::effort(0, fwd, -turn)` -> pass negated heading.
        let heading = drive.tracking.heading().map(|h| -h);
        *turn = self.update_turn(*forward, *turn, heading, dt);
    }

    fn reset(&mut self) {
        HeadingHold::reset(self);
    }
}

impl<M, T, L, A: DriveAssist<M, T, L>, B: DriveAssist<M, T, L>> DriveAssist<M, T, L> for (A, B) {
    fn apply(
        &mut self,
        forward: &mut f64,
        turn: &mut f64,
        drive: &Drivetrain<M, T, L>,
        dt: Duration,
    ) {
        self.0.apply(forward, turn, drive, dt);
        self.1.apply(forward, turn, drive, dt);
    }

    fn reset(&mut self) {
        self.0.reset();
        self.1.reset();
    }
}

/// A driver controller paired with an independent pipeline of [`DriveAssist`]s.
pub struct AssistedDriver<C, A> {
    pub controller: C,
    pub assist: A,
}

impl<C, A> AssistedDriver<C, A> {
    pub fn with_assist<B>(self, next: B) -> AssistedDriver<C, (A, B)> {
        AssistedDriver {
            controller: self.controller,
            assist: (self.assist, next),
        }
    }

    pub fn command(&mut self, forward: f64, turn: f64) -> DriveStep<'_, C, A> {
        DriveStep {
            controller: &mut self.controller,
            assist: Some(&mut self.assist),
            axes: [0.0, forward, turn],
        }
    }

    pub fn reset(&mut self) {
        // Assist reset can be called directly on `self.assist` when typed.
    }
}
