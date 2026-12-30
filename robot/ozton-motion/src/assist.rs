//! Reusable assists. Bind changing readings to a motion with using().
mod anti_tip;
mod heading;
mod lift_slowdown;
mod speed_toggle;
use std::time::Duration;

pub use anti_tip::{AntiTip, TiltAxis};
pub use heading::{HeadingHold, HeadingLearningConfig};
pub use lift_slowdown::LiftSlowdown;
use ozton_drivetrain::Drivetrain;
use ozton_tracking::ProvidesHeading;
pub use speed_toggle::SpeedToggle;

use crate::{Demand, Limits, MotionAssist};

impl<M, T: ProvidesHeading, L> MotionAssist<Drivetrain<M, T, L>> for HeadingHold {
    fn adjust(&mut self, d: &Drivetrain<M, T, L>, r: &mut Demand, dt: Duration) {
        if !r.manual {
            self.reset();
            return;
        }
        r.turn = self.update_turn(
            r.translation.y,
            r.turn,
            d.tracking.heading().map(|h| -h),
            dt,
        );
    }
    fn reset(&mut self) {
        HeadingHold::reset(self);
    }
}

pub struct Bound<A, F>(A, F);
impl<D, F: FnMut() -> bool> MotionAssist<D> for Bound<SpeedToggle, F> {
    fn constrain(&mut self, _: &D, limits: &mut Limits) {
        self.0.update((self.1)());
        limits.scale *= self.0.scale();
        limits.normalize = true;
    }
    fn reset(&mut self) {
        self.0.reset();
    }
}
impl<D, F: FnMut() -> Option<f64>> MotionAssist<D> for Bound<LiftSlowdown, F> {
    fn constrain(&mut self, _: &D, limits: &mut Limits) {
        self.0.update((self.1)());
        limits.scale *= self.0.scale();
    }
}
