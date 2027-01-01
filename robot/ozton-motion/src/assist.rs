mod anti_tip;
mod heading;
use std::time::Duration;

pub use anti_tip::{AntiTip, TiltAxis};
pub use heading::{HeadingHold, HeadingLearningConfig};
use ozton_drivetrain::Drivetrain;
use ozton_tracking::ProvidesHeading;

use crate::{Demand, MotionAssist};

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
