mod heading;
use std::time::Duration;

pub use heading::{HeadingHold, HeadingLearningConfig};
use ozton_drivetrain::Drivetrain;
use ozton_math::{
    control::{Pid, drive::AntiTip as AntiTipMath},
    uom::si::f64::Angle,
};
use ozton_tracking::{ProvidesHeading, ProvidesTilt};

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

/// Axis read for anti-tip stability control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TiltAxis {
    Pitch,
    Roll,
}

/// Independent tip-prevention assist: owns its own tilt PID and threshold.
#[derive(Clone, Copy)]
pub struct AntiTip {
    controller: AntiTipMath,
    axis: TiltAxis,
}

impl AntiTip {
    pub const fn new(pid: Pid, threshold: Angle, axis: TiltAxis, max_correction: f64) -> Self {
        Self {
            controller: AntiTipMath::new(pid, threshold, 1.0, max_correction),
            axis,
        }
    }

    pub fn reset(&mut self) {
        self.controller.reset();
    }
}

impl<M, T: ProvidesTilt, L> MotionAssist<Drivetrain<M, T, L>> for AntiTip {
    fn adjust(&mut self, drive: &Drivetrain<M, T, L>, request: &mut Demand, dt: Duration) {
        let forward = &mut request.translation.y;
        let Some([pitch, roll]) = drive.tracking.tilt() else {
            self.controller.reset();
            return;
        };
        let tilt = match self.axis {
            TiltAxis::Pitch => pitch,
            TiltAxis::Roll => roll,
        };
        *forward = (*forward + self.controller.correction(tilt, dt)).clamp(-1.0, 1.0);
    }

    fn reset(&mut self) {
        self.controller.reset();
    }
}
