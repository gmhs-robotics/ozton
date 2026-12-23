use std::time::Duration;

use ozton_drivetrain::Drivetrain;
use ozton_math::{
    control::{Pid, drive::AntiTip as AntiTipMath},
    uom::si::f64::Angle,
};
use ozton_tracking::ProvidesTilt;

use super::DriveAssist;

/// Axis read for anti-tip stability control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TiltAxis {
    Pitch,
    Roll,
}

/// Independent tip-prevention assist: owns its own tilt PID and threshold.
pub struct AntiTip {
    controller: AntiTipMath,
    axis: TiltAxis,
}

impl AntiTip {
    pub fn new(pid: Pid, threshold: Angle, axis: TiltAxis, max_correction: f64) -> Self {
        Self {
            controller: AntiTipMath::new(pid, threshold, 1.0, max_correction),
            axis,
        }
    }

    pub fn reset(&mut self) {
        self.controller.reset();
    }
}

impl<M, T: ProvidesTilt, L> DriveAssist<M, T, L> for AntiTip {
    fn apply(&mut self, forward: &mut f64, _: &mut f64, drive: &Drivetrain<M, T, L>, dt: Duration) {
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
