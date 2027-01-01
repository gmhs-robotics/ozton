use std::{
    task::{Context, Poll, Waker},
    time::Duration,
};

use ozton_drivetrain::{BrakeMode, Drive, HasBraking};
use ozton_localization::{Fault, Feedback, LocalizationEstimate};
use ozton_math::{
    geometry::{DVec2, Pose},
    path::clearance::WallContact,
    qty,
    uom::si::f64::Length,
};

use crate::*;
#[derive(Clone, Copy)]
struct Scale(f64);
impl<D> MotionAssist<D> for Scale {
    fn constrain(&mut self, _: &D, limits: &mut Limits) {
        limits.scale *= self.0;
    }
}

#[derive(Default)]
pub(crate) struct Fake {
    outputs: Vec<(f64, f64)>,
    brakes: Vec<BrakeMode>,
    fail_stop: bool,
    active: bool,
}
impl Drive for Fake {
    type Error = ();
    fn drive_vector(&mut self, v: DVec2, turn: f64) -> Result<(), ()> {
        self.outputs.push((v.y, turn));
        Ok(())
    }
}
impl HasBraking for Fake {
    type BrakeError = ();
    fn apply_brake(&mut self, mode: BrakeMode) -> Result<(), ()> {
        self.brakes.push(mode);
        Ok(())
    }
}
impl MotionDrive for Fake {
    type Fault = ();
    fn output(
        &mut self,
        command: ozton_drivetrain::ChassisCommand,
    ) -> Result<(), ozton_drivetrain::ChassisFault<()>> {
        self.apply_command(command)
    }
    fn brake_drive(&mut self, mode: BrakeMode) -> Result<(), ()> {
        self.brakes.push(mode);
        if self.fail_stop { Err(()) } else { Ok(()) }
    }
    fn motion_active(&self) -> bool {
        self.active
    }
    fn traveled_meters(&self) -> Option<f64> {
        Some(0.)
    }
}
impl ozton_tracking::ProvidesDriveEncoders for Fake {
    fn drive_track_width(&self) -> Option<Length> {
        Some(qty!(0.3 m))
    }
    fn read_drive_positions(&self) -> [Option<Length>; 2] {
        [Some(qty!(0 m)); 2]
    }
}
impl LocalizationEstimate for Fake {
    fn is_active(&self) -> bool {
        true
    }
    fn pose(&self) -> Option<Pose> {
        None
    }
    fn pose_trusted(&self) -> bool {
        false
    }
    fn feedback(&self) -> Result<Option<Feedback>, Fault> {
        Err(Fault::Time)
    }
    fn wall_contact(&self) -> Option<WallContact> {
        None
    }
    fn release_wall_contact(&self) {}
    fn request_distance_reset(&self) {}
    fn cancel_distance_reset(&self) {}
}
#[test]
fn cancellation_precedes_user_hooks() {
    let mut drive = Fake {
        active: true,
        ..Fake::default()
    };
    let mut started = false;
    {
        let mut f = std::pin::pin!(
            Wait::new(Duration::ZERO)
                .on_start(|| started = true)
                .cancel_when(|| true)
                .run(&mut drive)
        );
        assert!(matches!(
            f.as_mut().poll(&mut Context::from_waker(Waker::noop())),
            Poll::Ready(Err(MotionError::Cancelled))
        ));
    }
    assert!(!started);
}
#[test]
fn round_trip_guidance() {
    let r = Ramsete::new().with_gains(4.0, 0.95);
    assert_eq!(r, Ramsete::new().with_config(r.config()));
    let l = LtvLqr::new().with_weights([1.; 3], [2.; 2]);
    assert_eq!(l, LtvLqr::new().with_config(l.config()));
}
impl Fake {
    fn enabled() -> Self {
        Self {
            active: true,
            ..Self::default()
        }
    }
}
fn once<F: Future>(f: F) -> Poll<F::Output> {
    std::pin::pin!(f)
        .as_mut()
        .poll(&mut Context::from_waker(Waker::noop()))
}
mod execution;

mod controllers;
mod paths;

#[test]
fn cancellation_inside_start_hook_wins_too() {
    let mut drive = Fake::enabled();
    let mut started = false;
    let result = once(
        Wait::new(Duration::ZERO)
            .cancel_when(|| true)
            .on_start(|| started = true)
            .run(&mut drive),
    );
    assert!(matches!(result, Poll::Ready(Err(MotionError::Cancelled))));
    assert!(!started);
}
