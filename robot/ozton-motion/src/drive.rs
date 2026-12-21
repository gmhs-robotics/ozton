//! Driver motion controllers (`Arcade`, `Tank`, `Curvature`, `Holonomic`) and
//! independent composable assists (`HeadingHold`, `AntiTip`).
mod heading;

use std::time::Duration;

pub use heading::{HeadingHold, HeadingLearningConfig};
use ozton_drivetrain::{ChassisCommand, Drive, Drivetrain, LateralDrive};
use ozton_math::{
    control::{Pid, controller::deadzone, drive::AntiTip as AntiTipMath},
    geometry::{DVec2, rotation},
    uom::si::f64::Angle,
};
use ozton_tracking::{ProvidesHeading, ProvidesTilt};

use crate::{Handoff, MotionError, MotionStep, StepStatus};

/// Axis read for anti-tip stability control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TiltAxis {
    Pitch,
    Roll,
}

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

/// Toggle between a normal driver effort limit and full output.
pub struct SpeedToggle {
    normal_scale: f64,
    boosted: bool,
    held: bool,
}

impl SpeedToggle {
    pub fn new(normal_scale: f64) -> Self {
        Self {
            normal_scale: if normal_scale.is_finite() {
                normal_scale.clamp(0.0, 1.0)
            } else {
                0.75
            },
            boosted: false,
            held: false,
        }
    }

    /// Update from a button level; only the rising edge changes the mode.
    /// Returns true when the mode changes.
    pub fn update(&mut self, pressed: bool) -> bool {
        let rising = pressed && !self.held;
        self.held = pressed;
        if rising {
            self.boosted = !self.boosted;
        }
        rising
    }

    pub fn scale(&self) -> f64 {
        if self.boosted { 1.0 } else { self.normal_scale }
    }

    /// Return to normal mode and require release before another toggle.
    pub fn reset(&mut self) {
        self.boosted = false;
        self.held = true;
    }
}

impl<M, T, L> DriveAssist<M, T, L> for SpeedToggle {
    fn apply(&mut self, forward: &mut f64, turn: &mut f64, _: &Drivetrain<M, T, L>, _: Duration) {
        // Normalize mixed differential effort before scaling so full throttle
        // plus steering cannot bypass the selected cap.
        let peak = (forward.abs() + turn.abs()).max(1.0);
        let scale = self.scale() / peak;
        *forward *= scale;
        *turn *= scale;
    }

    fn reset(&mut self) {
        SpeedToggle::reset(self);
    }
}

#[cfg(test)]
mod speed_toggle_tests {
    use super::SpeedToggle;

    #[test]
    fn toggles_once_per_press_and_resets_on_disconnect() {
        let mut assist = SpeedToggle::new(0.75);
        assert_eq!(assist.scale(), 0.75);
        assert!(assist.update(true));
        assert_eq!(assist.scale(), 1.0);
        assert!(!assist.update(true));
        assert!(!assist.update(false));
        assert!(assist.update(true));
        assert_eq!(assist.scale(), 0.75);
        assist.reset();
        assert!(!assist.update(true));
        assert!(!assist.update(false));
        assert!(assist.update(true));
        assert_eq!(assist.scale(), 1.0);
    }
}

/// Scales differential driver effort linearly with a measured mechanism extension.
pub struct LiftSlowdown {
    minimum_scale: f64,
    scale: f64,
}

impl LiftSlowdown {
    pub fn new(minimum_scale: f64) -> Self {
        let minimum_scale = if minimum_scale.is_finite() {
            minimum_scale.clamp(0.0, 1.0)
        } else {
            0.5
        };
        Self {
            minimum_scale,
            scale: minimum_scale,
        }
    }

    /// Set normalized extension; missing feedback conservatively uses full extension.
    pub fn update(&mut self, extension: Option<f64>) {
        let fraction = extension
            .filter(|x| x.is_finite())
            .map_or(1.0, |x| x.clamp(0.0, 1.0));
        self.scale = 1.0 - (1.0 - self.minimum_scale) * fraction;
    }

    pub fn scale(&self) -> f64 {
        self.scale
    }
}

impl<M, T, L> DriveAssist<M, T, L> for LiftSlowdown {
    fn apply(&mut self, forward: &mut f64, turn: &mut f64, _: &Drivetrain<M, T, L>, _: Duration) {
        *forward *= self.scale;
        *turn *= self.scale;
    }
}

#[cfg(test)]
mod lift_slowdown_tests {
    use super::LiftSlowdown;

    #[test]
    fn scales_with_extension_and_recovers_after_missing_feedback() {
        let mut assist = LiftSlowdown::new(0.5);
        for (height, expected) in [
            (Some(0.0), 1.0),
            (Some(0.5), 0.75),
            (Some(1.0), 0.5),
            (None, 0.5),
            (Some(f64::NAN), 0.5),
            (Some(0.0), 1.0),
        ] {
            assist.update(height);
            assert_eq!(assist.scale(), expected);
        }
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

fn clean_axes<const N: usize>(input: [f64; N], deadband: f64) -> Option<[f64; N]> {
    if !deadband.is_finite()
        || !(0.0..1.0).contains(&deadband)
        || input.iter().any(|axis| !axis.is_finite())
    {
        return None;
    }
    Some(input.map(|axis| deadzone(axis.clamp(-1.0, 1.0), deadband)))
}

/// Differential arcade driver controller (single-tick `MotionStep`).
#[derive(Clone, Copy, Debug, Default)]
pub struct Arcade {
    deadband: f64,
}

impl Arcade {
    pub const fn new() -> Self {
        Self { deadband: 0.0 }
    }

    #[must_use]
    pub const fn with_deadband(mut self, deadband: f64) -> Self {
        self.deadband = deadband;
        self
    }

    #[must_use]
    pub const fn with_assist<A>(self, assist: A) -> AssistedDriver<Self, A> {
        AssistedDriver {
            controller: self,
            assist,
        }
    }

    pub fn command(&mut self, forward: f64, turn: f64) -> DriveStep<'_, Self, ()> {
        DriveStep {
            controller: self,
            assist: None,
            axes: [0.0, forward, turn],
        }
    }
}

/// Differential tank driver controller (single-tick `MotionStep`).
#[derive(Clone, Copy, Debug, Default)]
pub struct Tank {
    deadband: f64,
}

impl Tank {
    pub const fn new() -> Self {
        Self { deadband: 0.0 }
    }

    #[must_use]
    pub const fn with_deadband(mut self, deadband: f64) -> Self {
        self.deadband = deadband;
        self
    }

    pub fn command(&mut self, left: f64, right: f64) -> DriveStep<'_, Self, ()> {
        DriveStep {
            controller: self,
            assist: None,
            axes: [0.0, (left + right) * 0.5, (left - right) * 0.5],
        }
    }
}

/// Cheesy / curvature differential driver controller.
#[derive(Clone, Copy, Debug)]
pub struct Curvature {
    deadband: f64,
    quick_turn_threshold: f64,
}

impl Default for Curvature {
    fn default() -> Self {
        Self::new()
    }
}

impl Curvature {
    pub const fn new() -> Self {
        Self {
            deadband: 0.0,
            quick_turn_threshold: 0.1,
        }
    }

    #[must_use]
    pub const fn with_deadband(mut self, deadband: f64) -> Self {
        self.deadband = deadband;
        self
    }

    #[must_use]
    pub const fn with_assist<A>(self, assist: A) -> AssistedDriver<Self, A> {
        AssistedDriver {
            controller: self,
            assist,
        }
    }

    pub fn command(&mut self, throttle: f64, turn: f64) -> DriveStep<'_, Self, ()> {
        DriveStep {
            controller: self,
            assist: None,
            axes: [0.0, throttle, turn],
        }
    }
}

/// Holonomic driver controller (supports optional field-centric rotation).
#[derive(Clone, Copy, Debug, Default)]
pub struct Holonomic {
    deadband: f64,
    field_centric: bool,
}

impl Holonomic {
    pub const fn new() -> Self {
        Self {
            deadband: 0.0,
            field_centric: false,
        }
    }

    #[must_use]
    pub const fn with_deadband(mut self, deadband: f64) -> Self {
        self.deadband = deadband;
        self
    }

    #[must_use]
    pub const fn field_centric(mut self) -> Self {
        self.field_centric = true;
        self
    }

    pub fn command(&mut self, right: f64, forward: f64, turn: f64) -> DriveStep<'_, Self, ()> {
        DriveStep {
            controller: self,
            assist: None,
            axes: [right, forward, turn],
        }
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

/// Single-tick command produced by `Arcade`/`Tank`/`Curvature`/`Holonomic`.
/// Implements [`MotionStep`] directly.
pub struct DriveStep<'a, C, A> {
    controller: &'a mut C,
    assist: Option<&'a mut A>,
    axes: [f64; 3],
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
