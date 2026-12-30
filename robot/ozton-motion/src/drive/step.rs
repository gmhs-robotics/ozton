use std::{task::Context, time::Duration};

use ozton_drivetrain::{Drivetrain, LateralDrive};
use ozton_math::{
    control::controller::deadzone,
    geometry::{DVec2, rotation},
};
use ozton_tracking::ProvidesHeading;

use super::controllers::*;
use crate::{ControllerMotion, Decision, Demand, MotionController, MotionDrive, MotionError, Tick};

#[derive(Clone, Copy)]
pub struct ArcadeInput {
    pub forward: f64,
    pub turn: f64,
}
#[derive(Clone, Copy)]
pub struct TankInput {
    pub left: f64,
    pub right: f64,
}
#[derive(Clone, Copy)]
pub struct CurvatureInput {
    pub throttle: f64,
    pub turn: f64,
}
#[derive(Clone, Copy)]
pub struct HolonomicInput {
    pub right: f64,
    pub forward: f64,
    pub turn: f64,
}

fn mix(right: f64, forward: f64, turn: f64, deadband: f64) -> Option<Demand> {
    if !(0.0..1.0).contains(&deadband) || ![right, forward, turn].into_iter().all(f64::is_finite) {
        return None;
    }
    let [x, y, turn] = [right, forward, turn].map(|axis| deadzone(axis.clamp(-1., 1.), deadband));
    Some(Demand {
        translation: DVec2::new(x, y),
        turn,
        manual: true,
    })
}
trait Mixer<D> {
    type Input;
    fn mix(&self, input: Self::Input, drive: &D) -> Option<Demand>;
}
impl<D> Mixer<D> for Arcade {
    type Input = ArcadeInput;
    fn mix(&self, i: ArcadeInput, _: &D) -> Option<Demand> {
        mix(0., i.forward, i.turn, self.deadband)
    }
}
impl<D> Mixer<D> for Tank {
    type Input = TankInput;
    fn mix(&self, i: TankInput, _: &D) -> Option<Demand> {
        mix(
            0.,
            (i.left + i.right) * 0.5,
            (i.left - i.right) * 0.5,
            self.deadband,
        )
    }
}
impl<D> Mixer<D> for Curvature {
    type Input = CurvatureInput;
    fn mix(&self, i: CurvatureInput, _: &D) -> Option<Demand> {
        if !(0.0..=1.0).contains(&self.quick_turn_threshold) {
            return None;
        }
        let mut r = mix(0., i.throttle, i.turn, self.deadband)?;
        if r.translation.y.abs() > self.quick_turn_threshold {
            r.turn *= r.translation.y.abs();
        }
        Some(r)
    }
}
impl<M: LateralDrive, T, L> Mixer<Drivetrain<M, T, L>> for Holonomic {
    type Input = HolonomicInput;
    fn mix(&self, i: HolonomicInput, _: &Drivetrain<M, T, L>) -> Option<Demand> {
        mix(i.right, i.forward, i.turn, self.deadband)
    }
}
impl<M: LateralDrive, T: ProvidesHeading, L> Mixer<Drivetrain<M, T, L>> for FieldCentric {
    type Input = HolonomicInput;
    fn mix(&self, i: HolonomicInput, d: &Drivetrain<M, T, L>) -> Option<Demand> {
        let mut r = self.0.mix(i, d)?;
        r.translation = rotation(-d.tracking.heading()?).rotate(r.translation);
        Some(r)
    }
}
pub struct Live<C, F>(pub(super) C, pub(super) F);
pub type DriverMotion<C, F> = ControllerMotion<Live<C, F>>;
impl<D: MotionDrive, C: Mixer<D>, F, E> MotionController<D> for Live<C, F>
where
    F: FnMut(&mut Context<'_>) -> Result<Option<C::Input>, E>,
    E: std::error::Error + 'static,
{
    fn update(&mut self, d: &D, tick: Tick<'_, '_>) -> Result<Decision, MotionError<D::Fault>> {
        let Some(input) = (self.1)(tick.cx).map_err(|e| MotionError::Action(Box::new(e)))? else {
            return Ok(Decision::Disconnected);
        };
        self.0
            .mix(input, d)
            .map(Decision::Drive)
            .ok_or(MotionError::InvalidFeedback)
    }
}
pub struct Held<C, I>(pub(super) C, pub(super) I, pub(super) Duration);
impl<D: MotionDrive, C: Mixer<D, Input = I>, I: Copy> MotionController<D> for Held<C, I> {
    fn update(&mut self, d: &D, tick: Tick<'_, '_>) -> Result<Decision, MotionError<D::Fault>> {
        if tick.elapsed >= self.2 {
            return Ok(Decision::Complete);
        }
        self.0
            .mix(self.1, d)
            .map(Decision::Drive)
            .ok_or(MotionError::InvalidFeedback)
    }
}
