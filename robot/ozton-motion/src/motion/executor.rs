use std::{
    future::poll_fn,
    task::{Context, Poll},
};

use ozton_drivetrain::{ChassisCommand, WheelCommand};
use ozton_math::qty;

use super::*;

/// The elapsed control interval and the executor's task context for nonblocking input.
pub struct Tick<'a, 'b> {
    pub dt: Duration,
    pub elapsed: Duration,
    pub cx: &'a mut Context<'b>,
}

/// A controller never owns a motor. Only the executor applies its decision.
pub enum Decision {
    Drive(Demand),
    Brake(BrakeMode),
    /// Brake and clear session state on loss of input.
    Disconnected,
    AwaitFeedback,
    Complete,
}
pub trait MotionController<D: MotionDrive> {
    fn update(
        &mut self,
        observations: &D,
        tick: Tick<'_, '_>,
    ) -> Result<Decision, MotionError<D::Fault>>;
}

/// Bind mutable per-run controller state to the shared execution loop.
pub struct ControllerMotion<C>(pub C);
impl<C> MotionOps for ControllerMotion<C> {}
impl<D: MotionDrive, C: MotionController<D>> Motion<D> for ControllerMotion<C> {
    type Error = MotionError<D::Fault>;
    fn entry_handoff(&self) -> Handoff {
        Handoff::Stop
    }
    fn handoff(&self) -> Handoff {
        Handoff::Stop
    }
    async fn execute<'c, 'a>(self, ctx: &'a mut MotionContext<'c, D>) -> Result<(), Self::Error>
    where
        Self: 'c,
        'c: 'a,
    {
        ctx.run_controller(self.0).await?;
        ctx.brake(ctx.end_brake_mode)
    }
}

impl<D: MotionDrive> MotionContext<'_, D> {
    pub(crate) async fn run_controller<C: MotionController<D>>(
        &mut self,
        mut controller: C,
    ) -> Result<(), MotionError<D::Fault>> {
        self.reset_stage();
        self.period = self
            .period_override
            .unwrap_or(crate::MotionTiming::DEFAULT.period);
        self.end_brake_mode = BrakeMode::Coast;
        let mut last_decision = Duration::ZERO;
        self.last_wheels = None;
        self.ticks(false, |ctx, tick| {
            let dt = tick.dt;
            let elapsed = tick.elapsed;
            let decision = controller.update(ctx.drive, tick)?;
            if !matches!(decision, Decision::AwaitFeedback) {
                last_decision = elapsed;
            }
            match decision {
                Decision::AwaitFeedback
                    if elapsed.saturating_sub(last_decision)
                        >= crate::MotionTiming::DEFAULT.maximum_gap =>
                {
                    return Err(MotionError::ControlGap);
                }
                Decision::AwaitFeedback => {}
                Decision::Complete => return Ok(true),
                Decision::Disconnected => {
                    ctx.reset_assists();
                    ctx.brake(BrakeMode::Brake)?;
                }
                Decision::Brake(mode) => ctx.brake(mode)?,
                Decision::Drive(request) => ctx.effort(request, dt)?,
            }
            Ok(false)
        })
        .await
    }

    /// Live inputs can be sampled immediately. A localized controller already
    /// captured its baseline and waits one period for a new observation.
    pub(crate) async fn ticks(
        &mut self,
        wait_first: bool,
        mut update: impl FnMut(&mut Self, Tick<'_, '_>) -> Result<bool, MotionError<D::Fault>>,
    ) -> Result<(), MotionError<D::Fault>> {
        let mut wait = wait_first;
        loop {
            self.check_hooks()?;
            let dt = if wait {
                let elapsed = self.wait_tick().await;
                self.check_hooks()?;
                elapsed
            } else {
                self.period
            };
            wait = true;
            let elapsed = self.stage_elapsed();
            if poll_fn(|cx| Poll::Ready(update(self, Tick { dt, elapsed, cx }))).await? {
                return self.check_active();
            }
        }
    }

    pub(crate) fn reset_assists(&mut self) {
        for assist in &mut self.assists {
            assist.reset();
        }
    }

    pub(crate) fn brake(&mut self, mode: BrakeMode) -> Result<(), MotionError<D::Fault>> {
        self.drive
            .brake_drive(mode)
            .map_err(MotionError::StopFailed)?;
        // The next slew starts at the stopped command. Residual wheel motion
        // after a reversal must not become a fresh powered reverse command.
        self.last_wheels = Some([0.; 2]);
        self.stopped = Some(mode);
        Ok(())
    }

    fn send(&mut self, command: ChassisCommand) -> Result<(), MotionError<D::Fault>> {
        self.check_active()?;
        self.stopped = None;
        self.drive.output(command)?;
        Ok(())
    }

    pub(crate) fn effort(
        &mut self,
        request: Demand,
        dt: Duration,
    ) -> Result<(), MotionError<D::Fault>> {
        let limits = self.limits()?;
        let request = self.adjusted(request, dt)?;
        let peak = if limits.normalize || limits.scale < 1.0 {
            (request.translation.x.abs() + request.translation.y.abs() + request.turn.abs()).max(1.)
        } else {
            1.
        };
        let gain = limits.scale / peak;
        let v = request.translation.clamp(
            ozton_math::geometry::DVec2::splat(-1.),
            ozton_math::geometry::DVec2::ONE,
        ) * gain;
        self.send(ChassisCommand::effort(
            v.x,
            v.y,
            -request.turn.clamp(-1., 1.) * gain,
        ))
    }

    pub(crate) fn wheels(
        &mut self,
        mut wheels: [f64; 2],
        width: f64,
        held: Option<usize>,
    ) -> Result<(), MotionError<D::Fault>> {
        let command = if let Some(side) = held {
            let mut cmds = wheels.map(|v| WheelCommand::Velocity(qty!((v) m/s)));
            cmds[side] = WheelCommand::Brake(BrakeMode::Hold);
            wheels[side] = 0.;
            ChassisCommand::Wheels(cmds)
        } else {
            ChassisCommand::Velocity {
                lateral: qty!(0 m/s),
                forward: qty!(((wheels[0]+wheels[1])*0.5) m/s),
                yaw: qty!(((wheels[1]-wheels[0])/width) rad/s),
            }
        };
        self.send(command)?;
        self.last_wheels = Some(wheels);
        Ok(())
    }
}
impl Demand {
    pub fn forward(effort: f64) -> Self {
        Self {
            translation: ozton_math::geometry::DVec2::new(0., effort),
            ..Self::default()
        }
    }
}

/// Contact and stroke controllers share the same observation watchdog.
#[derive(Default)]
pub(crate) struct Freshness {
    last: Option<Duration>,
    received: Duration,
}
impl Freshness {
    pub fn read<E>(
        &mut self,
        localization: &impl ozton_localization::LocalizationEstimate,
        elapsed: Duration,
    ) -> Result<Option<ozton_localization::Feedback>, MotionError<E>> {
        const GAP: Duration = Duration::from_millis(80);
        let fb = localization.feedback()?;
        if elapsed.saturating_sub(self.received) >= GAP {
            return Err(MotionError::ControlGap);
        }
        let Some(fb) = fb else { return Ok(None) };
        if let Some(previous) = self.last {
            if fb.time <= previous {
                return Ok(None);
            }
            if fb.time.saturating_sub(previous) > GAP {
                return Err(MotionError::ControlGap);
            }
        }
        self.last = Some(fb.time);
        self.received = elapsed;
        Ok(Some(fb))
    }
}
