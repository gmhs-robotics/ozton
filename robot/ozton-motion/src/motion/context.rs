use std::time::{Duration, Instant};

use ozton_drivetrain::BrakeMode;

use super::{Handoff, MotionDrive, MotionStep, StepStatus};
use crate::MotionError;

/// Control decision returned by tick hooks inside [`MotionContext`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TickControl {
    Continue,
    Cancel,
}

type TickHook<'a, D> = Box<dyn FnMut(&D, Duration, f64) -> TickControl + 'a>;

/// Execution context shared across chained motions so continuous handoffs skip braking.
pub struct MotionContext<'a, D: MotionDrive> {
    pub drive: &'a mut D,
    pub period: Duration,
    pub handoff: Handoff,
    pub end_brake_mode: BrakeMode,
    pub stage_timeout: Option<Duration>,
    pub stage_started: Instant,
    pub(crate) last_wheels: Option<[f64; 2]>,
    last_tick: Instant,
    start_travel: Option<f64>,
    hooks: Vec<TickHook<'a, D>>,
}

impl<'a, D: MotionDrive> MotionContext<'a, D> {
    pub fn new(drive: &'a mut D) -> Self {
        let now = Instant::now();
        let start_travel = drive.traveled_meters();
        Self {
            drive,
            period: Duration::from_millis(10),
            handoff: Handoff::Stop,
            end_brake_mode: BrakeMode::Coast,
            stage_timeout: None,
            stage_started: now,
            last_wheels: None,
            last_tick: now,
            start_travel,
            hooks: Vec::new(),
        }
    }

    pub fn reset_stage(&mut self) {
        let now = Instant::now();
        self.stage_started = now;
        self.last_tick = now;
        self.start_travel = self.drive.traveled_meters();
    }

    pub fn stage_elapsed(&self) -> Duration {
        self.stage_started.elapsed()
    }

    pub fn stage_distance(&self) -> f64 {
        match (self.start_travel, self.drive.traveled_meters()) {
            (Some(start), Some(now)) => (now - start).abs(),
            _ => 0.0,
        }
    }

    pub fn check_hooks(&mut self) -> Result<(), MotionError<D::Fault>> {
        if !self.drive.motion_active() {
            return Err(MotionError::Cancelled);
        }
        if let Some(timeout) = self.stage_timeout
            && self.stage_started.elapsed() >= timeout
        {
            return Err(MotionError::StageTimeout);
        }
        let elapsed = self.stage_elapsed();
        let dist = self.stage_distance();
        for hook in &mut self.hooks {
            if hook(self.drive, elapsed, dist) == TickControl::Cancel {
                return Err(MotionError::Cancelled);
            }
        }
        Ok(())
    }

    pub async fn wait_tick(&mut self) -> Duration {
        let deadline = self.last_tick + self.period;
        #[cfg(not(test))]
        vexide::time::sleep_until(deadline).await;
        #[cfg(test)]
        {
            let rem = deadline.saturating_duration_since(Instant::now());
            if !rem.is_zero() {
                std::thread::sleep(rem);
            }
        }
        let now = Instant::now();
        let dt = now
            .saturating_duration_since(self.last_tick)
            .max(Duration::from_millis(1));
        self.last_tick = now;
        dt
    }

    pub(crate) fn push_hook(&mut self, hook: TickHook<'a, D>) {
        self.hooks.push(hook);
    }

    pub(crate) fn pop_hook(&mut self) {
        self.hooks.pop();
    }

    /// Execute any [`MotionStep`] inside this context until it returns [`StepStatus::Done`].
    pub async fn run_step<S>(&mut self, mut step: S) -> Result<(), MotionError<D::Fault>>
    where
        S: MotionStep<D, Error = MotionError<D::Fault>>,
    {
        self.reset_stage();
        step.reset();
        loop {
            self.check_hooks()?;
            let dt = self.wait_tick().await;
            self.check_hooks()?;
            match step.step(self.drive, dt)? {
                StepStatus::Running => {}
                StepStatus::Done => return Ok(()),
            }
        }
    }
}
