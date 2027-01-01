use std::time::{Duration, Instant};

use ozton_drivetrain::BrakeMode;
use ozton_math::geometry::DVec2;

use super::{Handoff, MotionAssist, MotionDrive};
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
    activation: Option<crate::activation::Token>,
    pub(crate) offset: DVec2,
    pub(crate) drive: &'a mut D,
    pub(crate) assists: Vec<Box<dyn MotionAssist<D> + 'a>>,
    pub(crate) cancel: Vec<Box<dyn FnMut() -> bool + 'a>>,
    pub(crate) deadline: Option<Instant>,
    pub(crate) period_override: Option<Duration>,
    pub(crate) period: Duration,
    pub handoff: Handoff,
    pub(crate) stopped: Option<BrakeMode>,
    pub end_brake_mode: BrakeMode,
    pub stage_timeout: Option<Duration>,
    pub stage_started: Instant,
    pub(crate) last_wheels: Option<[f64; 2]>,
    last_tick: Instant,
    start_travel: Option<f64>,
    hooks: Vec<TickHook<'a, D>>,
}

impl<'a, D: MotionDrive> MotionContext<'a, D> {
    pub(crate) fn new(drive: &'a mut D) -> Self {
        let now = Instant::now();
        let start_travel = drive.traveled_meters();
        Self {
            activation: drive.activation(),
            offset: DVec2::ZERO,
            drive,
            assists: Vec::new(),
            cancel: Vec::new(),
            deadline: None,
            period_override: None,
            period: crate::MotionTiming::DEFAULT.period,
            handoff: Handoff::Stop,
            stopped: None,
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

    /// Robot-local reference for the current run. Ordinary drivetrain runs use zero.
    pub fn offset(&self) -> DVec2 {
        self.offset
    }

    pub fn observations(&self) -> &D {
        self.drive
    }

    pub(crate) fn check_active(&mut self) -> Result<(), MotionError<D::Fault>> {
        if self.period.is_zero() || self.last_tick.checked_add(self.period).is_none() {
            return Err(MotionError::Configuration);
        }
        if self.deadline.is_some_and(|end| Instant::now() >= end) {
            return Err(MotionError::StageTimeout);
        }
        if self.cancel.iter_mut().any(|check| check()) {
            return Err(MotionError::Cancelled);
        }
        if !self.drive.still_active(self.activation) {
            return Err(MotionError::Cancelled);
        }
        if let Some(timeout) = self.stage_timeout
            && self.stage_started.elapsed() >= timeout
        {
            return Err(MotionError::StageTimeout);
        }
        Ok(())
    }

    pub fn check_hooks(&mut self) -> Result<(), MotionError<D::Fault>> {
        self.check_active()?;
        if self.hooks.is_empty() {
            return Ok(());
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
        let mut deadline = self
            .last_tick
            .checked_add(self.period)
            .unwrap_or(self.last_tick);
        if let Some(end) = self.deadline {
            deadline = deadline.min(end);
        }
        if let Some(end) = self
            .stage_timeout
            .and_then(|t| self.stage_started.checked_add(t))
        {
            deadline = deadline.min(end);
        }
        vexide::time::sleep_until(deadline).await;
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
}
