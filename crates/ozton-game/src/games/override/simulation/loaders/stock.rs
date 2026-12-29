use rapier3d_f64::math::Vector;

use super::*;
use crate::simulation::field::judging::Release;
mod reporting;

const HOLD_S: f64 = 0.5;

/// A profile owns its timing and retries. Manual commands may queue a batch.
enum Source {
    Manual,
    Profile { velocity: Option<[f64; 3]> },
}

struct Job {
    plan: DropPlan,
    velocity: Vector,
    next: f64,
    accepted: bool,
    manual: bool,
}

#[derive(Default)]
pub struct Stock {
    used: [u8; 4],
    lifts: [Lift; 2],
    targets: [f64; 4],
    active: bool,
    hold_until: [f64; 2],
    scripted_lifts: [bool; 2],
    jobs: [Option<Job>; 2],
    pub last: Option<String>,
}

fn supply(f: &Frame) -> [u8; 4] {
    if is_skills(f.field.mode) {
        [3, 4, 0, 7]
    } else if west(f) {
        [10, 0, 1, 10]
    } else {
        [0, 10, 1, 10]
    }
}

fn counts(plan: &DropPlan, n: u8) -> [u8; 4] {
    [
        plan.pin == Some(Pin::Red),
        plan.pin == Some(Pin::Blue),
        plan.pin == Some(Pin::Yellow),
        plan.cup,
    ]
    .map(|yes| if yes { n } else { 0 })
}

impl Stock {
    fn available(&self, f: &Frame) -> [u8; 4] {
        let mut stock = supply(f);
        let reserved = self
            .jobs
            .iter()
            .flatten()
            .filter(|j| j.manual)
            .map(|j| counts(&j.plan, j.plan.quantity));
        for taken in std::iter::once(self.used).chain(reserved) {
            for (n, used) in stock.iter_mut().zip(taken) {
                *n = n.saturating_sub(used);
            }
        }
        stock
    }

    pub fn command(
        &mut self,
        id: &str,
        f: &Frame,
    ) -> Result<Option<Release>, crate::simulation::GameError> {
        self.submit(DropPlan::parse(id)?, f, Source::Manual)
    }

    pub fn behavior(
        &mut self,
        item: &serde_json::Value,
        velocity: Option<[f64; 3]>,
        f: &Frame<'_>,
    ) -> Result<Release, crate::simulation::GameError> {
        let plan: DropPlan = serde_json::from_value(item.clone())?;
        if plan.quantity != 1 || plan.cancel || (!plan.cup && plan.pin.is_none()) {
            return Err("Each sequence entry must be one pin, cup or nested pair".into());
        }
        self.submit(plan, f, Source::Profile { velocity })?
            .ok_or_else(|| "Waiting for raised loader".into())
    }

    fn submit(
        &mut self,
        plan: DropPlan,
        f: &Frame<'_>,
        source: Source,
    ) -> Result<Option<Release>, crate::simulation::GameError> {
        // Scripted drops are governed by their profile during either enabled phase.
        let (manual, curve) = match source {
            Source::Manual => (true, None),
            Source::Profile { velocity } => (false, velocity),
        };
        let manual_enabled = enabled(f);
        if f.phase == Phase::Disabled || (manual && !manual_enabled) {
            return Err("Match loading is closed this period".into());
        }

        let end = plan.loader as usize;
        let lift = plan.lift.unwrap_or(self.lifts[end]);
        if plan.cancel {
            if plan.pin.is_some() || plan.cup || plan.lift.is_some() {
                return Err("Send cancellation separately".into());
            }
            self.jobs[end] = None;
            self.last = Some("Cancelled remaining drops".into());
            return Ok(None);
        }
        if plan.pin.is_none() && !plan.cup {
            if plan.lift.is_none() {
                return Err("Select a pin or cup".into());
            }
            if lift == Lift::Down
                && self.jobs[end]
                    .as_ref()
                    .is_some_and(|j| j.plan.entry == Entry::Back)
            {
                return Err("Cancel pending back loads before lowering".into());
            }
            self.lifts[end] = lift;
            self.last = Some(format!("{:?} loader · {lift:?}", plan.loader));
            return Ok(None);
        }
        if self.jobs[end].is_some() {
            return Err("A delivery is already queued here".into());
        }
        if plan.quantity == 0 || !(0.05..=60.).contains(&plan.interval_s) {
            return Err("Use a positive quantity and a 0.05–60 s interval".into());
        }
        if manual
            && counts(&plan, plan.quantity)
                .into_iter()
                .zip(self.available(f))
                .any(|(n, left)| n > left)
        {
            return Err("Insufficient match loads for this alliance".into());
        }
        if plan.entry == Entry::Back && lift == Lift::Down {
            return Err("Select Auto or Up for back loading".into());
        }
        let velocity = plan.velocity(curve)?;
        let release = plan.release(f, velocity);
        self.lifts[end] = lift;
        if !manual {
            if !manual_enabled {
                self.scripted_lifts[end] = true;
            }
            if release.is_none() {
                // Raise the carriage without queuing a release that could outlive its gate.
                self.hold_until[end] = f.time_s + HOLD_S;
                return Ok(None);
            }
        }
        self.jobs[end] = Some(Job {
            manual,
            plan,
            velocity,
            next: f.time_s,
            accepted: release.is_none(),
        });
        self.last = Some("Waiting for raised loader".into());
        Ok(release)
    }

    pub fn pending(&self, f: &Frame) -> Option<Release> {
        self.jobs
            .iter()
            .flatten()
            .filter(|j| f.time_s >= j.next)
            .find_map(|j| j.plan.release(f, j.velocity))
    }

    pub fn released(&mut self, end: usize, time: f64, result: Result<(), &dyn std::error::Error>) {
        let Some(job) = &mut self.jobs[end] else {
            return;
        };
        if let Err(err) = result {
            self.last = Some(err.to_string());
            if job.accepted {
                job.next = time + 0.05;
            } else {
                self.jobs[end] = None;
            }
            return;
        }
        if job.manual {
            for (n, used) in self.used.iter_mut().zip(counts(&job.plan, 1)) {
                *n += used;
            }
        }
        if job.plan.entry == Entry::Back {
            self.hold_until[end] = time + HOLD_S;
        }
        job.plan.quantity -= 1;
        job.accepted = true;
        job.next = time + job.plan.interval_s;
        self.last = Some(format!(
            "{:?} · released · {} pending",
            job.plan.loader, job.plan.quantity
        ));
        if job.plan.quantity == 0 {
            self.jobs[end] = None;
        }
    }

    pub fn observe(&mut self, f: &Frame) {
        let manual_enabled = enabled(f);
        if manual_enabled || f.phase == Phase::Disabled {
            self.scripted_lifts = [false; 2];
        }
        if !manual_enabled && self.jobs.iter().any(Option::is_some) {
            self.last = Some("Loading closed · cancelled remaining drops".into());
            self.jobs = [None, None];
        }
        if !manual_enabled && !self.scripted_lifts.contains(&true) {
            // Stop the operator at the measured height when the period ends.
            if self.active {
                self.active = false;
                for (target, height) in self.targets.iter_mut().zip(f.slide_m) {
                    *target = *height;
                }
            }
            self.hold_until = [0.; 2];
            return;
        }
        self.active = true;
        for end in 0..2 {
            if !manual_enabled && !self.scripted_lifts[end] {
                continue;
            }
            let i = index(f, end);
            let back = self.jobs[end]
                .as_ref()
                .is_some_and(|j| j.plan.entry == Entry::Back);
            // Keep the chute open through a hand-off and avoid cycling at a zone edge.
            if back || f.robot.in_zone(LoaderId::ALL[i].zone_id()) {
                self.hold_until[end] = f.time_s + HOLD_S;
            }
            let up = match self.lifts[end] {
                Lift::Auto => f.time_s < self.hold_until[end],
                Lift::Up => true,
                Lift::Down => false,
            };
            self.targets[i] = if up { STROKE } else { 0. };
        }
    }

    pub fn target(&self, i: usize) -> f64 {
        self.targets[i]
    }
}

#[cfg(test)]
mod tests;
