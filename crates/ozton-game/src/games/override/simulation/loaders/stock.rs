use rapier3d_f64::math::Vector;

use super::*;
use crate::simulation::field::judging::{Action, Release};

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
    revisions: [u64; 2],
    manual_west: Option<bool>,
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
        let plan = self
            .status(f)
            .controls
            .ok_or("Match loading is closed this period")?
            .evaluate(DropPlan::parse(id)?)?;
        let end = plan.loader as usize;
        let release = self.submit(plan, f, Source::Manual)?;
        self.manual_west = Some(west(f));
        self.revisions[end] += 1;
        Ok(release)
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
        if f.phase == Phase::Disabled {
            return Err("Match loading is closed this period".into());
        }
        let i = plan.loader as usize;
        plan.check_delivery(self.lifts[i], self.jobs[i].is_some())?;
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
        let end = plan.loader as usize;
        let lift = plan.lift.unwrap_or(self.lifts[end]);
        if plan.cancel {
            self.jobs[end] = None;
            self.last = Some("Cancelled remaining drops".into());
            return Ok(None);
        }
        if plan.pin.is_none() && !plan.cup {
            self.lifts[end] = lift;
            self.last = Some(format!("{:?} loader · {lift:?}", plan.loader));
            return Ok(None);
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
}

impl Stock {
    pub fn observe(&mut self, f: &Frame) {
        let manual_enabled = enabled(f);
        let station = manual_enabled.then(|| west(f));
        if self.manual_west.is_some() && self.manual_west != station {
            self.revisions = self.revisions.map(|r| r + 1);
            if self.jobs.iter().any(Option::is_some) {
                self.jobs = [None, None];
                self.last = Some("Loading closed · cancelled remaining drops".into());
            }
        }
        self.manual_west = station;
        if manual_enabled || f.phase == Phase::Disabled {
            self.scripted_lifts = [false; 2];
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

impl Stock {
    pub fn status(&self, f: &Frame) -> Status {
        let stock = self.available(f);
        Status {
            heights_m: f.slide_m.try_into().unwrap_or_default(),
            controls: enabled(f).then(|| Controls {
                lifts: self.lifts,
                revisions: self.revisions,
                pending_back: std::array::from_fn(|i| {
                    self.jobs[i]
                        .as_ref()
                        .is_some_and(|j| j.plan.entry == Entry::Back)
                }),
                pending: std::array::from_fn(|i| {
                    self.jobs[i].as_ref().map_or(0, |j| j.plan.quantity)
                }),
                pins: [Pin::Red, Pin::Blue, Pin::Yellow]
                    .into_iter()
                    .zip(stock)
                    .filter(|(p, _)| supply(f)[*p as usize] > 0)
                    .collect(),
                cups: stock[3],
                west: west(f),
            }),
        }
    }

    pub fn actions(&self, f: &Frame) -> Vec<Action> {
        let mut actions = vec![];
        if let Some(controls) = self.status(f).controls {
            for (piece, remaining) in ["red", "blue", "yellow", "cup"]
                .into_iter()
                .zip(self.available(f))
            {
                if remaining == 0 {
                    continue;
                }
                for end in ["north", "south"] {
                    let Ok(plan) = DropPlan::parse(&format!("{end}_{piece}"))
                        .and_then(|p| controls.evaluate(p))
                    else {
                        continue;
                    };
                    actions.push(Action {
                        id: serde_json::json!({
                            "loader": plan.loader, "pin": plan.pin, "cup": plan.cup,
                            "expected": plan.expected,
                        })
                        .to_string(),
                        label: format!("{end} · {piece}"),
                        remaining,
                    });
                }
            }
        }
        actions
    }
}
