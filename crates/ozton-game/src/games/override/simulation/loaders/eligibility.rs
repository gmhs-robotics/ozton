//! Manual actions are checked against the same inventory for presentation and dispatch.
use super::*;
use crate::simulation::GameError;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StationVersion {
    pub west: bool,
    pub loader: Loader,
    pub revision: u64,
}

impl Status {
    pub fn controls_for(&self, station: LoaderId) -> Result<&Controls, GameError> {
        let c = self
            .controls
            .as_ref()
            .ok_or("Match loading is closed this period")?;
        if c.west != (station.center_m()[0] < 0.) {
            return Err("Opponent station is read-only".into());
        }
        Ok(c)
    }

    pub fn toggle(&self, loader: Loader) -> Result<DropPlan, GameError> {
        let c = self
            .controls
            .as_ref()
            .ok_or("Match loading is closed this period")?;
        let height = self.height(!c.west, loader == Loader::North);
        let current = c.lifts[loader as usize];
        let raised = current == Lift::Up || current == Lift::Auto && height > STROKE / 2.;
        c.lift(loader, if raised { Lift::Down } else { Lift::Up })
    }
}

impl Controls {
    pub fn lift(&self, loader: Loader, lift: Lift) -> Result<DropPlan, GameError> {
        self.evaluate(DropPlan {
            loader,
            lift: Some(lift),
            ..Default::default()
        })
    }

    pub fn cancel(&self, loader: Loader) -> Result<DropPlan, GameError> {
        self.evaluate(DropPlan {
            loader,
            cancel: true,
            ..Default::default()
        })
    }

    /// Bind a draft to its station. Replaying an accepted payload cannot consume
    /// another item, even if the first release finished in a single tick.
    pub fn evaluate(&self, mut plan: DropPlan) -> Result<DropPlan, GameError> {
        let i = plan.loader as usize;
        let version = StationVersion {
            west: self.west,
            loader: plan.loader,
            revision: self.revisions[i],
        };
        if plan.expected.is_some_and(|expected| expected != version) {
            return Err("Loader changed since this action was selected".into());
        }
        plan.expected = Some(version);
        let pieces = plan.pin.is_some() || plan.cup;
        if plan.cancel {
            if pieces || plan.lift.is_some() {
                return Err("Send cancellation separately".into());
            }
            if self.pending[i] == 0 {
                return Err("No pending drops".into());
            }
        } else if !pieces {
            let lift = plan.lift.ok_or("Select a pin or cup")?;
            if lift == Lift::Down && self.pending_back[i] {
                return Err("Cancel pending back loads before lowering".into());
            }
        } else {
            plan.check_delivery(self.lifts[i], self.pending[i] > 0)?;
            let pins = plan.pin.map(|pin| {
                self.pins
                    .iter()
                    .find(|(candidate, _)| *candidate == pin)
                    .map_or(0, |(_, n)| *n)
            });
            let available = if plan.cup {
                pins.map_or(self.cups, |n| n.min(self.cups))
            } else {
                pins.unwrap_or(0)
            };
            if plan.quantity > available {
                return Err(format!("Only {available} available").into());
            }
            plan.velocity(None)?;
        }
        Ok(plan)
    }
}

impl DropPlan {
    pub(super) fn check_delivery(&self, lift: Lift, pending: bool) -> Result<(), GameError> {
        if pending {
            return Err("A delivery is already queued here".into());
        }
        if self.quantity == 0 || !(0.05..=60.).contains(&self.interval_s) {
            return Err("Use a positive quantity and a 0.05–60 s interval".into());
        }
        if self.entry == Entry::Back && self.lift.unwrap_or(lift) == Lift::Down {
            return Err("Select Auto or Up for back loading".into());
        }
        Ok(())
    }
}
