use super::*;

impl Hub {
    pub(crate) fn apply_field_action_outcome(&mut self, outcome: FieldActionOutcome) {
        match outcome {
            FieldActionOutcome::Selected { label, .. } => self.model.notify(label),
            FieldActionOutcome::Command { feedback, .. } => self.model.notify(feedback),
            FieldActionOutcome::Blocked(reason) => self.model.fail(reason),
        }
    }

    pub(crate) fn select_sim_field_target(
        &mut self,
        id: u64,
        target: FieldPickTarget,
        open_popover: bool,
        cx: &mut Context<Self>,
    ) {
        if let FieldPickTarget::Loader(lid) = target {
            if let Some(end) = target.loader_end() {
                if let Some(tab) = self.model.field.tab_mut(id) {
                    if let Source::Simulation(sim) = &mut tab.source {
                        if sim.running() && tab.replay.follow_live {
                            let details = sim.latest_override_details();
                            let status = details.as_ref().and_then(|d| d.loaders.as_ref());
                            if FieldPickTarget::Loader(lid).is_controllable_loader(status) {
                                sim.select_override_loader(end);
                            }
                        }
                    }
                }
            }
        }
        if let Some(pane) = self.views.get_mut(&id) {
            pane.sim_selected = Some(target);
            pane.sim_popover_open = open_popover;
            pane.dirty = true;
        }
        cx.notify();
    }

    pub(crate) fn run_sim_field_action(
        &mut self,
        id: u64,
        action: impl FnOnce(&mut crate::sim::Sim) -> FieldActionOutcome,
        cx: &mut Context<Self>,
    ) {
        let outcome = self.model.field.tab_mut(id).and_then(|tab| {
            let Source::Simulation(sim) = &mut tab.source else {
                return None;
            };
            (sim.running() && tab.replay.follow_live).then(|| action(sim))
        });
        if let Some(outcome) = outcome {
            self.apply_field_action_outcome(outcome);
            if let Some(pane) = self.views.get_mut(&id) {
                pane.dirty = true;
            }
            cx.notify();
        }
    }
}
