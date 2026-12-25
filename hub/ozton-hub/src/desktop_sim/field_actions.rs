//! Live field controls use the simulator’s loader inventory.
use super::{Form, Sim, ipc::SimCommand};

impl Sim {
    pub(super) fn field_actions(&mut self, ui: &mut Form) {
        let Some(view) = self.view() else { return };
        let session = view.live_scene.as_ref().unwrap_or(&view.session);
        let Some(score) = crate::sim_events::sim_score_at(session, session.duration) else {
            return;
        };
        let report = &score.referee;
        if report.manual.is_empty() {
            return;
        }
        if let Some(bridge) = &self.bridge {
            if let Some(status) = &score.loaders {
                super::override_game::controls(ui, &mut self.load_plan, status, |request| {
                    let payload =
                        serde_json::to_string(&request).expect("serializable loader controls");
                    bridge.send(SimCommand::GameAction(payload));
                });
            } else if !report.actions.is_empty() {
                ui.panel(|ui| {
                    ui.strong("Field actions");
                    for action in &report.actions {
                        if ui.button(format!("{} ({})", action.label, action.remaining)) {
                            bridge.send(SimCommand::GameAction(action.id.clone()));
                        }
                    }
                });
            }
        }
        if let Some(result) = &report.last_action {
            ui.weak(result);
        }
    }
}
