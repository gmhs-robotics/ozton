//! Live actions supplied by the recorded game.
use super::{ipc::SimCommand, Form, Sim};

impl Sim {
    pub(super) fn field_actions(&mut self, ui: &mut Form) {
        let Some(view) = self.view() else { return };
        let session = view.live_scene.as_ref().unwrap_or(&view.session);
        let Some(score) = crate::sim_events::sim_score_at(session, session.duration) else {
            return;
        };
        let report = &score.referee;
        if let Some(bridge) = &self.bridge {
            let handled = super::ProjectGame::find(&score.game_id).is_some_and(|game| {
                game.controls(ui, &mut self.load_plan, &score.state, &|payload| {
                    bridge.send(SimCommand::GameAction(payload))
                })
            });
            if !handled && !report.actions.is_empty() {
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
