//! Live actions supplied by the recorded game.
use ozton_sim_core::{games::FieldControl, ScoreRecord};

use super::{game_ui::Sidebar, ipc::SimCommand, Form, Sim};

impl Sim {
    pub(crate) fn field_controls(&self, score: &ScoreRecord) -> Vec<FieldControl> {
        if !self.running() || self.bridge.is_none() || score.game_id != self.game.id() {
            return Vec::new();
        }
        self.game.field_controls(&score.state, &self.field_settings)
    }

    pub(crate) fn activate_control(&mut self, control: &FieldControl) {
        if let Some(bridge) = &self.bridge {
            self.game.select_control(&mut self.load_plan, control);
            bridge.send(SimCommand::GameAction(control.payload.clone()));
        }
    }

    pub(super) fn field_actions(&mut self, ui: &mut Form) {
        let Some(view) = self.view() else { return };
        let session = view.live_scene.as_ref().unwrap_or(&view.session);
        let Some(score) = crate::sim_events::sim_score_at(session, session.duration) else {
            return;
        };
        let report = &score.referee;
        if let Some(bridge) = &self.bridge {
            let handled = super::ProjectGame::find(&score.game_id).is_some_and(|game| {
                Sidebar {
                    game,
                    score: &score,
                    draft: &mut self.load_plan,
                    settings: &mut self.field_settings,
                    send: &|payload| bridge.send(SimCommand::GameAction(payload)),
                }
                .show(ui)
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
