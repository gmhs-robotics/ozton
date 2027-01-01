//! Live actions supplied by the recorded game, plus direct Override field controls and shortcuts.
use ozton_simulator::{
    games::{
        override_game::{
            controls::sync_pin,
            loaders::{Controls, DropPlan, Lift, Loader, Status},
            wire::Details,
            LoaderId,
        },
        FieldControl,
    },
    ScoreRecord,
};
use serde::Deserialize;
use serde_json::Value;

use super::{game_ui::Sidebar, ipc::SimCommand, Form, Sim};
mod load_edit;
pub(crate) use load_edit::LoadEdit;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum SimFieldKey {
    SelectLoader(Loader),
    ToggleLift,
    AutoLift,
    DropPlan,
    CancelPending,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) enum FieldActionOutcome {
    Selected {
        loader: Loader,
        label: String,
    },
    Command {
        loader: Loader,
        plan: DropPlan,
        payload: String,
        feedback: String,
    },
    Blocked(String),
}

pub(crate) fn parse_override_details(score: &ScoreRecord) -> Option<Details> {
    if score.game_id != "override" {
        return None;
    }
    Details::deserialize(&score.state).ok()
}

pub(crate) fn loader_id_for(loader: Loader, west: bool) -> LoaderId {
    match (west, loader) {
        (true, Loader::North) => LoaderId::WestNorth,
        (true, Loader::South) => LoaderId::WestSouth,
        (false, Loader::North) => LoaderId::EastNorth,
        (false, Loader::South) => LoaderId::EastSouth,
    }
}

pub(crate) fn station_name(loader: Loader, west: bool) -> String {
    let team = if west { "Red" } else { "Blue" };
    let end = match loader {
        Loader::North => "North",
        Loader::South => "South",
    };
    format!("{team} {end} loader")
}

pub(crate) fn plan_summary(plan: &DropPlan) -> String {
    match (plan.pin, plan.cup) {
        (Some(pin), true) if plan.pin_below => format!("{pin:?} pin → Cup"),
        (Some(pin), true) => format!("Cup → {pin:?} pin"),
        (Some(pin), false) => format!("{pin:?} pin"),
        (None, true) => "Cup".into(),
        (None, false) => "plan".into(),
    }
}

pub(crate) fn current_drop_plan(draft: &Value, controls: Option<&Controls>) -> DropPlan {
    let mut plan = DropPlan::deserialize(draft).unwrap_or_default();
    if let Some(c) = controls {
        sync_pin(&mut plan, c);
    }
    plan
}

pub(crate) fn select_loader_plan(
    draft: &mut Value,
    loader: Loader,
    west: bool,
    controls: Option<&Controls>,
) -> FieldActionOutcome {
    let mut plan = current_drop_plan(draft, controls);
    plan.loader = loader;
    *draft = serde_json::json!(plan);
    FieldActionOutcome::Selected {
        loader,
        label: format!("Selected {}", station_name(loader, west)),
    }
}

fn command(
    request: Result<DropPlan, ozton_simulator::GameError>,
    west: bool,
) -> FieldActionOutcome {
    let plan = match request {
        Ok(plan) => plan,
        Err(error) => return FieldActionOutcome::Blocked(error.to_string()),
    };
    let loader = plan.loader;
    let action = if plan.cancel {
        "Cancel pending drops".into()
    } else if let Some(lift) = plan.lift {
        format!("Lift {lift:?}")
    } else {
        format!("Drop {} × {}", plan_summary(&plan), plan.quantity)
    };
    FieldActionOutcome::Command {
        loader,
        plan,
        payload: serde_json::json!(plan).to_string(),
        feedback: format!("{action} requested · {}", station_name(loader, west)),
    }
}

pub(crate) fn drop_current_plan_command(
    draft: &mut Value,
    loader_override: Option<Loader>,
    status: &Status,
) -> FieldActionOutcome {
    let Some(c) = &status.controls else {
        return FieldActionOutcome::Blocked("Match loading is closed this period.".into());
    };
    let mut plan = current_drop_plan(draft, Some(c));
    if let Some(loader) = loader_override {
        plan.loader = loader;
        *draft = serde_json::json!(plan);
    }
    plan.lift = None;
    plan.cancel = false;
    command(c.evaluate(plan), c.west)
}

pub(crate) fn apply_keyboard_action(
    key: SimFieldKey,
    draft: &mut Value,
    status: &Status,
) -> FieldActionOutcome {
    let Some(c) = status.controls.as_ref() else {
        return FieldActionOutcome::Blocked("Match loading is closed this period.".into());
    };
    let selected = current_drop_plan(draft, Some(c)).loader;
    match key {
        SimFieldKey::SelectLoader(loader) => select_loader_plan(draft, loader, c.west, Some(c)),
        SimFieldKey::ToggleLift => command(status.toggle(selected), c.west),
        SimFieldKey::AutoLift => command(c.lift(selected, Lift::Auto), c.west),
        SimFieldKey::DropPlan => drop_current_plan_command(draft, None, status),
        SimFieldKey::CancelPending => command(c.cancel(selected), c.west),
    }
}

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

    pub(crate) fn latest_override_details(&self) -> Option<Details> {
        let view = self.view()?;
        let session = view.live_scene.as_ref().unwrap_or(&view.session);
        let score = crate::sim_events::sim_score_at(session, session.duration)?;
        parse_override_details(&score)
    }

    pub(crate) fn current_override_plan(&self) -> DropPlan {
        let details = self.latest_override_details();
        let controls = details
            .as_ref()
            .and_then(|d| d.loaders.as_ref()?.controls.as_ref());
        current_drop_plan(&self.load_plan, controls)
    }

    fn dispatch_outcome(&self, outcome: FieldActionOutcome) -> FieldActionOutcome {
        if let FieldActionOutcome::Command { payload, .. } = &outcome {
            if let Some(bridge) = &self.bridge {
                bridge.send(SimCommand::GameAction(payload.clone()));
            }
        }
        outcome
    }

    pub(crate) fn select_override_loader(&mut self, loader: Loader) -> FieldActionOutcome {
        let details = self.latest_override_details();
        let controls = details
            .as_ref()
            .and_then(|d| d.loaders.as_ref()?.controls.as_ref());
        let west = controls.map_or_else(|| self.west_side(), |c| c.west);
        select_loader_plan(&mut self.load_plan, loader, west, controls)
    }

    pub(crate) fn send_override_plan(
        &mut self,
        station: LoaderId,
        plan: DropPlan,
    ) -> FieldActionOutcome {
        let Some(status) = self.latest_override_details().and_then(|d| d.loaders) else {
            return FieldActionOutcome::Blocked("Match loaders unavailable.".into());
        };
        let c = match status.controls_for(station) {
            Ok(c) => c,
            Err(error) => return FieldActionOutcome::Blocked(error.to_string()),
        };
        if loader_id_for(plan.loader, c.west) != station {
            return FieldActionOutcome::Blocked("Loader station changed.".into());
        }
        let outcome = command(c.evaluate(plan), c.west);
        if matches!(outcome, FieldActionOutcome::Command { .. }) {
            select_loader_plan(&mut self.load_plan, plan.loader, c.west, Some(c));
        }
        self.dispatch_outcome(outcome)
    }

    pub(crate) fn handle_override_key(
        &mut self,
        key: SimFieldKey,
    ) -> Option<(FieldActionOutcome, LoaderId)> {
        let details = self.latest_override_details()?;
        let status = details.loaders.as_ref()?;
        let west = status
            .controls
            .as_ref()
            .map_or_else(|| self.west_side(), |c| c.west);
        let outcome = apply_keyboard_action(key, &mut self.load_plan, status);
        let outcome = self.dispatch_outcome(outcome);
        let loader = match &outcome {
            FieldActionOutcome::Selected { loader, .. }
            | FieldActionOutcome::Command { loader, .. } => *loader,
            FieldActionOutcome::Blocked(_) => {
                current_drop_plan(&self.load_plan, status.controls.as_ref()).loader
            }
        };
        Some((outcome, loader_id_for(loader, west)))
    }

    pub(super) fn field_actions(&mut self, ui: &mut Form, viewport_controls: bool) {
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
                    viewport_controls,
                    send: &|payload| bridge.send(SimCommand::GameAction(payload)),
                }
                .show(ui)
            });
            if !handled && !report.actions.is_empty() {
                ui.stack(|ui| {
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

impl Sim {
    pub(crate) fn drag_piece(&self, action: ozton_simulator::protocol::PieceDrag) {
        if let Some(bridge) = &self.bridge {
            bridge.send(SimCommand::PieceDrag(action));
        }
    }
}
