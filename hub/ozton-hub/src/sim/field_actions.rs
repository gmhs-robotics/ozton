//! Live actions supplied by the recorded game, plus direct Override field controls and shortcuts.
use ozton_sim_core::{
    games::{
        override_game::{
            controls::{drop_blocker, sync_pin},
            loaders::{Controls, DropPlan, Lift, Loader, Pin, Status},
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
        (Some(pin), true) => format!("{pin:?} pin + cup"),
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

pub(crate) fn lift_command(loader: Loader, lift: Lift, west: bool) -> FieldActionOutcome {
    let plan = DropPlan {
        loader,
        lift: Some(lift),
        ..Default::default()
    };
    let payload = serde_json::json!(plan).to_string();
    let verb = match lift {
        Lift::Up => "Raised",
        Lift::Down => "Lowered",
        Lift::Auto => "Auto lift on",
    };
    FieldActionOutcome::Command {
        loader,
        plan,
        payload,
        feedback: format!("{verb} {}", station_name(loader, west)),
    }
}

pub(crate) fn toggle_lift_command(loader: Loader, status: &Status) -> FieldActionOutcome {
    let Some(c) = &status.controls else {
        return FieldActionOutcome::Blocked("Match loading is closed this period.".into());
    };
    let height = status.height(!c.west, loader == Loader::North);
    let current = c.lifts[loader as usize];
    let raised = current == Lift::Up
        || (current == Lift::Auto && height > crate::scene::field_picking::loader_stroke_m() / 2.0);
    let next = if raised { Lift::Down } else { Lift::Up };
    lift_command(loader, next, c.west)
}

pub(crate) fn auto_lift_command(loader: Loader, status: &Status) -> FieldActionOutcome {
    let Some(c) = &status.controls else {
        return FieldActionOutcome::Blocked("Match loading is closed this period.".into());
    };
    lift_command(loader, Lift::Auto, c.west)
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
    let pending = c.pending[plan.loader as usize];
    if pending > 0 {
        return FieldActionOutcome::Blocked(format!(
            "{pending} pending on {} — cancel pending drops first.",
            station_name(plan.loader, c.west)
        ));
    }
    if let Some(reason) = drop_blocker(&plan, c) {
        return FieldActionOutcome::Blocked(reason);
    }
    plan.lift = None;
    plan.cancel = false;
    let payload = serde_json::json!(plan).to_string();
    let item = plan_summary(&plan);
    FieldActionOutcome::Command {
        loader: plan.loader,
        plan,
        payload,
        feedback: format!(
            "Dropped {item} × {} into {}",
            plan.quantity,
            station_name(plan.loader, c.west)
        ),
    }
}

pub(crate) fn quick_drop_item_command(
    loader: Loader,
    pin: Option<Pin>,
    cup: bool,
    draft: &mut Value,
    status: &Status,
) -> FieldActionOutcome {
    let Some(c) = &status.controls else {
        return FieldActionOutcome::Blocked("Match loading is closed this period.".into());
    };
    let pending = c.pending[loader as usize];
    if pending > 0 {
        return FieldActionOutcome::Blocked(format!(
            "{pending} pending on {} — cancel pending drops first.",
            station_name(loader, c.west)
        ));
    }
    let mut plan = current_drop_plan(draft, Some(c));
    plan.loader = loader;
    plan.pin = pin;
    plan.cup = cup;
    plan.quantity = 1;
    plan.lift = None;
    plan.cancel = false;
    *draft = serde_json::json!(plan);
    if let Some(reason) = drop_blocker(&plan, c) {
        return FieldActionOutcome::Blocked(reason);
    }
    let payload = serde_json::json!(plan).to_string();
    let item = plan_summary(&plan);
    FieldActionOutcome::Command {
        loader,
        plan,
        payload,
        feedback: format!("Dropped {item} into {}", station_name(loader, c.west)),
    }
}

pub(crate) fn cancel_pending_command(loader: Loader, status: &Status) -> FieldActionOutcome {
    let Some(c) = &status.controls else {
        return FieldActionOutcome::Blocked("Match loading is closed this period.".into());
    };
    let pending = c.pending[loader as usize];
    if pending == 0 {
        return FieldActionOutcome::Blocked(format!(
            "No pending drops on {}.",
            station_name(loader, c.west)
        ));
    }
    let plan = DropPlan {
        loader,
        cancel: true,
        ..Default::default()
    };
    let payload = serde_json::json!(plan).to_string();
    FieldActionOutcome::Command {
        loader,
        plan,
        payload,
        feedback: format!(
            "Cancelled {pending} pending on {}",
            station_name(loader, c.west)
        ),
    }
}

pub(crate) fn apply_keyboard_action(
    key: SimFieldKey,
    draft: &mut Value,
    status: &Status,
    fallback_west: bool,
) -> FieldActionOutcome {
    let west = status.controls.as_ref().map_or(fallback_west, |c| c.west);
    let selected = current_drop_plan(draft, status.controls.as_ref()).loader;
    match key {
        SimFieldKey::SelectLoader(loader) => {
            select_loader_plan(draft, loader, west, status.controls.as_ref())
        }
        SimFieldKey::ToggleLift => toggle_lift_command(selected, status),
        SimFieldKey::AutoLift => auto_lift_command(selected, status),
        SimFieldKey::DropPlan => drop_current_plan_command(draft, None, status),
        SimFieldKey::CancelPending => cancel_pending_command(selected, status),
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

    pub(crate) fn send_override_lift(&mut self, loader: Loader, lift: Lift) -> FieldActionOutcome {
        let Some(details) = self.latest_override_details() else {
            return FieldActionOutcome::Blocked("Field state unavailable.".into());
        };
        let Some(status) = details.loaders.as_ref() else {
            return FieldActionOutcome::Blocked("Match loaders unavailable.".into());
        };
        let Some(c) = status.controls.as_ref() else {
            return FieldActionOutcome::Blocked("Match loading is closed this period.".into());
        };
        let mut plan = current_drop_plan(&self.load_plan, Some(c));
        plan.loader = loader;
        self.load_plan = serde_json::json!(plan);
        self.dispatch_outcome(lift_command(loader, lift, c.west))
    }

    pub(crate) fn toggle_override_loader(&mut self, loader: Loader) -> FieldActionOutcome {
        let Some(details) = self.latest_override_details() else {
            return FieldActionOutcome::Blocked("Field state unavailable.".into());
        };
        let Some(status) = details.loaders.as_ref() else {
            return FieldActionOutcome::Blocked("Match loaders unavailable.".into());
        };
        let mut plan = current_drop_plan(&self.load_plan, status.controls.as_ref());
        plan.loader = loader;
        self.load_plan = serde_json::json!(plan);
        self.dispatch_outcome(toggle_lift_command(loader, status))
    }

    pub(crate) fn quick_drop_override(
        &mut self,
        loader: Loader,
        pin: Option<Pin>,
        cup: bool,
    ) -> FieldActionOutcome {
        let Some(details) = self.latest_override_details() else {
            return FieldActionOutcome::Blocked("Field state unavailable.".into());
        };
        let Some(status) = details.loaders.as_ref() else {
            return FieldActionOutcome::Blocked("Match loaders unavailable.".into());
        };
        let outcome = quick_drop_item_command(loader, pin, cup, &mut self.load_plan, status);
        self.dispatch_outcome(outcome)
    }

    pub(crate) fn drop_override_plan(&mut self, loader: Option<Loader>) -> FieldActionOutcome {
        let Some(details) = self.latest_override_details() else {
            return FieldActionOutcome::Blocked("Field state unavailable.".into());
        };
        let Some(status) = details.loaders.as_ref() else {
            return FieldActionOutcome::Blocked("Match loaders unavailable.".into());
        };
        let outcome = drop_current_plan_command(&mut self.load_plan, loader, status);
        self.dispatch_outcome(outcome)
    }

    pub(crate) fn cancel_override_pending(&mut self, loader: Loader) -> FieldActionOutcome {
        let Some(details) = self.latest_override_details() else {
            return FieldActionOutcome::Blocked("Field state unavailable.".into());
        };
        let Some(status) = details.loaders.as_ref() else {
            return FieldActionOutcome::Blocked("Match loaders unavailable.".into());
        };
        let outcome = cancel_pending_command(loader, status);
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
        let outcome = apply_keyboard_action(key, &mut self.load_plan, status, west);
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

#[cfg(test)]
mod tests {
    use ozton_sim_core::games::override_game::loaders::Entry;

    use super::*;

    fn sample_status(
        west: bool,
        lifts: [Lift; 2],
        heights_m: [f64; 4],
        pending: [u8; 2],
    ) -> Status {
        Status {
            heights_m,
            controls: Some(Controls {
                west,
                lifts,
                pending,
                pins: vec![(Pin::Red, 3), (Pin::Yellow, 2)],
                cups: 4,
            }),
        }
    }

    #[test]
    fn keyboard_select_updates_draft_loader_for_north_and_south() {
        let status = sample_status(true, [Lift::Auto; 2], [0.0; 4], [0; 2]);
        let mut draft = Value::Null;

        let out_s = apply_keyboard_action(
            SimFieldKey::SelectLoader(Loader::South),
            &mut draft,
            &status,
            true,
        );
        assert!(matches!(
            out_s,
            FieldActionOutcome::Selected {
                loader: Loader::South,
                ..
            }
        ));
        assert_eq!(current_drop_plan(&draft, None).loader, Loader::South);

        let out_n = apply_keyboard_action(
            SimFieldKey::SelectLoader(Loader::North),
            &mut draft,
            &status,
            true,
        );
        assert!(matches!(
            out_n,
            FieldActionOutcome::Selected {
                loader: Loader::North,
                ..
            }
        ));
        assert_eq!(current_drop_plan(&draft, None).loader, Loader::North);
    }

    #[test]
    fn keyboard_toggle_and_auto_lift_generate_exact_drop_plan_payloads() {
        let mut draft = Value::Null;
        // North loader (index 1) is Auto and near floor -> R raises it.
        let low = sample_status(
            true,
            [Lift::Auto, Lift::Auto],
            [0.0, 0.02, 0.0, 0.0],
            [0; 2],
        );
        match apply_keyboard_action(SimFieldKey::ToggleLift, &mut draft, &low, true) {
            FieldActionOutcome::Command { plan, payload, .. } => {
                assert_eq!(
                    plan,
                    DropPlan {
                        loader: Loader::North,
                        lift: Some(Lift::Up),
                        ..Default::default()
                    }
                );
                let parsed: DropPlan = serde_json::from_str(&payload).unwrap();
                assert_eq!(parsed, plan);
            }
            other => panic!("expected Command, got {other:?}"),
        }

        // North loader is Auto and above half-stroke -> R lowers it.
        let high = sample_status(
            true,
            [Lift::Auto, Lift::Auto],
            [0.0, 0.19, 0.0, 0.0],
            [0; 2],
        );
        match apply_keyboard_action(SimFieldKey::ToggleLift, &mut draft, &high, true) {
            FieldActionOutcome::Command { plan, .. } => {
                assert_eq!(plan.lift, Some(Lift::Down));
                assert_eq!(plan.loader, Loader::North);
            }
            other => panic!("expected Command, got {other:?}"),
        }

        // T restores Auto lift.
        let manual = sample_status(true, [Lift::Auto, Lift::Up], [0.0, 0.21, 0.0, 0.0], [0; 2]);
        match apply_keyboard_action(SimFieldKey::AutoLift, &mut draft, &manual, true) {
            FieldActionOutcome::Command { plan, payload, .. } => {
                assert_eq!(
                    plan,
                    DropPlan {
                        loader: Loader::North,
                        lift: Some(Lift::Auto),
                        ..Default::default()
                    }
                );
                assert_eq!(serde_json::from_str::<DropPlan>(&payload).unwrap(), plan);
            }
            other => panic!("expected Command, got {other:?}"),
        }
    }

    #[test]
    fn keyboard_drop_and_cancel_respect_stock_side_gap_and_pending_rules() {
        let status = sample_status(true, [Lift::Auto, Lift::Down], [0.0; 4], [0; 2]);
        let mut draft = Value::Null;

        // Empty plan is blocked by drop_blocker ("Select a pin or cup").
        assert!(matches!(
            apply_keyboard_action(SimFieldKey::DropPlan, &mut draft, &status, true),
            FieldActionOutcome::Blocked(_)
        ));

        // Quick-drop Red pin into North loader succeeds and updates draft.
        match quick_drop_item_command(Loader::North, Some(Pin::Red), false, &mut draft, &status) {
            FieldActionOutcome::Command { plan, payload, .. } => {
                assert_eq!(plan.loader, Loader::North);
                assert_eq!(plan.pin, Some(Pin::Red));
                assert!(!plan.cup);
                assert_eq!(plan.quantity, 1);
                assert_eq!(plan.lift, None);
                assert!(!plan.cancel);
                assert_eq!(serde_json::from_str::<DropPlan>(&payload).unwrap(), plan);
            }
            other => panic!("expected quick-drop Command, got {other:?}"),
        }

        // Now G repeats the draft drop cleanly.
        assert!(matches!(
            apply_keyboard_action(SimFieldKey::DropPlan, &mut draft, &status, true),
            FieldActionOutcome::Command { .. }
        ));

        // Side-gap entry while loader is Down must be blocked (never bypasses rules).
        let mut side_plan = current_drop_plan(&draft, status.controls.as_ref());
        side_plan.entry = Entry::Back;
        draft = serde_json::json!(side_plan);
        assert!(matches!(
            apply_keyboard_action(SimFieldKey::DropPlan, &mut draft, &status, true),
            FieldActionOutcome::Blocked(_)
        ));

        // Cancel when pending == 0 is blocked cleanly; when pending > 0 sends cancel: true.
        assert!(matches!(
            apply_keyboard_action(SimFieldKey::CancelPending, &mut draft, &status, true),
            FieldActionOutcome::Blocked(_)
        ));
        let busy = sample_status(true, [Lift::Auto, Lift::Auto], [0.0; 4], [0, 2]);
        match apply_keyboard_action(SimFieldKey::CancelPending, &mut draft, &busy, true) {
            FieldActionOutcome::Command { plan, payload, .. } => {
                assert_eq!(
                    plan,
                    DropPlan {
                        loader: Loader::North,
                        cancel: true,
                        ..Default::default()
                    }
                );
                assert_eq!(serde_json::from_str::<DropPlan>(&payload).unwrap(), plan);
            }
            other => panic!("expected cancel Command, got {other:?}"),
        }

        // Closed period blocks all commands.
        let closed = Status {
            heights_m: [0.0; 4],
            controls: None,
        };
        assert!(matches!(
            apply_keyboard_action(SimFieldKey::ToggleLift, &mut draft, &closed, true),
            FieldActionOutcome::Blocked(_)
        ));
        assert!(matches!(
            apply_keyboard_action(SimFieldKey::DropPlan, &mut draft, &closed, true),
            FieldActionOutcome::Blocked(_)
        ));
    }
}
