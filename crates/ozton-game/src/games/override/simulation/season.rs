use serde_json::Value;

use super::*;
use crate::{
    games::{GameRules, MatchFormat, PhaseDurations},
    simulation::{
        field::judging::{Finding, Inspection},
        games::{FieldControl, GameUi, ItemNode, ScorePanel, Season},
    },
};
impl Season for OverrideCompetitionField {
    #[cfg(feature = "scene")]
    fn scene(&self) -> &'static dyn crate::simulation::games::scene::Scene {
        &scene::LAYOUT
    }
    fn item_node(&self) -> Option<&'static ItemNode> {
        Some(&items::NODE)
    }
    fn field_settings(&self, ui: &mut dyn GameUi, settings: &mut Value) {
        field_controls::settings(ui, settings);
    }
    fn field_controls(&self, state: &Value, settings: &Value) -> Vec<FieldControl> {
        field_controls::buttons(state, settings)
    }
    fn select_control(&self, plan: &mut Value, control: &FieldControl) {
        if let Ok(request) = serde_json::from_str::<controls::DropPlan>(&control.payload) {
            let mut draft: controls::DropPlan =
                serde::Deserialize::deserialize(&*plan).unwrap_or_default();
            draft.loader = request.loader;
            *plan = serde_json::json!(draft);
        }
    }
    fn controls(
        &self,
        ui: &mut dyn GameUi,
        plan: &mut Value,
        state: &Value,
        send: &dyn Fn(String),
    ) -> bool {
        let Some(status) = state
            .get("loaders")
            .and_then(|v| serde::Deserialize::deserialize(v).ok())
        else {
            return false;
        };
        let mut draft = serde::Deserialize::deserialize(&*plan).unwrap_or_default();
        controls::controls(ui, &mut draft, &status, |request| {
            send(serde_json::json!(request).to_string());
        });
        *plan = serde_json::json!(draft);
        true
    }
    fn panel(&self, state: &Value) -> ScorePanel {
        let Ok(s) = <wire::Details as serde::Deserialize>::deserialize(state) else {
            return ScorePanel::default();
        };
        let rows = vec![
            (
                "Placed Pins / Cups",
                format!("{} / {}", s.placed_pins, s.placed_cups),
            ),
            (
                "Midfield R / B",
                format!("{} / {}", s.red_midfield_robots, s.blue_midfield_robots),
            ),
        ];
        let badges = s
            .toggle_states
            .iter()
            .map(|(q, state)| {
                let (tag, col) = match state {
                    ToggleState::Red => ("R", Some(Alliance::Red)),
                    ToggleState::Blue => ("B", Some(Alliance::Blue)),
                    ToggleState::Neutral => ("N", None),
                };
                let short = match q.as_str() {
                    "blue_north" => "N",
                    "blue_east" => "E",
                    "red_south" => "S",
                    "red_west" => "W",
                    other => other,
                };
                (format!("{short}:{tag}"), col)
            })
            .collect();
        ScorePanel { rows, badges }
    }
    fn id(&self) -> &'static str {
        "override"
    }
    fn title(&self) -> &'static str {
        "Override"
    }
    fn layouts(&self) -> &'static [Layout] {
        LAYOUTS
    }
    fn for_route(&self, route: &str) -> &'static Layout {
        for_route(route)
    }
    fn half_extents_m(&self) -> [f64; 2] {
        HALF_EXTENTS_M
    }
    fn phase_durations(&self, format: MatchFormat) -> PhaseDurations {
        crate::override_game::rules::Rules.phase_durations(format)
    }
    fn inspect(&self, robot: Inspection) -> Vec<Finding> {
        inspection::inspect(robot)
    }
}
