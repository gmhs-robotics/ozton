use std::ops::RangeInclusive;

use ozton_simulator::{
    games::{GameUi, ProjectGame},
    ScoreRecord,
};
use serde_json::Value;

mod override_game;

use super::Form;

/// A native game sidebar can compose arbitrary GPUI elements through Form::push.
/// Only the simulator owns the bridge. Draft and display state belong to this tab.
pub(super) struct Sidebar<'a> {
    pub game: ProjectGame,
    pub score: &'a ScoreRecord,
    pub draft: &'a mut Value,
    pub viewport_controls: bool,
    pub settings: &'a mut Value,
    pub send: &'a dyn Fn(String),
}

impl Sidebar<'_> {
    pub fn show(mut self, ui: &mut Form) -> bool {
        ui.scope(self.game.id(), |ui| {
            // Keep native components alongside their game module. Older snapshots
            // and games without a component retain the portable form and actions.
            let rendered = match self.game.id() {
                "override" => override_game::show(ui, &mut self),
                _ => false,
            };
            if rendered {
                return true;
            }
            let handled = self
                .game
                .controls(ui, self.draft, &self.score.state, self.send);
            self.game.field_settings(ui, self.settings);
            handled
        })
    }
}

impl GameUi for Form<'_, '_> {
    fn row(&mut self, body: &mut dyn FnMut(&mut dyn GameUi)) {
        Form::row(self, |ui| body(ui));
    }
    fn scope(&mut self, key: &str, body: &mut dyn FnMut(&mut dyn GameUi)) {
        Form::scope(self, key, |ui| body(ui));
    }
    fn panel(&mut self, body: &mut dyn FnMut(&mut dyn GameUi)) {
        Form::panel(self, |ui| body(ui));
    }
    fn card_section(&mut self, title: &str, open: bool, body: &mut dyn FnMut(&mut dyn GameUi)) {
        Form::card_section(self, title, open, |ui| body(ui));
    }
    fn label(&mut self, text: &str) {
        Form::label(self, text);
    }
    fn weak(&mut self, text: &str) {
        Form::weak(self, text);
    }
    fn strong(&mut self, text: &str) {
        Form::strong(self, text);
    }
    fn error(&mut self, text: &str) {
        self.colored_label(self.p.danger, text);
    }
    fn toggle(&mut self, v: &mut bool, label: &str) -> bool {
        Form::toggle(self, v, label)
    }
    fn action(&mut self, enabled: bool, active: bool, label: &str) -> bool {
        Form::action(self, enabled, active, label)
    }
    fn number(&mut self, v: &mut f64, range: Option<RangeInclusive<f64>>, unit: &str) {
        Form::number(self, v, range, unit);
    }
    fn quantity(&mut self, v: &mut u8, range: Option<RangeInclusive<u8>>, unit: &str) {
        Form::number(self, v, range, unit);
    }
}
