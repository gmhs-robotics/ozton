use std::ops::RangeInclusive;

use ozton_sim_core::games::GameUi;

use super::Form;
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
