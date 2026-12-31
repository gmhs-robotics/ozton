use super::{alignment::micros, anchor, Sessions, Source, Tab};
use crate::Form;

impl Sessions {
    pub(super) fn source_options(&mut self, ui: &mut Form, primary: &Tab, other: &Tab) -> bool {
        let key = other.input;
        let input = self.inputs[&key];
        let base = self.inputs[&primary.input];
        let compatible = primary.compatible(other);
        let toggle = ui.action(
            compatible && input.clock.is_some(),
            false,
            if primary.hidden.contains(&key) {
                "Show overlay"
            } else {
                "Hide overlay"
            },
        );
        if self
            .open
            .get(&base.session)
            .is_some_and(|state| state.capture.busy())
            || matches!(primary.source, Source::Replay { .. })
        {
            return toggle;
        }
        let time = base.clock.and_then(|c| primary.session_time(c));
        let alignment = time.map(|t| (other, t)).or_else(|| {
            input
                .clock
                .and_then(|c| other.session_time(c))
                .map(|t| (primary, t))
        });
        if let Some((target, t)) = alignment {
            let ready = [primary, other]
                .iter()
                .all(|tab| tab.history().is_some_and(|s| !s.rows.is_empty()));
            if ui.action(ready, false, "Align current cursors") {
                if let Some(meta) = self.inputs.get_mut(&target.input) {
                    meta.clock = Some(anchor(micros(target.cursor()), t));
                }
            }
        }
        if let Some(meta) = self.inputs.get_mut(&key) {
            if ui.action(
                time.is_some() && input.clock.is_some(),
                false,
                "Unlink clock",
            ) {
                meta.clock = None;
            }
        }
        toggle
    }
}
