use gpui::{div, Styled};
use ozton_simulator::field::judging::{Decision, Finding};

use crate::Form;

pub(super) fn ui(ui: &mut Form, findings: Option<&[Finding]>, game: &str) {
    ui.card_section("Robot inspection", true, |ui| {
        let Some(findings) = findings else {
            ui.weak("Add a robot physics model to check starting size and motor power.");
            return;
        };
        if findings
            .iter()
            .any(|f| f.mark.as_ref().is_some_and(|m| m.sizing.is_some()))
        {
            ui.weak("Cyan shows the size limit. The finding color shows the measured robot.");
        }
        for (index, finding) in findings.iter().enumerate() {
            ui.container(
                div()
                    .flex()
                    .flex_col()
                    .min_w_0()
                    .gap_0p5()
                    .w_full()
                    .flex_none(),
                |ui| {
                    if matches!(finding.decision, Decision::Pass | Decision::Info) {
                        ui.finding_header(finding);
                    } else {
                        ui.inspection_link(game, finding, index);
                    }
                    ui.label(finding.message.as_str());
                },
            );
        }
    });
}
