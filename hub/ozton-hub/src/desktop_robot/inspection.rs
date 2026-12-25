use ozton_sim_core::field::judging::{Decision, Finding};

use crate::Form;

pub(super) fn ui(ui: &mut Form, findings: Option<&[Finding]>) {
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
        let p = ui.p;
        for finding in findings {
            let color = match finding.decision {
                Decision::Info => p.accent,
                Decision::Pass => p.green,
                Decision::Review => p.yellow,
                Decision::Fail | Decision::Violation => p.red,
            };
            ui.colored_label(color, format!("{} · {:?}", finding.rule, finding.decision));
            ui.label(finding.message.as_str());
        }
    });
}
