use ozton_simulator::MatchMode;

use super::super::{Data, Tab};
use crate::Form;

impl Tab {
    pub(super) fn game_section(&self, ui: &mut Form) {
        let Some(Data::Telemetry(data)) = &self.data else {
            return;
        };
        let Some(score) = data.score(&self.replay) else {
            return;
        };
        let report = &score.referee;
        if report.manual.is_empty() {
            return;
        }

        ui.card_section(
            "Game referee",
            !matches!(self.source, super::super::Source::Simulation(_)),
            |ui| {
                ui.weak(format!(
                    "{} · {}",
                    report.manual,
                    if report.provisional {
                        "Provisional"
                    } else {
                        "Final"
                    }
                ));
                let points = match score.mode {
                    MatchMode::CodingSkills | MatchMode::DriverSkills => {
                        format!("Skills {}", score.skills_score)
                    }
                    _ => format!("Red {} · Blue {}", score.red_score, score.blue_score),
                };
                ui.strong(points);
                if let Some(detail) = score.referee_score_detail() {
                    ui.label(detail);
                }
                for (index, finding) in report.findings.iter().enumerate().filter(|(_, finding)| {
                    !ozton_simulator::field::judging::is_inspection_rule(&finding.rule)
                }) {
                    ui.finding_link(self.id, &report.manual, finding, index);
                    ui.weak(format!("{:.2} s", finding.time_s));
                    ui.label(&finding.message);
                }
            },
        );
    }
}
