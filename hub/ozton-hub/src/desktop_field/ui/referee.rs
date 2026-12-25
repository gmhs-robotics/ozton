use ozton_sim_core::{MatchMode, field::judging::Decision};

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
        let p = ui.p;
        ui.card_section("Game referee", true, |ui| {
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
            ui.label(format!(
                "{} placed pins · {} placed cups",
                score.placed_pins, score.placed_cups
            ));
            for finding in report.findings.iter().filter(|finding| {
                !ozton_sim_core::field::judging::is_inspection_rule(&finding.rule)
            }) {
                let color = match finding.decision {
                    Decision::Info => p.accent,
                    Decision::Pass => p.green,
                    Decision::Review => p.yellow,
                    Decision::Fail | Decision::Violation => p.red,
                };
                ui.colored_label(
                    color,
                    format!(
                        "{} · {:?} · {:.2}s",
                        finding.rule, finding.decision, finding.time_s
                    ),
                );
                ui.label(&finding.message);
            }
        });
    }
}
