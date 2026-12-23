//! Rule names, available controls and inventory come from the active game.
use std::sync::{Arc, LazyLock};

use gpui::{prelude::*, *};

fn whistle() -> impl IntoElement {
    static ICON: LazyLock<Arc<Image>> = LazyLock::new(|| {
        Arc::new(Image::from_bytes(ImageFormat::Svg,
        br##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24" fill="none" stroke="#ef4444" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M8 9h2v3h4V9h8v4l-8 3a6 6 0 1 1-6-7Z"/><circle cx="8" cy="15" r="2"/><path d="m8 4 1 2m3-4v3m4-1-1 2"/></svg>"##.to_vec()))
    });
    img(ICON.clone()).size(px(17.)).flex_none()
}
use ozton_sim_core::field::judging::Decision;

use super::{ipc::SimCommand, Form, Sim};

impl Sim {
    pub(super) fn referee_panel(&mut self, ui: &mut Form) {
        let Some(view) = self.view() else { return };
        let session = view.live_scene.as_ref().unwrap_or(&view.session);
        let Some(score) = crate::sim_events::sim_score_at(session, session.duration) else {
            return;
        };
        let report = &score.referee;
        if report.manual.is_empty() {
            return;
        }
        let p = ui.p;
        if let Some(bridge) = &self.bridge {
            if let Some(status) = &score.loaders {
                super::override_game::controls(ui, &mut self.load_plan, status, |request| {
                    let payload =
                        serde_json::to_string(&request).expect("serializable loader controls");
                    bridge.send(SimCommand::GameAction(payload));
                });
            } else if !report.actions.is_empty() {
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
        let flags = report
            .findings
            .iter()
            .filter(|r| matches!(r.decision, Decision::Fail | Decision::Violation))
            .count();
        ui.card_section(
            format!("Referee and inspection · {flags} flags"),
            false,
            |ui| {
                ui.strong(&report.manual);
                if report.provisional {
                    ui.weak("Provisional score");
                }
                if !report.zones.is_empty() {
                    ui.label(format!("In {}", report.zones.join(", ")));
                }
                for row in &report.findings {
                    let color = match row.decision {
                        Decision::Pass => p.green,
                        Decision::Review => p.yellow,
                        Decision::Fail | Decision::Violation => p.red,
                    };
                    let mut line = div().flex().items_center().gap(px(6.)).text_color(color);
                    if row.decision != Decision::Pass {
                        line = line.child(whistle());
                    }
                    ui.push(line.child(format!(
                        "{} · {:?} · {:.2}s",
                        row.rule, row.decision, row.time_s
                    )));
                    ui.label(&row.message);
                }
            },
        );
    }
}
