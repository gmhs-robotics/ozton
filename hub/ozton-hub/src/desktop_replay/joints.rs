//! Mechanism observations from any canonical recording.
use eframe::egui as eg;
use ozton_analysis::mechanism_playback;
use ozton_diagnostics::wire::JointUnit;

use crate::log::Session;

pub(super) fn show(ui: &mut eg::Ui, session: &Session, time: f64) {
    let mut samples = mechanism_playback::at(session, time).peekable();
    if samples.peek().is_none() {
        return;
    }
    ui.collapsing("Mechanisms", |ui| {
        eg::Grid::new("mechanism_positions")
            .spacing([12.0, 4.0])
            .show(ui, |ui| {
                for sample in samples {
                    let (scale, unit) = match sample.unit {
                        JointUnit::Metres => (1000.0, "mm"),
                        JointUnit::Radians => (180.0 / std::f64::consts::PI, "°"),
                    };
                    ui.label(sample.name);
                    ui.label(sample.source.label());
                    ui.monospace(format!("{:+.1} {unit}", sample.position * scale));
                    ui.monospace(sample.velocity.map_or_else(
                        || "—".to_owned(),
                        |velocity| format!("{:+.1} {unit}/s", velocity * scale),
                    ));
                    ui.end_row();
                }
            });
    });
}
