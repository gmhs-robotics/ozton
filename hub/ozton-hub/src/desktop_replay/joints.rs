//! Mechanism observations from any canonical recording.
use ozton_analysis::mechanism_playback;
use ozton_diagnostics::wire::JointUnit;

use crate::{log::Session, Form};

pub(super) fn show(ui: &mut Form, session: &Session, time: f64) {
    let mut samples = mechanism_playback::at(session, time).peekable();
    if samples.peek().is_none() {
        return;
    }
    ui.collapsing("Mechanisms", |ui| {
        ui.table("mechanism_positions", |ui| {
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
