//! Mechanism observations from any canonical recording.
use ozton_log::JointUnit;
use ozton_scene::replay::Frame;

use crate::Form;

pub(super) fn show(ui: &mut Form, frame: Frame<'_>) {
    let mut samples = frame.joints().peekable();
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
