//! Mechanism observations from any canonical recording.
use eframe::egui as eg;

use crate::log::{Row, Session};

const MAX_SAMPLE_AGE_S: f64 = 0.25;

pub(crate) fn observations(session: &Session, time: f64) -> impl Iterator<Item = &Row> {
    const PREFIX: &str = "JOINT_POSITION [";
    session
        .streams
        .range(PREFIX.to_owned()..)
        .take_while(|(stream, _)| stream.starts_with(PREFIX))
        .filter_map(move |(stream, _)| session.latest(stream, time))
        .filter(move |row| row.time.is_some_and(|at| time - at <= MAX_SAMPLE_AGE_S))
}

pub(super) fn show(ui: &mut eg::Ui, session: &Session, time: f64) {
    let mut samples = observations(session, time).peekable();
    if samples.peek().is_none() {
        return;
    }
    ui.collapsing("Mechanisms", |ui| {
        eg::Grid::new("mechanism_positions")
            .spacing([12.0, 4.0])
            .show(ui, |ui| {
                for sample in samples {
                    let Some(position) = sample.num("position") else {
                        continue;
                    };
                    let (scale, unit) = match sample.text("unit") {
                        "m" => (1000.0, "mm"),
                        "rad" => (180.0 / std::f64::consts::PI, "°"),
                        _ => continue,
                    };
                    ui.label(sample.text("name"));
                    ui.label(sample.text("source"));
                    ui.monospace(format!("{:+.1} {unit}", position * scale));
                    if let Some(velocity) = sample.num("velocity") {
                        ui.monospace(format!("{:+.1} {unit}/s", velocity * scale));
                    }
                    ui.end_row();
                }
            });
    });
}
