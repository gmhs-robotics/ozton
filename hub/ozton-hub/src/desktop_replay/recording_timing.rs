use eframe::egui as eg;
use ozton_analysis::recording_timing::StreamTiming;

use super::Replay;
use crate::theme;

impl Replay {
    pub(crate) fn recording_timing(&mut self, ui: &mut eg::Ui, streams: &[(String, StreamTiming)]) {
        ui.collapsing("Recording timing", |ui| {
            if streams.is_empty() {
                ui.label("No timestamped streams");
                return;
            }

            let selected = self.recording_stream.get_or_insert_with(|| {
                streams
                    .iter()
                    .position(|(name, _)| name.starts_with("ROBOT_POSE "))
                    .unwrap_or(0)
            });
            let name = &streams[*selected].0;
            eg::ComboBox::from_id_salt("recording_stream")
                .selected_text(name)
                .width(ui.available_width())
                .height(260.0)
                .truncate()
                .show_ui(ui, |ui| {
                    for (index, (name, _)) in streams.iter().enumerate() {
                        ui.selectable_value(selected, index, name);
                    }
                })
                .response
                .on_hover_text(&streams[*selected].0);

            let timing = &streams[*selected].1;
            theme::inspector_row(ui, "Records", &timing.records.to_string(), true);
            theme::inspector_row(
                ui,
                "Distinct sample times",
                &timing.distinct_sample_times.to_string(),
                true,
            );
            let rate = timing.observed_hz.map(|value| {
                if value < 0.001 {
                    "<0.001 Hz".to_owned()
                } else {
                    format!("{value:.3} Hz")
                }
            });
            theme::inspector_row(
                ui,
                "Observed rate",
                rate.as_deref().unwrap_or("—"),
                rate.is_some(),
            );
            let gap = timing.largest_gap_s.map(|value| {
                if value < 1.0 {
                    format!("{:.3} ms", value * 1000.0)
                } else {
                    format!("{value:.3} s")
                }
            });
            theme::inspector_row(
                ui,
                "Largest gap",
                gap.as_deref().unwrap_or("—"),
                gap.is_some(),
            );
            if let Some(missing) = timing.missing_sequences {
                theme::inspector_row(ui, "Missing pose sequences", &missing.to_string(), true);
            }
            ui.add_space(4.0);
        });
    }
}
