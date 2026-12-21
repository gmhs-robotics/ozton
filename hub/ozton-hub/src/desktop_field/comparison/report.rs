use eframe::egui as eg;
use serde_json::Value;

pub(super) fn show(ui: &mut eg::Ui, report: &Value) {
    let coverage = &report["coverage"];
    let count = |field| coverage[field].as_u64().unwrap_or_default();
    ui.separator();
    ui.strong(format!(
        "{} of {} left samples matched",
        count("matched"),
        count("left_samples")
    ));
    ui.label(format!(
        "{} exact · {} interpolated",
        count("exact"),
        count("interpolated")
    ));
    if let Some(scale) = report["alignment"]["right_seconds_per_left_second"].as_f64() {
        ui.label(format!("Right-to-left clock rate {scale:.6}"));
    }
    ui.label(format!(
        "{} outside overlap · {} over gap limit · {} across pose resets",
        count("outside_right_time_range"),
        count("right_gap_exceeded"),
        count("right_lock_changed")
    ));

    if count("matched") == 0 {
        ui.label("Check the marked events and overlap between the two recordings.");
    } else {
        let residuals = &report["residuals"];
        eg::Grid::new("comparison_residuals")
            .striped(true)
            .show(ui, |ui| {
                ui.strong("Difference");
                ui.strong("RMS");
                ui.strong("95th percentile");
                ui.strong("Maximum");
                ui.end_row();
                row(ui, "Position", &residuals["translation_m"], 1_000.0, "mm");
                row(
                    ui,
                    "Heading",
                    &residuals["absolute_heading_rad"],
                    1_f64.to_degrees(),
                    "°",
                );
            });
        ui.weak("Differences assume both streams use the same field coordinates.");
    }
    for (label, source) in [("Left", &report["left"]), ("Right", &report["right"])] {
        let untrusted = source["reported_untrusted_samples"]
            .as_u64()
            .unwrap_or_default();
        let invalid = source["invalid_or_truncated_recording_frames"]
            .as_u64()
            .unwrap_or_default();
        if untrusted > 0 || invalid > 0 {
            ui.label(format!(
                "{label} · {untrusted} untrusted poses · {invalid} invalid or incomplete frames"
            ));
        }
    }
}

fn row(ui: &mut eg::Ui, label: &str, metric: &Value, scale: f64, unit: &str) {
    ui.label(label);
    for field in ["rms", "p95", "max"] {
        let value = metric[field].as_f64().map_or_else(
            || "—".to_owned(),
            |value| format!("{:.2} {unit}", value * scale),
        );
        ui.monospace(value);
    }
    ui.end_row();
}
