use eframe::egui as eg;
use serde_json::Value;

pub(super) fn show(ui: &mut eg::Ui, report: &Value) -> Option<(usize, f64)> {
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
        ui.label(format!(
            "Right clock advances {scale:.6} s per second on the left"
        ));
    }
    ui.label(format!(
        "{} outside overlap · {} over gap limit · {} across pose resets",
        count("outside_right_time_range"),
        count("right_gap_exceeded"),
        count("right_lock_changed")
    ));

    let mut seek = None;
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
                ui.strong("Inspect maximum");
                ui.end_row();
                for (label, key, scale, unit) in [
                    ("Position", "translation_m", 1_000.0, "mm"),
                    ("Heading", "absolute_heading_rad", 1_f64.to_degrees(), "°"),
                ] {
                    row(ui, label, &residuals[key], scale, unit);
                    let peak = &residuals["peaks"][key];
                    if let Some(target) = ui.push_id(key, |ui| peak_controls(ui, peak)).inner {
                        seek = Some(target);
                    }
                    ui.end_row();
                }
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
    seek
}

fn peak_controls(ui: &mut eg::Ui, peak: &Value) -> Option<(usize, f64)> {
    let mut seek = None;
    ui.vertical(|ui| {
        ui.horizontal(|ui| {
            for (side, (label, time, untrusted)) in [
                ("Left", "left_time_s", "left_untrusted"),
                ("Right", "right_time_s", "right_untrusted"),
            ]
            .into_iter()
            .enumerate()
            {
                if let Some(time) = peak[time].as_f64() {
                    ui.vertical(|ui| {
                        if ui.button(format!("{label} {time:.3} s")).clicked() {
                            seek = Some((side, time));
                        }
                        if peak[untrusted].as_bool() == Some(true) {
                            ui.weak("Untrusted pose");
                        }
                    });
                }
            }
        });
        if peak["right_interpolated"].as_bool() == Some(true) {
            ui.weak("Interpolated on the right");
        }
    });
    seek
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
}
