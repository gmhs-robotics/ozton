//! Playback transport, recorded event markers and pinned plots.
use egui_macroquad::egui as eg;
use macroquad::time::get_frame_time;
use ozton_hub::analysis;

use super::Replay;
use crate::{log::Session, theme};

impl Replay {
    pub fn timeline(&mut self, ui: &mut eg::Ui, s: &Session) {
        self.initialize_channels(s);
        if self.play {
            self.t = (self.t + get_frame_time() as f64 * self.speed).min(s.duration);
            if self.t >= s.duration {
                self.play = false;
            }
        }
        let p = theme::Palette::from_ui(ui);
        ui.horizontal_wrapped(|ui| {
            if theme::primary(ui, if self.play { "Pause" } else { "Play" })
                .on_hover_text("Toggle recorded playback")
                .clicked()
            {
                if self.play {
                    self.play = false;
                } else {
                    self.play(s.duration);
                }
            }
            if ui
                .button("Start")
                .on_hover_text("Rewind to the beginning of this session")
                .clicked()
            {
                self.seek(0.0);
            }
            if let Some(time) = s
                .latest("LOCALIZATION_REGISTER", s.duration)
                .and_then(|r| r.time)
            {
                if ui
                    .button("Registration")
                    .on_hover_text("Jump to the last recorded field registration")
                    .clicked()
                {
                    self.seek(time);
                }
            }
            eg::ComboBox::from_id_salt("speed")
                .selected_text(format!("{}×", self.speed))
                .show_ui(ui, |ui| {
                    for speed in [0.25, 0.5, 1.0, 2.0, 4.0, 8.0] {
                        ui.selectable_value(&mut self.speed, speed, format!("{speed}×"));
                    }
                });
            ui.label(
                eg::RichText::new(format!("{:.3}", self.t))
                    .size(23.0)
                    .monospace()
                    .color(p.accent),
            );
            ui.label(eg::RichText::new(format!("/ {:.3} s", s.duration)).color(p.dim));
        });
        ui.scope(|ui| {
            ui.spacing_mut().slider_width = (ui.available_width() - 8.0).max(1.0);
            if ui
                .add(
                    eg::Slider::new(&mut self.t, 0.0..=s.duration)
                        .show_value(false)
                        .trailing_fill(true),
                )
                .on_hover_text("Scrub the recording")
                .changed()
            {
                self.play = false;
            }
        });
        let (rect, response) =
            ui.allocate_exact_size(eg::vec2(ui.available_width(), 18.0), eg::Sense::click());
        ui.painter().rect_filled(rect, 0.0, p.deep);
        ui.painter().rect_stroke(
            rect,
            0.0,
            eg::Stroke::new(1.0_f32, p.border),
            eg::StrokeKind::Inside,
        );
        for r in s.rows.iter().filter(|r| analysis::event(r)) {
            if let Some(t) = r.time {
                let x = eg::lerp(rect.x_range(), (t / s.duration.max(0.001)) as f32);
                ui.painter().line_segment(
                    [eg::pos2(x, rect.top()), eg::pos2(x, rect.bottom())],
                    eg::Stroke::new(1.0_f32, if matches!(r.kind.as_str(), "SD_GAP" | "USB_GAP") { p.red } else { p.accent }),
                );
            }
        }
        let cursor = eg::lerp(
            rect.x_range(),
            (self.t / s.duration.max(0.001)).clamp(0.0, 1.0) as f32,
        );
        ui.painter().line_segment(
            [
                eg::pos2(cursor, rect.top()),
                eg::pos2(cursor, rect.bottom()),
            ],
            eg::Stroke::new(2.0_f32, p.text),
        );
        if let Some(p) = response
            .interact_pointer_pos()
            .filter(|_| response.clicked())
        {
            self.t = ((p.x - rect.left()) / rect.width()).clamp(0.0, 1.0) as f64 * s.duration;
            self.play = false;
        }
        self.plots(ui, s);
    }

    pub fn live_timeline(&mut self, ui: &mut eg::Ui, s: &Session) {
        self.initialize_channels(s);
        ui.horizontal(|ui| {
            ui.strong("LIVE");
            ui.label(format!("{:.3} s · rolling telemetry window", s.duration));
        });
        self.plots(ui, s);
    }

    fn initialize_channels(&mut self, s: &Session) {
        if !self.init && !s.series.is_empty() {
            self.init = true;
            self.pinned = [
                "LOCALIZATION_POSE [source=estimate].x_m",
                "LOCALIZATION_POSE [source=estimate].y_m",
                "LOCALIZATION.forward_mps",
                "PATH_TICK.cross_m",
                "PATH_TICK.forward_mps",
            ]
            .into_iter()
            .filter(|k| s.series.contains_key(*k))
            .map(str::to_owned)
            .collect();
        }
    }

    fn plots(&self, ui: &mut eg::Ui, s: &Session) {
        let p = theme::Palette::from_ui(ui);
        eg::ScrollArea::vertical().show(ui, |ui| {
            for (index, name) in self.pinned.iter().enumerate() {
                if let Some(points) = s.series.get(name) {
                    ui.label(eg::RichText::new(name).color(p.dim).size(13.0));
                    // Bounded preview; bucket min/max so brief extrema are not lost.
                    let mut reduced = Vec::new();
                    let chunk = (points.len() / 1500).max(1);
                    for group in points.chunks(chunk) {
                        if let (Some(min), Some(max)) = (
                            group.iter().min_by(|a, b| a[1].total_cmp(&b[1])),
                            group.iter().max_by(|a, b| a[1].total_cmp(&b[1])),
                        ) {
                            if min[0] <= max[0] {
                                reduced.push(*min);
                                reduced.push(*max);
                            } else {
                                reduced.push(*max);
                                reduced.push(*min);
                            }
                        }
                    }
                    egui_plot::Plot::new(name).height(95.0).show(ui, |plot| {
                        plot.line(
                            egui_plot::Line::new(egui_plot::PlotPoints::from(reduced))
                                .color([p.accent, p.blue, p.green, p.red][index % 4])
                                .width(1.5_f32),
                        );
                        plot.vline(egui_plot::VLine::new(self.t).color(p.text));
                    });
                }
            }
        });
    }
}
