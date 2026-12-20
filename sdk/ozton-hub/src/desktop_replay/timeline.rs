//! Unified playback transport, live tail follow (`◉ LIVE`), event markers, and pinned plots
//! shared identically across USB, Replay, and Simulation modes.
use egui_macroquad::egui as eg;
use macroquad::time::get_frame_time;
use ozton_analysis::analysis;

use super::Replay;
use crate::{log::Session, theme};

impl Replay {
    pub fn advance(&mut self, duration: f64, is_streaming: bool) {
        if is_streaming && self.follow_live {
            self.t = duration;
            self.play = false;
        } else if self.t > duration {
            self.t = duration;
        }

        if self.play {
            self.t = (self.t + get_frame_time() as f64 * self.speed).min(duration);
            if self.t >= duration {
                self.play = false;
                if is_streaming {
                    self.follow_live = true;
                }
            }
        }
    }

    pub fn timeline_shortcuts(&mut self, ctx: &eg::Context, s: &Session, is_streaming: bool) {
        if !ctx.wants_keyboard_input() {
            if ctx.input(|i| i.key_pressed(eg::Key::Space)) {
                self.follow_live = false;
                if self.play {
                    self.play = false;
                } else {
                    self.play(s.duration);
                }
            }
            let step = if ctx.input(|i| i.modifiers.shift) {
                0.25
            } else {
                0.05
            };
            if ctx.input(|i| i.key_pressed(eg::Key::ArrowLeft)) {
                self.seek((self.t - step).max(0.0));
            }
            if ctx.input(|i| i.key_pressed(eg::Key::ArrowRight)) {
                self.seek((self.t + step).min(s.duration));
            }
            if ctx.input(|i| i.key_pressed(eg::Key::Home)) {
                self.seek(0.0);
            }
            if ctx.input(|i| i.key_pressed(eg::Key::End)) {
                if is_streaming {
                    self.jump_live(s.duration);
                } else {
                    self.seek(s.duration);
                }
            }
        }
    }

    pub fn timeline(&mut self, ui: &mut eg::Ui, s: &Session, is_streaming: bool) {
        self.initialize_channels(s);
        ui.horizontal(|ui| {
            ui.strong("Timeline");
            ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                ui.toggle_value(&mut self.show_plots, "Graphs");
            });
        });
        let p = theme::Palette::from_ui(ui);
        ui.horizontal_wrapped(|ui| {
            // Recording-style [ ◉ LIVE ] button: snaps to scrubber tail when new data is incoming.
            if is_streaming {
                let (label, fill, fg) = if self.follow_live {
                    ("◉ LIVE", p.red, eg::Color32::WHITE)
                } else {
                    ("◯ LIVE", p.deep, p.red)
                };
                let live_btn = eg::Button::new(eg::RichText::new(label).strong().color(fg))
                    .fill(fill)
                    .stroke(eg::Stroke::new(1.2_f32, p.red));
                if ui
                    .add(live_btn)
                    .on_hover_text(if self.follow_live {
                        "Following live incoming stream (scrub or pause to inspect earlier timestamps)"
                    } else {
                        "Jump to the live tail of incoming data"
                    })
                    .clicked()
                {
                    if self.follow_live {
                        self.follow_live = false;
                    } else {
                        self.jump_live(s.duration);
                    }
                }
            }

            if ui.button(if self.play { "Pause" } else { "Play" })
                .on_hover_text("Toggle playback")
                .clicked()
            {
                self.follow_live = false;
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
                    .size(16.0)
                    .monospace()
                    .color(p.accent),
            );
            ui.label(eg::RichText::new(format!("/ {:.3} s", s.duration)).color(p.dim));
        });

        ui.scope(|ui| {
            ui.spacing_mut().slider_width = (ui.available_width() - 8.0).max(1.0);
            let slider_max = s.duration.max(0.001);
            if ui
                .add(
                    eg::Slider::new(&mut self.t, 0.0..=slider_max)
                        .show_value(false)
                        .trailing_fill(true),
                )
                .on_hover_text("Scrub timeline (detaches LIVE when moved away from tail)")
                .changed()
            {
                self.t = self.t.min(s.duration);
                self.play = false;
                self.follow_live = is_streaming && (s.duration - self.t).abs() < 0.02;
            }
        });

        let (rect, response) =
            ui.allocate_exact_size(eg::vec2(ui.available_width(), 18.0), eg::Sense::click());
        ui.painter().rect_filled(rect, 3.0, p.deep);
        ui.painter().rect_stroke(
            rect,
            3.0,
            eg::Stroke::new(1.0_f32, p.border),
            eg::StrokeKind::Inside,
        );
        let hover_x = response.hover_pos().map(|pos| pos.x);
        let mut hovered_event: Option<(f32, f64, &crate::log::Row)> = None;
        let denom = s.duration.max(0.001);
        for &idx in &s.event_indices {
            let r = &s.rows[idx];
            if let Some(t) = r.time {
                let x = eg::lerp(rect.x_range(), (t / denom) as f32);
                ui.painter().line_segment(
                    [
                        eg::pos2(x, rect.top() + 1.0),
                        eg::pos2(x, rect.bottom() - 1.0),
                    ],
                    eg::Stroke::new(
                        1.5_f32,
                        if matches!(r.kind.as_str(), "SD_GAP" | "USB_GAP") {
                            p.red
                        } else {
                            p.accent
                        },
                    ),
                );
                if let Some(hx) = hover_x {
                    let dist = (hx - x).abs();
                    if dist <= 6.0 && hovered_event.is_none_or(|(best, _, _)| dist < best) {
                        hovered_event = Some((dist, t, r));
                    }
                }
            }
        }
        if let Some((_, t, r)) = hovered_event {
            let title = analysis::event_title(r);
            response.clone().on_hover_text(format!("{t:.3}s  {title}"));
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
        if let Some(pos) = response
            .interact_pointer_pos()
            .filter(|_| response.clicked())
        {
            self.seek(((pos.x - rect.left()) / rect.width()).clamp(0.0, 1.0) as f64 * s.duration);
        }
        if self.show_plots {
            self.plots(ui, s);
        }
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
                "SIM_TRUTH.vy_mps",
            ]
            .into_iter()
            .filter(|k| s.series.contains_key(*k))
            .map(str::to_owned)
            .collect();
        }
    }

    fn plots(&mut self, ui: &mut eg::Ui, s: &Session) {
        let p = theme::Palette::from_ui(ui);
        let cache_key = (s.rows.len(), s.duration.to_bits());
        if self.plot_cache_key != cache_key {
            self.plot_cache.clear();
            self.plot_cache_key = cache_key;
        }
        let link_id = eg::Id::new("replay_plots_x_link");
        eg::ScrollArea::vertical().show(ui, |ui| {
            for (index, name) in self.pinned.iter().enumerate() {
                let Some(points) = s.series.get(name) else {
                    continue;
                };
                ui.label(eg::RichText::new(name).color(p.dim).size(12.0));
                let reduced = self.plot_cache.entry(name.clone()).or_insert_with(|| {
                    let chunk = (points.len() / 1500).max(1);
                    let mut out = Vec::with_capacity((points.len() / chunk + 1) * 2);
                    for group in points.chunks(chunk) {
                        if let (Some(min), Some(max)) = (
                            group.iter().min_by(|a, b| a[1].total_cmp(&b[1])),
                            group.iter().max_by(|a, b| a[1].total_cmp(&b[1])),
                        ) {
                            if min[0] <= max[0] {
                                out.push(egui_plot::PlotPoint::new(min[0], min[1]));
                                out.push(egui_plot::PlotPoint::new(max[0], max[1]));
                            } else {
                                out.push(egui_plot::PlotPoint::new(max[0], max[1]));
                                out.push(egui_plot::PlotPoint::new(min[0], min[1]));
                            }
                        }
                    }
                    out
                });
                egui_plot::Plot::new(name)
                    .height(92.0)
                    .link_axis(link_id, [true, false])
                    .show(ui, |plot| {
                        plot.line(
                            egui_plot::Line::new(egui_plot::PlotPoints::Borrowed(
                                reduced.as_slice(),
                            ))
                            .color([p.accent, p.blue, p.green, p.red][index % 4])
                            .width(1.5_f32),
                        );
                        plot.vline(egui_plot::VLine::new(self.t).color(p.text));
                    });
            }
        });
    }
}
