//! Unified playback transport, live tail follow (`◉ LIVE`), event markers, and pinned plots
//! shared identically across USB, Replay, and Simulation modes.
use eframe::egui as eg;
use ozton_analysis::analysis;

use super::Replay;
use crate::{log::Session, theme};

impl Replay {
    pub fn advance(&mut self, duration: f64, is_streaming: bool, dt: f64) {
        if is_streaming && self.follow_live {
            self.t = duration;
            self.play = false;
        } else if self.t > duration {
            self.t = duration;
        }

        if self.play {
            self.t = (self.t + dt * self.speed).min(duration);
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
        let p = theme::Palette::from_ui(ui);

        let compact = Self::compact_transport(ui.available_width());
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 4.0;
            if is_streaming {
                let (label, fill, fg) = if self.follow_live {
                    ("LIVE", p.red, eg::Color32::WHITE)
                } else {
                    ("Live", p.deep, p.red)
                };
                let live_btn = eg::Button::new(eg::RichText::new(label).size(12.5).strong().color(fg))
                    .fill(fill)
                    .stroke(eg::Stroke::new(1.0_f32, p.red))
                    .corner_radius(eg::CornerRadius::same(6))
                    .min_size(eg::vec2(62.0, 30.0));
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

            let play_label = if self.play { "Pause" } else { "Play" };
            if ui
                .add(
                    eg::Button::new(play_label)
                        .frame(false)
                        .min_size(eg::vec2(30.0, 30.0)),
                )
                .on_hover_text("Play / Pause (Space)")
                .clicked()
            {
                self.follow_live = false;
                if self.play {
                    self.play = false;
                } else {
                    self.play(s.duration);
                }
            }

            ui.menu_button(
                eg::RichText::new(format!("{}×", self.speed))
                    .size(14.0)
                    .color(p.text),
                |ui| {
                    for speed in [0.25, 0.5, 1.0, 2.0, 4.0, 8.0] {
                        if ui
                            .selectable_value(&mut self.speed, speed, format!("{speed}×"))
                            .clicked()
                        {
                            ui.close_menu();
                        }
                    }
                },
            );

            if ui
                .add(
                    eg::Button::new("Rewind")
                        .frame(false)
                        .min_size(eg::vec2(26.0, 28.0)),
                )
                .on_hover_text("Rewind to start (Home)")
                .clicked()
            {
                self.seek(0.0);
            }


            if !compact { self.scrubber(ui, s, is_streaming); }
            ui.toggle_value(&mut self.show_plots, "Graphs");
        });
        if compact {
            ui.horizontal(|ui| self.scrubber(ui, s, is_streaming));
        }
        if self.show_plots {
            self.plots(ui, s);
        }
    }

    pub(crate) fn compact_transport(width: f32) -> bool {
        width < 600.0
    }

    fn scrubber(&mut self, ui: &mut eg::Ui, s: &Session, is_streaming: bool) {
        let p = theme::Palette::from_ui(ui);
        let time_text = format!("{:05.2} / {:05.2} s", self.t, s.duration);
        let time_font = eg::FontId::monospace(13.0);
        let time_width = ui
            .painter()
            .layout_no_wrap(time_text.clone(), time_font.clone(), p.text)
            .size()
            .x;
        let graphs = if Self::compact_transport(ui.max_rect().width()) {
            0.0
        } else {
            72.0
        };
        let track_width =
            (ui.available_width() - time_width - graphs - ui.spacing().item_spacing.x).max(32.0);
        let (rect, response) =
            ui.allocate_exact_size(eg::vec2(track_width, 28.0), eg::Sense::click_and_drag());
        let denom = s.duration.max(0.001);
        let frac = (self.t / denom).clamp(0.0, 1.0) as f32;
        let mid_y = rect.center().y;
        let track_rect = eg::Rect::from_min_max(
            eg::pos2(rect.left(), mid_y - 2.0),
            eg::pos2(rect.right(), mid_y + 2.0),
        );
        ui.painter().rect_filled(track_rect, 2.0, p.border);
        let cursor_x = eg::lerp(rect.x_range(), frac);
        let filled_rect =
            eg::Rect::from_min_max(track_rect.min, eg::pos2(cursor_x, track_rect.max.y));
        ui.painter().rect_filled(filled_rect, 2.0, p.accent);

        // Event tick marks integrated directly along the scrubber track.
        let hover_x = response.hover_pos().map(|pos| pos.x);
        let mut hovered_event: Option<(f32, f64, &crate::log::Row)> = None;
        for &idx in &s.event_indices {
            let r = &s.rows[idx];
            if let Some(t) = r.time {
                let x = eg::lerp(rect.x_range(), (t / denom) as f32);
                ui.painter().line_segment(
                    [eg::pos2(x, mid_y - 6.0), eg::pos2(x, mid_y + 6.0)],
                    eg::Stroke::new(
                        1.5_f32,
                        if matches!(r.kind.as_str(), "SD_GAP" | "USB_GAP") {
                            p.red
                        } else {
                            p.muted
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

        // Crisp 4x20 accent playhead bar matching Plate 02.
        let head_rect = eg::Rect::from_center_size(eg::pos2(cursor_x, mid_y), eg::vec2(4.0, 20.0));
        ui.painter().rect_filled(head_rect, 1.0, p.accent);

        if let Some(pos) = response
            .interact_pointer_pos()
            .filter(|_| response.clicked() || response.dragged())
        {
            let next_t =
                ((pos.x - rect.left()) / rect.width().max(1.0)).clamp(0.0, 1.0) as f64 * s.duration;
            self.t = next_t.min(s.duration);
            self.play = false;
            self.follow_live = is_streaming && (s.duration - self.t).abs() < 0.02;
        }

        ui.label(eg::RichText::new(time_text).font(time_font).color(p.text));
    }

    fn initialize_channels(&mut self, s: &Session) {
        if !self.init && !s.series.is_empty() {
            self.init = true;
            self.pinned = [
                "ROBOT_POSE [source=robot].x_m",
                "ROBOT_POSE [source=robot].y_m",
                "LOCALIZATION.forward_mps",
                "PATH_TICK.cross_m",
                "PATH_TICK.forward_mps",
                "ROBOT_POSE [source=simulation].vy_mps",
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
