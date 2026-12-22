use eframe::egui as eg;

use super::super::{render::paint_tab_3d, Data, Source, SplitMode, Tab, Workspace};
use crate::{desktop_replay::draw_fps_overlay, theme};

impl Tab {
    pub(super) fn timeline_panel(&mut self, ctx: &eg::Context, hidden: bool, shortcuts: bool) {
        let Some(Data::Telemetry(data)) = &self.data else {
            return;
        };
        let Some(session) = &data.session else {
            return;
        };
        // Driver uses arrow keys for steering and space for the B button.
        let driving = matches!(&self.source, Source::Simulation(sim) if sim.is_driver_active());
        if shortcuts && !driving {
            self.replay.timeline_shortcuts(ctx, session, data.streaming);
        }
        self.replay.brain_screen.update(ctx, session, self.replay.t);
        if hidden {
            return;
        }
        let p = theme::Palette::from_ui_context(ctx);
        let frame = eg::Frame::new()
            .fill(p.panel)
            .stroke(eg::Stroke::new(1.0_f32, p.border))
            .inner_margin(eg::Margin::symmetric(12, 10));
        let width = ctx.available_rect().width() - frame.total_margin().sum().x;
        let compact = crate::desktop_replay::Replay::compact_transport(width);
        let transport = if compact { 94.0 } else { 56.0 };
        let min = if self.replay.show_plots {
            transport + 100.0
        } else {
            transport
        };
        let max = if self.replay.show_plots {
            (ctx.available_rect().height() * 0.5).max(min)
        } else {
            min
        };
        eg::TopBottomPanel::bottom("field_timeline")
            .resizable(self.replay.show_plots)
            .height_range(min..=max)
            .default_height(min)
            .frame(frame)
            .show(ctx, |ui| {
                ui.push_id(self.id, |ui| {
                    self.replay.timeline(ui, session, data.streaming)
                });
            });
    }

    /// Plate 02 structured top summary in the Inspector: ROBOT POSE (X, Y, Heading) + DISPLAY.
    pub(super) fn summary_inspector(&mut self, ui: &mut eg::Ui) {
        if let Some(Data::Telemetry(data)) = &self.data {
            let pose = data.session.as_ref().and_then(|s| {
                crate::sim_events::sim_truth_at(s, self.replay.t)
                    .map(|tr| (tr.pose.x, tr.pose.y, tr.pose.heading))
                    .or_else(|| {
                        crate::scene::estimate_at(s, self.replay.t).map(|p| (p.x, p.y, p.h))
                    })
            });
            let pose = pose.or_else(|| data.fallback_pose.map(|[x, y, h]| (x, y, h)));
            theme::inspector_eyebrow(ui, "ROBOT POSE");
            match pose {
                Some((x, y, h)) => {
                    theme::inspector_row(ui, "X", &format!("{:.1} in", x * 39.3701), true);
                    theme::inspector_row(ui, "Y", &format!("{:.1} in", y * 39.3701), true);
                    theme::inspector_row(ui, "Heading", &format!("{:.1}°", h.to_degrees()), true);
                }
                None => {
                    theme::inspector_row(ui, "X", "—", false);
                    theme::inspector_row(ui, "Y", "—", false);
                    theme::inspector_row(ui, "Heading", "—", false);
                }
            }
            ui.add_space(8.0);
            theme::inspector_eyebrow(ui, "DISPLAY");
            self.replay
                .display_inspector_rows(ui, self.default_view(), data.layout);
            ui.add_space(8.0);
        }
    }

    pub(super) fn properties(&mut self, ui: &mut eg::Ui) {
        match &self.data {
            Some(Data::Telemetry(data)) => {
                if let Source::Simulation(sim) = &mut self.source {
                    sim.controls_panel(ui, data.session.is_some());
                }
                if let Source::Replay { run, index } = &self.source {
                    if let Some(streams) = run.stream_timing.get(*index) {
                        self.replay.recording_timing(ui, streams);
                    }
                }
                if let (Some(session), Some(report)) = (&data.session, &data.report) {
                    let interactive = matches!(&self.source, Source::Simulation(_))
                        && data.streaming
                        && self.replay.follow_live;
                    if let Some((x, y)) = self.replay.brain_screen.panel(ui, interactive) {
                        if let Source::Simulation(sim) = &self.source {
                            sim.touch(x, y);
                        }
                    }
                    self.replay.inspector(ui, session, report);
                } else if let Source::Usb(live) = &self.source {
                    live.inspector(ui);
                }
            }
            Some(Data::Camera(camera)) => {
                if let Source::Camera(view) = &mut self.source {
                    view.inspector(ui, camera);
                }
            }
            None => {}
        }
    }
}

impl Workspace {
    pub(super) fn viewports(&mut self, ui: &mut eg::Ui) {
        // Keep panes in creation order so focusing one never moves it under a drag.
        let visible: Vec<u64> = self
            .tabs
            .iter()
            .filter(|tab| {
                !tab.detached
                    && (Some(tab.id) == self.active
                        || match self.split_mode {
                            SplitMode::Single => self.tiled && tab.pinned,
                            SplitMode::SplitRight | SplitMode::SplitBelow => {
                                Some(tab.id) == self.secondary
                            }
                        })
            })
            .map(|tab| tab.id)
            .collect();
        if visible.is_empty() {
            ui.centered_and_justified(|ui| {
                ui.label("Session detached. Use Layout to bring it back.")
            });
            return;
        }
        let available = ui.available_rect_before_wrap().intersect(ui.clip_rect());
        let mut focus = None;
        let active = self.active;
        let show_titles = visible.len() > 1;
        let rects: Vec<eg::Rect> = match (self.split_mode, visible.len()) {
            (SplitMode::SplitRight, 2) => {
                let mid = available.center().x;
                vec![
                    eg::Rect::from_min_max(available.min, eg::pos2(mid - 1.0, available.max.y)),
                    eg::Rect::from_min_max(eg::pos2(mid + 1.0, available.min.y), available.max),
                ]
            }
            (SplitMode::SplitBelow, 2) => {
                let mid = available.center().y;
                vec![
                    eg::Rect::from_min_max(available.min, eg::pos2(available.max.x, mid - 1.0)),
                    eg::Rect::from_min_max(eg::pos2(available.min.x, mid + 1.0), available.max),
                ]
            }
            _ => tile_rects(available, visible.len()).collect(),
        };
        for (id, rect) in visible.iter().copied().zip(rects) {
            let Some(tab) = self.tab_mut(id) else {
                continue;
            };
            ui.push_id(id, |ui| {
                let palette = theme::Palette::from_ui(ui);
                let title = eg::Rect::from_min_max(
                    rect.min,
                    eg::pos2(rect.right(), (rect.top() + 24.0).min(rect.bottom())),
                );
                if show_titles {
                    let mut label = tab.title();
                    if let Some(Data::Telemetry(data)) = &tab.data {
                        if data.session.is_some() {
                            label.push_str(&format!("   {:.2} s", tab.replay.t));
                        }
                    }
                    ui.painter().rect_filled(
                        title,
                        0.0,
                        if Some(id) == active {
                            palette.deep
                        } else {
                            palette.panel
                        },
                    );
                    if ui
                        .put(title, eg::Button::new(label).frame(false).truncate())
                        .clicked()
                    {
                        focus = Some(id);
                    }
                }
                let viewport = if show_titles {
                    eg::Rect::from_min_max(eg::pos2(rect.left(), title.bottom()), rect.max)
                } else {
                    rect
                };
                if viewport.width() < 2.0 || viewport.height() < 2.0 {
                    return;
                }
                match (&mut tab.source, &tab.data) {
                    (Source::Camera(view), Some(Data::Camera(camera))) => {
                        let (field, focused) =
                            view.viewports(ui, viewport, camera, &mut tab.replay);
                        tab.viewport = field;
                        if let Some(field_rect) = field {
                            paint_tab_3d(ui, field_rect, tab);
                        }
                        if focused {
                            focus = Some(id);
                        }
                    }
                    (_, Some(Data::Telemetry(data))) => {
                        let response = ui.interact(
                            viewport,
                            ui.id().with("viewport"),
                            eg::Sense::click_and_drag(),
                        );
                        if response.clicked() || response.drag_started() {
                            focus = Some(id);
                        }
                        if matches!(tab.source, Source::Simulation(_)) {
                            if let Some(session) = &data.session {
                                tab.replay
                                    .brain_screen
                                    .update(ui.ctx(), session, tab.replay.t);
                            }
                        }
                        tab.viewport = Some(viewport);
                        let scene = tab.replay.current_scene(tab.default_view());
                        tab.replay
                            .scene_camera_input(ui, &response, viewport, scene);
                        paint_tab_3d(ui, viewport, tab);
                        if tab.replay.show_statistics {
                            draw_fps_overlay(ui, viewport, tab.geometry.robot());
                        }
                    }
                    _ => {}
                }
            });
        }
        if let Some(id) = focus {
            self.focus(id);
        }
    }
}

fn tile_rects(rect: eg::Rect, count: usize) -> impl Iterator<Item = eg::Rect> {
    let aspect = (rect.width() / rect.height().max(1.0)).clamp(0.5, 2.5);
    let columns = ((count as f32 * aspect / 1.6).sqrt().round() as usize).clamp(1, count);
    let rows = count.div_ceil(columns);
    let gap = 5.0;
    let size = eg::vec2(
        ((rect.width() + gap) / columns as f32 - gap).max(0.0),
        ((rect.height() + gap) / rows as f32 - gap).max(0.0),
    );
    (0..count).map(move |index| {
        let offset = (size + eg::vec2(gap, gap))
            * eg::vec2((index % columns) as f32, (index / columns) as f32);
        eg::Rect::from_min_size(rect.min + offset, size).intersect(rect)
    })
}
