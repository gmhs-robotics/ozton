use egui_macroquad::egui as eg;

use super::super::{Data, Source, Tab, Workspace};
use crate::{desktop_replay::draw_fps_overlay, theme};

impl Tab {
    pub(super) fn panels(&mut self, ctx: &eg::Context, inspector: bool) {
        match &self.data {
            Some(Data::Telemetry(data)) => {
                if let Some(session) = &data.session {
                    let max = (ctx.screen_rect().height() * 0.42).max(115.0);
                    eg::TopBottomPanel::bottom("field_timeline")
                        .resizable(true)
                        .height_range(115.0..=max)
                        .default_height(190.0_f32.min(max))
                        .show(ctx, |ui| {
                            ui.push_id(self.id, |ui| {
                                self.replay.timeline(ui, session, data.streaming)
                            })
                        });
                    self.replay.brain_screen.update(ctx, session, self.replay.t);
                }
                if inspector {
                    inspector_panel(ctx, self.id, |ui| {
                        if let Source::Simulation(sim) = &mut self.source {
                            sim.controls_panel(ui, data.session.is_some());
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
                    });
                }
            }
            Some(Data::Camera(camera)) if inspector => {
                if let Source::Camera(view) = &self.source {
                    inspector_panel(ctx, self.id, |ui| view.inspector(ui, camera));
                }
            }
            _ => {}
        }
    }
}

fn inspector_panel(ctx: &eg::Context, id: u64, contents: impl FnOnce(&mut eg::Ui)) {
    eg::SidePanel::right("field_inspector")
        .resizable(true)
        .width_range(200.0..=(ctx.screen_rect().width() * 0.48).max(200.0))
        .default_width(310.0)
        .show(ctx, |ui| {
            ui.push_id(id, |ui| {
                eg::ScrollArea::vertical().show(ui, contents);
            });
        });
}

impl Workspace {
    pub(super) fn viewports(&mut self, ui: &mut eg::Ui) {
        let visible: Vec<_> = self
            .tabs
            .iter()
            .filter(|tab| Some(tab.id) == self.active || (self.tiled && tab.pinned))
            .map(|tab| tab.id)
            .collect();
        if visible.is_empty() {
            ui.centered_and_justified(|ui| {
                ui.label("Open a USB, replay, simulation, or companion session.")
            });
            return;
        }
        let available = ui.available_rect_before_wrap();
        let mut focus = None;
        let active = self.active;
        for (id, rect) in visible
            .iter()
            .copied()
            .zip(tile_rects(available, visible.len()))
        {
            let Some(tab) = self.tab_mut(id) else {
                continue;
            };
            ui.push_id(id, |ui| {
                let palette = theme::Palette::from_ui(ui);
                let title = eg::Rect::from_min_max(
                    rect.min,
                    eg::pos2(rect.right(), (rect.top() + 26.0).min(rect.bottom())),
                );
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
                let viewport =
                    eg::Rect::from_min_max(eg::pos2(rect.left(), title.bottom()), rect.max);
                if viewport.width() < 2.0 || viewport.height() < 2.0 {
                    return;
                }
                let response = ui.interact(
                    viewport,
                    ui.id().with("viewport"),
                    eg::Sense::click_and_drag(),
                );
                if response.clicked() || response.drag_started() {
                    focus = Some(id);
                }
                match (&mut tab.source, &tab.data) {
                    (Source::Camera(view), Some(Data::Camera(camera))) => {
                        ui.painter().rect_filled(viewport, 0.0, eg::Color32::BLACK);
                        view.draw(ui, viewport, camera);
                    }
                    (_, Some(Data::Telemetry(data))) => {
                        if matches!(tab.source, Source::Simulation(_)) {
                            if let Some(session) = &data.session {
                                tab.replay
                                    .brain_screen
                                    .update(ui.ctx(), session, tab.replay.t);
                            }
                        }
                        tab.viewport = Some(viewport);
                        tab.replay.camera_input(ui, &response, viewport);
                        draw_fps_overlay(ui, viewport, tab.geometry.robot.as_deref());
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
