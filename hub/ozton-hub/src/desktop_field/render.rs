//! Common field viewport for streamed and recorded telemetry, plus native detached OS windows.
use std::path::Path;

use eframe::egui as eg;

use super::{
    tab::{Tab, Telemetry},
    Data, Source,
};
use crate::{
    desktop_replay::{draw_fps_overlay, Replay, SceneView},
    render3d, scene, sim_events, theme, App,
};

impl Replay {
    pub(crate) fn render_data(
        &self,
        rect: eg::Rect,
        data: &Telemetry,
        geometry: &crate::desktop_geometry::Geometry,
    ) {
        let cfg = &geometry.cfg;
        let assets = geometry.assets.as_deref();
        let robot = geometry.robot();
        if let Some(session) = &data.session {
            let frame = ozton_scene::replay::Frame::at(session, self.t);
            if let Some(truth) = frame.truth() {
                self.render_sim(
                    rect,
                    Some(session),
                    cfg,
                    assets,
                    robot,
                    data.layout,
                    frame.pieces().as_deref(),
                    Some(truth.pose),
                    frame.bodies().as_ref(),
                    sim_events::sim_score_at(session, self.t).as_ref(),
                    sim_events::screen_plane_at(session, self.t),
                    truth.colliding,
                );
                return;
            }
            if frame.estimate().is_some() || !data.streaming {
                self.render(rect, session, cfg, assets, robot);
                return;
            }
        }
        self.render_live(
            rect,
            cfg,
            assets,
            robot,
            data.fallback_pose,
            data.layout.unwrap_or(scene::FieldLayout::Match),
            None,
        );
    }
}

pub(crate) fn paint_tab_3d(ui: &eg::Ui, rect: eg::Rect, tab: &Tab) {
    let bg = theme::Palette::from_ui(ui).deep;
    match (&tab.source, &tab.data) {
        (Source::Camera(view), Some(Data::Camera(data))) => {
            render3d::paint_viewport(ui, rect, bg, || {
                view.render(rect, data, &tab.replay, &tab.geometry);
            });
        }
        (_, Some(Data::Telemetry(data))) => {
            if tab.replay.current_scene(tab.default_view()) == SceneView::Robot {
                if let (Some(session), Some(robot)) = (&data.session, tab.geometry.robot()) {
                    let stats = render3d::paint_viewport(ui, rect, bg, || {
                        tab.replay
                            .render_robot(rect, session, &tab.geometry.cfg, robot);
                    });
                    if tab.replay.show_statistics {
                        draw_fps_overlay(ui, rect, stats);
                    }
                } else {
                    ui.painter().rect_filled(rect, 0.0, bg);
                    ui.painter_at(rect).text(
                        rect.center(),
                        eg::Align2::CENTER_CENTER,
                        if tab.geometry.robot_loading() {
                            "Loading robot model…"
                        } else {
                            "Import an Onshape assembly URL in Robot → Simulation."
                        },
                        eg::TextStyle::Body.resolve(ui.style()),
                        theme::Palette::from_ui(ui).text,
                    );
                }
                return;
            }
            let stats = render3d::paint_viewport(ui, rect, bg, || {
                tab.replay.render_data(rect, data, &tab.geometry);
            });
            if tab.replay.show_statistics {
                draw_fps_overlay(ui, rect, stats);
            }
            if let Some(session) = &data.session {
                tab.replay.simulation_legend(ui, rect, session);
            }
        }
        _ => {}
    }
}

impl App {
    pub(crate) fn prepare_field_geometry(&mut self) {
        let root = self
            .manifest
            .as_deref()
            .and_then(Path::parent)
            .unwrap_or(Path::new("."));
        let project = self.project.as_ref();
        let (spec, revision) = if project.is_some()
            && self
                .field
                .tabs
                .iter()
                .any(|tab| matches!(tab.data, Some(Data::Telemetry(_))))
        {
            self.sim_config.robot_spec(root)
        } else {
            (None, 0)
        };
        for tab in &mut self.field.tabs {
            if matches!(tab.source, Source::Camera(_)) {
                self.geometry_cache
                    .prepare_camera_field(&mut tab.geometry, &mut self.feedback);
                continue;
            }
            let Some(Data::Telemetry(data)) = &tab.data else {
                continue;
            };
            let recording = match &tab.source {
                Source::Replay { run, index } => {
                    run.sessions.get(*index).map(|s| (*index, s.as_ref()))
                }
                _ => None,
            };
            let sim = data.layout.is_some()
                || recording
                    .is_some_and(|(_, s)| s.streams.contains_key(sim_events::SIM_POSE_STREAM));
            self.geometry_cache.prepare(
                &mut tab.geometry,
                root,
                project,
                spec,
                if spec.is_some() { revision } else { 0 },
                !sim,
                recording,
                &mut self.feedback,
            );
        }
        self.geometry_cache.prune();
    }

    /// Renders any detached field session tabs in their own native OS windows via eframe viewports.
    pub(crate) fn detached_windows_ui(&mut self, ctx: &eg::Context) {
        let detached_ids: Vec<u64> = self
            .field
            .tabs
            .iter()
            .filter(|t| t.detached)
            .map(|t| t.id)
            .collect();
        let mut reattach = Vec::new();
        for id in detached_ids {
            let Some(tab) = self.field.tabs.iter_mut().find(|t| t.id == id) else {
                continue;
            };
            let title = format!("{} — Ozton Hub", tab.title());
            let vp_id = eg::ViewportId::from_hash_of(("ozton-detached-session", id));
            let builder = eg::ViewportBuilder::default()
                .with_title(title)
                .with_inner_size([960.0, 640.0])
                .with_min_inner_size([480.0, 320.0]);
            let mut want_attach = false;
            ctx.show_viewport_immediate(vp_id, builder, |vp_ctx, _class| {
                if vp_ctx.input(|i| i.viewport().close_requested()) {
                    want_attach = true;
                }
                let p = theme::Palette::from_ui_context(vp_ctx);
                eg::TopBottomPanel::top(eg::Id::new(("detached_bar", id)))
                    .exact_height(48.0)
                    .frame(
                        eg::Frame::new()
                            .fill(p.panel)
                            .stroke(eg::Stroke::new(1.0_f32, p.border))
                            .inner_margin(eg::Margin::symmetric(12, 7)),
                    )
                    .show(vp_ctx, |ui| {
                        ui.horizontal_centered(|ui| {
                            theme::hub_mark(ui);
                            ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                                if theme::v2_button(
                                    ui,
                                    "Attach to main",
                                    theme::ButtonVariant::Secondary,
                                )
                                .clicked()
                                {
                                    want_attach = true;
                                }
                                if let Some(default_view) = tab.default_view() {
                                    tab.replay.scene_menu(ui, default_view);
                                }
                                ui.with_layout(
                                    eg::Layout::left_to_right(eg::Align::Center),
                                    |ui| {
                                        let title = tab.title();
                                        ui.add(
                                            eg::Label::new(eg::RichText::new(&title).strong())
                                                .truncate(),
                                        )
                                        .on_hover_text(title);
                                    },
                                );
                            });
                        });
                    });
                eg::CentralPanel::default()
                    .frame(eg::Frame::NONE.fill(p.deep))
                    .show(vp_ctx, |ui| {
                        let rect = ui.max_rect();
                        if rect.width() < 2.0 || rect.height() < 2.0 {
                            return;
                        }
                        match (&mut tab.source, &tab.data) {
                            (Source::Camera(view), Some(Data::Camera(camera))) => {
                                let (field, _) = view.viewports(ui, rect, camera, &mut tab.replay);
                                paint_tab_3d(ui, field, tab);
                            }
                            (_, Some(Data::Telemetry(data))) => {
                                let response = ui.interact(
                                    rect,
                                    ui.id().with(("detached_vp", id)),
                                    eg::Sense::click_and_drag(),
                                );
                                if matches!(tab.source, Source::Simulation(_)) {
                                    if let Some(session) = &data.session {
                                        tab.replay.brain_screen.update(
                                            ui.ctx(),
                                            session,
                                            tab.replay.t,
                                        );
                                    }
                                }
                                let scene = tab.replay.current_scene(tab.default_view());
                                tab.replay.scene_camera_input(ui, &response, rect, scene);
                                paint_tab_3d(ui, rect, tab);
                            }
                            _ => {}
                        }
                        tab.viewport_controls(ui, rect);
                    });
            });
            if want_attach {
                reattach.push(id);
            }
        }
        for id in reattach {
            if let Some(tab) = self.field.tab_mut(id) {
                tab.detached = false;
            }
            self.field.focus(id);
        }
    }
}
