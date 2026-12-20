//! Common field viewport for streamed and recorded telemetry.
use std::path::Path;

use egui_macroquad::egui as eg;

use super::{tab::Telemetry, Data, Source};
use crate::{desktop_replay::Replay, desktop_shell::Page, scene, sim_events, App};

impl Replay {
    fn render_data(
        &self,
        rect: eg::Rect,
        data: &Telemetry,
        geometry: &crate::desktop_geometry::Geometry,
    ) {
        let cfg = &geometry.cfg;
        let assets = geometry.assets.as_deref();
        let robot = geometry.robot.as_deref();
        if let Some(session) = &data.session {
            if let Some(truth) = sim_events::sim_truth_at(session, self.t) {
                self.render_sim(
                    rect,
                    Some(session),
                    cfg,
                    assets,
                    robot,
                    data.layout,
                    sim_events::sim_pieces_at(session, self.t).as_deref(),
                    Some(truth.pose),
                    sim_events::sim_bodies_at(session, self.t).as_ref(),
                    sim_events::sim_score_at(session, self.t).as_ref(),
                    sim_events::screen_plane_at(session, self.t),
                    truth.colliding,
                    &sim_events::sim_trail(session, self.t, false),
                );
                return;
            }
            if scene::estimate_at(session, self.t).is_some() || !data.streaming {
                self.render(rect, session, cfg, assets, robot);
                return;
            }
        }
        self.render_live(rect, cfg, assets, robot, data.fallback_pose);
    }
}

impl App {
    pub(crate) fn render(&mut self) {
        let root = self
            .manifest
            .as_deref()
            .and_then(Path::parent)
            .unwrap_or(Path::new("."));
        let project = self.project.as_ref();
        if self.page == Page::Robot {
            if let Some(rect) = self.viewport {
                let (spec, revision) = self.sim_config.robot_spec(root);
                self.geometry_cache.prepare(
                    &mut self.preview_geometry,
                    root,
                    project,
                    spec,
                    revision,
                    None,
                    &mut self.feedback,
                );
                self.preview.render_setup(
                    rect,
                    &self.preview_geometry.cfg,
                    self.preview_geometry.assets.as_deref(),
                    self.preview_geometry.robot.as_deref(),
                    self.preview_field,
                );
            }
        }
        if self.page == Page::Field {
            let (spec, revision) = if project.is_some()
                && self.field.tabs.iter().any(|tab| {
                    tab.viewport.is_some() && matches!(tab.data, Some(Data::Telemetry(_)))
                }) {
                self.sim_config.robot_spec(root)
            } else {
                (None, 0)
            };
            for tab in &mut self.field.tabs {
                let Some(rect) = tab.viewport else { continue };
                if let (Source::Camera(view), Some(Data::Camera(data))) = (&tab.source, &tab.data) {
                    self.geometry_cache
                        .prepare_camera_field(&mut tab.geometry, &mut self.feedback);
                    view.render(rect, data, &tab.replay, &tab.geometry);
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
                        .is_some_and(|(_, s)| s.streams.contains_key(sim_events::KIND_SIM_TRUTH));
                self.geometry_cache.prepare(
                    &mut tab.geometry,
                    root,
                    project,
                    if sim { spec } else { None },
                    if sim { revision } else { 0 },
                    recording,
                    &mut self.feedback,
                );
                tab.replay.render_data(rect, data, &tab.geometry);
            }
        }
        self.geometry_cache.prune();
    }
}
