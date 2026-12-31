//! Common field viewport for streamed and recorded telemetry, plus native detached OS windows.
use std::path::Path;

use ozton_simulator::ScoreRecord;

use super::{tab::Telemetry, Source};
use crate::{render3d::Camera, replay::Replay, scene, App};

impl Replay {
    pub(crate) fn render_data(
        &self,
        rect: emath::Rect,
        entity: u64,
        data: &Telemetry,
        geometry: &crate::geometry::Geometry,
    ) -> Option<(glam::Mat4, Option<ScoreRecord>)> {
        let cfg = &geometry.cfg;
        let assets = geometry.assets.as_deref();
        let robot = geometry.robot();
        let session = data.scene_session(self.follow_live);
        if rect.width() < 2. || rect.height() < 2. {
            return None;
        }
        let live = data.sample_viewport(self);
        let resolved = ozton_scene::resolution::Query {
            entity,
            session,
            latest: live.as_deref(),
            seconds: self.t,
            policy: self.policy,
            model: robot.map(|r| &r.reconstruction),
            ..Default::default()
        }
        .resolve();
        let fallback = data
            .fallback_pose
            .filter(|_| session.is_none() && live.is_none());
        let position = resolved
            .chassis(cfg.clockwise_heading)
            .map(|m| m.w_axis.truncate())
            .or_else(|| fallback.map(|[x, y, _]| scene::ground(x, y, 0.)));
        let camera = self.build_camera(rect, self.field_camera_target(position), 1., true);
        self.set_scene_camera(&camera);
        let layout = self.field_layout();
        let estimate = self.estimate.borrow();
        let field =
            scene::FieldState::new(&resolved, layout).with_estimate(estimate.frame.as_deref());
        scene::draw(
            session,
            cfg,
            scene::Trail::new(resolved.seconds, self.gizmos.full_trail, self.gizmos.future),
            self.gizmos(),
            assets,
            robot,
            &field,
            &resolved,
            data.session.as_deref(),
        );
        if let Some(pose) = fallback {
            scene::draw_live_robot(pose, cfg, robot, self.gizmos(), None);
        }
        if let Some(plane) = resolved.screen {
            self.brain_screen.draw(plane);
        }
        Some((camera.matrix(), field.score.cloned()))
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
        let (spec, revision) =
            if project.is_some() && self.field.tabs.iter().any(|tab| tab.data.is_some()) {
                self.sim_config.robot_spec(root)
            } else {
                (None, 0)
            };
        for tab in &mut self.field.tabs {
            if tab.data.is_none() {
                continue;
            }
            let recording = match &tab.source {
                Source::Replay { run, index, .. } => {
                    run.sessions.get(*index).map(|s| (*index, s.as_ref()))
                }
                _ => None,
            };
            self.geometry_cache.prepare(
                &mut tab.geometry,
                root,
                project,
                spec,
                if spec.is_some() { revision } else { 0 },
                matches!(tab.data, Some(super::Data::Camera(_))),
                recording,
                &mut self.feedback,
            );
        }
        self.geometry_cache.prune();
    }
}
