//! Common field viewport for streamed and recorded telemetry, plus native detached OS windows.
use std::path::Path;

use ozton_sim_core::field::judging::Finding;

use super::{tab::Telemetry, Data, Source};
use crate::{desktop_replay::Replay, scene, sim_events, App};

impl Replay {
    pub(crate) fn render_data(
        &self,
        rect: emath::Rect,
        data: &Telemetry,
        geometry: &crate::desktop_geometry::Geometry,
    ) -> Option<(glam::Mat4, Vec<Finding>)> {
        let cfg = &geometry.cfg;
        let assets = geometry.assets.as_deref();
        let robot = geometry.robot();
        let session = data.scene_session(self.follow_live);
        let frame = session.map(|session| ozton_scene::replay::Frame::at(session, self.t));
        let live = data.sample_viewport(self);
        let truth = live
            .as_ref()
            .map(|live| (live.truth.into(), live.truth.colliding))
            .or_else(|| {
                frame
                    .filter(|_| data.simulator)?
                    .truth()
                    .map(|truth| (truth.pose, truth.colliding))
            });
        if let Some((pose, colliding)) = truth {
            let layout = self.field_layout(data.layout);
            let pieces = if data.layout == Some(layout) {
                live.as_ref()
                    .map(|live| ozton_scene::simulation::pieces_from_wire(&live.pieces))
                    .or_else(|| frame?.pieces())
            } else {
                None
            };
            let recorded_bodies;
            let bodies = if let Some(live) = &live {
                Some(&live.bodies)
            } else {
                recorded_bodies = frame.and_then(|frame| frame.bodies());
                recorded_bodies.as_ref()
            };
            let screen_plane = if let Some(live) = &live {
                live.truth.screen_plane
            } else {
                session.and_then(|s| sim_events::screen_plane_at(s, self.t))
            };
            let score = data.field_state(self);
            let matrix = self.render_sim(
                rect,
                data.session.as_deref(),
                cfg,
                assets,
                robot,
                data.layout,
                pieces.as_deref(),
                Some(pose),
                session.and_then(|s| scene::registered_estimate(s, self.t)),
                bodies,
                score.as_ref(),
                screen_plane,
                colliding,
            )?;
            let findings = score
                .filter(|_| self.scoring)
                .map_or_else(Vec::new, |score| score.referee.findings);
            return Some((matrix, findings));
        }
        if let Some(session) = session
            .filter(|_| frame.and_then(|frame| frame.estimate()).is_some() || !data.streaming)
        {
            self.render(rect, session, cfg, assets, robot);
            return None;
        }
        self.render_live(
            rect,
            cfg,
            assets,
            robot,
            data.fallback_pose,
            self.field_layout(data.layout),
            None,
        );
        None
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
                self.geometry_cache.prepare_camera_field(
                    &mut tab.geometry,
                    project.map(|p| p.game).unwrap_or_default(),
                    &mut self.feedback,
                );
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
            let sim = data.simulator;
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
}
