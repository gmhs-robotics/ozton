//! Field poses from camera observations and offline fusion.
use ozton_scene::poses::{Source as Stream, MAX_AGE_S};

use super::{ground, overlays, Config, Pose, Session, Trail};
use crate::render3d::Color;

#[derive(Clone, Copy)]
pub(super) struct Source(pub Stream);
impl Source {
    fn color(self) -> Color {
        match self.0 {
            Stream::Camera => Color::new(0.33, 0.80, 0.91, 1.0),
            Stream::Fusion => Color::new(0.95, 0.60, 0.23, 1.0),
        }
    }

    pub(super) fn draw(
        self,
        session: &Session,
        cfg: &Config,
        trail: Trail,
        model: Option<&crate::models::RobotModel>,
        scene: &ozton_scene::resolution::Scene<'_>,
        gizmos: super::Gizmos,
    ) {
        if gizmos.layers[0] {
            let mut previous = None;
            for (at, row) in trail.rows(session, self.0.stream()) {
                let Some(position) = self.0.pose(row).map(Pose::from) else {
                    previous = None;
                    continue;
                };
                let identity = (
                    row.value("lock_id"),
                    row.value("tag_id"),
                    row.value("segment"),
                );
                if let Some((prior_time, prior_identity, other)) = previous {
                    let other: Pose = other;
                    if at - prior_time <= MAX_AGE_S && identity == prior_identity {
                        let is_future = at > trail.cursor;
                        overlays::stroke(
                            ground(other.x, other.y, 0.025),
                            ground(position.x, position.y, 0.025),
                            if is_future { 1.4 } else { 2.2 },
                            trail.color(at, self.color()),
                            !is_future,
                        );
                    }
                }
                previous = Some((at, identity, position));
            }
        }
        if let Some(position) = scene
            .primary
            .as_ref()
            .ok()
            .filter(|s| s.evidence.channel == self.0.stream())
            .map(|s| Pose::from(s.value))
        {
            if let Some(model) = model {
                model.draw_resolved(position.world_transform(cfg), scene);
            }
            if gizmos.centers {
                super::chassis::center_markers(position, cfg);
            }
            if gizmos.outline {
                super::outline(position, cfg, 0.028, self.color(), false);
            }
        }
    }
}
