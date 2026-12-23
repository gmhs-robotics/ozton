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
    ) {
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
        if let Some(position) = self.0.at(session, trail.cursor).map(Pose::from) {
            super::chassis(position, cfg, model);
            super::outline(position, cfg, 0.028, self.color(), false);
        }
    }
}

#[test]
fn replay_reads_fused_poses_and_checks_the_field_map() {
    use std::time::Duration;

    use ozton_log::{self as wire, Value};

    let mut recording = wire::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    let map = &crate::field_map::field_map().identity;
    for (time_ms, revision) in [(1000, map.revision), (2000, map.revision + 1)] {
        wire::RobotPose::new(wire::PoseMethod::Fused, [1.5, 2.5, 0.25])
            .encode(
                &mut frame,
                Duration::from_millis(time_ms),
                [
                    ("field_map_id", Value::Text(&map.id)),
                    ("field_map_revision", Value::Unsigned(u64::from(revision))),
                ],
            )
            .unwrap();
        recording.extend_from_slice(&frame);
    }
    let sessions = crate::log::parse(recording.as_slice()).unwrap();
    let session = &sessions[0];
    let pose = crate::scene::estimate_at(session, 0.0).expect("fused replay pose");
    assert_eq!((pose.x, pose.y), (1.5, 2.5));
    assert!(crate::scene::estimate_at(session, 0.75).is_none());
    assert!(crate::scene::estimate_at(session, 1.0).is_none());
}
