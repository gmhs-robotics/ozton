//! Field poses from camera observations and offline fusion.
use super::{Config, Pose, Session, ground, line};
use crate::{
    log::Row,
    render3d::{Color, ORANGE, SKYBLUE},
};

const MAX_AGE_S: f64 = 0.5;

#[derive(Clone, Copy)]
pub(super) enum Source {
    Camera,
    Fusion,
}

impl Source {
    fn stream(self) -> &'static str {
        match self {
            Self::Camera => "ROBOT_POSE [source=camera]",
            Self::Fusion => "ROBOT_POSE [source=fusion]",
        }
    }

    fn color(self) -> Color {
        match self {
            Self::Camera => SKYBLUE,
            Self::Fusion => ORANGE,
        }
    }

    fn pose(self, row: &Row) -> Option<Pose> {
        let identity = &crate::field_map::field_map().identity;
        let id = row.text("field_map_id");
        let revision = row.num("field_map_revision");
        let compatible = match self {
            Self::Camera => id == identity.id && revision == Some(f64::from(identity.revision)),
            Self::Fusion => {
                (id.is_empty() || id == identity.id)
                    && revision.is_none_or(|revision| revision == f64::from(identity.revision))
            }
        };
        compatible.then(|| Pose::read(row)).flatten()
    }

    pub(super) fn at(self, session: &Session, time: f64) -> Option<Pose> {
        let row = session.latest(self.stream(), time)?;
        if time - row.time? > MAX_AGE_S {
            return None;
        }
        self.pose(row)
    }

    pub(super) fn draw(
        self,
        session: &Session,
        cfg: &Config,
        time: f64,
        future: bool,
        model: Option<&crate::models::RobotModel>,
    ) {
        let Some(indices) = session.streams.get(self.stream()) else {
            return;
        };
        let mut previous = None;
        for &index in indices {
            let row = &session.rows[index];
            let Some(at) = row.time else {
                continue;
            };
            if at > time && !future {
                break;
            }
            let Some(position) = self.pose(row) else {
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
                    let mut color = self.color();
                    if at > time {
                        color.a = 0.25;
                    }
                    line(
                        ground(other.x, other.y, 0.025),
                        ground(position.x, position.y, 0.025),
                        color,
                    );
                }
            }
            previous = Some((at, identity, position));
        }
        if let Some(position) = self.at(session, time) {
            super::chassis(position, cfg, model);
            super::outline(position, cfg, 0.028, self.color());
        }
    }
}

#[test]
fn replay_reads_fused_poses_and_checks_the_field_map() {
    use std::time::Duration;

    use ozton_diagnostics::wire::{self, Value};

    let mut recording = wire::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    let map = &crate::field_map::field_map().identity;
    for (time_ms, revision) in [(1000, map.revision), (2000, map.revision + 1)] {
        wire::encode(
            &mut frame,
            "ROBOT_POSE",
            Some(Duration::from_millis(time_ms)),
            [
                ("source", Value::Text("fusion")),
                ("x_m", Value::Number(1.5)),
                ("y_m", Value::Number(2.5)),
                ("heading_rad", Value::Number(0.25)),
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
