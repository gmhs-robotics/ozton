//! Field-registered robot observations from the iPhone.
use super::{Config, Pose, Session, ground, line};

const STREAM: &str = "ROBOT_POSE [source=camera]";
const MAX_AGE_S: f64 = 0.5;

fn pose(row: &crate::log::Row) -> Option<Pose> {
    let identity = &crate::field_map::field_map().identity;
    (row.text("field_map_id") == identity.id
        && row.num("field_map_revision") == Some(f64::from(identity.revision)))
    .then(|| Pose::read(row))
    .flatten()
}

pub(super) fn at(session: &Session, time: f64) -> Option<Pose> {
    let row = session.latest(STREAM, time)?;
    if time - row.time? > MAX_AGE_S {
        return None;
    }
    pose(row)
}

pub(super) fn draw(
    session: &Session,
    cfg: &Config,
    time: f64,
    future: bool,
    model: Option<&crate::models::RobotModel>,
) {
    let Some(indices) = session.streams.get(STREAM) else {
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
        let Some(position) = pose(row) else {
            previous = None;
            continue;
        };
        let identity = (row.text("lock_id"), row.text("tag_id"));
        if let Some((prior_time, prior_identity, other)) = previous {
            let other: Pose = other;
            if at - prior_time <= MAX_AGE_S && identity == prior_identity {
                let mut color = crate::render3d::SKYBLUE;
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
    if let Some(position) = at(session, time) {
        super::chassis(position, cfg, model);
        super::outline(position, cfg, 0.028, crate::render3d::SKYBLUE);
    }
}
