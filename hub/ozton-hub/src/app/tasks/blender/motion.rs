use glam::{Mat4, Quat, Vec3};
use ozton_scene::{
    poses::{self, Source},
    replay::Frame,
    simulation::TRUTH_POSE_STREAM,
};
use serde::Serialize;

use crate::{log::Session, scene};

pub(super) struct Motion {
    keys: Vec<Key>,
}

#[derive(Clone, Copy)]
struct Key {
    seconds: f64,
    position: Vec3,
    rotation: Quat,
    discontinuity: bool,
}

#[derive(Serialize)]
pub(super) struct Sample {
    seconds: f64,
    position: [f32; 3],
    rotation: [f32; 4],
    discontinuity: bool,
}

impl Motion {
    pub fn read(session: &Session, clockwise: bool) -> Option<Self> {
        for (stream, observation) in [
            (TRUTH_POSE_STREAM, None),
            (scene::POSES[0], None),
            ("MOTION_STEP", None),
            ("PATH_TICK", None),
            (Source::Fusion.stream(), Some(Source::Fusion)),
            (Source::Camera.stream(), Some(Source::Camera)),
        ] {
            if stream != TRUTH_POSE_STREAM
                && observation.is_none()
                && !session.streams.contains_key("LOCALIZATION_REGISTER")
            {
                continue;
            }
            if session
                .streams
                .get(stream)
                .is_none_or(|rows| rows.len() < 2)
            {
                continue;
            }
            let mut motion = Self { keys: vec![] };
            motion.sample(session, clockwise, stream, observation);
            if motion.keys.len() >= 2 {
                return Some(motion);
            }
        }
        None
    }

    fn sample(
        &mut self,
        session: &Session,
        clockwise: bool,
        stream: &str,
        observation: Option<Source>,
    ) {
        let mut previous = None;
        let mut interrupted = false;
        for row in session.rows_between(stream, 0., session.duration) {
            let Some(time) = row.time.filter(|t| t.is_finite()) else {
                continue;
            };
            let mut registration = None;
            let transform = if stream == TRUTH_POSE_STREAM {
                Frame::at(session, time)
                    .truth()
                    .map(|truth| truth.pose.world_transform())
            } else if let Some(obs) = observation {
                obs.pose(row)
                    .map(|p| scene::Pose::from(p).transform(clockwise))
            } else {
                let Some(reg) = session.latest("LOCALIZATION_REGISTER", time) else {
                    continue;
                };
                if row.line <= reg.line {
                    continue;
                }
                registration = Some(reg.line);
                poses::Pose::read(row).map(|p| scene::Pose::from(p).transform(clockwise))
            };
            let Some(world) = transform.filter(|m| m.is_finite()) else {
                interrupted = true;
                continue;
            };
            let identity = (
                registration,
                row.value("lock_id"),
                row.value("tag_id"),
                row.value("segment"),
            );
            let discontinuity = interrupted
                || previous.is_some_and(|(last_time, last_id)| {
                    identity != last_id || time - last_time > poses::MAX_AGE_S
                });
            interrupted = false;
            previous = Some((time, identity));
            self.push(time, world, discontinuity);
        }
    }

    fn push(&mut self, seconds: f64, world: Mat4, mut discontinuity: bool) {
        // Last packet wins on duplicate timestamps.
        if let Some(last) = self.keys.last().filter(|k| k.seconds == seconds) {
            discontinuity |= last.discontinuity;
            self.keys.pop();
        }
        let (_, mut rotation, position) = world.to_scale_rotation_translation();
        rotation = rotation.normalize();
        if self
            .keys
            .last()
            .is_some_and(|k| k.rotation.dot(rotation) < 0.)
        {
            rotation = -rotation;
        }
        self.keys.push(Key {
            seconds,
            position,
            rotation,
            discontinuity,
        });
    }

    pub fn recording(
        sessions: &[std::sync::Arc<Session>],
        clockwise: bool,
        [start, end]: [f64; 2],
    ) -> Result<Vec<Sample>, crate::HubError> {
        let mut keys = Vec::new();
        let mut offset = 0.;
        for session in sessions {
            if let Some(motion) = Self::read(session, clockwise) {
                for (index, mut key) in motion.keys.into_iter().enumerate() {
                    key.seconds += offset;
                    key.discontinuity |= index == 0 && !keys.is_empty();
                    // Keep the later session at a shared boundary.
                    if keys
                        .last()
                        .is_some_and(|last: &Key| last.seconds == key.seconds)
                    {
                        keys.pop();
                    }
                    if keys
                        .last()
                        .is_some_and(|last| last.rotation.dot(key.rotation) < 0.)
                    {
                        key.rotation = -key.rotation;
                    }
                    keys.push(key);
                }
            }
            offset += session.duration;
        }
        if keys.len() < 2 {
            return Err("The recording needs two valid field poses at distinct times".into());
        }
        let mut cropped = vec![Self::boundary(&keys, start)];
        cropped.extend(
            keys.iter()
                .filter(|key| key.seconds > start && key.seconds < end)
                .copied(),
        );
        cropped.push(Self::boundary(&keys, end));
        Ok(cropped
            .into_iter()
            .map(|key| Sample {
                seconds: key.seconds - start,
                position: key.position.to_array(),
                rotation: key.rotation.to_array(),
                discontinuity: key.discontinuity,
            })
            .collect())
    }

    fn boundary(keys: &[Key], seconds: f64) -> Key {
        let upper = keys.partition_point(|key| key.seconds <= seconds);
        let before = keys[upper.saturating_sub(1)];
        let mut key = Key {
            seconds,
            discontinuity: false,
            ..before
        };
        if before.seconds == seconds {
            key.discontinuity = before.discontinuity;
        } else if let Some(after) = keys
            .get(upper)
            .filter(|after| !after.discontinuity && upper > 0)
        {
            let mix = ((seconds - before.seconds) / (after.seconds - before.seconds)) as f32;
            key.position = before.position.lerp(after.position, mix);
            key.rotation = before.rotation.slerp(after.rotation, mix);
        }
        key
    }
}
