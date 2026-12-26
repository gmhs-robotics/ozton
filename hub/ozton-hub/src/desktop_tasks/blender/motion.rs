use glam::{Mat4, Quat, Vec3};
use ozton_scene::{
    poses::{self, Source},
    replay::Frame,
    simulation::TRUTH_POSE_STREAM,
};
use serde_json::{json, Value};

use super::glb::Document;
use crate::{log::Session, scene};

mod trail;

pub(super) struct Motion {
    pub source: &'static str,
    keys: Vec<Key>,
}

struct Key {
    seconds: f32,
    position: Vec3,
    rotation: Quat,
    discontinuity: bool,
}

impl Motion {
    pub fn read(session: &Session, clockwise: bool) -> Result<Self, String> {
        for (stream, source, observation) in [
            (TRUTH_POSE_STREAM, "ground truth", None),
            (scene::POSES[0], "robot estimate", None),
            ("MOTION_STEP", "motion estimate", None),
            ("PATH_TICK", "path estimate", None),
            (Source::Fusion.stream(), "fused pose", Some(Source::Fusion)),
            (Source::Camera.stream(), "camera pose", Some(Source::Camera)),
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
            let mut motion = Self {
                source,
                keys: vec![],
            };
            motion.sample(session, clockwise, stream, observation)?;
            if motion.keys.len() >= 2 {
                return Ok(motion);
            }
        }
        Err("A route needs two valid field poses at distinct times".into())
    }

    fn sample(
        &mut self,
        session: &Session,
        clockwise: bool,
        stream: &str,
        observation: Option<Source>,
    ) -> Result<(), String> {
        let mut origin = None;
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
            let seconds = (time - *origin.get_or_insert(time)) as f32;
            if !seconds.is_finite() {
                return Err("Route duration exceeds glTF precision".into());
            }
            self.push(seconds, world, discontinuity);
        }
        Ok(())
    }

    fn push(&mut self, seconds: f32, world: Mat4, mut discontinuity: bool) {
        // glTF requires strictly increasing f32 times. Last packet wins on ties.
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

    pub fn animation(&self, doc: &mut Document, robot: usize) -> Value {
        // Hold through gaps and localization resets instead of sweeping across the field.
        let mut times = vec![];
        let mut keys = vec![];
        for (i, key) in self.keys.iter().enumerate() {
            let t = key.seconds;
            if i > 0 && key.discontinuity && t.next_down() > self.keys[i - 1].seconds {
                times.push(t.next_down());
                keys.push(&self.keys[i - 1]);
            }
            times.push(t);
            keys.push(key);
        }
        let input = doc.times(&times);
        let translations = doc.floats(keys.iter().map(|k| k.position.to_array()));
        let rotations = doc.floats(keys.iter().map(|k| k.rotation.to_array()));
        doc.nodes[robot]["translation"] = json!(keys[0].position.to_array());
        doc.nodes[robot]["rotation"] = json!(keys[0].rotation.to_array());
        json!({
            "name": self.source,
            "channels": [
                {"sampler":0, "target":{"node":robot, "path":"translation"}},
                {"sampler":1, "target":{"node":robot, "path":"rotation"}}
            ],
            "samplers": [
                {"input":input, "output":translations, "interpolation":"LINEAR"},
                {"input":input, "output":rotations, "interpolation":"LINEAR"}
            ]
        })
    }
}
