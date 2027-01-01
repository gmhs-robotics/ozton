//! Resolve sparse hardware observations in the robot's chassis frame.
//! Simulator snapshots bypass reconstruction and keep their recorded geometry.
mod input {
    //! Resolve Smart Ports once through the same wiring used to build the world.
    use ozton_analysis::{log::Row, mechanism_playback};
    use ozton_log::shaft;
    use ozton_robot_model::SimRobotSpec;

    use super::port::{self, Port};

    pub fn relevant(stream: &str) -> bool {
        matches!(
            stream.split(' ').next(),
            Some(
                "SHAFTS"
                    | "MOTOR"
                    | "ROTATION"
                    | "JOINT_POSITION"
                    | "ROBOT_POSE"
                    | "MOTION_STEP"
                    | "PATH_TICK"
                    | "LOCALIZATION_REGISTER"
                    | "TELEMETRY_GAP"
            )
        )
    }

    pub(super) struct Inputs {
        pub ports: Vec<Port>,
    }

    impl Inputs {
        pub fn new(robot: &SimRobotSpec) -> Self {
            Self {
                ports: port::bindings(robot),
            }
        }

        pub fn append(&mut self, row: &Row) {
            let Some(time) = row.time else { return };
            match row.kind.as_str() {
                "TELEMETRY_GAP" => {
                    for port in &mut self.ports {
                        port.encoder.invalidate(time);
                        port.packed_at = None;
                    }
                }
                shaft::KIND => {
                    for s in shaft::samples(row.bytes(shaft::FIELD).unwrap_or_default()) {
                        let Some(port) = self
                            .ports
                            .iter_mut()
                            .find(|p| p.number == s.port && p.sensor == s.rotation_sensor)
                        else {
                            continue;
                        };
                        port.packed_at = Some(time);
                        port.encoder.legacy = false;
                        port.observe(time, s.position.into(), s.velocity.into(), s.reversed);
                        port.encoder.mark(row);
                    }
                }
                "MOTOR" | "ROTATION" => {
                    if let Some(port) = self.ports.iter_mut().find(|p| {
                        Some(f64::from(p.number)) == row.num("port")
                            && p.sensor == (row.kind == "ROTATION")
                    }) {
                        if port
                            .packed_at
                            .is_some_and(|last| time - last <= mechanism_playback::MAX_GAP_S)
                        {
                            return;
                        }
                        port.legacy(time, row);
                        port.encoder.mark(row);
                    }
                }
                _ => {}
            }
        }
    }
}
mod live {
    //! Camera-only sources have no recording cursor. Keep just the latest
    //! rolling coordinates per view, and reset their reference on a new lock.
    use std::{sync::Weak, time::Instant};

    use super::{Frame, Model, Reconstruction, wheels::Wheels};
    use crate::poses::Pose;

    #[derive(Default)]
    pub struct LivePose {
        model: Weak<Model>,
        wheels: Option<Wheels>,
        lock: Option<(String, u16)>,
        clock: Option<Instant>,
    }

    impl Reconstruction {
        pub fn observe_pose(
            &self,
            state: &mut LivePose,
            pose: Pose,
            lock: Option<(&str, u16)>,
        ) -> Result<Frame, String> {
            let model = std::sync::Arc::downgrade(&self.model);
            if !model.ptr_eq(&state.model) {
                state.model = model;
                state.wheels = None;
            }
            let wheels = state
                .wheels
                .get_or_insert_with(|| Wheels::new(&self.model.robot));
            if lock != state.lock.as_ref().map(|(name, tag)| (name.as_str(), *tag)) {
                wheels.reset();
                state.lock = lock.map(|(name, tag)| (name.to_owned(), tag));
            }
            let time = state
                .clock
                .get_or_insert_with(Instant::now)
                .elapsed()
                .as_secs_f64();
            wheels.advance(pose, time);
            self.model.resolve(self.model.rolling(wheels))
        }
    }
}
pub use live::LivePose;
mod model;
mod port {
    use std::f64::consts::TAU;

    use ozton_analysis::log::Row;
    use ozton_robot_model::{MotorState, SensorKind, SimRobotSpec};

    use super::track::Encoder;
    pub(super) struct Port {
        pub joint: usize,
        pub number: u8,
        pub sensor: bool,
        reversed: bool,
        mount: bool,
        scale: f64,
        max_speed: f64,
        pub packed_at: Option<f64>,
        pub encoder: Encoder,
    }

    impl Port {
        pub fn observe(&mut self, time: f64, position: f64, velocity: f64, reverse: bool) {
            let factor = self.scale * MotorState::shaft_direction(reverse, self.mount);
            self.encoder.observe(
                time,
                position * factor,
                velocity * factor,
                reverse,
                self.max_speed,
            );
        }

        pub fn legacy(&mut self, time: f64, row: &Row) {
            self.encoder.legacy = true;
            let num = |name| row.num(name).filter(|n| n.is_finite());
            if self.sensor {
                self.observe(
                    time,
                    num("raw_position_deg").unwrap_or(f64::NAN).to_radians(),
                    num("raw_velocity_dps").unwrap_or(f64::NAN).to_radians(),
                    self.reversed,
                );
                return;
            }
            self.observe(
                time,
                num("position_deg").unwrap_or(f64::NAN).to_radians(),
                num("rpm").unwrap_or(f64::NAN) * TAU / 60.,
                self.reversed,
            );
        }
    }

    pub(super) fn bindings(robot: &SimRobotSpec) -> Vec<Port> {
        let joint = |id: &str| robot.joints.iter().position(|j| j.id == id);
        let motors = robot.motors.iter().filter_map(|m| {
            Some(Port {
                joint: joint(m.joint_id.as_ref()?)?,
                number: m.port,
                sensor: false,
                reversed: m.firmware_reversed,
                mount: m.reversed,
                scale: 1.,
                max_speed: m.gearset.max_rpm() * TAU / 60.,
                packed_at: None,
                encoder: Encoder::default(),
            })
        });
        let sensors = robot.sensors.iter().filter_map(|s| {
            let SensorKind::Rotation {
                joint_id,
                revs_per_rad,
            } = &s.kind
            else {
                return None;
            };
            if !revs_per_rad.is_finite() || *revs_per_rad == 0. {
                return None;
            }
            Some(Port {
                joint: joint(joint_id)?,
                number: s.port,
                sensor: true,
                // The mount sets raw polarity. Only packed samples carry an
                // independent SDK reversal flag. Legacy ROTATION rows are raw.
                reversed: false,
                mount: s.reversed,
                scale: 1. / (TAU * revs_per_rad),
                max_speed: 0.,
                packed_at: None,
                encoder: Encoder::default(),
            })
        });

        sensors.chain(motors).collect()
    }
}
mod run {
    use ozton_analysis::log::Row;

    use super::*;

    impl Run {
        pub(super) fn new(model: &Model, first: &Row) -> Self {
            Self {
                first: first.packet_key(),
                last: first.packet_key(),
                last_time: first.time,
                count: 0,
                rows: 0,
                inputs: Inputs::new(&model.robot),
            }
        }

        pub(super) fn update(&mut self, model: &Model, session: &Session, first: &Row) {
            let rows = &session.rows;
            let mut offset = self.count;
            if offset != 0
                && ((rows.len() == offset && rows.as_ptr() as usize != self.rows)
                    || !rows
                        .get(offset - 1)
                        .is_some_and(|r| self.last.matches(r) && r.time == self.last_time))
            {
                // A late insertion can change all subsequent integrated positions.
                *self = Self::new(model, first);
                offset = 0;
            }
            for row in &rows[offset..] {
                self.inputs.append(row);
            }
            if let Some(last) = rows.last() {
                self.last = last.packet_key();
                self.last_time = last.time;
            }
            self.count = rows.len();
            self.rows = rows.as_ptr() as usize;
        }
    }
}
#[cfg(test)]
mod tests;
mod track;
mod wheels {
    //! No-slip fallback. Project each grounded axle's body-frame displacement
    //! onto its rolling direction. A turning chassis moves each axle differently.
    use glam::{DQuat, DVec3};
    use ozton_analysis::mechanism_playback::MAX_GAP_S;
    use ozton_robot_model::{JointKind, SimRobotSpec};

    use crate::poses::Pose;

    pub(super) struct Wheels {
        axles: Vec<Axle>,
        previous: Option<(f64, Pose)>,
    }

    struct Axle {
        index: usize,
        direction: DVec3,
        offset: DVec3,
        angle: f64,
    }

    impl Wheels {
        pub fn new(robot: &SimRobotSpec) -> Self {
            let axles = robot
                .joints
                .iter()
                .enumerate()
                .filter_map(|(index, joint)| {
                    let parent = robot
                        .bodies
                        .iter()
                        .find(|b| b.id == joint.parent_body && b.is_chassis)?;
                    let body = robot.bodies.iter().find(|b| b.id == joint.child_body)?;
                    let radius = body.wheel_radius(true)?;
                    let JointKind::Revolute { axis, .. } = joint.kind;
                    let rotation = DQuat::from_array(parent.initial_quat_xyzw);
                    let normal = rotation * DVec3::from_array(axis);
                    let direction = normal.cross(DVec3::Z).try_normalize()? / radius;
                    let offset = DVec3::from_array(parent.initial_pos_local_m)
                        + rotation * DVec3::from_array(joint.parent_anchor_m);
                    Some(Axle {
                        index,
                        direction,
                        offset,
                        angle: 0.,
                    })
                })
                .collect();
            Self {
                axles,
                previous: None,
            }
        }

        pub fn reset(&mut self) {
            self.previous = None;
        }

        pub fn advance(&mut self, pose: Pose, time: f64) {
            if let Some((last, prev)) = self.previous
                && time - last <= MAX_GAP_S
            {
                let dh = f64::from(pose.h - prev.h);
                let turn = dh.sin().atan2(dh.cos());
                let chord = DVec3::new(f64::from(pose.x - prev.x), f64::from(pose.y - prev.y), 0.);
                let half = turn * 0.5;
                let scale = if half == 0. { 1. } else { half / half.sin() };
                let travel = DQuat::from_rotation_z(-f64::from(prev.h) - half) * chord * scale;
                for axle in &mut self.axles {
                    let delta = travel + DVec3::Z.cross(axle.offset) * turn;
                    axle.angle += axle.direction.dot(delta);
                }
            }
            self.previous = Some((time, pose));
        }

        pub fn angles(&self) -> impl Iterator<Item = (usize, f64)> + '_ {
            self.axles.iter().map(|axle| (axle.index, axle.angle))
        }
    }
}

use std::{
    collections::BTreeMap,
    sync::{Arc, Mutex},
};

use input::Inputs;
pub use input::relevant;
use model::Model;
use ozton_analysis::log::{PacketKey, Session};
use ozton_robot_model::SimRobotSpec;
use ozton_simulator::protocol::BodyPose;

#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub enum Origin {
    Unknown,
    Predicted,
    Derived,
    Measured,
}

pub struct Frame {
    pub bodies: BTreeMap<String, BodyPose>,
    pub sources: BTreeMap<String, Origin>,
    pub records: Vec<crate::resolution::Record>,
}

pub struct Reconstruction {
    model: Arc<Model>,
    runs: Mutex<Vec<Run>>,
}

struct Run {
    first: PacketKey,
    last: PacketKey,
    last_time: Option<f64>,
    count: usize,
    rows: usize,
    inputs: Inputs,
}

impl Reconstruction {
    pub fn robot_spec(&self) -> &SimRobotSpec {
        &self.model.robot
    }
    pub fn label<'a>(&'a self, id: &'a str) -> &'a str {
        self.model
            .robot
            .joints
            .iter()
            .find(|j| j.id == id)
            .map_or(id, |j| j.name.as_str())
    }
    pub fn new(robot: &SimRobotSpec) -> Result<Self, String> {
        Ok(Self {
            model: Arc::new(Model::new(robot)?),
            runs: Mutex::default(),
        })
    }

    pub(crate) fn kinematics(
        &self,
        frame: crate::replay::Frame<'_>,
    ) -> Result<Option<Frame>, String> {
        let session = frame.session();
        let Some(first) = session.rows.first() else {
            return Ok(None);
        };
        let mut runs = self.runs.lock().map_err(|error| error.to_string())?;
        runs.retain(|run| run.first.retained());
        let run = match runs.iter_mut().find(|run| run.first.matches(first)) {
            Some(run) => run,
            None => {
                runs.push(Run::new(&self.model, first));
                runs.last_mut().ok_or("Missing reconstruction run")?
            }
        };
        run.update(&self.model, session, first);
        let observations = self.model.observations(&run.inputs, frame);
        drop(runs);
        if observations.axes.iter().all(Option::is_none) && observations.slides.is_empty() {
            return Ok(None);
        }
        self.model.resolve(observations).map(Some)
    }
}
