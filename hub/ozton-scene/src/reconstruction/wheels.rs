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
