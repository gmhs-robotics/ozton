//! No-slip fallback. Project each grounded axle's body-frame displacement
//! onto its rolling direction. A turning chassis moves each axle differently.
use glam::{DQuat, DVec3};
use ozton_analysis::{log::Row, mechanism_playback::MAX_GAP_S};
use ozton_robot_model::{JointKind, SimRobotSpec};

use super::{
    Origin,
    track::{Point, Track},
};
use crate::poses::Pose;

pub(super) struct Wheels {
    axles: Vec<Axle>,
    previous: Option<(f64, Pose)>,
    segment: usize,
    identity: Option<(String, Option<f64>, Option<f64>)>,
}

struct Axle {
    index: usize,
    direction: DVec3,
    offset: DVec3,
    angle: f64,
    track: Track,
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
                    track: Track::default(),
                })
            })
            .collect();
        Self {
            axles,
            previous: None,
            segment: 0,
            identity: None,
        }
    }

    pub fn reset(&mut self) {
        self.segment += 1;
        self.previous = None;
        self.identity = None;
    }

    pub fn observe(&mut self, row: &Row, time: f64, clockwise: bool) {
        let identity = (
            row.text("lock_id").to_owned(),
            row.num("tag_id"),
            row.num("segment"),
        );
        if self.identity.as_ref().is_some_and(|old| old != &identity) {
            self.reset();
        }
        let pose = match row.pose_role() {
            Some("camera") => crate::poses::Source::Camera.pose(row),
            Some("fusion") => crate::poses::Source::Fusion.pose(row),
            _ => Pose::read(row),
        };
        let Some(pose) = pose else {
            self.reset();
            return;
        };
        self.advance(pose, time, clockwise, false);
        self.identity = Some(identity);
    }

    pub fn advance(&mut self, mut pose: Pose, time: f64, clockwise: bool, live: bool) {
        if clockwise {
            pose.h = -pose.h;
        }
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
        } else {
            self.reset();
        }
        self.previous = Some((time, pose));
        for axle in &mut self.axles {
            if live {
                axle.track.clear();
            }
            axle.track.push(Point {
                time,
                position: axle.angle,
                origin: Origin::Predicted,
                segment: self.segment,
                records: [None; 2],
            });
        }
    }

    pub fn at(&self, time: f64) -> impl Iterator<Item = (usize, Point)> + '_ {
        self.axles
            .iter()
            .filter_map(move |a| Some((a.index, a.track.at(time)?)))
    }
}
