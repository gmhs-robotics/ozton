//! Retain only cable bindings for live preview and rendering.
use std::cell::RefCell;

use rapier3d_f64::prelude::{Pose, Rotation, Vector};

use super::{Cable, route::Route};
use crate::{ModelError, SimRobotSpec};

pub struct CablePath {
    pub(super) route: Route<usize>,
    pub(super) bodies: Vec<(String, Pose)>,
}

impl CablePath {
    pub fn new(cable: &Cable, robot: &SimRobotSpec) -> Result<Self, ModelError> {
        let mut path = Self::bind(cable, robot)?;
        path.route
            .follow(|i| path.bodies[i].1)
            .ok_or("Cannot resolve spacer contacts.")?;
        Ok(path)
    }

    pub(super) fn bind(cable: &Cable, robot: &SimRobotSpec) -> Result<Self, ModelError> {
        let mut bodies = Vec::new();
        let route = cable.route(robot, |c| {
            let b = robot.bodies.iter().find(|b| b.id == c.body_id).unwrap();
            bodies.push((
                b.id.clone(),
                ozton_rigid_body::pose(b.initial_pos_local_m, b.initial_quat_xyzw),
            ));
            bodies.len() - 1
        })?;
        Ok(Self { route, bodies })
    }

    pub fn segments(
        &self,
        transform: impl Fn(&str) -> Option<([f64; 3], [f64; 4])>,
        segment: impl FnMut([f64; 3], [f64; 3]),
    ) -> Option<f64> {
        let pose = |i: usize| {
            let (id, rest) = &self.bodies[i];
            transform(id).map_or(*rest, |(p, q)| ozton_rigid_body::pose(p, q))
        };
        self.route.segments(pose, segment)
    }
}

impl Route<usize> {
    pub(super) fn segments(
        &self,
        pose: impl Fn(usize) -> Pose,
        segment: impl FnMut([f64; 3], [f64; 3]),
    ) -> Option<f64> {
        let emit = RefCell::new(segment);
        self.visit(
            pose,
            |_, x, _, y| emit.borrow_mut()(x.into(), y.into()),
            |arc| {
                // At most ten degrees per segment (under 0.4% radial error).
                let steps = (arc.angle.to_degrees() / 10.).ceil() as usize;
                let mut prev = arc.center + arc.radial;
                for i in 1..=steps {
                    let next: Vector = arc.center
                        + Rotation::from_axis_angle(arc.axis, arc.angle * i as f64 / steps as f64)
                            * arc.radial;
                    emit.borrow_mut()(prev.into(), next.into());
                    prev = next;
                }
            },
        )
    }
}
