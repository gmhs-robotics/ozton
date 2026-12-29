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
        let pose = |i: usize| path.bodies[i].1;
        path.route
            .follow(pose)
            .ok_or("Cannot resolve spacer contacts.")?;
        // Older centered ties only stored the connector. Recover the initial
        // point on the rim once, then keep that material point on the body.
        let centered = |s: &super::geometry::Site<usize>| s.radius > 0. && s.tie.is_none();
        if centered(&path.route.start) || centered(&path.route.end) {
            let mut first = None;
            let mut last = None;
            path.route
                .visit(
                    pose,
                    |_, a, _, b| {
                        first.get_or_insert(a);
                        last = Some(b);
                    },
                    |_| {},
                )
                .ok_or("Cannot locate string ends.")?;
            for (s, point) in [(&mut path.route.start, first), (&mut path.route.end, last)] {
                if centered(s) {
                    let local = pose(s.body).inverse_transform_point(point.ok_or("Missing span")?);
                    s.tie = Some(super::Tie {
                        radial: (local - s.center).normalize().into(),
                        winding: None,
                        wrap_rad: 0.,
                    });
                }
            }
        }
        Ok(path)
    }

    pub(super) fn bind(cable: &Cable, robot: &SimRobotSpec) -> Result<Self, ModelError> {
        let poses = robot.starting_poses()?;
        let mut bodies = Vec::<(String, Pose)>::new();
        let route = cable.route(robot, |body| {
            if let Some(index) = bodies.iter().position(|(id, _)| id == body) {
                return index;
            }
            let b = robot.bodies.iter().find(|b| b.id == body).unwrap();
            bodies.push((
                b.id.clone(),
                poses.get(body).copied().unwrap_or_else(|| {
                    ozton_rigid_body::pose(b.initial_pos_local_m, b.initial_quat_xyzw)
                }),
            ));
            bodies.len() - 1
        })?;
        Ok(Self { route, bodies })
    }

    /// Arc contact at each tie, including partial turns, in string order.
    pub fn turns(&self) -> [f64; 2] {
        [self.route.start, self.route.end]
            .map(|s| s.tie.map_or(0., |t| t.wrap_rad / std::f64::consts::TAU))
    }

    pub fn length_m(&self) -> Result<f64, ModelError> {
        self.route
            .visit(|i| self.bodies[i].1, |_, _, _, _| {}, |_| {})
            .ok_or_else(|| "No clear tangent. Check spacer spacing and alignment.".into())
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
                // Coincident turns share the same circle. Draw it once and
                // finish at the actual tangent, independent of the turn count.
                let angle = if arc.angle > std::f64::consts::TAU {
                    std::f64::consts::TAU + arc.angle.rem_euclid(std::f64::consts::TAU)
                } else {
                    arc.angle
                };
                let steps = (angle.to_degrees() / 10.).ceil() as usize;
                let mut prev = arc.center + arc.radial;
                for i in 1..=steps {
                    let next: Vector = arc.center
                        + Rotation::from_axis_angle(arc.axis, angle * i as f64 / steps as f64)
                            * arc.radial;
                    emit.borrow_mut()(prev.into(), next.into());
                    prev = next;
                }
            },
        )
    }
}
