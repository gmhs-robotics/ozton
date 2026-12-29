//! Retain only cable bindings for live preview and rendering.
use std::cell::RefCell;

use rapier3d_f64::prelude::{Pose, Rotation, Vector};

use super::{Cable, route::Route};
use crate::{ModelError, SimRobotSpec};

pub struct CablePath {
    route: Route<usize>,
    bodies: Vec<(String, Pose)>,
}

impl CablePath {
    pub fn new(cable: &Cable, robot: &SimRobotSpec) -> Result<Self, ModelError> {
        let mut path = Self::bind(cable, robot)?;
        path.route
            .follow(|i| path.bodies[i].1)
            .ok_or("Cannot resolve spacer contacts.")?;
        Ok(path)
    }

    fn bind(cable: &Cable, robot: &SimRobotSpec) -> Result<Self, ModelError> {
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

/// An uncommitted line pulled through the selected CAD supports at the displayed pose.
pub struct Pull {
    path: CablePath,
    cable: Cable,
    cursor: Vector,
}

impl Pull {
    pub fn new(robot: &SimRobotSpec, nodes: &[String], start: &str) -> Result<Self, ModelError> {
        use super::route::{connector, support};
        let mut cable = Cable {
            selected_only: true,
            start: start.into(),
            surface_start: support(robot, connector(robot, start)?).is_some(),
            ..Cable::default()
        };
        for id in nodes.iter().filter(|s| s.as_str() != start) {
            cable.end = id.clone();
            if support(robot, connector(robot, id)?).is_some() {
                cable.spacers.push(id.clone());
            }
        }
        let mut path = CablePath::bind(&cable, robot)?;
        let poses = robot.starting_poses()?;
        for (id, pose) in &mut path.bodies {
            if let Some(current) = poses.get(id) {
                *pose = *current;
            }
        }
        let start = path.route.start;
        let cursor = start.world(path.bodies[start.body].1).center;
        path.bodies[path.route.end.body] = (String::new(), Pose::IDENTITY);
        path.route.end.center = cursor;
        Ok(Self {
            path,
            cable,
            cursor,
        })
    }

    /// Subdivide long pointer jumps so a swept span cannot skip a whole spacer.
    pub fn move_to(&mut self, point: [f64; 3]) {
        let target = Vector::from(point);
        if !target.is_finite() {
            return;
        }
        let route = &mut self.path.route;
        let pose = |i: usize| self.path.bodies[i].1;
        let step = route
            .spacers
            .iter()
            .map(|s| s.radius)
            .fold(f64::INFINITY, f64::min);
        let steps = (self.cursor.distance(target) / step).ceil().max(1.) as usize;
        for i in 1..=steps {
            let p = self.cursor.lerp(target, i as f64 / steps as f64);
            if let Some(g) = route.guides.last() {
                let s = g.entry.world(pose(g.entry.body));
                let d = p - s.center;
                if (d - s.axis * d.dot(s.axis)).length() <= s.radius {
                    continue;
                }
            }
            route.end.center = p;
            let _ = route.follow(pose);
        }
        self.cursor = target;
    }

    pub fn segments(&self, segment: impl FnMut([f64; 3], [f64; 3])) {
        self.path.segments(|_| None, segment);
    }

    pub fn finish(&mut self, robot: &SimRobotSpec, end: &str) -> Result<Cable, ModelError> {
        let c = super::route::connector(robot, end)?;
        let poses = robot.starting_poses()?;
        let center = poses.get(&c.body_id).map_or_else(
            || super::route::position(robot, c),
            |pose| pose.transform_point(c.position_body_m.into()),
        );
        self.move_to(center.into());
        let mut cable = self.cable.clone();
        cable.end = end.into();
        cable.surface_end = cable.spacers.iter().any(|id| id == end);
        for g in &self.path.route.guides {
            let Some((index, winding)) = g.contact else {
                continue;
            };
            let id = &cable.spacers[index];
            if id != end {
                cable.pulleys.push(super::Pulley {
                    entry: id.clone(),
                    winding: Some(winding),
                    ..Default::default()
                });
            }
        }
        cable.spacers.retain(|id| id != end);
        cable.length_m = cable.initial_path_m(robot)?;
        cable.validate(robot)?;
        Ok(cable)
    }
}
