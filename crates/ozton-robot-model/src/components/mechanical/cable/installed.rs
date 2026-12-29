use std::collections::BTreeMap;

use rapier3d_f64::prelude::*;

use super::{Cable, CableState, route::Route};
mod contact;
use crate::{JointKind, SimRobotSpec};

/// Linear and angular impulse per unit line impulse, combined for each body.
/// Combining before computing effective mass matters for moving pulley blocks.
struct Pull {
    handle: RigidBodyHandle,
    force: Vector,
    torque: Vector,
}

struct Drum {
    joint: usize,
    parent: usize,
    child: usize,
    axis: Vector,
    radius: f64,
}

pub struct InstalledCable {
    selected_only: bool,
    route: Route<usize>,
    pulls: Vec<Pull>,
    drum: Option<Drum>,
    poses: Vec<Pose>,
    length: f64,
    rigidity: f64,
    radius: f64,
    strength: f64,
    pub state: CableState,
}

impl InstalledCable {
    pub fn new(
        cable: &Cable,
        robot: &SimRobotSpec,
        links: &BTreeMap<String, RigidBodyHandle>,
    ) -> Self {
        let mut pulls = Vec::<Pull>::new();
        let mut index = |body: &str| {
            let handle = links[body];
            pulls
                .iter()
                .position(|p| p.handle == handle)
                .unwrap_or_else(|| {
                    pulls.push(Pull {
                        handle,
                        force: Vector::ZERO,
                        torque: Vector::ZERO,
                    });
                    pulls.len() - 1
                })
        };
        let route = cable
            .route(robot, |c| index(&c.body_id))
            .expect("validated cable route");
        let drum = cable.winch.as_ref().map(|w| {
            let (joint, j) = robot
                .joints
                .iter()
                .enumerate()
                .find(|(_, j)| j.id == w.joint)
                .expect("validated drum joint");
            let JointKind::Revolute { axis, .. } = j.kind;
            Drum {
                joint,
                parent: index(&j.parent_body),
                child: index(&j.child_body),
                axis: Vector::from(axis).normalize(),
                radius: if w.reverse { -w.radius_m } else { w.radius_m },
            }
        });
        let path_m = cable.initial_path_m(robot).expect("validated cable path");
        Self {
            route,
            poses: vec![Pose::IDENTITY; pulls.len()],
            pulls,
            drum,
            length: cable.length_m,
            selected_only: cable.selected_only,
            rigidity: cable.rope.axial_rigidity(),
            strength: cable.rope.properties().2,
            radius: cable.rope.properties().0 * 0.5,
            state: CableState {
                path_m,
                slack_m: (cable.length_m - path_m).max(0.0),
                ..Default::default()
            },
        }
    }

    fn measure(&mut self, bodies: &RigidBodySet) {
        for (pose, pull) in self.poses.iter_mut().zip(&mut self.pulls) {
            *pose = *bodies[pull.handle].position();
            pull.force = Vector::ZERO;
            pull.torque = Vector::ZERO;
        }
        if self.route.follow(|i| self.poses[i]).is_none() {
            self.state.broken = true;
            self.state.tension_n = 0.;
            return;
        }
        let pulls = &mut self.pulls;
        let path = self.route.visit(
            |i| self.poses[i],
            |a, x, b, y| {
                let direction = (y - x).normalize_or_zero();
                for (p, point, force) in [(a, x, direction), (b, y, -direction)] {
                    let pull = &mut pulls[p];
                    pull.force += force;
                    pull.torque += (point - bodies[pull.handle].center_of_mass()).cross(force);
                }
            },
            |_| {},
        );
        if let Some(path) = path {
            self.state.path_m = path;
        } else {
            // Overlap or loss of a common tangent invalidates the constraint.
            self.state.broken = true;
            self.state.tension_n = 0.;
        }
    }

    pub fn step(&mut self, bodies: &mut RigidBodySet, positions: &[f64], dt: f64) {
        if self.state.broken {
            return;
        }
        let free = self.length
            - self
                .drum
                .as_ref()
                .map_or(0.0, |w| positions[w.joint] * w.radius);
        self.measure(bodies);
        if self.state.broken {
            return;
        }
        let slack = free - self.state.path_m;
        let previous_losses = self.state.derailed.len();
        for (i, g) in self.route.guides.iter_mut().enumerate() {
            let Some(r) = g.release else { continue };
            if g.derailed {
                continue;
            }
            if slack < r.slack_m {
                g.elapsed = 0.0;
            } else {
                g.elapsed += dt;
                if g.elapsed >= r.duration_s {
                    g.derailed = true;
                    self.state.derailed.push(i + 1);
                }
            }
        }
        self.state.slack_m = slack.max(0.0);
        self.state.tension_n = 0.0;
        if slack > 0.0 {
            // A dropped pulley changes the path immediately and can only shorten it.
            if self.state.derailed.len() != previous_losses {
                self.measure(bodies);
                self.state.slack_m = free - self.state.path_m;
            }
            return;
        }
        if let Some(w) = &self.drum {
            let torque = bodies[self.pulls[w.parent].handle].rotation() * w.axis * w.radius;
            self.pulls[w.parent].torque += torque;
            self.pulls[w.child].torque -= torque;
        }

        // Backward Euler for a unilateral spring. J is the negative extension
        // gradient. Solve T = EA/L * (extension - dt Jv - dt² J M⁻¹ Jᵀ T).
        let mut speed = 0.0;
        let mut inverse_mass = 0.0;
        for p in &self.pulls {
            let body = &bodies[p.handle];
            let m = body.mass_properties();
            speed += p.force.dot(body.linvel()) + p.torque.dot(body.angvel());
            inverse_mass += p.force.dot(m.effective_inv_mass * p.force)
                + p.torque.dot(m.effective_world_inv_inertia * p.torque);
        }
        let tension =
            (-slack - dt * speed).max(0.0) / (free / self.rigidity + dt * dt * inverse_mass);
        if free <= 0.0 || !tension.is_finite() || tension >= self.strength {
            self.state.broken = true;
            return;
        }
        self.state.tension_n = tension;
        for p in &self.pulls {
            let body = &mut bodies[p.handle];
            body.apply_impulse(p.force * (tension * dt), true);
            body.apply_torque_impulse(p.torque * (tension * dt), true);
        }
    }
}

mod display;
