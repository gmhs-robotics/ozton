use std::collections::BTreeMap;

use rapier3d_f64::prelude::*;

use super::{Cable, CableState, route::Route};
mod contact;
use crate::SimRobotSpec;

/// Linear and angular impulse per unit line impulse, combined for each body.
/// Combining before computing effective mass matters for moving pulley blocks.
struct Pull {
    handle: RigidBodyHandle,
    force: Vector,
    torque: Vector,
}

pub struct InstalledCable {
    pub(super) route: Route<usize>,
    pulls: Vec<Pull>,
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
        let initial = super::CablePath::new(cable, robot).expect("validated cable path");
        let path_m = initial.length_m().expect("validated cable length");
        // One entry per rigid body, shared by every span bearing on it.
        let pulls: Vec<_> = initial
            .bodies
            .iter()
            .map(|(id, _)| Pull {
                handle: links[id],
                force: Vector::ZERO,
                torque: Vector::ZERO,
            })
            .collect();
        Self {
            route: initial.route,
            poses: vec![Pose::IDENTITY; pulls.len()],
            pulls,
            length: cable.length_m,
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

    pub fn step(&mut self, bodies: &mut RigidBodySet, dt: f64) {
        if self.state.broken {
            return;
        }
        self.measure(bodies);
        if self.state.broken {
            return;
        }
        let slack = self.length - self.state.path_m;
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
                self.state.slack_m = self.length - self.state.path_m;
            }
            return;
        }
        // Backward Euler for a unilateral spring. J is the negative extension
        // gradient. Solve T = EA/L * (extension - dt Jv - dt² J M⁻¹ Jᵀ T).
        let mut speed = 0.0;
        let mut inverse_mass = 0.0;
        for p in &self.pulls {
            let body = &bodies[p.handle];
            speed += p.force.dot(body.linvel()) + p.torque.dot(body.angvel());
            inverse_mass += ozton_rigid_body::inverse_mass(body, p.force, p.torque);
        }
        let tension =
            (-slack - dt * speed).max(0.0) / (self.length / self.rigidity + dt * dt * inverse_mass);
        if !tension.is_finite() || tension >= self.strength {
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
