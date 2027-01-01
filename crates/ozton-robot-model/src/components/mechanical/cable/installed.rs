use std::collections::BTreeMap;

use rapier3d_f64::prelude::*;

use super::{Cable, CableState, route::Route};
mod contact;
use crate::SimRobotSpec;

/// Force and torque per unit line tension, combined for each body.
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

    fn measure(&mut self, bodies: &RigidBodySet) -> Option<f64> {
        for (pose, pull) in self.poses.iter_mut().zip(&mut self.pulls) {
            *pose = *bodies[pull.handle].position();
            pull.force = Vector::ZERO;
            pull.torque = Vector::ZERO;
        }
        self.route.follow(|i| self.poses[i])?;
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
        )?;
        self.state.path_m = path;
        let slack = self.length - path;
        self.state.slack_m = slack.max(0.);
        Some(slack)
    }

    /// Sample every line at the same pre-integration velocities.
    pub fn update_tension(&mut self, bodies: &RigidBodySet, dt: f64) {
        self.state.tension_n = 0.;
        if self.state.broken {
            return;
        }
        let tension = self.solve_tension(bodies, dt);
        self.state.unresolved = tension.is_none();
        let Some(tension) = tension else { return };
        if tension >= self.strength {
            self.state.broken = true;
        } else {
            self.state.tension_n = tension;
        }
    }

    /// Force and torque on each body for one Rapier step. A sustained load
    /// lets static joint friction balance tension on every solver substep.
    pub fn loads(&self) -> impl Iterator<Item = (RigidBodyHandle, Vector, Vector)> + '_ {
        let t = self.state.tension_n;
        let pulls = if t > 0. { self.pulls.as_slice() } else { &[] };
        pulls
            .iter()
            .map(move |p| (p.handle, p.force * t, p.torque * t))
    }

    fn solve_tension(&mut self, bodies: &RigidBodySet, dt: f64) -> Option<f64> {
        let slack = self.measure(bodies)?;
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
        if slack > 0.0 {
            // A dropped pulley changes the path immediately and can only shorten it.
            if self.state.derailed.len() != previous_losses {
                self.measure(bodies)?;
            }
            return Some(0.);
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
            (-slack - dt * speed) / (self.length / self.rigidity + dt * dt * inverse_mass);
        tension.is_finite().then(|| tension.max(0.))
    }
}

impl InstalledCable {
    /// Tension is solved before integration. Carry the contacts through the
    /// final displacement without applying another impulse or advancing time.
    pub fn save_contacts_at(
        &self,
        bodies: &RigidBodySet,
        cable: &mut Cable,
    ) -> Result<(), crate::ModelError> {
        let mut route = self.route.clone();
        route
            .follow(|i| *bodies[self.pulls[i].handle].position())
            .ok_or("Cannot resolve the final string contacts.")?;
        route.save_contacts(cable);
        Ok(())
    }

    /// World-space segments for a simulation frame, including newly acquired contacts.
    pub fn segments(&self, bodies: &RigidBodySet) -> Vec<[[f32; 3]; 2]> {
        let mut lines = Vec::new();
        if !self.state.broken && !self.state.unresolved {
            let length = self.route.segments(
                |i| *bodies[self.pulls[i].handle].position(),
                |a, b| {
                    lines.push([a, b].map(|v| v.map(|x| x as f32)));
                },
            );
            if length.is_none() {
                lines.clear();
            }
        }
        lines
    }
}
