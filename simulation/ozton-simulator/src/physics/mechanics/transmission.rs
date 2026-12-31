//! Map impulse constraints between rigid shaft groups and the body's hinge coordinates.
use super::*;

pub(super) struct Shaft {
    inertia: f64,
    velocity: f64,
    impulse: f64,
}

impl PhysicsWorld {
    pub(super) fn transmit_impulses(&mut self, dt: f64) {
        let net = &mut self.robot_physics.mechanics;
        let endpoints = &net.endpoints;
        let shafts = &mut net.shafts;
        shafts.clear();
        for t in &net.trains {
            let inertia = t.inertia;
            let mut applied = 0.;
            for j in &t.joints {
                let step = &net.steps[j.index];
                applied += (step.effort * dt + step.impulse) * j.ratio;
            }
            shafts.push(Shaft {
                inertia,
                velocity: t.root_vel + applied / inertia,
                impulse: 0.,
            });
        }
        // Alternating sweeps allow a chain of idlers to load the motor in this step.
        let count = net.couplings.len();
        for constraint in &mut net.couplings {
            constraint.tension_n = 0.;
        }
        for sweep in 0..self.engine.sim.integration_parameters.num_solver_iterations {
            for k in 0..count {
                let index = if sweep % 2 == 0 { k } else { count - 1 - k };
                let constraint = &mut net.couplings[index];
                let coupling = constraint.coupling;
                let (a, ra) = endpoints[coupling.joint_a];
                let (b, rb) = endpoints[coupling.joint_b];
                if a == b {
                    continue;
                }
                let ja = -coupling.ratio * ra;
                let jb = rb;
                let phase = self.joints[coupling.joint_b].position
                    - coupling.ratio * self.joints[coupling.joint_a].position;
                let speed = ja * shafts[a].velocity + jb * shafts[b].velocity;
                let (fa, fb) = if speed * ja * shafts[a].velocity >= 0. {
                    (1., coupling.efficiency)
                } else {
                    (coupling.efficiency, 1.)
                };
                let inv = fa * ja * ja / shafts[a].inertia + fb * jb * jb / shafts[b].inertia;
                let lambda = coupling.impulse(phase, speed, inv, dt);
                if let Some(radius) = coupling.tension_radius_m {
                    constraint.tension_n += lambda / (dt * radius);
                }
                for (idx, jac) in [(a, ja * fa), (b, jb * fb)] {
                    let shaft = &mut shafts[idx];
                    shaft.impulse += lambda * jac;
                    shaft.velocity += lambda * jac / shaft.inertia;
                }
            }
        }
        for (t, s) in net.trains.iter().zip(shafts) {
            for j in &t.joints {
                let step = &mut net.steps[j.index];
                step.impulse += s.impulse * (step.inertia * j.ratio) / s.inertia;
            }
        }
    }
}
