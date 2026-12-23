//! Map impulse constraints between rigid shaft groups and the body's hinge coordinates.
use super::*;

struct Shaft {
    inertia: f64,
    velocity: f64,
    impulse: f64,
}

impl PhysicsWorld {
    pub(super) fn transmit_impulses(&self, dt: f64, efforts: &[f64], impulses: &mut [f64]) {
        let net = &self.robot_physics.mechanics;
        let mut endpoints = vec![(0, 0.0); self.joints.len()];
        let mut weights = vec![0.; self.joints.len()];
        let mut shafts = Vec::with_capacity(net.trains.len());
        for (index, t) in net.trains.iter().enumerate() {
            let mut inertia = 0.;
            let mut applied = 0.;
            for j in &t.joints {
                let i = j.index;
                let live = joint_effective_inertia(
                    &self.engine.sim,
                    &self.robot_physics.links,
                    &self.robot.joints[i],
                );
                endpoints[i] = (index, j.rho);
                weights[i] = live * j.rho;
                inertia += weights[i] * j.rho;
                applied += (efforts[i] * dt + impulses[i]) * j.rho;
            }
            shafts.push(Shaft {
                inertia,
                velocity: t.root_vel + applied / inertia,
                impulse: 0.,
            });
        }
        // Alternating sweeps allow a chain of idlers to load the motor in this step.
        for sweep in 0..self.engine.sim.integration_parameters.num_solver_iterations {
            for k in 0..net.meshes.len() {
                let m = &net.meshes[if sweep % 2 == 0 {
                    k
                } else {
                    net.meshes.len() - 1 - k
                }];
                let (a, ra) = endpoints[m.a];
                let (b, rb) = endpoints[m.b];
                if a == b {
                    continue;
                }
                let ja = -m.ratio * ra;
                let jb = rb;
                let phase = self.joints[m.b].position - m.ratio * self.joints[m.a].position;
                let speed = ja * shafts[a].velocity + jb * shafts[b].velocity;
                let (fa, fb) = if speed * ja * shafts[a].velocity >= 0. {
                    (1., m.efficiency)
                } else {
                    (m.efficiency, 1.)
                };
                let inv = fa * ja * ja / shafts[a].inertia + fb * jb * jb / shafts[b].inertia;
                let lambda = m.impulse(phase, speed, inv, dt);
                for (idx, jac) in [(a, ja * fa), (b, jb * fb)] {
                    let shaft = &mut shafts[idx];
                    shaft.impulse += lambda * jac;
                    shaft.velocity += lambda * jac / shaft.inertia;
                }
            }
        }
        for (t, s) in net.trains.iter().zip(shafts) {
            for j in &t.joints {
                impulses[j.index] += s.impulse * weights[j.index] / s.inertia;
            }
        }
    }
}
