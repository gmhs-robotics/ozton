//! Project joint motion onto a shared shaft for the torque solve and encoder readback.
use super::{GearTrain, PhysicsWorld, TAU};
use crate::JointStateSnapshot;

impl GearTrain {
    pub(super) fn synchronize(
        &mut self,
        states: &[JointStateSnapshot],
        inertia: impl Fn(usize) -> f64,
    ) -> f64 {
        let mut w_sum = 0.0;
        let mut pos_num = 0.0;
        let mut vel_num = 0.0;
        for tj in &self.joints {
            if tj.rho.abs() < 1e-9 {
                continue;
            }
            let live_i = inertia(tj.index);
            let j = &states[tj.index];
            let w = live_i * tj.rho * tj.rho;
            w_sum += w;
            pos_num += w * (j.position / tj.rho);
            vel_num += w * (j.velocity / tj.rho);
        }
        if w_sum > 1e-12 {
            self.root_pos = pos_num / w_sum;
            self.root_vel = vel_num / w_sum;
        }
        w_sum
    }
}

impl PhysicsWorld {
    /// Sync every motor's shaft encoder from Rapier's solved revolute joint motion.
    pub(in crate::physics) fn sync_mechanical_encoders(&mut self) {
        for train in &mut self.robot_physics.mechanics.trains {
            train.synchronize(&self.joints, |i| {
                self.robot_physics.hinges[i]
                    .as_ref()
                    .map_or(1e-3, |h| h.inertia(&self.engine.sim.bodies))
            });
            for tm in &train.motors {
                if (1..=21).contains(&tm.port) {
                    let shaft_rev = (train.root_pos * tm.rho) / TAU;
                    let vel_rpm = (train.root_vel * tm.rho) * (60.0 / TAU);
                    self.motors[usize::from(tm.port - 1)].sync_shaft(shaft_rev, vel_rpm);
                }
            }
        }
        for &(port, pos_rad, vel_radps) in &self.robot_physics.mechanics.unassigned_motors {
            if (1..=21).contains(&port) {
                self.motors[usize::from(port - 1)]
                    .sync_shaft(pos_rad / TAU, vel_radps * (60.0 / TAU));
            }
        }
    }
}
