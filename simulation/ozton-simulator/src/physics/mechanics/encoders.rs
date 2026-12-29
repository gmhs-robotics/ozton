//! Read driven shafts from Rapier and integrate unconnected motor encoders.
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
        // Joint state and inertia only change at readback or a mass edit.
        // The next torque tick consumes the same shaft projection.
        let net = &mut self.robot_physics.mechanics;
        for (step, hinge) in net.steps.iter_mut().zip(&self.robot_physics.hinges) {
            step.inertia = hinge
                .as_ref()
                .map_or(1e-3, |h| h.inertia(&self.engine.sim.bodies));
        }
        for train in &mut net.trains {
            train.inertia = train.synchronize(&self.joints, |i| net.steps[i].inertia);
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

impl super::MechanicalNetwork {
    pub(super) fn step_free_motors(
        &mut self,
        motors: &mut [crate::motor::MotorState],
        battery_v: f64,
        dt: f64,
        fidelity: crate::SimFidelity,
    ) {
        // These rotors have no attached body or encoder in Rapier.
        for (port, pos_rad, vel_radps) in &mut self.unassigned_motors {
            let m = &mut motors[usize::from(*port - 1)];
            let i_rotor = m.rotor_inertia();
            let tau_mech = i_rotor / m.back_emf_damping().max(1e-9);
            let rpm = *vel_radps * (60.0 / TAU);
            let torque = m.compute_loaded_torque_with_fidelity(
                rpm,
                battery_v,
                dt,
                tau_mech,
                fidelity.thermal_simulation,
                fidelity.motor_current_limit,
            );
            let loss = if fidelity.drag_and_stiction {
                0.001 * *vel_radps + 0.004 * libm::tanh(*vel_radps / 1.5)
            } else {
                0.0
            };
            *vel_radps = (*vel_radps + ((torque - loss) / i_rotor) * dt).clamp(-200.0, 200.0);
            *pos_rad += *vel_radps * dt;
        }
    }
}
