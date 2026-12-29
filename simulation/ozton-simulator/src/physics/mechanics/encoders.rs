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
            if tj.ratio.abs() < 1e-9 {
                continue;
            }
            let live_i = inertia(tj.index);
            let j = &states[tj.index];
            let w = live_i * tj.ratio * tj.ratio;
            w_sum += w;
            pos_num += w * (j.position / tj.ratio);
            vel_num += w * (j.velocity / tj.ratio);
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
            for &(port, shaft) in &train.motors {
                let shaft_rev = (train.root_pos * shaft.ratio) / TAU;
                let vel_rpm = (train.root_vel * shaft.ratio) * (60.0 / TAU);
                self.motors[usize::from(port - 1)].sync_shaft(shaft_rev, vel_rpm);
            }
        }
        for &(port, pos_rad, vel_radps) in &net.unassigned_motors {
            self.motors[usize::from(port - 1)].sync_shaft(pos_rad / TAU, vel_radps * (60.0 / TAU));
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
            let mut momentum = i_rotor * *vel_radps + torque * dt;
            if fidelity.drag_and_stiction {
                let limit = m.friction_torque_nm() * dt;
                momentum -= momentum.clamp(-limit, limit);
            }
            *vel_radps = momentum / i_rotor;
            *pos_rad += *vel_radps * dt;
        }
    }
}

#[test]
fn free_shaft_sticks_and_stops_without_reversing() {
    use crate::{
        SimFidelity,
        motor::{MotorControlMode, MotorGearset, MotorProfile, MotorState},
    };
    let mut network = super::MechanicalNetwork::default();
    network.unassigned_motors.push((1, 0., 0.));
    let mut motors = [MotorState::new(MotorGearset::Green)];
    motors[0].configure(
        MotorProfile {
            friction_current_a: Some(0.2),
            ..Default::default()
        },
        &Default::default(),
    );
    motors[0].mode = MotorControlMode::Voltage;
    for (mv, moving) in [(200, false), (3000, true), (0, false)] {
        motors[0].target_voltage_mv = mv;
        for _ in 0..500 {
            network.step_free_motors(&mut motors, 12., 0.001, SimFidelity::default());
            assert!(network.unassigned_motors[0].2 >= 0.);
        }
        assert_eq!(network.unassigned_motors[0].2 > 0., moving);
    }
}
