//! Fixed-rate integration shared by the firmware clock and standalone physics.
use std::time::Duration;

use super::PhysicsWorld;

/// Maximum interval between collision passes, also the SDK clock tick.
pub const PHYSICS_TICK: Duration = Duration::from_millis(1);

impl PhysicsWorld {
    /// Advance the 3D Rapier physics world, explicit gear network, anisotropic wheel contacts,
    /// real V5 battery discharge, and sensors by `dt_s` seconds.
    pub fn step(&mut self, dt_s: f64, disabled: bool) {
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return;
        }
        self.brain.sync_power(&self.battery);
        if disabled || !self.brain.is_powered {
            for m in &mut self.motors {
                m.mode = crate::motor::MotorControlMode::Off;
                m.target_voltage_mv = 0;
                m.target_velocity_rpm = 0;
            }
        }
        // Rapier subdivides constraint solving internally. Repeating the full
        // pipeline here also repeats collision detection and all device work.
        let steps = (dt_s / PHYSICS_TICK.as_secs_f64()).ceil() as usize;
        let dt = dt_s / steps as f64;
        for _ in 0..steps {
            self.step_mechanics(dt);
            self.robot_physics
                .step_rubber_bands(&mut self.engine.sim.soft_bodies);
            for cable in self.robot_physics.cables.values_mut() {
                cable.step(
                    &mut self.engine.sim.bodies,
                    &self.robot_physics.joint_positions,
                    dt,
                );
            }
            self.engine.step(dt, &self.robot_physics);
            self.robot_physics.flex.solve(&mut self.engine.sim, dt);
            self.step_contact_surfaces(dt);
            self.solve_chain_contacts(dt);
            for cable in self.robot_physics.cables.values() {
                cable.solve_contacts(&mut self.engine.sim, dt);
            }
            self.read_chassis();
            self.read_field();
            self.read_joints();
            self.step_power(dt);
            self.sim_time_s += dt;
            self.sample_sensors(dt);
            self.observe_game();
        }
    }
}
