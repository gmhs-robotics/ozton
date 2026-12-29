//! Fixed-rate integration shared by the firmware clock and standalone physics.
use std::time::Duration;

use super::PhysicsWorld;

/// SDK, motor and device tick. Interactive physics groups four ticks per collision solve.
pub const PHYSICS_TICK: Duration = Duration::from_millis(1);
const DRIVING_INTERVAL_S: f64 = 1.0 / crate::SimFidelity::driving().contact_hz() as f64;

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
        // Motor impulses, electrical loads and sensor sampling stay on the
        // firmware clock. Only the expensive world solve runs at a lower rate.
        let steps = (dt_s / PHYSICS_TICK.as_secs_f64()).ceil() as usize;
        let dt = dt_s / steps as f64;
        for _ in 0..steps {
            // Standalone clients may submit partial ticks. End exactly at
            // the next contact boundary even when a tick straddles it.
            let until = DRIVING_INTERVAL_S - self.engine.pending_dt_s;
            if self.robot.physics.fidelity.fast_dynamics && dt > until + f64::EPSILON {
                self.device_tick(until);
                self.device_tick(dt - until);
            } else {
                self.device_tick(dt);
            }
        }
    }

    fn device_tick(&mut self, dt: f64) {
        self.step_mechanics(dt);
        self.engine.pending_dt_s += dt;
        let solve = !self.robot.physics.fidelity.fast_dynamics
            || self.engine.pending_dt_s + f64::EPSILON >= DRIVING_INTERVAL_S;
        if solve {
            self.solve_contacts();
        }
        self.read_joints();
        self.step_power(dt);
        self.sim_time_s += dt;
        self.sample_sensors(dt);
        if solve {
            self.observe_game();
        }
    }

    fn solve_contacts(&mut self) {
        let dt = std::mem::take(&mut self.engine.pending_dt_s);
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
    }

    /// Resolve any partial contact interval before taking a final snapshot
    /// or changing physics settings. No additional simulation time elapses.
    pub fn finish_step(&mut self) {
        if self.engine.pending_dt_s > 0.0 {
            self.solve_contacts();
            self.read_joints();
            self.observe_game();
        }
    }
}

impl PhysicsWorld {
    fn step_power(&mut self, dt: f64) {
        let fidelity = self.robot.physics.fidelity;
        let motor_a: f64 = self
            .motors
            .iter()
            .map(|m| m.bus_current_a(self.brain.bus_voltage_v))
            .sum();
        let sensor_a = self.brain.sensor_bus_draw_a(&self.robot.sensors);
        self.battery.step_with_fidelity(
            motor_a + sensor_a,
            dt,
            fidelity.battery_simulation,
            fidelity.thermal_simulation,
        );
        self.brain.sync_power(&self.battery);
    }
}
