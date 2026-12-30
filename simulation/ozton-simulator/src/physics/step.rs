//! Fixed-rate integration shared by the firmware clock and standalone physics.
use std::time::Duration;

use super::PhysicsWorld;

/// SDK, motor and device tick. Interactive physics can group up to four ticks.
pub const PHYSICS_TICK: Duration = Duration::from_millis(1);

impl PhysicsWorld {
    /// Advance the 3D Rapier physics world, explicit gear network, anisotropic wheel contacts,
    /// real V5 battery discharge, and sensors by `dt_s` seconds.
    pub fn step(&mut self, dt_s: f64, disabled: bool) {
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return;
        }
        self.brain.sync_power(&self.battery);
        if disabled || self.field_disabled() || !self.brain.is_powered {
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
        let interval = self
            .robot
            .physics
            .fidelity
            .resolution()
            .contacts
            .interval_ms() as f64
            * PHYSICS_TICK.as_secs_f64();
        for _ in 0..steps {
            // Standalone clients may submit partial ticks. End exactly at
            // the next contact boundary even when a tick straddles it.
            let until = interval - self.engine.pending_dt_s;
            if dt > until + f64::EPSILON {
                self.device_tick(until, interval);
                self.device_tick(dt - until, interval);
            } else {
                self.device_tick(dt, interval);
            }
        }
    }

    fn device_tick(&mut self, dt: f64, interval: f64) {
        self.begin_sensor_tick();
        self.step_mechanics(dt);
        self.robot_physics.project(&mut self.engine.sim);
        self.engine.pending_dt_s += dt;
        let solve = self.engine.pending_dt_s + f64::EPSILON >= interval
            || (!self.engine.contacts_initialized && self.needs_contact_refresh(interval));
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

    // On spawn, fidelity changes or an external shove there is no valid
    // predicted motion yet. Seed contacts promptly for fast-moving bodies.
    fn needs_contact_refresh(&self, interval: f64) -> bool {
        let sim = &self.engine.sim;
        let horizon = (self.engine.pending_dt_s + PHYSICS_TICK.as_secs_f64()).min(interval);
        let prediction = sim.integration_parameters.prediction_distance();
        let ccd = rapier3d_f64::dynamics::RigidBodyCcd::default();
        self.robot_physics.links.values().any(|&handle| {
            let body = &sim.bodies[handle];
            ccd.max_point_velocity(body.vels(), body.mass_properties().max_extent()) * horizon
                > prediction
        }) || self.robot_physics.rubber_bands.values().any(|band| {
            // A moving span can cross a gap even when both anchors are still.
            sim.soft_bodies
                .get(band.handle())
                .expect("installed band")
                .particle_velocities()
                .any(|v| v.length_squared() * horizon * horizon > prediction * prediction)
        })
    }

    fn solve_contacts(&mut self) {
        let dt = std::mem::take(&mut self.engine.pending_dt_s);
        self.robot_physics
            .step_rubber_bands(&mut self.engine.sim.soft_bodies);
        let bodies = &mut self.engine.sim.bodies;
        for cable in self.robot_physics.cables.values_mut() {
            cable.update_tension(bodies, dt);
            for (handle, force, torque) in cable.loads() {
                let body = &mut bodies[handle];
                self.robot_physics.saved_loads.push((
                    handle,
                    body.user_force(),
                    body.user_torque(),
                ));
                body.add_force(force, true);
                body.add_torque(torque, true);
            }
        }
        self.engine.step(
            dt,
            &self.robot_physics,
            self.field_impl.components(),
            self.robot.physics.fidelity.wheel_slip,
        );
        // Rapier user loads persist. Unwind in reverse when lines share a link
        // so we restore unrelated loads exactly, without accumulating roundoff.
        for (handle, force, torque) in self.robot_physics.saved_loads.drain(..).rev() {
            let body = &mut self.engine.sim.bodies[handle];
            body.reset_forces(false);
            body.reset_torques(false);
            body.add_force(force, false);
            body.add_torque(torque, false);
        }
        self.robot_physics.capture(&self.engine.sim);
        self.step_contact_surfaces(dt);
        self.solve_chain_contacts(dt);
        for cable in self.robot_physics.cables.values_mut() {
            cable.solve_contacts(&mut self.engine.sim, dt);
        }
        self.robot_physics.project(&mut self.engine.sim);
        self.engine.contacts_initialized = true;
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
