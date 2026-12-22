//! Installed devices and the power connections between them.
pub mod electrical;
pub mod mechanical;
mod profile;
pub mod sensors;
pub use electrical::{battery::BatteryComponent, brain::BrainComponent, smart_port};
pub(crate) use mechanical::{chassis, contact};
pub use mechanical::{gear, spring, wheel};
pub use profile::ComponentProfiles;
pub use sensors::{distance, imu, rotation};

impl crate::PhysicsWorld {
    pub(crate) fn step_power(&mut self, dt: f64) {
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
        self.battery_v = self.battery.terminal_v;
        self.battery_current_a = self.battery.current_a;
    }
}
