use super::battery::BatteryComponent;
use crate::{
    BrainDeviceSpec, BrainScreenSpec, SensorSpec,
    vex_specs::{VEX_BRAIN_IDLE_DRAW_A, VEX_BRAIN_MASS_KG, sensor_bus_current_a},
};
/// VEX V5 Brain / Cortex component owning bus power state, idle draw, LCD display geometry,
/// and physical mass metadata.
#[derive(Clone, Debug)]
pub struct BrainComponent {
    pub mass_kg: f64,
    pub idle_draw_a: f64,
    pub is_powered: bool,
    pub bus_voltage_v: f64,
    pub screen: Option<BrainScreenSpec>,
}

impl BrainComponent {
    pub fn from_spec(spec: Option<&BrainDeviceSpec>, battery: &BatteryComponent) -> Self {
        let screen = spec.and_then(BrainDeviceSpec::screen).cloned();
        let mut brain = Self {
            mass_kg: VEX_BRAIN_MASS_KG,
            idle_draw_a: VEX_BRAIN_IDLE_DRAW_A,
            is_powered: false,
            bus_voltage_v: 0.0,
            screen,
        };
        brain.sync_power(battery);
        brain
    }

    /// Propagate battery bus state into the Brain / Smart Port power rail.
    pub fn sync_power(&mut self, battery: &BatteryComponent) {
        if battery.is_dead || battery.terminal_v <= 0.0 {
            self.is_powered = false;
            self.bus_voltage_v = 0.0;
        } else {
            self.is_powered = true;
            self.bus_voltage_v = battery.terminal_v;
        }
    }

    /// Total Smart Port sensor current draw when the Brain bus is powered.
    pub fn sensor_bus_draw_a(&self, sensors: &[SensorSpec]) -> f64 {
        if !self.is_powered {
            return 0.0;
        }
        sensors.iter().map(|s| sensor_bus_current_a(&s.kind)).sum()
    }
}
