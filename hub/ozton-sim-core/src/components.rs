//! First-class simulated hardware component abstractions (`BrainComponent`, `BatteryComponent`,
//! plus Smart Port sensor bus load accounting).
//!
//! Electrical & physical causality across robot components:
//! `BatteryComponent` (4S LiFePO4 pack) -> `BrainComponent` (Cortex bus & LCD)
//! -> `MotorState` (11W/5.5W joint torque) & `SensorKind` (IMU / Rotation / Distance / Radio)
//! -> total current draw feeds back into `BatteryComponent` voltage sag, heating, and brownout.

use core::ops::{Deref, DerefMut};

use crate::{
    battery::{BatteryModelSpec, BatteryState},
    spec::{BatteryDeviceSpec, BrainDeviceSpec, BrainScreenSpec, SensorSpec},
    vex_specs::{
        VEX_BATTERY_MASS_KG, VEX_BRAIN_IDLE_DRAW_A, VEX_BRAIN_MASS_KG, sensor_bus_current_a,
    },
};

/// VEX V5 Battery component wrapping realistic 4S LiFePO4 electrochemistry and real pack mass.
#[derive(Clone, Copy, Debug)]
pub struct BatteryComponent {
    pub is_mock: bool,
    pub mass_kg: f64,
    pub state: BatteryState,
}

impl BatteryComponent {
    pub fn from_spec(spec: Option<&BatteryDeviceSpec>) -> Self {
        let (is_mock, model) = match spec {
            Some(BatteryDeviceSpec::Cad { model, .. }) => (false, *model),
            Some(BatteryDeviceSpec::Mock { model }) => (true, *model),
            None => (true, BatteryModelSpec::default()),
        };
        Self {
            is_mock,
            mass_kg: VEX_BATTERY_MASS_KG,
            state: BatteryState::new(model),
        }
    }
}

impl Deref for BatteryComponent {
    type Target = BatteryState;

    fn deref(&self) -> &Self::Target {
        &self.state
    }
}

impl DerefMut for BatteryComponent {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.state
    }
}

/// VEX V5 Brain / Cortex component owning bus power state, idle draw, LCD display geometry,
/// and physical mass metadata.
#[derive(Clone, Debug)]
pub struct BrainComponent {
    pub is_mock: bool,
    pub mass_kg: f64,
    pub idle_draw_a: f64,
    pub is_powered: bool,
    pub bus_voltage_v: f64,
    pub screen: Option<BrainScreenSpec>,
}

impl BrainComponent {
    pub fn from_spec(spec: Option<&BrainDeviceSpec>, battery: &BatteryComponent) -> Self {
        let (is_mock, screen) = match spec {
            Some(BrainDeviceSpec::Cad { screen, .. }) => (false, screen.clone()),
            Some(BrainDeviceSpec::Mock { screen }) => (true, screen.clone()),
            None => (true, None),
        };
        let mut brain = Self {
            is_mock,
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
        sensors
            .iter()
            .map(|s| sensor_bus_current_a(&s.kind))
            .sum()
    }
}
