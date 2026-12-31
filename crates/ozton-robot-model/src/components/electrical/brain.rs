use super::{battery::BatteryComponent, motor::MotorState};
use crate::{
    BrainDeviceSpec, BrainScreenSpec, SensorSpec,
    engineering::{brain, motor},
    vex_specs::{VEX_BRAIN_IDLE_DRAW_A, VEX_BRAIN_MASS_KG, sensor_bus_current_a},
};
/// VEX V5 Brain / Cortex component owning bus power state, idle draw, LCD display geometry,
/// and physical mass metadata.
#[derive(Clone, Debug)]
pub struct BrainComponent {
    pub mass_kg: f64,
    pub idle_draw_a: f64,
    high_current_s: f64,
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
            high_current_s: 0.,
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

    /// VEXos counts plugged-in motors, including idle ports. The pack sees PWM
    /// supply current, which can be much lower than total winding current.
    pub fn limit_motors(
        &mut self,
        motors: &mut [MotorState],
        connected: usize,
        pack_a: f64,
        dt: f64,
    ) {
        // Count continuous overdraw. No measured VEXos debounce or recovery curve is available.
        self.high_current_s = if pack_a >= brain::HIGH_CURRENT_A {
            self.high_current_s + dt
        } else {
            0.
        };
        let throttled = self.high_current_s >= brain::HIGH_CURRENT_S;
        let limit = if connected <= 8 {
            if throttled {
                brain::THROTTLED_CAP_A
            } else {
                motor::STALL_CURRENT_LIMIT_A
            }
        } else {
            // The published table ends at 20. Use its last entry for a full 21-port Brain.
            let table = brain::MOTOR_CAPS_A;
            let nominal = table[(connected - 9).min(table.len() - 1)];
            if throttled {
                nominal - brain::THROTTLE_REDUCTION_A
            } else {
                nominal
            }
        };
        for motor in motors {
            motor.brain_limit_a = limit;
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

#[test]
fn connected_motor_caps_and_sustained_pack_draw_leave_sdk_request_intact() {
    use super::motor::{MotorControlMode, MotorGearset};
    let battery = BatteryComponent::from_spec(None);
    let mut brain = BrainComponent::from_spec(None, &battery);
    let mut motors = [MotorState::new(MotorGearset::Green)];
    for (count, nominal) in [
        (8, 2.5),
        (9, 2.39),
        (10, 2.29),
        (12, 2.12),
        (14, 1.98),
        (20, 1.65),
    ] {
        brain.limit_motors(&mut motors, count, 16., 1.9);
        assert_eq!(motors[0].brain_limit_a, nominal);
        brain.limit_motors(&mut motors, count, 16., 0.2);
        assert_eq!(
            motors[0].brain_limit_a,
            if count <= 8 { 2. } else { nominal - 0.2 }
        );
        brain.limit_motors(&mut motors, count, 15.99, 0.001);
        assert_eq!(motors[0].brain_limit_a, nominal);
    }
    let motor = &mut motors[0];
    assert_eq!(motor.current_limit_ma, 2500);
    motor.mode = MotorControlMode::Voltage;
    motor.target_voltage_mv = 12000;
    for limit in [2500, 900] {
        motor.current_limit_ma = limit;
        motor.compute_loaded_torque_with_fidelity(0., 12., 0.02, 0.1, false, true);
        assert!((motor.current_a - (limit as f64 / 1000.).min(1.65)).abs() < 1e-8);
    }
}
