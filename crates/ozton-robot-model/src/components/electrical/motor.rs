//! High-fidelity VEX V5 (11W) and EXP (5.5W) Smart Motor electrical, thermal,
//! and internal firmware PID model.

use serde::{Deserialize, Serialize};

use crate::engineering::motor;

const V5_PID_PERIOD_S: f64 = motor::PID_PERIOD_S;
const TAU_ELEC_S: f64 = motor::ELECTRICAL_LAG_S;
pub const MOTOR_AMBIENT_TEMP_C: f64 = motor::MOTOR_AMBIENT_TEMP_C;
const MOTOR_MAX_TEMP_C: f64 = motor::MOTOR_MAX_TEMP_C;

mod cartridge;
mod drive;
mod electrical;
pub use cartridge::MotorGearset;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MotorBrakeMode {
    #[default]
    Coast,
    Brake,
    Hold,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MotorControlMode {
    #[default]
    Off,
    Voltage,
    Velocity,
    Position,
    Profile,
}

#[derive(Clone, Debug)]
pub struct MotorState {
    pub gearset: MotorGearset,
    pub reverse: bool,
    mounted_reversed: bool,
    pub brake_mode: MotorBrakeMode,
    pub mode: MotorControlMode,
    pub target_voltage_mv: i32,
    pub target_velocity_rpm: i32,
    pub target_position_rev: f64,
    pub hold_position_rev: f64,
    pub voltage_limit_mv: i32,
    pub current_limit_ma: i32,
    effective_current_limit_a: f64,
    /// Software-readable encoder position (tareable independently of physical shaft).
    pub position_rev: f64,
    /// Underlying physical shaft position in revolutions (continuous).
    shaft_position_rev: f64,
    pub velocity_rpm: f64,
    pub applied_voltage_v: f64,
    pub current_a: f64,
    pub torque_nm: f64,
    pub temperature_c: f64,
    profile: MotorProfile,
    pub torque_scale: f64,
    pub speed_scale: f64,
    vel_integral: f64,
    pid_accum_s: f64,
    latched_v_cmd: f64,
    filtered_current_a: f64,
}

impl MotorState {
    /// Average supply draw of an ideal PWM bridge. Shorted windings dissipate
    /// kinetic energy locally. The model does not credit regenerative charging.
    pub fn set_mount_reversed(&mut self, reversed: bool) {
        self.mounted_reversed = reversed;
    }

    pub fn bus_current_a(&self, bus_v: f64) -> f64 {
        if bus_v > 0. && self.applied_voltage_v * self.torque_nm > 0. {
            self.current_a * (self.applied_voltage_v.abs() / bus_v).min(1.)
        } else {
            0.
        }
    }

    pub fn new(gearset: MotorGearset) -> Self {
        Self {
            gearset,
            reverse: false,
            mounted_reversed: false,
            brake_mode: MotorBrakeMode::Coast,
            mode: MotorControlMode::Off,
            target_voltage_mv: 0,
            target_velocity_rpm: 0,
            target_position_rev: 0.0,
            hold_position_rev: 0.0,
            voltage_limit_mv: (gearset.nominal_voltage_v() * 1000.0) as i32,
            effective_current_limit_a: gearset.rated_current_a(),
            current_limit_ma: (gearset.rated_current_a() * 1000.0) as i32,
            position_rev: 0.0,
            shaft_position_rev: 0.0,
            velocity_rpm: 0.0,
            applied_voltage_v: 0.0,
            current_a: 0.0,
            torque_nm: 0.0,
            temperature_c: MOTOR_AMBIENT_TEMP_C,
            profile: MotorProfile::default(),
            torque_scale: 1.0,
            speed_scale: 1.0,
            vel_integral: 0.0,
            pid_accum_s: V5_PID_PERIOD_S,
            latched_v_cmd: 0.0,
            filtered_current_a: 0.0,
        }
    }

    pub fn set_gearset(&mut self, gearset: MotorGearset) {
        let was_exp = self.gearset.is_exp();
        self.gearset = if was_exp { MotorGearset::Exp } else { gearset };
    }

    pub fn max_rpm(&self) -> f64 {
        self.gearset.max_rpm() * self.speed_scale
    }

    pub fn stall_torque_nm(&self) -> f64 {
        self.gearset.stall_torque_nm() * self.torque_scale
    }

    pub fn max_voltage_v(&self) -> f64 {
        let hw_max = self.gearset.nominal_voltage_v();
        let lim = (f64::from(self.voltage_limit_mv) * 0.001).clamp(0.0, hw_max);
        if lim > 0.0 { lim } else { hw_max }
    }

    pub fn ticks_per_rev(&self) -> f64 {
        self.gearset.ticks_per_rev()
    }

    /// Software encoder position quantized to the cartridge's native tick resolution
    /// (300 ticks/rev Blue, 900 Green/EXP, 1800 Red), contrasting with high-precision Rotation sensors.
    pub fn quantized_position_rev(&self) -> f64 {
        let ticks = self.ticks_per_rev().max(1.0);
        (self.position_rev * ticks).round() / ticks
    }

    /// Tare the software-visible encoder position without disturbing the physical shaft.
    pub fn set_position_rev(&mut self, rev: f64) {
        self.position_rev = rev;
        self.hold_position_rev = rev;
    }

    // Physical CAD mounting polarity (`mounted_reversed`, from Hub override) XOR
    // V5 SDK firmware direction (`reverse`, from `Motor::new(..., Direction::Reverse)`).
    fn direction(&self) -> f64 {
        if self.reverse ^ self.mounted_reversed {
            -1.0
        } else {
            1.0
        }
    }

    pub fn shaft_velocity_rpm(&self) -> f64 {
        self.velocity_rpm * self.direction()
    }

    /// Independent sensors observe the shaft, even when firmware tares the motor.
    pub fn shaft_position_rev(&self) -> f64 {
        self.shaft_position_rev
    }

    /// Synchronize physical shaft position & speed from physics while preserving software taring.
    pub fn sync_shaft(&mut self, shaft_rev: f64, velocity_rpm: f64) {
        self.position_rev += (shaft_rev - self.shaft_position_rev) * self.direction();
        self.shaft_position_rev = shaft_rev;
        self.velocity_rpm = velocity_rpm * self.direction();
    }

    /// Advance physical shaft by delta revolutions (used for uncoupled or free-spinning shafts).
    pub fn advance_shaft_by(&mut self, delta_rev: f64, velocity_rpm: f64) {
        self.sync_shaft(self.shaft_position_rev + delta_rev, velocity_rpm);
    }

    pub fn reset_motion(&mut self) {
        self.velocity_rpm = 0.0;
        self.applied_voltage_v = 0.0;
        self.current_a = 0.0;
        self.torque_nm = 0.0;
        self.vel_integral = 0.0;
        self.latched_v_cmd = 0.0;
        self.filtered_current_a = 0.0;
        self.pid_accum_s = V5_PID_PERIOD_S;
    }
}

mod thermal;

pub mod encoder;
mod profile;
pub use profile::MotorProfile;
