//! High-fidelity VEX V5 (11W) and EXP (5.5W) Smart Motor electrical, thermal,
//! and internal firmware PID model.

use serde::{Deserialize, Serialize};

const V5_PID_PERIOD_S: f64 = 0.010; // V5 Smart Motor internal 100 Hz control loop
const STALL_CURRENT_RATIO: f64 = 1.40;
const TAU_ELEC_S: f64 = 0.012; // Armature + H-bridge current/voltage lag (s)
pub const MOTOR_AMBIENT_TEMP_C: f64 = 25.0;
const MOTOR_MAX_TEMP_C: f64 = 80.0;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MotorGearset {
    /// Red 36:1 cartridge (100 RPM, 2.1 N*m stall, 1800 ticks/rev).
    Red,
    /// Green 18:1 cartridge (200 RPM, 1.05 N*m stall, 900 ticks/rev).
    #[default]
    Green,
    /// Blue 6:1 cartridge (600 RPM, 0.35 N*m stall, 300 ticks/rev).
    Blue,
    /// EXP 5.5W motor (200 RPM, 0.525 N*m stall, 900 ticks/rev, 8V nominal, 1.2A limit).
    Exp,
}

impl MotorGearset {
    pub fn from_robot_kind(kind: ozton_robot::MotorKind) -> Self {
        match kind {
            ozton_robot::MotorKind::Red => Self::Red,
            ozton_robot::MotorKind::Green => Self::Green,
            ozton_robot::MotorKind::Blue => Self::Blue,
            ozton_robot::MotorKind::Exp => Self::Exp,
        }
    }

    pub const fn is_exp(self) -> bool {
        matches!(self, Self::Exp)
    }

    pub const fn max_rpm(self) -> f64 {
        match self {
            Self::Red => 100.0,
            Self::Green | Self::Exp => 200.0,
            Self::Blue => 600.0,
        }
    }

    pub const fn stall_torque_nm(self) -> f64 {
        match self {
            Self::Red => 2.1,
            Self::Green => 1.05,
            Self::Blue => 0.35,
            Self::Exp => 0.525,
        }
    }

    pub const fn nominal_voltage_v(self) -> f64 {
        match self {
            Self::Exp => 8.0,
            Self::Red | Self::Green | Self::Blue => 12.0,
        }
    }

    pub const fn rated_current_a(self) -> f64 {
        match self {
            Self::Exp => 1.2,
            Self::Red | Self::Green | Self::Blue => 2.5,
        }
    }

    pub const fn max_power_w(self) -> f64 {
        match self {
            Self::Exp => 5.5,
            Self::Red | Self::Green | Self::Blue => 11.0,
        }
    }

    pub const fn ticks_per_rev(self) -> f64 {
        match self {
            Self::Red => 1800.0,
            Self::Green | Self::Exp => 900.0,
            Self::Blue => 300.0,
        }
    }
}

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
    pub(crate) mounted_reversed: bool,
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
    pub torque_scale: f64,
    pub speed_scale: f64,
    vel_integral: f64,
    pid_accum_s: f64,
    latched_v_cmd: f64,
    filtered_current_a: f64,
}

impl MotorState {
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

    /// Compute motor output shaft torque (N*m) given current motor shaft speed (`actual_rpm`)
    /// and battery bus voltage (`battery_v`).
    pub fn compute_torque(&mut self, actual_rpm: f64, battery_v: f64, dt: f64) -> f64 {
        self.compute_loaded_torque_with_fidelity(actual_rpm, battery_v, dt, TAU_ELEC_S, true, true)
    }

    pub(crate) fn back_emf_damping(&self) -> f64 {
        STALL_CURRENT_RATIO * self.stall_torque_nm() * 60.0
            / (core::f64::consts::TAU * self.max_rpm().max(1.0))
    }

    pub(crate) fn compute_loaded_torque_with_fidelity(
        &mut self,
        actual_rpm: f64,
        battery_v: f64,
        dt: f64,
        load_time_s: f64,
        thermal_enabled: bool,
        current_limit_enabled: bool,
    ) -> f64 {
        let direction = self.direction();
        let actual_rpm = actual_rpm * direction;
        self.velocity_rpm = actual_rpm;
        if !thermal_enabled {
            self.temperature_c = MOTOR_AMBIENT_TEMP_C;
        }
        // Dead / browned-out battery removes drive bus power completely, while motors still cool.
        if !battery_v.is_finite() || battery_v <= 0.1 {
            self.vel_integral = 0.0;
            self.latched_v_cmd = 0.0;
            self.applied_voltage_v = 0.0;
            self.current_a = 0.0;
            self.filtered_current_a = 0.0;
            self.torque_nm = 0.0;
            self.step_thermal(dt, thermal_enabled);
            return 0.0;
        }
        let v_max = self.max_voltage_v().min(battery_v);
        let max_rpm = self.max_rpm().max(1.0);
        let tau_stall = self.stall_torque_nm();
        let thermal_scale = if thermal_enabled {
            self.thermal_current_scale()
        } else {
            1.0
        };
        // Level 4 (>= 70°C): VEXos thermal shutdown cuts motor current to 0 until cooled.
        if thermal_enabled && thermal_scale <= 0.0 {
            self.vel_integral = 0.0;
            self.latched_v_cmd = 0.0;
            self.applied_voltage_v = 0.0;
            self.current_a = 0.0;
            self.filtered_current_a = 0.0;
            self.torque_nm = 0.0;
            self.step_thermal(dt, true);
            return 0.0;
        }
        let rated_limit_a = if current_limit_enabled {
            (f64::from(self.current_limit_ma) * 0.001).clamp(0.0, self.gearset.rated_current_a())
        } else if thermal_scale < 1.0 {
            self.gearset.rated_current_a()
        } else {
            f64::INFINITY
        };
        let i_max = rated_limit_a * thermal_scale;
        self.effective_current_limit_a = i_max;

        // Zero voltage in coast mode is an open-circuit unpowered output, not a shorted motor.
        let zero_voltage = self.mode == MotorControlMode::Voltage && self.target_voltage_mv == 0;

        if self.mode == MotorControlMode::Off
            || (self.mode == MotorControlMode::Velocity && self.target_velocity_rpm == 0)
            || zero_voltage
        {
            self.vel_integral = 0.0;
            self.latched_v_cmd = 0.0;
            self.pid_accum_s = V5_PID_PERIOD_S;
            let brake_tau = self.braking_torque(actual_rpm, max_rpm, tau_stall, v_max);
            if self.brake_mode == MotorBrakeMode::Coast {
                self.filtered_current_a = 0.0;
            } else {
                self.filtered_current_a *= (1.0 - (dt / TAU_ELEC_S).min(1.0)).max(0.0);
            }
            if self.current_a > i_max {
                let scale = if self.current_a > 1e-9 {
                    i_max / self.current_a
                } else {
                    0.0
                };
                self.torque_nm = brake_tau * scale;
                self.applied_voltage_v *= scale;
                self.current_a = i_max;
            }
            self.step_thermal(dt, thermal_enabled);
            return self.torque_nm * direction;
        }

        // Update internal V5 Smart Motor 10 ms (100 Hz) control loop.
        self.pid_accum_s += dt;
        if self.pid_accum_s >= V5_PID_PERIOD_S {
            self.pid_accum_s %= V5_PID_PERIOD_S;
            self.latched_v_cmd = match self.mode {
                MotorControlMode::Velocity
                | MotorControlMode::Position
                | MotorControlMode::Profile => {
                    let target = if self.mode == MotorControlMode::Velocity {
                        f64::from(self.target_velocity_rpm).clamp(-max_rpm, max_rpm)
                    } else {
                        let cap = if self.mode == MotorControlMode::Profile {
                            f64::from(self.target_velocity_rpm).abs().min(max_rpm)
                        } else {
                            max_rpm
                        };
                        ((self.target_position_rev - self.position_rev) * 420.0).clamp(-cap, cap)
                    };
                    // Back-EMF feed-forward with a PI zero at the dominant pole.
                    // Allow for current lag and half a sample of command delay.
                    let response_s = if load_time_s > TAU_ELEC_S {
                        2.0 * TAU_ELEC_S + V5_PID_PERIOD_S
                    } else {
                        10.0 * V5_PID_PERIOD_S
                    };
                    let volts_per_rpm = self.gearset.nominal_voltage_v() / max_rpm;
                    let correction = (target - actual_rpm) * volts_per_rpm / response_s;
                    let voltage =
                        target * volts_per_rpm + correction * load_time_s + self.vel_integral;
                    // Avoid winding up against a stop or a saturated supply.
                    if voltage.abs() < v_max || voltage * correction < 0.0 {
                        self.vel_integral =
                            (self.vel_integral + correction * V5_PID_PERIOD_S).clamp(-v_max, v_max);
                    }
                    voltage.clamp(-v_max, v_max)
                }
                MotorControlMode::Voltage => {
                    self.vel_integral = 0.0;
                    (f64::from(self.target_voltage_mv) * 0.001).clamp(-v_max, v_max)
                }
                MotorControlMode::Off => 0.0,
            };
        }

        let mut v_cmd = self.latched_v_cmd.clamp(-v_max, v_max);
        let v_nominal = self.gearset.nominal_voltage_v();
        let back_emf = (actual_rpm / max_rpm) * v_nominal;
        let i_rated_limit = self.gearset.rated_current_a();
        let i_unconstrained_stall = i_rated_limit * STALL_CURRENT_RATIO;
        let r_arm = v_nominal / i_unconstrained_stall;
        let mut target_current = (v_cmd - back_emf) / r_arm;
        if target_current.abs() > i_max {
            target_current = target_current.signum() * i_max;
            v_cmd = (back_emf + target_current * r_arm).clamp(-v_max, v_max);
        }

        let alpha = (dt / TAU_ELEC_S).min(1.0);
        self.filtered_current_a += (target_current - self.filtered_current_a) * alpha;
        let current = self.filtered_current_a.clamp(-i_max, i_max);

        let mut torque = (current / i_rated_limit) * tau_stall;
        let omega = actual_rpm * core::f64::consts::TAU / 60.0;
        let max_power_w = self.gearset.max_power_w() * self.torque_scale * self.speed_scale;
        if omega.abs() > 0.5 && torque * omega > max_power_w {
            torque = max_power_w / omega;
        }

        self.applied_voltage_v = v_cmd;
        self.current_a = current.abs();
        self.torque_nm = torque;
        self.step_thermal(dt, thermal_enabled);
        torque * direction
    }

    fn braking_torque(&mut self, actual_rpm: f64, max_rpm: f64, tau_stall: f64, v_max: f64) -> f64 {
        self.applied_voltage_v = 0.0;
        match self.brake_mode {
            MotorBrakeMode::Coast => {
                self.current_a = 0.0;
                let t =
                    -actual_rpm.signum() * 0.015 * tau_stall * (actual_rpm.abs() / 15.0).min(1.0);
                self.torque_nm = t;
                t
            }
            MotorBrakeMode::Brake => {
                let frac = (actual_rpm / (max_rpm * 0.25)).clamp(-1.0, 1.0);
                let t = -frac * tau_stall * 0.85;
                self.current_a = frac.abs() * if self.gearset.is_exp() { 1.0 } else { 1.8 };
                self.torque_nm = t;
                t
            }
            MotorBrakeMode::Hold => {
                let err_rev = self.hold_position_rev - self.position_rev;
                let demand = (err_rev * 45.0 - (actual_rpm / max_rpm) * 3.0).clamp(-1.0, 1.0);
                let t = demand * tau_stall;
                self.applied_voltage_v = demand * v_max * 0.5;
                self.current_a = demand.abs() * if self.gearset.is_exp() { 1.1 } else { 2.0 };
                self.torque_nm = t;
                t
            }
        }
    }
}

#[cfg(test)]
mod tests;
mod thermal;
