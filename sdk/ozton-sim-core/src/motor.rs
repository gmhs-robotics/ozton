//! High-fidelity VEX V5 (11W) and EXP (5.5W) Smart Motor electrical, thermal,
//! and internal firmware PID model.

use serde::{Deserialize, Serialize};

const V5_PID_PERIOD_S: f64 = 0.010; // V5 Smart Motor internal 100 Hz control loop
const TAU_ELEC_S: f64 = 0.012; // Armature + H-bridge current/voltage lag (s)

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
    pub brake_mode: MotorBrakeMode,
    pub mode: MotorControlMode,
    pub target_voltage_mv: i32,
    pub target_velocity_rpm: i32,
    pub target_position_rev: f64,
    pub hold_position_rev: f64,
    pub voltage_limit_mv: i32,
    pub current_limit_ma: i32,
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
            brake_mode: MotorBrakeMode::Coast,
            mode: MotorControlMode::Off,
            target_voltage_mv: 0,
            target_velocity_rpm: 0,
            target_position_rev: 0.0,
            hold_position_rev: 0.0,
            voltage_limit_mv: (gearset.nominal_voltage_v() * 1000.0) as i32,
            current_limit_ma: (gearset.rated_current_a() * 1000.0) as i32,
            position_rev: 0.0,
            shaft_position_rev: 0.0,
            velocity_rpm: 0.0,
            applied_voltage_v: 0.0,
            current_a: 0.0,
            torque_nm: 0.0,
            temperature_c: 26.0,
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

    /// Tare the software-visible encoder position without disturbing the physical shaft.
    pub fn set_position_rev(&mut self, rev: f64) {
        self.position_rev = rev;
        self.hold_position_rev = rev;
    }

    /// Synchronize physical shaft position & speed from physics while preserving software taring.
    pub fn sync_shaft(&mut self, shaft_rev: f64, velocity_rpm: f64) {
        self.position_rev += shaft_rev - self.shaft_position_rev;
        self.shaft_position_rev = shaft_rev;
        self.velocity_rpm = velocity_rpm;
    }

    /// Advance physical shaft by delta revolutions (used for uncoupled or free-spinning shafts).
    pub fn advance_shaft_by(&mut self, delta_rev: f64, velocity_rpm: f64) {
        self.shaft_position_rev += delta_rev;
        self.position_rev += delta_rev;
        self.velocity_rpm = velocity_rpm;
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
        self.velocity_rpm = actual_rpm;
        let v_max = self.max_voltage_v().min(battery_v);
        let max_rpm = self.max_rpm().max(1.0);
        let tau_stall = self.stall_torque_nm();
        let thermal_scale = if self.temperature_c >= 70.0 {
            0.125
        } else if self.temperature_c >= 65.0 {
            0.25
        } else if self.temperature_c >= 60.0 {
            0.5
        } else if self.temperature_c >= 55.0 {
            0.75
        } else {
            1.0
        };
        let i_max = ((f64::from(self.current_limit_ma) * 0.001) * thermal_scale).max(0.25);

        // Zero voltage in coast mode is an open-circuit unpowered output, not a shorted motor.
        let zero_voltage_coast = self.mode == MotorControlMode::Voltage
            && self.target_voltage_mv == 0
            && self.brake_mode == MotorBrakeMode::Coast;

        if self.mode == MotorControlMode::Off
            || (self.mode == MotorControlMode::Velocity && self.target_velocity_rpm == 0)
            || zero_voltage_coast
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
            return brake_tau;
        }

        // Update internal V5 Smart Motor 10 ms (100 Hz) control loop.
        self.pid_accum_s += dt;
        if self.pid_accum_s >= V5_PID_PERIOD_S {
            let pid_dt = self.pid_accum_s;
            self.pid_accum_s = 0.0;
            self.latched_v_cmd = match self.mode {
                MotorControlMode::Velocity => {
                    let target = f64::from(self.target_velocity_rpm).clamp(-max_rpm, max_rpm);
                    let err = target - actual_rpm;
                    if self.vel_integral * err < 0.0 {
                        self.vel_integral *= 0.6;
                    }
                    let ki = v_max / (max_rpm * 0.25);
                    let i_lim = v_max * 0.35;
                    self.vel_integral =
                        (self.vel_integral + err * pid_dt * ki).clamp(-i_lim, i_lim);
                    let ff = (target / max_rpm) * v_max;
                    let kp = v_max / (max_rpm * 0.14);
                    (ff + kp * err + self.vel_integral).clamp(-v_max, v_max)
                }
                MotorControlMode::Position | MotorControlMode::Profile => {
                    let err_rev = self.target_position_rev - self.position_rev;
                    let vel_cap = f64::from(self.target_velocity_rpm.abs()).clamp(10.0, max_rpm);
                    let target = (err_rev * 420.0).clamp(-vel_cap, vel_cap);
                    let err = target - actual_rpm;
                    ((target / max_rpm) * v_max + (v_max / (max_rpm * 0.18)) * err)
                        .clamp(-v_max, v_max)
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
        let i_unconstrained_stall = i_rated_limit * 1.40;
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
        self.temperature_c = (self.temperature_c
            + (current * current * 0.008 - (self.temperature_c - 26.0) * 0.004) * dt)
            .clamp(24.0, 75.0);
        torque
    }

    fn braking_torque(&mut self, actual_rpm: f64, max_rpm: f64, tau_stall: f64, v_max: f64) -> f64 {
        self.applied_voltage_v = 0.0;
        match self.brake_mode {
            MotorBrakeMode::Coast => {
                self.current_a = 0.0;
                let t = -actual_rpm.signum() * 0.015 * tau_stall * (actual_rpm.abs() / 15.0).min(1.0);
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
                let t = (err_rev * 45.0 * tau_stall - (actual_rpm / max_rpm) * 3.0 * tau_stall)
                    .clamp(-tau_stall, tau_stall);
                self.applied_voltage_v = (t / tau_stall) * v_max * 0.5;
                self.current_a =
                    (t.abs() / tau_stall) * if self.gearset.is_exp() { 1.1 } else { 2.0 };
                self.torque_nm = t;
                t
            }
        }
    }

    pub fn over_temp_flag(&self) -> bool {
        self.temperature_c >= 55.0
    }

    pub fn current_limit_flag(&self) -> bool {
        self.current_a >= (f64::from(self.current_limit_ma) * 0.001) * 0.98
    }
}
