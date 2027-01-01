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
mod electrical {
    use super::{MotorGearset, MotorState, cartridge::Curve};
    use crate::engineering::{exp_motor as exp, v5_motor as v5};

    impl MotorGearset {
        pub fn nominal_emf_v_per_rpm(self) -> f64 {
            let rpm = match self.model().curve {
                Curve::Exp => exp::FREE_RPM,
                Curve::V5 => {
                    let red_zero_current_rpm = v5::STALL_A / v5::RED_CURRENT_SLOPE_A_PER_RPM;
                    red_zero_current_rpm * (self.max_rpm() / Self::Red.max_rpm())
                }
            };
            self.nominal_voltage_v() / rpm
        }

        pub fn armature_resistance_ohm(self) -> f64 {
            self.model().resistance_ohm
        }

        pub fn no_load_current_a(self) -> f64 {
            self.model().free_current_a
        }
    }

    impl MotorState {
        fn no_load_current_a(&self) -> f64 {
            self.gearset.no_load_current_a()
        }

        fn electrical_free_speed_rpm(&self) -> f64 {
            let rpm = self.gearset.nominal_voltage_v() / self.gearset.nominal_emf_v_per_rpm();
            (rpm * self.profile.speed_scale).max(1.)
        }

        pub(super) fn back_emf_volts_per_rpm(&self) -> f64 {
            self.gearset.nominal_voltage_v() / self.electrical_free_speed_rpm()
        }

        pub(super) fn armature_resistance_ohm(&self) -> f64 {
            self.gearset.armature_resistance_ohm()
        }

        pub(super) fn circuit_resistance_ohm(&self) -> f64 {
            self.armature_resistance_ohm() + self.profile.path_resistance_ohm()
        }

        pub(super) fn torque_per_amp(&self) -> f64 {
            self.stall_torque_nm()
                / (self.gearset.stall_current_limit_a() - self.no_load_current_a())
        }

        /// Coulomb limit for the mechanical solver, even with the bridge open.
        pub fn friction_torque_nm(&self) -> f64 {
            self.profile
                .friction_current_a
                .unwrap_or_else(|| self.no_load_current_a())
                * self.torque_per_amp()
        }

        // Only EXP has a measured, speed-dependent motoring cap. Braking is independent.
        pub(super) fn motoring_limit_a(&self, rpm: f64) -> Option<f64> {
            match self.gearset.model().curve {
                Curve::V5 => None,
                Curve::Exp => {
                    let fraction = (rpm.abs() / (exp::KNEE_RPM * self.profile.speed_scale)).min(1.);
                    let torque = exp::STALL_NM + fraction * (exp::KNEE_NM - exp::STALL_NM);
                    Some(torque / exp::STALL_TORQUE_NM * self.gearset.stall_current_limit_a())
                }
            }
        }
    }
}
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
    pub(super) brain_limit_a: f64,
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
    vel_integral: f64,
    velocity_setpoint_rpm: f64,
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
            brain_limit_a: gearset.stall_current_limit_a(),
            effective_current_limit_a: gearset.stall_current_limit_a(),
            current_limit_ma: (gearset.stall_current_limit_a() * 1000.0) as i32,
            position_rev: 0.0,
            shaft_position_rev: 0.0,
            velocity_rpm: 0.0,
            applied_voltage_v: 0.0,
            current_a: 0.0,
            torque_nm: 0.0,
            temperature_c: MOTOR_AMBIENT_TEMP_C,
            profile: MotorProfile::default(),
            vel_integral: 0.0,
            velocity_setpoint_rpm: 0.0,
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
        self.gearset.max_rpm() * self.profile.speed_scale
    }

    pub fn stall_torque_nm(&self) -> f64 {
        self.gearset.stall_torque_nm() * self.profile.torque_scale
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

    // Physical CAD mounting polarity (`mounted_reversed`, from Hub override) XOR
    // V5 SDK firmware direction (`reverse`, from `Motor::new(..., Direction::Reverse)`).
    fn direction(&self) -> f64 {
        Self::shaft_direction(self.reverse, self.mounted_reversed)
    }

    /// Convert between SDK encoder coordinates and the CAD joint axis.
    pub fn shaft_direction(reverse: bool, mounted_reversed: bool) -> f64 {
        if reverse ^ mounted_reversed {
            -1.0
        } else {
            1.0
        }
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
}

mod thermal {
    //! Approximate heating and cooling with discrete V5 current limits.
    use super::*;
    use crate::engineering::motor;

    impl MotorState {
        /// Reset motor temperature back to ambient.
        pub fn cool_down(&mut self) {
            self.temperature_c = MOTOR_AMBIENT_TEMP_C;
        }

        /// VEXos Smart Motor thermal protection level (`0` = nominal, `1` = 55°C / 50%,
        /// `2` = 60°C / 25%, `3` = 65°C / 12.5%, `4` = 70°C+ / 0% thermal shutdown).
        pub fn thermal_level(&self) -> u8 {
            motor::THERMAL_THRESHOLDS_C
                .iter()
                .rposition(|&threshold| self.temperature_c >= threshold)
                .map_or(0, |index| index as u8 + 1)
        }

        /// VEXos stepped current-limit multiplier for the current motor temperature.
        pub fn thermal_current_scale(&self) -> f64 {
            motor::THERMAL_CURRENT_SCALES[usize::from(self.thermal_level())]
        }

        pub fn is_thermally_throttled(&self) -> bool {
            self.thermal_level() >= 1
        }

        pub fn is_thermally_shutdown(&self) -> bool {
            self.thermal_level() >= 4
        }

        /// Integrate motor copper Joule heating and passive convective cooling.
        /// Runs on every physics step (including Off/Disabled/Brake/Hold) so motors cool
        /// when idle and heat up when stalling or holding a heavy load.
        pub(super) fn step_thermal(&mut self, dt: f64, thermal_enabled: bool) {
            if !thermal_enabled {
                self.temperature_c = MOTOR_AMBIENT_TEMP_C;
                return;
            }
            if !dt.is_finite() || dt <= 0.0 {
                return;
            }
            let r_arm = self.armature_resistance_ohm();
            // Approximate stator/H-bridge thermal RC network for VEX V5 11W & 5.5W EXP enclosures:
            // ~70-85s continuous 2.5A stall from 25°C to Level 1 (55°C), ~3 min passive cooling tau.
            let [c_th_j_per_c, r_th_c_per_w, heat_fraction] = self.gearset.model().thermal;
            let c_th_j_per_c = self.profile.heat_capacity_j_per_c.unwrap_or(c_th_j_per_c);
            let r_th_c_per_w = self
                .profile
                .thermal_resistance_c_per_w
                .unwrap_or(r_th_c_per_w);
            let p_heat_w = self.current_a * self.current_a * r_arm * heat_fraction;
            let equilibrium = MOTOR_AMBIENT_TEMP_C + p_heat_w * r_th_c_per_w;
            // Bound the Euler step at thermal equilibrium even for a small measured heat capacity.
            let fraction = (dt / (c_th_j_per_c * r_th_c_per_w)).min(1.0);
            self.temperature_c = (self.temperature_c
                + fraction * (equilibrium - self.temperature_c))
                .min(MOTOR_MAX_TEMP_C);
        }

        pub fn over_temp_flag(&self) -> bool {
            self.is_thermally_throttled()
        }

        pub fn current_limit_flag(&self) -> bool {
            let effective_limit = self.effective_current_limit_a;
            self.is_thermally_shutdown()
                || (self.current_a > 0.0
                    && effective_limit > 0.0
                    && self.current_a >= effective_limit * motor::CURRENT_FLAG_THRESHOLD)
        }
    }
}

pub mod encoder {
    //! The cartridge encoder counts shaft turns, including any travel lost to gear play.
    //! Firmware offsets and direction are applied when reading a report.
    use super::MotorState;
    use crate::{
        SimRng,
        components::{
            sensors::state::SensorSnapshot,
            smart_port::{Link, Report, SmartPort},
        },
    };

    #[derive(Default, Clone, Copy, Debug)]
    pub struct EncoderSample {
        pub timestamp_ms: u32,
        shaft_rev: f64,
        shaft_rpm: f64,
    }

    impl MotorState {
        pub fn encoder_position(&self, sample: EncoderSample) -> f64 {
            let offset = self.position_rev - self.direction() * self.shaft_position_rev;
            let ticks = self.ticks_per_rev();
            ((sample.shaft_rev * self.direction() + offset) * ticks).round() / ticks
        }
        pub fn encoder_rpm(&self, sample: EncoderSample) -> f64 {
            sample.shaft_rpm * self.direction()
        }
    }

    pub struct Encoder {
        port: u8,
        link: Link,
        last: EncoderSample,
    }
    impl Encoder {
        pub fn new(port: u8, bus: SmartPort, rng: SimRng) -> Self {
            Self {
                port,
                link: bus.connect(rng),
                last: EncoderSample::default(),
            }
        }
        pub fn step(&mut self, now: u32, motor: &MotorState, out: &mut SensorSnapshot) {
            let elapsed = now.saturating_sub(self.last.timestamp_ms);
            if elapsed >= 10 {
                let ticks = motor.ticks_per_rev();
                let shaft_rev = (motor.shaft_position_rev * ticks).round() / ticks;
                self.last = EncoderSample {
                    timestamp_ms: now,
                    shaft_rev,
                    shaft_rpm: (shaft_rev - self.last.shaft_rev) * 60_000. / f64::from(elapsed),
                };
                self.link.send(now, Report::Motor(self.last));
            }
            self.link.deliver(now, self.port, out);
        }
    }
}
mod profile;
pub use profile::MotorProfile;
