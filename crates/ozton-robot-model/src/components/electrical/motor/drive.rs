use super::*;

impl MotorState {
    pub fn back_emf_damping(&self) -> f64 {
        self.torque_per_amp() * self.back_emf_volts_per_rpm() * 60.0
            / (core::f64::consts::TAU * self.circuit_resistance_ohm())
    }

    /// Return electromagnetic torque in joint coordinates. The mechanical
    /// solver handles dry friction. SDK telemetry estimates cartridge output.
    pub fn compute_loaded_torque_with_fidelity(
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
            self.velocity_setpoint_rpm = 0.;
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
            self.velocity_setpoint_rpm = 0.;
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
            (f64::from(self.current_limit_ma) * 0.001).clamp(
                0.0,
                self.brain_limit_a.min(self.gearset.stall_current_limit_a()),
            )
        } else if thermal_scale < 1.0 {
            self.gearset.stall_current_limit_a()
        } else {
            f64::INFINITY
        };
        let i_max = rated_limit_a * thermal_scale;
        self.effective_current_limit_a = i_max;

        // Zero voltage in coast mode is an open-circuit unpowered output, not a shorted motor.
        let zero_voltage = self.mode == MotorControlMode::Voltage && self.target_voltage_mv == 0;
        if self.mode != MotorControlMode::Velocity || self.target_velocity_rpm == 0 {
            self.velocity_setpoint_rpm = 0.;
        }

        if self.mode == MotorControlMode::Off
            || (self.mode == MotorControlMode::Velocity && self.target_velocity_rpm == 0)
            || zero_voltage
        {
            self.vel_integral = 0.0;
            self.latched_v_cmd = 0.0;
            self.pid_accum_s = V5_PID_PERIOD_S;
            let brake_tau = self.braking_torque(actual_rpm, max_rpm, tau_stall, v_max);
            if self.mode == MotorControlMode::Off || self.brake_mode == MotorBrakeMode::Coast {
                self.filtered_current_a = 0.0;
            } else {
                self.filtered_current_a *= (-dt / TAU_ELEC_S).exp();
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
                        let request = f64::from(self.target_velocity_rpm).clamp(-max_rpm, max_rpm);
                        if let Some(response) = self.profile.velocity_response_s {
                            // Filter only the reference. The loaded shaft still responds to
                            // electrical limits, inertia and contact forces in the solver.
                            let gain = -(-V5_PID_PERIOD_S / response).exp_m1();
                            self.velocity_setpoint_rpm +=
                                gain * (request - self.velocity_setpoint_rpm);
                            self.velocity_setpoint_rpm
                        } else {
                            request
                        }
                    } else {
                        let cap = if self.mode == MotorControlMode::Profile {
                            f64::from(self.target_velocity_rpm).abs().min(max_rpm)
                        } else {
                            max_rpm
                        };
                        ((self.target_position_rev - self.position_rev) * 420.0).clamp(-cap, cap)
                    };
                    // Back-EMF feed-forward with a PI zero at the dominant pole.
                    let response_s = motor::PI_RESPONSE_S;
                    let volts_per_rpm = self.back_emf_volts_per_rpm();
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
        let back_emf = actual_rpm * self.back_emf_volts_per_rpm();
        let resistance = self.circuit_resistance_ohm();
        let mut target_current = (v_cmd - back_emf) / resistance;
        let drive_limit = if current_limit_enabled
            && target_current * actual_rpm >= 0.
            && let Some(limit) = self.motoring_limit_a(actual_rpm)
        {
            i_max.min(limit * thermal_scale)
        } else {
            i_max
        };
        if target_current.abs() > drive_limit {
            target_current = target_current.signum() * drive_limit;
            v_cmd = (back_emf + target_current * resistance).clamp(-v_max, v_max);
        }

        let alpha = -(-dt / TAU_ELEC_S).exp_m1();
        self.filtered_current_a += (target_current - self.filtered_current_a) * alpha;
        let current = self.filtered_current_a.clamp(-i_max, i_max);

        // The solver applies friction against the net load, including backdrive.
        let mut torque = current * self.torque_per_amp();
        let omega = actual_rpm * core::f64::consts::TAU / 60.0;
        let max_power_w = self.gearset.max_power_w() * self.torque_scale * self.speed_scale;
        // External bearing losses must not raise the cartridge power limit.
        let internal = self.gearset.model().free_current_a * self.torque_per_amp();
        let loss = internal.min(self.friction_torque_nm());
        if torque * omega > max_power_w {
            let cap = max_power_w / omega.abs() + loss;
            torque = torque.clamp(-cap, cap);
        }

        self.applied_voltage_v = v_cmd;
        self.current_a = current.abs();
        self.torque_nm = torque - torque.clamp(-loss, loss);
        self.step_thermal(dt, thermal_enabled);
        torque * direction
    }

    fn braking_torque(&mut self, actual_rpm: f64, max_rpm: f64, tau_stall: f64, v_max: f64) -> f64 {
        self.applied_voltage_v = 0.0;
        // Disabled output cannot power a holding servo. Keep the cartridge's
        // existing passive resistance and preserve the selected mode for re-enable.
        let mode = if self.mode == MotorControlMode::Off {
            MotorBrakeMode::Coast
        } else {
            self.brake_mode
        };
        match mode {
            MotorBrakeMode::Coast => {
                self.current_a = 0.0;
                self.torque_nm = 0.;
                0.
            }
            MotorBrakeMode::Brake => {
                let frac = (actual_rpm / (max_rpm * 0.25)).clamp(-1.0, 1.0);
                let t = -frac * tau_stall * 0.85;
                self.current_a = frac.abs() * self.gearset.model().brake_current_a;
                self.torque_nm = t;
                t
            }
            MotorBrakeMode::Hold => {
                let err_rev = self.hold_position_rev - self.position_rev;
                let demand = (err_rev * 45.0 - (actual_rpm / max_rpm) * 3.0).clamp(-1.0, 1.0);
                let t = demand * tau_stall;
                self.applied_voltage_v = demand * v_max * 0.5;
                self.current_a = demand.abs() * self.gearset.model().hold_current_a;
                self.torque_nm = t;
                t
            }
        }
    }
}

#[test]
fn disabled_motor_backdrives_without_energizing_hold() {
    let mut motor = MotorState::new(MotorGearset::Green);
    motor.brake_mode = MotorBrakeMode::Hold;
    motor.hold_position_rev = 1.;
    for rpm in [0., 30., -30.] {
        let torque = motor.compute_loaded_torque_with_fidelity(rpm, 12., 0.001, 0.1, true, true);
        assert_eq!(torque, 0.);
        assert!(motor.friction_torque_nm() > 0.);
        assert_eq!(motor.applied_voltage_v, 0.);
        assert_eq!(motor.current_a, 0.);
    }
    motor.mode = MotorControlMode::Voltage;
    assert!(motor.compute_loaded_torque_with_fidelity(0., 12., 0.001, 0.1, true, true) > 0.);
}

#[test]
fn solver_receives_loss_once_and_reported_output_obeys_ratings() {
    let mut motor = MotorState::new(MotorGearset::Green);
    motor.mode = MotorControlMode::Voltage;
    motor.target_voltage_mv = 12000;
    for rpm in [0., 100., 150.] {
        let mut effort = 0.;
        for _ in 0..100 {
            effort = motor.compute_loaded_torque_with_fidelity(rpm, 12., 0.001, 0.1, true, true);
        }
        assert!((effort - motor.friction_torque_nm() - motor.torque_nm).abs() < 1e-10);
        assert!(motor.torque_nm <= motor.stall_torque_nm() + 1e-10);
        assert!(
            motor.torque_nm * rpm * core::f64::consts::TAU / 60.
                <= motor.gearset.max_power_w() + 1e-10
        );
    }
}

#[test]
fn velocity_response_filters_only_powered_velocity_commands() {
    let mut motor = MotorState::new(MotorGearset::Blue);
    let mut profile = MotorProfile::default();
    let step = |motor: &mut MotorState, voltage: f64| {
        motor.compute_loaded_torque_with_fidelity(0., voltage, V5_PID_PERIOD_S, 0.05, true, true)
    };
    motor.mode = MotorControlMode::Velocity;
    motor.target_velocity_rpm = 100;
    let mut nominal = motor.clone();
    profile.velocity_response_s = Some(0.04);
    assert!(profile.valid());
    motor.configure(profile, &Default::default());
    assert!(step(&mut motor, 12.) < step(&mut nominal, 12.));
    for _ in 1..4 {
        step(&mut motor, 12.);
    }
    assert!((motor.velocity_setpoint_rpm - 100. * (1. - (-1_f64).exp())).abs() < 1e-9);
    motor.target_velocity_rpm = 0;
    assert_eq!(step(&mut motor, 12.), 0.);
    assert_eq!(motor.velocity_setpoint_rpm, 0.);
    motor.target_velocity_rpm = -100;
    assert!(step(&mut motor, 12.) < 0.);
    assert_eq!(step(&mut motor, 0.), 0.);
    assert_eq!(motor.velocity_setpoint_rpm, 0.);
    for invalid in [0., -1., f64::NAN, f64::INFINITY] {
        profile.velocity_response_s = Some(invalid);
        assert!(!profile.valid());
    }
}

#[test]
fn exp_continuous_rating_is_independent_of_current_limit_and_measured_stall_curve() {
    let mut motor = MotorState::new(MotorGearset::Exp);
    assert_eq!(motor.current_limit_ma, 2500);
    assert_eq!(motor.gearset.rated_current_a(), 1.2);
    assert_eq!(motor.max_voltage_v(), 7.2);
    motor.mode = MotorControlMode::Voltage;
    motor.target_voltage_mv = 12000;
    motor.compute_loaded_torque_with_fidelity(0., 12., 0.01, 0.1, false, true);
    assert!((motor.current_a - 2.35).abs() < 1e-8);
    assert!((motor.torque_nm - 0.47).abs() < 1e-8);
}

#[test]
fn winding_step_and_reflected_inertia_are_independent_of_controller_period() {
    use MotorGearset::*;
    let inertia = |gear| MotorState::new(gear).rotor_inertia();
    assert!((inertia(Green) / inertia(Blue) - 9.).abs() < 1e-10);
    assert!((inertia(Red) / inertia(Blue) - 36.).abs() < 1e-10);
    assert!(inertia(Blue) < inertia(Exp) && inertia(Exp) < inertia(Green));
    let mut motor = MotorState::new(Blue);
    motor.mode = MotorControlMode::Voltage;
    motor.target_voltage_mv = 3000;
    motor.compute_loaded_torque_with_fidelity(0., 12., 0.001, 0.1, false, true);
    let fraction = motor.current_a * motor.circuit_resistance_ohm() / 3.;
    assert!((fraction - (1. - (-2.5_f64).exp())).abs() < 1e-10);
    let mut profile = MotorProfile {
        smart_cable_m: Some(0.6),
        ..Default::default()
    };
    assert!((profile.path_resistance_ohm() - 0.17).abs() < 1e-10);
    profile.series_resistance_ohm = 0.2;
    assert_eq!(profile.path_resistance_ohm(), 0.2);
    profile.rotor_inertia_kg_m2 = Some(0.001);
    assert_eq!(profile.rotor_inertia(Red), 0.001);
}
