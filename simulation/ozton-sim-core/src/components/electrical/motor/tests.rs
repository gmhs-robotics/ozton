use super::*;

#[test]
fn vexos_thermal_throttling_levels_and_cooldown_match_v5_spec() {
    let mut m = MotorState::new(MotorGearset::Green);
    m.mode = MotorControlMode::Voltage;
    m.target_voltage_mv = 12_000;

    // Ambient: level 0, 100% rated current (2.5 A).
    assert_eq!(m.thermal_level(), 0);
    assert_eq!(m.thermal_current_scale(), 1.0);
    for _ in 0..20 {
        m.compute_torque(0.0, 12.8, 0.01);
    }
    assert!(
        m.current_a > 2.3,
        "expected near 2.5 A stall current, got {}",
        m.current_a
    );

    // Sustained stall heats the motor to >= 55°C and triggers Level 1 (50% = 1.25 A).
    for _ in 0..10_000 {
        m.compute_torque(0.0, 12.8, 0.01);
        if m.thermal_level() >= 1 {
            break;
        }
    }
    assert!(
        m.temperature_c >= 55.0,
        "motor should heat to >=55°C under sustained stall"
    );
    assert_eq!(m.thermal_level(), 1);
    assert!(m.over_temp_flag());
    for _ in 0..15 {
        m.compute_torque(0.0, 12.8, 0.01);
    }
    assert!(
        m.current_a <= 1.26,
        "Level 1 (>=55°C) must throttle current to 50% (1.25 A), got {}",
        m.current_a
    );

    // Verify stepped thresholds at 60°C (25%), 65°C (12.5%), and 70°C (0% shutdown).
    m.temperature_c = 61.0;
    assert_eq!(m.thermal_level(), 2);
    for _ in 0..15 {
        m.compute_torque(0.0, 12.8, 0.01);
    }
    assert!(
        m.current_a <= 0.64,
        "Level 2 must cap at 0.625 A, got {}",
        m.current_a
    );

    m.temperature_c = 66.0;
    assert_eq!(m.thermal_level(), 3);
    for _ in 0..15 {
        m.compute_torque(0.0, 12.8, 0.01);
    }
    assert!(
        m.current_a <= 0.32,
        "Level 3 must cap at 0.3125 A, got {}",
        m.current_a
    );

    m.temperature_c = 71.0;
    assert_eq!(m.thermal_level(), 4);
    assert!(m.is_thermally_shutdown());
    let tau = m.compute_torque(0.0, 12.8, 0.01);
    assert_eq!(tau, 0.0, "Level 4 (>=70°C) must cut torque to 0");
    assert_eq!(m.current_a, 0.0);

    // When turned off / disabled, the overheated motor cools back down below 70°C.
    m.mode = MotorControlMode::Off;
    let t_before = m.temperature_c;
    for _ in 0..1000 {
        m.compute_torque(0.0, 12.8, 0.01);
    }
    assert!(m.temperature_c < t_before, "idle motor must cool down");
    assert!(
        m.temperature_c < 70.0,
        "cooled motor should recover from shutdown"
    );
}

#[test]
fn disabling_thermal_simulation_keeps_ambient_and_full_current() {
    let mut m = MotorState::new(MotorGearset::Blue);
    m.mode = MotorControlMode::Voltage;
    m.target_voltage_mv = 12_000;
    for _ in 0..5000 {
        m.compute_loaded_torque_with_fidelity(0.0, 12.8, 0.01, TAU_ELEC_S, false, true);
    }
    assert_eq!(m.temperature_c, MOTOR_AMBIENT_TEMP_C);
    assert_eq!(m.thermal_level(), 0);
    assert!(m.current_a > 2.4);
}

#[test]
fn removing_electrical_cap_keeps_thermal_protection() {
    let mut m = MotorState::new(MotorGearset::Green);
    m.mode = MotorControlMode::Voltage;
    m.target_voltage_mv = 12_000;
    for _ in 0..20 {
        m.compute_loaded_torque_with_fidelity(0., 12.8, 0.01, TAU_ELEC_S, true, false);
    }
    assert!(m.current_a > m.gearset.rated_current_a());
    assert!(!m.current_limit_flag());
    m.temperature_c = 61.;
    m.compute_loaded_torque_with_fidelity(0., 12.8, 0.01, TAU_ELEC_S, true, false);
    assert!(m.current_limit_flag());
    assert!(m.current_a <= m.gearset.rated_current_a() * 0.25);
}

#[test]
fn pwm_draw_excludes_winding_current_when_braking() {
    let mut motor = MotorState::new(MotorGearset::Green);
    motor.applied_voltage_v = -6.;
    motor.current_a = 2.;
    motor.torque_nm = -0.5;
    assert_eq!(motor.bus_current_a(12.), 1.);
    motor.torque_nm = 0.5;
    assert_eq!(motor.bus_current_a(12.), 0.);
}

#[test]
fn full_voltage_matches_measured_motor_curves_under_load() {
    let torque = |gearset: MotorGearset, rpm| {
        let mut motor = MotorState::new(gearset);
        motor.mode = MotorControlMode::Voltage;
        motor.target_voltage_mv = (gearset.nominal_voltage_v() * 1000.) as i32;
        for _ in 0..100 {
            motor.compute_torque(rpm, 12.8, 0.002);
        }
        motor.torque_nm
    };

    // Red cartridge points digitized from the published curve.
    assert!((torque(MotorGearset::Red, 100.) - 0.71).abs() < 0.06);
    assert!((torque(MotorGearset::Red, 120.9)).abs() < 0.03);
    // Independent 5.5 W flywheel measurements at the peak and near free speed.
    assert!((torque(MotorGearset::Exp, 190.) - 0.26).abs() < 0.02);
    assert!(torque(MotorGearset::Exp, 305.).abs() < 0.02);
}
