use super::*;

// Compare the samples firmware can read, including quantization and report cadence.
fn encoder_revs(world: &PhysicsWorld, port: u8) -> f64 {
    let motor = &world.motors[usize::from(port - 1)];
    motor.encoder_position(world.sensors.encoders[&port])
}

#[test]
fn floor_material_changes_wheel_slip_against_the_perimeter() {
    use crate::field::FieldRegistry;

    let run = |floor_material| {
        let mut spec = build_geared_drivetrain(WheelSurfaceKind::Omni, BatteryModelSpec::default());
        // Let the bumper carry the perimeter reaction while the wheels stay on the floor.
        spec.bodies[0].colliders[0].shape = ColliderShape::Box {
            half_extents_m: [0.14, 0.20, 0.03],
        };
        spec.bodies[0].mass_kg += 1.;
        let (field, mut geometry) = FieldRegistry::resolve("empty").unwrap();
        geometry.floor_material = floor_material;
        let start = (0., geometry.half_extents_m[1] - 0.4, 0.);
        let mut world = PhysicsWorld::from_parts(spec, field, geometry, start, 42);
        for _ in 0..50 {
            world.step(0.002, true);
        }
        for motor in &mut world.motors[..2] {
            motor.mode = MotorControlMode::Voltage;
            motor.target_voltage_mv = -12_000;
        }
        for _ in 0..950 {
            world.step(0.002, false);
        }
        assert!(world.chassis.touching_perimeter);
        assert!(world.chassis.v_fwd_mps.abs() < 0.05);
        world.motors[0].velocity_rpm.abs()
    };

    let low_grip_rpm = run(crate::ContactMaterial::ACETAL);
    let high_grip_rpm = run(crate::ContactMaterial::EVA_FOAM);
    assert!(
        low_grip_rpm > high_grip_rpm + 100.,
        "motor speed at the wall: {low_grip_rpm:.1} RPM on low grip, {high_grip_rpm:.1} RPM on high grip"
    );
}

#[test]
fn wheel_slip_causes_measurable_drift_and_imu_reduces_estimation_error() {
    // Compare:
    // 1. Open-loop / motor-encoder-only odometry (no IMU, no lateral/ground tracking)
    // 2. Drive encoders + IMU heading
    // 3. Fidelity toggle `wheel_slip = false` (idealized grip)
    let spec_realistic =
        build_geared_drivetrain(WheelSurfaceKind::Omni, BatteryModelSpec::default());

    let mut spec_no_slip = spec_realistic.clone();
    spec_no_slip.physics.fidelity.wheel_slip = false;

    let wheel_r = 1.375 * crate::spec::INCH_M;
    let track_w = 2.0 * 0.164;

    let run_maneuver = |spec: SimRobotSpec| -> (f64, f64, f64, f64) {
        let (field, mut geometry) = crate::field::FieldRegistry::resolve("empty").unwrap();
        // Use the same low-grip floor for both runs to force slip in the open field.
        geometry.floor_material = crate::ContactMaterial::ACETAL;
        let mut world = PhysicsWorld::from_parts(spec, field, geometry, (0., 0., 0.), 42);
        for _ in 0..40 {
            world.step(0.001, true);
        }

        // Integrator 1: Motor-encoder-only differential odometry (no IMU).
        let mut odom_x = 0.0_f64;
        let mut odom_y = 0.0_f64;
        let mut odom_h = 0.0_f64;

        // Integrator 2: Drive encoders + IMU heading (tracks yaw accurately even under scrub/impact).
        let mut imu_x = 0.0_f64;
        let mut imu_y = 0.0_f64;

        let mut prev_l = encoder_revs(&world, 1);
        let mut prev_r = encoder_revs(&world, 2);
        let mut max_slip = 0.0_f64;

        // Aggressive launch -> hard reverse brake -> spin -> lateral omniwheel disturbance -> forward.
        for step in 0..2200 {
            let (vl, vr) = match step {
                0..450 => (-12_000, -12_000),     // Full-throttle forward launch
                450..750 => (12_000, 12_000),     // Hard reverse braking (high slip!)
                750..1250 => (10_000, -10_000),   // Fast CCW pivot turn
                1250..1750 => (-12_000, -12_000), // Full-throttle forward after turn
                _ => (0, 0),
            };
            world.motors[0].mode = MotorControlMode::Voltage;
            world.motors[0].target_voltage_mv = vl;
            world.motors[1].mode = MotorControlMode::Voltage;
            world.motors[1].target_voltage_mv = vr;
            if (900..1100).contains(&step) {
                // Simulate mild asymmetric contact/bump during the turn (common in matches).
                world.apply_chassis_impulse_world([1.8 * 0.001, 0.0, 0.0]);
            }
            world.step(0.001, false);

            max_slip = max_slip
                .max(world.chassis.slip_left_mps.abs())
                .max(world.chassis.slip_right_mps.abs());

            // Motor shaft -> wheel via explicit -0.75 gear ratio.
            let cur_l = encoder_revs(&world, 1);
            let cur_r = encoder_revs(&world, 2);
            let dl = -(cur_l - prev_l) * 0.75 * TAU * wheel_r;
            let dr = -(cur_r - prev_r) * 0.75 * TAU * wheel_r;
            prev_l = cur_l;
            prev_r = cur_r;

            let ds = 0.5 * (dl + dr);
            let dh_enc = (dr - dl) / track_w;
            let mid_h_enc = odom_h + 0.5 * dh_enc;
            odom_x -= mid_h_enc.sin() * ds;
            odom_y += mid_h_enc.cos() * ds;
            odom_h += dh_enc;

            let imu_h = world
                .sensors
                .imus
                .get(&10)
                .expect("IMU configured in fixture")
                .sampled_heading_rad;
            imu_x -= imu_h.sin() * ds;
            imu_y += imu_h.cos() * ds;
        }

        let err_enc_only = (odom_x - world.chassis.x_m).hypot(odom_y - world.chassis.y_m);
        let err_enc_imu = (imu_x - world.chassis.x_m).hypot(imu_y - world.chassis.y_m);
        let err_h_enc = (odom_h - world.chassis.heading_rad).abs();
        (max_slip, err_enc_only, err_enc_imu, err_h_enc)
    };

    let (slip_real, err_enc_real, err_imu_real, err_h_real) = run_maneuver(spec_realistic);
    let (slip_ideal, _err_enc_ideal, _err_imu_ideal, _err_h_ideal) = run_maneuver(spec_no_slip);

    eprintln!(
        "[wheel-slip experiment] realistic: max_slip={slip_real:.3}m/s, enc_only_err={:.1}mm, enc+imu_err={:.1}mm, enc_heading_err={:.2}deg | no_slip: max_slip={slip_ideal:.3}m/s",
        err_enc_real * 1000.0,
        err_imu_real * 1000.0,
        err_h_real.to_degrees(),
    );

    assert!(
        slip_real > 0.15,
        "realistic wheel contacts must exhibit measurable slip under hard launch/brake (got {slip_real:.3} m/s)"
    );
    assert!(
        slip_real > slip_ideal * 1.5,
        "disabling wheel_slip fidelity must substantially reduce longitudinal wheel slip ({slip_real:.3} vs {slip_ideal:.3})"
    );
    assert!(
        err_enc_real > 0.025,
        "encoder-only odometry must accumulate measurable localization drift under slip + disturbance ({:.1} mm)",
        err_enc_real * 1000.0
    );
    assert!(
        err_imu_real < err_enc_real,
        "adding IMU heading tracking must reduce drift vs encoder-only ({:.1} mm vs {:.1} mm)",
        err_imu_real * 1000.0,
        err_enc_real * 1000.0
    );
}

/// Characterization only. First measure a nominal one-metre drive time, then
/// compare replaying that duration against stopping on encoder travel under load.
/// Both policies see the same surface, opposing force, voltage and braking time.
#[test]
fn feedback_reduces_endpoint_error_under_load() {
    const GOAL_M: f64 = 1.0;
    let run = |force_n: f64, stop_ms: Option<usize>| {
        let spec = build_geared_drivetrain(WheelSurfaceKind::Omni, BatteryModelSpec::default());
        let mut world = PhysicsWorld::new(spec, "empty", (0., 0., 0.), 42).unwrap();
        for _ in 0..80 {
            world.step(0.001, true);
        }
        let travel = |world: &PhysicsWorld| {
            let revs = (encoder_revs(world, 1) + encoder_revs(world, 2)) / 2.;
            revs * -0.75 * TAU * 1.375 * crate::spec::INCH_M
        };
        let origin = travel(&world);
        for m in &mut world.motors[..2] {
            m.mode = MotorControlMode::Voltage;
            m.target_voltage_mv = -6000;
            m.brake_mode = MotorBrakeMode::Brake;
        }
        for ms in 1..4000 {
            world.apply_chassis_impulse_world([0., -force_n * 0.001, 0.]);
            world.step(0.001, false);
            if stop_ms.map_or_else(
                || travel(&world) - origin >= GOAL_M,
                |deadline| ms >= deadline,
            ) {
                for m in &mut world.motors[..2] {
                    m.target_voltage_mv = 0;
                }
                for _ in 0..500 {
                    world.step(0.001, false);
                }
                return (ms, world.chassis.x_m.hypot(world.chassis.y_m - GOAL_M));
            }
        }
        panic!("one metre target never reached");
    };
    let (nominal_ms, _) = run(0., None);
    let (_, timed) = run(4., Some(nominal_ms));
    let (feedback_ms, tracked) = run(4., None);
    eprintln!(
        "1 m loaded drive: timed {nominal_ms} ms, miss {timed:.4} m; tracked {feedback_ms} ms, miss {tracked:.4} m"
    );
    assert!(tracked < timed);
}
