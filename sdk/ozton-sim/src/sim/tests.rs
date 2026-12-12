//! Physics regression tests for the 14 lb robot drivetrain and rigid-body pins/cups.

use vex_sdk::{V5MotorBrakeMode, V5MotorControlMode, V5MotorGearset};

use super::{
    chassis::ChassisState,
    collision::{BodyMotion, resolve_all},
    config::{FIELD_HALF_M, LEFT_DRIVE_PORTS, RIGHT_DRIVE_PORTS, ROBOT_MASS_KG},
    motor::MotorState,
    pieces::{CUP_HALF_HEIGHT_M, PIN_RADIUS_M, PieceKind, PieceWorld},
    sensors::raycast_field,
};

fn make_drive_motors() -> [MotorState; 21] {
    let mut motors = core::array::from_fn(|i| MotorState::new(i + 1));
    for (port, _) in LEFT_DRIVE_PORTS.into_iter().chain(RIGHT_DRIVE_PORTS) {
        let m = &mut motors[port - 1];
        if !m.is_exp {
            m.gearset = V5MotorGearset::kMotorGearSet_06;
        }
        m.brake_mode = V5MotorBrakeMode::kV5MotorBrakeModeCoast;
    }
    motors
}

fn step_world(
    chassis: &mut ChassisState,
    motors: &mut [MotorState; 21],
    pieces: &mut PieceWorld,
    dt: f64,
) {
    let prev = chassis.integrate_drive(motors, 12.6, dt);
    pieces.integrate_free(dt);
    let mut body = BodyMotion {
        x: &mut chassis.x,
        y: &mut chassis.y,
        heading: &mut chassis.heading,
        vx_world: &mut chassis.vx_world,
        vy_world: &mut chassis.vy_world,
        omega: &mut chassis.omega,
    };
    chassis.colliding = resolve_all(&mut body, pieces);
    chassis.sync_post_collision(motors, prev, dt);
}

#[test]
fn robot_mass_and_rotational_inertia_prevent_instant_turning() {
    assert!((ROBOT_MASS_KG - 6.350_293_18).abs() < 0.01);
    let mut motors = make_drive_motors();
    // Open tile clear of all goals and pieces
    let mut chassis = ChassisState::at_pose(-0.30, 0.30, 0.0);
    let mut pieces = PieceWorld::new(false);

    // Command full-voltage opposite-side point turn (+12V right, -12V left)
    for (port, _) in LEFT_DRIVE_PORTS {
        motors[port - 1].mode = V5MotorControlMode::kMotorControlModeUNDEFINED;
        motors[port - 1].target_voltage_mv = -12000;
    }
    for (port, _) in RIGHT_DRIVE_PORTS {
        motors[port - 1].mode = V5MotorControlMode::kMotorControlModeUNDEFINED;
        motors[port - 1].target_voltage_mv = 12000;
    }

    // After 50 ms, inertia + electrical lag + foam scrub must keep yaw rate modest (no instant snap)
    for _ in 0..50 {
        step_world(&mut chassis, &mut motors, &mut pieces, 0.001);
    }
    let omega_50ms = chassis.omega;
    assert!(
        omega_50ms > 0.15 && omega_50ms < 1.8,
        "Expected gradual spin-up at 50 ms, got omega={omega_50ms:.3} rad/s"
    );

    // After 400 ms, robot should have spun up smoothly to realistic turning speed (3..9.5 rad/s)
    for _ in 0..350 {
        step_world(&mut chassis, &mut motors, &mut pieces, 0.001);
    }
    let omega_400ms = chassis.omega;
    assert!(
        omega_400ms > 3.0 && omega_400ms < 9.5,
        "Expected realistic turning rate at 400 ms, got omega={omega_400ms:.3} rad/s"
    );

    // Cut motors to coast: rotational momentum must keep robot spinning for >50 ms (no instant stop)
    for (port, _) in LEFT_DRIVE_PORTS.into_iter().chain(RIGHT_DRIVE_PORTS) {
        motors[port - 1].mode = V5MotorControlMode::kMotorControlModeOFF;
        motors[port - 1].target_voltage_mv = 0;
    }
    for _ in 0..50 {
        step_world(&mut chassis, &mut motors, &mut pieces, 0.001);
    }
    assert!(
        chassis.omega > omega_400ms * 0.25,
        "Expected rotational momentum carry during coast, got {:.3} from {:.3}",
        chassis.omega,
        omega_400ms
    );
}

#[test]
fn robot_straight_acceleration_and_coast_deceleration_are_realistic() {
    let mut motors = make_drive_motors();
    let mut chassis = ChassisState::at_pose(-0.30, -0.30, 0.0);
    let mut pieces = PieceWorld::new(false);

    for (port, _) in LEFT_DRIVE_PORTS.into_iter().chain(RIGHT_DRIVE_PORTS) {
        motors[port - 1].mode = V5MotorControlMode::kMotorControlModeUNDEFINED;
        motors[port - 1].target_voltage_mv = 12000;
    }
    for _ in 0..900 {
        step_world(&mut chassis, &mut motors, &mut pieces, 0.001);
    }
    let v_cruise = chassis.v_fwd;
    assert!(
        v_cruise > 1.30 && v_cruise < 1.75,
        "Expected 450 rpm 2.75 in drive top speed ~1.4-1.6 m/s, got {v_cruise:.3} m/s"
    );

    // Coast for 250 ms and check average deceleration (~1.2..1.9 m/s^2 matching Override logs)
    for (port, _) in LEFT_DRIVE_PORTS.into_iter().chain(RIGHT_DRIVE_PORTS) {
        motors[port - 1].mode = V5MotorControlMode::kMotorControlModeOFF;
        motors[port - 1].target_voltage_mv = 0;
    }
    for _ in 0..250 {
        step_world(&mut chassis, &mut motors, &mut pieces, 0.001);
    }
    let decel = (v_cruise - chassis.v_fwd) / 0.250;
    assert!(
        decel > 1.1 && decel < 2.2,
        "Expected realistic foam-tile coast decel ~1.5 m/s^2, got {decel:.3} m/s^2"
    );
}

#[test]
fn initial_override_piece_layout_rests_cleanly_without_jitter() {
    let mut motors = make_drive_motors();
    let mut chassis = ChassisState::at_pose(1.5, 0.0, 0.0);
    let mut pieces = PieceWorld::new(true);

    for _ in 0..500 {
        step_world(&mut chassis, &mut motors, &mut pieces, 0.001);
    }

    assert_eq!(
        pieces.moved_count(),
        0,
        "No pieces should drift or explode at rest"
    );
    for (idx, b) in pieces.bodies.iter().enumerate() {
        assert!(
            b.x.is_finite() && b.y.is_finite() && b.z.is_finite(),
            "Piece {idx} became non-finite"
        );
        assert!(
            b.x.abs() <= FIELD_HALF_M && b.y.abs() <= FIELD_HALF_M,
            "Piece {idx} escaped perimeter"
        );
    }
}

#[test]
fn robot_pushes_and_tips_cup_and_dislodges_nested_pin() {
    let mut motors = make_drive_motors();
    let mut pieces = PieceWorld::new(true);
    // Target the NorthEast inner diagonal cup at (0.5981, +0.5981) which has a nested yellow pin!
    let cup_idx = pieces
        .bodies
        .iter()
        .position(|b| {
            b.kind == PieceKind::Cup
                && (b.x - 0.5981).abs() < 0.01
                && (b.y - 0.5981).abs() < 0.01
        })
        .expect("NE inner cup present");
    let pin_idx = pieces
        .bodies
        .iter()
        .position(|b| b.nested_in == Some(cup_idx))
        .expect("NE inner cup has nested pin");

    // Place robot 0.45 m south of cup facing North (+Y) and drive straight through at full power
    let mut chassis = ChassisState::at_pose(0.5981, 0.14, 0.0);
    for (port, _) in LEFT_DRIVE_PORTS.into_iter().chain(RIGHT_DRIVE_PORTS) {
        motors[port - 1].mode = V5MotorControlMode::kMotorControlModeUNDEFINED;
        motors[port - 1].target_voltage_mv = 12000;
    }

    for _ in 0..900 {
        step_world(&mut chassis, &mut motors, &mut pieces, 0.001);
    }

    let cup = &pieces.bodies[cup_idx];
    let pin = &pieces.bodies[pin_idx];
    assert!(
        cup.displacement_m() > 0.15,
        "Cup should be pushed significantly by robot, disp={:.3} m",
        cup.displacement_m()
    );
    assert!(
        pin.nested_in.is_none(),
        "Nested pin should dislodge when cup is struck at high speed"
    );
    assert!(
        pin.displacement_m() > 0.10,
        "Dislodged pin should move away from initial position, disp={:.3} m",
        pin.displacement_m()
    );
}

#[test]
fn robot_glancing_hit_spins_and_rolls_lying_floor_pin() {
    let mut motors = make_drive_motors();
    let mut pieces = PieceWorld::new(true);
    // Lying floor pin at Field (0.5981, -0.4803), oriented North (axis along Y, ends at y=-0.558..-0.403)
    let pin_idx = pieces
        .bodies
        .iter()
        .position(|b| {
            b.kind == PieceKind::Pin
                && !b.static_body
                && b.nested_in.is_none()
                && (b.x - 0.5981).abs() < 0.01
                && (b.y + 0.4803).abs() < 0.01
        })
        .expect("Lying floor pin present");

    // Drive East (+X, heading = -PI/2) so the front-right cheek clips the North end of the pin
    let mut chassis = ChassisState::at_pose(0.15, -0.32, -core::f64::consts::FRAC_PI_2);
    for (port, _) in LEFT_DRIVE_PORTS.into_iter().chain(RIGHT_DRIVE_PORTS) {
        motors[port - 1].mode = V5MotorControlMode::kMotorControlModeUNDEFINED;
        motors[port - 1].target_voltage_mv = 10000;
    }

    let mut max_omega_z = 0.0f64;
    let mut max_omega_roll = 0.0f64;
    for _ in 0..800 {
        step_world(&mut chassis, &mut motors, &mut pieces, 0.001);
        max_omega_z = max_omega_z.max(pieces.bodies[pin_idx].omega_z.abs());
        max_omega_roll = max_omega_roll.max(pieces.bodies[pin_idx].omega_roll.abs());
    }

    let pin = &pieces.bodies[pin_idx];
    assert!(
        pin.displacement_m() > 0.12,
        "Lying pin should be pushed/rolled, disp={:.3} m",
        pin.displacement_m()
    );
    assert!(
        max_omega_z > 0.5,
        "Off-center hit should impart yaw spin, max_omega_z={max_omega_z:.3}"
    );
    assert!(
        max_omega_roll > 1.0,
        "Transverse hit should roll lying pin, max_omega_roll={max_omega_roll:.3}"
    );
    assert!(
        (pin.z - PIN_RADIUS_M).abs() < 0.01,
        "Lying pin should remain on floor at radius height, z={:.4}",
        pin.z
    );
}

#[test]
fn piece_to_piece_collision_transfers_momentum_between_adjacent_cups() {
    let mut motors = make_drive_motors();
    let mut pieces = PieceWorld::new(true);
    // Wall cup triple along North wall: x = 0.5562, 0.6382, 0.7202 at y = +1.7431 (MQ z = -1.7431)
    let left_cup = pieces
        .bodies
        .iter()
        .position(|b| {
            b.kind == PieceKind::Cup
                && (b.x - 0.5562).abs() < 0.01
                && (b.y - 1.7431).abs() < 0.01
        })
        .expect("wall cup 1");
    let mid_cup = pieces
        .bodies
        .iter()
        .position(|b| {
            b.kind == PieceKind::Cup
                && (b.x - 0.6382).abs() < 0.01
                && (b.y - 1.7431).abs() < 0.01
        })
        .expect("wall cup 2");

    let right_cup = pieces
        .bodies
        .iter()
        .position(|b| {
            b.kind == PieceKind::Cup
                && (b.x - 0.7202).abs() < 0.01
                && (b.y - 1.7431).abs() < 0.01
        })
        .expect("wall cup 3");

    // Kick left cup directly East (+X) into the adjacent middle & right cups (Newton's cradle!)
    pieces.bodies[left_cup].vx = 1.2;
    let mut chassis = ChassisState::at_pose(-1.0, -1.0, 0.0);
    for _ in 0..300 {
        step_world(&mut chassis, &mut motors, &mut pieces, 0.001);
    }

    assert!(
        pieces.bodies[mid_cup].displacement_m() > 0.01,
        "Middle cup should shift on impact, disp={:.3} m",
        pieces.bodies[mid_cup].displacement_m()
    );
    assert!(
        pieces.bodies[right_cup].displacement_m() > 0.06,
        "End cup should receive chained piece-piece impulse, disp={:.3} m",
        pieces.bodies[right_cup].displacement_m()
    );
}

#[test]
fn raycast_tracks_moved_pieces_dynamically() {
    let mut pieces = PieceWorld::new(true);
    let cup_idx = pieces
        .bodies
        .iter()
        .position(|b| {
            b.kind == PieceKind::Cup
                && (b.x - 0.5981).abs() < 0.01
                && (b.y - 0.5981).abs() < 0.01
        })
        .expect("NE inner cup present");

    // Raycast from (0.5981, 0.20) North (+Y) at cup center height hits the cup at ~0.358 m
    let (d_before, _, is_piece) =
        raycast_field(0.5981, 0.20, 0.0, 1.0, CUP_HALF_HEIGHT_M, &pieces).expect("ray hit");
    assert!(is_piece, "Ray should hit dynamic cup");
    assert!(
        (d_before - (0.3981 - 0.0398)).abs() < 0.01,
        "Unexpected distance before move: {d_before:.4}"
    );

    // Move the cup and its nested pin out of the beam path
    pieces.bodies[cup_idx].x += 0.5;
    for b in &mut pieces.bodies {
        if b.nested_in == Some(cup_idx) {
            b.x += 0.5;
        }
    }

    let (d_after, _, _) =
        raycast_field(0.5981, 0.20, 0.0, 1.0, CUP_HALF_HEIGHT_M, &pieces).expect("ray hit");
    assert!(
        d_after > d_before + 0.3,
        "After cup moves away, ray must pass through to farther object ({d_before:.3} -> {d_after:.3})"
    );
}

#[test]
fn flared_alignment_bracket_funnels_off_center_goal_approach_to_center() {
    let mut motors = make_drive_motors();
    let mut pieces = PieceWorld::new(false);
    // Goal EastNorth is at (1.1961, 0.5981). Approach facing North (heading = 0)
    // offset by 3.8 cm in X so the goal hits the flared bracket cheek rather than pocket center.
    let gx = 1.1961;
    let gy = 0.5981;
    let initial_offset_x = 0.038;
    let mut chassis = ChassisState::at_pose(gx - initial_offset_x, gy - 0.34, 0.0);

    for (port, _) in LEFT_DRIVE_PORTS.into_iter().chain(RIGHT_DRIVE_PORTS) {
        motors[port - 1].mode = V5MotorControlMode::kMotorControlModeUNDEFINED;
        motors[port - 1].target_voltage_mv = 6000;
    }

    for _ in 0..800 {
        step_world(&mut chassis, &mut motors, &mut pieces, 0.001);
    }

    // Transform goal center into robot local (right, forward) frame
    let (s, c) = chassis.heading.sin_cos();
    let dx = gx - chassis.x;
    let dy = gy - chassis.y;
    let local_r = dx * c + dy * s;
    let local_f = -dx * s + dy * c;
    assert!(
        local_r.abs() < 0.012,
        "Flared alignment bracket should funnel goal near center (|r| < 12 mm), got local_r={:.4} m (initial {initial_offset_x:.4} m)",
        local_r
    );
    assert!(
        (local_f - 0.21336).abs() < 0.012,
        "Goal should seat against bracket backstop (~0.213 m), got local_f={local_f:.4} m"
    );
}
