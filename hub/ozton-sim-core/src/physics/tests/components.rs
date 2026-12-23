use super::*;
use crate::components::{gear::Gear, imu::Imu, smart_port::SmartPort};

fn robot() -> SimRobotSpec {
    build_geared_drivetrain(WheelSurfaceKind::Omni, BatteryModelSpec::default())
}

#[test]
fn gear_free_travel_and_reversal_under_load() {
    let mut spec = robot();
    for (i, r) in spec.connections.iter().enumerate() {
        spec.components.gears.insert(
            format!("wheel{i}"),
            Gear {
                joint_id: r.joint_b.clone(),
                meshes: vec![r.id.clone()],
                backlash_rad: 0.1,
                ..Default::default()
            },
        );
    }
    let mut w = PhysicsWorld::new(spec, "empty", (0., 0., 0.), 7).unwrap();
    w.step(0.05, true);
    let phase = |w: &PhysicsWorld| w.joints[1].position + 0.75 * w.joints[0].position;
    for m in &mut w.motors[..2] {
        m.mode = MotorControlMode::Voltage;
        m.target_voltage_mv = -9000;
    }
    w.step(0.012, false);
    assert!(phase(&w) < -0.001 && phase(&w) > -0.05, "{}", phase(&w));
    w.step(0.14, false);
    assert!(w.joints[1].position > 0.1);
    assert!((phase(&w) + 0.05).abs() < 0.012, "{}", phase(&w));
    for m in &mut w.motors[..2] {
        m.target_voltage_mv = 9000;
    }
    w.step(0.20, false);
    assert!((phase(&w) - 0.05).abs() < 0.012, "{}", phase(&w));
}

#[test]
fn drift_is_integrated_before_delivery_and_replays_on_reset() {
    let mut spec = robot();
    spec.components.imus.insert(
        "imu".into(),
        Imu {
            bias_dps: 10.,
            ..Default::default()
        },
    );
    spec.components.smart_ports.insert(
        "imu".into(),
        SmartPort {
            latency_ms: 15,
            ..Default::default()
        },
    );
    spec.components.smart_ports.insert(
        "left_rot".into(),
        SmartPort {
            loss_probability: 1.,
            ..Default::default()
        },
    );
    let mut w = PhysicsWorld::new(spec, "empty", (0., 0., 0.), 42).unwrap();
    w.step(0.024, true);
    assert_eq!(w.sensors.imus[&10].ready_timestamp_ms, 1);
    w.step(0.001, true);
    let sample = w.sensors.imus[&10];
    assert_eq!(sample.ready_timestamp_ms, 10);
    assert!((sample.sampled_heading_rad.to_degrees() - 0.1).abs() < 0.001);
    assert_eq!(w.sensors.rotations[&11].timestamp_ms, 1);
    w.start_imu_calibration(10, 25);
    w.step(0.012, true);
    assert_eq!(w.sensors.imus[&10].ready_timestamp_ms, 10);
    w.reset_world((0., 0., 0.));
    w.step(0.025, true);
    assert_eq!(
        w.sensors.imus[&10].sampled_heading_rad,
        sample.sampled_heading_rad
    );
}

#[test]
fn motor_properties_survive_tuning_and_rewiring() {
    let mut r = robot();
    let motor = &mut r.motors[0];
    motor.port = 7;
    r.components.motors.insert(
        motor.id.clone(),
        crate::motor::MotorProfile {
            torque_scale: 0.8,
            initial_temperature_c: Some(60.),
            ..Default::default()
        },
    );
    let mut w = PhysicsWorld::new(r, "empty", (0., 0., 0.), 7).unwrap();
    w.set_physics_params(PhysicsParams {
        motor_torque_scale: 0.9,
        ..w.robot.physics
    });
    assert_eq!(w.motors[6].thermal_level(), 2);
    assert_eq!(w.motors[6].torque_scale, 0.9 * 0.8);
    assert_eq!(w.motors[1].torque_scale, 0.9);
}

#[test]
fn reject_stale_devices_and_ambiguous_meshes() {
    let mut r = robot();
    r.components.imus.insert("left_rot".into(), Imu::default());
    assert!(r.validate().is_err());
    r.components.imus.clear();
    let m = &r.connections[0];
    for i in 0..2 {
        r.components.gears.insert(
            i.to_string(),
            Gear {
                joint_id: m.joint_a.clone(),
                meshes: vec![m.id.clone()],
                backlash_rad: 0.02,
                ..Default::default()
            },
        );
    }
    assert!(r.validate().is_err());
}

#[test]
fn changing_robot_mass_keeps_measured_balance_point() {
    let mut w = PhysicsWorld::new(robot(), "empty", (0., 0., 0.), 1).unwrap();
    w.set_physics_params(PhysicsParams {
        mass_kg: 3.9,
        com_offset_m: [0.023, -0.045, 0.060],
        ..w.robot.physics
    });
    let mut moment = rapier3d_f64::prelude::Vector::ZERO;
    let mut mass = 0.;
    for &h in w.robot_physics.links.values() {
        let b = &w.engine.sim.bodies[h];
        moment += b.center_of_mass() * b.mass();
        mass += b.mass();
    }
    assert!((mass - 3.9).abs() < 1e-6, "{mass}");
    for (found, expected) in (moment / mass)
        .to_array()
        .into_iter()
        .zip(w.robot.physics.com_offset_m)
    {
        assert!((found - expected).abs() < 1e-6, "{found} vs {expected}");
    }
}

#[test]
fn moving_parts_can_obstruct_distance_sensor() {
    let mut spec = robot();
    for (port, x) in [(12, -0.164), (13, 0.)] {
        spec.sensors.push(SensorSpec {
            id: format!("range_{port}"),
            name: format!("Range {port}"),
            port,
            body_id: "chassis".into(),
            mount_m: [x, 0., 0.035],
            mount_rpy_rad: [0.; 3],
            reversed: false,
            kind: SensorKind::Distance,
        });
    }
    spec.physics.fidelity.sensor_noise = false;
    let mut world = PhysicsWorld::new(spec, "empty", (0., 0., 0.), 42).unwrap();
    world.step(0.030, true);
    // One beam hits the left front tyre. The other clears the drivetrain.
    assert!((90..=100).contains(&world.sensors.distances[&12].distance_mm));
    assert!(world.sensors.distances[&13].distance_mm > 1000);
}

#[test]
fn polycarbonate_preserves_restitution_and_optical_transmittance() {
    use crate::{ColliderShape, ColliderSpec, ColliderSurface, ContactMaterial, Polycarbonate};

    let make_world = |optically_clear: bool| {
        let mut spec = robot();
        spec.bodies.push(BodySpec {
            id: "poly_flap".into(),
            name: "Polycarbonate Flap".into(),
            is_chassis: false,
            mass_kg: 0.04,
            com_local_m: [0.0; 3],
            inertia_diag_kg_m2: [1e-4; 3],
            initial_pos_local_m: [0.0, 0.25, 0.05],
            initial_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            colliders: vec![ColliderSpec {
                local_pos_m: [0.0; 3],
                local_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                shape: ColliderShape::Box {
                    half_extents_m: [0.08, 0.00089, 0.05],
                },
                material: Some(ContactMaterial::Polycarbonate),
                restitution: crate::components::polycarbonate::DEFAULT_RESTITUTION,
                is_sensor: false,
                surface: ColliderSurface::Standard,
                occurrence: vec!["occ_poly_flap".into()],
                optically_clear,
            }],
            mesh_node: None,
        });
        spec.joints.push(JointSpec {
            id: "poly_hinge".into(),
            name: "Poly Hinge".into(),
            onshape_feature_id: None,
            parent_body: "chassis".into(),
            child_body: "poly_flap".into(),
            kind: JointKind::Revolute {
                axis: [1.0, 0.0, 0.0],
                limits_rad: Some([0.0, 0.0]),
            },
            parent_anchor_m: [0.0, 0.25, 0.05],
            child_anchor_m: [0.0; 3],
            damping: 0.0,
            stiffness: 0.0,
            home_position: 0.0,
        });
        spec.components.polycarbonates.insert(
            "flap".into(),
            Polycarbonate {
                label: "Intake Flap".into(),
                body_id: "poly_flap".into(),
                occurrence: vec!["occ_poly_flap".into()],
                ..Default::default()
            },
        );
        spec.sensors.push(SensorSpec {
            id: "front_range".into(),
            name: "Front Range".into(),
            port: 14,
            body_id: "chassis".into(),
            mount_m: [0.0, 0.05, 0.05],
            mount_rpy_rad: [0.0; 3],
            reversed: false,
            kind: SensorKind::Distance,
        });
        spec.physics.fidelity.sensor_noise = false;
        let mut world = PhysicsWorld::new(spec, "empty", (0.0, 0.0, 0.0), 42).unwrap();
        world.step(0.04, true);
        world
    };

    let clear = make_world(true);
    let flap_handle = clear.robot_physics.links["poly_flap"];
    let flap_col = clear.engine.sim.bodies[flap_handle].colliders()[0];
    assert!(
        (clear.engine.sim.colliders[flap_col].restitution()
            - crate::components::polycarbonate::DEFAULT_RESTITUTION)
            .abs()
            < 1e-9,
        "polycarbonate collider must preserve authored restitution"
    );
    assert_eq!(
        crate::physics::contact_materials::material(&clear.engine.sim.colliders[flap_col]),
        ContactMaterial::Polycarbonate
    );
    // Clear polycarbonate transmits the normal-incidence 940 nm ToF beam past the 200 mm flap.
    assert!(
        clear.sensors.distances[&14].distance_mm > 1000,
        "expected beam to transmit through clear polycarbonate, got {} mm",
        clear.sensors.distances[&14].distance_mm
    );

    let opaque = make_world(false);
    // Opaque black/frosted polycarbonate blocks the ToF beam at ~200 mm.
    assert!(
        (190..=210).contains(&opaque.sensors.distances[&14].distance_mm),
        "expected beam to reflect off opaque polycarbonate at ~200 mm, got {} mm",
        opaque.sensors.distances[&14].distance_mm
    );
}
