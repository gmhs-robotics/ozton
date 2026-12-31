use super::*;
use crate::{
    GamePieceKind, GamePieceSpec,
    components::mechanical::rubber_band::RubberBandModel,
    field::FieldRegistry,
    motor::{MotorControlMode, MotorGearset, MotorState},
    physics::{
        PHYSICS_TICK,
        world::{PhysicsScene, integration_parameters},
    },
    spec::PhysicsQuality,
};

fn cup() -> GamePieceSpec {
    let (_, field) = FieldRegistry::resolve("override_match").unwrap();
    let mut cup = field
        .pieces
        .into_iter()
        .find(|p| p.kind == GamePieceKind::Cup)
        .unwrap();
    cup.pos_m = [0.; 3];
    cup.quat_xyzw = Rotation::IDENTITY.to_array();
    cup
}

fn scene(quality: PhysicsQuality) -> (PhysicsScene, f64) {
    let mut scene = PhysicsScene::default();
    scene.sim.gravity = Vector::ZERO;
    scene.sim.integration_parameters = integration_parameters();
    let resolution = quality.resolution();
    scene.set_contact_resolution(resolution);
    (scene, resolution.contacts.interval_ms() as f64 / 1_000.)
}

#[test]
fn a_band_cannot_cross_a_supported_cup_rim_under_load() {
    for quality in PhysicsQuality::ALL {
        let mut cup = cup();
        cup.static_body = true;
        let (mut scene, dt) = scene(quality);
        scene.insert_piece(&cup, &Default::default());
        let supports = scene.sim.bodies.insert(
            RigidBodyBuilder::kinematic_velocity_based()
                .translation(Vector::new(-0.030, 0., -cup.half_len_m - 0.030))
                .linvel(Vector::Z * 0.8),
        );
        let band = RubberBand::from_spec(
            Default::default(),
            RubberBandSpec::new(RubberBandModel::Vex32Synthetic, 1, 1),
        );
        let mut installed = InstalledBand::new(
            &band,
            [(supports, Vector::Y * -0.06), (supports, Vector::Y * 0.06)],
            band_collider(&band),
            &mut scene.sim,
        );
        let segments = quality.resolution().bands.band_segments();
        installed.set_resolution(&mut scene.sim, segments);
        let handle = installed.handle();
        let mut robot = RobotPhysics::default();
        robot.rubber_bands.insert("band".into(), installed);

        // Drive the ends well past the lip. The cup supports the middle of
        // both spans, which would be threaded into its wall if they followed.
        for _ in 0..(0.120 / dt).round() as usize {
            robot.step_rubber_bands(&mut scene.sim.soft_bodies);
            scene.step(dt, &robot, None, &Default::default());
        }
        let band = scene.sim.soft_bodies.get(handle).unwrap();
        let centers = band
            .particle_positions()
            .skip(segments / 2)
            .step_by(segments + 1);
        for center in centers {
            assert!(
                center.z <= -cup.half_len_m + crate::physics::CONTACT_TOLERANCE_M,
                "{quality:?}: band center {center:?} crossed the cup rim"
            );
        }
    }
}

#[test]
fn a_driven_band_lifts_a_cup_and_loads_the_shaft() {
    for quality in PhysicsQuality::ALL {
        let (free, _) = drive_roller(quality, false);
        let (loaded, lift) = drive_roller(quality, true);
        assert!(
            lift > crate::physics::CONTACT_TOLERANCE_M && loaded > free,
            "{quality:?}: lift {lift} m, motor charge {loaded} C with cup, {free} C without"
        );
    }
}

fn drive_roller(quality: PhysicsQuality, with_cup: bool) -> (f64, f64) {
    let (mut scene, dt) = scene(quality);
    let cup = cup();
    if with_cup {
        scene.insert_piece(&cup, &Default::default());
    }

    let model = RubberBandModel::OfficeDepot64Crepe;
    let band = RubberBand::from_spec(Default::default(), RubberBandSpec::new(model, 1, 1));
    let radius = 0.045;
    let span = 0.120;
    let strip = |side: f64| crate::ColliderSpec {
        local_pos_m: [side * radius, 0., 0.],
        local_quat_xyzw: Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2).to_array(),
        shape: crate::ColliderShape::Box {
            half_extents_m: [
                (span + model.entry().thickness_m) * 0.5,
                model.entry().width_m * 0.5,
                model.entry().thickness_m * 0.5,
            ],
        },
        material: Some(BANDS),
        restitution: 0.,
        is_sensor: false,
        surface: crate::ColliderSurface::Standard,
        occurrence: Vec::new(),
        optically_clear: false,
    };
    let strips: [_; 8] = std::array::from_fn(|i| strip(if i < 4 { 1. } else { -1. }));
    // The shaft is outside the cup. Only the free span reaches the rim.
    let shaft_position = Vector::new(-0.070, 0., -cup.half_len_m - 0.018);
    let support = scene
        .sim
        .bodies
        .insert(RigidBodyBuilder::fixed().translation(shaft_position));
    let shaft_inertia = 0.0001;
    let shaft = scene.sim.bodies.insert(
        RigidBodyBuilder::dynamic()
            .translation(shaft_position)
            .additional_mass_properties(MassProperties::new(
                Vector::ZERO,
                0.1,
                Vector::splat(shaft_inertia),
            ))
            .angvel(-Vector::Y * 20.),
    );
    scene
        .sim
        .impulse_joints
        .insert(support, shaft, RevoluteJointBuilder::new(Vector::Y), true);
    let mut motor = MotorState::new(MotorGearset::Green);
    motor.mode = MotorControlMode::Voltage;
    motor.target_voltage_mv = -motor.voltage_limit_mv;
    let mut installed = InstalledBand::roller(
        &band,
        shaft,
        &strips,
        span / band.loop_geometry().slack_spacing_m,
        band_collider(&band),
        &mut scene.sim,
    );
    installed.set_resolution(&mut scene.sim, quality.resolution().bands.band_segments());
    let mut robot = RobotPhysics::default();
    robot.rubber_bands.insert("roller".into(), installed);
    robot.chassis = support;
    robot.links.insert("support".into(), support);
    robot.links.insert("shaft".into(), shaft);
    scene.bounds.bind(&scene.sim, &robot);
    let motor_dt = PHYSICS_TICK.as_secs_f64();
    let motor_ticks = quality.resolution().contacts.interval_ms();
    let response_s = shaft_inertia / motor.back_emf_damping();
    let mut charge = 0.;
    for _ in 0..(0.100 / dt).round() as usize {
        for _ in 0..motor_ticks {
            let shaft = &mut scene.sim.bodies[shaft];
            let speed_rpm = shaft.angvel().y * 60. / std::f64::consts::TAU;
            let torque = motor.compute_loaded_torque_with_fidelity(
                speed_rpm, 12., motor_dt, response_s, false, true,
            );
            shaft.apply_torque_impulse(Vector::Y * (torque * motor_dt), true);
            charge += motor.bus_current_a(12.) * motor_dt;
        }
        robot.step_rubber_bands(&mut scene.sim.soft_bodies);
        scene.step(dt, &robot, None, &Default::default());
    }
    let lift = scene
        .pieces
        .first()
        .map_or(0., |&handle| scene.sim.bodies[handle].translation().z);
    (charge, lift)
}
