use super::*;

#[test]
fn contact_cadence_keeps_sdk_time_and_flushes_partial_updates() {
    let mut robot = drivetrain();
    robot.physics.fidelity = SimFidelity::performance();
    let pose = (0., 0., 0.);
    let mut w = PhysicsWorld::new(robot, "empty", pose, 1).unwrap();
    w.step(0.0035, true);
    assert!((w.sim_time_s - 0.0035).abs() < 1e-12);
    assert!((w.engine.pending_dt_s - w.sim_time_s).abs() < 1e-12);
    w.step(0.001, true);
    assert_eq!(w.engine.sim.integration_parameters.dt, 0.004);
    assert!((w.engine.pending_dt_s - 0.0005).abs() < 1e-12);
    w.set_fidelity(SimFidelity::ultra());
    assert!((w.engine.sim.integration_parameters.dt - 0.0005).abs() < 1e-12);
    assert_eq!(w.engine.pending_dt_s, 0.);
    assert!((w.sim_time_s - 0.0045).abs() < 1e-12);
    w.step(0.002, true);
    assert_eq!(w.engine.sim.integration_parameters.dt, 0.001);
    w.set_fidelity(SimFidelity::performance());
    w.step(0.003, true);
    w.reset_world(pose).unwrap();
    assert_eq!(w.engine.pending_dt_s, 0.);
    assert_eq!(w.robot.physics.fidelity, SimFidelity::performance());
}

fn samples(w: &PhysicsWorld) -> Vec<[f32; 3]> {
    w.body_poses()
        .values()
        .find_map(|p| p.rubber_band_loops.get("roller").cloned())
        .unwrap()
}

#[test]
fn routed_loop_installs_two_deformable_spans_and_records_them() {
    use crate::components::mechanical::rubber_band::{
        RubberBandModel,
        net::{RubberBandNet, SprocketGrooves},
    };
    let mut robot = drivetrain();
    let rotor = robot.joints[0].child_body.clone();
    let cad = robot.cad.as_mut().unwrap();
    let sprockets = [0., 0.15].map(|x| {
        let owner = format!("sprocket-{x}");
        let grooves = [-0.03, 0.03].map(|z| {
            let id = format!("{owner}-{z}");
            cad.connectors.push(crate::CadConnector {
                id: id.clone(),
                name: id.clone(),
                body_id: rotor.clone(),
                owner: owner.clone(),
                position_body_m: [x, 0.5, z],
            });
            id
        });
        SprocketGrooves { grooves, teeth: 30 }
    });
    let net = RubberBandNet {
        sprockets,
        model: RubberBandModel::OfficeDepot64Crepe,
        count: 1,
        shaft_clearance_m: 0.005,
    };
    let band = net.generate_bands(&cad.connectors).unwrap().remove(0);
    robot.components.rubber_bands.insert("roller".into(), band);
    let mut w = PhysicsWorld::new(robot, "empty", (0., 0., 0.), 1).unwrap();
    assert!(
        w.engine
            .sim
            .multibody_joints
            .rigid_body_link(w.robot_physics.links[&rotor])
            .is_none()
    );
    use crate::engineering::surfaces::BANDS;
    let band = w.robot_physics.rubber_bands["roller"].handle();
    let (_, collider) = w
        .engine
        .sim
        .colliders
        .iter()
        .find(|(_, c)| {
            c.deformable_mesh_ref()
                .is_some_and(|mesh| mesh.body == band)
        })
        .unwrap();
    assert_eq!(contact_materials::material(collider), BANDS);
    assert_eq!(
        collider.friction(),
        crate::friction_between(BANDS, BANDS).peak
    );
    // A fast free span needs fresh contacts even at stationary anchors.
    w.engine
        .sim
        .soft_bodies
        .get_mut(band)
        .unwrap()
        .set_particle_velocity(2, rapier3d_f64::prelude::Vector::X);
    w.set_fidelity(SimFidelity::performance());
    w.step(0.001, true);
    assert_eq!(w.engine.pending_dt_s, 0.);
    let count = w.engine.sim.colliders.len();
    use crate::spec::{PhysicsDetail, PhysicsQuality, PhysicsResolution};
    let custom = SimFidelity {
        resolution: Some(PhysicsResolution {
            contacts: PhysicsDetail::High,
            bands: PhysicsDetail::Low,
            solver: PhysicsDetail::Ultra,
        }),
        ..Default::default()
    };
    for quality in PhysicsQuality::ALL
        .map(|quality| SimFidelity {
            quality,
            ..Default::default()
        })
        .into_iter()
        .chain([custom])
    {
        let old = samples(&w);
        let ends = |p: &[[f32; 3]]| [p[0], p[p.len() / 2 - 1], p[p.len() / 2], p[p.len() - 1]];
        w.set_fidelity(quality);
        assert_eq!(
            w.engine.sim.integration_parameters.num_solver_iterations,
            quality.resolution().solver_iterations()
        );
        let points = samples(&w);
        assert_eq!(points.len(), 2 * (quality.band_segments() + 1));
        assert_eq!(ends(&points), ends(&old));
        assert_eq!(w.engine.sim.colliders.len(), count);
        w.reset_pose(0., 0., 0.).unwrap();
        assert_eq!(w.engine.sim.colliders.len(), count);
        assert_eq!(w.engine.sim.soft_bodies.len(), 1);
        w.step(0.012, true);
        assert!(samples(&w).iter().flatten().all(|v| v.is_finite()));
    }
}

#[test]
fn robot_reset_preserves_play_while_field_reset_rewinds_it() {
    let start = (0., -1.2, 0.);
    let mut world = PhysicsWorld::new(drivetrain(), "override_match", start, 1).unwrap();
    let positions = |w: &PhysicsWorld| w.pieces.iter().map(|p| p.pos_m).collect::<Vec<_>>();
    let initial = positions(&world);
    // Disturb a starting piece, as the undisturbed field starts at rest.
    let piece = world.engine.pieces[0];
    world.engine.sim.bodies[piece].set_linvel(rapier3d_f64::prelude::Vector::Z, true);
    world.step(0.5, true);
    world.finish_step();
    let played = positions(&world);
    assert_ne!(played, initial);
    let time = world.sim_time_s;
    let count = world.engine.sim.bodies.len();
    let handles = world.engine.pieces.clone();
    world.reset_pose(0.25, -1.2, 0.).unwrap();
    assert_eq!(positions(&world), played);
    assert_eq!(world.engine.pieces, handles);
    assert_eq!(world.engine.sim.bodies.len(), count);
    assert_eq!(world.sim_time_s, time);
    assert!((world.chassis.x_m - 0.25).abs() < 1e-9);
    world.step(0.01, true);
    assert!(world.evaluate_score().is_some());
    world.reset_world(start).unwrap();
    assert_eq!(positions(&world), initial);
    assert_eq!(world.sim_time_s, 0.);
}

#[test]
fn fast_rotating_links_refresh_contacts_before_another_motor_tick() {
    use rapier3d_f64::prelude::Vector;
    let mut robot = drivetrain();
    robot.physics.fidelity = SimFidelity::performance();
    let mut w = PhysicsWorld::new(robot, "empty", (0., 0., 0.), 1).unwrap();
    let wheel = &w.robot_physics.wheel_colliders[0];
    let body = &mut w.engine.sim.bodies[wheel.body];
    body.set_angvel(Vector::X * 30., true);
    w.step(0.001, true);
    assert_eq!(w.engine.pending_dt_s, 0.);
    assert_eq!(w.sim_time_s, 0.001);
}

#[test]
fn steady_motion_keeps_performance_cadence_and_shoves_flush_pending_time() {
    use rapier3d_f64::prelude::Vector;
    let mut robot = drivetrain();
    robot.physics.fidelity = SimFidelity::performance();
    let mut w = PhysicsWorld::new(robot, "empty", (0., 0., 0.), 1).unwrap();
    w.step(0.004, true);
    for &h in w.robot_physics.links.values() {
        let body = &mut w.engine.sim.bodies[h];
        assert!(body.soft_ccd_prediction() > 0.);
        body.set_linvel(Vector::Y, true);
    }
    w.step(0.003, true);
    assert!((w.engine.pending_dt_s - 0.003).abs() < 1e-12);
    w.apply_chassis_impulse_world([10., 0., 0.]);
    assert_eq!(w.engine.pending_dt_s, 0.);
    w.step(0.001, true);
    assert_eq!(w.engine.pending_dt_s, 0.);
    w.set_fidelity(SimFidelity::ultra());
    assert!(w.engine.sim.integration_parameters.max_ccd_substeps > 0);
    assert_eq!(
        w.engine.sim.bodies[w.robot_physics.chassis].soft_ccd_prediction(),
        0.
    );
}

#[test]
fn a_rejected_start_or_reset_never_pushes_the_robot_out_of_a_goal() {
    let center = (0., 0., 0.);
    let result = PhysicsWorld::new(drivetrain(), "override_match", center, 1);
    assert!(matches!(result, Err(crate::SpecError::Validation(e)) if e.contains("goal")));
    let mut w = PhysicsWorld::new(drivetrain(), "override_match", (0., -1.2, 0.), 1).unwrap();
    w.step(0.01, true);
    let before = (w.sim_time_s, w.chassis.y_m, w.robot_physics.chassis);
    assert!(w.reset_pose(0., 0., 0.).is_err());
    assert!(w.reset_world(center).is_err());
    assert_eq!(
        before,
        (w.sim_time_s, w.chassis.y_m, w.robot_physics.chassis)
    );
}

#[test]
fn disabled_switch_inhibits_actuation_for_every_selection_and_connection() {
    use crate::{competition::Snapshot, motor::MotorControlMode};
    let mut world = PhysicsWorld::new(drivetrain(), "empty", (0., 0., 0.), 1).unwrap();
    let port = usize::from(world.robot.motors[0].port - 1);
    for flags in 0..16 {
        world.set_competition(Snapshot::from_flags(flags));
        let motor = &mut world.motors[port];
        motor.mode = MotorControlMode::Voltage;
        motor.target_voltage_mv = motor.voltage_limit_mv;
        world.step(0.001, false);
        let motor = &world.motors[port];
        assert_eq!(motor.target_voltage_mv == 0, flags & 1 != 0);
        assert_eq!(world.truth_snapshot(0).competition.flags, flags);
    }
}
