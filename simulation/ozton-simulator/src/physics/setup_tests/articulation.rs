use super::*;

#[test]
fn only_the_meshing_gears_get_a_contact_exception() {
    use rapier3d_f64::prelude::Vector;

    let mut robot = drivetrain();
    let template = robot
        .bodies
        .iter()
        .flat_map(|b| &b.colliders)
        .next()
        .unwrap()
        .clone();
    let relation = &robot.couplings[0];
    let slots = [relation.joint_a, relation.joint_b].map(|index| {
        let joint = &robot.joints[index];
        let id = &joint.id;
        let gear = robot
            .components
            .gears
            .values()
            .find(|g| g.joint_id == *id)
            .unwrap();
        assert!(!gear.occurrence.is_empty());
        let body = robot
            .bodies
            .iter_mut()
            .find(|b| b.id == joint.child_body)
            .unwrap();
        let pose = world::pose(body.initial_pos_local_m, body.initial_quat_xyzw);
        let index = body.colliders.len();
        // Overlap both gear envelopes and a second pair of cylindrical parts.
        for (height, occurrence) in [(0.4, gear.occurrence.clone()), (0.5, vec![id.clone()])] {
            body.colliders.push(crate::ColliderSpec {
                shape: ColliderShape::Cylinder {
                    half_height_m: 0.01,
                    radius_m: 0.02,
                },
                surface: ColliderSurface::Standard,
                local_pos_m: pose.inverse_transform_point(Vector::Z * height).to_array(),
                occurrence,
                ..template.clone()
            });
        }
        (body.id.clone(), index)
    });
    let w = PhysicsWorld::new(robot, "empty", (0., 0., 0.), 1).unwrap();
    let physics = &w.robot_physics;
    let pair = |offset: usize| {
        slots
            .each_ref()
            .map(|(id, i)| w.engine.sim.bodies[physics.links[id]].colliders()[i + offset])
    };
    let [a, b] = pair(0);
    assert!(physics.fits.contains(a, b));
    let [x, y] = pair(1);
    assert!(!physics.fits.contains(x, y));
    let mut chain = w.robot.clone();
    chain.couplings[0].tension_radius_m = Some(0.02);
    let fits = interfaces::Fits::build(&w.engine.sim, &chain, &physics.links, &physics.colliders);
    assert!(!fits.contains(a, b));
}

#[test]
fn bad_hull_identifies_body_and_occurrence() {
    let mut robot = drivetrain();
    let body = &mut robot.bodies[0];
    let id = body.id.clone();
    body.colliders[0].occurrence = vec!["failed-section".into()];
    body.colliders[0].shape = ColliderShape::ConvexPoints {
        points_m: vec![[0.; 3], [0.001, 0., 0.], [0.002, 0., 0.]],
    };
    let error = robot.validate().unwrap_err().to_string();
    assert!(
        error.contains(&id) && error.contains("failed-section"),
        "{error}"
    );
}

#[test]
fn rigid_ratios_survive_multiple_turns_braking_and_reverse() {
    let mut robot = drivetrain();
    robot.physics.fidelity = SimFidelity::performance();
    let groups = robot.transmission().groups().unwrap();
    let mut world = PhysicsWorld::new(robot, "empty", (0., 0., 0.), 1).unwrap();
    assert_eq!(world.robot_physics.trees.len(), 1);
    let mut speeds = Vec::new();
    for (sign, duration) in [(1, 0.75), (0, 0.25), (-1, 0.75)] {
        for m in &world.robot.motors {
            let motor = &mut world.motors[usize::from(m.port - 1)];
            motor.mode = crate::motor::MotorControlMode::Voltage;
            motor.brake_mode = crate::motor::MotorBrakeMode::Brake;
            motor.target_voltage_mv = sign * motor.voltage_limit_mv;
        }
        world.step(duration, false);
        world.finish_step();
        let joint = &world.joints[0];
        if sign == 1 {
            assert!(
                joint.position.abs() > 2. * std::f64::consts::TAU,
                "{joint:?}"
            );
        }
        speeds.push(joint.velocity);
        for group in &groups {
            let theta = world.joints[group[0].index].position;
            for j in group {
                let error = world.joints[j.index].position - theta * j.ratio;
                assert!(
                    error.abs() < 0.01,
                    "shaft {} missed by {error} rad",
                    j.index
                );
            }
        }
    }
    assert!(
        speeds[0] * speeds[2] < 0. && speeds[1].abs() < speeds[0].abs(),
        "{speeds:?}"
    );
}

#[test]
fn restitution_follows_source_indices_across_an_omitted_proxy() {
    let mut spec = drivetrain();
    let body = spec.bodies.iter_mut().find(|body| body.is_chassis).unwrap();
    body.colliders[0].restitution = 0.17;
    body.colliders[1].restitution = 0.25;
    body.colliders[2].restitution = 0.33;
    let mut w = PhysicsWorld::new(spec, "empty", (0., 0., 0.), 1).unwrap();
    let bindings = &mut w.robot_physics.colliders;
    let i = bindings
        .iter()
        .position(|(_, b, _)| w.robot.bodies[*b].is_chassis)
        .unwrap();
    // Reproduce a chain proxy present only in the source list. Removing
    // a Rapier handle can also reorder the body's own collider list.
    let (omitted, _, _) = bindings.remove(i);
    w.engine.sim.remove_collider(omitted).unwrap();
    let (custom, default) = (bindings[i].0, bindings[i + 1].0);
    assert_eq!(w.engine.sim.colliders[custom].restitution(), 0.25);
    assert_eq!(w.engine.sim.colliders[default].restitution(), 0.33);
    w.set_fidelity(SimFidelity::performance());
    assert_eq!(w.engine.sim.colliders[custom].restitution(), 0.25);
    assert_eq!(w.engine.sim.colliders[default].restitution(), 0.33);
}

#[test]
fn external_impulse_backdrives_a_disabled_rigid_train() {
    let mut w = PhysicsWorld::new(drivetrain(), "empty", (0., 0., 0.), 1).unwrap();
    w.step(0.1, true);
    let start = w.joints[0].position;
    w.apply_chassis_impulse_world([0., w.robot.physics.mass_kg * 0.5, 0.]);
    w.step(0.08, true);
    assert!(w.chassis.y_m > 0.005);
    assert!((w.joints[0].position - start).abs() > 0.01);
    assert!(
        w.motors
            .iter()
            .all(|m| m.current_a == 0. && m.applied_voltage_v == 0.)
    );
}

#[test]
fn clearance_impulse_is_independent_of_device_tick_subdivision() {
    let mut robot = drivetrain();
    robot.couplings[0].half_gap_rad = 0.002;
    let joint = robot.couplings[0].joint_b;
    let solve = |ticks: usize| {
        let mut world = PhysicsWorld::new(robot.clone(), "empty", (0., 0., 0.), 1).unwrap();
        world.joints[joint].position = 0.002;
        world.joints[joint].velocity = 10.;
        world.sync_mechanical_encoders();
        for _ in 0..ticks {
            world.step_mechanics(0.002 / ticks as f64);
        }
        world.load_shafts(0.002);
        let hinge = world.robot_physics.hinges[joint].as_ref().unwrap();
        world.engine.sim.bodies[hinge.child].user_torque()
    };
    let torque = solve(1);
    assert!(torque.length() > 1e-9);
    for ticks in [2, 4] {
        assert!((solve(ticks) - torque).length() < 1e-9);
    }
}

fn coupled_flex_rig() -> crate::SimRobotSpec {
    use serde_json::json;
    let half = std::f64::consts::FRAC_1_SQRT_2;
    let mut spec: crate::SimRobotSpec = serde_json::from_value(json!({
        "name": "coupled_flex",
        "brain": {},
        "battery": {},
        "bodies": [
            {
                "id": "base",
                "name": "base",
                "is_chassis": true,
                "mass_kg": 10.0,
                "colliders": [{
                    "local_pos_m": [0.0, 0.0, 0.02],
                    "shape": {"shape": "box", "half_extents_m": [0.15, 0.15, 0.02]}
                }]
            },
            {
                "id": "idler_roller",
                "name": "idler_roller",
                "mass_kg": 0.05,
                "inertia_diag_kg_m2": [1.5e-5, 1.5e-5, 1.5e-5],
                "initial_pos_local_m": [0.0, 0.0, 0.12],
                "colliders": [{
                    "local_pos_m": [0.0, 0.0, 0.0],
                    "local_quat_xyzw": [0.0, 0.0, half, half],
                    "shape": {"shape": "cylinder", "radius_m": 0.0206375, "half_height_m": 0.00635},
                    "occurrence": ["idler_flex"]
                }]
            },
            {
                "id": "driven_roller",
                "name": "driven_roller",
                "mass_kg": 0.05,
                "inertia_diag_kg_m2": [1.5e-5, 1.5e-5, 1.5e-5],
                "initial_pos_local_m": [0.0, 0.0, 0.22],
                "colliders": [{
                    "local_pos_m": [0.0, 0.0, 0.0],
                    "local_quat_xyzw": [0.0, 0.0, half, half],
                    "shape": {"shape": "cylinder", "radius_m": 0.0206375, "half_height_m": 0.00635},
                    "occurrence": ["driven_flex"]
                }]
            }
        ],
        "joints": [
            {
                "id": "idler_joint",
                "name": "idler_joint",
                "parent_body": "base",
                "child_body": "idler_roller",
                "kind": {"kind": "revolute", "axis": [1.0, 0.0, 0.0]},
                "parent_anchor_m": [0.0, 0.0, 0.12],
                "child_anchor_m": [0.0, 0.0, 0.0]
            },
            {
                "id": "driven_joint",
                "name": "driven_joint",
                "parent_body": "base",
                "child_body": "driven_roller",
                "kind": {"kind": "revolute", "axis": [1.0, 0.0, 0.0]},
                "parent_anchor_m": [0.0, 0.0, 0.22],
                "child_anchor_m": [0.0, 0.0, 0.0]
            }
        ],
        "couplings": [{
            "joint_a": 0,
            "joint_b": 1,
            "ratio": -1.0,
            "efficiency": 1.0,
            "half_gap_rad": 0.0
        }],
        "motors": [{
            "id": "drive_motor",
            "name": "drive_motor",
            "port": 1,
            "gearset": "exp",
            "joint_id": "driven_joint"
        }]
    }))
    .unwrap();
    spec.components.flex_wheels.insert(
        "idler_flex".into(),
        crate::components::wheel::FlexWheel {
            shore_a: 30,
            rubber_volume_m3: Some(8.67e-6),
            pads: None,
        },
    );
    spec.components.flex_wheels.insert(
        "driven_flex".into(),
        crate::components::wheel::FlexWheel {
            shore_a: 30,
            rubber_volume_m3: Some(8.67e-6),
            pads: None,
        },
    );
    spec.components
        .motors
        .entry("drive_motor".into())
        .or_default()
        .friction_current_a = Some(0.2);
    spec
}

#[test]
fn coupled_flex_roller_holds_below_stiction_and_backdrives_in_sync_above() {
    use rapier3d_f64::prelude::{ColliderBuilder, RigidBodyBuilder, Vector};

    let run = |tangential_force_n: f64| {
        let mut world = PhysicsWorld::new(coupled_flex_rig(), "empty", (0., 0., 0.), 1).unwrap();
        // Seat a light block gently into the unmotorized idler flex wheel, then apply tangential load.
        let (block, _) = world.engine.sim.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(0.0, 0.030, 0.12))
                .gravity_scale(0.0)
                .lock_rotations(),
            // With 4 N of normal force the aluminum default slips before
            // transmitting 4 N. Use the measured silicone/ABS interface.
            contact_materials::collider_material(
                ColliderBuilder::cuboid(0.02, 0.01, 0.02).mass(0.05),
                0,
                crate::materials::ContactMaterial::ABS,
                false,
            ),
        );
        let tick = PHYSICS_TICK.as_secs_f64();
        for step in 0..200 {
            let body = &mut world.engine.sim.bodies[block];
            body.reset_forces(true);
            let fz = if step >= 50 { tangential_force_n } else { 0.0 };
            body.add_force(Vector::new(0.0, -4.0, fz), true);
            world.step(tick, true);
        }
        world.finish_step();
        (
            world.joints[0].position,
            world.joints[1].position,
            world.joints[0].velocity,
            world.joints[1].velocity,
        )
    };

    // Motor friction torque is ~0.04 Nm (0.2 A * 0.2 Nm/A); at r = 0.0206 m, breakaway is ~1.94 N.
    // A 0.5 N tangential push (~0.01 Nm, well below stiction) must not ratchet or desync the idler.
    let (p0, p1, v0, v1) = run(0.5);
    assert!(p0.abs() < 1e-3, "idler ratcheted below stiction: {p0}");
    assert!(
        p1.abs() < 1e-3,
        "motor shaft ratcheted below stiction: {p1}"
    );
    assert!(
        (v0 + v1).abs() < 1e-3,
        "coupled rollers desynced during flex contact: v0={v0}, v1={v1}"
    );

    // A 4.0 N tangential push (~0.08 Nm, well above stiction) must backdrive both shafts in sync.
    let (p0, p1, v0, v1) = run(4.0);
    assert!(
        p0.abs() > 0.02 && p1.abs() > 0.02,
        "expected backdrive above stiction: p0={p0}, p1={p1}"
    );
    assert!(
        (p0 + p1).abs() < 0.01,
        "coupled rollers drifted out of ratio: p0={p0}, p1={p1}"
    );
    assert!(
        (v0 + v1).abs() < 0.1,
        "coupled roller speeds diverged: v0={v0}, v1={v1}"
    );
}

#[test]
fn only_flex_trains_move_bearing_friction_to_the_motor_shaft() {
    for flex in [false, true] {
        let mut rig = coupled_flex_rig();
        if !flex {
            rig.components.flex_wheels.clear();
        }
        let mut world = PhysicsWorld::new(rig, "empty", (0., 0., 0.), 1).unwrap();
        let mut fidelity = world.robot.physics.fidelity;
        for enabled in [true, false, true] {
            fidelity.drag_and_stiction = enabled;
            world.set_fidelity(fidelity);
            let friction = |index: usize| {
                let link = world.robot_physics.hinges[index]
                    .as_ref()
                    .unwrap()
                    .native
                    .unwrap();
                let body = &world.engine.sim.multibody_joints[link.multibody];
                body.frictions()[body.link(link.id).unwrap().assembly_id()]
            };
            let torque = if enabled {
                world.motors[0].friction_torque_nm()
            } else {
                0.
            };
            assert_eq!(friction(0), if flex { 0. } else { torque });
            assert_eq!(friction(1), if flex { torque } else { 0. });
        }
    }
}
