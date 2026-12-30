use ozton_robot_model::{CadConnector, components::mechanical::cable::LinearSlide};

use super::*;

#[test]
fn observed_carriage_moves_the_physical_slide() {
    let mut robot = drivetrain();
    let mut carriage = robot.bodies.iter().find(|b| !b.is_chassis).unwrap().clone();
    let base = robot.bodies.iter().find(|b| b.is_chassis).unwrap();
    carriage.id = "carriage".into();
    carriage.initial_pos_local_m = base.initial_pos_local_m;
    carriage.initial_pos_local_m[2] += 1.;
    carriage.initial_quat_xyzw = base.initial_quat_xyzw;
    let support = base.id.clone();
    let origin = glam::DQuat::from_array(base.initial_quat_xyzw).inverse() * glam::DVec3::Z;
    robot.bodies.push(carriage);
    let cad = robot.cad.as_mut().unwrap();
    for (id, body, position) in [
        ("low", support.as_str(), origin * 0.9),
        ("high", &support, origin * 1.1),
        ("pin", "carriage", glam::DVec3::ZERO),
    ] {
        cad.connectors.push(CadConnector {
            id: id.into(),
            name: id.into(),
            owner: body.into(),
            body_id: body.into(),
            position_body_m: position.to_array(),
        });
    }
    robot.components.slides.insert(
        "rail".into(),
        LinearSlide {
            lower: "low".into(),
            upper: "high".into(),
            carriage: "pin".into(),
        },
    );
    let model = Reconstruction::new(&robot).unwrap();
    let mut world = ozton_simulator::PhysicsWorld::clamped(robot).unwrap();
    for i in 1..=20 {
        world
            .step_observed(0.001, &[], &[("rail".to_owned(), i as f64 * 0.0001)])
            .unwrap();
    }
    let mut coords = ozton_robot_model::components::ComponentProfiles::default();
    world.read_coordinates(&mut coords).unwrap();
    assert!((coords.start_slides_m["rail"] - 0.002).abs() < 0.0001);

    let mut raw = Vec::new();
    ozton_log::JointPosition {
        source: ozton_log::JointSource::Robot,
        name: "rail",
        unit: ozton_log::JointUnit::Metres,
        position: 0.002,
        velocity: None,
    }
    .encode(&mut raw, Duration::ZERO)
    .unwrap();
    let log = session([raw]);
    let sample = Query {
        session: Some(&log),
        model: Some(&model),
        ..Default::default()
    }
    .motion()
    .unwrap();
    assert_eq!(sample.value.axes["rail"], Origin::Measured);
    assert_eq!(sample.evidence.records[0].line, 1);
    let recorded = glam::Vec3::from_array(sample.value.bodies["carriage"].position_m);
    let physical = glam::Vec3::from_array(world.body_poses()["carriage"].position_m);
    assert!(recorded.distance(physical) < 0.0001);
}
