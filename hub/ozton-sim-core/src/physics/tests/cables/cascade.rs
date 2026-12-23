use super::*;

#[test]
fn driven_cascade_lifts_second_stage_twice_as_far_less_stretch() {
    let mut spec = lift(0.63);
    spec.connections.clear();
    spec.motors[0].gearset = MotorGearset::Green;
    spec.components.cables.get_mut("lift").unwrap().winch = Some(Winch {
        joint: "left_motor_rev".into(),
        radius_m: 0.01,
        reverse: false,
    });
    let mut tip = spec.bodies.last().unwrap().clone();
    tip.id = "tip".into();
    tip.initial_pos_local_m[2] = 0.25;
    spec.bodies.push(tip);
    let cad = spec.cad.as_mut().unwrap();
    for (id, body, x, z) in [
        ("rail_bottom", "stage", 0.0, -0.1),
        ("moving_in", "stage", -0.02, 0.15),
        ("moving_out", "stage", 0.0, 0.15),
        ("tip_pin", "tip", 0.0, 0.0),
    ] {
        cad.connectors.push(CadConnector {
            id: id.into(),
            name: id.into(),
            owner: body.into(),
            body_id: body.into(),
            position_body_m: [x, 0.0, z],
        });
    }
    spec.components.slides.insert(
        "nested".into(),
        LinearSlide {
            lower: "rail_bottom".into(),
            upper: "moving_out".into(),
            carriage: "tip_pin".into(),
        },
    );
    spec.components.cables.insert(
        "cascade".into(),
        serde_json::from_value(json!({
            "start":"base","end":"tip_pin","length_m":0.58,
            "pulleys":[{"entry":"moving_in","exit":"moving_out","wrap_m":0.03}]
        }))
        .unwrap(),
    );
    let mut w = world(spec);
    w.motors[0].mode = MotorControlMode::Voltage;
    w.motors[0].target_voltage_mv = 9000;
    w.step(0.55, false);
    let first = height(&w) - 0.3;
    let second = w.engine.sim.bodies[w.robot_physics.links["tip"]]
        .translation()
        .z
        - 0.25;
    let states = w.cable_states();
    assert!(first > 0.025, "{first}, {second}, {states:?}");
    let stretch = states["cascade"].path_m - 0.58;
    assert!(stretch > 0.0 && stretch < 0.015, "{states:?}");
    assert!((second + stretch - 2.0 * first).abs() < 0.001);
}
