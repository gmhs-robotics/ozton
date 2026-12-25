//! A vertical carriage on a rail. A line runs up from the chassis, around
//! a fixed sheave, then back down to the load.
mod cascade;
mod release;

use rapier3d_f64::prelude::RigidBodyType;
use serde_json::json;

use super::*;
use crate::{CadConnector, CadModelSpec, components::mechanical::cable::*};

fn lift(length_m: f64) -> SimRobotSpec {
    let mut spec = build_geared_drivetrain(WheelSurfaceKind::Omni, BatteryModelSpec::default());
    let mut stage = spec.bodies[1].clone();
    stage.id = "stage".into();
    stage.mass_kg = 1.0;
    stage.initial_pos_local_m = [0.0, 0.0, 0.3];
    spec.bodies.push(stage);
    let anchors = [
        ("base", "chassis", -0.02, 0.1),
        ("in", "chassis", -0.02, 0.5),
        ("out", "chassis", 0.0, 0.5),
        ("load", "stage", 0.0, 0.0),
        ("bottom", "chassis", 0.0, 0.1),
    ];
    spec.cad = Some(CadModelSpec {
        glb_path: "lift.glb".into(),
        metres_per_unit: 1.0,
        translation_m: [0.0; 3],
        rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
        body_occurrences: BTreeMap::new(),
        component_occurrences: BTreeMap::new(),
        onshape_assembly: None,
        connectors: anchors
            .into_iter()
            .map(|(id, body, x, z)| CadConnector {
                id: id.into(),
                name: id.into(),
                owner: body.into(),
                body_id: body.into(),
                position_body_m: [x, 0.0, z],
            })
            .collect(),
    });
    spec.components.slides.insert(
        "rail".into(),
        LinearSlide {
            lower: "bottom".into(),
            upper: "out".into(),
            carriage: "load".into(),
        },
    );
    spec.components.cables.insert(
        "lift".into(),
        serde_json::from_value(json!({
            "start":"base","end":"load","length_m":length_m,
            "pulleys":[{"entry":"in","exit":"out","wrap_m":0.03}]
        }))
        .unwrap(),
    );
    spec
}

fn world(spec: SimRobotSpec) -> PhysicsWorld {
    let mut w = PhysicsWorld::new(spec, "empty", (0.0, 0.0, 0.0), 1).unwrap();
    let chassis = w.robot_physics.chassis;
    w.engine.sim.bodies[chassis].set_body_type(RigidBodyType::Fixed, true);
    w
}

fn height(w: &PhysicsWorld) -> f64 {
    w.engine.sim.bodies[w.robot_physics.links["stage"]]
        .translation()
        .z
}

#[test]
fn gravity_takes_up_slack_but_a_dropped_line_loses_the_load() {
    let mut spec = lift(0.65);
    let mut held = world(spec.clone());
    spec.components.cables.get_mut("lift").unwrap().pulleys[0].release = Some(Release {
        slack_m: 0.01,
        duration_s: 0.01,
    });
    let mut dropped = world(spec);
    for w in [&mut held, &mut dropped] {
        w.step(0.005, true);
        let line = &w.cable_states()["lift"];
        assert!(line.derailed.is_empty());
        assert_eq!(line.tension_n, 0.0);
        assert!((line.slack_m - 0.02).abs() < 0.001);
        w.step(0.25, true);
    }
    assert!(height(&held) > 0.24);
    assert!((height(&dropped) - 0.1).abs() < 0.002);
    let failed = &dropped.cable_states()["lift"];
    assert_eq!(failed.derailed, [1]);
    assert!(failed.slack_m > 0.6);
    assert_eq!(failed.tension_n, 0.0);
    dropped.reset_world((0.0, 0.0, 0.0));
    dropped.step(0.001, true);
    assert!(dropped.cable_states()["lift"].derailed.is_empty());
}

#[test]
fn band_reduces_line_load_even_when_disabled() {
    let mut spec = lift(0.625);
    let mut bare = world(spec.clone());
    spec.components.rubber_bands.insert(
        "assist".into(),
        serde_json::from_value(json!({
            "anchors":["out","load"],
            "tension_curve":[{"spacing_m":0.1,"tension_n":0.0},{"spacing_m":0.2,"tension_n":5.0}]
        }))
        .unwrap(),
    );
    let mut assisted = world(spec);
    bare.step(0.03, true);
    assisted.step(0.03, true);
    assert!(height(&assisted) > height(&bare));
    assert!(assisted.cable_states()["lift"].tension_n < bare.cable_states()["lift"].tension_n);
}

#[test]
fn moving_pulley_uses_both_spans_and_custom_line_can_snap() {
    let mut spec = lift(0.39);
    let line = spec.components.cables.get_mut("lift").unwrap();
    line.start = "in".into();
    line.end = "out".into();
    line.pulleys = vec![Pulley {
        entry: "load".into(),
        ..Default::default()
    }];
    line.rope = Rope::Custom {
        diameter_m: 0.001,
        young_modulus_pa: 1e9,
        breaking_force_n: 100.0,
    };
    let mut w = world(spec.clone());
    w.step(0.0005, true);
    let line = &w.cable_states()["lift"];
    assert!((line.path_m - (0.2 + 0.2_f64.hypot(0.02))).abs() < 1e-9);
    let v = w.engine.sim.bodies[w.robot_physics.links["stage"]].linvel();
    assert!((v.z / 0.0005 + 9.81 - 2.0 * line.tension_n).abs() < 0.3);
    let mut broken = world({
        spec.components.cables.get_mut("lift").unwrap().length_m = 0.2;
        spec
    });
    broken.step(0.1, true);
    assert!(broken.cable_states()["lift"].broken);
    assert_eq!(broken.cable_states()["lift"].tension_n, 0.0);
}

#[test]
fn winch_backdrives_and_reverses() {
    for reverse in [false, true] {
        let mut spec = lift(0.625);
        spec.components.cables.get_mut("lift").unwrap().winch = Some(Winch {
            joint: "left_motor_rev".into(),
            radius_m: 0.015,
            reverse,
        });
        let mut w = world(spec);
        w.step(0.01, true);
        let joint = w.joints.iter().find(|j| j.id == "left_motor_rev").unwrap();
        assert!(if reverse {
            joint.position > 0.0
        } else {
            joint.position < 0.0
        });
    }
}

#[test]
fn invalid_routes_fail_before_installation() {
    let spec = lift(0.63);
    assert_eq!(
        spec.components,
        serde_json::from_value(serde_json::to_value(&spec.components).unwrap()).unwrap()
    );
    for edit in [
        |c: &mut Cable| c.start = "missing".into(),
        |c: &mut Cable| c.length_m = 0.0,
        |c: &mut Cable| c.pulleys[0].wrap_m = 0.001,
        |c: &mut Cable| c.pulleys[0].release = Some(Release::default()),
        |c: &mut Cable| c.winch = Some(Winch::default()),
        |c: &mut Cable| {
            c.rope = Rope::Custom {
                diameter_m: 0.0,
                young_modulus_pa: 1e9,
                breaking_force_n: 70.0,
            }
        },
    ] {
        let mut bad = spec.clone();
        edit(bad.components.cables.get_mut("lift").unwrap());
        assert!(bad.validate().is_err());
    }
}
