use rapier3d_f64::prelude::Vector;
use serde_json::json;

use super::{
    Cable, CablePath, Pull, Winding,
    route::{connector, support},
};
use crate::SimRobotSpec;

// The tie belongs to the mount. The barrel and flange are on the revolute child.
pub(super) fn fixture() -> SimRobotSpec {
    let rim: Vec<_> = (0..12)
        .map(|i| {
            let (s, c) = (i as f64 * std::f64::consts::TAU / 12.).sin_cos();
            [c, s, 0.]
        })
        .collect();
    serde_json::from_value(json!({
        "name":"rig",
        "cad":{"glb_path":"", "connectors":[
            {"id":"hole","name":"hole","owner":"","body_id":"mount","position_body_m":[0,-0.8,0]},
            {"id":"top","name":"top","owner":"","body_id":"mount","position_body_m":[0,5,0]},
            {"id":"bottom","name":"bottom","owner":"","body_id":"mount","position_body_m":[0,-5,0]},
            {"id":"peg","name":"peg","owner":"","body_id":"mount","position_body_m":[0,3,0]}
        ]},
        "bodies":[
            {"id":"mount","name":"mount","mass_kg":1,"is_chassis":true,"colliders":[
                {"local_pos_m":[0,3,0],"shape":{"shape":"cylinder","radius_m":0.5,"half_height_m":1}}
            ]},
            {"id":"spool","name":"spool","mass_kg":1,"colliders":[
                {"local_pos_m":[0,0,0],"occurrence":["drum"],"shape":{"shape":"convex_points","points_m":&rim[..6]}},
                {"local_pos_m":[0,0,0],"occurrence":["drum"],"shape":{"shape":"convex_points","points_m":&rim[6..]}},
                {"local_pos_m":[0,0,1],"occurrence":["flange"],"shape":{"shape":"cylinder","radius_m":2,"half_height_m":0.1}}
            ]}
        ],
        "joints":[{"id":"spin","name":"spin","parent_body":"mount","child_body":"spool",
            "kind":{"kind":"revolute","axis":[0,0,1]},"parent_anchor_m":[0,0,0],"child_anchor_m":[0,0,0]}]
    })).unwrap()
}

#[test]
fn a_lost_tangent_can_recover_but_overload_breaks_the_line() {
    use std::collections::BTreeMap;

    use rapier3d_f64::prelude::{RigidBodyBuilder, RigidBodySet};

    let spec = fixture();
    let mut cable = Cable {
        selected_only: true,
        start: "hole".into(),
        end: "top".into(),
        ..Default::default()
    };
    cable.length_m = cable.initial_path_m(&spec).unwrap();
    let mut bodies = RigidBodySet::new();
    let mount = bodies.insert(RigidBodyBuilder::fixed());
    let spool = bodies.insert(RigidBodyBuilder::fixed());
    let links = BTreeMap::from([("mount".into(), mount), ("spool".into(), spool)]);
    let mut line = super::InstalledCable::new(&cable, &spec, &links);
    let mut at = |offset| {
        bodies[spool].set_translation(Vector::Y * offset, true);
        line.update_tension(&bodies, 0.001);
        line.state.clone()
    };
    let loaded = at(-0.1);
    assert!(loaded.tension_n > 0.);
    // The endpoint passes inside the drum, where no tangent exists.
    let invalid = at(5.);
    assert!(!invalid.broken);
    assert!(invalid.unresolved);
    assert_eq!(invalid.tension_n, 0.);
    assert_eq!(at(-0.1), loaded);
    assert!(at(-10.).broken);
    assert!(at(0.).broken);
}

#[test]
fn both_ends_use_the_barrel_and_keep_the_drawn_side_on_reload() {
    let spec = fixture();
    let profile = support(&spec, connector(&spec, "hole").unwrap()).unwrap();
    assert_eq!(profile.occurrence, ["drum"]);
    assert!((profile.radius_m - 1.).abs() < 1e-10);
    for side in [-1., 1.] {
        for (start, end) in [("hole", "top"), ("top", "hole")] {
            let mut pull = Pull::new(&spec, &[start.into(), end.into()], start).unwrap();
            pull.move_to([side * 2., 0., 0.]);
            pull.move_to([side * 2., if start == "hole" { 2. } else { -2. }, 0.]);
            pull.move_to(if start == "hole" {
                [0., 5., 0.]
            } else {
                [0., -2., 0.]
            });
            let cable = pull.finish(&spec, end).unwrap();
            let restored: Cable =
                serde_json::from_str(&serde_json::to_string(&cable).unwrap()).unwrap();
            let path = CablePath::new(&restored, &spec).unwrap();
            let r = 1. + cable.rope.properties().0 * 0.5;
            let expected = (25. - r * r).sqrt() + r * (std::f64::consts::PI - (r / 5.).acos());
            assert!((restored.length_m - expected).abs() < 1e-10);
            let mut count = 0;
            path.segments(
                |_| None,
                |a, b| {
                    count += 1;
                    for p in [a, b] {
                        assert!(p[0] * side >= -1e-9);
                        assert!(Vector::from(p).length() >= r - 1e-9);
                    }
                },
            )
            .unwrap();
            assert!(count > 2);
        }
    }
}

#[test]
fn visible_hole_needs_no_loop_in_either_direction() {
    let spec = fixture();
    for (start, end) in [("hole", "bottom"), ("bottom", "hole")] {
        let mut pull = Pull::new(&spec, &[start.into(), end.into()], start).unwrap();
        let cable = pull.finish(&spec, end).unwrap();
        assert!((cable.length_m - (4. - cable.rope.properties().0 * 0.5)).abs() < 1e-10);
    }
}

#[test]
fn approaching_a_centered_end_from_behind_keeps_its_wrap() {
    let spec = fixture();
    let mut pull = Pull::new(&spec, &["hole".into(), "peg".into(), "top".into()], "hole").unwrap();
    for p in [
        [2., 0., 0.],
        [1., 4., 0.],
        [1., 6., 0.],
        [0., 6., 0.],
        [-1., 6., 0.],
        [-1., 4., 0.],
        [0., 3.6, 0.],
    ] {
        pull.move_to(p);
    }
    let cable = pull.finish(&spec, "peg").unwrap();
    assert_eq!(cable.start_tie.unwrap().winding, Some(Winding::Positive));
    assert!(cable.end_tie.is_some());
    assert!(cable.pulleys.is_empty());
}

#[test]
fn start_arc_does_not_count_as_an_intermediate_contact() {
    let spec = fixture();
    let mut pull = Pull::new(&spec, &["hole".into(), "peg".into(), "top".into()], "hole").unwrap();
    pull.move_to([2., 0., 0.]);
    pull.move_to([1., 5., 0.]);
    let cable = pull.finish(&spec, "top").unwrap();
    assert_eq!(cable.pulleys.len(), 1);
    assert_eq!(cable.pulleys[0].entry, "peg");
    assert!(cable.start_tie.is_some());
    assert!(cable.initial_path_m(&spec).is_ok());
}

#[test]
fn a_connector_on_the_rotor_uses_the_section_between_vertex_rings() {
    let mut spec = fixture();
    let c = &mut spec.cad.as_mut().unwrap().connectors[0];
    c.body_id = "spool".into();
    for col in &mut spec.bodies[1].colliders {
        if let crate::ColliderShape::ConvexPoints { points_m } = &mut col.shape {
            *points_m = points_m
                .iter()
                .flat_map(|&[x, y, _]| [[x, y, -0.4], [x, y, 0.4]])
                .collect();
        }
    }
    let p = support(&spec, connector(&spec, "hole").unwrap()).unwrap();
    assert!((p.radius_m - 1.).abs() < 1e-10);
}

#[test]
fn previous_drawings_use_the_profile_without_rewriting_manual_point_routes() {
    let spec = fixture();
    let mut cable = Cable {
        start: "hole".into(),
        end: "top".into(),
        ..Default::default()
    };
    assert!((cable.initial_path_m(&spec).unwrap() - 5.8).abs() < 1e-10);
    cable.selected_only = true;
    let r = 1. + cable.rope.properties().0 * 0.5;
    let expected = (25. - r * r).sqrt() + r * (std::f64::consts::PI - (r / 5.).acos());
    assert!((cable.initial_path_m(&spec).unwrap() - expected).abs() < 1e-10);
}
