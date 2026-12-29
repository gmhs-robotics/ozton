use std::{collections::BTreeMap, f64::consts::TAU};

use rapier3d_f64::prelude::*;

use super::{Cable, CablePath, InstalledCable, Pull, Winding, tie_tests::fixture};

fn tied(start: &str, end: &str, winding: Winding) -> Cable {
    let spec = fixture();
    let mut line = Cable {
        start: start.into(),
        end: end.into(),
        selected_only: true,
        ..Default::default()
    };
    let tie = super::Tie {
        radial: [0., -1., 0.],
        winding: Some(winding),
        wrap_rad: 0.,
    };
    if start == "hole" {
        line.start_tie = Some(tie);
    } else {
        line.end_tie = Some(tie);
    }
    line.length_m = line.initial_path_m(&spec).unwrap();
    line
}

#[test]
fn either_end_retains_turns_releases_and_rewinds_across_the_horizon() {
    let spec = fixture();
    for (a, b, dir) in [("hole", "top", 1.), ("top", "hole", -1.)] {
        for (side, sign) in [(Winding::Positive, 1.), (Winding::Negative, -1.)] {
            let cable = tied(a, b, side);
            let r = 1. + cable.rope.properties().0 * 0.5;
            let mut path = CablePath::new(&cable, &spec).unwrap();
            let mut sample = |n: i32| {
                let angle = -dir * sign * f64::from(n) * TAU / 64.;
                let pose = |i: usize| {
                    if path.bodies[i].0 == "spool" {
                        Pose::from_parts(Vector::ZERO, Rotation::from_rotation_z(angle))
                    } else {
                        Pose::IDENTITY
                    }
                };
                path.route.follow(pose).unwrap();
                path.route.visit(pose, |_, _, _, _| {}, |_| {}).unwrap()
            };
            for n in (0..=320).chain((0..320).rev()) {
                let expected = cable.length_m + r * f64::from(n) * TAU / 64.;
                assert!((sample(n) - expected).abs() < 1e-9, "{a} {side:?} {n}");
            }
            for n in 1..32 {
                sample(-n);
            }
            assert!((sample(-32) - (5. - r)).abs() < 1e-9);
            for n in 33..128 {
                sample(-n);
            }
            assert!((sample(-128) - cable.length_m - TAU * r).abs() < 1e-9);
        }
    }
}

#[test]
fn swept_pre_wraps_survive_save_and_reverse() {
    let spec = fixture();
    for sign in [-1., 1.] {
        let mut pull = Pull::new(&spec, &["hole".into(), "top".into()], "hole").unwrap();
        for n in 0..=160 {
            let (s, c) = (sign * f64::from(n) * TAU / 64.).sin_cos();
            pull.move_to([s * 2., -c * 2., 0.]);
        }
        let line = pull.finish(&spec, "top").unwrap();
        let restored: Cable = serde_json::from_str(&serde_json::to_string(&line).unwrap()).unwrap();
        let r = 1. + line.rope.properties().0 * 0.5;
        let expected = tied("hole", "top", Winding::Positive).length_m + 2. * TAU * r;
        assert!((restored.initial_path_m(&spec).unwrap() - expected).abs() < 1e-9);
    }
}

#[test]
fn shaft_reaction_is_tension_at_the_tangent_and_slack_transmits_none() {
    let spec = fixture();
    for (side, sign) in [(Winding::Positive, 1.), (Winding::Negative, -1.)] {
        let cable = tied("hole", "top", side);
        let mut sim = PhysicsWorld::default();
        let (mount, _) = sim.insert(RigidBodyBuilder::fixed(), ColliderBuilder::ball(0.1));
        let (spool, _) = sim.insert(
            RigidBodyBuilder::dynamic(),
            ColliderBuilder::ball(1.).mass(1.),
        );
        sim.bodies[spool].recompute_mass_properties_from_colliders(&sim.colliders);
        let links = BTreeMap::from([("mount".into(), mount), ("spool".into(), spool)]);
        let mut line = InstalledCable::new(&cable, &spec, &links);
        let dt = 0.001;
        for theta in [0.1, -0.1] {
            sim.bodies[spool].set_rotation(Rotation::from_rotation_z(theta * sign), true);
            line.update_tension(&sim.bodies, dt);
            let torque = line
                .loads()
                .find_map(|(h, _, torque)| (h == spool).then_some(torque.z));
            assert!(!line.state.broken);
            if theta > 0. {
                assert!(line.state.slack_m > 0.);
                assert_eq!(line.state.tension_n, 0.);
                assert_eq!(torque, None);
            } else {
                let radius = 1. + cable.rope.properties().0 * 0.5;
                assert!(line.state.tension_n > 0.);
                let torque = torque.unwrap();
                assert!((torque - sign * line.state.tension_n * radius).abs() < 1e-8);
            }
        }
    }
}

#[test]
fn editing_start_pose_carries_turns_without_changing_cut_length() {
    let mut spec = fixture();
    let line = tied("hole", "top", Winding::Positive);
    spec.components.cables.insert("drive".into(), line.clone());
    let mut pose = spec.components.clone();
    for turns in [4., 1., 0.] {
        pose.start_joints_rad.insert("spin".into(), -turns * TAU);
        spec.follow_strings(&mut pose).unwrap();
        spec.components = pose.clone();
        let saved = &pose.cables["drive"];
        assert_eq!(saved.length_m, line.length_m);
        let expected = line.length_m + turns * TAU * (1. + line.rope.properties().0 * 0.5);
        assert!((saved.initial_path_m(&spec).unwrap() - expected).abs() < 1e-8);
    }
}

#[test]
fn a_drawn_span_pushes_a_scene_collider_only_under_tension() {
    let spec = fixture();
    let mut sim = PhysicsWorld {
        gravity: Vector::ZERO,
        ..Default::default()
    };
    let mount = sim.insert_body(RigidBodyBuilder::fixed());
    let (obstacle, _) = sim.insert(
        RigidBodyBuilder::dynamic().translation(Vector::X * 0.05),
        ColliderBuilder::ball(0.1).mass(1.),
    );
    sim.step();
    let links = BTreeMap::from([("mount".into(), mount)]);
    for length in [11., 9.9] {
        let line = Cable {
            selected_only: true,
            start: "top".into(),
            end: "bottom".into(),
            length_m: length,
            ..Default::default()
        };
        let mut installed = InstalledCable::new(&line, &spec, &links);
        installed.update_tension(&sim.bodies, 0.001);
        installed.solve_contacts(&mut sim, 0.001);
        let impulse = sim.bodies[obstacle].linvel().x;
        if length > 10. {
            assert_eq!(impulse, 0.);
        } else {
            assert!(impulse > 0.);
            assert!(impulse <= 2. * installed.state.tension_n * 0.001 + 1e-9);
        }
    }
}

#[test]
fn opposite_routes_on_one_surface_exchange_line_without_a_drive_setting() {
    let mut spec = fixture();
    let lift = tied("hole", "top", Winding::Positive);
    let mut counter = tied("hole", "top", Winding::Negative);
    let initial = CablePath::new(&counter, &spec).unwrap().turns()[0];
    counter.start_tie.as_mut().unwrap().wrap_rad = (initial + 4.) * TAU;
    counter.length_m = counter.initial_path_m(&spec).unwrap();
    spec.components.cables = BTreeMap::from([("lift".into(), lift), ("return".into(), counter)]);
    let mut target = spec.components.clone();
    target.start_joints_rad.insert("spin".into(), -4. * TAU);
    spec.follow_strings(&mut target).unwrap();
    let length = |id: &str| spec.components.cables[id].length_m;
    let mut raised = spec.clone();
    raised.components = target;
    for (name, other) in [("lift", "return"), ("return", "lift")] {
        let line = &raised.components.cables[name];
        assert!((line.initial_path_m(&raised).unwrap() - length(other)).abs() < 1e-9);
    }
}

#[test]
fn rendered_turns_are_separate_and_join_the_tangent_at_either_end() {
    let spec = fixture();
    for (start, end) in [("hole", "top"), ("top", "hole")] {
        for winding in [Winding::Positive, Winding::Negative] {
            let mut cable = tied(start, end, winding);
            let index = usize::from(start != "hole");
            let initial = CablePath::new(&cable, &spec).unwrap().turns()[index];
            let tie = if index == 0 {
                cable.start_tie.as_mut()
            } else {
                cable.end_tie.as_mut()
            };
            tie.unwrap().wrap_rad = (initial + 4.) * TAU;
            let path = CablePath::new(&cable, &spec).unwrap();
            let diameter = cable.rope.properties().0;
            let radius = 1. + diameter * 0.5;
            let mut segments = Vec::new();
            path.segments(
                |_| None,
                |a, b| segments.push([Vector::from(a), Vector::from(b)]),
            )
            .unwrap();
            for pair in segments.windows(2) {
                assert!(pair[0][1].distance(pair[1][0]) < 1e-10);
            }
            let (wrap, anchor) = if index == 0 {
                (&segments[..segments.len() - 1], segments[0][0])
            } else {
                (&segments[1..], segments.last().unwrap()[1])
            };
            assert!(anchor.distance(-Vector::Y * radius) < 1e-10);
            let pitch = 2. * diameter;
            let axial_run = (wrap.last().unwrap()[1].z - wrap[0][0].z).abs();
            assert!((axial_run - pitch * (initial + 4.)).abs() < 1e-10);

            use rapier3d_f64::parry::query::{ClosestPoints, closest_points};
            let half_turn = (wrap.len() as f64 / (2. * (initial + 4.))).floor() as usize;
            for (i, &[a, b]) in wrap.iter().enumerate() {
                let segment = Segment::new(a, b);
                for &[c, d] in wrap.iter().skip(i + half_turn) {
                    assert_eq!(
                        closest_points(
                            &Pose::IDENTITY,
                            &segment,
                            &Pose::IDENTITY,
                            &Segment::new(c, d),
                            diameter,
                        )
                        .unwrap(),
                        ClosestPoints::Disjoint,
                    );
                }
            }
        }
    }
}
