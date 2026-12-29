use rapier3d_f64::prelude::{Pose, Vector};

use super::{Winding, geometry::Site, route::Route};

fn site(x: f64, y: f64, z: f64, radius: f64) -> Site<usize> {
    Site {
        body: 0,
        center: Vector::new(x, y, z),
        axis: Vector::Z,
        radius,
        tie: None,
    }
}

fn line() -> Route<usize> {
    Route {
        diameter: 0.001,
        start: site(-5., 0., 0., 0.5),
        end: site(5., 0., 0., 0.5),
        spacers: vec![site(0., 0., 0., 1.)],
        guides: vec![],
        angles: Vec::new(),
    }
}

fn update(r: &mut Route<usize>) -> f64 {
    r.follow(|_| Pose::IDENTITY).unwrap();
    r.visit(|_| Pose::IDENTITY, |_, _, _, _| {}, |_| {})
        .unwrap()
}

#[test]
fn lifting_clear_then_returning_restores_the_same_tangent() {
    for sign in [-1., 1.] {
        let mut r = line();
        r.spacers[0].body = 1;
        let update = |r: &mut Route<usize>, y: f64| {
            let pose = |i: usize| Pose::from_translation(Vector::Y * (i as f64) * sign * y);
            r.follow(pose).unwrap();
            r.visit(pose, |_, _, _, _| {}, |_| {}).unwrap()
        };
        update(&mut r, 0.5);
        let turn = r.guides[0].contact;
        let expected = 2. * (24_f64.sqrt() - 0.5 + 0.2_f64.asin());
        let measured = update(&mut r, 0.);
        assert!(
            (measured - expected).abs() < 1e-10,
            "{measured} vs {expected} {:?}",
            r.guides[0].angle
        );
        for y in [0.5, 0.9, 1., 1.1, 1.5] {
            update(&mut r, y);
        }
        assert!(r.guides.is_empty());
        assert_eq!(update(&mut r, 1.5), 9.);
        for y in [1.1, 1., 0.9, 0.5, 0.] {
            update(&mut r, y);
        }
        assert_eq!(r.guides[0].contact, turn);
        assert!((update(&mut r, 0.) - expected).abs() < 1e-10);
    }
}

#[test]
fn first_hit_is_independent_of_pick_order_and_preserves_depth() {
    let mut r = line();
    r.spacers = vec![site(2., -0.75, 0.4, 1.), site(-2., 0.25, -0.3, 1.)];
    update(&mut r);
    assert_eq!(r.guides.len(), 2);
    assert_eq!(r.guides[0].contact, Some((1, Winding::Positive)));
    assert_eq!(r.guides[1].contact, Some((0, Winding::Negative)));
    let mut heights = vec![];
    r.visit(
        |_| Pose::IDENTITY,
        |_, x, _, y| heights.push((x.z, y.z)),
        |_| {},
    )
    .unwrap();
    assert_eq!(heights, vec![(0., -0.3), (-0.3, 0.4), (0.4, 0.)]);
}

#[test]
fn passing_well_above_or_below_keeps_the_chosen_side() {
    for sign in [-1., 1.] {
        let mut r = line();
        for i in (-20..=50).rev() {
            r.end.center.y = sign * f64::from(i) * 0.1;
            update(&mut r);
        }
        let mut side = 0.;
        r.visit(
            |_| Pose::IDENTITY,
            |_, _, _, _| {},
            |arc| side = arc.radial.y,
        )
        .unwrap();
        assert!(sign * side > 0.9);
    }
}

#[test]
fn skew_spacers_preserve_both_local_contact_planes() {
    let mut r = line();
    r.spacers = vec![site(-2., 0.25, -0.3, 1.), site(2., -0.75, 0.4, 1.)];
    r.spacers[1].axis = Vector::new(0., 0.4, 1.).normalize();
    update(&mut r);
    assert_eq!(r.guides.len(), 2);
    let mut arcs = 0;
    r.visit(
        |_| Pose::IDENTITY,
        |_, _, _, _| {},
        |arc| {
            assert!(arc.axis.dot(arc.radial).abs() < 1e-9);
            assert!((arc.radial.length() - 1.).abs() < 1e-9);
            arcs += 1;
        },
    )
    .unwrap();
    assert_eq!(arcs, 2);
}
