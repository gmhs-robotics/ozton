use ozton_drivetrain::{Differential, Drivetrain};

use super::*;

#[test]
fn configuration_is_constant_and_guidance_stays_with_its_controller() {
    const BASIC: Basic = Basic::new().with_wheel_speed(qty!(1.2 m/s));
    const ARC: Arcade = Arcade::new().with_deadband(0.03);
    const TANK: Tank = Tank::new().with_deadband(0.03);
    const CURVE: Curvature = Curvature::new().with_quick_turn_threshold(0.1);
    const HOLONOMIC: Holonomic = Holonomic::new().with_deadband(0.02);
    const FIELD: FieldCentric = HOLONOMIC.field_centric();
    const CONTACT: Contact = Contact::new().with_effort(0.3);
    const BOOMERANG: Boomerang = Boomerang::new().with_config(BASIC.config());
    const PURSUIT: PurePursuit = PurePursuit::new()
        .with_config(BASIC.config())
        .with_lookahead(Lookahead::fixed(qty!(0.2 m)));
    const LQR: LtvLqr = LtvLqr::new()
        .with_weights([1.; 3], [2.; 2])
        .with_config(BASIC.config());
    const RAMSETE: Ramsete = Ramsete::new()
        .with_gains(3., 0.9)
        .with_config(BASIC.config());
    let _ = (ARC, TANK, CURVE, FIELD, CONTACT);
    for config in [
        BOOMERANG.config(),
        PURSUIT.config(),
        RAMSETE.config(),
        LQR.config(),
    ] {
        assert_eq!(config.limits, BASIC.config().limits);
    }
    assert_eq!(
        RAMSETE.config().path.guidance,
        Ramsete::new().with_gains(3., 0.9).config().path.guidance
    );
    assert_eq!(
        LQR.config().path.guidance,
        LtvLqr::new()
            .with_weights([1.; 3], [2.; 2])
            .config()
            .path
            .guidance
    );
}

#[test]
fn one_assist_can_wrap_manual_target_and_path_motions() {
    type Robot = Drivetrain<Differential<ozton_drivetrain::Footprint>, (), Fake>;
    fn can_run(_: impl Motion<Robot>) {}
    const LIFT: LiftSlowdown = LiftSlowdown::new(0.5);
    can_run(
        Arcade::new()
            .drive(|| {
                Ok::<_, std::io::Error>(ArcadeInput {
                    forward: 0.,
                    turn: 0.,
                })
            })
            .with_assist(LIFT.using(|| None)),
    );
    can_run(
        Basic::new()
            .forward(qty!(1 m))
            .with_assist(LIFT.using(|| Some(0.))),
    );
    let path = ozton_math::path::PathBuilder::new(DVec2::ZERO, qty!(0.02 m))
        .line_to(DVec2::Y)
        .build(MotionConfig::DEFAULT.path_limits(qty!(0.3 m)))
        .unwrap();
    can_run(
        PurePursuit::new()
            .follow(&path)
            .with_assist(LIFT.using(|| Some(1.))),
    );
}

#[test]
fn same_correction_in_effort_and_physical_velocity_preserves_steering_sign() {
    struct Right;
    impl MotionAssist<Fake> for Right {
        fn adjust(&mut self, _: &Fake, r: &mut Demand, _: Duration) {
            r.turn += 0.25;
        }
    }
    let mut drive = Fake::enabled();
    let mut ctx = MotionContext::new(&mut drive);
    ctx.assists.push(Box::new(Right));
    let dt = Duration::from_millis(10);
    ctx.effort(Demand::forward(0.5), dt).unwrap();
    assert_eq!(ctx.observations().outputs, [(0.5, 0.25)]);
    assert_eq!(ctx.correct_wheels([1., 1.], 2., dt).unwrap(), [1.5, 0.5]);
}

#[test]
fn tank_and_arcade_agree_after_mixing() {
    let mut a = Fake::enabled();
    let mut b = Fake::enabled();
    let duration = Duration::from_secs(1);
    assert!(
        once(
            Arcade::new()
                .with_deadband(0.03)
                .hold(
                    ArcadeInput {
                        forward: 0.5,
                        turn: 0.25
                    },
                    duration
                )
                .run(&mut a)
        )
        .is_pending()
    );
    assert!(
        once(
            Tank::new()
                .with_deadband(0.03)
                .hold(
                    TankInput {
                        left: 0.75,
                        right: 0.25
                    },
                    duration
                )
                .run(&mut b)
        )
        .is_pending()
    );
    assert_eq!(a.outputs, b.outputs);
}
