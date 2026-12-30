use std::cell::Cell;

use super::*;

const ARCADE: Arcade = Arcade::new().with_deadband(0.);
const FULL: ArcadeInput = ArcadeInput {
    forward: 1.,
    turn: 0.,
};

#[test]
fn disabled_and_expired_scopes_prevent_input_and_output() {
    let mut drive = Fake::default();
    let never = || -> Result<ArcadeInput, std::io::Error> { panic!("sampled input") };
    assert!(matches!(
        once(ARCADE.drive(never).run(&mut drive)),
        Poll::Ready(Err(MotionError::Cancelled))
    ));
    drive.active = true;
    assert!(matches!(
        once(
            ARCADE
                .drive(never)
                .within(Duration::ZERO)
                .within(Duration::from_secs(1))
                .run(&mut drive)
        ),
        Poll::Ready(Err(MotionError::StageTimeout))
    ));
    assert!(matches!(
        once(
            ARCADE
                .drive(never)
                .with_period(Duration::ZERO)
                .run(&mut drive)
        ),
        Poll::Ready(Err(MotionError::Configuration))
    ));
    assert!(drive.outputs.is_empty());
    assert_eq!(drive.brakes, [BrakeMode::Brake; 3]);
}

#[test]
fn input_and_cleanup_faults_are_both_reported() {
    let mut drive = Fake {
        fail_stop: true,
        ..Fake::enabled()
    };
    let result = once(
        ARCADE
            .drive(|| Err(std::io::Error::other("input")))
            .run(&mut drive),
    );
    assert!(
        matches!(result,Poll::Ready(Err(MotionError::StopFailedAfter{cause,..})) if matches!(*cause, MotionError::Action(_)))
    );
    assert!(drive.outputs.is_empty());
    assert!(crate::activation::take_stop_failure());
    assert!(!crate::activation::take_stop_failure());
    // The drop guard makes one final attempt if the requested stop failed.
    assert_eq!(drive.brakes, [BrakeMode::Brake; 2]);
}

#[test]
fn dropping_live_input_brakes_and_applies_the_limit_once() {
    let mut drive = Fake::enabled();
    let pending = once(
        ARCADE
            .drive(|| Ok::<_, std::io::Error>(FULL))
            .with_assist(SpeedToggle::new(0.75).using(|| false))
            .run(&mut drive),
    );
    assert!(pending.is_pending());
    assert_eq!(drive.outputs, [(0.75, 0.)]);
    assert_eq!(drive.brakes, [BrakeMode::Brake]);
}

#[test]
fn stored_controller_and_chain_assists_have_distinct_scopes() {
    #[derive(Clone, Copy)]
    struct Half;
    impl MotionAssist<Fake> for Half {
        fn constrain(&mut self, _: &Fake, limits: &mut Limits) {
            limits.scale *= 0.5;
        }
    }
    const BOTH: AssistSet<(AssistSet, Half)> = AssistSet::new().with(Half);
    let mut drive = Fake::enabled();
    let motion = ARCADE
        .hold(FULL, Duration::ZERO)
        .with_assist(Half)
        .then(Tank::new().hold(
            TankInput {
                left: 1.,
                right: 1.,
            },
            Duration::from_secs(1),
        ))
        .with_assist(BOTH);
    assert!(once(motion.run(&mut drive)).is_pending());
    assert_eq!(drive.outputs, [(0.5, 0.)]);
}

#[test]
fn disconnect_resets_assists_and_brakes_before_waiting() {
    struct Flag<'a>(&'a Cell<bool>);
    impl MotionAssist<Fake> for Flag<'_> {
        fn reset(&mut self) {
            self.0.set(true);
        }
    }
    let reset = Cell::new(false);
    let mut drive = Fake::enabled();
    let motion = ARCADE
        .drive_with_context(|_| Ok::<_, std::io::Error>(None))
        .with_assist(Flag(&reset));
    assert!(once(motion.run(&mut drive)).is_pending());
    assert!(reset.get());
    assert!(drive.outputs.is_empty());
    assert_eq!(drive.brakes, [BrakeMode::Brake; 2]);
}

#[test]
fn boost_needs_release_after_disconnect() {
    let mut drive = Fake::enabled();
    let pressed = Cell::new(true);
    let mut ctx = MotionContext::new(&mut drive);
    ctx.assists
        .push(Box::new(SpeedToggle::new(0.75).using(|| pressed.get())));
    assert_eq!(ctx.limits().unwrap().scale, 1.);
    ctx.reset_assists();
    assert_eq!(ctx.limits().unwrap().scale, 0.75);
    pressed.set(false);
    assert_eq!(ctx.limits().unwrap().scale, 0.75);
    pressed.set(true);
    assert_eq!(ctx.limits().unwrap().scale, 1.);
}

#[test]
fn explicit_hold_is_applied_once() {
    let mut drive = Fake::enabled();
    assert!(matches!(
        once(Stop::hold().run(&mut drive)),
        Poll::Ready(Ok(()))
    ));
    assert_eq!(drive.brakes, [BrakeMode::Hold]);
}
