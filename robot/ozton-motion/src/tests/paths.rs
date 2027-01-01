use std::cell::Cell;

use ozton_drivetrain::{Drivetrain, Footprint, MotionGeometry, WheelActuation, WheelCommand};
use ozton_game::FieldTransform;
use ozton_math::path::PathSample;

use super::*;

type Robot = Drivetrain<Fake, (), Fake>;

impl MotionGeometry for Fake {
    fn footprint(&self) -> Option<Footprint> {
        None
    }
}
impl WheelActuation for Fake {
    type WheelError = ();
    fn drive_wheel_commands(&mut self, commands: [WheelCommand; 2]) -> Result<(), ()> {
        self.outputs
            .push((commands[0].velocity().value, commands[1].velocity().value));
        Ok(())
    }
}
impl DifferentialModel for Fake {
    fn track_width(&self) -> Option<Length> {
        Some(qty!(0.3 m))
    }
}

fn robot() -> Robot {
    Drivetrain::new(Fake::default(), (), Fake::default())
}

const fn sample(distance: f64, speed: f64, time: f64) -> PathSample {
    PathSample {
        pose: Pose::new(DVec2::new(0., distance), qty!(0 rad)),
        curvature: 0.,
        distance,
        speed,
        speed_cap: 0.5,
        time,
    }
}
static SAMPLES: [PathSample; 3] = [
    sample(0., 0., 0.),
    sample(0.25, 0.5, 1.),
    sample(0.5, 0., 2.),
];
const LIMITS: [f64; 7] = [0.3, 0.5, 0.5, 0.8, 2., 0.8, 0.8];
static OPENING: StaticPath = StaticPath::new(&SAMPLES, LIMITS);
const PURSUIT: PurePursuit = PurePursuit::new();

#[test]
fn one_descriptor_serves_all_followers_and_preserves_borrowed_paths() {
    let dt = robot();
    let path = prepare_path(&dt, PURSUIT.config(), &SAMPLES, LIMITS).unwrap();
    assert!(std::ptr::eq(path.samples(), &SAMPLES[..]));
    for mut action in [
        PURSUIT.follow(OPENING),
        Ramsete::new().follow(OPENING),
        LtvLqr::new().follow(OPENING),
        PURSUIT.follow(&path),
        PURSUIT.with_wheel_speed(qty!(0.4 m/s)).follow(&path),
        PURSUIT
            .with_travel(TravelDirection::Backward)
            .follow(OPENING.with_travel(TravelDirection::Backward)),
    ] {
        action.preflight(&dt, None, DVec2::ZERO).unwrap();
    }
}

fn drive_first() -> impl Motion<Robot, Error = MotionError<()>> {
    Arcade::new().hold(
        ArcadeInput {
            forward: 0.5,
            turn: 0.,
        },
        Duration::from_secs(1),
    )
}

fn rejected(action: impl Motion<Robot, Error = MotionError<()>>) {
    let mut dt = robot();
    let started = Cell::new(false);
    let result = once(
        drive_first()
            .on_start(|| started.set(true))
            .then(action)
            .run(&mut dt),
    );
    assert!(
        matches!(result, Poll::Ready(Err(MotionError::Configuration))),
        "{result:?}"
    );
    assert!(!started.get());
    assert!(dt.model.outputs.is_empty());
    assert_eq!(dt.model.brakes, [BrakeMode::Brake]);
}

#[test]
fn validates_every_segment_before_drive_or_hooks() {
    static BAD: [PathSample; 3] = [SAMPLES[0], sample(0.25, f64::NAN, 1.), SAMPLES[2]];
    static BAD_TIME: [PathSample; 3] = [SAMPLES[0], sample(0.25, 0.5, 0.9), SAMPLES[2]];
    static BAD_CURVE: [PathSample; 3] = [
        SAMPLES[0],
        PathSample {
            curvature: 10.,
            ..SAMPLES[1]
        },
        SAMPLES[2],
    ];
    for samples in [&BAD, &BAD_TIME, &BAD_CURVE] {
        rejected(PURSUIT.follow(StaticPath::new(samples, LIMITS)));
    }
    for i in 0..LIMITS.len() {
        let mut wrong = LIMITS;
        wrong[i] += 0.1;
        rejected(PURSUIT.follow(StaticPath::new(&SAMPLES, wrong)));
    }
    rejected(
        PURSUIT
            .with_travel(TravelDirection::Backward)
            .follow(OPENING),
    );
    rejected(PURSUIT.follow(OPENING.with_travel(TravelDirection::Backward)));
    let mut wrong_width = LIMITS;
    wrong_width[0] += 0.1;
    let prepared = ozton_math::path::Path::from_precomputed(
        &SAMPLES,
        ozton_math::path::Limits::from_array(wrong_width),
    )
    .unwrap();
    rejected(PURSUIT.follow(&prepared));
    rejected(Basic::new().forward(qty!(-1 m)));
    rejected(Stroke::effort(-0.5, qty!(1 m)));
    rejected(Stroke::forward_back(qty!(1 m), qty!(-1 m)));
    rejected(Contact::new().with_effort(0.));
    rejected(LtvLqr::new().follow(OPENING).with_period(Duration::ZERO));
}

#[test]
fn wrappers_and_unresolved_segments_cannot_hide_a_static_failure() {
    let resolved = Cell::new(false);
    let failed = PURSUIT
        .with_wheel_speed(qty!(0.4 m/s))
        .follow(OPENING)
        .mirrored(FieldTransform::Identity)
        .stop()
        .with_assist(AssistSet::new())
        .at_time(Duration::ZERO, || {})
        .at_distance(qty!(0 m), || {})
        .when(|_: &Robot| true, || {})
        .on_start(|| {})
        .on_end(|| {})
        .cancel_when(|| false)
        .with_period(Duration::from_millis(20))
        .with_timeout(Duration::from_secs(1))
        .within(Duration::from_secs(1));
    rejected(
        Stop::brake()
            .then_deferred(|_: &Robot, _| {
                resolved.set(true);
                Ok(PURSUIT.follow(OPENING))
            })
            .then(failed),
    );
    assert!(!resolved.get());
}

#[test]
fn deferred_subtree_preflights_at_resolution_before_its_first_output() {
    let mut dt = robot();
    let resolved = Cell::new(false);
    let action = Stop::hold().then_deferred(|_: &Robot, _| {
        resolved.set(true);
        Ok(drive_first().then(PURSUIT.follow(StaticPath::new(&[], LIMITS))))
    });
    let result = once(action.run(&mut dt));
    assert!(matches!(
        result,
        Poll::Ready(Err(MotionError::Configuration))
    ));
    assert!(resolved.get());
    assert!(dt.model.outputs.is_empty());
    assert_eq!(dt.model.brakes, [BrakeMode::Hold, BrakeMode::Brake]);
}

#[cfg(not(target_os = "vexos"))]
#[test]
fn pursuit_keeps_moving_outside_the_terminal_window() {
    use crate::pursuit::{Guidance, profiled::ProfiledFollower};
    let path = ozton_math::path::Path::from_precomputed(
        &SAMPLES,
        ozton_math::path::Limits::from_array(LIMITS),
    )
    .unwrap();
    let config = PURSUIT
        .with_terminal_pose_correction(true)
        .with_lookahead(Lookahead::fixed(qty!(0.32 m)))
        .config();
    let mut follower = ProfiledFollower::new(&path, config.path, Guidance::PurePursuit);
    let tolerance = config.settling.position_tolerance;
    assert!(!follower.needs_terminal(0.12, 0.12, tolerance));
    assert!(follower.needs_terminal(0.07, 0.09, tolerance));
    for reverse in [false, true] {
        let heading = if reverse { qty!(180 deg) } else { qty!(0 rad) };
        let pose = Pose::new(DVec2::new(0.192, 0.497), heading);
        let observation = follower.observe(pose, qty!(0.5 m));
        let remaining = path.end().distance - observation.distance;
        assert!(!follower.needs_terminal(
            remaining,
            pose.position.distance(path.end().pose.position),
            tolerance
        ));
        let [left, right] = follower.command(pose, reverse, config.timing.period, 1.);
        assert!(right > left);
        assert!(if reverse {
            left + right < 0.
        } else {
            left + right > 0.
        });
    }
}

#[cfg(not(target_os = "vexos"))]
#[test]
fn opted_in_pose_correction_reaches_the_rolling_pose_from_offsets() {
    use ozton_math::{geometry::BodyDelta, path::PathBuilder};

    use crate::{
        basic::differential::{DifferentialFeedback, DifferentialTarget},
        pursuit::{Guidance, profiled::ProfiledFollower},
    };

    let width = qty!(0.3 m);
    let path = PathBuilder::new(DVec2::ZERO, qty!(0.02 m))
        .line_to(DVec2::Y)
        .build(PURSUIT.config().path_limits(width))
        .unwrap();
    for config in [
        PURSUIT.with_terminal_pose_correction(true).config(),
        PURSUIT
            .with_terminal_pose_correction(true)
            .with_lookahead(Lookahead::fixed(qty!(0.32 m)))
            .config(),
        Ramsete::new().with_terminal_pose_correction(true).config(),
        LtvLqr::new().with_terminal_pose_correction(true).config(),
    ] {
        let (config, options) = config.constrained_for_path(config.options(width), path.limits());
        let dt = config.timing.period;
        let seconds = dt.as_secs_f64();
        let window =
            options.maximum_wheel_speed.value * seconds * config.path.progress_window_scale;
        let target = DifferentialTarget::DriveToPose {
            target: path.end().pose,
            reverse: false,
            maximum_speed: options.maximum_wheel_speed,
        };
        for seed in 0..=10 {
            let sign = |bit| if seed & (1 << bit) == 0 { -1.0 } else { 1.0 };
            let pose = match seed {
                0..=7 => Pose::new(
                    DVec2::new(sign(0), sign(1)) * 0.0127,
                    qty!((sign(2) * 3.) deg),
                ),
                8..=9 => Pose::new(DVec2::X * (sign(0) * 0.192), qty!(0 rad)),
                _ => path.start().pose,
            };
            let mut feedback = Feedback {
                pose,
                time: Duration::ZERO,
                tilt: None,
                forward_travel: qty!(0 m),
                forward_velocity: qty!(0 m/s),
                lateral_velocity: qty!(0 m/s),
                angular_velocity: qty!(0 rad/s),
                ranges: [None; ozton_math::localization::observation::MAX_RANGES],
                reset_accepted: false,
            };
            let guidance = Guidance::prepare(&path, config.path, dt, false).unwrap();
            let mut follower = ProfiledFollower::new(&path, config.path, guidance);
            let mut controller = DifferentialFeedback::new(config.tuning).with_config(config);
            controller.continuous_handoff = true;
            let mut delayed = [[0.0; 2]; 4];
            let mut terminal = false;
            loop {
                assert!(
                    feedback.time < config.timing.stage_timeout,
                    "seed={seed} {:?} {:?}",
                    config.path.guidance,
                    feedback.pose
                );
                let pose = feedback.pose;
                if !terminal {
                    let observation = follower.observe(pose, qty!((window) m));
                    terminal = follower.needs_terminal(
                        path.end().distance - observation.distance,
                        pose.position.distance(path.end().pose.position),
                        options.position_tolerance,
                    );
                }
                let command = if terminal {
                    let (command, _) = controller.desired(target, feedback, dt, options);
                    if controller.transit_reached(target, feedback, options) {
                        println!(
                            "seed={seed} {:?} radius={:?} elapsed={:?}",
                            config.path.guidance,
                            config.path.lookahead.nominal().value,
                            feedback.time
                        );
                        break;
                    }
                    command
                } else {
                    follower.command(pose, false, dt, 1.)
                };
                let (wheels, _) = controller.limit_step(command, false, dt, options);
                // Delay command odometry by four ticks without assuming a motor or traction model.
                let [left, right] = delayed[0];
                delayed.rotate_left(1);
                delayed[3] = wheels;
                let travel = (left + right) * 0.5 * seconds;
                let yaw_rate = (right - left) / width.value;
                feedback.pose = pose.integrate(BodyDelta {
                    translation: DVec2::Y * travel,
                    heading: qty!((yaw_rate * seconds) rad),
                });
                feedback.time += dt;
                feedback.forward_travel += qty!((travel) m);
                feedback.forward_velocity = qty!(((left + right) * 0.5) m/s);
                feedback.angular_velocity = qty!((yaw_rate) rad/s);
            }
        }
    }
}

#[test]
fn offset_is_scoped_to_the_borrow_and_survives_chains() {
    struct Observe(DVec2);
    impl MotionOps for Observe {}
    impl Motion<Robot> for Observe {
        type Error = MotionError<()>;
        fn preflight(
            &mut self,
            _: &Robot,
            _: Option<Duration>,
            offset: DVec2,
        ) -> Result<(), Self::Error> {
            assert_eq!(offset, self.0);
            Ok(())
        }
        async fn execute<'c, 'a>(
            self,
            ctx: &'a mut MotionContext<'c, Robot>,
        ) -> Result<(), Self::Error>
        where
            Self: 'c,
            'c: 'a,
        {
            assert_eq!(ctx.offset(), self.0);
            Ok(())
        }
    }

    let mut drive = robot();
    let offset = DVec2::new(-0.02, 0.18);
    let mut tool = drive.at(offset);
    let chain = Observe(offset)
        .then(Observe(offset))
        .with_assist(Scale(0.8));
    assert!(matches!(once(chain.run(&mut tool)), Poll::Ready(Ok(()))));
    assert!(matches!(
        once(Observe(offset).run_with(&mut tool, Duration::from_millis(10))),
        Poll::Ready(Ok(()))
    ));
    assert!(matches!(
        once(Observe(-offset).run(&mut drive.at(-offset))),
        Poll::Ready(Ok(()))
    ));
    assert!(matches!(
        once(Observe(DVec2::ZERO).run(&mut drive)),
        Poll::Ready(Ok(()))
    ));
    assert_eq!(drive.model.brakes.len(), 4);
}

#[test]
fn offset_validation_precedes_actuation_and_leaves_the_center_unchanged() {
    let mut drive = robot();
    let goal = DVec2::Y;
    let started = Cell::new(false);
    let action = drive_first()
        .on_start(|| started.set(true))
        .then(Basic::new().go_to(goal).with_assist(Scale(0.5)));
    assert!(matches!(
        once(action.run(&mut drive.at(DVec2::X))),
        Poll::Ready(Err(MotionError::Configuration))
    ));
    assert!(!started.get());
    assert!(drive.model.outputs.is_empty());
    let mut tool = drive.at(DVec2::new(-0.02, 0.18));
    for action in [
        Basic::new().face(goal),
        Basic::new().go_to(goal),
        Basic::new().turn_then_drive_to(goal),
        Basic::new().forward_to(goal),
        Basic::new().go_to_pose(Pose::default()),
        Boomerang::new().go_to_pose(Pose::default()),
    ] {
        assert!(matches!(
            once(action.run(&mut tool)),
            Poll::Ready(Err(MotionError::Unlocalized))
        ));
    }
    assert!(matches!(
        once(Basic::new().go_to(goal).run(&mut drive)),
        Poll::Ready(Err(MotionError::Unlocalized))
    ));
}
