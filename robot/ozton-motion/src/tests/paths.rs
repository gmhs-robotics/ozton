use std::cell::Cell;

use ozton_drivetrain::{Drivetrain, Footprint, MotionGeometry, WheelActuation, WheelCommand};
use ozton_game::FieldTransform;
use ozton_math::path::PathSample;

use super::*;

// The host unit-test binary has no SDK. Zero denotes enabled driver mode.
// SAFETY: This is the sole definition of the SDK's u32 status getter in this binary.
#[cfg(not(target_os = "vexos"))]
#[unsafe(export_name = "vexCompetitionStatus")]
extern "C" fn competition_status() -> u32 {
    0
}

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
    Drivetrain {
        model: Fake::default(),
        tracking: (),
        localization: Fake::default(),
    }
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
        action.preflight(&dt, None).unwrap();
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
