---
title: "Tracking and localization"
description: "Combine timestamped tracking measurements into a field pose, signed travel and velocity."
---

## Initialize the CAD drivetrain

In a project configured like the [28002A example](https://github.com/gmhs-robotics/ozton/blob/main/examples/drivetrain-28002a/src/main.rs), the entry point takes `hw: Hardware` with `#[ozton::main]`. Inside that function, initialize tracking before building the estimator.

```rust
let drive = hw.drivetrain;
let tracking = Tracking::new(drive.tracking).await?;
let localization = LocalizationBuilder::new()
    .with_velocity_estimator(drive.velocity)
    .build(&tracking)?;
localization.set_pose(position_xyh!(1.2 m, 0 m, 0 deg))?;
let drivetrain = Drivetrain::new(drive.model, tracking, localization);
```

This pose matches the starter’s default start. If you move the simulated chassis, update the initial estimate to match for a baseline run. For a deliberate localization test, record how far you offset it.

Store the drivetrain on the robot. `Runtime::with_drivetrain` registers its stop behavior and starts the configured localization worker. An additional loop updating the same estimator would count samples twice.

## Choose feedback

- **Wheel encoders** measure rotation. Converting turns to travel depends on wheel diameter, gearing and direction. Slip breaks the relationship between encoder travel and chassis travel.
- **Inertial heading** can help separate a pivot from unequal wheel slip. Check its sign through a known turn.
- **Distance sensors** need their own surveyed positions and bearings, plus physical surfaces at beam height. Supply a [surface map](/docs/surface-maps/) with `with_surface_map`.
- **Velocity estimation** provides rate feedback. A smooth rate trace alone cannot establish an absolute field position.

`localization.pose()` returns an `Option<Pose>`. Handle missing pose explicitly. Feedback motions also check trust. Assigning an arbitrary origin after lost feedback would give every later target the wrong frame.

## How localization combines measurements

Tracking reports timestamped measurements. Localization owns the pose. The builder uses an extended Kalman filter (EKF) by default. You can select Monte Carlo localization (MCL) with `with_estimator(ParticleConfig::new())` and a mapped range layout. Only one estimator runs at a time.

Localization fits each motion increment to the wheel projections, drive geometry and inertial heading change. A measurement with lower variance has more weight. `VelocityConfig::with_wheel_variances(drive, passive)` sets displacement variance in m² per metre of travel. The defaults are 0.04 for the drive and 0.0004 for passive wheels. Treat these as starting values. Estimate them from measured travel errors on your own surface. The fits also use the configured encoder and heading measurement noise.

A forward wheel error affects both field position and signed travel. The EKF tracks that correlation in its covariance. Each MCL particle carries its own accumulated travel error. A fresh range can therefore change both the position estimate and the distance a motion command counts. A correction to initial placement alone adds no wheel travel. Velocity estimation uses the corrected increment together with available rates and acceleration.

MCL casts each valid beam from each particle. Near a corner, different particles can predict different walls. The weight of a match depends on the range error relative to the sensor's distance-dependent uncertainty and the configured noise floor. Short or random returns reduce the influence of the beam. Missing, stale, duplicate, occluded and invalid samples stay out of the update.

In `LOCALIZATION_RANGE`, `mcl_used=true` means the observation contributed to the particle update. A `NearEdge` reason describes the ray from the central pose and can coexist with an accepted particle update. Explicit distance resets still require unambiguous geometry.

An absolute field fix (`Measurement::AbsolutePose`) must have the current sample time and a positive finite `standard_deviation` for X, Y and yaw in metres, metres and radians. Heading is optional. A fix updates the filter without granting motion trust. Register a surveyed start with `set_pose`.

A range observes motion along its mapped surface normal. Side walls alone cannot measure travel parallel to them. With no independent observation of forward travel, wheels spinning together can look like straight driving. Raw odometry remains available for comparison. In shadow mode it still drives motion feedback.

## Trace a drifting turn

| Observation in replay | First check |
| --- | --- |
| Constant offset from the first sample | Start pose, registration and tracking origin |
| Error grows with straight travel | Wheel circumference and gear ratio |
| Error grows with each pivot | Effective track width, heading sign and slip |
| A single distance beam disagrees | That sensor’s yaw, height, timestamp and occlusion |
| All traces jump after a blank interval | Session clock, sample continuity and reset events |

Compare a straight drive, an in-place turn and a return drive. Use [replay](/docs/recording/) to find the first disagreement. A phone pose is useful only while the field and robot tag are both registered in the relevant frame. Keep camera observations independent of the estimator you are testing.
