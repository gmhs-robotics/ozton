//! Host-side racing-style tuning of spatial lookahead and velocity schedules.
//! The deployed controller remains ordinary Pure Pursuit.
use std::time::Duration;

use ozton_math::{geometry::Pose, path::Path, qty, uom::si::f64::Length};

use crate::{
    LookaheadPoint, MotionConfig, PathGuidance,
    simulation::{ChassisResponse, LateralResponse, simulate_path_with_schedule},
};

#[derive(Clone, Copy, Debug)]
pub struct ResponseCase {
    pub chassis: ChassisResponse,
    pub lateral: LateralResponse,
}

#[derive(Clone, Copy, Debug)]
pub struct RacingOptions {
    pub knot_spacing: Length,
    pub minimum_lookahead: Length,
    pub maximum_lookahead: Length,
    pub maximum_error: Length,
    pub maximum_time: Duration,
    pub passes: usize,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct RacingScore {
    pub contacts: usize,
    pub unfinished: usize,
    pub worst_time: f64,
    pub peak_error: f64,
    pub peak_error_progress: f64,
    pub rms_error: f64,
    pub earliest_contact: f64,
    pub first_contact_pose: Option<Pose>,
    pub first_contact_progress: Option<f64>,
    pub first_contact_terminal: bool,
}

impl RacingScore {
    pub fn feasible(self, options: RacingOptions) -> bool {
        self.contacts == 0 && self.unfinished == 0 && self.peak_error <= options.maximum_error.value
    }

    fn better(self, other: Self, options: RacingOptions) -> bool {
        let rank = |s: Self| {
            let excess = (s.peak_error - options.maximum_error.value).max(0.0);
            [
                s.contacts as f64,
                s.unfinished as f64,
                if s.contacts > 0 {
                    -s.first_contact_progress.unwrap_or(0.0)
                } else {
                    0.0
                },
                excess,
                if s.feasible(options) {
                    s.worst_time
                } else {
                    s.peak_error
                },
                s.rms_error,
            ]
        };
        rank(self) < rank(other)
    }
}

pub struct RacingPlan {
    pub path: Path,
    pub lookahead: Vec<LookaheadPoint>,
    pub score: RacingScore,
    pub evaluations: usize,
}

// A piecewise-linear spatial ceiling; Path::with_speed_caps reparameterizes
// the entire continuous velocity profile under the physical wheel limits.
#[derive(Clone)]
struct Knot {
    distance: f64,
    radius: f64,
    ceiling: f64,
}

fn interpolate(knots: &[Knot], distance: f64, field: impl Fn(&Knot) -> f64) -> f64 {
    let i = knots.partition_point(|k| k.distance <= distance);
    if i == 0 {
        return field(&knots[0]);
    }
    if i == knots.len() {
        return field(&knots[i - 1]);
    }
    let a = &knots[i - 1];
    let b = &knots[i];
    let t = (distance - a.distance) / (b.distance - a.distance);
    field(a) + (field(b) - field(a)) * t
}

/// Deterministic greedy search inspired by waypoint-assigned adaptive Pure
/// Pursuit (Sukhil & Behl). Each candidate is replayed over the entire route
/// on every provided response model, including the terminal controller.
/// This is a finite search, not a proof of global optimality or real-world safety.
/// On infeasibility the returned score explicitly records the violated guards.
pub fn optimize(
    path: &Path,
    config: MotionConfig,
    cases: &[ResponseCase],
    options: RacingOptions,
    clear: impl Fn(Pose) -> bool,
) -> Option<RacingPlan> {
    if cases.is_empty()
        || config.path.guidance != PathGuidance::PurePursuit
        || ![
            options.knot_spacing,
            options.minimum_lookahead,
            options.maximum_lookahead,
            options.maximum_error,
        ]
        .iter()
        .all(|q| q.value.is_finite() && q.value > 0.0)
        || options.maximum_lookahead < options.minimum_lookahead
        || options.maximum_time.is_zero()
    {
        return None;
    }
    let extent = path.end().distance;
    let count = ((extent / options.knot_spacing.value).ceil() as usize).clamp(1, 64);
    let hardware = path.limits().wheel_speed.value;
    let minimum_speed = 0.08_f64.min(hardware);
    let minimum = options.minimum_lookahead.value;
    let maximum = options.maximum_lookahead.value;
    let distances: Vec<_> = (0..=count)
        .map(|i| extent * i as f64 / count as f64)
        .collect();
    let mut evaluations = 0;
    let mut evaluate = |knots: &[Knot]| -> Option<RacingPlan> {
        evaluations += 1;
        let trajectory = path
            .with_speed_caps(
                |sample| qty!((interpolate(knots, sample.distance, |k| k.ceiling)) m/s),
            )
            .ok()?;
        let schedule: Vec<_> = knots
            .iter()
            .map(|k| LookaheadPoint::new(qty!((k.distance) m), qty!((k.radius) m)))
            .collect();
        let mut score = RacingScore {
            earliest_contact: options.maximum_time.as_secs_f64(),
            ..RacingScore::default()
        };
        for case in cases {
            let row = simulate_path_with_schedule(
                &trajectory,
                config,
                &schedule,
                case.chassis,
                case.lateral,
                trajectory.start().pose,
                false,
                options.maximum_time,
                &clear,
            )?;
            score.contacts += usize::from(row.first_clearance_violation.is_some());
            score.unfinished += usize::from(!row.settled);
            score.worst_time = score.worst_time.max(row.elapsed.as_secs_f64());
            if row.maximum_cross_track_m > score.peak_error {
                score.peak_error = row.maximum_cross_track_m;
                score.peak_error_progress = row.maximum_cross_track_progress_m;
            }
            score.rms_error = score.rms_error.max(row.cross_track_rms_m);
            if let Some(time) = row.first_clearance_violation {
                score.earliest_contact = score.earliest_contact.min(time.as_secs_f64());
                if score
                    .first_contact_progress
                    .is_none_or(|old| row.first_violation_progress.unwrap_or(0.0) < old)
                {
                    score.first_contact_pose = row.first_violation_pose;
                    score.first_contact_progress = row.first_violation_progress;
                    score.first_contact_terminal = row.first_violation_terminal;
                }
            }
        }
        Some(RacingPlan {
            path: trajectory,
            lookahead: schedule,
            score,
            evaluations: 0,
        })
    };
    let mut best: Option<(Vec<Knot>, RacingPlan)> = None;
    // Seed with multiple classic fixed radii and curvature-dependent local
    // ceilings. No candidate changes the route-wide hardware speed limit.
    for fraction in [0.0, 0.25, 0.5, 0.75, 1.0] {
        let radius = minimum + (maximum - minimum) * fraction;
        for factor in [1.0, 0.75, 0.50, 0.30] {
            let knots: Vec<_> = distances
                .iter()
                .map(|&distance| {
                    let sample = path.at_distance(qty!((distance) m));
                    let bend =
                        (path.limits().lateral_acceleration.value / sample.curvature.abs()).sqrt();
                    Knot {
                        distance,
                        radius,
                        ceiling: (bend * factor).min(hardware).max(minimum_speed),
                    }
                })
                .collect();
            let Some(plan) = evaluate(&knots) else {
                continue;
            };
            if best
                .as_ref()
                .is_none_or(|(_, old)| plan.score.better(old.score, options))
            {
                best = Some((knots, plan));
            }
        }
    }
    let (mut knots, mut plan) = best?;
    // Repair a worst-error or first-contact neighborhood together, then use
    // coordinate descent. A single-knot edit can be too local to slow the
    // vehicle before a curvature transition under the acceleration constraints.
    for _ in 0..3 {
        if plan.score.feasible(options) {
            break;
        }
        let location = plan
            .score
            .first_contact_progress
            .unwrap_or(plan.score.peak_error_progress);
        let mut improved = false;
        for span in [options.knot_spacing.value, 2.0 * options.knot_spacing.value] {
            for radius in [minimum, 0.5 * (minimum + maximum), maximum] {
                for scale in [0.65, 0.85, 1.0] {
                    let mut trial = knots.clone();
                    for k in &mut trial {
                        if (k.distance - location).abs() <= span {
                            k.radius = radius;
                            k.ceiling = (k.ceiling * scale).max(0.08_f64.min(hardware));
                        }
                    }
                    let Some(candidate) = evaluate(&trial) else {
                        continue;
                    };
                    if candidate.score.better(plan.score, options) {
                        knots = trial;
                        plan = candidate;
                        improved = true;
                    }
                }
            }
        }
        if !improved {
            break;
        }
    }
    // Coordinate descent over independent spatial knots, reducing the step
    // after every pass. Full-route simulation captures curvature transitions,
    // actuator delay, speed/lookahead interaction and fitted lateral motion.
    for pass in 0..options.passes.min(4) {
        let step = 0.5_f64.powi(pass as i32);
        for index in 0..knots.len() {
            let radius_delta = (maximum - minimum) * 0.25 * step;
            let speed_delta = hardware * 0.20 * step;
            for (dr, dv) in [
                (-radius_delta, 0.0),
                (radius_delta, 0.0),
                (0.0, -speed_delta),
                (0.0, speed_delta),
            ] {
                let mut trial = knots.clone();
                trial[index].radius = (trial[index].radius + dr).clamp(minimum, maximum);
                trial[index].ceiling = (trial[index].ceiling + dv).clamp(minimum_speed, hardware);
                if trial[index].radius == knots[index].radius
                    && trial[index].ceiling == knots[index].ceiling
                {
                    continue;
                }
                let Some(candidate) = evaluate(&trial) else {
                    continue;
                };
                if candidate.score.better(plan.score, options) {
                    knots = trial;
                    plan = candidate;
                }
            }
        }
    }
    plan.evaluations = evaluations;
    Some(plan)
}
