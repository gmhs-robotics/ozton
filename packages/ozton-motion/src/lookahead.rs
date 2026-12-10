//! Allocation-free Pure Pursuit lookahead policies.
use core::time::Duration;

use ozton_math::uom::si::f64::{AngularVelocity, Length, Velocity};

/// Measured robot motion and spatial path progress at this control tick.
/// Curvature is signed in inverse metres; velocities are in chassis coordinates.
#[derive(Clone, Copy, Debug)]
pub struct LookaheadContext {
    pub velocity: Velocity,
    pub lateral_velocity: Velocity,
    pub angular_velocity: AngularVelocity,
    pub curvature: f64,
    pub cross_track_error: Length,
    pub remaining_distance: Length,
    pub progress: Length,
    pub reference_velocity: Velocity,
}

/// One offline-optimized lookahead sample at a path arc length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LookaheadPoint {
    pub distance: Length,
    pub radius: Length,
}

impl LookaheadPoint {
    pub const fn new(distance: Length, radius: Length) -> Self {
        Self { distance, radius }
    }
}

/// Interchangeable lookahead strategies. All distances must be positive and finite.
/// Custom functions are noncapturing and may be installed in a const controller.
#[derive(Clone, Copy, Debug)]
pub enum Lookahead {
    Fixed(Length),
    Adaptive {
        minimum: Length,
        maximum: Length,
        horizon: Duration,
    },
    Profiled(&'static [LookaheadPoint]),
    Custom {
        minimum: Length,
        maximum: Length,
        function: fn(LookaheadContext) -> Length,
    },
}

impl PartialEq for Lookahead {
    fn eq(&self, other: &Self) -> bool {
        match (*self, *other) {
            (Self::Fixed(a), Self::Fixed(b)) => a == b,
            (
                Self::Adaptive {
                    minimum: a,
                    maximum: b,
                    horizon: c,
                },
                Self::Adaptive {
                    minimum: d,
                    maximum: e,
                    horizon: f,
                },
            ) => a == d && b == e && c == f,
            (Self::Profiled(a), Self::Profiled(b)) => a == b,
            (
                Self::Custom {
                    minimum: a,
                    maximum: b,
                    function: f,
                },
                Self::Custom {
                    minimum: c,
                    maximum: d,
                    function: g,
                },
            ) => a == c && b == d && core::ptr::fn_addr_eq(f, g),
            _ => false,
        }
    }
}

impl Lookahead {
    pub const fn fixed(radius: Length) -> Self {
        Self::Fixed(radius)
    }

    /// Standard velocity-scaled lookahead, clamped to the specified bounds.
    pub const fn adaptive(minimum: Length, horizon: Duration, maximum: Length) -> Self {
        Self::Adaptive {
            minimum,
            maximum,
            horizon,
        }
    }

    /// Interpolate a precomputed schedule by measured arc-length progress.
    pub const fn profiled(points: &'static [LookaheadPoint]) -> Self {
        Self::Profiled(points)
    }

    /// Invalid custom results fall back to the configured minimum.
    /// Valid results are clamped to the configured bounds.
    pub const fn custom(
        minimum: Length,
        maximum: Length,
        function: fn(LookaheadContext) -> Length,
    ) -> Self {
        Self::Custom {
            minimum,
            maximum,
            function,
        }
    }

    pub fn valid(self) -> bool {
        let positive = |length: Length| length.value.is_finite() && length.value > 0.0;
        let bounds =
            |minimum, maximum| positive(minimum) && positive(maximum) && minimum <= maximum;
        match self {
            Self::Fixed(radius) => positive(radius),
            Self::Adaptive {
                minimum,
                maximum,
                horizon,
            } => bounds(minimum, maximum) && !horizon.is_zero(),
            Self::Custom {
                minimum, maximum, ..
            } => bounds(minimum, maximum),
            Self::Profiled(points) => {
                points
                    .first()
                    .is_some_and(|point| point.distance.value == 0.0)
                    && points
                        .iter()
                        .all(|point| point.distance.value.is_finite() && positive(point.radius))
                    && points
                        .windows(2)
                        .all(|pair| pair[0].distance < pair[1].distance)
            }
        }
    }

    /// Nominal low-speed/start radius for diagnostics, not the live result.
    pub fn nominal(self) -> Length {
        match self {
            Self::Fixed(radius) => radius,
            Self::Adaptive { minimum, .. } | Self::Custom { minimum, .. } => minimum,
            Self::Profiled(points) => points
                .first()
                .map_or(Length::default(), |point| point.radius),
        }
    }

    pub fn radius(self, state: LookaheadContext) -> Length {
        match self {
            Self::Fixed(radius) => radius,
            Self::Adaptive {
                minimum,
                maximum,
                horizon,
            } => {
                let value = state.velocity.value.abs() * horizon.as_secs_f64();
                if value.is_finite() {
                    ozton_math::qty!((value.clamp(minimum.value, maximum.value)) m)
                } else {
                    minimum
                }
            }
            Self::Custom {
                minimum,
                maximum,
                function,
            } => {
                let value = function(state).value;
                if value.is_finite() && value > 0.0 {
                    ozton_math::qty!((value.clamp(minimum.value, maximum.value)) m)
                } else {
                    minimum
                }
            }
            Self::Profiled(points) => {
                Self::interpolate(points, state.progress)
            }
        }
    }
    pub(crate) fn interpolate(points: &[LookaheadPoint], distance: Length) -> Length {
                
                let index = points.partition_point(|point| point.distance <= distance);
                match (
                    index.checked_sub(1).and_then(|i| points.get(i)),
                    points.get(index),
                ) {
                    (Some(a), Some(b)) => {
                        let fraction = ((distance - a.distance).value
                            / (b.distance - a.distance).value)
                            .clamp(0.0, 1.0);
                        a.radius + (b.radius - a.radius) * fraction
                    }
                    (Some(a), None) => a.radius,
                    (None, Some(b)) => b.radius,
                    (None, None) => Length::default(),
                }
    }

}

#[cfg(test)]
mod tests {
    use ozton_math::qty;

    use super::*;

    fn state(speed: f64, progress: f64) -> LookaheadContext {
        LookaheadContext {
            velocity: qty!((speed) m/s),
            lateral_velocity: qty!(0 m/s),
            angular_velocity: qty!(0 rad/s),
            curvature: 0.0,
            cross_track_error: qty!(0 m),
            remaining_distance: qty!(2 m),
            progress: qty!((progress) m),
            reference_velocity: qty!(1 m/s),
        }
    }

    #[test]
    fn adaptive_uses_measured_speed_in_both_directions_and_caps_outliers() {
        let policy = Lookahead::adaptive(qty!(0.24 m), Duration::from_millis(280), qty!(0.42 m));
        assert!(policy.valid());
        for speed in [-3.0_f64, -1.25, 0.0, 0.5, 1.25, 3.0] {
            let expected = (speed.abs() * 0.28).clamp(0.24, 0.42);
            assert!((policy.radius(state(speed, 0.0)).value - expected).abs() < 1e-12);
        }
        assert_eq!(policy.radius(state(f64::NAN, 0.0)), qty!(0.24 m));
    }

    #[test]
    fn profiled_interpolates_and_clamps_to_schedule_endpoints() {
        static POINTS: [LookaheadPoint; 2] = [
            LookaheadPoint::new(qty!(0 m), qty!(0.2 m)),
            LookaheadPoint::new(qty!(1 m), qty!(0.4 m)),
        ];
        let policy = Lookahead::profiled(&POINTS);
        assert!(policy.valid());
        assert!((policy.radius(state(0.0, 0.5)).value - 0.3).abs() < 1e-12);
        assert_eq!(policy.radius(state(0.0, 2.0)), qty!(0.4 m));
        assert!(!Lookahead::profiled(&[]).valid());
    }

    #[test]
    fn custom_is_bounded_and_invalid_output_is_safe() {
        let policy = Lookahead::custom(qty!(0.2 m), qty!(0.5 m), |s| qty!((s.velocity.value) m));
        assert!(policy.valid());
        assert_eq!(policy.radius(state(1.0, 0.0)), qty!(0.5 m));
        assert_eq!(policy.radius(state(-1.0, 0.0)), qty!(0.2 m));
        assert_eq!(policy.radius(state(f64::NAN, 0.0)), qty!(0.2 m));
    }
}
