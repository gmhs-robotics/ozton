use super::*;

/// Targets supported by the differential feedback controller.
#[derive(Clone, Copy, Debug)]
pub enum DifferentialTarget {
    Turn {
        heading: Angle,
    },
    TurnBy {
        start: Angle,
        sweep: Angle,
    },
    TurnToPoint {
        target: DVec2,
        offset: DVec2,
    },
    Swing {
        heading: Angle,
        hold_left: bool,
    },
    DriveToPoint {
        target: DVec2,
        offset: DVec2,
        reverse: bool,
        maximum_speed: Velocity,
    },
    DriveToPose {
        target: Pose,
        reverse: bool,
        maximum_speed: Velocity,
    },
    DriveDistance {
        meters: Length,
        heading: Option<Angle>,
        maximum_speed: Velocity,
    },
    DriveArc {
        radius: Length,
        sweep: Angle,
        maximum_speed: Velocity,
    },
}

/// Unwrap successive sensor deltas so signed turns can cross the field seam.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct TurnProgress {
    pub(super) previous: Option<Angle>,
    pub(super) swept: f64,
}
impl TurnProgress {
    pub(super) fn update(&mut self, start: Angle, sweep: Angle, heading: Angle) -> f64 {
        let previous = self.previous.replace(heading).unwrap_or(start);
        self.swept += wrap_heading(heading - previous).value;
        sweep.value - self.swept
    }
}

#[cfg(test)]
#[test]
fn signed_turn_keeps_its_direction_across_the_seam() {
    use ozton_math::qty;
    for sign in [-1., 1.] {
        let mut turn = TurnProgress {
            previous: None,
            swept: 0.,
        };
        let start = qty!(170 deg) * sign;
        let sweep = qty!(270 deg) * sign;
        for (index, degrees) in [-100., -10., 80.].into_iter().enumerate() {
            let remaining = turn.update(start, sweep, qty!((degrees) deg) * sign);
            assert!(
                (remaining - sign * (2 - index) as f64 * core::f64::consts::FRAC_PI_2).abs()
                    < 1e-12
            );
        }
    }
}
