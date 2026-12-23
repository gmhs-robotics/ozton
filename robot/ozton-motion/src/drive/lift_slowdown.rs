use std::time::Duration;

use ozton_drivetrain::Drivetrain;

use super::DriveAssist;

/// Scales differential driver effort linearly with a measured mechanism extension.
pub struct LiftSlowdown {
    minimum_scale: f64,
    scale: f64,
}

impl LiftSlowdown {
    pub fn new(minimum_scale: f64) -> Self {
        let minimum_scale = if minimum_scale.is_finite() {
            minimum_scale.clamp(0.0, 1.0)
        } else {
            0.5
        };
        Self {
            minimum_scale,
            scale: minimum_scale,
        }
    }

    /// Set normalized extension; missing feedback conservatively uses full extension.
    pub fn update(&mut self, extension: Option<f64>) {
        let fraction = extension
            .filter(|x| x.is_finite())
            .map_or(1.0, |x| x.clamp(0.0, 1.0));
        self.scale = 1.0 - (1.0 - self.minimum_scale) * fraction;
    }

    pub fn scale(&self) -> f64 {
        self.scale
    }
}

impl<M, T, L> DriveAssist<M, T, L> for LiftSlowdown {
    fn apply(&mut self, forward: &mut f64, turn: &mut f64, _: &Drivetrain<M, T, L>, _: Duration) {
        *forward *= self.scale;
        *turn *= self.scale;
    }
}

#[cfg(test)]
mod lift_slowdown_tests {
    use super::LiftSlowdown;

    #[test]
    fn scales_with_extension_and_recovers_after_missing_feedback() {
        let mut assist = LiftSlowdown::new(0.5);
        for (height, expected) in [
            (Some(0.0), 1.0),
            (Some(0.5), 0.75),
            (Some(1.0), 0.5),
            (None, 0.5),
            (Some(f64::NAN), 0.5),
            (Some(0.0), 1.0),
        ] {
            assist.update(height);
            assert_eq!(assist.scale(), expected);
        }
    }
}
