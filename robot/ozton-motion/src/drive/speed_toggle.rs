use std::time::Duration;

use ozton_drivetrain::Drivetrain;

use super::DriveAssist;

/// Toggle between a normal driver effort limit and full output.
pub struct SpeedToggle {
    normal_scale: f64,
    boosted: bool,
    held: bool,
}

impl SpeedToggle {
    pub fn new(normal_scale: f64) -> Self {
        Self {
            normal_scale: if normal_scale.is_finite() {
                normal_scale.clamp(0.0, 1.0)
            } else {
                0.75
            },
            boosted: false,
            held: false,
        }
    }

    /// Update from a button level; only the rising edge changes the mode.
    /// Returns true when the mode changes.
    pub fn update(&mut self, pressed: bool) -> bool {
        let rising = pressed && !self.held;
        self.held = pressed;
        if rising {
            self.boosted = !self.boosted;
        }
        rising
    }

    pub fn scale(&self) -> f64 {
        if self.boosted { 1.0 } else { self.normal_scale }
    }

    /// Return to normal mode and require release before another toggle.
    pub fn reset(&mut self) {
        self.boosted = false;
        self.held = true;
    }
}

impl<M, T, L> DriveAssist<M, T, L> for SpeedToggle {
    fn apply(&mut self, forward: &mut f64, turn: &mut f64, _: &Drivetrain<M, T, L>, _: Duration) {
        // Normalize mixed differential effort before scaling so full throttle
        // plus steering cannot bypass the selected cap.
        let peak = (forward.abs() + turn.abs()).max(1.0);
        let scale = self.scale() / peak;
        *forward *= scale;
        *turn *= scale;
    }

    fn reset(&mut self) {
        SpeedToggle::reset(self);
    }
}

#[cfg(test)]
mod speed_toggle_tests {
    use super::SpeedToggle;

    #[test]
    fn toggles_once_per_press_and_resets_on_disconnect() {
        let mut assist = SpeedToggle::new(0.75);
        assert_eq!(assist.scale(), 0.75);
        assert!(assist.update(true));
        assert_eq!(assist.scale(), 1.0);
        assert!(!assist.update(true));
        assert!(!assist.update(false));
        assert!(assist.update(true));
        assert_eq!(assist.scale(), 0.75);
        assist.reset();
        assert!(!assist.update(true));
        assert!(!assist.update(false));
        assert!(assist.update(true));
        assert_eq!(assist.scale(), 1.0);
    }
}
