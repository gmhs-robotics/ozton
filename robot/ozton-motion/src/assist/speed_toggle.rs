/// Toggle between a normal driver effort limit and full output.
#[derive(Clone, Copy)]
pub struct SpeedToggle {
    normal_scale: f64,
    boosted: bool,
    held: bool,
}

impl SpeedToggle {
    pub const fn new(normal_scale: f64) -> Self {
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

impl SpeedToggle {
    pub fn using<F: FnMut() -> bool>(self, read: F) -> super::Bound<Self, F> {
        super::Bound(self, read)
    }
}
