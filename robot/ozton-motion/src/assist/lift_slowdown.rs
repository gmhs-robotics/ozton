/// Scales differential driver effort linearly with a measured mechanism extension.
#[derive(Clone, Copy)]
pub struct LiftSlowdown {
    minimum_scale: f64,
    scale: f64,
}

impl LiftSlowdown {
    pub const fn new(minimum_scale: f64) -> Self {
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

impl LiftSlowdown {
    pub fn using<F: FnMut() -> Option<f64>>(self, read: F) -> super::Bound<Self, F> {
        super::Bound(self, read)
    }
}
