//! Fixed geometric Pure Pursuit lookahead radius.
use ozton_math::uom::si::f64::Length;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lookahead(Length);

impl Lookahead {
    pub const fn fixed(radius: Length) -> Self {
        Self(radius)
    }

    pub fn valid(self) -> bool {
        self.0.value.is_finite() && self.0.value > 0.0
    }

    pub const fn nominal(self) -> Length {
        self.0
    }
}
