//! Helpers for normalized controller inputs.

/// The three states of a directional command.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Direction {
    Forward,
    #[default]
    Neutral,
    Back,
}

impl Direction {
    /// Decode opposing inputs. Pressing both or neither produces neutral.
    #[must_use]
    pub const fn from_buttons(forward: bool, back: bool) -> Self {
        match (forward, back) {
            (true, false) => Self::Forward,
            (false, true) => Self::Back,
            _ => Self::Neutral,
        }
    }

    /// A signed multiplier for a command magnitude.
    #[must_use]
    pub const fn sign(self) -> i8 {
        match self {
            Self::Forward => 1,
            Self::Neutral => 0,
            Self::Back => -1,
        }
    }
}

/// Stateful rising-edge detector for controller buttons.
#[derive(Clone, Copy, Debug, Default)]
pub struct ButtonEdge(bool);

impl ButtonEdge {
    pub fn pressed(&mut self, down: bool) -> bool {
        let previous = core::mem::replace(&mut self.0, down);
        down && !previous
    }
}

/// Return `true` only on the rising edge when `pressed` transitions from `false` to `true`.
pub fn button_edge(held: &mut bool, pressed: bool) -> bool {
    let previous = core::mem::replace(held, pressed);
    pressed && !previous
}

/// Zero non-finite or neutral inputs while preserving stick magnitude outside the deadzone.
pub fn deadzone(value: f64, threshold: f64) -> f64 {
    if value.is_finite() && value.abs() > threshold {
        value
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn button_edge_fires_once_per_press() {
        let mut held = false;
        assert!(button_edge(&mut held, true));
        assert!(!button_edge(&mut held, true));
        assert!(!button_edge(&mut held, false));
        assert!(button_edge(&mut held, true));
    }
}
