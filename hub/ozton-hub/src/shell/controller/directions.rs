//! One directional event per step, shared by controls, menus and text entry.
use std::time::{Duration, Instant};

use ozton_simulator::protocol::{btn, ControllerInput};

pub(super) const DIRECTIONS: u16 = btn::UP | btn::DOWN | btn::LEFT | btn::RIGHT;
const FIRST_REPEAT: Duration = Duration::from_millis(360);
const REPEAT: Duration = Duration::from_millis(95);

// Separate entry and release thresholds prevent jitter at the dead zone.
// Axes have already been dead-zone corrected and scaled to ±127 by the device.
fn stick(x: i8, y: i8, previous: u16) -> u16 {
    const ENGAGE: u8 = 64;
    const RELEASE: u8 = 40;
    const AXIS_MARGIN: u8 = 16;
    let horizontal = if x > 0 { btn::RIGHT } else { btn::LEFT };
    let vertical = if y > 0 { btn::UP } else { btn::DOWN };
    let (x, y) = (x.unsigned_abs(), y.unsigned_abs());
    if (previous == horizontal && x >= RELEASE && x + AXIS_MARGIN >= y)
        || (previous == vertical && y >= RELEASE && y + AXIS_MARGIN >= x)
    {
        previous
    } else if x.max(y) < ENGAGE {
        0
    } else if x > y {
        horizontal
    } else {
        vertical
    }
}

#[derive(Default)]
pub(super) struct Repeat {
    held: u16,
    next: Option<Instant>,
}

impl Repeat {
    pub fn step(&mut self, input: ControllerInput, taps: u16, now: Instant) -> u16 {
        let dpad = (input.buttons | taps) & DIRECTIONS;
        let dir = if dpad != 0 {
            // Prefer the newly pressed direction for diagonal hats.
            let new = dpad & !self.held;
            let bits = if new.is_power_of_two() && taps & new != 0 {
                new
            } else if dpad & self.held != 0 {
                self.held
            } else {
                dpad
            };
            bits.isolate_lowest_one()
        } else {
            stick(input.left_x, input.left_y, self.held)
        };
        if dir == 0 {
            *self = Self::default();
        } else if dir != self.held || dir & taps != 0 {
            self.held = dir;
            self.next = Some(now + FIRST_REPEAT);
            return dir;
        } else if self.next.is_some_and(|next| now >= next) {
            self.next = Some(now + REPEAT);
            return dir;
        }
        0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drift_diagonal_hysteresis_and_repeat() {
        let mut repeat = Repeat::default();
        let now = Instant::now();
        let mut pad = ControllerInput {
            left_y: 35,
            ..Default::default()
        };
        assert_eq!(repeat.step(pad, 0, now), 0);
        pad.left_y = 80;
        assert_eq!(repeat.step(pad, 0, now), btn::UP);
        pad.left_x = 82;
        assert_eq!(repeat.step(pad, 0, now), 0);
        assert_eq!(repeat.step(pad, 0, now + FIRST_REPEAT), btn::UP);
        pad.left_y = 49;
        assert_eq!(repeat.step(pad, 0, now + FIRST_REPEAT), btn::RIGHT);
        assert_eq!(repeat.step(pad, btn::DOWN, now + FIRST_REPEAT), btn::DOWN);
        assert_eq!(repeat.step(Default::default(), 0, now + FIRST_REPEAT), 0);
    }
}
