//! Override stacks. CAD halves share a divider origin, ordered lower then upper.
use super::initial::NESTED_PIN_CLEARANCE_M;

include!(concat!(env!("OUT_DIR"), "/piece_geometry.rs"));

/// Solver separation along the cup axis, measured between the two dividers.
pub const NESTED_PIN_OFFSET_M: f64 = {
    assert!(NESTED_PIN_CLEARANCE_M >= 0.);
    NESTED_PIN_CONTACT_M + NESTED_PIN_CLEARANCE_M
};

/// Position a pin relative to the nominal cup center, before independent loader offsets.
pub fn nested_pin_center_m(center: [f64; 3], axis: [f64; 3], below: bool) -> [f64; 3] {
    let offset = if below {
        -NESTED_PIN_OFFSET_M
    } else {
        NESTED_PIN_OFFSET_M
    };
    core::array::from_fn(|i| center[i] + axis[i] * offset)
}

// These indices are also part of the recording format.
pub const PIN_YELLOW: u8 = 0;
pub const PIN_BLUE_YELLOW: u8 = 1;
pub const PIN_RED_YELLOW: u8 = 2;
pub const PIN_BLUE_RED: u8 = 3;
pub const PIN_RED_BLUE: u8 = 4;
pub const PIN_VARIANTS: usize = 5;

/// Build the same variants from physics colors or renderer finishes.
pub const fn pin_halves<T: Copy>(yellow: T, blue: T, red: T) -> [[T; 2]; PIN_VARIANTS] {
    let mut halves = [[yellow, yellow]; PIN_VARIANTS];
    halves[PIN_BLUE_YELLOW as usize] = [blue, yellow];
    halves[PIN_RED_YELLOW as usize] = [red, yellow];
    halves[PIN_BLUE_RED as usize] = [blue, red];
    halves[PIN_RED_BLUE as usize] = [red, blue];
    halves
}

/// Cup variants are indexed by whether the opaque end faces up.
pub const fn cup_halves<T: Copy>(gray: T, clear: T) -> [[T; 2]; 2] {
    [[gray, clear], [clear, gray]]
}
