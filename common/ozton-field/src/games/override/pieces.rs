//! Initial Override pieces in field right, forward, up coordinates.

use crate::catalog::{initial, stack};

#[derive(Clone, Copy, Debug)]
pub struct PinPlacement {
    pub center_m: [f64; 2],
    pub yaw_rad: f64,
    pub lying: bool,
    pub variant: u8,
    pub goal: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct CupPlacement {
    pub center_m: [f64; 2],
    pub yaw_rad: f64,
    pub gray_up: bool,
    pub nested_pin_variant: Option<u8>,
}

const fn pins() -> [PinPlacement; initial::PINS.len()] {
    let mut placements = [PinPlacement {
        center_m: [0.0; 2],
        yaw_rad: 0.0,
        lying: false,
        variant: 0,
        goal: false,
    }; initial::PINS.len()];
    let mut index = 0;
    while index < placements.len() {
        let (x, y, yaw, lying, variant, goal) = initial::PINS[index];
        assert!(variant >= 0 && variant < stack::PIN_VARIANTS as i64);
        placements[index] = PinPlacement {
            center_m: [x, y],
            yaw_rad: yaw.to_radians(),
            lying,
            variant: variant as u8,
            goal,
        };
        index += 1;
    }
    placements
}

const fn cups() -> [CupPlacement; initial::CUPS.len()] {
    let mut placements = [CupPlacement {
        center_m: [0.0; 2],
        yaw_rad: 0.0,
        gray_up: false,
        nested_pin_variant: None,
    }; initial::CUPS.len()];
    let mut index = 0;
    while index < placements.len() {
        let (x, y, yaw, gray_up, variant) = initial::CUPS[index];
        assert!(variant >= -1 && variant < stack::PIN_VARIANTS as i64);
        placements[index] = CupPlacement {
            center_m: [x, y],
            yaw_rad: yaw.to_radians(),
            gray_up,
            nested_pin_variant: if variant == -1 {
                None
            } else {
                Some(variant as u8)
            },
        };
        index += 1;
    }
    placements
}

pub const PINS: [PinPlacement; initial::PINS.len()] = pins();
pub const CUPS: [CupPlacement; initial::CUPS.len()] = cups();
