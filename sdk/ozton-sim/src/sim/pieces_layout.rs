//! Official 2026-2027 VEX V5 Override initial pin and cup layout in field coordinates
//! (+X East, +Y North, +Z Up; yaw 0 = North, +CCW), matching `ozton-hub/src/layout.rs`.

use core::f64::consts::{FRAC_PI_2, PI};

/// Pin color variants matching `ozton-hub`'s GPU mesh table.
pub const PIN_VAR_YELLOW: u8 = 0; // (YELLOW, YELLOW)
pub const PIN_VAR_BLUE_YELLOW: u8 = 1; // (BLUE, YELLOW)
pub const PIN_VAR_RED_YELLOW: u8 = 2; // (RED, YELLOW)
pub const PIN_VAR_BLUE_RED: u8 = 3; // (BLUE, RED)
pub const PIN_VAR_RED_BLUE: u8 = 4; // (RED, BLUE)

/// Cup color variants matching `ozton-hub`'s GPU mesh table.
pub const CUP_VAR_UPRIGHT: u8 = 0; // flipped = false (lower grey, upper clear)
pub const CUP_VAR_FLIPPED: u8 = 1; // flipped = true  (lower clear, upper grey)

#[derive(Clone, Copy, Debug)]
pub struct InitialPin {
    pub x_m: f64,
    pub y_m: f64,
    pub yaw: f64,
    pub lying: bool,
    pub variant: u8,
    pub goal: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct InitialCup {
    pub x_m: f64,
    pub y_m: f64,
    pub yaw: f64,
    pub variant: u8,
    pub nested_pin_variant: Option<u8>,
}

const fn mq_pin(x: f64, z_mq: f64, yaw: f64, lying: bool, variant: u8, goal: bool) -> InitialPin {
    InitialPin {
        x_m: x,
        y_m: -z_mq,
        yaw,
        lying,
        variant,
        goal,
    }
}

const fn mq_cup(
    x: f64,
    z_mq: f64,
    flipped: bool,
    yaw: f64,
    nested_pin_variant: Option<u8>,
) -> InitialCup {
    InitialCup {
        x_m: x,
        y_m: -z_mq,
        yaw,
        variant: if flipped {
            CUP_VAR_FLIPPED
        } else {
            CUP_VAR_UPRIGHT
        },
        nested_pin_variant,
    }
}

const NORTH: f64 = 0.0;
const WEST: f64 = FRAC_PI_2;
const SOUTH: f64 = PI;
const EAST: f64 = -FRAC_PI_2;

pub const INITIAL_PINS: [InitialPin; 21] = [
    // 5 goal pins (present in Match, omitted in Skills)
    mq_pin(1.1961, 0.5981, 0.0, false, PIN_VAR_YELLOW, true),
    mq_pin(-0.5981, -1.1961, 0.0, false, PIN_VAR_YELLOW, true),
    mq_pin(0.5981, 1.1961, 0.0, false, PIN_VAR_YELLOW, true),
    // 16 lying floor pins radiating around the 4 anti-diagonal cups
    mq_pin(0.5981, 0.4803, NORTH, true, PIN_VAR_BLUE_YELLOW, false),
    mq_pin(0.7158, 0.5981, EAST, true, PIN_VAR_BLUE_YELLOW, false),
    mq_pin(0.5981, 0.7158, SOUTH, true, PIN_VAR_RED_YELLOW, false),
    mq_pin(1.1961, 1.0786, NORTH, true, PIN_VAR_BLUE_YELLOW, false),
    mq_pin(1.3136, 1.1961, EAST, true, PIN_VAR_BLUE_YELLOW, false),
    mq_pin(1.1961, 1.3136, SOUTH, true, PIN_VAR_RED_YELLOW, false),
    mq_pin(0.4803, 0.5981, WEST, true, PIN_VAR_RED_YELLOW, false),
    mq_pin(1.0786, 1.1961, WEST, true, PIN_VAR_RED_YELLOW, false),
    mq_pin(-0.4803, -0.5981, EAST, true, PIN_VAR_BLUE_YELLOW, false),
    mq_pin(-0.5981, -0.7158, NORTH, true, PIN_VAR_BLUE_YELLOW, false),
    mq_pin(-0.7158, -0.5981, WEST, true, PIN_VAR_RED_YELLOW, false),
    mq_pin(-0.5981, -0.4803, SOUTH, true, PIN_VAR_RED_YELLOW, false),
    mq_pin(-1.0786, -1.1961, EAST, true, PIN_VAR_BLUE_YELLOW, false),
    mq_pin(-1.1961, -1.3136, NORTH, true, PIN_VAR_BLUE_YELLOW, false),
    mq_pin(-1.3136, -1.1961, WEST, true, PIN_VAR_RED_YELLOW, false),
    mq_pin(-1.1961, -1.0786, SOUTH, true, PIN_VAR_RED_YELLOW, false),
    // Remaining 2 goal pins (Midfield + WestNorth)
    mq_pin(0.0, 0.0, 0.0, false, PIN_VAR_YELLOW, true),
    mq_pin(-1.1961, -0.5981, 0.0, false, PIN_VAR_YELLOW, true),
];

pub const INITIAL_CUPS: [InitialCup; 36] = [
    // 24 perimeter wall cups (8 triples, middle cup nests a yellow pin)
    mq_cup(0.6382, 1.7431, false, 0.0, Some(PIN_VAR_YELLOW)),
    mq_cup(0.7202, 1.7431, false, 0.0, None),
    mq_cup(0.5562, 1.7431, false, 0.0, None),
    mq_cup(1.7431, -0.6382, false, 0.0, Some(PIN_VAR_YELLOW)),
    mq_cup(1.7431, -0.7202, false, 0.0, None),
    mq_cup(1.7431, -0.5562, false, 0.0, None),
    mq_cup(-0.6382, -1.7431, false, 0.0, Some(PIN_VAR_YELLOW)),
    mq_cup(-0.7202, -1.7431, false, 0.0, None),
    mq_cup(-0.5562, -1.7431, false, 0.0, None),
    mq_cup(-0.6382, 1.7431, false, 0.0, Some(PIN_VAR_YELLOW)),
    mq_cup(-0.7202, 1.7431, false, 0.0, None),
    mq_cup(-0.5562, 1.7431, false, 0.0, None),
    mq_cup(1.7431, 0.6382, false, 0.0, Some(PIN_VAR_YELLOW)),
    mq_cup(1.7431, 0.7202, false, 0.0, None),
    mq_cup(1.7431, 0.5562, false, 0.0, None),
    mq_cup(0.6382, -1.7431, false, 0.0, Some(PIN_VAR_YELLOW)),
    mq_cup(0.7202, -1.7431, false, 0.0, None),
    mq_cup(0.5562, -1.7431, false, 0.0, None),
    mq_cup(-1.7431, -0.558, false, 0.0, Some(PIN_VAR_YELLOW)),
    mq_cup(-1.7431, -0.476, false, 0.0, None),
    mq_cup(-1.7431, -0.640, false, 0.0, None),
    mq_cup(-1.7431, 0.558, false, 0.0, Some(PIN_VAR_YELLOW)),
    mq_cup(-1.7431, 0.476, false, 0.0, None),
    mq_cup(-1.7431, 0.640, false, 0.0, None),
    // 4 interior diagonal cups with nested yellow pins
    mq_cup(0.5981, -0.5981, true, 0.0, Some(PIN_VAR_YELLOW)),
    mq_cup(1.1961, -1.1961, true, 0.0, Some(PIN_VAR_YELLOW)),
    mq_cup(-0.5981, 0.5981, true, 0.0, Some(PIN_VAR_YELLOW)),
    mq_cup(-1.1961, 1.1961, true, 0.0, Some(PIN_VAR_YELLOW)),
    // 4 interior anti-diagonal cups surrounded by 16 lying pins
    mq_cup(0.5981, 0.5981, true, 0.0, None),
    mq_cup(1.1961, 1.1961, true, 0.0, None),
    mq_cup(-0.5981, -0.5981, true, 0.0, None),
    mq_cup(-1.1961, -1.1961, true, 0.0, None),
    // 4 interior cardinal cups with nested alliance pins
    mq_cup(0.5981, 0.0, true, FRAC_PI_2, Some(PIN_VAR_BLUE_RED)),
    mq_cup(0.0, -0.5981, true, FRAC_PI_2, Some(PIN_VAR_BLUE_RED)),
    mq_cup(0.0, 0.5981, true, FRAC_PI_2, Some(PIN_VAR_RED_BLUE)),
    mq_cup(-0.5981, 0.0, true, FRAC_PI_2, Some(PIN_VAR_RED_BLUE)),
];
