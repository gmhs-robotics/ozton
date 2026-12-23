//! Official 2026-2027 VEX V5 Override initial pin and cup layout in field coordinates
//! (+X East, +Y North, +Z Up; yaw 0 = North, +CCW).

use core::f64::consts::{FRAC_PI_2, PI};

use super::*;
/// Cup color variants matching `ozton-hub`'s GPU mesh table.
const CUP_VAR_UPRIGHT: u8 = 0; // flipped = false (lower grey, upper clear)
const CUP_VAR_FLIPPED: u8 = 1; // flipped = true  (lower clear, upper grey)

#[derive(Clone, Copy, Debug)]
struct InitialPin {
    x_m: f64,
    y_m: f64,
    yaw: f64,
    lying: bool,
    variant: u8,
    goal: bool,
}

#[derive(Clone, Copy, Debug)]
struct InitialCup {
    x_m: f64,
    y_m: f64,
    yaw: f64,
    variant: u8,
    nested_pin_variant: Option<u8>,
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
        variant: if !flipped {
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

const INITIAL_PINS: [InitialPin; 21] = [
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

const INITIAL_CUPS: [InitialCup; 36] = [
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

pub(super) fn populate(field: &mut FieldSpec, skills: bool) {
    for (i, c) in INITIAL_CUPS.iter().enumerate() {
        field.pieces.push(GamePieceSpec {
            id: format!("cup_{i}"),
            kind: GamePieceKind::Cup,
            variant: c.variant,
            shape: None,
            static_body: false,
            pos_m: [c.x_m, c.y_m, 0.0825],
            quat_xyzw: Rotation::from_rotation_z(c.yaw).to_array(),
            mass_kg: 0.115,
            radius_m: 0.0398,
            half_len_m: 0.0825,
            pin_halves: None,
            cup_top_opaque: c.variant == CUP_VAR_FLIPPED,
            nested_in: None,
        });
    }
    for (i, c) in INITIAL_CUPS.iter().enumerate() {
        if let Some(v) = c.nested_pin_variant {
            add_pin(
                field,
                [c.x_m, c.y_m, 0.1675],
                Rotation::from_rotation_z(c.yaw),
                v,
                Some(i),
            );
        }
    }
    for p in INITIAL_PINS {
        if p.goal && skills {
            continue;
        }
        let z = if p.lying {
            0.039
        } else {
            field
                .goals
                .iter()
                .find(|goal| goal.center_m == [p.x_m, p.y_m])
                .expect("initial goal position")
                .top_m
                + 0.002
        };
        let tilt = if p.lying { -FRAC_PI_2 } else { 0. };
        add_pin(
            field,
            [p.x_m, p.y_m, z],
            Rotation::from_rotation_z(p.yaw) * Rotation::from_rotation_x(tilt),
            p.variant,
            None,
        );
    }
}

fn add_pin(
    field: &mut FieldSpec,
    pos_m: [f64; 3],
    q: Rotation,
    variant: u8,
    nested_in: Option<usize>,
) {
    field.pieces.push(pin(
        field.pieces.len() - INITIAL_CUPS.len(),
        pos_m,
        q,
        variant,
        nested_in,
    ));
}
