//! Nominal in-field Override arrangement, in metres in the field mesh's X/Z axes.
//! This is reference geometry only; scoring objects are not tracked by telemetry.
pub const RED: u32 = 13707826;
pub const BLUE: u32 = 2907094;
pub const YELLOW: u32 = 15779114;
pub const CLEAR: u32 = 14084351;
pub const GREY: u32 = 4869202;
#[derive(Clone, Copy)]
pub struct Pin {
    pub x: f32,
    pub z: f32,
    pub q: [f32; 4],
    pub lower: u32,
    pub upper: u32,
    pub goal: bool,
}
const fn pin(x: f32, z: f32, q: [f32; 4], lower: u32, upper: u32, goal: bool) -> Pin {
    Pin {
        x,
        z,
        q,
        lower,
        upper,
        goal,
    }
}
const U: [f32; 4] = [0.0, 0.0, 0.0, 1.0];
const Q: f32 = std::f32::consts::FRAC_1_SQRT_2;
const NORTH: [f32; 4] = [-Q, 0.0, 0.0, Q];
const SOUTH: [f32; 4] = [Q, 0.0, 0.0, Q];
const EAST: [f32; 4] = [0.0, 0.0, -Q, Q];
const WEST: [f32; 4] = [0.0, 0.0, Q, Q];
pub const PINS: &[Pin] = &[
    pin(1.1961, 0.5981, U, YELLOW, YELLOW, true),
    pin(-0.5981, -1.1961, U, YELLOW, YELLOW, true),
    pin(0.5981, 1.1961, U, YELLOW, YELLOW, true),
    pin(0.5981, 0.4803, NORTH, BLUE, YELLOW, false),
    pin(0.7158, 0.5981, EAST, BLUE, YELLOW, false),
    pin(0.5981, 0.7158, SOUTH, RED, YELLOW, false),
    pin(1.1961, 1.0786, NORTH, BLUE, YELLOW, false),
    pin(1.3136, 1.1961, EAST, BLUE, YELLOW, false),
    pin(1.1961, 1.3136, SOUTH, RED, YELLOW, false),
    pin(0.4803, 0.5981, WEST, RED, YELLOW, false),
    pin(1.0786, 1.1961, WEST, RED, YELLOW, false),
    pin(-0.4803, -0.5981, EAST, BLUE, YELLOW, false),
    pin(-0.5981, -0.7158, NORTH, BLUE, YELLOW, false),
    pin(-0.7158, -0.5981, WEST, RED, YELLOW, false),
    pin(-0.5981, -0.4803, SOUTH, RED, YELLOW, false),
    pin(-1.0786, -1.1961, EAST, BLUE, YELLOW, false),
    pin(-1.1961, -1.3136, NORTH, BLUE, YELLOW, false),
    pin(-1.3136, -1.1961, WEST, RED, YELLOW, false),
    pin(-1.1961, -1.0786, SOUTH, RED, YELLOW, false),
    pin(0.0, 0.0, U, YELLOW, YELLOW, true),
    pin(-1.1961, -0.5981, U, YELLOW, YELLOW, true),
];
#[derive(Clone, Copy)]
pub struct Cup {
    pub x: f32,
    pub z: f32,
    pub flipped: bool,
    pub yaw: f32,
    pub nested: Option<(u32, u32)>,
}
const fn cup(x: f32, z: f32, flipped: bool, yaw: f32, nested: Option<(u32, u32)>) -> Cup {
    Cup {
        x,
        z,
        flipped,
        yaw,
        nested,
    }
}
const Y: Option<(u32, u32)> = Some((YELLOW, YELLOW));
const H: f32 = std::f32::consts::FRAC_PI_2;
pub const CUPS: &[Cup] = &[
    cup(0.6382, 1.7431, false, 0.0, Y),
    cup(0.7202, 1.7431, false, 0.0, None),
    cup(0.5562, 1.7431, false, 0.0, None),
    cup(1.7431, -0.6382, false, 0.0, Y),
    cup(1.7431, -0.7202, false, 0.0, None),
    cup(1.7431, -0.5562, false, 0.0, None),
    cup(-0.6382, -1.7431, false, 0.0, Y),
    cup(-0.7202, -1.7431, false, 0.0, None),
    cup(-0.5562, -1.7431, false, 0.0, None),
    cup(-0.6382, 1.7431, false, 0.0, Y),
    cup(-0.7202, 1.7431, false, 0.0, None),
    cup(-0.5562, 1.7431, false, 0.0, None),
    cup(1.7431, 0.6382, false, 0.0, Y),
    cup(1.7431, 0.7202, false, 0.0, None),
    cup(1.7431, 0.5562, false, 0.0, None),
    cup(0.6382, -1.7431, false, 0.0, Y),
    cup(0.7202, -1.7431, false, 0.0, None),
    cup(0.5562, -1.7431, false, 0.0, None),
    cup(-1.7431, -0.558, false, 0.0, Y),
    cup(-1.7431, -0.476, false, 0.0, None),
    cup(-1.7431, -0.640, false, 0.0, None),
    cup(-1.7431, 0.558, false, 0.0, Y),
    cup(-1.7431, 0.476, false, 0.0, None),
    cup(-1.7431, 0.640, false, 0.0, None),
    cup(0.5981, -0.5981, true, 0.0, Y),
    cup(1.1961, -1.1961, true, 0.0, Y),
    cup(-0.5981, 0.5981, true, 0.0, Y),
    cup(-1.1961, 1.1961, true, 0.0, Y),
    cup(0.5981, 0.5981, true, 0.0, None),
    cup(1.1961, 1.1961, true, 0.0, None),
    cup(-0.5981, -0.5981, true, 0.0, None),
    cup(-1.1961, -1.1961, true, 0.0, None),
    cup(0.5981, 0.0, true, H, Some((BLUE, RED))),
    cup(0.0, -0.5981, true, H, Some((BLUE, RED))),
    cup(0.0, 0.5981, true, H, Some((RED, BLUE))),
    cup(-0.5981, 0.0, true, H, Some((RED, BLUE))),
];
