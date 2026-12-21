//! VEX V5 component classification and nominal mechanical dimensions in SI units.

use ozton_sim_core::{spec::INCH_M, MotorGearset};

use crate::math::{V, X, Z};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sensor {
    Imu,
    Distance,
    Rotation,
    Optical,
    Gps,
    Vision,
    Radio,
    Bumper,
    Limit,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wheel {
    Omni,
    Traction,
    Mecanum,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Component {
    Motor(MotorGearset),
    Cartridge(MotorGearset),
    Wheel(Wheel, f64),
    Roller(f64),
    Sensor(Sensor),
    Brain,
    Battery,
    Cylinder(f64),
    Reservoir,
    Solenoid,
    Gear(u16),
    Sprocket(u16),
    Rack,
    Channel,
    Shaft,
    Unknown,
}

pub const PITCH_RADIUS_PER_TOOTH: f64 = 0.000529;
const SPUR_TEETH: [u16; 7] = [12, 24, 36, 48, 60, 72, 84];

fn clean_text(raw: &str) -> String {
    raw.chars()
        .filter(|&c| {
            !matches!(
                c,
                '\u{200b}'..='\u{200f}' | '\u{202a}'..='\u{202e}' | '\u{feff}'
            )
        })
        .map(|c| if c == '\u{00a0}' { ' ' } else { c.to_ascii_lowercase() })
        .collect()
}

pub fn recognize(name: &str, part_number: &str, dimensions: Option<V>) -> Component {
    use self::Sensor as S;
    use self::Wheel as W;
    use Component::*;

    let s = clean_text(&format!("{name} {part_number}"));
    let has = |keys: &[&str]| keys.iter().any(|key| s.contains(key));

    // Ignore passive fasteners, inserts, collars, retainers, adapters, clips, and spacers.
    if has(&[
        "screw",
        "hex nut",
        "nylock",
        "keps",
        "washer",
        "spacer",
        "standoff",
        "connector pin",
        "shaft collar",
        "shaft insert",
        "gear insert",
        "shaft adapter",
        "bearing",
        "retainer",
        "battery clip",
        "cable",
    ]) {
        return Unknown;
    }

    for (sku, component) in [
        ("276-4855", Sensor(S::Imu)),
        ("276-4852", Sensor(S::Distance)),
        ("276-6050", Sensor(S::Rotation)),
        ("276-7043", Sensor(S::Optical)),
        ("276-7405", Sensor(S::Gps)),
        ("276-4850", Sensor(S::Vision)),
        ("276-4831", Sensor(S::Radio)),
        ("276-4810", Brain),
        ("276-2194", Brain),
        ("276-4811", Battery),
        ("276-4841", Cartridge(MotorGearset::Red)),
        ("276-4842", Cartridge(MotorGearset::Green)),
        ("276-4843", Cartridge(MotorGearset::Blue)),
        ("276-1497", Wheel(W::Traction, 2.0 * INCH_M)),
        ("276-7040", Motor(MotorGearset::Exp)),
    ] {
        if s.contains(sku) {
            return component;
        }
    }

    let gearset = if has(&["5.5", "exp motor", "276-7040"]) {
        MotorGearset::Exp
    } else if has(&["blue", "600", "6:1"]) {
        MotorGearset::Blue
    } else if has(&["red", "100", "36:1"]) {
        MotorGearset::Red
    } else {
        MotorGearset::Green
    };

    if has(&["cartridge", "gearset"]) {
        return Cartridge(gearset);
    }
    if has(&["motor", "276-4840"]) && !has(&["mount", "bracket", "cover"]) {
        return Motor(gearset);
    }

    for (keys, kind) in [
        (&["inertial", "imu"][..], S::Imu),
        (&["distance", "range sensor"], S::Distance),
        (&["rotation", "encoder"], S::Rotation),
        (&["optical"], S::Optical),
        (&["gps"], S::Gps),
        (&["vision"], S::Vision),
        (&["radio"], S::Radio),
        (&["bumper"], S::Bumper),
        (&["limit switch", "limit_switch"], S::Limit),
    ] {
        if has(keys) {
            return Sensor(kind);
        }
    }

    if has(&["brain", "cortex"]) && !has(&["mount", "bracket", "cover", "holder", "plate"]) {
        return Brain;
    }
    if has(&["battery"]) {
        return Battery;
    }
    if has(&["solenoid"]) {
        return Solenoid;
    }
    if has(&["reservoir", "air tank"]) {
        return Reservoir;
    }
    if has(&["cylinder", "pneumatic piston"]) {
        return Cylinder(if s.contains("75") {
            0.075
        } else if s.contains("25") {
            0.025
        } else {
            0.05
        });
    }
    if has(&["rack"]) && !s.contains("track") {
        return Rack;
    }
    if has(&["channel", "c channel", "c-channel"]) {
        return Channel;
    }

    let mut size = dimensions.unwrap_or_default();
    size.sort_by(f64::total_cmp);
    let [thin, mid, d] = size;
    let round = d > 0.0 && (mid - d).abs() < 0.002;
    let teeth = s
        .split(|c: char| !c.is_ascii_digit())
        .filter_map(|v| v.parse::<u16>().ok());

    if has(&["sprocket"]) {
        if let Some(t) = teeth.clone().find(|t| (6..=30).contains(t)) {
            return Sprocket(t);
        }
    } else if (has(&["gear"])
        || s.split_whitespace()
            .any(|w| w.ends_with('t') && w[..w.len() - 1].parse::<u16>().is_ok()))
        && let Some(t) = teeth.clone().find(|t| SPUR_TEETH.contains(t))
    {
        return Gear(t);
    }

    if has(&["shaft", "axle"]) {
        return Shaft;
    }

    let radius = if has(&["2.75", "2 3/4", "2-3/4", "2¾"]) {
        1.375 * INCH_M
    } else if has(&["3.25", "3 1/4", "3-1/4", "3¼"]) {
        1.625 * INCH_M
    } else if has(&["4\"", "4 in", "4in", "4-inch"]) {
        2.0 * INCH_M
    } else if has(&["2\"", "2 in", "2in"]) {
        1.0 * INCH_M
    } else if round {
        d / 2.0
    } else {
        2.0 * INCH_M
    };

    if has(&["flex", "roller"]) {
        return Roller(radius);
    }
    if has(&["wheel", "omni", "mecanum", "traction"]) {
        let kind = if s.contains("mecanum") {
            W::Mecanum
        } else if has(&["traction", "grip"]) {
            W::Traction
        } else {
            W::Omni
        };
        return Wheel(kind, radius);
    }

    if round
        && thin >= 0.012
        && [2.0, 2.75, 3.25, 4.0]
            .iter()
            .any(|inch| (inch * INCH_M - d).abs() < 0.002)
    {
        return Wheel(W::Omni, d / 2.0);
    }
    if round
        && (0.002..0.012).contains(&thin)
        && let Some(t) = SPUR_TEETH
            .iter()
            .find(|t| ((**t as f64 + 2.0) * 2.0 * PITCH_RADIUS_PER_TOOTH - d).abs() < 0.0015)
    {
        return Gear(*t);
    }
    if d > 0.02
        && (mid - thin).abs() < 0.0005
        && [0.003175, 0.00635]
            .iter()
            .any(|w| (w - mid).abs() < 0.0004)
    {
        return Shaft;
    }
    if (mid - 0.03175).abs() < 0.001 && (thin - 0.0127).abs() < 0.001 && d > 0.05 {
        return Channel;
    }
    Unknown
}

impl Component {
    pub(crate) fn is_rotary_wheel(self) -> bool {
        matches!(self, Self::Wheel(..) | Self::Roller(_))
    }

    pub(crate) fn defaults(self) -> (V, f64) {
        use Component::*;
        match self {
            Motor(MotorGearset::Exp) => ([0.033, 0.046, 0.04], 0.075),
            Motor(_) => ([0.05, 0.071, 0.051], 0.158),
            Wheel(_, r) => ([0.025, 2.0 * r, 2.0 * r], 0.095),
            Roller(r) => ([0.025, 2.0 * r, 2.0 * r], 0.055),
            Gear(n) | Sprocket(n) => {
                let d = (n as f64 + 2.0) * 2.0 * PITCH_RADIUS_PER_TOOTH;
                ([0.01, d, d], 0.01 * d * d * 800.0)
            }
            Channel => ([0.03175, 0.3175, 0.0127], 0.104),
            Shaft => ([0.1, 0.003175, 0.003175], 0.008),
            Cylinder(s) => ([0.015, 0.015, s + 0.055], 0.056),
            Brain => ([0.14, 0.097, 0.035], 0.28),
            Battery => ([0.132, 0.055, 0.035], 0.36),
            Reservoir => ([0.05, 0.05, 0.17], 0.14),
            Sensor(_) => ([0.025, 0.025, 0.03], 0.025),
            _ => ([0.0254; 3], 0.02),
        }
    }

    pub(crate) fn axis(self, size: V) -> V {
        let mut axis = [0.0; 3];
        let cmp = |a: &usize, b: &usize| size[*a].total_cmp(&size[*b]);
        let index = match self {
            Self::Wheel(..) | Self::Roller(_) | Self::Gear(_) | Self::Sprocket(_) => {
                (0..3).min_by(cmp).unwrap()
            }
            Self::Shaft => (0..3).max_by(cmp).unwrap(),
            Self::Cylinder(_) => return Z,
            _ => return X,
        };
        axis[index] = 1.0;
        axis
    }
}
