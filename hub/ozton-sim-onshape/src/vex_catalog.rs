//! VEX V5 component recognition scoped cleanly to current drivetrain CAD components
//! (`28002A`: 11W & 5.5W motors, omni/traction wheels, HS & LS gears, channels, shafts)
//! plus architectural slots for upcoming active components (Brain, Battery, Distance, Rotation, IMU, Radio).

use ozton_sim_core::{
    CadSensorKind, GearSeries, MotorGearset, WheelSurfaceKind, spec::INCH_M,
};

use crate::math::{V, X};

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Component {
    /// VEX V5 11W Smart Motor (Red/Green/Blue) or 5.5W EXP Smart Motor.
    Motor(MotorGearset),
    /// Omni-directional or solid traction wheel with nominal outer radius (m).
    Wheel(WheelSurfaceKind, f64),
    /// High-Strength or Low-Strength spur gear (metadata only; never used to infer mates).
    Gear(GearSeries, u16),
    /// Active VEX V5 sensor (Distance, Rotation, IMU, Radio).
    Sensor(CadSensorKind),
    Brain,
    Battery,
    Channel,
    Shaft,
    Unknown,
}

const SPUR_TEETH: [u16; 7] = [12, 24, 36, 48, 60, 72, 84];

/// Strip zero-width invisible directional marks and normalize whitespace for clean UI labels.
pub fn clean_display_name(raw: &str) -> String {
    let cleaned: String = raw
        .chars()
        .filter(|&c| {
            !matches!(
                c,
                '\u{200b}'..='\u{200f}' | '\u{202a}'..='\u{202e}' | '\u{feff}'
            )
        })
        .map(|c| if c == '\u{00a0}' { ' ' } else { c })
        .collect();
    cleaned.split_whitespace().collect::<Vec<_>>().join(" ")
}

fn normalized_lower(name: &str, part_number: &str) -> String {
    clean_display_name(&format!("{name} {part_number}")).to_ascii_lowercase()
}

pub fn recognize(name: &str, part_number: &str, dimensions: Option<V>) -> Component {
    use Component::*;

    let s = normalized_lower(name, part_number);
    let has = |keys: &[&str]| keys.iter().any(|key| s.contains(key));

    // Ignore passive fasteners, inserts, collars, adapters, spacers, and bearings.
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
    ]) {
        return Unknown;
    }

    // Recognize V5 11W & 5.5W Smart Motors BEFORE cartridge SKUs (note: VEX libraries frequently
    // label 5.5W motors as "V5 Smart Motor (5.5W) (276-4842)").
    let is_motor_name =
        has(&["motor", "276-4840", "276-7040"]) && !has(&["mount", "bracket", "cover", "cartridge"]);
    if is_motor_name {
        let gearset = if has(&["5.5", "exp", "276-7040"]) {
            MotorGearset::Exp
        } else if has(&["blue", "600", "6:1"]) {
            MotorGearset::Blue
        } else if has(&["red", "100", "36:1"]) {
            MotorGearset::Red
        } else {
            MotorGearset::Green
        };
        return Motor(gearset);
    }

    // Explicit VEX V5 active component SKUs.
    for (sku, component) in [
        ("276-4855", Sensor(CadSensorKind::Imu)),
        ("276-4852", Sensor(CadSensorKind::Distance)),
        ("276-6050", Sensor(CadSensorKind::Rotation)),
        ("276-4831", Sensor(CadSensorKind::Radio)),
        ("276-4810", Brain),
        ("276-2194", Brain),
        ("276-4811", Battery),
        ("276-8106", Wheel(WheelSurfaceKind::Omni, 1.375 * INCH_M)),
        ("276-1497", Wheel(WheelSurfaceKind::Traction, 2.0 * INCH_M)),
    ] {
        if s.contains(sku) {
            return component;
        }
    }

    for (keys, kind) in [
        (&["inertial", "imu"][..], CadSensorKind::Imu),
        (&["distance", "range sensor"], CadSensorKind::Distance),
        (&["rotation", "encoder"], CadSensorKind::Rotation),
        (&["radio"], CadSensorKind::Radio),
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
    if has(&["channel", "c channel", "c-channel"]) {
        return Channel;
    }

    let mut size = dimensions.unwrap_or_default();
    size.sort_by(f64::total_cmp);
    let [_thin, mid, d] = size;
    let round = d > 0.0 && (mid - d).abs() < 0.0025;

    if has(&["wheel", "omni", "traction"]) {
        let radius = if has(&["2.75", "2 3/4", "2-3/4", "2¾"]) {
            1.375 * INCH_M
        } else if has(&["3.25", "3 1/4", "3-1/4", "3¼"]) {
            1.625 * INCH_M
        } else if has(&["4\"", "4 in", "4in", "4-inch"]) {
            2.0 * INCH_M
        } else if has(&["2\"", "2 in", "2in"]) {
            1.0 * INCH_M
        } else if round {
            d * 0.5
        } else {
            1.375 * INCH_M
        };
        let kind = if has(&["traction", "grip"]) && !has(&["omni"]) {
            WheelSurfaceKind::Traction
        } else {
            WheelSurfaceKind::Omni
        };
        return Wheel(kind, radius);
    }

    let teeth = s
        .split(|c: char| !c.is_ascii_digit())
        .filter_map(|v| v.parse::<u16>().ok());
    if (has(&["gear"])
        || s.split_whitespace()
            .any(|w| w.ends_with('t') && w[..w.len() - 1].parse::<u16>().is_ok()))
        && let Some(t) = teeth.into_iter().find(|t| SPUR_TEETH.contains(t))
    {
        let series = if has(&["high strength", "hs ", "hs-"]) {
            GearSeries::HighStrength
        } else {
            GearSeries::LowStrength
        };
        return Gear(series, t);
    }

    if has(&["shaft", "axle"]) {
        return Shaft;
    }

    Unknown
}

impl Component {
    pub(crate) fn defaults(self) -> (V, f64) {
        use Component::*;
        match self {
            Motor(MotorGearset::Exp) => ([0.033, 0.046, 0.04], 0.075),
            Motor(_) => ([0.05, 0.071, 0.051], 0.158),
            Wheel(_, r) => ([0.025, 2.0 * r, 2.0 * r], 0.095),
            Gear(_, n) => {
                let d = (f64::from(n) + 2.0) * 0.001_058;
                ([0.01, d, d], 0.01 * d * d * 800.0)
            }
            Channel => ([0.03175, 0.3175, 0.0127], 0.104),
            Shaft => ([0.1, 0.003175, 0.003175], 0.008),
            Brain => ([0.14, 0.097, 0.035], 0.28),
            Battery => ([0.132, 0.055, 0.035], 0.36),
            Sensor(_) => ([0.025, 0.025, 0.03], 0.025),
            Unknown => ([0.0254; 3], 0.02),
        }
    }

    pub(crate) fn axis(self, size: V) -> V {
        let mut axis = [0.0; 3];
        let cmp = |a: &usize, b: &usize| size[*a].total_cmp(&size[*b]);
        let index = match self {
            Self::Wheel(..) | Self::Gear(..) => (0..3).min_by(cmp).unwrap_or(0),
            Self::Shaft => (0..3).max_by(cmp).unwrap_or(0),
            _ => return X,
        };
        axis[index] = 1.0;
        axis
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recognizes_28002a_motors_wheels_and_gears() {
        assert_eq!(
            recognize("V5 Smart Motor (5.5W) (276-4842) <1>", "", None),
            Component::Motor(MotorGearset::Exp)
        );
        assert_eq!(
            recognize(
                "V5 Smart Motor\u{200e}\u{200f}\u{200f}\u{200e} \u{200e}(18:1)\u{200f}\u{200f}\u{200e} \u{200e}(276-4840) <1>",
                "",
                None
            ),
            Component::Motor(MotorGearset::Green)
        );
        assert_eq!(
            recognize(
                "2.75\" Anti-Static Omni-Directional Wheel (220mm Travel) (276-8106) <1>",
                "",
                None
            ),
            Component::Wheel(WheelSurfaceKind::Omni, 1.375 * INCH_M)
        );
        assert_eq!(
            recognize("48T High Strength Gear V2 (276-7573) <1>", "", None),
            Component::Gear(GearSeries::HighStrength, 48)
        );
        assert_eq!(
            recognize("High Strength Shaft Adapter, #8 Round Bore, 1/2 Long (276-8034) <1>", "", None),
            Component::Unknown
        );
    }
}
