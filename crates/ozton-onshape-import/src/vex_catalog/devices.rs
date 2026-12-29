use super::{CadSensorKind, Component, MotorGearset, exp_motor};

// Libraries sometimes identify the 5.5 W unit using a cartridge SKU. Ratios
// and colors must start at a word boundary (36:1 contains 6:1, geared contains red).
pub(super) fn gearset(name: &str) -> MotorGearset {
    use ozton_robot_model::engineering::{blue, red};
    let marked = |keys: &[&str]| {
        keys.iter().any(|key| {
            name.match_indices(key).any(|(i, _)| {
                !name[..i].ends_with(|c: char| c.is_ascii_alphanumeric())
                    && !name[i + key.len()..].starts_with(|c: char| {
                        c.is_ascii_digit()
                            || (key.ends_with(|last: char| last.is_ascii_alphabetic())
                                && c.is_ascii_alphabetic())
                    })
            })
        })
    };
    if marked(&exp_motor::ALIASES) {
        MotorGearset::Exp
    } else if marked(&blue::ALIASES) {
        MotorGearset::Blue
    } else if marked(&red::ALIASES) {
        MotorGearset::Red
    } else {
        MotorGearset::Green
    }
}

pub(super) fn device(id: &str) -> Option<Component> {
    use Component::{Battery, Brain, Sensor};
    Some(match id {
        "imu" => Sensor(CadSensorKind::Imu),
        "distance" => Sensor(CadSensorKind::Distance),
        "rotation" => Sensor(CadSensorKind::Rotation),
        "radio" => Sensor(CadSensorKind::Radio),
        "brain" => Brain,
        "battery" => Battery,
        _ => return None,
    })
}
