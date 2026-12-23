use super::*;

pub(super) fn to_core_gearset(g: V5MotorGearset) -> MotorGearset {
    match g {
        V5MotorGearset::kMotorGearSet_36 => MotorGearset::Red,
        V5MotorGearset::kMotorGearSet_06 => MotorGearset::Blue,
        _ => MotorGearset::Green,
    }
}

pub(super) fn from_core_gearset(g: MotorGearset) -> V5MotorGearset {
    match g {
        MotorGearset::Red => V5MotorGearset::kMotorGearSet_36,
        MotorGearset::Blue => V5MotorGearset::kMotorGearSet_06,
        MotorGearset::Green | MotorGearset::Exp => V5MotorGearset::kMotorGearSet_18,
    }
}

pub(super) fn to_core_brake(b: V5MotorBrakeMode) -> MotorBrakeMode {
    match b {
        V5MotorBrakeMode::kV5MotorBrakeModeBrake => MotorBrakeMode::Brake,
        V5MotorBrakeMode::kV5MotorBrakeModeHold => MotorBrakeMode::Hold,
        _ => MotorBrakeMode::Coast,
    }
}

pub(super) fn from_core_brake(b: MotorBrakeMode) -> V5MotorBrakeMode {
    match b {
        MotorBrakeMode::Coast => V5MotorBrakeMode::kV5MotorBrakeModeCoast,
        MotorBrakeMode::Brake => V5MotorBrakeMode::kV5MotorBrakeModeBrake,
        MotorBrakeMode::Hold => V5MotorBrakeMode::kV5MotorBrakeModeHold,
    }
}

pub(super) fn to_core_mode(m: V5MotorControlMode) -> MotorControlMode {
    match m {
        V5MotorControlMode::kMotorControlModeVELOCITY => MotorControlMode::Velocity,
        V5MotorControlMode::kMotorControlModeSERVO => MotorControlMode::Position,
        V5MotorControlMode::kMotorControlModePROFILE => MotorControlMode::Profile,
        V5MotorControlMode::kMotorControlModeUNDEFINED => MotorControlMode::Voltage,
        _ => MotorControlMode::Off,
    }
}

pub(super) fn from_core_mode(m: MotorControlMode) -> V5MotorControlMode {
    match m {
        MotorControlMode::Off => V5MotorControlMode::kMotorControlModeOFF,
        MotorControlMode::Voltage => V5MotorControlMode::kMotorControlModeUNDEFINED,
        MotorControlMode::Velocity => V5MotorControlMode::kMotorControlModeVELOCITY,
        MotorControlMode::Position => V5MotorControlMode::kMotorControlModeSERVO,
        MotorControlMode::Profile => V5MotorControlMode::kMotorControlModePROFILE,
    }
}

pub(super) fn rev_to_units(rev: f64, units: V5MotorEncoderUnits, m: &MotorState) -> f64 {
    match units {
        V5MotorEncoderUnits::kMotorEncoderDegrees => rev * 360.0,
        V5MotorEncoderUnits::kMotorEncoderRotations => rev,
        _ => rev * m.ticks_per_rev(),
    }
}

pub(super) fn units_to_rev(val: f64, units: V5MotorEncoderUnits, m: &MotorState) -> f64 {
    match units {
        V5MotorEncoderUnits::kMotorEncoderDegrees => val / 360.0,
        V5MotorEncoderUnits::kMotorEncoderRotations => val,
        _ => val / m.ticks_per_rev(),
    }
}
