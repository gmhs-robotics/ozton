//! Object identity shared by viewport highlighting, selection, and properties.
use ozton_onshape_import::vex_catalog::{
    component_from_label, is_catalog_wheel, passive_kind, products, Component,
};
use ozton_robot_model::{CadSensorKind, CadWheelSpec, RobotCadBundle};

pub(crate) fn wheel_at<'a>(
    bundle: &'a RobotCadBundle,
    path: &[String],
) -> Option<&'a CadWheelSpec> {
    bundle.constraints.wheels.iter().find(|wheel| {
        wheel.occurrence == path || wheel_scope(wheel).is_some_and(|scope| path.starts_with(scope))
    })
}

pub(crate) fn wheel_scope(wheel: &CadWheelSpec) -> Option<&[String]> {
    if !wheel.assembly_occurrence.is_empty() {
        return Some(&wheel.assembly_occurrence);
    }
    // Older imports recorded the representative leaf path with its assembly's display name.
    let depth = wheel.occurrence.len();
    let names = wheel.name.split(" / ");
    if depth > 1 && names.clone().count() == depth - 1 && names.last().is_some_and(is_catalog_wheel)
    {
        return Some(&wheel.occurrence[..depth - 1]);
    }
    None
}

pub(crate) fn kind_with_fallback(
    bundle: Option<&RobotCadBundle>,
    path: &[String],
    fallback: &'static str,
) -> &'static str {
    if let Some(bundle) = bundle {
        let c = &bundle.constraints;
        if assembly_wheel(bundle, path, fallback).is_some() {
            return "Wheel";
        }
        if c.motors.iter().any(|motor| motor.occurrence == path) {
            return "Motor";
        }
        if let Some(sensor) = c.sensors.iter().find(|sensor| sensor.occurrence == path) {
            return if sensor.kind == CadSensorKind::Radio {
                "Radio"
            } else {
                "Sensor"
            };
        }
        if c.gears.iter().any(|gear| gear.occurrence == path) {
            return "Gear";
        }
        if c.detected_brain
            .as_ref()
            .is_some_and(|part| part.occurrence == path)
        {
            return "Brain";
        }
        if c.detected_battery
            .as_ref()
            .is_some_and(|part| part.occurrence == path)
        {
            return "Battery";
        }
        if bundle
            .overrides
            .components
            .polycarbonates
            .values()
            .any(|part| part.occurrence == path)
        {
            return "Polycarbonate";
        }
        if let Some(product) = assigned(bundle, path) {
            return product.kind;
        }
        if bundle.overrides.custom_parts.contains(path) {
            return "Custom CAD part";
        }
    }
    fallback
}

pub(crate) fn assigned(
    bundle: &RobotCadBundle,
    path: &[String],
) -> Option<&'static products::Product> {
    let entry = bundle
        .overrides
        .part_assignments
        .iter()
        .find(|entry| entry.occurrence == path)?;
    products::by_key(&entry.product)
}

pub(crate) fn product(
    bundle: &RobotCadBundle,
    path: &[String],
    label: &str,
    kind: &str,
) -> Option<&'static products::Product> {
    if let Some(p) = assigned(bundle, path).filter(|p| p.kind == kind) {
        return Some(p);
    }
    let c = &bundle.constraints;
    if let Some(sensor) = c.sensors.iter().find(|s| s.occurrence == path) {
        return products::by_key(match sensor.kind {
            CadSensorKind::Radio => "device/radio",
            CadSensorKind::Distance => "device/distance",
            CadSensorKind::Imu => "device/imu",
            CadSensorKind::Rotation => "device/rotation",
        });
    }
    if let Some(motor) = c.motors.iter().find(|m| m.occurrence == path) {
        return products::by_key(if motor.is_5_5w {
            "motor/exp"
        } else {
            "motor/v5"
        });
    }
    products::identify(label, kind)
}

pub(crate) fn assembly_wheel<'a>(
    bundle: &'a RobotCadBundle,
    path: &[String],
    detected: &str,
) -> Option<&'a CadWheelSpec> {
    matches!(detected, "Wheel" | "Unidentified")
        .then(|| wheel_at(bundle, path))
        .flatten()
}

impl super::PickedCadPart {
    pub(crate) fn from_hit(
        bundle: Option<&RobotCadBundle>,
        picked: crate::models::robot::PickedPart,
    ) -> Self {
        let wheel =
            bundle.and_then(|b| assembly_wheel(b, &picked.occurrence, picked.detected_kind));
        Self {
            detected_kind: picked.detected_kind,
            occurrence: wheel.map_or(picked.occurrence, |wheel| wheel.occurrence.clone()),
            label: wheel.map_or(picked.label, |wheel| {
                ozton_onshape_import::vex_catalog::part_label(&wheel.name)
            }),
            body_id: picked.body_id.unwrap_or_else(|| {
                bundle
                    .and_then(|b| b.constraints.chassis_id().map(str::to_owned))
                    .unwrap_or_else(|| "chassis".into())
            }),
            center_drivetrain_m: picked.center_drivetrain_m,
            volume_m3: picked.volume_m3,
            min_thickness_m: picked.min_thickness_m,
            planar_area_m2: picked.planar_area_m2,
        }
    }
}

pub(crate) fn label_kind(label: &str) -> &'static str {
    match component_from_label(label) {
        Component::Motor(_) => "Motor",
        Component::Sensor(CadSensorKind::Radio) => "Radio",
        Component::Sensor(_) => "Sensor",
        Component::Wheel(..) => "Wheel",
        Component::Gear(..) => "Gear",
        Component::Brain => "Brain",
        Component::Battery => "Battery",
        Component::Shaft => "Shaft",
        Component::Channel => "Channel",
        Component::Unknown => passive_kind(label)
            .or_else(|| products::stock_kind(label))
            .unwrap_or("Unidentified"),
    }
}

pub(crate) struct SetupAppearance<'a> {
    pub string: Option<&'a super::strings::Preview>,
    pub hide_saved_strings: bool,
    pub motion: Option<&'a std::collections::BTreeMap<String, ozton_simulator::protocol::BodyPose>>,
    pub bundle: Option<&'a RobotCadBundle>,
    pub occurrences: Vec<&'a [String]>,
    pub bands: Vec<(&'a str, bool)>,
    pub show_origins: bool,
    pub focus: Option<&'a super::focus::Focus>,
}

#[test]
fn label_kind_distinguishes_devices_from_their_accessories() {
    assert_eq!(label_kind("V5 Robot Radio (276-4831)"), "Radio");
    assert_eq!(label_kind("V5 Robot Radio Mount"), "Mount");
    assert_eq!(label_kind("Rotation Sensor (276-6050)"), "Sensor");
    assert_eq!(
        label_kind("#8-32 Standoff with Shaft Collars <2> / Cut-Extrude2 <1>"),
        "Shaft collar"
    );
    assert_eq!(label_kind("11W Motor / Cut-Extrude2"), "Unidentified");
    assert_eq!(
        label_kind("Flex Wheel w/ Inserts / VersaHex 217-8004 modified"),
        "VersaHex adapter"
    );
}
