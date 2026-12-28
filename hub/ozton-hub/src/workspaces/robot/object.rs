//! Object identity shared by viewport highlighting, selection, and properties.
use ozton_sim_core::{CadSensorKind, CadWheelSpec, RobotCadBundle};
use ozton_sim_onshape::vex_catalog::{
    component_from_label, is_catalog_wheel, passive_kind, Component,
};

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

pub(crate) fn kind(bundle: Option<&RobotCadBundle>, path: &[String], label: &str) -> &'static str {
    kind_with_fallback(bundle, path, label_kind(label))
}

pub(crate) fn kind_with_fallback(
    bundle: Option<&RobotCadBundle>,
    path: &[String],
    fallback: &'static str,
) -> &'static str {
    if let Some(bundle) = bundle {
        let c = &bundle.constraints;
        if wheel_at(bundle, path).is_some() {
            return "Wheel";
        }
        if c.motors.iter().any(|motor| motor.occurrence == path) {
            return "Motor";
        }
        if c.sensors.iter().any(|sensor| sensor.occurrence == path) {
            return "Sensor";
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
        if fallback == "Unidentified" && bundle.overrides.custom_parts.contains(path) {
            return "Custom CAD part";
        }
    }
    fallback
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
        Component::Unknown => passive_kind(label).unwrap_or("Unidentified"),
    }
}

pub(crate) struct SetupAppearance<'a> {
    pub bundle: Option<&'a RobotCadBundle>,
    pub occurrence: Option<Vec<String>>,
    pub band: Option<(&'a str, bool)>,
    pub show_origins: bool,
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
        "VersaHex hub"
    );
}
