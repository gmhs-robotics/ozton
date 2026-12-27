//! Object identity shared by viewport highlighting, selection, and properties.
use ozton_sim_core::{CadWheelSpec, RobotCadBundle};
use ozton_sim_onshape::vex_catalog::{component_from_label, is_catalog_wheel, Component};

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
        Component::Sensor(_) => "Sensor",
        Component::Wheel(..) => "Wheel",
        Component::Gear(..) => "Gear",
        Component::Brain => "Brain",
        Component::Battery => "Battery",
        Component::Shaft => "Shaft",
        Component::Channel => "Channel",
        Component::Unknown => {
            let label = label.to_ascii_lowercase();
            let words: Vec<_> = label
                .split(|c: char| !c.is_ascii_alphanumeric())
                .filter(|word| !word.is_empty())
                .collect();
            for (name, kind) in [
                ("sprocket", "Sprocket"),
                ("spacer", "Spacer"),
                ("washer", "Washer"),
                ("screw", "Screw"),
                ("standoff", "Standoff"),
                ("bearing", "Bearing"),
                ("hex nut", "Nut"),
                ("nylock", "Nut"),
                ("shaft collar", "Shaft collar"),
                ("angle bracket", "Angle bracket"),
                ("aluminum angle", "Angle"),
                ("steel angle", "Angle"),
                ("gusset", "Gusset"),
                ("rivet", "Rivet"),
                ("flat bar", "Flat bar"),
                ("lock nut", "Nut"),
                ("keps nut", "Nut"),
            ] {
                let count = name.split_whitespace().count();
                if words
                    .windows(count)
                    .any(|words| words.iter().copied().eq(name.split_whitespace()))
                {
                    return kind;
                }
            }
            "Unidentified"
        }
    }
}

pub(crate) struct SetupAppearance<'a> {
    pub bundle: Option<&'a RobotCadBundle>,
    pub occurrence: Option<Vec<String>>,
    pub band: Option<(&'a str, bool)>,
    pub show_origins: bool,
}
