//! Resolve catalog SKUs before falling back to normalized CAD names and geometry.

use ozton_robot_model::{
    CadSensorKind, GearSeries, MotorGearset, WheelSurfaceKind,
    components::mechanical::{gears::SpurGear, wheels::WheelSize},
    engineering::{battery, brain, cad, channel, exp_motor, recognition, shaft, v5_motor},
};

use crate::math::{V, X};

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Component {
    /// VEX V5 11W Smart Motor (Red/Green/Blue) or 5.5W EXP Smart Motor.
    Motor(MotorGearset),
    /// Omni-directional or solid traction wheel with nominal outer radius (m).
    Wheel(WheelSurfaceKind, f64),
    /// Spur gear geometry and material. CAD relations still define the meshes.
    Gear(GearSeries, u16),
    /// Active VEX V5 sensor (Distance, Rotation, IMU, Radio).
    Sensor(CadSensorKind),
    Brain,
    Battery,
    Channel,
    Shaft,
    Unknown,
}

mod collars {
    //! A feature name is only useful in its assembly. The mesh index identifies
    //! other instances of the same part, even in unrelated subassemblies.
    use std::collections::HashSet;

    pub fn is_collar_feature(name: &str) -> bool {
        name.split_whitespace()
            .next()
            .is_some_and(|s| s.eq_ignore_ascii_case("Cut-Extrude2"))
    }

    pub fn collar_meshes(doc: &gltf::Gltf) -> HashSet<usize> {
        let mut meshes = HashSet::new();
        for parent in doc.nodes().filter(|n| n.mesh().is_none()) {
            let Some(name) = parent.name() else { continue };
            for part in parent
                .children()
                .filter(|n| n.name().is_some_and(is_collar_feature))
            {
                if super::passive_kind(&format!("{name} / Cut-Extrude2")) == Some("Shaft collar") {
                    for node in std::iter::once(part.clone()).chain(part.children()) {
                        if let Some(mesh) = node.mesh() {
                            meshes.insert(mesh.index());
                        }
                    }
                }
            }
        }
        meshes
    }
}
pub use collars::{collar_meshes, is_collar_feature};
mod devices {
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
}
mod mechanical;
mod passive;
pub mod products;
use devices::gearset;
pub(crate) use mechanical::wheel_by_sku;
pub use passive::passive_kind;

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

/// Operator-facing name. Preserve source paths separately for occurrence identity.
pub fn part_label(raw: &str) -> String {
    let clean = clean_display_name(raw);
    let leaf = clean.rsplit(" / ").next().unwrap_or(&clean);
    let base = leaf
        .rsplit_once(" <")
        .filter(|(_, n)| {
            n.strip_suffix('>')
                .is_some_and(|n| n.parse::<u32>().is_ok())
        })
        .map_or(leaf, |(name, _)| name);
    if let Some(details) = base.strip_prefix("VersaHex 217-8004 ")
        && !details.is_empty()
    {
        return format!("VersaHex Adapter (217-8004) {details}");
    }
    match base {
        "276-6103" => "VEX Star Drive Shaft Collar (276-6103)",
        "276-6101" => "VEX Star Drive Clamping Shaft Collar (276-6101)",
        "228-3510" => "VEX Rubber Shaft Collar (228-3510)",
        "217-8004" | "VersaHex 217-8004" => "VersaHex Adapter (217-8004)",
        _ if base.eq_ignore_ascii_case("shaft collar") => "VEX Shaft Collar",
        _ => base,
    }
    .to_owned()
}

fn normalized_lower(name: &str, part_number: &str) -> String {
    clean_display_name(&format!("{name} {part_number}")).to_ascii_lowercase()
}

use ozton_robot_model::hardware::{self, HardwarePart};

fn stock_component(part: &HardwarePart, label: &str, accessory: bool) -> Option<Component> {
    use Component::*;
    let sku = *part.skus.first()?;
    match (part.family, part.id) {
        ("wheel", _) => WheelSize::by_sku(sku).map(|w| Wheel(w.kind, w.radius_m)),
        ("gear", _) => SpurGear::by_sku(sku).map(|g| Gear(g.series, g.teeth)),
        ("flex", _) => ozton_robot_model::components::wheel::FlexWheel::catalog_radius_m(sku)
            .map(|r| Wheel(WheelSurfaceKind::Traction, r)),
        ("structure", "channel") => Some(Channel),
        ("structure", "shaft") => Some(Shaft),
        _ if accessory => None,
        ("motor", "exp") => Some(Motor(MotorGearset::Exp)),
        ("motor", "v5") => Some(Motor(gearset(label))),
        ("device", id) => devices::device(id),
        _ => None,
    }
}

pub(crate) fn resolve(
    name: &str,
    part_number: &str,
    dimensions: Option<V>,
) -> (Component, Option<&'static HardwarePart>) {
    use Component::*;
    let s = normalized_lower(name, part_number);
    let has = |keys: &[&str]| keys.iter().any(|key| s.contains(key));
    // Passive accessories can carry the name of the device or wheel they fit.
    // They have no independent dynamics, even when the label includes a tooth count.
    if has(&recognition::IGNORE) || passive::classify(&s).is_some() {
        return (Unknown, None);
    }
    let accessory = has(&recognition::ACCESSORIES);
    for sku in mechanical::part_numbers(name, part_number) {
        if let Some(part) = hardware::by_sku(sku)
            && let Some(component) = stock_component(part, &s, accessory)
        {
            return (component, Some(part));
        }
        // Cut stock shares an SKU across lengths. Keep the measured dimensions.
        match sku {
            "276-1149" | "276-7465" => return (Shaft, None),
            "276-2289" => return (Channel, None),
            _ => {}
        }
    }
    if !accessory && has(&v5_motor::ALIASES) {
        return (Motor(gearset(&s)), None);
    }
    // A product alias should only win when it names one distinct part.
    let mut matched = hardware::PARTS
        .iter()
        .filter(|part| {
            matches!(part.family, "device" | "gear" | "wheel" | "flex") && has(part.aliases)
        })
        .filter_map(|part| stock_component(part, &s, accessory).map(|c| (c, part)));
    if let Some((component, part)) = matched.next()
        && matched.next().is_none()
    {
        return (component, Some(part));
    }
    let component = if has(&channel::ALIASES) {
        Channel
    } else if let Some(part) = mechanical::recognize(&s, dimensions) {
        part
    } else if has(&shaft::ALIASES) {
        Shaft
    } else {
        Unknown
    };
    (component, None)
}

/// Recognize a part from its own CAD label (without parent assembly names).
pub fn component_from_label(label: &str) -> Component {
    resolve(label.rsplit(" / ").next().unwrap_or(label), "", None).0
}

/// Check the same catalog wheel identities used during assembly import.
pub fn is_catalog_wheel(label: &str) -> bool {
    wheel_by_sku(label, "").is_some()
}

impl Component {
    pub(crate) fn fallback_size_m(self) -> V {
        use Component::*;
        match self {
            Motor(MotorGearset::Exp) => exp_motor::BOX_M,
            Motor(_) => v5_motor::BOX_M,
            Wheel(_, radius) => [cad::UNKNOWN_BOX_M[0], 2. * radius, 2. * radius],
            Gear(series, teeth) => {
                let gear = SpurGear { series, teeth };
                let d = gear.outside_diameter_m();
                [gear.face_width_m(), d, d]
            }
            Channel => channel::BOX_M,
            Shaft => shaft::BOX_M,
            Brain => brain::BOX_M,
            Battery => battery::BOX_M,
            Sensor(_) => cad::SENSOR_BOX_M,
            Unknown => cad::UNKNOWN_BOX_M,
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
mod tests;
