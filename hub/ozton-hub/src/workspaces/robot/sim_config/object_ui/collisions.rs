//! Per-occurrence contact settings for single and mixed selections.
use ozton_robot_model::RobotCadBundle;

use super::{Form, RobotSelection};

pub(super) fn show(ui: &mut Form, bundle: &mut RobotCadBundle, items: &[RobotSelection]) -> bool {
    let cad = &bundle.constraints;
    let paths: Vec<_> = items
        .iter()
        .filter_map(|item| match item {
            RobotSelection::CadPart(part) => Some(&part.occurrence),
            RobotSelection::ContactMaterial(path) => Some(path),
            RobotSelection::Polycarbonate(id) => bundle
                .overrides
                .components
                .polycarbonates
                .get(id)
                .map(|sheet| &sheet.occurrence),
            RobotSelection::CadComponent(id) => cad
                .motors
                .iter()
                .find(|motor| motor.id == *id)
                .map(|m| &m.occurrence)
                .or_else(|| {
                    cad.sensors
                        .iter()
                        .find(|sensor| sensor.id == *id)
                        .map(|s| &s.occurrence)
                }),
            _ => None,
        })
        .filter(|path| !path.is_empty())
        .collect();
    if paths.is_empty() {
        return false;
    }
    let disabled = &mut bundle.overrides.disabled_collisions;
    let off = paths.iter().filter(|p| disabled.contains(**p)).count();
    let mut enabled = off == 0;
    if off > 0 && off < paths.len() {
        ui.label(format!("Collisions off for {off} of {} parts", paths.len()));
        if ui.button("Enable all") {
            enabled = true;
        } else if !ui.button("Disable all") {
            return false;
        }
    } else if !ui.toggle(&mut enabled, "Collisions") {
        return false;
    }
    for path in paths {
        if enabled {
            disabled.remove(path);
        } else {
            disabled.insert(path.clone());
        }
    }
    true
}
