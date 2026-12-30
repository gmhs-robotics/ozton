//! Per-occurrence contact settings for single and mixed selections.
use ozton_robot_model::RobotCadBundle;

use super::{Form, RobotSelection};

pub(super) fn show(
    ui: &mut Form,
    bundle: &mut RobotCadBundle,
    items: &[RobotSelection],
    skipped: &std::collections::BTreeSet<Vec<String>>,
) -> bool {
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
    let forced = &mut bundle.overrides.enabled_collisions;
    let automatic = paths.iter().filter(|path| skipped.contains(**path)).count();
    let off = automatic + paths.iter().filter(|p| disabled.contains(**p)).count();
    if automatic > 0 {
        ui.weak(if paths.len() == 1 {
            "Off automatically · shielded fastener".to_owned()
        } else {
            format!("{automatic} shielded fasteners skipped automatically")
        });
    }
    let manual = paths
        .iter()
        .any(|p| forced.contains(*p) || disabled.contains(*p));
    let choice = if off > 0 && off < paths.len() {
        ui.label(format!("Collisions off for {off} of {} parts", paths.len()));
        if ui.button("Enable all") {
            Some(true)
        } else if ui.button("Disable all") {
            Some(false)
        } else {
            None
        }
    } else {
        let mut enabled = off == 0;
        ui.toggle(&mut enabled, "Collisions").then_some(enabled)
    };
    if choice.is_none() && !(manual && ui.button("Use automatic collisions")) {
        return false;
    }
    for path in paths {
        forced.remove(path);
        disabled.remove(path);
        match choice {
            Some(true) => {
                forced.insert(path.clone());
            }
            Some(false) => {
                disabled.insert(path.clone());
            }
            None => {}
        }
    }
    true
}
