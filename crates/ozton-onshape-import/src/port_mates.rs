//! Default Brain wiring from occurrence-specific Onshape assembly features.

use std::collections::{BTreeMap, BTreeSet};

use ozton_robot_model::RobotCadBundle;

use crate::traversal::Scene;

const PREFIX: &str = "OZTON_PORT_";

pub(crate) fn apply(bundle: &mut RobotCadBundle, scene: &Scene<'_>, warnings: &mut Vec<String>) {
    let devices: BTreeMap<&[String], (&str, &str)> = bundle
        .constraints
        .motors
        .iter()
        .map(|m| (m.occurrence.as_slice(), (m.id.as_str(), m.name.as_str())))
        .chain(
            bundle
                .constraints
                .sensors
                .iter()
                .map(|s| (s.occurrence.as_slice(), (s.id.as_str(), s.name.as_str()))),
        )
        .collect();

    let mut claims = BTreeMap::<_, BTreeSet<_>>::new();
    let mut claim_counts = BTreeMap::<_, usize>::new();
    for feature in &scene.features {
        let data = &feature.data.feature_data;
        let name = feature.name();
        let Some(number) = name.strip_prefix(PREFIX) else {
            continue;
        };
        let endpoints: Vec<&[String]> = if feature
            .data
            .feature_type
            .eq_ignore_ascii_case("mateConnector")
        {
            vec![&data.occurrence]
        } else if feature.data.feature_type.eq_ignore_ascii_case("mate") {
            data.mated_entities
                .iter()
                .map(|e| e.mated_occurrence.as_slice())
                .collect()
        } else {
            continue;
        };
        let label = if feature.scope_labels.is_empty() {
            name.to_owned()
        } else {
            format!("{} / {name}", feature.scope_labels.join(" / "))
        };
        let Some(port) = number
            .parse::<u8>()
            .ok()
            .filter(|p| (1..=21).contains(p) && number.bytes().all(|b| b.is_ascii_digit()))
        else {
            warnings.push(format!(
                "Ignored '{label}': expected a V5 Smart Port from 1 to 21"
            ));
            continue;
        };
        let targets: BTreeSet<_> = endpoints
            .into_iter()
            .filter(|path| !path.is_empty())
            .filter_map(|path| devices.get([feature.scope.as_slice(), path].concat().as_slice()))
            .copied()
            .collect();
        let Some(&(id, device_name)) = targets.first().filter(|_| targets.len() == 1) else {
            warnings.push(format!(
                "Ignored '{label}': expected exactly one recognized Smart Port device, found {}",
                targets.len()
            ));
            continue;
        };
        if claims
            .entry((id.to_owned(), device_name.to_owned()))
            .or_default()
            .insert(port)
        {
            *claim_counts.entry(port).or_default() += 1;
        }
    }

    for ((id, name), ports) in claims {
        let Some(&port) = ports.first().filter(|_| ports.len() == 1) else {
            warnings.push(format!("Multiple CAD port tags for '{name}': {ports:?}"));
            continue;
        };
        if claim_counts[&port] > 1 {
            warnings.push(format!(
                "Multiple CAD devices claim Smart Port {port}, including '{name}'"
            ));
        } else if let Some(saved) = bundle.hardware.components.get(&id) {
            if saved.smart_port != Some(port) {
                warnings.push(format!(
                    "Kept saved wiring for '{name}' instead of applying {PREFIX}{port}"
                ));
            }
        } else if bundle.can_wire_cad_port(&id, port) {
            bundle.wire_cad_component(&id, Some(port));
        } else {
            warnings.push(format!(
                "Could not wire '{name}' from {PREFIX}{port}: Smart Port {port} is already assigned"
            ));
        }
    }
}

#[cfg(test)]
mod tests;
