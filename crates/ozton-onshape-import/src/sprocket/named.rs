use std::collections::BTreeMap;

use ozton_robot_model::{CadConnector, components::mechanical::rubber_band::net::SprocketGrooves};

/// Only unambiguous A/B pairs on the same occurrence can define a reference.
pub fn named_pairs(connectors: &[CadConnector]) -> Vec<(String, SprocketGrooves)> {
    let mut groups = BTreeMap::<_, Vec<_>>::new();
    for connector in connectors {
        let name = connector.name.trim().to_ascii_uppercase();
        let Some(((id, teeth), end)) = name
            .strip_prefix("OZTON_SPROCKET_")
            .and_then(|name| name.rsplit_once('_'))
            .and_then(|(name, end)| Some((name.rsplit_once('_')?, end)))
            .and_then(|((id, teeth), end)| Some(((id, teeth.parse::<u16>().ok()?), end)))
        else {
            continue;
        };
        if !id.is_empty() && matches!(end, "A" | "B") {
            groups
                .entry((connector.owner.as_str(), id.to_owned(), teeth))
                .or_default()
                .push((end == "B", &connector.id));
        }
    }
    groups
        .into_iter()
        .filter_map(|((owner, id, teeth), mut grooves)| {
            grooves.sort_unstable();
            let [(false, a), (true, b)] = grooves.as_slice() else {
                return None;
            };
            Some((
                format!("{id} · {teeth} teeth · {owner}"),
                SprocketGrooves {
                    grooves: [(*a).clone(), (*b).clone()],
                    teeth,
                },
            ))
        })
        .collect()
}
