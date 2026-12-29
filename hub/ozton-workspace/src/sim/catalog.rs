use ozton_simulator::FieldRegistry;
use serde_json::{json, Value};

/// List competition layouts for Hub projects.
pub fn fields() -> Value {
    let entries: Vec<Value> = ozton_simulator::games::ids()
        .iter()
        .map(|&id| match FieldRegistry::resolve(id) {
            Ok((_, spec)) => json!({
                "id": id,
                "spec_id": spec.id,
                "name": spec.name,
                "mode": spec.mode,
                "half_extents_m": spec.half_extents_m,
                "goals": spec.goals.len(),
                "toggles": spec.toggles.len(),
                "pieces": spec.pieces.len(),
            }),
            Err(err) => json!({
                "id": id,
                "error": err.to_string(),
            }),
        })
        .collect();
    json!({
        "fields": entries,
    })
}
