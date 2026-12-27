use std::collections::BTreeMap;

use serde::{Deserialize, Deserializer, Serialize};

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct OnshapeMassProperties {
    pub bodies: BTreeMap<String, MassPropertiesBody>,
    #[serde(flatten)]
    pub total: MassPropertiesBody,
}

fn numbers<'de, D: Deserializer<'de>>(d: D) -> Result<Vec<f64>, D::Error> {
    #[derive(Deserialize)]
    #[serde(untagged)]
    enum Values {
        Scalar(f64),
        List(Vec<f64>),
        Rows(Vec<Vec<f64>>),
    }
    Ok(match Option::<Values>::deserialize(d)? {
        None => vec![],
        Some(Values::Scalar(n)) => vec![n],
        Some(Values::List(v)) => v,
        Some(Values::Rows(rows)) => rows.into_iter().flatten().collect(),
    })
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct MassPropertiesBody {
    #[serde(deserialize_with = "numbers")]
    pub mass: Vec<f64>,
    #[serde(deserialize_with = "numbers")]
    pub volume: Vec<f64>,
    #[serde(deserialize_with = "numbers")]
    pub centroid: Vec<f64>,
    #[serde(deserialize_with = "numbers")]
    pub inertia: Vec<f64>,
    #[serde(deserialize_with = "numbers")]
    pub principal_inertia: Vec<f64>,
    pub mass_missing_count: u32,
}
