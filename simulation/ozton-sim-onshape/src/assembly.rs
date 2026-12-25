//! Onshape assembly REST JSON definitions. IDs are scoped to their owning subassembly.
use std::collections::BTreeMap;

use serde::{Deserialize, Deserializer, Serialize};

use crate::math::{ID, Matrix, V};

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct OnshapeAssembly {
    pub name: String,
    pub root_assembly: RootAssembly,
    pub sub_assemblies: Vec<SubAssembly>,
    pub parts: Vec<AssemblyInstance>,
    pub mass_properties: OnshapeMassProperties,
    /// Optional snapshot hint. Onshape uses Z-up by default.
    pub up_axis: String,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct RootAssembly {
    pub name: String,
    pub document_id: String,
    pub document_microversion: String,
    pub element_id: String,
    pub configuration: String,
    pub is_rigid: bool,
    pub instances: Vec<AssemblyInstance>,
    pub occurrences: Vec<Occurrence>,
    pub features: Vec<AssemblyFeature>,
    pub parametric_instances: Vec<ParametricInstance>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct ParametricInstance {
    #[serde(rename = "type")]
    pub kind: String,
    pub id: String,
    pub name: String,
    pub suppressed: bool,
    pub children: Vec<ParametricChildren>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct ParametricChildren {
    pub instance_ids: Vec<String>,
    pub seed_occurrence: Option<String>,
}

pub type SubAssembly = RootAssembly;

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct AssemblyInstance {
    pub id: String,
    pub name: String,
    #[serde(rename = "type")]
    pub instance_type: String,
    pub document_id: String,
    pub element_id: String,
    pub configuration: String,
    pub part_id: String,
    pub mate_connectors: Vec<PartConnector>,
    #[serde(alias = "sku")]
    pub part_number: Option<String>,
    pub suppressed: bool,
    pub fixed: bool,
    pub transform: Option<Matrix>,
    pub mass_properties: Option<MassPropertiesBody>,
    pub material: Option<String>,
    pub dimensions: Option<V>,
    pub axis: Option<V>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct Occurrence {
    pub path: Vec<String>,
    pub transform: Matrix,
    pub fixed: bool,
    pub hidden: bool,
    pub suppressed: bool,
}

impl Default for Occurrence {
    fn default() -> Self {
        Self {
            path: vec![],
            transform: ID,
            fixed: false,
            hidden: false,
            suppressed: false,
        }
    }
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct AssemblyFeature {
    #[serde(alias = "featureId")]
    pub id: String,
    pub name: String,
    pub feature_type: String,
    pub suppressed: bool,
    pub feature_data: MateFeatureData,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct MateFeatureData {
    pub name: String,
    #[serde(rename = "mateConnectorCS", alias = "mateConnectorCs")]
    pub mate_connector_cs: Option<MateConnector>,
    pub occurrence: Vec<String>,
    pub mate_type: String,
    pub mated_entities: Vec<MateEntity>,
    #[serde(alias = "groupOccurrences", alias = "occurrences")]
    pub mate_group_occurrences: Vec<GroupOccurrence>,
    #[serde(alias = "angularLimitsRad", alias = "rotationLimits")]
    pub angular_limits: Option<[f64; 2]>,
    pub limits: Option<[f64; 2]>,
    #[serde(flatten)]
    pub relation: MateRelationData,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(untagged)]
pub enum GroupOccurrence {
    Path(Vec<String>),
    Object {
        #[serde(alias = "occurrence", alias = "matedOccurrence")]
        path: Vec<String>,
    },
}

impl GroupOccurrence {
    pub(crate) fn path(&self) -> &[String] {
        match self {
            Self::Path(p) | Self::Object { path: p } => p,
        }
    }
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct MateEntity {
    #[serde(alias = "path", alias = "occurrence")]
    pub mated_occurrence: Vec<String>,
    #[serde(rename = "matedCS", alias = "matedCs")]
    pub mated_cs: Option<MateConnector>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct MateConnector {
    pub origin: V,
    #[serde(alias = "getxAxis")]
    pub x_axis: V,
    #[serde(alias = "getyAxis")]
    pub y_axis: V,
    #[serde(alias = "getzAxis")]
    pub z_axis: V,
}

impl MateConnector {
    pub(crate) fn axis(&self) -> V {
        use crate::math::*;
        if norm(self.z_axis) > 1e-9 {
            unit(self.z_axis)
        } else {
            unit(cross(self.x_axis, self.y_axis))
        }
    }
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct MateRelationData {
    #[serde(alias = "mateRelationType")]
    pub relation_type: String,
    #[serde(alias = "relationRatio", alias = "gearRatio")]
    pub ratio: Option<f64>,
    #[serde(
        alias = "mateIds",
        alias = "relationMates",
        alias = "mateRelationMates"
    )]
    pub mates: Vec<RelationMate>,
    pub reverse_direction: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(untagged)]
pub enum RelationMate {
    Id(String),
    Object {
        #[serde(default)]
        occurrence: Vec<String>,
        #[serde(rename = "featureId", alias = "mateId", alias = "id")]
        id: String,
    },
}

impl RelationMate {
    pub(crate) fn occurrence(&self) -> &[String] {
        match self {
            Self::Id(_) => &[],
            Self::Object { occurrence, .. } => occurrence,
        }
    }

    pub(crate) fn id(&self) -> &str {
        match self {
            Self::Id(id) | Self::Object { id, .. } => id,
        }
    }
}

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

/// A Part Studio connector is local to the part, with a name stored in the studio's feature list.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase")]
pub struct PartConnector {
    pub feature_id: String,
    pub name: String,
    #[serde(rename = "mateConnectorCS")]
    pub cs: Option<MateConnector>,
}

impl OnshapeAssembly {
    pub fn resolve_connector_names(
        &mut self,
        document: &str,
        element: &str,
        features: &[AssemblyFeature],
    ) {
        for part in self
            .parts
            .iter_mut()
            .filter(|p| p.document_id == document && p.element_id == element)
        {
            for connector in &mut part.mate_connectors {
                if let Some(f) = features.iter().find(|f| {
                    !f.suppressed
                        && f.feature_type.eq_ignore_ascii_case("mateConnector")
                        && f.id == connector.feature_id
                }) {
                    connector.name.clone_from(&f.name);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn studio_connector_feature_ids_are_scoped() {
        let mut doc:OnshapeAssembly=serde_json::from_str(r#"{"parts":[
            {"documentId":"d","elementId":"e","mateConnectors":[{"featureId":"f","mateConnectorCS":{"origin":[1,2,3]}}]},
            {"documentId":"d","elementId":"other","mateConnectors":[{"featureId":"f"}]}
        ]}"#).unwrap();
        let features: Vec<AssemblyFeature> = serde_json::from_str(
            r#"[{"featureId":"f","featureType":"mateConnector","name":"OZTON_RB_ARM"}]"#,
        )
        .unwrap();
        doc.resolve_connector_names("d", "e", &features);
        assert_eq!(doc.parts[0].mate_connectors[0].name, "OZTON_RB_ARM");
        assert_eq!(
            doc.parts[0].mate_connectors[0].cs.as_ref().unwrap().origin,
            [1., 2., 3.]
        );
        assert!(doc.parts[1].mate_connectors[0].name.is_empty());
    }
}
