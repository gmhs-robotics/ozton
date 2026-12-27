use serde::{Deserialize, Serialize};

use super::V;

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
    pub fn path(&self) -> &[String] {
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
    pub fn occurrence(&self) -> &[String] {
        match self {
            Self::Id(_) => &[],
            Self::Object { occurrence, .. } => occurrence,
        }
    }

    pub fn id(&self) -> &str {
        match self {
            Self::Id(id) | Self::Object { id, .. } => id,
        }
    }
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

#[derive(Debug, Deserialize)]
pub struct PartStudioFeatures {
    pub features: Vec<AssemblyFeature>,
}
