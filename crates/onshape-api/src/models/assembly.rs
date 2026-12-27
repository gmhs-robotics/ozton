//! Assembly responses and CAD snapshots. Occurrence IDs are scoped to their assembly.
use serde::{Deserialize, Serialize};

use super::{
    AssemblyFeature, ID, MassPropertiesBody, Matrix, OnshapeMassProperties, PartConnector, V,
};

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct OnshapeAssembly {
    #[serde(default)]
    pub name: String,
    pub root_assembly: RootAssembly,
    #[serde(default)]
    pub sub_assemblies: Vec<SubAssembly>,
    #[serde(default)]
    pub parts: Vec<AssemblyInstance>,
    #[serde(default)]
    pub mass_properties: OnshapeMassProperties,
    /// Optional snapshot hint. Onshape uses Z-up by default.
    #[serde(default)]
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
#[serde(rename_all = "camelCase")]
pub struct Occurrence {
    pub path: Vec<String>,
    pub transform: Matrix,
    #[serde(default)]
    pub fixed: bool,
    #[serde(default)]
    pub hidden: bool,
    #[serde(default)]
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
        let mut doc:OnshapeAssembly=serde_json::from_str(r#"{"rootAssembly":{},"parts":[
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
