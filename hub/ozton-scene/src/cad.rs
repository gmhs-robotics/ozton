//! Preserve source mesh references and full Onshape paths independent of a particular GPU.
use std::{
    collections::{BTreeMap, HashSet},
    path::Path,
};

use glam::Mat4;
use serde::Deserialize;

pub mod chain;
mod identity {
    //! Only inherit assembly names for anonymous features of recognized components.
    use ozton_onshape_import::vex_catalog::{
        is_catalog_wheel, is_collar_feature, part_label, passive_kind,
    };

    pub(super) fn label(raw: &str, parents: &[String], collar: bool) -> String {
        if collar && is_collar_feature(raw) {
            return "VEX Steel Shaft Collar".into();
        }
        if raw == "NONE"
            || raw.starts_with("Part ")
            || raw.starts_with("Extrude")
            || raw.starts_with("CirPattern")
            || raw.starts_with("Boss-Extrude")
            || raw.contains("-solid")
        {
            for name in parents.iter().rev() {
                if is_catalog_wheel(name) || passive_kind(name) == Some("VersaHex adapter") {
                    return part_label(name);
                }
            }
        }
        part_label(raw)
    }
}

#[derive(Clone, Debug)]
pub struct Instance {
    pub mesh: usize,
    pub transform: Mat4,
    pub path: Vec<String>,
    pub nodes: Vec<usize>,
    pub label: String,
    /// Full instance name for matching legacy part-owned CAD connectors.
    pub owner: String,
    /// Source transparency before user or catalog finishes are applied.
    pub clear: bool,
}
pub struct Variant {
    pub source_mesh: usize,
    pub slots: Vec<String>,
    pub high_strength_chain: bool,
}
pub struct Assembly {
    pub variants: Vec<Variant>,
    pub instances: Vec<Instance>,
    pub unmatched: Vec<String>,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Override {
    occurrence: Vec<String>,
    slots: Vec<String>,
}
/// Optional, project-owned materials.json sits next to the GLB. Paths are arrays
/// because Onshape IDs can contain slashes. Never edit the signed CAD bundle.
pub fn load(doc: &gltf::Gltf, path: &Path) -> Result<Assembly, crate::SceneError> {
    load_with_materials(doc, path, &BTreeMap::new())
}

/// Resolve CAD finishes with optional per-occurrence component material assignments
/// (e.g. user-configured polycarbonate parts in the robot document). Explicit `materials.json`
/// entries take priority over component assignments, which take priority over catalog rules.
pub fn load_with_materials(
    doc: &gltf::Gltf,
    path: &Path,
    component_materials: &BTreeMap<Vec<String>, String>,
) -> Result<Assembly, crate::SceneError> {
    let overrides: Vec<Override> = match std::fs::read(path.with_file_name("materials.json")) {
        Ok(bytes) => serde_json::from_slice(&bytes).map_err(|e| format!("materials.json: {e}"))?,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => vec![],
        Err(e) => return Err(e.into()),
    };
    resolve(doc, &overrides, component_materials)
}
fn resolve(
    doc: &gltf::Gltf,
    overrides: &[Override],
    component_materials: &BTreeMap<Vec<String>, String>,
) -> Result<Assembly, crate::SceneError> {
    let lib = crate::materials::library()?;
    let collars = ozton_onshape_import::vex_catalog::collar_meshes(doc);
    let scene = doc
        .default_scene()
        .or_else(|| doc.scenes().next())
        .ok_or("No GLB scene")?;
    let mut stack: Vec<_> = scene
        .nodes()
        .map(|n| (n, Mat4::IDENTITY, vec![], vec![], vec![]))
        .collect();
    let mut visited = HashSet::new();
    let mut used = HashSet::new();
    let mut variants = Vec::<Variant>::new();
    let mut instances = vec![];
    let mut unmatched = vec![];
    while let Some((node, parent, mut path, mut nodes, mut names)) = stack.pop() {
        if !visited.insert(node.index()) {
            return Err("GLB scene contains a cycle or shared node".into());
        }
        if let Some(ids) = ozton_onshape_import::resolve_node_occurrence(&node, !path.is_empty()) {
            path = ids;
        }
        nodes.push(node.index());
        let transform = parent * Mat4::from_cols_array_2d(&node.transform().matrix());
        let name = node.name().unwrap_or_default();
        if let Some(mesh) = node.mesh() {
            let label = if name.is_empty() {
                mesh.name().unwrap_or("unnamed")
            } else {
                name
            };
            let clean_label = identity::label(label, &names, collars.contains(&mesh.index()));
            let colors: Vec<_> = mesh
                .primitives()
                .map(|p| {
                    let [r, g, b, _] = p.material().pbr_metallic_roughness().base_color_factor();
                    u32::from_be_bytes([0., r, g, b].map(|v| (v * 255.).round() as u8))
                })
                .collect();
            let count = colors.len();
            let clear = is_clear(&mesh);
            let slots = if let Some(rule) = overrides
                .iter()
                .find(|r| !path.is_empty() && r.occurrence == path)
            {
                if rule.slots.len() != count {
                    return Err(format!("Wrong slot count for {label}").into());
                }
                for id in &rule.slots {
                    lib.get(id)?;
                }
                used.insert(path.clone());
                rule.slots.clone()
            } else if let Some(material_id) = (!path.is_empty())
                .then(|| component_materials.get(&path))
                .flatten()
            {
                lib.get(material_id)?;
                vec![material_id.clone(); count]
            } else if let Some(ids) = lib.slots(&clean_label, &names, &colors) {
                ids
            } else if clear {
                vec!["clear".into(); count]
            } else {
                unmatched.push(format!("{label} ({count} surfaces)"));
                vec![]
            };
            let high_strength_chain = clean_label
                .split(|c: char| !c.is_ascii_digit() && c != '-')
                .any(|s| s == "276-2172")
                || clean_label
                    .to_ascii_lowercase()
                    .contains("high strength chain");
            let index = variants
                .iter()
                .position(|v| {
                    v.source_mesh == mesh.index()
                        && v.slots == slots
                        && v.high_strength_chain == high_strength_chain
                })
                .unwrap_or_else(|| {
                    variants.push(Variant {
                        source_mesh: mesh.index(),
                        slots,
                        high_strength_chain,
                    });
                    variants.len() - 1
                });
            instances.push(Instance {
                mesh: index,
                transform,
                path: path.clone(),
                nodes: nodes.clone(),
                label: clean_label,
                owner: names[names.len().saturating_sub(path.len())..].join(" / "),
                clear,
            });
        }
        names.push(name.to_owned());
        stack.extend(
            node.children()
                .map(|child| (child, transform, path.clone(), nodes.clone(), names.clone())),
        );
    }
    if used.len() != overrides.len() {
        return Err("materials.json has duplicate or unknown occurrences".into());
    }
    unmatched.sort();
    unmatched.dedup();
    Ok(Assembly {
        variants,
        instances,
        unmatched,
    })
}

/// A neutral, transparent CAD finish. This alone says nothing about the part's physics.
fn is_clear(mesh: &gltf::Mesh<'_>) -> bool {
    mesh.primitives().len() == 1
        && mesh.primitives().all(|p| {
            let material = p.material();
            let [r, g, b, a] = material.pbr_metallic_roughness().base_color_factor();
            material.alpha_mode() == gltf::material::AlphaMode::Blend
                && [r, g, b] == [1.; 3]
                && a > 0.
                && a < 1.
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drivetrain_finishes_and_nested_collars() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/robot.ozton");
        let gltf = gltf::Gltf::open(&path).unwrap();
        let assembly = load(&gltf, &path).unwrap();
        assert!(assembly.unmatched.is_empty(), "{:?}", assembly.unmatched);
        let collars: Vec<_> = assembly
            .instances
            .iter()
            .filter(|part| part.label == "VEX Steel Shaft Collar")
            .collect();
        assert_eq!(collars.len(), 14);
        assert!(
            collars
                .iter()
                .all(|part| assembly.variants[part.mesh].slots == ["steel"])
        );
        assert_ne!(collars[0].path, collars[1].path);
        assert_eq!(identity::label("Cut-Extrude2", &[], false), "Cut-Extrude2");
    }

    #[test]
    fn reordered_surfaces_preserve_hardware_finishes() {
        let library = crate::materials::library().unwrap();
        let slots = |name, colors: &[u32]| library.slots(name, &[], colors);
        assert_eq!(
            slots("276-6101", &[0x4d4d4d, 0xcccccc]).unwrap(),
            ["hub", "steel"]
        );
        assert_eq!(slots("276-6101", &[0xcccccc, 0xcccccc]), None);
        assert_eq!(
            slots("VersaHex 217-8004 modified", &[0x404040]).unwrap(),
            ["hub"]
        );
        assert_eq!(
            slots("2” Omni-Directional Wheel (276-9044)", &[0x343434; 2]).unwrap(),
            ["hub", "hub"]
        );
        assert_eq!(
            slots("35 Link High Strength Chain (276-2172)", &[0x707980]).unwrap(),
            ["black_nylon"]
        );
        assert_eq!(
            slots("2\" 30A Straight Flex Wheel (217-6353)", &[0xcccccc]).unwrap(),
            ["roller"]
        );
        let motor = slots(
            "276-4840",
            &[
                0x25282a, 0x795a00, 0xcccccc, 0xff0000, 0x0203ff, 0x027ee2, 0xa58400, 0xf93636,
                0xfacb43,
            ],
        )
        .unwrap();
        assert_eq!(motor[5], "cartridge_blue");
    }

    #[test]
    fn component_labels_keep_product_details_and_discard_occurrence_numbers() {
        use ozton_onshape_import::vex_catalog::{part_label, passive_kind};
        assert_eq!(
            part_label(r#"Toggle Mech Right <1> / 2" 30A Straight Flex Wheel (217-6353) <1>"#),
            r#"2" 30A Straight Flex Wheel (217-6353)"#
        );
        assert_eq!(part_label("Part 2 <prototype>"), "Part 2 <prototype>");
        assert_eq!(
            part_label("276-6103"),
            "VEX Star Drive Shaft Collar (276-6103)"
        );
        assert_eq!(
            part_label("VersaHex 217-8004 modified - 1/4 in square <2>"),
            "VersaHex Adapter (217-8004) modified - 1/4 in square"
        );
        for name in ["VersaHexAdapter", "Versa-Hex Adaptor"] {
            let label = identity::label("Part 1", &[format!("{name} <2>")], false);
            assert_eq!(label, name);
            assert_eq!(passive_kind(&label), Some("VersaHex adapter"));
        }
    }
}
