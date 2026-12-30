//! Onshape hierarchical assembly traversal and explicit Mirror feature resolution.
//!
//! Preserves every active part strictly in Onshape assembly origin `(0, 0, 0)` coordinates
//! with zero geometric mate guessing.

use std::collections::{HashMap, HashSet};

use crate::{
    ImportError,
    assembly::*,
    geometry::TriangleMesh,
    math::*,
    vex_catalog::{Component, clean_display_name, resolve},
};

pub(crate) struct Part {
    pub path: Vec<String>,
    pub raw_name: String,
    pub path_label: String,
    pub fixed: bool,
    pub pose: Matrix,
    pub component: Component,
    pub stock: Option<&'static ozton_robot_model::hardware::HardwarePart>,
    pub is_flex: bool,
    pub flex_shore_a: Option<u8>,
    pub wheel_size: Option<ozton_robot_model::components::wheel::WheelSize>,
    pub size: V,
    pub center: V,
    pub axis: V,
    pub material: String,
    pub mass: MassPropertiesBody,
    pub mesh: Option<usize>,
    pub body: usize,
}

impl Part {
    pub fn position(&self) -> V {
        point(self.pose, self.center)
    }
}

pub(crate) struct Feature<'a> {
    pub scope: Vec<String>,
    pub scope_labels: Vec<String>,
    pub data: &'a AssemblyFeature,
}

impl Feature<'_> {
    pub fn name(&self) -> &str {
        let name = self.data.feature_data.name.trim();
        if name.is_empty() {
            self.data.name.trim()
        } else {
            name
        }
    }

    pub fn kind(&self) -> String {
        let f = self.data;
        let d = &f.feature_data;
        [&d.relation.relation_type, &d.mate_type, &f.feature_type]
            .into_iter()
            .find(|s| !s.is_empty())
            .map(|s| s.to_ascii_uppercase().replace([' ', '-'], "_"))
            .unwrap_or_default()
    }

    pub fn scoped_id(&self) -> String {
        let mut path = self.scope.clone();
        path.push(self.data.id.clone());
        path.join("/")
    }
}

/// Explicit Onshape Assembly `Mirror` parametric instance linking a mirrored subtree to its seed.
#[derive(Clone, Debug)]
pub(crate) struct MirrorBinding {
    pub seed_prefix: Vec<String>,
    pub mirror_prefix: Vec<String>,
    /// Mirror reflection plane `dot(normal, p) = plane_d` in Onshape coordinates.
    pub normal: V,
    pub plane_d: f64,
}

impl MirrorBinding {
    pub fn reflect_point(&self, p: V) -> V {
        let signed_dist = dot(self.normal, p) - self.plane_d;
        sub(p, scale(self.normal, 2.0 * signed_dist))
    }

    pub fn reflect_vector(&self, v: V) -> V {
        sub(v, scale(self.normal, 2.0 * dot(self.normal, v)))
    }
}

pub(crate) struct Scene<'a> {
    pub parts: Vec<Part>,
    pub part_connectors: Vec<(usize, &'a PartConnector)>,
    pub features: Vec<Feature<'a>>,
    pub warnings: Vec<String>,
    pub paths: HashMap<Vec<String>, std::ops::Range<usize>>,
    pub suppressed_paths: HashSet<Vec<String>>,
    pub patterns: HashMap<Vec<String>, Vec<usize>>,
    pub wheel_assemblies: Vec<(
        Vec<String>,
        std::ops::Range<usize>,
        Matrix,
        ozton_robot_model::components::wheel::WheelSize,
    )>,
    pub rigid: Vec<std::ops::Range<usize>>,
    pub mirrors: Vec<MirrorBinding>,
}

struct Walker<'a> {
    doc: &'a OnshapeAssembly,
    meshes: &'a [TriangleMesh],
    mesh_occurrences: HashMap<&'a [String], usize>,
    scene: Scene<'a>,
    occurrences: HashMap<&'a [String], &'a Occurrence>,
    raw_mirrors: Vec<(Vec<String>, Vec<String>)>,
}

fn compatible(a: &str, b: &str) -> bool {
    a.is_empty() || b.is_empty() || a == b
}

pub(crate) fn matches_definition(
    i: &AssemblyInstance,
    doc: &str,
    element: &str,
    config: &str,
) -> bool {
    i.element_id == element
        && compatible(&i.document_id, doc)
        && compatible(&i.configuration, config)
}

impl<'a> Walker<'a> {
    fn walk(
        &mut self,
        assembly: &'a RootAssembly,
        prefix: &[String],
        labels: &[String],
        parent: Matrix,
        fixed: bool,
    ) -> Result<(), ImportError> {
        if prefix.len() > self.doc.sub_assemblies.len().min(128) {
            return Err(ImportError::Invalid(
                "recursive or excessively nested assembly".into(),
            ));
        }
        let start = self.scene.parts.len();

        for data in assembly.features.iter().filter(|f| !f.suppressed) {
            self.scene.features.push(Feature {
                scope: prefix.to_vec(),
                scope_labels: labels.to_vec(),
                data,
            });
        }

        for param in assembly
            .parametric_instances
            .iter()
            .filter(|p| !p.suppressed && p.kind.eq_ignore_ascii_case("mirror"))
        {
            for child in &param.children {
                let Some(seed_id) = child.seed_occurrence.as_deref().filter(|s| !s.is_empty())
                else {
                    continue;
                };
                let mut seed_prefix = prefix.to_vec();
                seed_prefix.push(seed_id.to_owned());
                for mir_id in &child.instance_ids {
                    if mir_id.is_empty() {
                        continue;
                    }
                    let mut mirror_prefix = prefix.to_vec();
                    mirror_prefix.push(mir_id.clone());
                    self.raw_mirrors.push((seed_prefix.clone(), mirror_prefix));
                }
            }
        }

        for i in &assembly.instances {
            if i.id.is_empty() {
                return Err(ImportError::Invalid("instance is missing id".into()));
            }
            let mut path = prefix.to_vec();
            path.push(i.id.clone());
            let absolute = self.occurrences.get(path.as_slice()).copied();
            let local = absolute.or_else(|| {
                assembly
                    .occurrences
                    .iter()
                    .find(|o| o.path.as_slice() == std::slice::from_ref(&i.id))
            });
            if i.suppressed || local.is_some_and(|o| o.suppressed || o.hidden) {
                self.scene.suppressed_paths.insert(path);
                continue;
            }
            let pose = absolute.map_or_else(
                || {
                    mul(
                        parent,
                        local.map(|o| o.transform).or(i.transform).unwrap_or(ID),
                    )
                },
                |o| o.transform,
            );
            let grounded = fixed || i.fixed || local.is_some_and(|o| o.fixed);
            let mut next_labels = labels.to_vec();
            let clean_inst_name = clean_display_name(&i.name);
            if !clean_inst_name.is_empty() {
                next_labels.push(clean_inst_name);
            }
            let first = self.scene.parts.len();
            let is_sub = i.instance_type.eq_ignore_ascii_case("assembly")
                || (i.part_id.is_empty()
                    && !i.element_id.is_empty()
                    && i.instance_type.is_empty()
                    && self
                        .doc
                        .sub_assemblies
                        .iter()
                        .any(|s| s.element_id == i.element_id));
            if is_sub {
                let Some(sub) = self
                    .doc
                    .sub_assemblies
                    .iter()
                    .find(|s| {
                        matches_definition(i, &s.document_id, &s.element_id, &s.configuration)
                    })
                    .or_else(|| {
                        self.doc
                            .sub_assemblies
                            .iter()
                            .find(|s| s.element_id == i.element_id)
                    })
                else {
                    self.scene
                        .warnings
                        .push(format!("Missing subassembly {}", path.join("/")));
                    continue;
                };
                self.walk(sub, &path, &next_labels, pose, grounded)?;
                if let Some(size) = crate::vex_catalog::wheel_by_sku(
                    &i.name,
                    i.part_number.as_deref().unwrap_or_default(),
                ) {
                    self.scene.wheel_assemblies.push((
                        path.clone(),
                        first..self.scene.parts.len(),
                        pose,
                        size,
                    ));
                }
            } else {
                self.leaf(i, path.clone(), &next_labels, pose, grounded);
            }
            if self
                .scene
                .paths
                .insert(path, first..self.scene.parts.len())
                .is_some()
            {
                return Err(ImportError::Invalid("duplicate instance path".into()));
            }
        }
        // A mate group can refer to a pattern feature instead of listing every copy.
        // Keep the seed independent unless the group also names it.
        for pattern in assembly
            .parametric_instances
            .iter()
            .filter(|p| !p.suppressed)
        {
            let members: Vec<_> = pattern
                .children
                .iter()
                .flat_map(|c| &c.instance_ids)
                .filter_map(|id| {
                    self.scene
                        .paths
                        .get(&[prefix, std::slice::from_ref(id)].concat())
                })
                .flat_map(|range| range.clone())
                .collect();
            if !members.is_empty() {
                self.scene.patterns.insert(
                    [prefix, std::slice::from_ref(&pattern.id)].concat(),
                    members,
                );
            }
        }
        if assembly.is_rigid && start < self.scene.parts.len() {
            self.scene.rigid.push(start..self.scene.parts.len());
        }
        Ok(())
    }

    fn leaf(
        &mut self,
        i: &'a AssemblyInstance,
        path: Vec<String>,
        labels: &[String],
        pose: Matrix,
        fixed: bool,
    ) {
        let info = self
            .doc
            .parts
            .iter()
            .find(|p| {
                !i.part_id.is_empty()
                    && p.part_id == i.part_id
                    && matches_definition(i, &p.document_id, &p.element_id, &p.configuration)
            })
            .unwrap_or(i);
        let raw_name = if !i.name.is_empty() {
            &i.name
        } else if !info.name.is_empty() {
            &info.name
        } else {
            &i.id
        };
        let name = clean_display_name(raw_name);
        let path_label = if labels.is_empty() {
            name.clone()
        } else {
            labels.join(" / ")
        };
        let key = path.join("/");
        let mesh = self.mesh_occurrences.get(path.as_slice()).copied();
        let name = if crate::vex_catalog::is_collar_feature(&name)
            && mesh.is_some_and(|index| self.meshes[index].name == "Shaft collar")
        {
            "Shaft collar".to_owned()
        } else {
            name
        };
        let bounds = mesh.and_then(|index| self.meshes[index].aabb());
        let dimensions = i
            .dimensions
            .or(info.dimensions)
            .or(bounds.map(Bounds::size));
        let sku = i
            .part_number
            .as_ref()
            .or(info.part_number.as_ref())
            .map_or("", String::as_str);
        let (component, stock) = resolve(&name, sku, dimensions);
        use ozton_robot_model::components::wheel::FlexWheel;
        let label = format!("{name} {sku}");
        let is_flex = matches!(component, Component::Wheel(..))
            && stock.map_or_else(|| FlexWheel::is_family(&label), |p| p.family == "flex");
        let flex_shore_a = if is_flex {
            let sku = stock.and_then(|p| p.skus.first()).copied().unwrap_or("");
            FlexWheel::detect(&format!("{sku} {label}")).map(|w| w.shore_a)
        } else {
            None
        };
        let size = dimensions
            .unwrap_or_else(|| {
                let mut size = component.fallback_size_m();
                if is_flex {
                    let inch = ozton_robot_model::spec::INCH_M;
                    use ozton_robot_model::engineering::flex;
                    size[0] = if size[1] >= 2. * flex::LARGE_HUB_THRESHOLD_IN * inch {
                        flex::LARGE_WIDTH_IN * inch
                    } else {
                        flex::SMALL_WIDTH_IN * inch
                    };
                }
                size
            })
            .map(|x| x.abs().max(0.0001));
        let center = bounds.map_or([0.0; 3], Bounds::center);
        let mass = [&key, &i.id, &i.part_id]
            .iter()
            .filter(|s| !s.is_empty())
            .find_map(|s| self.doc.mass_properties.bodies.get(*s))
            .or(i.mass_properties.as_ref())
            .or(info.mass_properties.as_ref())
            .cloned()
            .unwrap_or_default();
        let material = i
            .material
            .as_ref()
            .or(info.material.as_ref())
            .unwrap_or(&name)
            .to_lowercase();
        let axis = i.axis.or(info.axis).unwrap_or_else(|| component.axis(size));
        for connector in &info.mate_connectors {
            if !connector.name.trim().is_empty() && !connector.feature_id.is_empty() {
                self.scene
                    .part_connectors
                    .push((self.scene.parts.len(), connector));
            }
        }
        self.scene.parts.push(Part {
            path,
            path_label,
            fixed,
            pose,
            component,
            stock,
            is_flex,
            flex_shore_a,
            wheel_size: stock
                .and_then(|p| p.skus.first())
                .and_then(|sku| ozton_robot_model::components::wheel::WheelSize::by_sku(sku)),
            raw_name: name,
            size,
            center,
            axis,
            material,
            mass,
            mesh,
            body: 0,
        });
    }
}

fn resolve_mirror_planes(scene: &mut Scene<'_>, raw_mirrors: Vec<(Vec<String>, Vec<String>)>) {
    for (seed_prefix, mirror_prefix) in raw_mirrors {
        let mut normal_sum = [0.0; 3];
        let mut midpoints = Vec::new();
        for part in &scene.parts {
            if !part.path.starts_with(&seed_prefix) {
                continue;
            }
            let suffix = &part.path[seed_prefix.len()..];
            let mut mir_path = mirror_prefix.clone();
            mir_path.extend_from_slice(suffix);
            let Some(range) = scene.paths.get(&mir_path) else {
                continue;
            };
            let Some(mir_idx) = range.clone().next() else {
                continue;
            };
            let p_seed = part.position();
            let p_mir = scene.parts[mir_idx].position();
            let diff = sub(p_seed, p_mir);
            let len = norm(diff);
            if len < 0.01 {
                continue;
            }
            let dir = scale(diff, 1.0 / len);
            if norm(normal_sum) > 1e-6 && dot(dir, normal_sum) < 0.0 {
                normal_sum = sub(normal_sum, dir);
            } else {
                normal_sum = add(normal_sum, dir);
            }
            midpoints.push(scale(add(p_seed, p_mir), 0.5));
        }
        if norm(normal_sum) < 1e-6 || midpoints.is_empty() {
            scene.warnings.push(format!(
                "Could not determine mirror plane for mirrored instance {}",
                mirror_prefix.join("/")
            ));
            continue;
        }
        let normal = unit(normal_sum);
        let plane_d =
            midpoints.iter().map(|&m| dot(normal, m)).sum::<f64>() / (midpoints.len() as f64);
        scene.mirrors.push(MirrorBinding {
            seed_prefix,
            mirror_prefix,
            normal,
            plane_d,
        });
    }
}

pub(crate) fn traverse<'a>(
    doc: &'a OnshapeAssembly,
    meshes: &'a [TriangleMesh],
) -> Result<Scene<'a>, ImportError> {
    let mut mesh_occurrences = HashMap::new();
    for (index, mesh) in meshes
        .iter()
        .enumerate()
        .filter(|(_, mesh)| !mesh.occurrence.is_empty())
    {
        mesh_occurrences
            .entry(mesh.occurrence.as_slice())
            .or_insert(index);
    }
    let mut walker = Walker {
        doc,
        meshes,
        mesh_occurrences,
        occurrences: doc
            .root_assembly
            .occurrences
            .iter()
            .map(|o| (o.path.as_slice(), o))
            .collect(),
        scene: Scene {
            parts: vec![],
            features: vec![],
            part_connectors: vec![],
            warnings: vec![],
            paths: HashMap::new(),
            suppressed_paths: HashSet::new(),
            patterns: HashMap::new(),
            wheel_assemblies: vec![],
            rigid: vec![],
            mirrors: vec![],
        },
        raw_mirrors: vec![],
    };
    walker.walk(&doc.root_assembly, &[], &[], ID, false)?;
    if walker.scene.parts.is_empty() {
        return Err(ImportError::Invalid(
            "no active leaf parts in Onshape assembly".into(),
        ));
    }
    let raw_mirrors = walker.raw_mirrors;
    resolve_mirror_planes(&mut walker.scene, raw_mirrors);
    Ok(walker.scene)
}

use crate::geometry::Bounds;
