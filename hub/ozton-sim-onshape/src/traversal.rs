//! Onshape hierarchical assembly traversal and mate-connector axis/center refinement.

use std::collections::HashMap;

use crate::{
    assembly::*,
    geometry::TriangleMesh,
    math::*,
    vex_catalog::{recognize, Component},
    ImportError,
};

pub(crate) struct Part {
    pub path: Vec<String>,
    pub name: String,
    pub fixed: bool,
    pub pose: Matrix,
    pub component: Component,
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

    pub fn direction(&self) -> V {
        unit(rot(self.pose, self.axis))
    }
}

pub(crate) struct Feature<'a> {
    pub scope: Vec<String>,
    pub data: &'a AssemblyFeature,
}

impl Feature<'_> {
    pub fn kind(&self) -> String {
        let f = self.data;
        let d = &f.feature_data;
        [&d.relation.relation_type, &d.mate_type, &f.feature_type]
            .into_iter()
            .find(|s| !s.is_empty())
            .map(|s| s.to_ascii_uppercase().replace([' ', '-'], "_"))
            .unwrap_or_default()
    }

    pub fn id(&self) -> String {
        let mut path = self.scope.clone();
        path.push(self.data.id.clone());
        path.join("/")
    }
}

pub(crate) struct Scene<'a> {
    pub parts: Vec<Part>,
    pub features: Vec<Feature<'a>>,
    pub warnings: Vec<String>,
    pub paths: HashMap<Vec<String>, std::ops::Range<usize>>,
    pub rigid: Vec<std::ops::Range<usize>>,
    pub parametric_paths: HashMap<Vec<String>, String>,
}

impl Scene<'_> {
    pub fn glb_path(&self, path: &[String]) -> Vec<String> {
        let mut glb_path = Vec::with_capacity(path.len());
        for (i, instance) in path.iter().enumerate() {
            // Onshape GLB metadata inserts the parametric feature ID before replicas.
            if let Some(feature) = self.parametric_paths.get(&path[..=i]) {
                glb_path.push(feature.clone());
            }
            glb_path.push(instance.clone());
        }
        glb_path
    }
}

struct Walker<'a> {
    doc: &'a OnshapeAssembly,
    meshes: &'a [TriangleMesh],
    mesh_occurrences: HashMap<&'a [String], usize>,
    scene: Scene<'a>,
    occurrences: HashMap<&'a [String], &'a Occurrence>,
}

fn compatible(a: &str, b: &str) -> bool {
    a.is_empty() || b.is_empty() || a == b
}

fn matches_definition(i: &AssemblyInstance, doc: &str, element: &str, config: &str) -> bool {
    i.element_id == element
        && compatible(&i.document_id, doc)
        && compatible(&i.configuration, config)
}

impl<'a> Walker<'a> {
    fn walk(
        &mut self,
        assembly: &'a RootAssembly,
        prefix: &[String],
        parent: Matrix,
        fixed: bool,
    ) -> Result<bool, ImportError> {
        if prefix.len() > self.doc.sub_assemblies.len().min(128) {
            return Err(ImportError::Invalid(
                "recursive or excessively nested assembly".into(),
            ));
        }
        let start = self.scene.parts.len();
        let mut moving = false;
        for data in assembly.features.iter().filter(|f| !f.suppressed) {
            let feature = Feature {
                scope: prefix.to_vec(),
                data,
            };
            moving |= matches!(
                feature.kind().as_str(),
                "REVOLUTE"
                    | "SLIDER"
                    | "CYLINDRICAL"
                    | "BALL"
                    | "PIN_SLOT"
                    | "PINSLOT"
                    | "PLANAR"
                    | "PARALLEL"
            );
            self.scene.features.push(feature);
        }
        for feature in assembly
            .parametric_instances
            .iter()
            .filter(|f| !f.suppressed && !f.id.is_empty())
        {
            for instance in feature.children.iter().flat_map(|c| &c.instance_ids) {
                let mut path = prefix.to_vec();
                path.push(instance.clone());
                self.scene.parametric_paths.insert(path, feature.id.clone());
            }
        }
        for i in assembly.instances.iter().filter(|i| !i.suppressed) {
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
            // Skip suppressed or hidden occurrences (e.g., inactive configurable sub-assembly variants).
            if local.is_some_and(|o| o.suppressed || o.hidden) {
                continue;
            }
            let pose = absolute.map_or_else(
                || mul(parent, local.map(|o| o.transform).or(i.transform).unwrap_or(ID)),
                |o| o.transform,
            );
            let grounded = fixed || i.fixed || local.is_some_and(|o| o.fixed);
            let first = self.scene.parts.len();
            if i.instance_type.eq_ignore_ascii_case("assembly")
                || (i.part_id.is_empty()
                    && !i.element_id.is_empty()
                    && i.instance_type.is_empty()
                    && self
                        .doc
                        .sub_assemblies
                        .iter()
                        .any(|s| s.element_id == i.element_id))
            {
                let Some(sub) = self
                    .doc
                    .sub_assemblies
                    .iter()
                    .find(|s| matches_definition(i, &s.document_id, &s.element_id, &s.configuration))
                else {
                    self.scene
                        .warnings
                        .push(format!("Missing subassembly {}", path.join("/")));
                    continue;
                };
                moving |= self.walk(sub, &path, pose, grounded)?;
            } else {
                self.leaf(i, path.clone(), pose, grounded);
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
        if (assembly.is_rigid || (!prefix.is_empty() && !moving)) && start < self.scene.parts.len()
        {
            self.scene.rigid.push(start..self.scene.parts.len());
        }
        Ok(moving && !assembly.is_rigid)
    }

    fn leaf(&mut self, i: &AssemblyInstance, path: Vec<String>, pose: Matrix, fixed: bool) {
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
        let name = [&i.name, &info.name, &i.id]
            .into_iter()
            .find(|n| !n.is_empty())
            .unwrap()
            .clone();
        let key = path.join("/");
        let names = [&key, &i.id, &name, &i.part_id];
        let glb_path = self.scene.glb_path(&path);
        let mesh = self
            .mesh_occurrences
            .get(glb_path.as_slice())
            .or_else(|| self.mesh_occurrences.get(path.as_slice()))
            .copied()
            .or_else(|| {
                names.iter().filter(|s| !s.is_empty()).find_map(|s| {
                    self.meshes.iter().position(|m| m.occurrence.is_empty() && m.name == s.as_str())
                })
            })
            .or_else(|| {
                self.meshes.iter().position(|m| {
                    m.occurrence.is_empty()
                        && m.name.eq_ignore_ascii_case(name.split(" <").next().unwrap_or(&name))
                })
            });
        let bounds = mesh.and_then(|index| self.meshes[index].aabb());
        let dimensions = i.dimensions.or(info.dimensions).or(bounds.map(|b| b.size()));
        let sku = i
            .part_number
            .as_ref()
            .or(info.part_number.as_ref())
            .map_or("", String::as_str);
        let component = recognize(&name, sku, dimensions);
        let size = dimensions
            .unwrap_or_else(|| component.defaults().0)
            .map(|x| x.abs().max(0.0001));
        let center = bounds.map_or([0.0; 3], |b| b.center());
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
        self.scene.parts.push(Part {
            path,
            name,
            fixed,
            pose,
            component,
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

/// Refine rotary parts' local `(center, axis)` directly from Onshape mate connectors (`matedCS`).
///
/// In real VEX Onshape assemblies, parts often have Part Studio origins offset from their
/// shaft/axle centers, whereas mate connectors sit directly on the axle center and point along
/// the exact rotation axis.
fn refine_from_mate_connectors(scene: &mut Scene<'_>) {
    let mut part_cs: HashMap<usize, (V, V)> = HashMap::new();
    let mut sub_cs: HashMap<Vec<String>, (V, V)> = HashMap::new();

    for f in &scene.features {
        if !matches!(
            f.kind().as_str(),
            "FASTENED" | "REVOLUTE" | "CYLINDRICAL" | "SLIDER"
        ) {
            continue;
        }
        for e in &f.data.feature_data.mated_entities {
            let Some(cs) = &e.mated_cs else {
                continue;
            };
            let local_ax = cs.axis();
            if norm(local_ax) < 0.5 {
                continue;
            }
            let key = [f.scope.as_slice(), e.mated_occurrence.as_slice()].concat();
            let Some(range) = scene.paths.get(&key) else {
                continue;
            };
            let Some(idx) = range.clone().next() else {
                continue;
            };
            let p = &scene.parts[idx];
            let origin_w = point(p.pose, cs.origin);
            let axis_w = unit(rot(p.pose, local_ax));
            part_cs.entry(idx).or_insert((origin_w, axis_w));
            // If this mate is in a parent scope and touches a child inside a sub-assembly
            // (e.g., a wheel sub-assembly mated via its shaft insert), record for the sub-assembly too.
            if f.scope.is_empty() && e.mated_occurrence.len() >= 2 {
                let sub_key = vec![e.mated_occurrence[0].clone()];
                sub_cs.entry(sub_key).or_insert((origin_w, axis_w));
            }
        }
    }

    for (idx, p) in scene.parts.iter_mut().enumerate() {
        let is_rotary = matches!(
            p.component,
            Component::Motor(_)
                | Component::Wheel(..)
                | Component::Roller(_)
                | Component::Gear(_)
                | Component::Sprocket(_)
                | Component::Shaft
                | Component::Sensor(crate::vex_catalog::Sensor::Rotation)
        );
        if !is_rotary || p.mesh.is_some() {
            continue;
        }
        let inv = inverse(p.pose);
        if let Some(&(ow, aw)) = part_cs.get(&idx) {
            // For motors, keep the axis from `matedCS` (exact shaft axis!) and center near socket.
            p.axis = unit(rot(inv, aw));
            if !matches!(p.component, Component::Motor(_)) {
                p.center = point(inv, ow);
            }
        } else if p.component.is_rotary_wheel() && p.path.len() >= 2 {
            // Wheel part inside a wheel+inserts sub-assembly: inherit the exact shaft-insert mate center & axis!
            let sub_key = vec![p.path[0].clone()];
            if let Some(&(ow, aw)) = sub_cs.get(&sub_key) {
                p.center = point(inv, ow);
                p.axis = unit(rot(inv, aw));
            }
        }
    }
}

pub(crate) fn traverse<'a>(
    doc: &'a OnshapeAssembly,
    meshes: &'a [TriangleMesh],
) -> Result<Scene<'a>, ImportError> {
    let mut mesh_occurrences = HashMap::new();
    for (index, mesh) in meshes.iter().enumerate().filter(|(_, mesh)| !mesh.occurrence.is_empty()) {
        mesh_occurrences.entry(mesh.occurrence.as_slice()).or_insert(index);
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
            warnings: vec![],
            paths: HashMap::new(),
            rigid: vec![],
            parametric_paths: HashMap::new(),
        },
    };
    walker.walk(&doc.root_assembly, &[], ID, false)?;
    if walker.scene.parts.is_empty() {
        return Err(ImportError::Invalid(
            "no active leaf parts in assembly".into(),
        ));
    }
    refine_from_mate_connectors(&mut walker.scene);
    Ok(walker.scene)
}
