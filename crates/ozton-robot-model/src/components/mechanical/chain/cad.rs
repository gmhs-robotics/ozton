//! Match a roller loop to exactly two sprockets and their revolute joints.
use std::{
    collections::{HashMap, HashSet},
    path::Path,
};

use glam::{Mat4, Quat, Vec3};

use super::{Drive, Route, recover};
use crate::{JointKind, SimRobotSpec, spec::resolve_node_occurrence};

#[derive(Clone, Debug, PartialEq)]
pub struct Run {
    pub occurrence: Vec<String>,
    pub carrier: String,
    pub material: crate::ContactMaterial,
    pub local: Mat4,
    pub joints: [usize; 2],
    pub signs: [f64; 2],
    pub drive: Drive,
}

struct Wheel<'a> {
    body: &'a str,
    center: Vec3,
    axle: Vec3,
    teeth: usize,
}

fn rollers(mesh: gltf::Mesh<'_>, bytes: &[u8]) -> Option<Route> {
    let mut prims = mesh.primitives();
    let p = prims.next()?;
    if prims.next().is_some() || p.mode() != gltf::mesh::Mode::Triangles {
        return None;
    }
    let reader = p.reader(|b| (b.index() == 0).then_some(bytes));
    let vertices: Vec<_> = reader
        .read_positions()?
        .zip(reader.read_normals()?)
        .map(|(p, n)| (Vec3::from(p), Vec3::from(n).normalize_or_zero()))
        .collect();
    let indices: Vec<_> = reader
        .read_indices()
        .map(|is| is.into_u32().collect())
        .unwrap_or_else(|| (0..vertices.len() as u32).collect());
    if indices.iter().any(|&i| i as usize >= vertices.len()) {
        return None;
    }
    let bounds = p.bounding_box();
    recover(
        bounds.min.into(),
        bounds.max.into(),
        indices
            .as_chunks::<3>()
            .0
            .iter()
            .map(|t| t.map(|i| vertices[i as usize])),
    )
}

impl Run {
    pub(crate) fn detect(spec: &SimRobotSpec, path: &Path) -> Vec<Self> {
        let Some(cad) = &spec.cad else { return vec![] };
        let Ok(doc) = gltf::Gltf::open(path) else {
            return vec![];
        };
        let Some(bytes) = &doc.blob else {
            return vec![];
        };
        let Some(scene) = doc.default_scene().or_else(|| doc.scenes().next()) else {
            return vec![];
        };
        let bodies: HashMap<_, _> = cad
            .body_occurrences
            .iter()
            .flat_map(|(id, paths)| paths.iter().map(move |path| (path, id.as_str())))
            .collect();
        let pose = |p: [f64; 3], q: [f64; 4]| {
            Mat4::from_rotation_translation(
                Quat::from_array(q.map(|x| x as f32)),
                Vec3::from_array(p.map(|x| x as f32)),
            )
        };
        let base = pose(cad.translation_m, cad.rotation_xyzw);
        let mut stack: Vec<_> = scene.nodes().map(|n| (n, base, vec![])).collect();
        let mut visited = HashSet::new();
        let mut loops = vec![];
        let mut wheels = vec![];
        while let Some((node, parent, mut path)) = stack.pop() {
            if !visited.insert(node.index()) {
                return vec![];
            }
            if let Some(ids) = resolve_node_occurrence(&node, !path.is_empty()) {
                path = ids;
            }
            let world = parent * Mat4::from_cols_array_2d(&node.transform().matrix());
            stack.extend(node.children().map(|n| (n, world, path.clone())));
            let Some(mesh) = node.mesh() else { continue };
            let Some(&body) = bodies.get(&path) else {
                continue;
            };
            let label = mesh.name().or(node.name()).unwrap_or_default();
            if label.contains("276-2172") {
                if let Some(route) = rollers(mesh, bytes) {
                    loops.push((path, body, world, route));
                }
            } else if label.contains("Sprocket") {
                let Some(teeth) = label
                    .split_whitespace()
                    .find_map(|word| word.strip_suffix('T')?.parse().ok())
                else {
                    continue;
                };
                let Some(p) = mesh.primitives().next() else {
                    continue;
                };
                let bounds = p.bounding_box();
                let (lo, hi) = (Vec3::from(bounds.min), Vec3::from(bounds.max));
                let extent = hi - lo;
                let axis = (0..3)
                    .min_by(|&a, &b| extent[a].total_cmp(&extent[b]))
                    .unwrap();
                wheels.push(Wheel {
                    body,
                    teeth,
                    center: world.transform_point3((lo + hi) * 0.5),
                    axle: world.transform_vector3(Vec3::AXES[axis]),
                });
            }
        }
        loops
            .into_iter()
            .filter_map(|(occurrence, id, world, route)| {
                let body = spec.bodies.iter().find(|b| b.id == id)?;
                let local =
                    pose(body.initial_pos_local_m, body.initial_quat_xyzw).inverse() * world;
                let inverse = world.inverse();
                let mut matches = wheels.iter().filter_map(|w| {
                    let center = inverse.transform_point3(w.center);
                    if !route.wraps(center, inverse.transform_vector3(w.axle), w.teeth) {
                        return None;
                    }
                    let index = spec
                        .joints
                        .iter()
                        .position(|j| j.child_body == w.body && j.parent_body == id)?;
                    let joint = &spec.joints[index];
                    let JointKind::Revolute { axis, .. } = joint.kind;
                    let axis = Vec3::from_array(axis.map(|v| v as f32)).try_normalize()?;
                    let anchor = Vec3::from_array(joint.parent_anchor_m.map(|v| v as f32));
                    if (local.transform_point3(center) - anchor)
                        .cross(axis)
                        .length()
                        > super::ROLLER_RADIUS
                    {
                        return None;
                    }
                    let sign = axis.dot(local.transform_vector3(route.axis())).signum();
                    Some((index, f64::from(sign), center, w.teeth))
                });
                let (a, sa, first, teeth) = matches.next()?;
                let (b, sb, last, other) = matches.next()?;
                if a == b || other != teeth || matches.next().is_some() {
                    return None;
                }
                let material = body
                    .colliders
                    .iter()
                    .find(|c| c.occurrence == occurrence)
                    .map(|c| c.contact_material())
                    .unwrap_or(crate::engineering::surfaces::CHASSIS);
                Some(Self {
                    material,
                    occurrence,
                    carrier: id.into(),
                    local,
                    joints: [a, b],
                    signs: [sa, sb],
                    drive: route.drive([first, last], teeth)?,
                })
            })
            .collect()
    }
}
