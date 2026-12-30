//! Match a roller loop to exactly two sprockets and their revolute joints.
use glam::{Mat4, Vec3};

use super::{Drive, Route, recover};
use crate::{
    JointKind, SimRobotSpec,
    spec::parts::{Part, pose},
};

#[derive(Clone, Debug, PartialEq)]
pub struct Run {
    pub occurrence: Vec<String>,
    pub carrier: String,
    pub collisions: bool,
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
    pub(crate) fn detect(
        spec: &SimRobotSpec,
        parts: &[Part<'_>],
        bytes: &[u8],
        disabled: &std::collections::BTreeSet<Vec<String>>,
        routes: &mut std::collections::HashMap<usize, Option<Route>>,
    ) -> Vec<Self> {
        let mut loops = vec![];
        let mut wheels = vec![];
        for part in parts {
            let (label, body, world) = (part.label, part.body, part.world);
            let mesh = part.mesh.clone();
            if label.contains("276-2172") {
                let route = routes
                    .entry(mesh.index())
                    .or_insert_with(|| rollers(mesh, bytes));
                if let Some(route) = route.clone() {
                    loops.push((part.path.clone(), body, world, route));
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
                    collisions: !disabled.contains(&occurrence),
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
