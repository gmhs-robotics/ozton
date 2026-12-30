//! Fit collision proxies in the rigid link frame once during import.
use sha2::{Digest, Sha256};

use super::*;
pub(super) type ShapeCache = BTreeMap<[u8; 32], Option<Vec<ColliderShape>>>;

fn fit(mesh: &TriangleMesh, cache: &mut ShapeCache) -> Option<Vec<ColliderShape>> {
    // Include topology and local vertices. Repeated instances often have
    // different placements but identical part-space geometry.
    let mut hash = Sha256::new();
    hash.update(mesh.vertices.len().to_le_bytes());
    for v in mesh.vertices.iter().flatten() {
        hash.update(v.to_le_bytes());
    }
    for i in mesh.triangles.iter().flatten() {
        hash.update(i.to_le_bytes());
    }
    cache
        .entry(hash.finalize().into())
        .or_insert_with(|| {
            let (_, half) = mesh.obb()?;
            let (vol, _) = mesh.volume_and_centroid()?;
            fit_custom_mesh_colliders(
                &mesh.vertices,
                &mesh.triangles,
                8. * half.into_iter().product::<f64>(),
                vol,
            )
        })
        .clone()
}

pub(super) fn structural_colliders(
    p: &Part,
    local: Matrix,
    meshes: &[TriangleMesh],
    cache: &mut ShapeCache,
) -> Vec<ColliderSpec> {
    let lower = p.raw_name.to_ascii_lowercase();
    let kind = crate::vex_catalog::passive_kind(&p.raw_name);
    let round_stock = matches!(
        kind,
        Some("Spacer" | "Standoff" | "Washer" | "Shaft collar" | "Nut" | "Sprocket")
    );
    let material_name = p.material.to_ascii_lowercase();
    let is_acrylic = ["acrylic", "plexiglass", "plexiglas", "pmma"]
        .iter()
        .any(|name| material_name.contains(name) || lower.contains(name));
    let bulk = crate::mass::classify_material(p).0;
    let material = if let Some(surface) = p.stock.and_then(|part| part.surface) {
        surface
    } else if bulk == MaterialKind::POLYCARBONATE && is_acrylic {
        ContactMaterial::ACRYLIC
    } else {
        bulk.contact_material()
    };

    if matches!(kind, Some("Screw" | "Bolt"))
        && let Some(mesh) = p.mesh.map(|idx| &meshes[idx])
        && let Some(sections) = ozton_robot_model::spec::fastener_profile(
            mesh.vertices
                .iter()
                .map(|v| glam::DVec3::from(*v).as_vec3()),
        )
    {
        return sections
            .into_iter()
            .map(|(z, shape)| ColliderSpec {
                local_pos_m: point(local, [0., 0., f64::from(z)]),
                local_quat_xyzw: quat(local),
                shape,
                material: Some(material),
                restitution: cad::STRUCTURE_RESTITUTION,
                is_sensor: false,
                surface: ColliderSurface::Standard,
                occurrence: p.path.clone(),
                optically_clear: false,
            })
            .collect();
    }

    if (round_stock || matches!(p.component, Component::Gear(..)))
        && let Some(mesh) = p.mesh.map(|i| &meshes[i])
        && let Some(bounds) = mesh.aabb()
    {
        // Turned stock has a pair of flat end faces. Identify their normal
        // from the vertices on the two support planes, even for square aspect.
        let planes = |i: usize| {
            mesh.vertices
                .iter()
                .filter(|v| {
                    (v[i] - bounds.min[i]).abs() < 1e-6 || (v[i] - bounds.max[i]).abs() < 1e-6
                })
                .count()
        };
        let dims = bounds.size();
        let axis = if matches!(p.component, Component::Gear(..)) || kind == Some("Sprocket") {
            [1, 2].into_iter().fold(0, |best, i| {
                if dims[i].total_cmp(&dims[best]).is_lt() {
                    i
                } else {
                    best
                }
            })
        } else {
            let best_planes = planes(0);
            [1, 2]
                .into_iter()
                .fold((0, best_planes), |(best, best_count), i| {
                    let count = planes(i);
                    if count >= best_count {
                        (i, count)
                    } else {
                        (best, best_count)
                    }
                })
                .0
        };
        let mut direction = [0.; 3];
        direction[axis] = 1.;
        let radius_m = 0.25 * (dims[(axis + 1) % 3] + dims[(axis + 2) % 3]);
        if radius_m > 0. && dims[axis] > 0. {
            return vec![ColliderSpec {
                local_pos_m: point(local, bounds.center()),
                local_quat_xyzw: quat_from_z_to(unit(rot(local, direction))),
                shape: ColliderShape::Cylinder {
                    half_height_m: dims[axis] * 0.5,
                    radius_m,
                },
                material: Some(material),
                restitution: cad::STRUCTURE_RESTITUTION,
                is_sensor: false,
                surface: ColliderSurface::Standard,
                occurrence: p.path.clone(),
                optically_clear: false,
            }];
        }
    }

    if matches!(p.component, Component::Channel)
        && let Some(mesh) = p.mesh.map(|i| &meshes[i])
        && let Some(walls) = super::channel::walls(mesh)
    {
        return walls
            .into_iter()
            .map(|(frame, half_extents_m)| {
                let pose = mul(local, frame);
                ColliderSpec {
                    local_pos_m: pos(pose),
                    local_quat_xyzw: quat(pose),
                    shape: ColliderShape::Box { half_extents_m },
                    material: Some(material),
                    restitution: cad::STRUCTURE_RESTITUTION,
                    is_sensor: false,
                    surface: ColliderSurface::Standard,
                    occurrence: p.path.clone(),
                    optically_clear: false,
                }
            })
            .collect();
    }
    // Prefer small primitive proxies for hardware. Decompose larger free-form solids.
    if matches!(p.component, Component::Unknown)
        && !matches!(
            kind,
            Some(
                "Screw"
                    | "Bolt"
                    | "Bearing"
                    | "Rivet"
                    | "Gear insert"
                    | "Shaft insert"
                    | "Sprocket insert"
                    | "Insert"
                    | "Retainer"
                    | "VersaHex adapter"
                    | "Adapter"
                    | "Shaft adapter"
            )
        )
        && let Some(mesh_idx) = p.mesh
    {
        let mesh = &meshes[mesh_idx];
        if let Some(shapes) = fit(mesh, cache) {
            return shapes
                .into_iter()
                .map(|shape| ColliderSpec {
                    local_pos_m: pos(local),
                    local_quat_xyzw: quat(local),
                    shape,
                    material: Some(material),
                    restitution: cad::STRUCTURE_RESTITUTION,
                    is_sensor: false,
                    surface: ColliderSurface::Standard,
                    occurrence: p.path.clone(),
                    optically_clear: false,
                })
                .collect();
        }
    }

    let (pose, half_extents_m) = if let Some((obb, half)) = p.mesh.and_then(|m| meshes[m].obb()) {
        (mul(local, obb), half.map(|v| v.max(0.001)))
    } else {
        (mul(local, translate(p.center)), scale(p.size, 0.5))
    };
    vec![ColliderSpec {
        local_pos_m: pos(pose),
        local_quat_xyzw: quat(pose),
        shape: ColliderShape::Box { half_extents_m },
        material: Some(material),
        restitution: cad::STRUCTURE_RESTITUTION,
        is_sensor: false,
        surface: ColliderSurface::Standard,
        occurrence: p.path.clone(),
        optically_clear: false,
    }]
}
