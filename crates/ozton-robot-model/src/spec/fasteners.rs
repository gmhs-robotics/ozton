//! Recover screw heads, asymmetric nut retainers and motor housings from CAD.
//! Legacy imports approximated retainers as round nuts, filling rail clearances.
mod contour {
    //! Recover the contact contour in part coordinates. Each mesh is fitted once
    //! per compilation, including when several retainers share the same geometry.
    use super::{ColliderShape, Part, Vector, hull};
    use crate::spec::collider_fit::decompose;

    pub(super) fn profile(part: &Part<'_>, bytes: &[u8]) -> Option<Vec<(f32, ColliderShape)>> {
        let mut vertices = Vec::new();
        let mut triangles = Vec::new();
        for primitive in part.mesh.primitives() {
            let reader = primitive.reader(|b| (b.index() == 0).then_some(bytes));
            let offset = u32::try_from(vertices.len()).ok()?;
            vertices.extend(
                reader
                    .read_positions()?
                    .map(|p| Vector::from(p.map(f64::from))),
            );

            if primitive.mode() != gltf::mesh::Mode::Triangles {
                return None;
            }
            let end = u32::try_from(vertices.len()).ok()?;
            let indices: Vec<_> = match reader.read_indices() {
                Some(indices) => indices
                    .into_u32()
                    .map(|i| i.checked_add(offset))
                    .collect::<Option<_>>()?,
                None => (offset..end).collect(),
            };
            let (faces, remainder) = indices.as_chunks::<3>();
            if !remainder.is_empty() || indices.iter().any(|&i| i >= end) {
                return None;
            }
            triangles.extend_from_slice(faces);
        }
        if vertices.len() < 4 || vertices.iter().any(|p| !p.is_finite()) {
            return None;
        }
        // One hull bridges both the retainer recess and the step in a motor housing.
        if !triangles.is_empty()
            && let Some(shapes) = decompose(&vertices, &triangles)
        {
            return Some(shapes.into_iter().map(|shape| (0., shape)).collect());
        }
        Some(vec![(0., hull(&vertices)?)])
    }
}
use std::collections::HashMap;

use glam::Vec3;
use rapier3d_f64::{math::Vector, parry::transformation::try_convex_hull};

use super::{
    BodySpec, ColliderShape,
    parts::{Part, pose},
};

pub(super) type Profiles = HashMap<(usize, bool), Option<Vec<(f32, ColliderShape)>>>;

pub(super) fn refine(
    profiles: &mut Profiles,
    bodies: &mut [BodySpec],
    parts: &[Part<'_>],
    bytes: &[u8],
    motors: &[super::CadMotorSpec],
) {
    for part in parts {
        let retainer = part.label.to_ascii_lowercase().contains("nut retainer");
        let housing = motors.iter().any(|m| m.occurrence == part.path);
        let contour = retainer || housing;
        if !contour
            && !part
                .label
                .split(|c: char| !c.is_alphanumeric())
                .any(|s| matches!(s, "Screw" | "Bolt"))
        {
            continue;
        }
        let Some(body) = bodies.iter_mut().find(|b| b.id == part.body) else {
            continue;
        };
        let mut matches = body
            .colliders
            .iter()
            .enumerate()
            .filter(|(_, c)| c.occurrence == part.path);
        let Some((index, template)) = matches.next() else {
            continue;
        };
        if matches.next().is_some()
            || !(matches!(template.shape, ColliderShape::Box { .. })
                || retainer && matches!(template.shape, ColliderShape::Cylinder { .. }))
        {
            continue;
        }
        let local = pose(body.initial_pos_local_m, body.initial_quat_xyzw).inverse() * part.world;
        let (scale, rotation, _) = local.to_scale_rotation_translation();
        // A scaled or reflected part would require transforming the profile too.
        if !scale.abs_diff_eq(Vec3::ONE, 1e-5) {
            continue;
        }
        let profile = profiles
            .entry((part.mesh.index(), contour))
            .or_insert_with(|| {
                if contour {
                    return contour::profile(part, bytes);
                }
                let mut primitives = part.mesh.primitives();
                let primitive = primitives.next()?;
                if primitives.next().is_some() {
                    return None;
                }
                let reader = primitive.reader(|b| (b.index() == 0).then_some(bytes));
                Some(Vec::from(fastener_profile(
                    reader.read_positions()?.map(Vec3::from),
                )?))
            });
        let Some(sections) = profile else { continue };
        let colliders = sections
            .iter()
            .map(|(z, shape)| {
                let mut col = template.clone();
                col.local_pos_m = local.transform_point3(Vec3::Z * *z).as_dvec3().to_array();
                col.local_quat_xyzw = rotation.as_dquat().normalize().to_array();
                col.shape = shape.clone();
                col
            })
            .collect::<Vec<_>>();
        body.colliders.splice(index..=index, colliders);
    }
}

fn hull(points: &[Vector]) -> Option<ColliderShape> {
    if points.len() < 4 || points.iter().any(|p| !p.is_finite()) {
        return None;
    }
    let (vertices, _) = try_convex_hull(points).ok()?;
    if vertices.len() < 4 {
        return None;
    }
    let points_m = vertices.into_iter().map(|p| p.to_array()).collect();
    Some(ColliderShape::ConvexPoints { points_m })
}

pub fn fastener_profile(points: impl Iterator<Item = Vec3>) -> Option<[(f32, ColliderShape); 2]> {
    // Onshape stock screws put the bearing face at z=0 and the thread on -Z.
    // Require the widest rim on that face. Other conventions retain their box.
    let mut tip = 0f32;
    let mut top = 0f32;
    let mut head = 0f32;
    let mut shoulder = 0f32;
    let mut shaft = 0f32;
    let mut crown = Vec::new();
    for p in points {
        if !p.is_finite() {
            return None;
        }
        let r = p.truncate().length();
        if p.z < 0. {
            tip = tip.min(p.z);
            shaft = shaft.max(r);
        } else {
            top = top.max(p.z);
            crown.push(Vector::from(p.as_dvec3().to_array()));
            head = head.max(r);
            if p.z == 0. {
                shoulder = shoulder.max(r);
            }
        }
    }
    if !(tip < 0. && top > 0. && shaft > 0. && shaft < head && shoulder == head) {
        return None;
    }
    let head_shape = hull(&crown)?;
    Some([
        (
            tip * 0.5,
            ColliderShape::Cylinder {
                half_height_m: f64::from(-tip) * 0.5,
                radius_m: shaft.into(),
            },
        ),
        (0., head_shape),
    ])
}

#[cfg(test)]
mod tests {
    use rapier3d_f64::{
        parry::query,
        prelude::{Pose, Rotation},
    };

    use super::*;

    #[test]
    fn cad_motor_boxes_follow_their_housing_mesh() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/robot.ozton");
        let mut bundle = crate::RobotCadBundle::load_file(&root, None).unwrap();
        // Legacy fixtures predate per-occurrence proxies. Supply one of
        // the chassis motor boxes as it would appear in a current import.
        let path = bundle
            .constraints
            .motors
            .iter()
            .find(|motor| motor.is_5_5w)
            .unwrap()
            .occurrence
            .clone();
        let chassis = bundle
            .constraints
            .bodies
            .iter_mut()
            .find(|b| b.occurrences.contains(&path))
            .unwrap();
        let mut proxy = chassis.colliders[0].clone();
        proxy.occurrence = path.clone();
        chassis.colliders.push(proxy);
        let spec = bundle.compile().unwrap();
        let housing = spec
            .bodies
            .iter()
            .flat_map(|b| &b.colliders)
            .filter(|c| c.occurrence == path)
            .collect::<Vec<_>>();
        // A single hull fills the step next to the mounting face.
        assert!(housing.len() > 1);
        assert!(
            housing
                .iter()
                .all(|c| matches!(c.shape, ColliderShape::ConvexPoints { .. }))
        );
    }

    #[test]
    fn opposed_domed_heads_clear_at_their_crowns_but_still_collide_at_the_rims() {
        let rings = [(-0.012, 0.002), (0., 0.004), (0.002, 0.002)];
        let points = rings.into_iter().flat_map(|(z, r)| {
            [Vec3::X, Vec3::Y, Vec3::NEG_X, Vec3::NEG_Y].map(move |axis| axis * r + Vec3::Z * z)
        });
        let [(_, shaft), (_, head)] = fastener_profile(points).unwrap();
        assert!(matches!(shaft, ColliderShape::Cylinder { radius_m, .. } if radius_m < 0.0021));
        let head = ozton_rigid_body::collider(&head, Pose::IDENTITY).build();
        let intersects = |gap| {
            let other = Pose::from_parts(
                Vector::new(0.007, 0., gap),
                Rotation::from_rotation_x(std::f64::consts::PI),
            );
            query::intersection_test(&Pose::IDENTITY, head.shape(), &other, head.shape())
                .unwrap()
                .intersecting
        };
        assert!(!intersects(0.003));
        assert!(intersects(0.0005));
    }
}
