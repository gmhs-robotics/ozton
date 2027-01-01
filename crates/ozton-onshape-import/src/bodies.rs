//! Pure explicit rigid-body clustering from Onshape `FASTENED` mates, `mateGroup`s, `isRigid`
//! sub-assemblies, and `Mirror` parametric-instance bindings.
//!
//! Zero auto-assumed mates, zero wheel splitting, and zero origin shifting: every rigid body
//! pose is preserved strictly relative to the Onshape assembly origin `(0, 0, 0)`, while a
//! separate default `DrivetrainOrigin` is computed from the wheel contact geometry.

use std::collections::BTreeMap;

use ozton_robot_model::{
    CadBodySpec, CadWheelSpec, ColliderShape, ColliderSpec, ColliderSurface, ContactMaterial,
    DrivetrainOrigin, MassBreakdown, MaterialKind, WheelSurfaceKind, engineering::cad,
    fit_custom_mesh_colliders, quat_from_z_to,
};

use crate::{
    assembly::{GroupOccurrence, OnshapeAssembly},
    geometry::{Bounds, TriangleMesh},
    mass::{Mass, MassCategory},
    math::*,
    traversal::{Part, Scene},
    vex_catalog::Component,
};

mod composite_wheels;

struct UnionFind(Vec<usize>);
impl UnionFind {
    fn find(&mut self, mut i: usize) -> usize {
        while self.0[i] != i {
            self.0[i] = self.0[self.0[i]];
            i = self.0[i];
        }
        i
    }

    fn union(&mut self, ids: impl IntoIterator<Item = usize>) {
        let mut iter = ids.into_iter();
        if let Some(first) = iter.next() {
            let mut root = self.find(first);
            for i in iter {
                let other = self.find(i);
                self.0[root.max(other)] = root.min(other);
                root = root.min(other);
            }
        }
    }
}

pub(crate) struct BuiltBodies {
    pub cad_to_z_up: Matrix,
    pub body_frames: Vec<Matrix>,
    pub bodies: Vec<CadBodySpec>,
    pub wheels: Vec<CadWheelSpec>,
    pub total_mass_kg: f64,
    pub mass_breakdown: MassBreakdown,
    pub com_onshape_m: V,
    pub inertia_diag_kg_m2: V,
    pub bounds_min_onshape_m: V,
    pub bounds_max_onshape_m: V,
    pub wheel_contact_z_onshape_m: f64,
    pub default_drivetrain_origin: DrivetrainOrigin,
}

fn cluster_explicit(scene: &mut Scene<'_>, masses: &[Mass]) -> Vec<Vec<usize>> {
    let mut sets = UnionFind((0..scene.parts.len()).collect());

    for range in &scene.rigid {
        sets.union(range.clone());
    }

    let mut fastened_external: Vec<Vec<Vec<String>>> = Vec::new();
    for f in &scene.features {
        let kind = f.kind();
        if !matches!(
            kind.as_str(),
            "FASTENED" | "GROUP" | "MATEGROUP" | "MATE_GROUP"
        ) {
            continue;
        }
        let data = &f.data.feature_data;
        let mut ids = Vec::new();
        let mut entity_paths = Vec::new();
        for path in data
            .mated_entities
            .iter()
            .map(|e| e.mated_occurrence.as_slice())
            .chain(
                data.mate_group_occurrences
                    .iter()
                    .map(GroupOccurrence::path),
            )
        {
            // An empty occurrence path in a root FASTENED mate refers to the assembly origin.
            if path.is_empty() {
                continue;
            }
            let key = [f.scope.as_slice(), path].concat();
            if let Some(range) = scene.paths.get(&key) {
                if kind == "FASTENED" {
                    ids.extend(range.clone().next());
                    entity_paths.push(key);
                } else {
                    ids.extend(range.clone());
                }
            } else if kind != "FASTENED"
                && let Some(members) = scene.patterns.get(&key)
            {
                ids.extend(members);
            } else if !is_suppressed_path(&scene.suppressed_paths, &key) {
                scene.warnings.push(format!(
                    "{} '{}' refers to missing occurrence {}",
                    kind,
                    f.data.feature_data.name,
                    key.join("/")
                ));
            }
        }
        if ids.len() >= 2 {
            sets.union(ids);
            if kind == "FASTENED" {
                fastened_external.push(entity_paths);
            }
        }
    }

    // Honor explicit Onshape Assembly Mirror features: any FASTENED mate attaching a part inside
    // `mirror.seed_prefix` to an external parent part also binds the mirrored counterpart part.
    for mirror in &scene.mirrors {
        for paths in &fastened_external {
            let in_seed: Vec<&Vec<String>> = paths
                .iter()
                .filter(|p| p.starts_with(&mirror.seed_prefix))
                .collect();
            let outside: Vec<&Vec<String>> = paths
                .iter()
                .filter(|p| !p.starts_with(&mirror.seed_prefix))
                .collect();
            if in_seed.is_empty() || outside.is_empty() {
                continue;
            }
            let mut ids = Vec::new();
            for p in outside {
                if let Some(r) = scene.paths.get(p) {
                    ids.extend(r.clone().next());
                }
            }
            for p in in_seed {
                let mut mir_path = mirror.mirror_prefix.clone();
                mir_path.extend_from_slice(&p[mirror.seed_prefix.len()..]);
                if let Some(r) = scene.paths.get(&mir_path) {
                    ids.extend(r.clone().next());
                }
            }
            if ids.len() >= 2 {
                sets.union(ids);
            }
        }
    }

    let mut groups = BTreeMap::<usize, Vec<usize>>::new();
    for i in 0..scene.parts.len() {
        groups.entry(sets.find(i)).or_default().push(i);
    }
    let mut groups: Vec<_> = groups.into_values().collect();
    let score = |g: &Vec<usize>| {
        let has_wheel = g
            .iter()
            .any(|&i| matches!(scene.parts[i].component, Component::Wheel(..)));
        let fixed = g.iter().any(|&i| scene.parts[i].fixed);
        let mut structural = 0.0;
        let mut total = 0.0;
        for &i in g {
            total += masses[i].kg;
            if matches!(
                scene.parts[i].component,
                Component::Channel | Component::Unknown | Component::Brain | Component::Battery
            ) {
                structural += masses[i].kg;
            }
        }
        (
            !has_wheel,
            fixed,
            g.len(),
            structural.to_bits(),
            total.to_bits(),
        )
    };
    let chassis = groups
        .iter()
        .enumerate()
        .max_by_key(|(_, g)| score(g))
        .map_or(0, |(idx, _)| idx);
    groups.swap(0, chassis);
    groups
}

fn parts_bounds(
    parts: &[Part],
    meshes: &[TriangleMesh],
    ids: impl Iterator<Item = usize>,
) -> Bounds {
    Bounds::from_points(ids.flat_map(|i| {
        let p = &parts[i];
        let local = p
            .mesh
            .and_then(|idx| meshes[idx].aabb())
            .unwrap_or_else(|| Bounds {
                min: sub(p.center, scale(p.size, 0.5)),
                max: add(p.center, scale(p.size, 0.5)),
            });
        local.corners().map(move |c| point(p.pose, c))
    }))
    .unwrap_or(Bounds {
        min: [-0.1, -0.1, 0.0],
        max: [0.1, 0.1, 0.1],
    })
}

fn wheel_collider(p: &Part, local: Matrix, kind: WheelSurfaceKind, radius_m: f64) -> ColliderSpec {
    let center_local = point(local, p.center);
    let spin_axis_local = unit(rot(local, p.axis));
    let width_m = p.size.into_iter().fold(f64::INFINITY, f64::min);
    ColliderSpec {
        local_pos_m: center_local,
        local_quat_xyzw: quat_from_z_to(spin_axis_local),
        shape: ColliderShape::Cylinder {
            half_height_m: width_m * 0.5,
            radius_m,
        },
        // Flex wheels share the traction axle model, but their tread is
        // silicone. Preserve it when an offset axle becomes a rigid contact.
        material: p.stock.and_then(|part| part.surface).or_else(|| {
            p.is_flex
                .then_some(ozton_robot_model::engineering::surfaces::FLEX)
        }),
        restitution: cad::WHEEL_RESTITUTION,
        is_sensor: false,
        surface: ColliderSurface::AnisotropicWheel {
            kind,
            spin_axis_local,
            radius_m,
        },
        occurrence: p.path.clone(),
        optically_clear: false,
    }
}

mod channel {
    //! Preserve the open side of a formed channel. Pair the outer and inner
    //! sheet faces by projected triangle area, ignoring perforations and bends.
    use super::*;

    pub(super) fn walls(mesh: &TriangleMesh) -> Option<Vec<(Matrix, V)>> {
        let (frame, half) = mesh.obb()?;
        let inv = inverse(frame);
        let vertices: Vec<_> = mesh.vertices.iter().map(|&p| point(inv, p)).collect();
        let length = (0..3).max_by(|&i, &j| half[i].total_cmp(&half[j]))?;
        let mut planes: [BTreeMap<i64, f64>; 3] = Default::default();
        // Group coplanar facets at the precision of the GLB export.
        const MICRON: f64 = 1e-6;
        for tri in &mesh.triangles {
            let [a, b, c] = tri.map(|i| vertices[i as usize]);
            let n = cross(sub(b, a), sub(c, a));
            for axis in 0..3 {
                if axis != length
                    && (a[axis] - b[axis]).abs() < MICRON
                    && (a[axis] - c[axis]).abs() < MICRON
                {
                    *planes[axis]
                        .entry((a[axis] / MICRON).round() as i64)
                        .or_default() += n[axis].abs();
                }
            }
        }
        let mut sections = Vec::new();
        for (axis, faces) in planes.iter().enumerate() {
            for sign in [-1., 1.] {
                let mut ranked: Vec<_> = faces
                    .iter()
                    .filter(|(k, _)| **k as f64 * sign > 0.)
                    .collect();
                ranked.sort_by(|a, b| b.1.total_cmp(a.1));
                let [a, b, ..] = ranked.as_slice() else {
                    continue;
                };
                let inner = (*a.0).abs().min((*b.0).abs()) as f64 * MICRON;
                let outer = (*a.0).abs().max((*b.0).abs()) as f64 * MICRON;
                if (outer - half[axis]).abs() <= MICRON && outer > inner {
                    sections.push((axis, sign, outer - inner, b.1));
                }
            }
        }
        sections.sort_by(|a, b| b.3.total_cmp(a.3));
        let [a, b, c, ..] = sections.as_slice() else {
            return None;
        };
        let web = a.0 ^ b.0 ^ c.0;
        let &(_, side, gauge, _) = sections[..3].iter().find(|s| s.0 == web)?;
        let mut walls = Vec::new();
        for &(axis, sign, thickness, _) in &sections[..3] {
            let mut center = [0.; 3];
            let mut size = half;
            size[axis] = thickness / 2.;
            center[axis] = sign * (half[axis] - size[axis]);
            if axis != web {
                size[web] -= gauge / 2.;
                center[web] = -side * gauge / 2.;
            }
            walls.push((mul(frame, translate(center)), size));
        }
        Some(walls)
    }
}
mod colliders;
use colliders::structural_colliders;

pub(crate) fn build(
    scene: &mut Scene<'_>,
    doc: &OnshapeAssembly,
    meshes: &[TriangleMesh],
) -> BuiltBodies {
    let cad_to_z_up = if doc.up_axis.eq_ignore_ascii_case("y") {
        frame(X, Z, scale(Y, -1.0), [0.0; 3])
    } else if doc.up_axis.eq_ignore_ascii_case("x") {
        frame(Z, Y, scale(X, -1.0), [0.0; 3])
    } else {
        ID
    };
    if cad_to_z_up != ID {
        for p in &mut scene.parts {
            p.pose = mul(cad_to_z_up, p.pose);
        }
        for m in &mut scene.mirrors {
            m.normal = unit(rot(cad_to_z_up, m.normal));
        }
    }

    let mut masses = Vec::with_capacity(scene.parts.len());
    let mut breakdown = MassBreakdown::default();
    for p in &scene.parts {
        let (m, cat) = Mass::part(p, meshes);
        match cat {
            MassCategory::VexComponent => breakdown.vex_components_kg += m.kg,
            MassCategory::Aluminum => breakdown.aluminum_kg += m.kg,
            MassCategory::Steel => breakdown.steel_kg += m.kg,
            MassCategory::PlasticsAndGears => breakdown.plastics_and_gears_kg += m.kg,
            MassCategory::CustomOnshape => breakdown.custom_parts_kg += m.kg,
        }
        masses.push(m);
    }
    let groups = cluster_explicit(scene, &masses);
    let global_bounds = parts_bounds(&scene.parts, meshes, 0..scene.parts.len());

    let (wheel_children, wheel_assemblies) =
        composite_wheels::identify(scene, meshes, &masses, &groups, cad_to_z_up);

    // Compute exact wheel contact plane & default DrivetrainOrigin separately from Onshape (0,0,0).
    let wheel_infos: Vec<(V, f64)> = scene
        .parts
        .iter()
        .filter_map(|p| match p.component {
            Component::Wheel(_, r) => Some((p.position(), r)),
            _ => None,
        })
        .collect();
    let wheel_contact_z_onshape_m =
        if let Some(min_z) = wheel_infos.iter().map(|(c, r)| c[2] - r).reduce(f64::min) {
            min_z
        } else {
            global_bounds.min[2]
        };
    let default_drivetrain_origin = if !wheel_infos.is_empty() {
        let mut min_xy = [f64::INFINITY; 2];
        let mut max_xy = [f64::NEG_INFINITY; 2];
        for (c, radius) in &wheel_infos {
            // Exclude elevated rollers and mechanisms from the ground support polygon.
            if c[2] - radius > wheel_contact_z_onshape_m + 0.001 {
                continue;
            }
            min_xy[0] = min_xy[0].min(c[0]);
            max_xy[0] = max_xy[0].max(c[0]);
            min_xy[1] = min_xy[1].min(c[1]);
            max_xy[1] = max_xy[1].max(c[1]);
        }
        DrivetrainOrigin {
            position_in_onshape_m: [
                0.5 * (min_xy[0] + max_xy[0]),
                0.5 * (min_xy[1] + max_xy[1]),
                wheel_contact_z_onshape_m,
            ],
            yaw_in_onshape_rad: 0.0,
            manual_override: false,
        }
    } else {
        let c = global_bounds.center();
        DrivetrainOrigin {
            position_in_onshape_m: [c[0], c[1], global_bounds.min[2]],
            yaw_in_onshape_rad: 0.0,
            manual_override: false,
        }
    };

    // Combine exact real-material & VEX component mass properties while also preserving
    // Onshape's reported assembly mass properties (and missing-material count) transparently.
    let total = &doc.mass_properties.total;
    let sum = Mass::combine(
        &masses
            .iter()
            .zip(&scene.parts)
            .map(|(m, p)| m.transform(p.pose))
            .collect::<Vec<_>>(),
    );
    breakdown.calculated_total_kg = sum.kg;
    breakdown.onshape_reported_kg = total
        .mass
        .first()
        .copied()
        .filter(|&m| m.is_finite() && m > 0.0);
    breakdown.onshape_mass_missing_count = total.mass_missing_count;

    let mut shapes = colliders::ShapeCache::default();
    let mut body_frames = Vec::with_capacity(groups.len());
    let mut bodies = Vec::with_capacity(groups.len());
    let mut wheels = Vec::new();

    for (index, group) in groups.iter().enumerate() {
        let primary_wheel = group
            .iter()
            .copied()
            .find(|&i| matches!(scene.parts[i].component, Component::Wheel(..)));
        let primary_gear = group
            .iter()
            .copied()
            .find(|&i| matches!(scene.parts[i].component, Component::Gear(..)));
        let base_idx = primary_wheel.or(primary_gear).unwrap_or(group[0]);
        let base = &scene.parts[base_idx];

        // Chassis body frame sits at Onshape origin `(0, 0, 0)` (identity) in the robot model’s CAD constraints;
        // moving bodies sit at their primary wheel/gear center with identity orientation.
        let frame_pose = if index == 0 {
            ID
        } else {
            translate(base.position())
        };
        let id = if index == 0 {
            "chassis".to_owned()
        } else {
            format!("body_{}", stable_slug(&base.path.join("_")))
        };
        let name = if index == 0 {
            "Chassis".to_owned()
        } else {
            base.path_label.clone()
        };
        body_frames.push(frame_pose);

        let mut colliders = Vec::new();
        let mut items = Vec::new();
        let mut occurrences = Vec::with_capacity(group.len());

        for &i in group {
            let p = &mut scene.parts[i];
            p.body = index;
            occurrences.push(p.path.clone());
            let local = mul(inverse(frame_pose), p.pose);
            items.push(masses[i].transform(local));

            if wheel_children[i] {
                continue;
            }
            if let Component::Wheel(wkind, radius_m) = p.component {
                colliders.push(wheel_collider(p, local, wkind, radius_m));
                let width_m = p.size.into_iter().fold(f64::INFINITY, f64::min);
                wheels.push(CadWheelSpec {
                    assembly_occurrence: wheel_assemblies
                        .get(&i)
                        .map(|assembly| assembly.path.clone())
                        .unwrap_or_default(),
                    rollers: wheel_assemblies
                        .get(&i)
                        .and_then(|assembly| assembly.rollers),
                    flex_shore_a: p.flex_shore_a,
                    rubber_volume_m3: p
                        .mesh
                        .filter(|_| p.is_flex)
                        .and_then(|i| meshes[i].volume_and_centroid())
                        .map(|(v, _)| v)
                        .filter(|&v| v > 0.),
                    body_id: id.clone(),
                    name: p.path_label.clone(),
                    occurrence: p.path.clone(),
                    center_onshape_m: p.position(),
                    spin_axis_onshape: unit(rot(p.pose, p.axis)),
                    radius_m,
                    width_m,
                    default_kind: wkind,
                });
            } else {
                colliders.extend(structural_colliders(p, local, meshes, &mut shapes));
            }
        }

        let m = if groups.len() == 1 {
            sum
        } else {
            Mass::combine(&items)
        };
        let inertia = m.diag();
        let com = m.com;

        bodies.push(CadBodySpec {
            id,
            name,
            is_chassis: index == 0,
            mass_kg: ozton_robot_model::components::chassis::body_mass_kg(m.kg),
            com_local_m: com,
            inertia_diag_kg_m2: inertia,
            initial_pos_onshape_m: pos(frame_pose),
            initial_quat_onshape_xyzw: quat(frame_pose),
            colliders,
            occurrences,
        });
    }

    let total_mass_kg: f64 = bodies.iter().map(|b| b.mass_kg).sum();
    BuiltBodies {
        cad_to_z_up,
        body_frames,
        bodies,
        wheels,
        total_mass_kg,
        mass_breakdown: breakdown,
        com_onshape_m: sum.com,
        inertia_diag_kg_m2: sum.diag(),
        bounds_min_onshape_m: global_bounds.min,
        bounds_max_onshape_m: global_bounds.max,
        wheel_contact_z_onshape_m,
        default_drivetrain_origin,
    }
}

fn is_suppressed_path(suppressed: &std::collections::HashSet<Vec<String>>, key: &[String]) -> bool {
    (1..=key.len()).any(|len| suppressed.contains(&key[..len]))
}

pub(crate) fn stable_slug(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    let mut prev_us = false;
    for ch in raw.chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch);
            prev_us = false;
        } else if !prev_us {
            out.push('_');
            prev_us = true;
        }
    }
    let trimmed = out.trim_matches('_');
    if trimmed.is_empty() {
        "item".into()
    } else {
        trimmed.to_owned()
    }
}
