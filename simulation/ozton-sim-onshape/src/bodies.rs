//! Pure explicit rigid-body clustering from Onshape `FASTENED` mates, `mateGroup`s, `isRigid`
//! sub-assemblies, and `Mirror` parametric-instance bindings.
//!
//! Zero auto-assumed mates, zero wheel splitting, and zero origin shifting: every rigid body
//! pose is preserved strictly relative to the Onshape assembly origin `(0, 0, 0)`, while a
//! separate default `DrivetrainOrigin` is computed from the wheel contact geometry.

use std::collections::BTreeMap;

use ozton_sim_core::{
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

fn part_min_z(p: &Part, meshes: &[TriangleMesh]) -> f64 {
    let local = p
        .mesh
        .and_then(|idx| meshes[idx].aabb())
        .unwrap_or_else(|| Bounds {
            min: sub(p.center, scale(p.size, 0.5)),
            max: add(p.center, scale(p.size, 0.5)),
        });
    local
        .corners()
        .map(|c| point(p.pose, c)[2])
        .fold(f64::INFINITY, f64::min)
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
        material: p.stock.and_then(|part| part.surface),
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

fn structural_colliders(p: &Part, local: Matrix, meshes: &[TriangleMesh]) -> Vec<ColliderSpec> {
    let max_dim = p.size.into_iter().fold(0.0_f64, f64::max);
    // Skip passive fasteners/hardware from narrowphase shapes (they still contribute full real
    // steel/aluminum/nylon mass and inertia to the rigid body).
    let lower = p.raw_name.to_ascii_lowercase();
    let is_fastener = [
        "screw", "nut", "washer", "bearing", "insert", "adapter", "collar", "retainer",
    ]
    .iter()
    .any(|k| lower.contains(k));
    let round_stock = lower.contains("spacer") || lower.contains("standoff");
    if is_fastener || (!round_stock && matches!(p.component, Component::Unknown) && max_dim < 0.03)
    {
        return Vec::new();
    }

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

    if round_stock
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
        let axis = (0..3).max_by_key(|&i| planes(i)).unwrap();
        let mut direction = [0.; 3];
        direction[axis] = 1.;
        let dims = bounds.size();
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

    // For custom/non-boxy Onshape parts (curved gussets, cutouts, brackets, scoops), fit a tight
    // convex hull or precomputed VHACD convex decomposition once at import time. Boxy VEX parts
    // (C-channels, motors, Brain, Battery, sensors) use exact fast OBBs.
    if matches!(p.component, Component::Unknown)
        && let Some(mesh_idx) = p.mesh
    {
        let mesh = &meshes[mesh_idx];
        if let (Some((_, half)), Some((vol, _))) = (mesh.obb(), mesh.volume_and_centroid()) {
            let obb_vol = 8.0 * half[0] * half[1] * half[2];
            if let Some(shapes) =
                fit_custom_mesh_colliders(&mesh.vertices, &mesh.triangles, obb_vol, vol)
            {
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
        composite_wheels::identify(scene, meshes, &groups, cad_to_z_up);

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

    let floor_clearance_z = wheel_contact_z_onshape_m + cad::FLOOR_CLEARANCE_M;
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
                    assembly_occurrence: wheel_assemblies.get(&i).cloned().unwrap_or_default(),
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
            } else if index == 0 {
                // Only emit chassis structural colliders that clear the wheel contact plane.
                if part_min_z(p, meshes) >= floor_clearance_z {
                    colliders.extend(structural_colliders(p, local, meshes));
                }
            } else if !matches!(p.component, Component::Gear(..) | Component::Shaft) {
                // Structural parts on rotating shafts and wheel-carrying arms receive
                // full box/convex/VHACD colliders too while interior gear trains remain snag-free.
                colliders.extend(structural_colliders(p, local, meshes));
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
            mass_kg: m.kg.max(0.005),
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
