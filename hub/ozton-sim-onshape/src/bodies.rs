//! Rigid-body clustering from Onshape `FASTENED` mates & sub-assemblies,
//! automatic splitting of rotary wheels/rollers into independent revolute bodies,
//! component-level anisotropic wheel surface tagging, and mass/inertia aggregation.

use std::collections::{BTreeMap, BTreeSet};

use ozton_sim_core::{
    BodySpec, ColliderShape, ColliderSpec, ColliderSurface, FootprintSpec, JointKind, JointSpec,
    SimRobotSpec, WheelSurfaceKind,
};

use crate::{
    assembly::*,
    geometry::{Bounds, TriangleMesh},
    mass::Mass,
    math::*,
    traversal::{Part, Scene},
    vex_catalog::{Component, Wheel as VexWheel},
};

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

/// Information about a wheel/roller that was fastened in CAD and split into an independent
/// revolute rigid body so Rapier solves its rotation and contacts naturally.
pub(crate) struct SplitWheelBody {
    pub part_index: usize,
    pub parent_body: usize,
    pub wheel_body: usize,
}

fn clusters(
    scene: &mut Scene,
    masses: &[Mass],
) -> (Vec<Vec<usize>>, Vec<(usize, usize)>) {
    // Identify wheel/roller parts (or rigid sub-assemblies containing a wheel/roller)
    // so they are never fused rigidly into the chassis when mated with `FASTENED` in CAD.
    let mut wheel_sub_roots: BTreeMap<usize, usize> = BTreeMap::new(); // part_idx -> wheel_part_idx
    for range in &scene.rigid {
        if let Some(wheel_idx) = range
            .clone()
            .find(|&i| scene.parts[i].component.is_rotary_wheel())
        {
            for i in range.clone() {
                wheel_sub_roots.insert(i, wheel_idx);
            }
        }
    }
    for (i, p) in scene.parts.iter().enumerate() {
        if p.component.is_rotary_wheel() {
            wheel_sub_roots.entry(i).or_insert(i);
        }
    }

    let mut sets = UnionFind((0..scene.parts.len()).collect());
    for group in &scene.rigid {
        sets.union(group.clone());
    }

    // Collect fastened/group feature participant sets first so we can distinguish structural
    // bodies from tiny wheel-mounted hardware (shaft collars, inserts, spacers) that are only
    // fastened to a wheel and should spin with it rather than detaching as floating debris.
    let mut fastened_groups: Vec<Vec<usize>> = Vec::new();
    for f in &scene.features {
        if !matches!(
            f.kind().as_str(),
            "FASTENED" | "GROUP" | "MATEGROUP" | "MATE_GROUP"
        ) {
            continue;
        }
        let data = &f.data.feature_data;
        let mut ids = vec![];
        for path in data
            .mated_entities
            .iter()
            .map(|e| e.mated_occurrence.as_slice())
            .chain(data.mate_group_occurrences.iter().map(GroupOccurrence::path))
        {
            let key = [f.scope.as_slice(), path].concat();
            if let Some(range) = scene.paths.get(&key) {
                if f.kind() == "FASTENED" {
                    ids.extend(range.clone().next());
                } else {
                    ids.extend(range.clone());
                }
            } else {
                scene
                    .warnings
                    .push(format!("{} refers to missing {}", f.id(), key.join("/")));
            }
        }
        if ids.len() >= 2 {
            fastened_groups.push(ids);
        }
    }

    // Pass 1: union all non-wheel fastened pairs so we know which non-wheel parts belong to
    // real structural bodies vs standalone collars/inserts only fastened to a wheel.
    let mut non_wheel_sets = UnionFind((0..scene.parts.len()).collect());
    for group in &scene.rigid {
        let nw: Vec<usize> = group
            .clone()
            .filter(|i| !wheel_sub_roots.contains_key(i))
            .collect();
        non_wheel_sets.union(nw);
    }
    for ids in &fastened_groups {
        let nw: Vec<usize> = ids
            .iter()
            .copied()
            .filter(|i| !wheel_sub_roots.contains_key(i))
            .collect();
        if nw.len() >= 2 {
            non_wheel_sets.union(nw);
        }
    }
    let mut non_wheel_members: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for i in 0..scene.parts.len() {
        if !wheel_sub_roots.contains_key(&i) {
            non_wheel_members
                .entry(non_wheel_sets.find(i))
                .or_default()
                .push(i);
        }
    }
    let mut is_wheel_hardware = |part_idx: usize| -> bool {
        let root = non_wheel_sets.find(part_idx);
        let Some(members) = non_wheel_members.get(&root) else {
            return false;
        };
        members.len() <= 3
            && members.iter().all(|&m| {
                matches!(
                    scene.parts[m].component,
                    Component::Unknown | Component::Shaft
                )
            })
    };

    // Pass 2: union structural groups and absorb wheel-only hardware into their wheel while
    // keeping wheels kinematically separated from the structural chassis.
    let mut wheel_parent_part: BTreeMap<usize, usize> = BTreeMap::new();
    for ids in &fastened_groups {
        let wheel_owners: BTreeSet<usize> = ids
            .iter()
            .filter_map(|i| wheel_sub_roots.get(i).copied())
            .collect();
        let non_wheel: Vec<usize> = ids
            .iter()
            .copied()
            .filter(|i| !wheel_sub_roots.contains_key(i))
            .collect();

        if !wheel_owners.is_empty() && !non_wheel.is_empty() {
            if wheel_owners.len() == 1 && non_wheel.iter().all(|&p| is_wheel_hardware(p)) {
                sets.union(ids.iter().copied());
            } else {
                let structural: Vec<usize> = non_wheel
                    .iter()
                    .copied()
                    .filter(|&p| !is_wheel_hardware(p))
                    .collect();
                if let Some(&parent_p) = structural.first().or(non_wheel.first()) {
                    for w in wheel_owners {
                        wheel_parent_part.entry(w).or_insert(parent_p);
                    }
                }
                sets.union(non_wheel);
            }
        } else if wheel_owners.len() <= 1 {
            sets.union(ids.iter().copied());
        }
    }

    let mut groups = BTreeMap::<usize, Vec<_>>::new();
    for i in 0..scene.parts.len() {
        groups.entry(sets.find(i)).or_default().push(i);
    }
    let mut groups: Vec<_> = groups.into_values().collect();
    let score = |g: &Vec<usize>| {
        let has_wheel = g.iter().any(|i| scene.parts[*i].component.is_rotary_wheel());
        let fixed = g.iter().any(|i| scene.parts[*i].fixed);
        let mut structural = 0.0;
        let mut total = 0.0;
        for &i in g {
            total += masses[i].kg;
            match scene.parts[i].component {
                Component::Channel | Component::Unknown | Component::Brain | Component::Battery => {
                    structural += masses[i].kg;
                }
                _ => {}
            }
        }
        (!has_wheel, fixed, structural, total)
    };
    let chassis = groups
        .iter()
        .enumerate()
        .max_by(|(_, a), (_, b)| {
            score(a)
                .partial_cmp(&score(b))
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .unwrap()
        .0;
    groups.swap(0, chassis);

    let split_pairs: Vec<(usize, usize)> = wheel_parent_part.into_iter().collect();
    (groups, split_pairs)
}

fn bounds(parts: &[Part], meshes: &[TriangleMesh], ids: impl Iterator<Item = usize>) -> Bounds {
    Bounds::from_points(ids.flat_map(|i| {
        let p = &parts[i];
        let local = p
            .mesh
            .and_then(|i| meshes[i].aabb())
            .unwrap_or_else(|| Bounds {
                min: sub(p.center, scale(p.size, 0.5)),
                max: add(p.center, scale(p.size, 0.5)),
            });
        local.corners().map(move |c| point(p.pose, c))
    }))
    .unwrap()
}

fn orient(parts: &mut [Part], meshes: &[TriangleMesh], chassis: &[usize], up: &str) -> Matrix {
    let wheel_centers = |p: &Part| match p.component {
        Component::Wheel(_, r) => Some((p.position(), r)),
        _ => None,
    };
    let wheels: Vec<_> = parts.iter().filter_map(wheel_centers).collect();
    let extent = Bounds::from_points(wheels.iter().map(|w| w.0)).map_or([0.0; 3], Bounds::size);
    let y_up = up.eq_ignore_ascii_case("y")
        || (up.is_empty() && wheels.len() >= 3 && extent[1] < 0.01 && extent[0].min(extent[2]) > 0.05);
    let rotation = if y_up {
        frame(X, Z, scale(Y, -1.0), [0.0; 3])
    } else if up.eq_ignore_ascii_case("x") {
        frame(Z, Y, scale(X, -1.0), [0.0; 3])
    } else {
        ID
    };
    for p in &mut *parts {
        p.pose = mul(rotation, p.pose);
    }
    let b = bounds(parts, meshes, chassis.iter().copied());
    let mut origin = b.center();
    origin[2] = b.min[2];
    if let Some(w) = Bounds::from_points(
        parts
            .iter()
            .filter_map(wheel_centers)
            .map(|(mut c, r)| {
                c[2] -= r;
                c
            }),
    ) {
        for (i, x) in origin[..2].iter_mut().enumerate() {
            if w.size()[i] > 0.01 {
                *x = w.center()[i];
            }
        }
        origin[2] = w.min[2];
    }
    let shift = translate(scale(origin, -1.0));
    for p in parts {
        p.pose = mul(shift, p.pose);
    }
    mul(shift, rotation)
}

fn collider(
    p: &Part,
    local: Matrix,
    body_pose: Matrix,
    meshes: &[TriangleMesh],
    has_wheels: bool,
) -> ColliderSpec {
    let mut pose = mul(local, translate(p.center));
    let spin_axis_local = unit(rot(local, p.axis));
    let (shape, surface, friction) = match p.component {
        Component::Wheel(wkind, r) => {
            let z = spin_axis_local;
            let x = unit(cross(if z[2].abs() < 0.9 { Z } else { Y }, z));
            pose = mul(
                translate(pos(pose)),
                frame(x, cross(z, x), z, [0.0; 3]),
            );
            let width = p
                .size
                .into_iter()
                .fold(f64::INFINITY, f64::min)
                .clamp(0.014, 0.05);
            let surface_kind = match wkind {
                VexWheel::Traction => WheelSurfaceKind::Traction,
                VexWheel::Mecanum => {
                    let pos_w = p.position();
                    let sign = if (pos_w[0] < 0.0) ^ (pos_w[1] >= 0.0) {
                        1.0
                    } else {
                        -1.0
                    };
                    WheelSurfaceKind::Mecanum {
                        roller_angle_rad: sign * core::f64::consts::FRAC_PI_4,
                    }
                }
                VexWheel::Omni => WheelSurfaceKind::Omni,
            };
            (
                ColliderShape::Cylinder {
                    half_height_m: width * 0.5,
                    radius_m: r,
                },
                ColliderSurface::AnisotropicWheel {
                    kind: surface_kind,
                    spin_axis_local,
                    radius_m: r,
                    mu_long: None,
                    mu_lat: None,
                },
                0.0,
            )
        }
        Component::Roller(r) => {
            let z = spin_axis_local;
            let x = unit(cross(if z[2].abs() < 0.9 { Z } else { Y }, z));
            pose = mul(
                translate(pos(pose)),
                frame(x, cross(z, x), z, [0.0; 3]),
            );
            let width = p
                .size
                .into_iter()
                .fold(f64::INFINITY, f64::min)
                .clamp(0.015, 0.16);
            (
                ColliderShape::Cylinder {
                    half_height_m: width * 0.5,
                    radius_m: r,
                },
                ColliderSurface::AnisotropicWheel {
                    kind: WheelSurfaceKind::Traction,
                    spin_axis_local,
                    radius_m: r,
                    mu_long: Some(1.35),
                    mu_lat: Some(0.95),
                },
                0.0,
            )
        }
        Component::Unknown if p.mesh.is_some() => {
            pose = local;
            (
                meshes[p.mesh.unwrap()].convex_points(),
                ColliderSurface::Standard,
                0.35,
            )
        }
        _ => {
            let half_extents_m = if let Some((obb, size)) = p.mesh.and_then(|m| meshes[m].obb()) {
                pose = mul(local, obb);
                size.map(|v| v.max(0.0005))
            } else {
                let h = scale(p.size, 0.5);
                if has_wheels {
                    // Unmeshed fallback boxes estimate part dimensions around CAD origins that
                    // may sit on an end face (e.g. a C-channel end); prevent guessed boxes from
                    // protruding below the wheel contact plane and lifting the wheels off the floor.
                    let world_pose = mul(body_pose, pose);
                    let mut min_z = f64::INFINITY;
                    for sx in [-1.0, 1.0] {
                        for sy in [-1.0, 1.0] {
                            for sz in [-1.0, 1.0] {
                                let c = point(world_pose, [sx * h[0], sy * h[1], sz * h[2]]);
                                min_z = min_z.min(c[2]);
                            }
                        }
                    }
                    const FLOOR_CLEARANCE_M: f64 = 0.008;
                    if min_z < FLOOR_CLEARANCE_M {
                        let lift_local = rot(inverse(body_pose), [0.0, 0.0, FLOOR_CLEARANCE_M - min_z]);
                        pose = mul(translate(lift_local), pose);
                    }
                }
                h
            };
            (
                ColliderShape::Box { half_extents_m },
                ColliderSurface::Standard,
                0.35,
            )
        }
    };
    ColliderSpec {
        local_pos_m: pos(pose),
        local_quat_xyzw: quat(pose),
        shape,
        friction,
        restitution: 0.12,
        is_sensor: false,
        surface,
    }
}

pub(crate) fn build(
    scene: &mut Scene,
    doc: &OnshapeAssembly,
    meshes: &[TriangleMesh],
    spec: &mut SimRobotSpec,
) -> (Matrix, Vec<Matrix>, Vec<SplitWheelBody>) {
    let mut masses: Vec<_> = scene.parts.iter().map(|p| Mass::part(p, meshes)).collect();
    let (groups, split_pairs) = clusters(scene, &masses);
    let rebase = orient(&mut scene.parts, meshes, &groups[0], &doc.up_axis);

    let b = bounds(&scene.parts, meshes, 0..scene.parts.len());
    spec.footprint = FootprintSpec {
        left_m: (-b.min[0]).max(0.05),
        right_m: b.max[0].max(0.05),
        front_m: b.max[1].max(0.05),
        rear_m: (-b.min[1]).max(0.05),
        height_m: b.max[2].max(0.10),
        tracking_origin_m: [0.0; 3],
    };

    let total = &doc.mass_properties.total;
    let mut sum = Mass::combine(
        &masses
            .iter()
            .zip(&scene.parts)
            .map(|(m, p)| m.transform(p.pose))
            .collect::<Vec<_>>(),
    );
    if let Some(kg) = total.mass.first().filter(|m| **m > 0.0) {
        let factor = *kg / sum.kg;
        for m in &mut masses {
            m.kg *= factor;
            m.tensor = m.tensor.map(|x| x * factor);
        }
        sum.tensor = sum.tensor.map(|x| x * factor);
        sum.kg = *kg;
    }
    let supplied = Mass::read(total, sum.kg, [0.0; 3], b.size()).transform(rebase);
    if total.centroid.len() >= 3 {
        sum.com = supplied.com;
    }
    if total.inertia.len() >= 3 || total.principal_inertia.len() >= 3 {
        sum.tensor = supplied.tensor;
    }
    spec.physics.mass_kg = sum.kg;
    spec.physics.com_offset_m = sum.com;
    spec.physics.inertia_diag_kg_m2 = sum.diag();

    let has_wheels = scene
        .parts
        .iter()
        .any(|p| matches!(p.component, Component::Wheel(..)));
    let mut frames = vec![];
    for (index, group) in groups.iter().enumerate() {
        let primary_wheel = group
            .iter()
            .copied()
            .find(|&i| scene.parts[i].component.is_rotary_wheel());
        let base_idx = primary_wheel.unwrap_or(group[0]);
        let base = &scene.parts[base_idx];

        // For wheel bodies, center the body frame at the wheel axle center with identity rotation
        // so revolute joints & anisotropic wheel axes are clean and drift-free!
        let pose = if index == 0 {
            ID
        } else if primary_wheel.is_some() {
            translate(base.position())
        } else {
            base.pose
        };

        let id = if index == 0 {
            "chassis".into()
        } else {
            format!("body_{}", base.path.join("_"))
        };
        let name = base.name.clone();
        frames.push(pose);

        let mut colliders = vec![];
        let mut items = vec![];
        let mut mesh_node = None;
        for &i in group {
            let p = &mut scene.parts[i];
            p.body = index;
            let local = mul(inverse(pose), p.pose);
            items.push(masses[i].transform(local));
            // For wheel bodies, emit the primary wheel collider (skip tiny fastened insert boxes).
            if primary_wheel.is_none() || i == base_idx {
                colliders.push(collider(p, local, pose, meshes, has_wheels));
            }
            if mesh_node.is_none() {
                mesh_node = p.mesh.map(|m| meshes[m].name.clone());
            }
        }

        let m = if groups.len() == 1 {
            sum
        } else {
            Mass::combine(&items)
        };
        let inertia = if primary_wheel.is_some() {
            let d = m.diag();
            [d[0].max(0.0006), d[1].max(0.0006), d[2].max(0.0006)]
        } else {
            m.diag()
        };
        let com = if primary_wheel.is_some() {
            [0.0; 3]
        } else {
            m.com
        };
        spec.bodies.push(BodySpec {
            id,
            name,
            is_chassis: index == 0,
            mass_kg: m.kg.max(0.05),
            com_local_m: com,
            inertia_diag_kg_m2: inertia,
            initial_pos_local_m: pos(pose),
            initial_quat_xyzw: quat(pose),
            colliders,
            mesh_node,
        });
    }

    // Create Revolute joints for every wheel/roller body that was fastened in CAD.
    let mut split_wheels = Vec::new();
    let mut seen_wheel_bodies = BTreeSet::new();
    for (wheel_part, parent_part) in split_pairs {
        let wb = scene.parts[wheel_part].body;
        let pb = scene.parts[parent_part].body;
        if wb == pb || !seen_wheel_bodies.insert(wb) {
            continue;
        }
        split_wheels.push(SplitWheelBody {
            part_index: wheel_part,
            parent_body: pb,
            wheel_body: wb,
        });
    }

    // Also ensure any unmated wheel/roller body still gets an axle joint to the chassis.
    for (pi, p) in scene.parts.iter().enumerate() {
        if p.component.is_rotary_wheel() && p.body != 0 && seen_wheel_bodies.insert(p.body) {
            // Check if an explicit REVOLUTE/CYLINDRICAL mate already connects this body.
            let has_explicit_mate = scene.features.iter().any(|f| {
                matches!(f.kind().as_str(), "REVOLUTE" | "CYLINDRICAL")
                    && f.data.feature_data.mated_entities.iter().any(|e| {
                        let key = [f.scope.as_slice(), e.mated_occurrence.as_slice()].concat();
                        scene
                            .paths
                            .get(&key)
                            .and_then(|r| r.clone().next())
                            .is_some_and(|idx| scene.parts[idx].body == p.body)
                    })
            });
            if !has_explicit_mate {
                split_wheels.push(SplitWheelBody {
                    part_index: pi,
                    parent_body: 0,
                    wheel_body: p.body,
                });
            }
        }
    }

    for sw in &split_wheels {
        let wp = &scene.parts[sw.part_index];
        let parent_pose = frames[sw.parent_body];
        let wheel_pos_w = wp.position();
        let anchor_parent = point(inverse(parent_pose), wheel_pos_w);
        let mut axis_w = wp.direction();
        // Canonicalize horizontal wheel spin axis so positive rotation rolls forward (+Y when axle is along X).
        if axis_w[0].abs() > 0.7 && axis_w[0] > 0.0 {
            axis_w = scale(axis_w, -1.0);
        }
        let axis_parent = unit(rot(inverse(parent_pose), axis_w));
        let wbody = &mut spec.bodies[sw.wheel_body];
        for c in &mut wbody.colliders {
            if let ColliderSurface::AnisotropicWheel {
                spin_axis_local, ..
            } = &mut c.surface
            {
                *spin_axis_local = axis_w;
            }
        }
        let wbody_id = wbody.id.clone();
        let wbody_name = wbody.name.clone();
        spec.joints.push(JointSpec {
            id: format!("axle_{wbody_id}"),
            name: format!("{wbody_name} Axle"),
            parent_body: spec.bodies[sw.parent_body].id.clone(),
            child_body: wbody_id,
            kind: JointKind::Revolute {
                axis: axis_parent,
                limits_rad: None,
            },
            parent_anchor_m: anchor_parent,
            child_anchor_m: [0.0; 3],
            damping: 0.0008,
            stiffness: 0.0,
            home_position: 0.0,
        });
    }

    (rebase, frames, split_wheels)
}
