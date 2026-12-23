//! Pure explicit mechanical constraint extraction from Onshape CAD:
//! - Explicit `REVOLUTE` mates (including Householder-reflected axes for Onshape `Mirror` instances)
//! - Explicit `GEAR` mate relations (resolving full scoped `occurrence + featureId`)
//! - Explicit rotational DOF chains derived from the gear-relation graph
//! - ONLY auto-detection rule: a motor (or rotation sensor) directly mated to a part via an
//!   explicit `REVOLUTE` mate powers/reads that revolute mate (supporting a shaft mated to BOTH
//!   a motor AND a rotation sensor simultaneously).
//!
//! Pitch geometry validates reciprocal ratios, but never creates new gear relations.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use ozton_sim_core::{
    CadBatterySpec, CadBrainSpec, CadConstraints, CadGearMeta, CadGearRelation, CadMotorSpec,
    CadRevoluteJoint, CadSensorKind, CadSensorSpec, ColliderSurface, MotorGearset,
    RotationalDofChain, RotationalDofMember, engineering::cad, quat_from_z_to,
};

use crate::{
    ImportReport,
    assembly::MateEntity,
    bodies::{BuiltBodies, stable_slug},
    math::*,
    traversal::{Feature, MirrorBinding, Part, Scene},
    vex_catalog::Component,
};

mod mesh;
mod screen;
pub(crate) fn extract_constraints(
    scene: &mut Scene<'_>,
    mut built: BuiltBodies,
    robot_name: &str,
    meshes: &[crate::geometry::TriangleMesh],
) -> (CadConstraints, ImportReport) {
    // 1. Pre-index every raw revolute mate's Onshape-world `(anchor, axis)` so mirrored mates
    //    can derive exact reflected geometry from their seed mate.
    let mut raw_rev_world: BTreeMap<String, (V, V)> = BTreeMap::new();
    for f in &scene.features {
        if f.kind() != "REVOLUTE" {
            continue;
        }
        let ents = &f.data.feature_data.mated_entities;
        if ents.len() < 2 {
            continue;
        }
        if let Some((p0, p1)) = resolve_pair(scene, f, &ents[0], &ents[1]) {
            let (a, ax) = entity_world_anchor_axis(&ents[0], &scene.parts[p0], &scene.parts[p1]);
            raw_rev_world.insert(f.scoped_id(), (a, ax));
        }
    }

    // 2. Convert explicit Onshape REVOLUTE mates between distinct rigid bodies into CadRevoluteJoint.
    let mut joints = Vec::new();
    let mut mate_to_joint: BTreeMap<String, String> = BTreeMap::new();
    let mut joint_part_pairs: Vec<(String, usize, usize, usize)> = Vec::new(); // (jid, p0, p1, child_body)
    let mut joined_body_pairs: BTreeSet<(usize, usize)> = BTreeSet::new();

    for f in &scene.features {
        if f.kind() != "REVOLUTE" {
            continue;
        }
        let ents = &f.data.feature_data.mated_entities;
        if ents.len() < 2 {
            continue;
        }
        let Some((p0, p1)) = resolve_pair(scene, f, &ents[0], &ents[1]) else {
            continue;
        };
        let b0 = scene.parts[p0].body;
        let b1 = scene.parts[p1].body;
        if b0 == b1 {
            continue;
        }
        if !joined_body_pairs.insert((b0.min(b1), b0.max(b1))) {
            continue;
        }

        // Parent is chassis (0) whenever chassis participates; otherwise smaller body index.
        let (parent_b, child_b, e0_is_child) = if b0 == 0 {
            (0, b1, false)
        } else if b1 == 0 {
            (0, b0, true)
        } else if b0 < b1 {
            (b0, b1, false)
        } else {
            (b1, b0, true)
        };

        let scoped_id = f.scoped_id();
        let (anchor_w, mut axis_w) = mirrored_world_anchor_axis(f, &scene.mirrors, &raw_rev_world)
            .unwrap_or_else(|| {
                entity_world_anchor_axis(&ents[0], &scene.parts[p0], &scene.parts[p1])
            });
        // Ensure joint angle `theta` (child relative to parent around axis) always matches Onshape's
        // mate coordinate (`entity[0]` relative to `entity[1]` around Z).
        if !e0_is_child {
            axis_w = scale(axis_w, -1.0);
        }

        let parent_pose = built.body_frames[parent_b];
        let child_pose = built.body_frames[child_b];
        let parent_anchor_m = point(inverse(parent_pose), anchor_w);
        let child_anchor_m = point(inverse(child_pose), anchor_w);
        let axis_in_parent = unit(rot(inverse(parent_pose), axis_w));
        let axis_in_child = unit(rot(inverse(child_pose), axis_w));

        // Only a coaxial revolute is a wheel axle. A tread fastened to a
        // pivoting arm instead has rigid rubber contact at an offset.
        let coaxial = |center| norm(cross(sub(center, child_anchor_m), axis_in_child)) < 1e-4;
        for col in &mut built.bodies[child_b].colliders {
            if let ColliderSurface::AnisotropicWheel {
                spin_axis_local,
                kind,
                ..
            } = &mut col.surface
            {
                if !coaxial(col.local_pos_m) {
                    col.material = Some(kind.contact_material());
                    col.surface = ColliderSurface::Standard;
                    continue;
                }
                *spin_axis_local = axis_in_child;
                col.local_quat_xyzw = quat_from_z_to(axis_in_child);
            }
        }
        for w in &mut built.wheels {
            if w.body_id == built.bodies[child_b].id
                && coaxial(point(inverse(child_pose), w.center_onshape_m))
            {
                w.spin_axis_onshape = axis_w;
            }
        }

        let mate_name = if !f.data.feature_data.name.trim().is_empty() {
            f.data.feature_data.name.trim()
        } else if !f.data.name.trim().is_empty() {
            f.data.name.trim()
        } else {
            "Revolute"
        };
        let display_name = if f.scope_labels.is_empty() {
            mate_name.to_owned()
        } else {
            format!("{} :: {mate_name}", f.scope_labels.join(" / "))
        };
        let joint_id = format!("rev_{}", stable_slug(&scoped_id));
        mate_to_joint.insert(scoped_id.clone(), joint_id.clone());

        joints.push(CadRevoluteJoint {
            id: joint_id.clone(),
            name: display_name,
            onshape_feature_id: scoped_id,
            parent_body: built.bodies[parent_b].id.clone(),
            child_body: built.bodies[child_b].id.clone(),
            anchor_onshape_m: anchor_w,
            axis_onshape: axis_w,
            parent_anchor_m,
            child_anchor_m,
            axis_in_parent,
            limits_rad: f
                .data
                .feature_data
                .angular_limits
                .or(f.data.feature_data.limits),
            damping: cad::DAMPING,
        });
        joint_part_pairs.push((joint_id, p0, p1, child_b));
    }

    // 3. Convert explicit Onshape GEAR mate relations using full `scope + mate.occurrence + featureId`.
    let mut gear_relations = Vec::new();
    for f in &scene.features {
        if f.kind() != "GEAR" {
            continue;
        }
        let rel = &f.data.feature_data.relation;
        if rel.mates.len() < 2 {
            continue;
        }
        let resolve_mate = |m: &crate::assembly::RelationMate| -> Option<String> {
            let mut key = f.scope.clone();
            key.extend_from_slice(m.occurrence());
            key.push(m.id().to_owned());
            let full = key.join("/");
            mate_to_joint
                .get(&full)
                .or_else(|| mate_to_joint.get(m.id()))
                .cloned()
        };
        let (Some(joint_a), Some(joint_b)) =
            (resolve_mate(&rel.mates[0]), resolve_mate(&rel.mates[1]))
        else {
            scene.warnings.push(format!(
                "Gear relation '{}' references an unresolved revolute mate",
                f.data.feature_data.name
            ));
            continue;
        };
        if joint_a == joint_b {
            continue;
        }
        let ratio = rel.ratio.unwrap_or(1.0);
        if !ratio.is_finite() || ratio.abs() < 1e-9 {
            scene.warnings.push(format!(
                "Gear relation '{}' has invalid ratio {ratio}",
                f.data.feature_data.name
            ));
            continue;
        }
        let scoped_id = f.scoped_id();
        let rel_name = if !f.data.feature_data.name.trim().is_empty() {
            f.data.feature_data.name.trim()
        } else if !f.data.name.trim().is_empty() {
            f.data.name.trim()
        } else {
            "Gear Relation"
        };
        let display_name = if f.scope_labels.is_empty() {
            rel_name.to_owned()
        } else {
            format!("{} :: {rel_name}", f.scope_labels.join(" / "))
        };
        gear_relations.push(CadGearRelation {
            id: format!("gear_{}", stable_slug(&scoped_id)),
            name: display_name,
            onshape_feature_id: scoped_id,
            joint_a,
            joint_b,
            ratio_b_per_a: ratio,
            reverse_direction: rel.reverse_direction,
            efficiency: cad::TRANSMISSION_EFFICIENCY,
        });
    }

    // 5. Auto-detect ONLY direct motor-to-revolute and rotation-sensor-to-revolute attachments.
    let mut motors = Vec::new();
    let mut sensors = Vec::new();
    let mut gears = Vec::new();
    let mut detected_brain = None;
    let mut detected_battery = None;

    for (pi, p) in scene.parts.iter().enumerate() {
        match p.component {
            Component::Motor(gearset) => {
                // Rule 4: If a part is directly mated to a motor using a Revolute mate,
                // that revolute mate is assigned to that motor.
                let auto_joint = joint_part_pairs
                    .iter()
                    .find(|(_, p0, p1, _)| *p0 == pi || *p1 == pi)
                    .map(|(jid, ..)| jid.clone());
                if auto_joint.is_none() {
                    scene.warnings.push(format!(
                        "Motor '{}' has no direct Revolute mate to a driven shaft; assign its revolute joint in Ozton Hub",
                        p.path_label
                    ));
                }
                motors.push(CadMotorSpec {
                    id: format!("motor_{}", stable_slug(&p.path.join("_"))),
                    name: p.path_label.clone(),
                    occurrence: p.path.clone(),
                    position_onshape_m: p.position(),
                    axis_onshape: unit(rot(p.pose, p.axis)),
                    default_gearset: gearset,
                    is_5_5w: gearset == MotorGearset::Exp,
                    auto_revolute_joint_id: auto_joint,
                });
            }
            Component::Gear(series, teeth) => {
                gears.push(CadGearMeta {
                    body_id: built.bodies[p.body].id.clone(),
                    name: p.path_label.clone(),
                    occurrence: p.path.clone(),
                    series,
                    teeth,
                    center_onshape_m: p.position(),
                });
            }
            Component::Sensor(kind) => {
                let auto_joint = if kind == CadSensorKind::Rotation {
                    // Direct Revolute mate to this rotation sensor, OR if this rotation sensor
                    // is mated via Revolute to a shaft body already driven by a motor revolute mate,
                    // both motor and rotation sensor bind to that shaft's revolute joint!
                    joint_part_pairs
                        .iter()
                        .find(|(_, p0, p1, _)| *p0 == pi || *p1 == pi)
                        .map(|(jid, ..)| jid.clone())
                        .or_else(|| find_shared_shaft_revolute(scene, pi, &joint_part_pairs))
                } else {
                    None
                };
                let body_pose = built.body_frames[p.body];
                let mount_in_body = mul(inverse(body_pose), p.pose);
                sensors.push(CadSensorSpec {
                    id: format!("sensor_{}", stable_slug(&p.path.join("_"))),
                    name: p.path_label.clone(),
                    kind,
                    body_id: built.bodies[p.body].id.clone(),
                    occurrence: p.path.clone(),
                    position_onshape_m: if p.body == 0 {
                        p.position()
                    } else {
                        pos(mount_in_body)
                    },
                    rpy_onshape_rad: rpy(mount_in_body),
                    auto_revolute_joint_id: auto_joint,
                });
            }
            Component::Brain if detected_brain.is_none() => {
                detected_brain = Some(CadBrainSpec {
                    body_id: built.bodies[p.body].id.clone(),
                    name: p.path_label.clone(),
                    occurrence: p.path.clone(),
                    position_onshape_m: p.position(),
                    screen: p.mesh.and_then(|i| {
                        screen::from_mesh(
                            &meshes[i],
                            mul(inverse(built.body_frames[p.body]), p.pose),
                            &built.bodies[p.body].id,
                        )
                    }),
                });
            }
            Component::Battery if detected_battery.is_none() => {
                detected_battery = Some(CadBatterySpec {
                    body_id: built.bodies[p.body].id.clone(),
                    name: p.path_label.clone(),
                    occurrence: p.path.clone(),
                    position_onshape_m: p.position(),
                });
            }
            _ => {}
        }
    }

    mesh::resolve_ratios(&mut gear_relations, &joints, &gears, &mut scene.warnings);
    let rotational_dofs = compute_rotational_dofs(&joints, &gear_relations);
    // 6. Report any genuinely unmated rigid bodies (NEVER auto-weld them!).
    let reachable = reachable_bodies(&built.bodies, &joints);
    for (idx, body) in built.bodies.iter().enumerate() {
        if !reachable.contains(&idx) {
            scene.warnings.push(format!(
                "Unmated rigid body '{}' ({} parts) is not connected to chassis by any explicit Onshape mate",
                body.name,
                body.occurrences.len()
            ));
        }
    }
    if detected_brain.is_none() {
        scene.warnings.push(
            "No V5 Brain/Cortex detected in CAD; enable Brain in Ozton Hub to simulate".into(),
        );
    }
    if detected_battery.is_none() {
        scene
            .warnings
            .push("No V5 Battery detected in CAD; enable Battery in Ozton Hub to simulate".into());
    }

    let auto_assigned_motors = motors
        .iter()
        .filter(|m| m.auto_revolute_joint_id.is_some())
        .count();

    let connectors = crate::connectors::extract(scene, &built);
    let report = ImportReport {
        robot_name: robot_name.to_owned(),
        total_occurrences: scene.parts.len(),
        rigid_bodies: built.bodies.len(),
        revolute_joints: joints.len(),
        gear_relations: gear_relations.len(),
        recognized_motors: motors.len(),
        auto_assigned_motors,
        recognized_wheels: built.wheels.len(),
        recognized_sensors: sensors.len(),
        has_cad_brain: detected_brain.is_some(),
        has_cad_battery: detected_battery.is_some(),
        warnings: std::mem::take(&mut scene.warnings),
    };

    let constraints = CadConstraints {
        onshape_origin_m: [0.0, 0.0, 0.0],
        cad_to_z_up_quat_xyzw: quat(built.cad_to_z_up),
        wheel_contact_z_onshape_m: built.wheel_contact_z_onshape_m,
        default_drivetrain_origin: built.default_drivetrain_origin,
        total_mass_kg: built.total_mass_kg,
        mass_breakdown: built.mass_breakdown,
        com_onshape_m: built.com_onshape_m,
        inertia_diag_kg_m2: built.inertia_diag_kg_m2,
        cad_bounds_min_onshape_m: built.bounds_min_onshape_m,
        cad_bounds_max_onshape_m: built.bounds_max_onshape_m,
        bodies: built.bodies,
        connectors,
        joints,
        gear_relations,
        rotational_dofs,
        motors,
        wheels: built.wheels,
        gears,
        sensors,
        detected_brain,
        detected_battery,
    };

    (constraints, report)
}

/// If a Rotation sensor is directly revolute-mated to a rotating shaft body that already has an
/// explicit revolute joint (e.g. a shaft mated to BOTH a motor AND a rotation sensor), attach the
/// rotation sensor to that shaft's revolute joint.
fn find_shared_shaft_revolute(
    scene: &Scene<'_>,
    sensor_part: usize,
    joint_part_pairs: &[(String, usize, usize, usize)],
) -> Option<String> {
    for f in &scene.features {
        if f.kind() != "REVOLUTE" {
            continue;
        }
        let ents = &f.data.feature_data.mated_entities;
        if ents.len() < 2 {
            continue;
        }
        let Some((p0, p1)) = resolve_pair(scene, f, &ents[0], &ents[1]) else {
            continue;
        };
        let other = if p0 == sensor_part {
            p1
        } else if p1 == sensor_part {
            p0
        } else {
            continue;
        };
        let other_body = scene.parts[other].body;
        if other_body != 0
            && let Some((jid, ..)) = joint_part_pairs
                .iter()
                .find(|(_, _, _, child_b)| *child_b == other_body)
        {
            return Some(jid.clone());
        }
    }
    None
}

fn mirrored_world_anchor_axis(
    f: &Feature<'_>,
    mirrors: &[MirrorBinding],
    raw_rev_world: &BTreeMap<String, (V, V)>,
) -> Option<(V, V)> {
    for mirror in mirrors {
        if !f.scope.starts_with(&mirror.mirror_prefix) {
            continue;
        }
        let mut seed_key = mirror.seed_prefix.clone();
        seed_key.extend_from_slice(&f.scope[mirror.mirror_prefix.len()..]);
        seed_key.push(f.data.id.clone());
        if let Some(&(seed_anchor, seed_axis)) = raw_rev_world.get(&seed_key.join("/")) {
            return Some((
                mirror.reflect_point(seed_anchor),
                unit(mirror.reflect_vector(seed_axis)),
            ));
        }
    }
    None
}

fn entity_world_anchor_axis(e: &MateEntity, p0: &Part, p1: &Part) -> (V, V) {
    if let Some(cs) = &e.mated_cs {
        let local_ax = cs.axis();
        if norm(local_ax) > 0.5 {
            return (point(p0.pose, cs.origin), unit(rot(p0.pose, local_ax)));
        }
    }
    (p0.position(), unit(rot(p1.pose, p1.axis)))
}

fn resolve_pair(
    scene: &Scene<'_>,
    f: &Feature<'_>,
    e0: &MateEntity,
    e1: &MateEntity,
) -> Option<(usize, usize)> {
    let k0 = [f.scope.as_slice(), e0.mated_occurrence.as_slice()].concat();
    let k1 = [f.scope.as_slice(), e1.mated_occurrence.as_slice()].concat();
    let p0 = scene.paths.get(&k0)?.clone().next()?;
    let p1 = scene.paths.get(&k1)?.clone().next()?;
    Some((p0, p1))
}

fn compute_rotational_dofs(
    joints: &[CadRevoluteJoint],
    relations: &[CadGearRelation],
) -> Vec<RotationalDofChain> {
    let idx_by_id: BTreeMap<&str, usize> = joints
        .iter()
        .enumerate()
        .map(|(i, j)| (j.id.as_str(), i))
        .collect();
    let mut adj: Vec<Vec<(usize, f64)>> = vec![Vec::new(); joints.len()];
    for r in relations {
        let (Some(&a), Some(&b)) = (
            idx_by_id.get(r.joint_a.as_str()),
            idx_by_id.get(r.joint_b.as_str()),
        ) else {
            continue;
        };
        let signed = if r.reverse_direction {
            r.ratio_b_per_a
        } else {
            -r.ratio_b_per_a
        };
        if signed.is_finite() && signed.abs() > 1e-9 {
            adj[a].push((b, signed));
            adj[b].push((a, 1.0 / signed));
        }
    }
    let mut visited = vec![false; joints.len()];
    let mut chains = Vec::new();
    for seed in 0..joints.len() {
        if visited[seed] {
            continue;
        }
        let mut q = VecDeque::new();
        let mut members = Vec::new();
        visited[seed] = true;
        q.push_back((seed, 1.0_f64));
        while let Some((cur, rho)) = q.pop_front() {
            members.push(RotationalDofMember {
                joint_id: joints[cur].id.clone(),
                ratio_to_root: rho,
            });
            for &(nxt, edge) in &adj[cur] {
                if !visited[nxt] {
                    visited[nxt] = true;
                    q.push_back((nxt, rho * edge));
                }
            }
        }
        chains.push(RotationalDofChain {
            id: format!("dof_chain_{}", chains.len()),
            root_joint_id: joints[seed].id.clone(),
            members,
        });
    }
    chains
}

fn reachable_bodies(
    bodies: &[ozton_sim_core::CadBodySpec],
    joints: &[CadRevoluteJoint],
) -> BTreeSet<usize> {
    let idx_by_id: BTreeMap<&str, usize> = bodies
        .iter()
        .enumerate()
        .map(|(i, b)| (b.id.as_str(), i))
        .collect();
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); bodies.len()];
    for j in joints {
        if let (Some(&a), Some(&b)) = (
            idx_by_id.get(j.parent_body.as_str()),
            idx_by_id.get(j.child_body.as_str()),
        ) {
            adj[a].push(b);
            adj[b].push(a);
        }
    }
    let mut seen = BTreeSet::new();
    if bodies.is_empty() {
        return seen;
    }
    let mut stack = vec![0usize];
    while let Some(u) = stack.pop() {
        if seen.insert(u) {
            for &v in &adj[u] {
                if !seen.contains(&v) {
                    stack.push(v);
                }
            }
        }
    }
    seen
}
