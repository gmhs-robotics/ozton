//! Pure explicit mechanical constraint extraction from Onshape CAD:
//! - Explicit `REVOLUTE` mates (including Householder-reflected axes for Onshape `Mirror` instances)
//! - Explicit `GEAR` mate relations (resolving full scoped `occurrence + featureId`)
//! - Explicit rotational DOF chains derived from the gear-relation graph
//! - ONLY auto-detection rule: a motor (or rotation sensor) directly mated to a part via an
//!   explicit `REVOLUTE` mate powers/reads that revolute mate (supporting a shaft mated to BOTH
//!   a motor AND a rotation sensor simultaneously).
//!
//! Pitch geometry validates reciprocal ratios, but never creates new gear relations.

use std::collections::{BTreeMap, BTreeSet};

use ozton_robot_model::{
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
mod mesh {
    //! Validate the direction of an explicit relation's speed ratio from the mating
    //! pitch circles. A compound shaft may have different gears at different depths.
    use ozton_robot_model::components::mechanical::gears::SpurGear;

    use super::*;

    pub(super) fn resolve_ratios(
        relations: &mut [CadGearRelation],
        joints: &[CadRevoluteJoint],
        gears: &[CadGearMeta],
        warnings: &mut Vec<String>,
    ) {
        let shaft = |id: &str| joints.iter().find(|j| j.id == id);
        let size = |g: &CadGearMeta| SpurGear {
            series: g.series,
            teeth: g.teeth,
        };
        for relation in relations {
            let (Some(a), Some(b)) = (shaft(&relation.joint_a), shaft(&relation.joint_b)) else {
                continue;
            };
            if dot(a.axis_onshape, b.axis_onshape).abs() < 0.9999 {
                continue;
            }
            let mut candidates = Vec::new();
            for ga in gears.iter().filter(|g| g.body_id == a.child_body) {
                for gb in gears.iter().filter(|g| g.body_id == b.child_body) {
                    let delta = sub(ga.center_onshape_m, gb.center_onshape_m);
                    let (sa, sb) = (size(ga), size(gb));
                    if dot(delta, a.axis_onshape).abs()
                        >= (sa.face_width_m() + sb.face_width_m()) * 0.5
                    {
                        continue;
                    }
                    let distance = norm(cross(delta, a.axis_onshape));
                    let pitch = sa.pitch_radius_m() + sb.pitch_radius_m();
                    // Reject non-contacting shafts (belts, chains, or remote relations).
                    if (distance - pitch).abs()
                        <= (sa.outside_diameter_m() + sb.outside_diameter_m()) * 0.5 - pitch
                    {
                        candidates.push((sa.teeth, sb.teeth));
                    }
                }
            }
            candidates.sort_unstable();
            candidates.dedup();
            if let &[(driver, driven)] = candidates.as_slice() {
                let measured = f64::from(driver) / f64::from(driven);
                let ratio = relation.ratio_b_per_a;
                if (ratio - measured).abs() > 1e-6 && (ratio * measured - 1.).abs() < 1e-6 {
                    relation.ratio_b_per_a = measured;
                    warnings.push(format!("{}: resolved reciprocal ratio from meshing {driver}T and {driven}T gears ({ratio} to {measured})",relation.name));
                }
            }
        }
    }
}
mod screen {
    //! Find the LCD in the V5 component's local frame (+X right, +Y up, +Z out).
    use std::collections::BTreeMap;

    use ozton_robot_model::BrainScreenSpec;

    use crate::{
        geometry::{Bounds, TriangleMesh},
        math::*,
    };

    pub(super) fn from_mesh(
        mesh: &TriangleMesh,
        mount: Matrix,
        body_id: &str,
    ) -> Option<BrainScreenSpec> {
        // Combine coplanar front-facing triangles, allowing for GLB f32 rounding.
        let bounds = mesh.aabb()?;
        let mut planes = BTreeMap::<i64, (Bounds, f64)>::new();
        for tri in &mesh.triangles {
            let vertices = tri.map(|i| mesh.vertices[i as usize]);
            let [a, b, c] = vertices;
            let normal = cross(sub(b, a), sub(c, a));
            if normal[2] <= 0. || normal[2] < norm(normal) * 0.99999 {
                continue;
            }
            let plane = planes
                .entry((a[2] * 1e6).round() as i64)
                .or_insert((Bounds { min: a, max: a }, 0.));
            for p in vertices {
                for (i, v) in p.into_iter().enumerate() {
                    plane.0.min[i] = plane.0.min[i].min(v);
                    plane.0.max[i] = plane.0.max[i].max(v);
                }
            }
            plane.1 += normal[2] * 0.5;
        }
        // A screen is a filled rectangle on the front half of the enclosure.
        // Reject the case, bezel, PCB and buttons by occupancy and V5 pixel aspect.
        let (lcd, _) = planes
            .into_values()
            .filter(|(rect, area)| {
                let [w, h, _] = rect.size();
                rect.min[2] > bounds.center()[2]
                    && w > bounds.size()[0] * 0.5
                    && (w / h / (480. / 272.) - 1.).abs() < 0.05
                    && (area / (w * h) - 1.).abs() < 0.05
            })
            .max_by(|a, b| a.0.min[2].total_cmp(&b.0.min[2]))?;
        let mut center = lcd.center();
        // Project the LCD to the outside of the protective cover.
        center[2] = bounds.max[2];
        Some(BrainScreenSpec {
            body_id: body_id.into(),
            center_m: point(mount, center),
            right_axis: unit(rot(mount, X)),
            down_axis: unit(rot(mount, scale(Y, -1.))),
            normal_axis: unit(rot(mount, Z)),
            width_m: lcd.size()[0],
            height_m: lcd.size()[1],
        })
    }
}
pub(crate) fn extract_constraints(
    scene: &mut Scene<'_>,
    mut built: BuiltBodies,
    robot_name: &str,
    meshes: &[crate::geometry::TriangleMesh],
    previous: Option<&ozton_robot_model::RobotCadBundle>,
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
    let mut joint_part_pairs: Vec<JointParts> = Vec::new(); // (jid, p0, p1, child_body)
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
                    col.material.get_or_insert_with(|| kind.contact_material());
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
                let auto_joint = match direct_joint(pi, &joint_part_pairs) {
                    Ok(Some(id)) => Some(id),
                    result => {
                        let reason = if result.is_err() {
                            "multiple direct Revolute mates"
                        } else {
                            "no direct Revolute mate"
                        };
                        scene.warnings.push(format!(
                            "Motor '{}' has {reason}. Assign its revolute joint in Ozton Hub",
                            p.path_label
                        ));
                        None
                    }
                };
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
                    let direct = direct_joint(pi, &joint_part_pairs);
                    let joint = match direct {
                        Ok(None) => find_shared_shaft_revolute(scene, pi, &joint_part_pairs),
                        other => other,
                    };
                    joint.unwrap_or_else(|_| {
                        scene.warnings.push(format!(
                            "Rotation sensor '{}' has multiple candidate shafts. Assign its revolute joint in Ozton Hub",
                            p.path_label
                        ));
                        None
                    })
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
    let rotational_dofs = compute_rotational_dofs(&joints, &gear_relations, &mut scene.warnings);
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

    let mut connectors = crate::connectors::extract(scene, &built);
    if let Some(old) = previous {
        crate::sprocket::restore(&mut connectors, old, scene, &built, meshes);
    }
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
        let local_ax = crate::math::connector_axis(cs);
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
    warnings: &mut Vec<String>,
) -> Vec<RotationalDofChain> {
    let idx_by_id: BTreeMap<&str, usize> = joints
        .iter()
        .enumerate()
        .map(|(i, j)| (j.id.as_str(), i))
        .collect();
    let mut graph = ozton_robot_model::spec::shafts::ShaftGraph::new(joints.len());
    for r in relations {
        let (Some(&a), Some(&b)) = (
            idx_by_id.get(r.joint_a.as_str()),
            idx_by_id.get(r.joint_b.as_str()),
        ) else {
            continue;
        };
        if let Some(ratio) =
            ozton_robot_model::spec::shafts::signed_ratio(r.ratio_b_per_a, r.reverse_direction)
        {
            graph.connect(a, b, ratio, r.efficiency);
        }
    }
    let Some(groups) = graph.groups() else {
        warnings.push("Conflicting gear ratios in CAD. Check mate directions and ratios before enabling these drives.".into());
        return vec![];
    };
    groups
        .into_iter()
        .enumerate()
        .map(|(i, group)| RotationalDofChain {
            id: format!("dof_chain_{i}"),
            root_joint_id: joints[group[0].index].id.clone(),
            members: group
                .into_iter()
                .map(|m| RotationalDofMember {
                    joint_id: joints[m.index].id.clone(),
                    ratio_to_root: m.ratio,
                })
                .collect(),
        })
        .collect()
}

fn reachable_bodies(
    bodies: &[ozton_robot_model::CadBodySpec],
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

type JointParts = (String, usize, usize, usize);

#[derive(Debug, PartialEq, thiserror::Error)]
#[error("multiple joints match the requested assignment")]
struct AmbiguousJoint;

fn unique_joint<'a>(
    ids: impl Iterator<Item = &'a String>,
) -> Result<Option<String>, AmbiguousJoint> {
    let mut ids = ids;
    let Some(first) = ids.next() else {
        return Ok(None);
    };
    if ids.any(|id| id != first) {
        return Err(AmbiguousJoint);
    }
    Ok(Some(first.clone()))
}

fn direct_joint(part: usize, pairs: &[JointParts]) -> Result<Option<String>, AmbiguousJoint> {
    unique_joint(
        pairs
            .iter()
            .filter(|(_, a, b, _)| *a == part || *b == part)
            .map(|(id, ..)| id),
    )
}

/// A rotation sensor may share the shaft of an existing motor joint.
fn find_shared_shaft_revolute(
    scene: &Scene<'_>,
    sensor_part: usize,
    joint_part_pairs: &[JointParts],
) -> Result<Option<String>, AmbiguousJoint> {
    let mut shafts = BTreeSet::new();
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
        if other_body != 0 {
            shafts.insert(other_body);
        }
    }
    unique_joint(
        joint_part_pairs
            .iter()
            .filter(|(_, _, _, body)| shafts.contains(body))
            .map(|(id, ..)| id),
    )
}
