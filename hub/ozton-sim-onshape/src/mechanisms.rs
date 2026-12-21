//! Pure component-and-connection mechanical graph synthesis from Onshape CAD.
//!
//! Derives joints, coaxial shafts, spur gear meshes, chain/sprocket loops, rack-and-pinion
//! couplings, Onshape mate relations (`GEAR`, `RACK_AND_PINION`, `SCREW`, `LINEAR`), motors,
//! pneumatic cylinders, and sensors directly from geometry, mates, and component definitions —
//! with zero subsystem-specific classification.

use std::collections::{BTreeMap, BTreeSet};

use ozton_robot::{DeviceKind, Robot};
use ozton_sim_core::{
    BrainScreenSpec, ConnectionKind, JointKind, JointSpec, MechanicalConnectionSpec,
    MechanicalNode, MotorGearset, MotorSpec, PneumaticCylinderSpec, PneumaticSystemSpec,
    RotationTarget, SensorKind, SensorSpec, ShaftSpec, SimRobotSpec, StartPoseSpec,
};

use crate::{
    assembly::{MateEntity, OnshapeAssembly},
    math::*,
    traversal::{Feature, Part, Scene},
    vex_catalog::{Component, Sensor as VexSensor, PITCH_RADIUS_PER_TOOTH},
    ImportReport,
};

pub(crate) fn synthesize(
    scene: &mut Scene<'_>,
    _doc: &OnshapeAssembly,
    body_frames: &[Matrix],
    rebase: Matrix,
    spec: &mut SimRobotSpec,
    robot_yaml: Option<&Robot>,
) -> Result<ImportReport, crate::ImportError> {
    let mut mate_to_joint: BTreeMap<String, String> = BTreeMap::new();
    let mut next_port: u8 = 1;
    let mut reserved_ports: BTreeSet<u8> = BTreeSet::new();
    let mut allocated_ports: BTreeSet<u8> = BTreeSet::new();

    if let Some(ry) = robot_yaml {
        for dev in ry.devices.values() {
            reserved_ports.insert(dev.port);
        }
    }

    let mut alloc_port = |preferred: Option<u8>| -> Result<u8, crate::ImportError> {
        if let Some(p) = preferred
            && (1..=21).contains(&p)
            && allocated_ports.insert(p)
        {
            return Ok(p);
        }
        while next_port <= 21
            && (allocated_ports.contains(&next_port) || reserved_ports.contains(&next_port))
        {
            next_port += 1;
        }
        if next_port > 21 {
            return Err(crate::ImportError::Invalid(
                "no free V5 smart ports remaining".into(),
            ));
        }
        let p = next_port;
        allocated_ports.insert(p);
        next_port = next_port.saturating_add(1);
        Ok(p)
    };

    // 1. Convert non-fastened Onshape mates between distinct rigid bodies into JointSpec.
    let mut joined_body_pairs: BTreeSet<(usize, usize)> = BTreeSet::new();
    for j in &spec.joints {
        if let (Some(pb), Some(cb)) = (
            spec.bodies.iter().position(|b| b.id == j.parent_body),
            spec.bodies.iter().position(|b| b.id == j.child_body),
        ) {
            joined_body_pairs.insert((pb.min(cb), pb.max(cb)));
        }
    }
    for f in &scene.features {
        let kind = f.kind();
        if !matches!(
            kind.as_str(),
            "REVOLUTE"
                | "SLIDER"
                | "CYLINDRICAL"
                | "BALL"
                | "PIN_SLOT"
                | "PINSLOT"
                | "PLANAR"
                | "PARALLEL"
        ) {
            continue;
        }
        let entities = &f.data.feature_data.mated_entities;
        if entities.len() < 2 {
            continue;
        }
        let Some((p_idx, c_idx)) = resolve_mate_pair(scene, f, &entities[0], &entities[1]) else {
            continue;
        };
        let b1 = scene.parts[p_idx].body;
        let b2 = scene.parts[c_idx].body;
        if b1 == b2 {
            continue;
        }
        // Skip redundant parallel mates between the exact same pair of rigid bodies
        // (avoids overconstraining the impulse solver when CAD fuses one side of a loop).
        if !joined_body_pairs.insert((b1.min(b2), b1.max(b2))) {
            continue;
        }
        let (parent_b, child_b, e_parent, _e_child, p_part, _c_part) = if b1 < b2 {
            (b1, b2, &entities[0], &entities[1], p_idx, c_idx)
        } else {
            (b2, b1, &entities[1], &entities[0], c_idx, p_idx)
        };
        let parent_pose = body_frames[parent_b];
        let child_pose = body_frames[child_b];
        let (parent_anchor, axis_parent) =
            mate_anchor_and_axis(e_parent, &scene.parts[p_part], parent_pose, rebase);
        // Project the exact same world pivot point into the child body frame so initial
        // joint positional error at t=0 is strictly zero even when Onshape matedCS faces
        // are offset along the pin axis.
        let pivot_w = point(parent_pose, parent_anchor);
        let child_anchor = point(inverse(child_pose), pivot_w);

        let data = &f.data.feature_data;
        let joint_kind = match kind.as_str() {
            "REVOLUTE" => JointKind::Revolute {
                axis: axis_parent,
                limits_rad: data.angular_limits.or(data.limits),
            },
            "SLIDER" => JointKind::Prismatic {
                axis: axis_parent,
                limits_m: data.linear_limits.or(data.limits),
            },
            "CYLINDRICAL" => JointKind::Cylindrical {
                axis: axis_parent,
                linear_limits_m: data.linear_limits,
                angular_limits_rad: data.angular_limits,
            },
            "BALL" => JointKind::Spherical,
            "PIN_SLOT" | "PINSLOT" | "PLANAR" | "PARALLEL" => {
                scene.warnings.push(format!(
                    "Approximated {kind} mate '{}' as prismatic joint",
                    f.data.name
                ));
                JointKind::Prismatic {
                    axis: axis_parent,
                    limits_m: data.linear_limits.or(data.limits),
                }
            }
            _ => continue,
        };

        let base_name = if !data.name.trim().is_empty() {
            data.name.as_str()
        } else if !f.data.name.trim().is_empty() {
            f.data.name.as_str()
        } else {
            ""
        };
        let mut joint_id = if base_name.is_empty() {
            format!("joint_{}", spec.joints.len())
        } else {
            sanitize_ident(base_name)
        };
        if spec.joints.iter().any(|j| j.id == joint_id) {
            joint_id = format!("{joint_id}_{}", spec.joints.len());
        }

        mate_to_joint.insert(f.id(), joint_id.clone());
        if !f.data.id.is_empty() {
            mate_to_joint.insert(f.data.id.clone(), joint_id.clone());
        }
        spec.joints.push(JointSpec {
            id: joint_id,
            name: if base_name.is_empty() {
                format!("{kind} joint")
            } else {
                base_name.to_owned()
            },
            parent_body: spec.bodies[parent_b].id.clone(),
            child_body: spec.bodies[child_b].id.clone(),
            kind: joint_kind,
            parent_anchor_m: parent_anchor,
            child_anchor_m: child_anchor,
            damping: if matches!(kind.as_str(), "SLIDER") {
                5.0
            } else {
                0.15
            },
            stiffness: 0.0,
            home_position: 0.0,
        });
    }

    // 2. Convert explicit Onshape mate relations (GEAR, RACK_AND_PINION, SCREW, LINEAR)
    //    directly into MechanicalConnectionSpec between the referenced joints!
    for f in &scene.features {
        let kind = f.kind();
        if !matches!(
            kind.as_str(),
            "GEAR" | "RACK_AND_PINION" | "RACKANDPINION" | "SCREW" | "LINEAR"
        ) {
            continue;
        }
        let rel = &f.data.feature_data.relation;
        if rel.mates.len() < 2 {
            continue;
        }
        let resolve_rel_joint = |mid: &str| -> Option<String> {
            let scoped = if f.scope.is_empty() {
                mid.to_owned()
            } else {
                format!("{}/{mid}", f.scope.join("/"))
            };
            mate_to_joint
                .get(&scoped)
                .or_else(|| mate_to_joint.get(mid))
                .cloned()
        };
        let (Some(ja), Some(jb)) = (
            resolve_rel_joint(rel.mates[0].id()),
            resolve_rel_joint(rel.mates[1].id()),
        ) else {
            continue;
        };
        if ja == jb {
            continue;
        }
        let sign = if rel.reverse_direction { -1.0 } else { 1.0 };
        let conn_kind = match kind.as_str() {
            "RACK_AND_PINION" | "RACKANDPINION" => ConnectionKind::RackAndPinion {
                pitch_radius_m: rel.distance_per_revolution.unwrap_or(0.08)
                    / core::f64::consts::TAU
                    * sign,
            },
            _ => ConnectionKind::Ratio {
                ratio_b_per_a: rel.ratio.unwrap_or(1.0) * sign,
            },
        };
        let cid = format!("rel_{}", spec.connections.len());
        let cname = if !f.data.feature_data.name.is_empty() {
            f.data.feature_data.name.clone()
        } else if !f.data.name.is_empty() {
            f.data.name.clone()
        } else {
            format!("{kind} relation")
        };
        spec.connections.push(MechanicalConnectionSpec {
            id: cid,
            name: cname,
            node_a: MechanicalNode::Joint { id: ja },
            node_b: MechanicalNode::Joint { id: jb },
            kind: conn_kind,
            efficiency: 0.90,
        });
    }

    // 3. Build coaxial shaft clusters from rotary components (shafts, gears, sprockets,
    //    wheels, rollers, cartridges) strictly from 3D geometry & mate connectors!
    let shaft_graph = build_coaxial_shafts(&scene.parts);
    for (s_idx, members) in shaft_graph.shafts.iter().enumerate() {
        let mut inertia = 0.0004;
        for &pi in members {
            inertia += match scene.parts[pi].component {
                Component::Gear(t) | Component::Sprocket(t) => 0.00001 * f64::from(t),
                Component::Wheel(_, r) => 0.0005 * (r / 0.05).powi(2),
                _ => 0.0001,
            };
        }
        spec.shafts.push(ShaftSpec {
            id: format!("shaft_{s_idx}"),
            name: format!("Shaft {s_idx}"),
            inertia_kg_m2: inertia.clamp(0.0003, 0.004),
            damping_nm_s_per_rad: 0.001,
            stiction_nm: 0.008,
        });
    }

    // 4. Couple every Revolute joint that is coaxial with a shaft cluster via `Coaxial`!
    let body_index_by_id: BTreeMap<&str, usize> = spec
        .bodies
        .iter()
        .enumerate()
        .map(|(i, b)| (b.id.as_str(), i))
        .collect();
    let mut joint_world_axes: Vec<Option<(V, V)>> = vec![None; spec.joints.len()];
    let mut linked_shaft_joints: BTreeSet<(usize, usize)> = BTreeSet::new();

    for (j_idx, j) in spec.joints.iter().enumerate() {
        let JointKind::Revolute { axis, .. } = j.kind else {
            continue;
        };
        let Some(&pb) = body_index_by_id.get(j.parent_body.as_str()) else {
            continue;
        };
        let p_frame = body_frames[pb];
        let anchor_w = point(p_frame, j.parent_anchor_m);
        let axis_w = unit(rot(p_frame, axis));
        joint_world_axes[j_idx] = Some((anchor_w, axis_w));

        // First match by part belonging to child_body on a shaft cluster;
        // fallback to geometric coaxial alignment with any shaft cluster.
        let child_b = body_index_by_id.get(j.child_body.as_str()).copied();
        let matched_shaft = child_b
            .and_then(|cb| {
                scene
                    .parts
                    .iter()
                    .enumerate()
                    .find_map(|(pi, p)| (p.body == cb).then(|| shaft_graph.part_to_shaft.get(&pi).copied()).flatten())
            })
            .or_else(|| find_coaxial_shaft(&shaft_graph, &scene.parts, anchor_w, axis_w, 0.006, 0.28));

        if let Some(s_idx) = matched_shaft
            && linked_shaft_joints.insert((s_idx, j_idx))
        {
            spec.connections.push(MechanicalConnectionSpec {
                id: format!("coax_s{s_idx}_j{j_idx}"),
                name: format!("Shaft {s_idx} <-> {}", j.name),
                node_a: MechanicalNode::Shaft {
                    id: format!("shaft_{s_idx}"),
                },
                node_b: MechanicalNode::Joint { id: j.id.clone() },
                kind: ConnectionKind::Coaxial,
                efficiency: 0.99,
            });
        }
    }

    // 5. Infer geometric spur gear meshes (`center_dist ≈ (t1 + t2) * PITCH_RADIUS_PER_TOOTH`)
    //    and chain/sprocket loops between distinct coaxial shafts!
    let mut seen_pairs: BTreeSet<(usize, usize)> = BTreeSet::new();
    let cos_tol = 6.0_f64.to_radians().cos();
    for i in 0..scene.parts.len() {
        let Some(&si) = shaft_graph.part_to_shaft.get(&i) else {
            continue;
        };
        let (pi, ai) = (scene.parts[i].position(), scene.parts[i].direction());
        for j in (i + 1)..scene.parts.len() {
            let Some(&sj) = shaft_graph.part_to_shaft.get(&j) else {
                continue;
            };
            if si == sj || seen_pairs.contains(&(si.min(sj), si.max(sj))) {
                continue;
            }
            let (pj, aj) = (scene.parts[j].position(), scene.parts[j].direction());
            if dot(ai, aj).abs() < cos_tol {
                continue;
            }
            let d = sub(pj, pi);
            let axial_offset = dot(d, ai).abs();
            let radial_dist = norm(sub(d, scale(ai, dot(d, ai))));

            match (scene.parts[i].component, scene.parts[j].component) {
                (Component::Gear(t1), Component::Gear(t2)) if axial_offset <= 0.018 => {
                    let expected = (f64::from(t1) + f64::from(t2)) * PITCH_RADIUS_PER_TOOTH;
                    if (radial_dist - expected).abs() <= 0.004
                        && seen_pairs.insert((si.min(sj), si.max(sj)))
                    {
                        spec.connections.push(MechanicalConnectionSpec {
                            id: format!("gear_s{si}_s{sj}"),
                            name: format!("{t1}T <-> {t2}T Gear Mesh"),
                            node_a: MechanicalNode::Shaft {
                                id: format!("shaft_{si}"),
                            },
                            node_b: MechanicalNode::Shaft {
                                id: format!("shaft_{sj}"),
                            },
                            kind: ConnectionKind::GearMesh {
                                teeth_a: t1,
                                teeth_b: t2,
                            },
                            efficiency: 0.90,
                        });
                    }
                }
                (Component::Sprocket(t1), Component::Sprocket(t2))
                    if axial_offset <= 0.015
                        && (0.02..=0.38).contains(&radial_dist)
                        && seen_pairs.insert((si.min(sj), si.max(sj))) =>
                {
                    spec.connections.push(MechanicalConnectionSpec {
                        id: format!("chain_s{si}_s{sj}"),
                        name: format!("{t1}T <-> {t2}T Chain"),
                        node_a: MechanicalNode::Shaft {
                            id: format!("shaft_{si}"),
                        },
                        node_b: MechanicalNode::Shaft {
                            id: format!("shaft_{sj}"),
                        },
                        kind: ConnectionKind::ChainSprocket {
                            teeth_a: t1,
                            teeth_b: t2,
                        },
                        efficiency: 0.92,
                    });
                }
                _ => {}
            }
        }
    }

    // 6. Infer rack-and-pinion connections (`Gear` near a `Rack` mounted on a `Prismatic` joint).
    for (gi, gp) in scene.parts.iter().enumerate() {
        let Component::Gear(teeth) = gp.component else {
            continue;
        };
        let Some(&sg) = shaft_graph.part_to_shaft.get(&gi) else {
            continue;
        };
        let pitch_r = f64::from(teeth) * PITCH_RADIUS_PER_TOOTH;
        for rp in &scene.parts {
            if !matches!(rp.component, Component::Rack) {
                continue;
            }
            if norm(sub(rp.position(), gp.position())) > pitch_r + 0.04 {
                continue;
            }
            let r_bid = &spec.bodies[rp.body].id;
            if let Some(j) = spec
                .joints
                .iter()
                .find(|j| &j.child_body == r_bid && matches!(j.kind, JointKind::Prismatic { .. }))
            {
                spec.connections.push(MechanicalConnectionSpec {
                    id: format!("rack_s{sg}_{}", j.id),
                    name: format!("{teeth}T Rack & Pinion"),
                    node_a: MechanicalNode::Shaft {
                        id: format!("shaft_{sg}"),
                    },
                    node_b: MechanicalNode::Joint { id: j.id.clone() },
                    kind: ConnectionKind::RackAndPinion {
                        pitch_radius_m: pitch_r,
                    },
                    efficiency: 0.86,
                });
            }
        }
    }

    // 6b. Ensure every rigid body in the assembly is kinematically connected to the chassis.
    //     - If an unmated rigid body carries a gear/sprocket shaft that meshes with a connected
    //       body's shaft, infer its revolute pivot joint on that shaft and link it coaxially.
    //     - Otherwise anchor the root of each remaining unmated structural component to the
    //       chassis with a fixed weld so no sub-cluster detaches into free-falling debris.
    {
        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); spec.bodies.len()];
        for j in &spec.joints {
            if let (Some(&pb), Some(&cb)) = (
                body_index_by_id.get(j.parent_body.as_str()),
                body_index_by_id.get(j.child_body.as_str()),
            ) {
                adj[pb].push(cb);
                adj[cb].push(pb);
            }
        }
        let mut connected = vec![false; spec.bodies.len()];
        let mark_component = |start: usize, adj: &[Vec<usize>], connected: &mut [bool]| {
            let mut stack = vec![start];
            while let Some(u) = stack.pop() {
                if connected[u] {
                    continue;
                }
                connected[u] = true;
                for &v in &adj[u] {
                    if !connected[v] {
                        stack.push(v);
                    }
                }
            }
        };
        if !connected.is_empty() {
            mark_component(0, &adj, &mut connected);
        }

        // First pass: check unreached bodies that share a GearMesh/ChainSprocket with a connected body.
        let mut shaft_mesh_peers: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for c in &spec.connections {
            if !matches!(
                c.kind,
                ConnectionKind::GearMesh { .. } | ConnectionKind::ChainSprocket { .. }
            ) {
                continue;
            }
            if let (MechanicalNode::Shaft { id: a }, MechanicalNode::Shaft { id: b }) =
                (&c.node_a, &c.node_b)
                && let (Some(sa), Some(sb)) = (
                    a.strip_prefix("shaft_").and_then(|s| s.parse::<usize>().ok()),
                    b.strip_prefix("shaft_").and_then(|s| s.parse::<usize>().ok()),
                )
            {
                shaft_mesh_peers.entry(sa).or_default().push(sb);
                shaft_mesh_peers.entry(sb).or_default().push(sa);
            }
        }

        let mut progress = true;
        while progress {
            progress = false;
            for b_idx in 1..spec.bodies.len() {
                if connected[b_idx] {
                    continue;
                }
                // Find a shaft owned by a gear/sprocket on `b_idx` that meshes with a shaft on a connected body.
                let pivot_candidate = scene.parts.iter().enumerate().find_map(|(pi, p)| {
                    if p.body != b_idx {
                        return None;
                    }
                    if !matches!(p.component, Component::Gear(_) | Component::Sprocket(_)) {
                        return None;
                    }
                    let &s_idx = shaft_graph.part_to_shaft.get(&pi)?;
                    let peers = shaft_mesh_peers.get(&s_idx)?;
                    let parent_b = peers.iter().find_map(|&ps| {
                        shaft_graph.shafts[ps]
                            .iter()
                            .map(|&ppi| scene.parts[ppi].body)
                            .find(|&pb| pb != b_idx && connected[pb])
                    })?;
                    Some((s_idx, parent_b, p.position(), p.direction()))
                });
                if let Some((s_idx, parent_b, pivot_w, axis_w_raw)) = pivot_candidate {
                    let mut axis_w = unit(axis_w_raw);
                    if axis_w[0].abs() > 0.7 && axis_w[0] > 0.0 {
                        axis_w = scale(axis_w, -1.0);
                    }
                    let p_frame = body_frames[parent_b];
                    let c_frame = body_frames[b_idx];
                    let jid = format!("pivot_s{s_idx}_{}", spec.bodies[b_idx].id);
                    let j_idx = spec.joints.len();
                    spec.joints.push(JointSpec {
                        id: jid.clone(),
                        name: format!("{} Gear Pivot", spec.bodies[b_idx].name),
                        parent_body: spec.bodies[parent_b].id.clone(),
                        child_body: spec.bodies[b_idx].id.clone(),
                        kind: JointKind::Revolute {
                            axis: unit(rot(inverse(p_frame), axis_w)),
                            limits_rad: None,
                        },
                        parent_anchor_m: point(inverse(p_frame), pivot_w),
                        child_anchor_m: point(inverse(c_frame), pivot_w),
                        damping: 0.15,
                        stiffness: 0.0,
                        home_position: 0.0,
                    });
                    joint_world_axes.push(Some((pivot_w, axis_w)));
                    if linked_shaft_joints.insert((s_idx, j_idx)) {
                        spec.connections.push(MechanicalConnectionSpec {
                            id: format!("coax_s{s_idx}_j{j_idx}"),
                            name: format!("Shaft {s_idx} <-> {} Gear Pivot", spec.bodies[b_idx].name),
                            node_a: MechanicalNode::Shaft {
                                id: format!("shaft_{s_idx}"),
                            },
                            node_b: MechanicalNode::Joint { id: jid },
                            kind: ConnectionKind::Coaxial,
                            efficiency: 0.99,
                        });
                    }
                    scene.warnings.push(format!(
                        "Inferred revolute pivot joint on shaft_{s_idx} for unmated gear-driven body '{}'",
                        spec.bodies[b_idx].name
                    ));
                    adj[parent_b].push(b_idx);
                    adj[b_idx].push(parent_b);
                    mark_component(b_idx, &adj, &mut connected);
                    progress = true;
                }
            }
        }

        // Second pass: anchor any remaining unmated structural component root to chassis via Fixed joint.
        let mut remaining: Vec<usize> = (1..spec.bodies.len()).filter(|&b| !connected[b]).collect();
        remaining.sort_by(|&a, &b| {
            spec.bodies[b]
                .mass_kg
                .partial_cmp(&spec.bodies[a].mass_kg)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        for b_idx in remaining {
            if connected[b_idx] {
                continue;
            }
            let c_pos = point(inverse(body_frames[0]), pos(body_frames[b_idx]));
            let jid = format!("weld_{}", spec.bodies[b_idx].id);
            spec.joints.push(JointSpec {
                id: jid,
                name: format!("{} Chassis Weld", spec.bodies[b_idx].name),
                parent_body: spec.bodies[0].id.clone(),
                child_body: spec.bodies[b_idx].id.clone(),
                kind: JointKind::Fixed,
                parent_anchor_m: c_pos,
                child_anchor_m: [0.0; 3],
                damping: 0.0,
                stiffness: 0.0,
                home_position: 0.0,
            });
            joint_world_axes.push(None);
            scene.warnings.push(format!(
                "Anchored unmated static CAD component '{}' rigidly to chassis",
                spec.bodies[b_idx].name
            ));
            adj[0].push(b_idx);
            adj[b_idx].push(0);
            mark_component(b_idx, &adj, &mut connected);
        }
    }

    // 7. Collect recognized motors, wheels, cylinders, and sensors.
    let mut motor_indices = Vec::new();
    let mut wheel_count = 0usize;
    let mut sensor_indices = Vec::new();
    let mut cylinder_indices = Vec::new();
    let mut has_reservoir = false;

    for (i, p) in scene.parts.iter().enumerate() {
        match p.component {
            Component::Motor(_) => motor_indices.push(i),
            Component::Wheel(..) | Component::Roller(_) => wheel_count += 1,
            Component::Sensor(_) => sensor_indices.push(i),
            Component::Cylinder(_) => cylinder_indices.push(i),
            Component::Reservoir => has_reservoir = true,
            _ => {}
        }
    }

    // 8. Bind every V5 Smart Motor strictly by mechanical coaxial alignment (4 mm exact, then
    //    16 mm V5 motor mounting-boss-to-shaft-socket envelope) to its shaft or revolute joint!
    for &mi in &motor_indices {
        let mp = &scene.parts[mi];
        let mut gearset = match mp.component {
            Component::Motor(g) => g,
            _ => MotorGearset::Green,
        };
        let mpos = mp.position();
        let maxis = mp.direction();

        // Check coaxial shaft (strict 5 mm first, then 18 mm V5 mounting-hole-to-socket offset).
        let matched_shaft = find_coaxial_shaft(&shaft_graph, &scene.parts, mpos, maxis, 0.005, 0.14)
            .or_else(|| find_coaxial_shaft(&shaft_graph, &scene.parts, mpos, maxis, 0.018, 0.14));

        if let Some(sg) = matched_shaft {
            for &peer in &shaft_graph.shafts[sg] {
                if let Component::Cartridge(cg) = scene.parts[peer].component {
                    gearset = cg;
                }
            }
        }

        let mut cad_reversed = false;
        let node = if let Some(sg) = matched_shaft {
            // Check physical CAD motor axis alignment against the canonical revolute joint axis
            // coupled to this shaft (if any), so opposing left/right V5 motors match hardware polarity.
            let ref_axis = spec
                .connections
                .iter()
                .find_map(|c| {
                    if !matches!(c.kind, ConnectionKind::Coaxial) {
                        return None;
                    }
                    let sid = format!("shaft_{sg}");
                    let jid = match (&c.node_a, &c.node_b) {
                        (MechanicalNode::Shaft { id }, MechanicalNode::Joint { id: j })
                            if id == &sid =>
                        {
                            j
                        }
                        (MechanicalNode::Joint { id: j }, MechanicalNode::Shaft { id })
                            if id == &sid =>
                        {
                            j
                        }
                        _ => return None,
                    };
                    spec.joints
                        .iter()
                        .position(|j| &j.id == jid)
                        .and_then(|ji| joint_world_axes.get(ji).copied().flatten())
                        .map(|(_, ax)| ax)
                });
            if let Some(ax) = ref_axis {
                cad_reversed = dot(maxis, ax) < 0.0;
            }
            MechanicalNode::Shaft {
                id: format!("shaft_{sg}"),
            }
        } else if let Some(jid) = find_coaxial_joint(&spec.joints, &joint_world_axes, mpos, maxis, 0.045) {
            if let Some((_, ax)) = spec
                .joints
                .iter()
                .position(|j| j.id == jid)
                .and_then(|ji| joint_world_axes.get(ji).copied().flatten())
            {
                cad_reversed = dot(maxis, ax) < 0.0;
            }
            MechanicalNode::Joint { id: jid }
        } else {
            // Unlinked motor gets its own free rotational shaft so firmware can still spin/read it.
            let sid = format!("motor_shaft_{}", spec.shafts.len());
            spec.shafts.push(ShaftSpec {
                id: sid.clone(),
                name: format!("{} Shaft", mp.name),
                inertia_kg_m2: 0.0004,
                damping_nm_s_per_rad: 0.001,
                stiction_nm: 0.005,
            });
            MechanicalNode::Shaft { id: sid }
        };

        let binding = match_robot_yaml_device(robot_yaml, DeviceKind::Motor, &mp.name);
        let preferred_port = binding.map(|(_, device)| device.port);
        let port = alloc_port(preferred_port)?;
        let id = sanitize_ident(&format!("motor_{mi}_{}", mp.name));
        if let Some((name, _)) = binding.filter(|(_, device)| device.port == port) {
            spec.device_bindings.insert(id.clone(), name.to_owned());
        }

        spec.motors.push(MotorSpec {
            id,
            name: mp.name.clone(),
            port,
            gearset,
            reversed: cad_reversed,
            node,
        });
    }

    // 9. Synthesize pneumatics from recognized cylinders & air tanks.
    if !cylinder_indices.is_empty() || has_reservoir {
        let mut cylinders = Vec::new();
        for (idx, &ci) in cylinder_indices.iter().enumerate() {
            let cp = &scene.parts[ci];
            let stroke = match cp.component {
                Component::Cylinder(s) => s,
                _ => 0.050,
            };
            let linked_joint = spec
                .joints
                .iter()
                .find(|j| {
                    matches!(j.kind, JointKind::Prismatic { .. })
                        && j.child_body == spec.bodies[cp.body].id
                })
                .map(|j| j.id.clone());
            cylinders.push(PneumaticCylinderSpec {
                id: format!("cylinder_{idx}"),
                name: cp.name.clone(),
                adi_port: ((idx % 8) + 1) as u8,
                double_acting: true,
                bore_m: 0.010,
                stroke_m: stroke,
                joint_id: linked_joint,
                actuation_delay_s: 0.030,
                air_per_stroke_l: 0.018 * (stroke / 0.050),
            });
        }
        spec.pneumatics = PneumaticSystemSpec {
            tank_volume_l: if has_reservoir { 0.33 } else { 0.165 },
            initial_pressure_psi: 100.0,
            regulated_pressure_psi: 60.0,
            cylinders,
        };
    }

    // 10. Synthesize sensors & bind Rotation sensors to their coaxial shaft or joint.
    for (idx, &si) in sensor_indices.iter().enumerate() {
        let sp = &scene.parts[si];
        let Component::Sensor(sk) = sp.component else {
            continue;
        };
        let device_kind = match sk {
            VexSensor::Imu => Some(DeviceKind::Inertial),
            VexSensor::Distance => Some(DeviceKind::Distance),
            VexSensor::Rotation => Some(DeviceKind::Rotation),
            VexSensor::Radio => Some(DeviceKind::Radio),
            _ => None,
        };
        let binding = device_kind.and_then(|kind| match_robot_yaml_device(robot_yaml, kind, &sp.name));
        let preferred_port = binding.map(|(_, device)| device.port);
        let mount_in_body = mul(inverse(body_frames[sp.body]), sp.pose);
        let (port, adi_port, kind) = match sk {
            VexSensor::Imu => (alloc_port(preferred_port)?, None, SensorKind::Imu),
            VexSensor::Distance => (alloc_port(preferred_port)?, None, SensorKind::Distance),
            VexSensor::Rotation => {
                let target = if let Some(sg) =
                    find_coaxial_shaft(&shaft_graph, &scene.parts, sp.position(), sp.direction(), 0.012, 0.20)
                {
                    RotationTarget::Node {
                        node: MechanicalNode::Shaft {
                            id: format!("shaft_{sg}"),
                        },
                        revs_per_unit: 1.0 / core::f64::consts::TAU,
                    }
                } else if let Some(jid) = find_coaxial_joint(
                    &spec.joints,
                    &joint_world_axes,
                    sp.position(),
                    sp.direction(),
                    0.025,
                ) {
                    RotationTarget::Node {
                        node: MechanicalNode::Joint { id: jid },
                        revs_per_unit: 1.0 / core::f64::consts::TAU,
                    }
                } else {
                    let sid = format!("sensor_shaft_{}", spec.shafts.len());
                    spec.shafts.push(ShaftSpec {
                        id: sid.clone(),
                        name: format!("{} Shaft", sp.name),
                        inertia_kg_m2: 0.0002,
                        damping_nm_s_per_rad: 0.0005,
                        stiction_nm: 0.002,
                    });
                    RotationTarget::Node {
                        node: MechanicalNode::Shaft { id: sid },
                        revs_per_unit: 1.0 / core::f64::consts::TAU,
                    }
                };
                (alloc_port(preferred_port)?, None, SensorKind::Rotation { target })
            }
            VexSensor::Optical => (alloc_port(preferred_port)?, None, SensorKind::Optical),
            VexSensor::Gps => (alloc_port(preferred_port)?, None, SensorKind::Gps),
            VexSensor::Vision => (alloc_port(preferred_port)?, None, SensorKind::Vision),
            VexSensor::Radio => (alloc_port(preferred_port)?, None, SensorKind::Radio),
            VexSensor::Bumper => (0, Some(((idx % 8) + 1) as u8), SensorKind::AdiBumper),
            VexSensor::Limit => (
                0,
                Some(((idx % 8) + 1) as u8),
                SensorKind::AdiLimit {
                    joint_id: None,
                    trigger_position: 0.0,
                },
            ),
        };
        let id = sanitize_ident(&format!("sensor_{idx}_{}", sp.name));
        if let Some((name, _)) = binding.filter(|(_, device)| device.port == port) {
            spec.device_bindings.insert(id.clone(), name.to_owned());
        }
        spec.sensors.push(SensorSpec {
            id,
            name: sp.name.clone(),
            port,
            adi_port,
            body_id: spec.bodies[sp.body].id.clone(),
            mount_m: pos(mount_in_body),
            mount_rpy_rad: rpy(mount_in_body),
            reversed: false,
            kind,
        });
    }

    // 11. Derive V5 Brain / Cortex LCD screen pose directly from the CAD Brain part.
    if let Some(bp) = scene
        .parts
        .iter()
        .find(|p| matches!(p.component, Component::Brain))
    {
        let b_inv = inverse(body_frames[bp.body]);
        let local = mul(b_inv, bp.pose);
        let mut axes = [
            (bp.size[0].abs().max(0.01), unit(rot(local, X))),
            (bp.size[1].abs().max(0.01), unit(rot(local, Y))),
            (bp.size[2].abs().max(0.01), unit(rot(local, Z))),
        ];
        axes.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));

        let mut right_axis = axes[0].1;
        let mut normal_axis = axes[2].1;
        // Prefer upward (+Z) or outward-from-chassis screen facing normal.
        let center_body = point(local, bp.center);
        let outward_dot = if normal_axis[2].abs() > 0.25 {
            normal_axis[2]
        } else {
            dot(normal_axis, center_body)
        };
        if outward_dot < 0.0 {
            normal_axis = scale(normal_axis, -1.0);
        }
        // Keep right_axis oriented consistently with robot +X when horizontal.
        if right_axis[0].abs() > 0.25 && right_axis[0] < 0.0 {
            right_axis = scale(right_axis, -1.0);
        }
        // Right-handed screen frame: right x down = -normal (screen +Y goes downward in 2D).
        let down_axis = unit(cross(right_axis, normal_axis));
        right_axis = unit(cross(normal_axis, down_axis));

        // The assembly can supply the housing bounds but often lacks an LCD face.
        // Fit the V5 panel to those bounds while retaining its pixel aspect ratio.
        let width_m = 0.095_f64.min(axes[0].0).min(2.0 * axes[1].0);
        let height_m = width_m / 2.0;
        let center_m = add(center_body, scale(normal_axis, axes[2].0 * 0.5 + 0.0005));

        spec.brain_screen = Some(BrainScreenSpec {
            body_id: spec.bodies[bp.body].id.clone(),
            center_m,
            right_axis,
            down_axis,
            normal_axis,
            width_m,
            height_m,
        });
    }

    // Provide a default centered start pose so any imported CAD robot can launch immediately.
    spec.start_poses.entry("default".into()).or_insert(StartPoseSpec {
        x_m: 0.0,
        y_m: 0.0,
        heading_rad: 0.0,
        field_id: Some("empty".into()),
        startup_touches: Vec::new(),
    });

    Ok(ImportReport {
        robot_name: spec.name.clone(),
        total_occurrences: scene.parts.len(),
        rigid_bodies: spec.bodies.len(),
        joints: spec.joints.len(),
        recognized_motors: spec.motors.len(),
        recognized_wheels: wheel_count,
        recognized_sensors: spec.sensors.len(),
        recognized_pneumatics: spec.pneumatics.cylinders.len(),
        inferred_transmissions: spec.connections.len(),
        warnings: scene.warnings.clone(),
    })
}

struct ShaftGraph {
    shafts: Vec<Vec<usize>>,
    part_to_shaft: BTreeMap<usize, usize>,
}

/// Group coaxial rotary components (shafts, gears, sprockets, wheels, rollers, cartridges).
fn build_coaxial_shafts(parts: &[Part]) -> ShaftGraph {
    let rotary: Vec<usize> = parts
        .iter()
        .enumerate()
        .filter(|(_, p)| {
            matches!(
                p.component,
                Component::Cartridge(_)
                    | Component::Wheel(..)
                    | Component::Roller(_)
                    | Component::Gear(_)
                    | Component::Sprocket(_)
                    | Component::Shaft
            )
        })
        .map(|(i, _)| i)
        .collect();

    let cos_tol = 6.0_f64.to_radians().cos();
    let rad_tol = 0.005;
    let mut visited = BTreeSet::new();
    let mut shafts = Vec::new();
    let mut part_to_shaft = BTreeMap::new();

    for &seed in &rotary {
        if !visited.insert(seed) {
            continue;
        }
        let mut group = vec![seed];
        let mut stack = vec![seed];
        while let Some(cur) = stack.pop() {
            let p1 = parts[cur].position();
            let a1 = parts[cur].direction();
            for &other in &rotary {
                if visited.contains(&other) {
                    continue;
                }
                let p2 = parts[other].position();
                let a2 = parts[other].direction();
                if dot(a1, a2).abs() < cos_tol {
                    continue;
                }
                let d = sub(p2, p1);
                let along = dot(d, a1);
                let perp = sub(d, scale(a1, along));
                // Never fuse two separate physical Shaft parts or two widely-spaced Wheels across a gap!
                let both_shafts = matches!(parts[cur].component, Component::Shaft)
                    && matches!(parts[other].component, Component::Shaft);
                let both_wheels = parts[cur].component.is_rotary_wheel()
                    && parts[other].component.is_rotary_wheel();
                let max_along = if both_shafts {
                    0.02
                } else if both_wheels {
                    0.06
                } else {
                    0.125
                };
                if norm(perp) <= rad_tol && along.abs() <= max_along {
                    visited.insert(other);
                    group.push(other);
                    stack.push(other);
                }
            }
        }
        let sid = shafts.len();
        for &pi in &group {
            part_to_shaft.insert(pi, sid);
        }
        shafts.push(group);
    }

    ShaftGraph {
        shafts,
        part_to_shaft,
    }
}

fn find_coaxial_shaft(
    graph: &ShaftGraph,
    parts: &[Part],
    origin: V,
    axis: V,
    rad_tol: f64,
    max_axial: f64,
) -> Option<usize> {
    let cos_tol = 8.0_f64.to_radians().cos();
    let mut best: Option<(usize, f64)> = None;
    for (s_idx, members) in graph.shafts.iter().enumerate() {
        for &pi in members {
            let p = &parts[pi];
            let a = p.direction();
            if dot(a, axis).abs() < cos_tol {
                continue;
            }
            let d = sub(origin, p.position());
            let along = dot(d, a).abs();
            let perp = norm(sub(d, scale(a, dot(d, a))));
            if perp <= rad_tol && along <= max_axial {
                let score = perp * 10.0 + along;
                if best.is_none_or(|(_, b)| score < b) {
                    best = Some((s_idx, score));
                }
            }
        }
    }
    best.map(|(s, _)| s)
}

fn find_coaxial_joint(
    joints: &[JointSpec],
    world_axes: &[Option<(V, V)>],
    origin: V,
    axis: V,
    rad_tol: f64,
) -> Option<String> {
    let cos_tol = 10.0_f64.to_radians().cos();
    let mut best: Option<(usize, f64)> = None;
    for (j_idx, j_ax) in world_axes.iter().enumerate() {
        let Some((anchor, j_dir)) = j_ax else {
            continue;
        };
        if dot(*j_dir, axis).abs() < cos_tol {
            continue;
        }
        let d = sub(origin, *anchor);
        let along = dot(d, *j_dir).abs();
        let perp = norm(sub(d, scale(*j_dir, dot(d, *j_dir))));
        if perp <= rad_tol && along <= 0.18 {
            let score = perp * 10.0 + along;
            if best.is_none_or(|(_, b)| score < b) {
                best = Some((j_idx, score));
            }
        }
    }
    best.map(|(i, _)| joints[i].id.clone())
}

fn resolve_mate_pair(
    scene: &Scene<'_>,
    f: &Feature<'_>,
    e1: &MateEntity,
    e2: &MateEntity,
) -> Option<(usize, usize)> {
    let k1 = [f.scope.as_slice(), e1.mated_occurrence.as_slice()].concat();
    let k2 = [f.scope.as_slice(), e2.mated_occurrence.as_slice()].concat();
    let p1 = scene.paths.get(&k1)?.clone().next()?;
    let p2 = scene.paths.get(&k2)?.clone().next()?;
    Some((p1, p2))
}

fn mate_anchor_and_axis(
    entity: &MateEntity,
    part: &Part,
    body_frame: Matrix,
    rebase: Matrix,
) -> (V, V) {
    let inv_body = inverse(body_frame);
    if let Some(cs) = &entity.mated_cs {
        let local_to_part = mul(part.pose, translate(cs.origin));
        let in_body = mul(inv_body, local_to_part);
        let axis_w = unit(rot(part.pose, cs.axis()));
        let axis_b = unit(rot(inv_body, axis_w));
        let _ = rebase;
        (pos(in_body), axis_b)
    } else {
        let in_body = mul(inv_body, part.pose);
        let axis_b = unit(rot(in_body, part.axis));
        (pos(in_body), axis_b)
    }
}

fn match_robot_yaml_device<'a>(
    robot: Option<&'a Robot>,
    kind: DeviceKind,
    part_name: &str,
) -> Option<(&'a str, &'a ozton_robot::Device)> {
    let robot = robot?;
    let part = format!("_{}_", sanitize_ident(part_name));
    let mut best = None;
    let mut best_score = 0;
    for (name, device) in robot.devices.iter().filter(|(_, device)| device.kind == kind) {
        let label = sanitize_ident(name);
        let matches_full_name = part.contains(&format!("_{label}_"));
        let matches_sensor_name = kind != DeviceKind::Motor
            && label
                .split('_')
                .filter(|word| word.len() >= 3 && !matches!(*word, "range" | "sensor" | "rot" | "enc"))
                .any(|word| part.split('_').any(|component| word == component));
        let score = if matches_full_name {
            3
        } else if matches_sensor_name {
            2
        } else if matches!(kind, DeviceKind::Inertial | DeviceKind::Radio) {
            1
        } else {
            continue;
        };
        match score.cmp(&best_score) {
            std::cmp::Ordering::Greater => {
                best = Some((name.as_str(), device));
                best_score = score;
            }
            std::cmp::Ordering::Equal => best = None,
            std::cmp::Ordering::Less => {}
        }
    }
    best
}

fn sanitize_ident(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        if c.is_ascii_alphanumeric() || c == '_' {
            out.push(c.to_ascii_lowercase());
        } else if !out.ends_with('_') {
            out.push('_');
        }
    }
    let trimmed = out.trim_matches('_').to_owned();
    if trimmed.is_empty() {
        "item".into()
    } else {
        trimmed
    }
}
