//! Joint synthesis from Onshape mates, automatic mechanical connection inference
//! (coaxial shafts, spur gear meshes, chain/sprocket loops, mate relations),
//! drivetrain/mechanism/sensor binding, and optional `robot.yaml` port synchronization.

use std::collections::{BTreeMap, BTreeSet};

use ozton_robot::{DeviceKind, Robot};
use ozton_sim_core::{
    IntakeSpec, JointKind, JointSpec, MotorGearset, MotorInputSpec, PneumaticCylinderSpec,
    PneumaticSystemSpec, RotationTarget, SensorKind, SensorSpec, SimRobotSpec, TransmissionKind,
    TransmissionSpec, TransmissionTarget, WheelKind, WheelSpec,
};

use crate::{
    assembly::{MateEntity, OnshapeAssembly},
    math::*,
    traversal::{Feature, Part, Scene},
    vex_catalog::{Component, Sensor as VexSensor, Wheel as VexWheel, PITCH_RADIUS_PER_TOOTH},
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

    // Reserve ports from robot.yaml so auto-allocated ports never steal them.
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
            return Err(crate::ImportError::Invalid("no free V5 smart ports remaining".into()));
        }
        let p = next_port;
        allocated_ports.insert(p);
        next_port = next_port.saturating_add(1);
        Ok(p)
    };

    // 1. Convert non-fastened Onshape mates between distinct rigid bodies into JointSpec.
    for f in &scene.features {
        let kind = f.kind();
        if !matches!(
            kind.as_str(),
            "REVOLUTE" | "SLIDER" | "CYLINDRICAL" | "BALL" | "PIN_SLOT" | "PINSLOT" | "PLANAR" | "PARALLEL"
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
        // Prefer lower body index (0 = chassis) as parent.
        let (parent_b, child_b, e_parent, e_child, p_part, c_part) = if b1 < b2 {
            (b1, b2, &entities[0], &entities[1], p_idx, c_idx)
        } else {
            (b2, b1, &entities[1], &entities[0], c_idx, p_idx)
        };
        let parent_pose = body_frames[parent_b];
        let child_pose = body_frames[child_b];
        let (parent_anchor, axis_parent) =
            mate_anchor_and_axis(e_parent, &scene.parts[p_part], parent_pose, rebase);
        let (child_anchor, _) =
            mate_anchor_and_axis(e_child, &scene.parts[c_part], child_pose, rebase);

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

        let joint_id = if f.data.name.trim().is_empty() {
            format!("joint_{}", spec.joints.len())
        } else {
            sanitize_ident(&f.data.name)
        };
        mate_to_joint.insert(f.id(), joint_id.clone());
        if !f.data.id.is_empty() {
            mate_to_joint.insert(f.data.id.clone(), joint_id.clone());
        }
        spec.joints.push(JointSpec {
            id: joint_id,
            name: if f.data.name.is_empty() {
                format!("{kind} joint")
            } else {
                f.data.name.clone()
            },
            parent_body: spec.bodies[parent_b].id.clone(),
            child_body: spec.bodies[child_b].id.clone(),
            kind: joint_kind,
            parent_anchor_m: parent_anchor,
            child_anchor_m: child_anchor,
            damping: if matches!(kind.as_str(), "SLIDER") { 5.0 } else { 0.5 },
            stiffness: 0.0,
            home_position: 0.0,
        });
    }

    // 2. Parse explicit Onshape mate relations (GEAR, RACK_AND_PINION, SCREW, LINEAR).
    let mut relation_ratios: BTreeMap<String, (TransmissionKind, f64)> = BTreeMap::new();
    for f in &scene.features {
        let kind = f.kind();
        let rel = &f.data.feature_data.relation;
        if !matches!(
            kind.as_str(),
            "GEAR" | "RACK_AND_PINION" | "RACKANDPINION" | "SCREW" | "LINEAR"
        ) {
            continue;
        }
        let ratio = rel.ratio.unwrap_or(1.0);
        let sign = if rel.reverse_direction { -1.0 } else { 1.0 };
        let tx_kind = match kind.as_str() {
            "RACK_AND_PINION" | "RACKANDPINION" => TransmissionKind::RackAndPinion {
                pitch_radius_m: rel.distance_per_revolution.unwrap_or(0.08) / core::f64::consts::TAU,
            },
            _ => TransmissionKind::GearTrain,
        };
        for m in &rel.mates {
            if let Some(jid) = mate_to_joint.get(m.id()) {
                relation_ratios.insert(jid.clone(), (tx_kind, ratio * sign));
            }
        }
    }

    // 3. Automatic VEX mechanical connection inference:
    //    - Coaxial shaft clustering (parallel axes within 5 deg + radial offset < 4 mm)
    //    - Spur gear mesh detection (center distance ≈ pitch_r1 + pitch_r2 within 3 mm -> ratio N1/N2)
    //    - Chain/sprocket loop detection (coplanar parallel sprockets -> ratio T1/T2)
    let shaft_groups = build_coaxial_shafts(&scene.parts);
    let gear_edges = infer_gear_and_chain_meshes(&scene.parts, &shaft_groups);

    // Collect recognized components.
    let mut wheel_indices = Vec::new();
    let mut motor_indices = Vec::new();
    let mut intake_indices = Vec::new();
    let mut sensor_indices = Vec::new();
    let mut cylinder_indices = Vec::new();
    let mut has_reservoir = false;

    for (i, p) in scene.parts.iter().enumerate() {
        match p.component {
            Component::Wheel(..) => wheel_indices.push(i),
            Component::Motor(_) => motor_indices.push(i),
            Component::Intake(_) => intake_indices.push(i),
            Component::Sensor(_) => sensor_indices.push(i),
            Component::Cylinder(_) => cylinder_indices.push(i),
            Component::Reservoir => has_reservoir = true,
            _ => {}
        }
    }

    // Upgrade motor gearsets when a Cartridge part is coaxial with a Motor!
    let mut motor_gearsets: BTreeMap<usize, MotorGearset> = BTreeMap::new();
    for &mi in &motor_indices {
        let mut gs = match scene.parts[mi].component {
            Component::Motor(g) => g,
            _ => MotorGearset::Green,
        };
        if let Some(&sg) = shaft_groups.part_to_shaft.get(&mi) {
            for &peer in &shaft_groups.shafts[sg] {
                if let Component::Cartridge(cg) = scene.parts[peer].component {
                    gs = cg;
                }
            }
        }
        motor_gearsets.insert(mi, gs);
    }

    // 4. Classify drivetrain wheels & wheel groups (tank vs mecanum/holonomic).
    let has_mecanum = wheel_indices
        .iter()
        .any(|&i| matches!(scene.parts[i].component, Component::Wheel(VexWheel::Mecanum, _)));
    let mut wheel_group_by_part: BTreeMap<usize, String> = BTreeMap::new();

    for (idx, &wi) in wheel_indices.iter().enumerate() {
        let p = &scene.parts[wi];
        let pos_w = p.position();
        let Component::Wheel(wkind, radius) = p.component else {
            continue;
        };
        let ax = p.direction();
        // Rolling direction is perpendicular to wheel axle in XY plane (pointing forward +Y).
        let mut drive_xy = [ax[1], -ax[0]];
        let d_len = drive_xy[0].hypot(drive_xy[1]);
        if d_len > 1e-4 {
            drive_xy = [drive_xy[0] / d_len, drive_xy[1] / d_len];
            if drive_xy[1] < -0.1 {
                drive_xy = [-drive_xy[0], -drive_xy[1]];
            }
        } else {
            drive_xy = [0.0, 1.0];
        }

        let (group, kind) = if wkind == VexWheel::Tracking {
            ("tracking".to_owned(), WheelKind::Tracking)
        } else if has_mecanum || wkind == VexWheel::Mecanum {
            let side = if pos_w[0] < 0.0 { "l" } else { "r" };
            let end = if pos_w[1] >= 0.0 { "f" } else { "r" };
            let sign = if (pos_w[0] < 0.0) ^ (pos_w[1] >= 0.0) {
                1.0
            } else {
                -1.0
            };
            (
                format!("{end}{side}"),
                WheelKind::Mecanum {
                    roller_angle_rad: sign * core::f64::consts::FRAC_PI_4,
                },
            )
        } else {
            let group = if pos_w[0] < 0.0 { "left" } else { "right" }.to_owned();
            let kind = match wkind {
                VexWheel::Traction => WheelKind::Traction,
                _ => WheelKind::Omni,
            };
            (group, kind)
        };

        wheel_group_by_part.insert(wi, group.clone());
        spec.wheels.push(WheelSpec {
            id: format!("wheel_{idx}"),
            group,
            kind,
            position_m: pos_w,
            drive_axis_xy: drive_xy,
            radius_m: radius,
            width_m: p.size.into_iter().fold(f64::INFINITY, f64::min).clamp(0.015, 0.05),
            mu_long: None,
            mu_lat: None,
            load_share: 1.0,
        });
    }

    // 5. Bind motors to wheel groups, joints, or intakes using shaft/gear-mesh graph + proximity.
    let mut group_motors: BTreeMap<String, (TransmissionKind, Vec<MotorInputSpec>)> = BTreeMap::new();
    let mut joint_motors: BTreeMap<String, (TransmissionKind, Vec<MotorInputSpec>)> = BTreeMap::new();
    let mut intake_motor_ports: Vec<u8> = Vec::new();

    for &mi in &motor_indices {
        let mp = &scene.parts[mi];
        let gearset = motor_gearsets[&mi];
        let (preferred_port, yaml_reversed) = match_robot_yaml_motor(robot_yaml, &mp.name);
        let port = alloc_port(preferred_port)?;
        let reversed = yaml_reversed.unwrap_or(mp.position()[0] < 0.0);

        // Traverse gear/chain graph from this motor's shaft to find driven wheel/joint/intake + exact ratio!
        let reached = traverse_drivetrain_graph(&shaft_groups, &gear_edges, mi);

        if let Some((wi, ratio, tx_kind)) = reached
            .iter()
            .filter_map(|&(pi, ratio, kind)| {
                wheel_group_by_part
                    .get(&pi)
                    .filter(|g| g.as_str() != "tracking")
                    .map(|_| (pi, ratio, kind))
            })
            .next()
        {
            let group = wheel_group_by_part[&wi].clone();
            let entry = group_motors
                .entry(group)
                .or_insert_with(|| (tx_kind, Vec::new()));
            entry.1.push(MotorInputSpec {
                port,
                gearset,
                ratio_out_per_motor: ratio.abs().max(0.05),
                reversed,
            });
            continue;
        }

        if reached
            .iter()
            .any(|&(pi, _, _)| matches!(scene.parts[pi].component, Component::Intake(_)))
            || mp.name.to_ascii_lowercase().contains("intake")
            || mp.name.to_ascii_lowercase().contains("roller")
        {
            intake_motor_ports.push(port);
            spec.transmissions.push(TransmissionSpec {
                id: format!("intake_motor_{port}"),
                name: mp.name.clone(),
                kind: TransmissionKind::Direct,
                motors: vec![MotorInputSpec {
                    port,
                    gearset,
                    ratio_out_per_motor: 1.0,
                    reversed,
                }],
                target: TransmissionTarget::IntakeRoller {
                    intake_id: "intake_0".into(),
                },
                efficiency: 0.90,
                stiction_nm: 0.005,
                reflected_inertia: 0.0002,
            });
            continue;
        }

        // Check if this motor drives a non-chassis joint body (by shaft reach or body/name match).
        let target_joint = reached
            .iter()
            .find_map(|&(pi, ratio, kind)| {
                let bid = &spec.bodies[scene.parts[pi].body].id;
                spec.joints
                    .iter()
                    .find(|j| &j.child_body == bid)
                    .map(|j| (j.id.clone(), ratio, kind))
            })
            .or_else(|| {
                let lower = mp.name.to_ascii_lowercase();
                spec.joints
                    .iter()
                    .find(|j| {
                        let jl = j.name.to_ascii_lowercase();
                        (lower.contains("lift") && jl.contains("lift"))
                            || (lower.contains("arm") && jl.contains("arm"))
                            || (lower.contains("pivot") && jl.contains("pivot"))
                    })
                    .map(|j| {
                        let (k, r) = relation_ratios
                            .get(&j.id)
                            .copied()
                            .unwrap_or((TransmissionKind::GearTrain, 1.0));
                        (j.id.clone(), r, k)
                    })
            });

        if let Some((jid, ratio, tx_kind)) = target_joint {
            let entry = joint_motors
                .entry(jid)
                .or_insert_with(|| (tx_kind, Vec::new()));
            entry.1.push(MotorInputSpec {
                port,
                gearset,
                ratio_out_per_motor: ratio.abs().max(0.05),
                reversed,
            });
        } else {
            // Fallback: associate unlinked lower-chassis motor with nearest wheel group.
            let mpos = mp.position();
            if let Some(&nearest_w) = wheel_indices.iter()
                .filter(|wi| wheel_group_by_part.get(wi).is_some_and(|g| g != "tracking"))
                .min_by(|&&a, &&b| {
                norm(sub(scene.parts[a].position(), mpos))
                    .total_cmp(&norm(sub(scene.parts[b].position(), mpos)))
            }) && let Some(group) = wheel_group_by_part.get(&nearest_w)
                && group != "tracking"
            {
                let entry = group_motors
                    .entry(group.clone())
                    .or_insert_with(|| (TransmissionKind::GearTrain, Vec::new()));
                entry.1.push(MotorInputSpec {
                    port,
                    gearset,
                    ratio_out_per_motor: 1.0,
                    reversed,
                });
             } else {
                // Keep unlinked motors addressable even on a mechanism-only assembly.
                spec.transmissions.push(TransmissionSpec {
                    id: format!("aux_{port}"),
                    name: mp.name.clone(),
                    kind: TransmissionKind::Direct,
                    motors: vec![MotorInputSpec { port, gearset, ratio_out_per_motor: 1.0, reversed }],
                    target: TransmissionTarget::Auxiliary,
                    efficiency: 0.90,
                    stiction_nm: 0.005,
                    reflected_inertia: 0.0002,
                });
            }
        }
    }

    for (group, (kind, motors)) in group_motors {
        spec.transmissions.push(TransmissionSpec {
            id: format!("drive_{group}"),
            name: format!("Drive {group}"),
            kind,
            motors,
            target: TransmissionTarget::WheelGroup { group },
            efficiency: 0.84,
            stiction_nm: 0.025,
            reflected_inertia: 0.0028,
        });
    }

    for (joint_id, (kind, motors)) in joint_motors {
        let is_prismatic = spec
            .joints
            .iter()
            .find(|j| j.id == joint_id)
            .is_some_and(|j| matches!(j.kind, JointKind::Prismatic { .. }));
        spec.transmissions.push(TransmissionSpec {
            id: format!("tx_{joint_id}"),
            name: format!("{joint_id} drive"),
            kind,
            motors,
            target: TransmissionTarget::Joint {
                joint_id,
                units_per_out_rev: if is_prismatic {
                    0.10
                } else {
                    core::f64::consts::TAU
                },
            },
            efficiency: 0.85,
            stiction_nm: 0.01,
            reflected_inertia: 0.0005,
        });
    }

    // 6. Synthesize intake roller zones from recognized flex/intake wheels.
    if !intake_indices.is_empty() || !intake_motor_ports.is_empty() {
        let center = if !intake_indices.is_empty() {
            let sum = intake_indices
                .iter()
                .fold([0.0; 3], |acc, &i| add(acc, scene.parts[i].position()));
            scale(sum, 1.0 / intake_indices.len() as f64)
        } else {
            [0.0, spec.footprint.front_m + 0.02, 0.08]
        };
        let radius = intake_indices
            .first()
            .and_then(|&i| match scene.parts[i].component {
                Component::Intake(r) => Some(r),
                _ => None,
            })
            .unwrap_or(0.025);
        spec.intakes.push(IntakeSpec {
            id: "intake_0".into(),
            name: "Imported Intake".into(),
            body_id: "chassis".into(),
            local_center_m: center,
            half_extents_m: [0.09, 0.06, 0.08],
            intake_dir_local: [0.0, -1.0, 0.2],
            roller_radius_m: radius,
            tangential_force_n: 14.0,
            capture_capacity: 2,
            motor_ports: intake_motor_ports,
        });
    }

    // 7. Synthesize pneumatics from recognized cylinders & air tanks.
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
                .find(|j| matches!(j.kind, JointKind::Prismatic { .. }) && j.child_body == spec.bodies[cp.body].id)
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

    // 8. Synthesize sensors & extract mounts in chassis coordinates.
    for (idx, &si) in sensor_indices.iter().enumerate() {
        let sp = &scene.parts[si];
        let Component::Sensor(sk) = sp.component else {
            continue;
        };
        let (preferred_port, yaml_rev) = match_robot_yaml_sensor(robot_yaml, sk, &sp.name);
        let mount_m = sp.position();
        let mount_rpy = rpy(sp.pose);
        let (port, adi_port, kind) = match sk {
            VexSensor::Imu => (alloc_port(preferred_port)?, None, SensorKind::Imu),
            VexSensor::Distance => (alloc_port(preferred_port)?, None, SensorKind::Distance),
            VexSensor::Rotation => {
                let (s, c) = mount_rpy[2].sin_cos();
                (
                    alloc_port(preferred_port)?,
                    None,
                    SensorKind::Rotation {
                        target: RotationTarget::TrackingWheel {
                            axis_xy: [-s, c],
                            wheel_diameter_m: 2.0 * ozton_sim_core::spec::INCH_M,
                        },
                    },
                )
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
        spec.sensors.push(SensorSpec {
            id: sanitize_ident(&format!("{}_{idx}", sp.name)),
            name: sp.name.clone(),
            port,
            adi_port,
            body_id: spec.bodies[sp.body].id.clone(),
            mount_m,
            mount_rpy_rad: mount_rpy,
            reversed: yaml_rev.unwrap_or(false),
            kind,
        });
    }

    // Ensure any additional devices from robot.yaml not found in CAD are preserved cleanly.
    if let Some(ry) = robot_yaml {
        merge_missing_robot_yaml_sensors(ry, spec);
    }

    Ok(ImportReport {
        robot_name: spec.name.clone(),
        total_occurrences: scene.parts.len(),
        rigid_bodies: spec.bodies.len(),
        joints: spec.joints.len(),
        recognized_motors: motor_indices.len(),
        recognized_wheels: wheel_indices.len(),
        recognized_sensors: spec.sensors.len(),
        recognized_pneumatics: spec.pneumatics.cylinders.len(),
        inferred_transmissions: spec.transmissions.len(),
        warnings: scene.warnings.clone(),
    })
}

struct ShaftGraph {
    shafts: Vec<Vec<usize>>,
    part_to_shaft: BTreeMap<usize, usize>,
}

/// Group parts whose rotational axes are parallel (<= 5°) and radially coaxial (<= 4 mm).
fn build_coaxial_shafts(parts: &[Part]) -> ShaftGraph {
    let rotary: Vec<usize> = parts
        .iter()
        .enumerate()
        .filter(|(_, p)| {
            matches!(
                p.component,
                Component::Motor(_)
                    | Component::Cartridge(_)
                    | Component::Wheel(..)
                    | Component::Intake(_)
                    | Component::Gear(_)
                    | Component::Sprocket(_)
                    | Component::Shaft
            )
        })
        .map(|(i, _)| i)
        .collect();

    let cos_tol = 5.0_f64.to_radians().cos();
    let rad_tol = 0.004;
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
                if norm(perp) <= rad_tol && along.abs() <= 0.28 {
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

/// Detect spur gear meshes (`center_dist ≈ r1 + r2 ± 3 mm`) and chain/sprocket loops between shafts.
fn infer_gear_and_chain_meshes(
    parts: &[Part],
    graph: &ShaftGraph,
) -> Vec<(usize, usize, f64, TransmissionKind)> {
    let mut edges = Vec::new();
    let cos_tol = 5.0_f64.to_radians().cos();

    for i in 0..parts.len() {
        let Some(&si) = graph.part_to_shaft.get(&i) else {
            continue;
        };
        let (pi, ai) = (parts[i].position(), parts[i].direction());
        for j in (i + 1)..parts.len() {
            let Some(&sj) = graph.part_to_shaft.get(&j) else {
                continue;
            };
            if si == sj {
                continue;
            }
            let (pj, aj) = (parts[j].position(), parts[j].direction());
            if dot(ai, aj).abs() < cos_tol {
                continue;
            }
            let d = sub(pj, pi);
            let axial_offset = dot(d, ai).abs();
            let radial_dist = norm(sub(d, scale(ai, dot(d, ai))));

            match (parts[i].component, parts[j].component) {
                (Component::Gear(t1), Component::Gear(t2)) if axial_offset <= 0.015 => {
                    let expected = (f64::from(t1) + f64::from(t2)) * PITCH_RADIUS_PER_TOOTH;
                    if (radial_dist - expected).abs() <= 0.0035 {
                        // Ratio out_per_in when driving i -> j is t1 / t2.
                        edges.push((si, sj, f64::from(t1) / f64::from(t2), TransmissionKind::GearTrain));
                        edges.push((sj, si, f64::from(t2) / f64::from(t1), TransmissionKind::GearTrain));
                    }
                }
                (Component::Sprocket(t1), Component::Sprocket(t2))
                    if axial_offset <= 0.012 && (0.02..=0.35).contains(&radial_dist) =>
                {
                    edges.push((si, sj, f64::from(t1) / f64::from(t2), TransmissionKind::ChainSprocket));
                    edges.push((sj, si, f64::from(t2) / f64::from(t1), TransmissionKind::ChainSprocket));
                }
                _ => {}
            }
        }
    }
    edges
}

fn traverse_drivetrain_graph(
    graph: &ShaftGraph,
    edges: &[(usize, usize, f64, TransmissionKind)],
    motor_part: usize,
) -> Vec<(usize, f64, TransmissionKind)> {
    let Some(&start_shaft) = graph.part_to_shaft.get(&motor_part) else {
        return Vec::new();
    };
    let mut visited = BTreeSet::new();
    let mut queue = std::collections::VecDeque::new();
    visited.insert(start_shaft);
    queue.push_back((start_shaft, 1.0, TransmissionKind::Direct));

    let mut reached_parts = Vec::new();
    while let Some((shaft, ratio, kind)) = queue.pop_front() {
        for &pi in &graph.shafts[shaft] {
            if pi != motor_part {
                reached_parts.push((pi, ratio, kind));
            }
        }
        for &(from, to, edge_ratio, edge_kind) in edges {
            if from == shaft && visited.insert(to) {
                queue.push_back((to, ratio * edge_ratio, edge_kind));
            }
        }
    }
    reached_parts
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

fn match_robot_yaml_motor(robot: Option<&Robot>, part_name: &str) -> (Option<u8>, Option<bool>) {
    let Some(r) = robot else {
        return (None, None);
    };
    let lower = part_name.to_ascii_lowercase();
    for (k, dev) in &r.devices {
        if dev.kind == DeviceKind::Motor && lower.contains(&k.to_ascii_lowercase()) {
            return (Some(dev.port), Some(dev.reversed));
        }
    }
    (None, None)
}

fn match_robot_yaml_sensor(
    robot: Option<&Robot>,
    kind: VexSensor,
    part_name: &str,
) -> (Option<u8>, Option<bool>) {
    let Some(r) = robot else {
        return (None, None);
    };
    let dk = match kind {
        VexSensor::Imu => DeviceKind::Inertial,
        VexSensor::Distance => DeviceKind::Distance,
        VexSensor::Rotation => DeviceKind::Rotation,
        VexSensor::Radio => DeviceKind::Radio,
        _ => return (None, None),
    };
    let lower = part_name.to_ascii_lowercase();
    if let Some((_, dev)) = r
        .devices
        .iter()
        .find(|(k, d)| d.kind == dk && lower.contains(&k.to_ascii_lowercase()))
    {
        return (Some(dev.port), Some(dev.reversed));
    }
    if matches!(dk, DeviceKind::Inertial | DeviceKind::Radio)
        && let Some((_, dev)) = r.devices.iter().find(|(_, d)| d.kind == dk)
    {
        return (Some(dev.port), Some(dev.reversed));
    }
    (None, None)
}

fn merge_missing_robot_yaml_sensors(ry: &Robot, spec: &mut SimRobotSpec) {
    let existing_ports: BTreeSet<u8> = spec.sensors.iter().map(|s| s.port).collect();
    let inferred = SimRobotSpec::from_robot_yaml(ry);
    spec.sensors.extend(inferred.sensors.into_iter().filter(|s| !existing_ports.contains(&s.port)));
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
