//! Exercise the same identities and mesh levels as the Robot viewport, without a GPU.
use std::{collections::BTreeMap, path::Path};

use ozton_simulator::RobotCadBundle;

use super::RobotModel;
use crate::workspaces::robot::object;

fn inventory(directory: &Path) -> BTreeMap<&'static str, usize> {
    let bundle = RobotCadBundle::load_from_dir(directory, None).unwrap();
    let spec = bundle.compile().unwrap();
    let model = RobotModel::load_sim(&spec, &bundle.meshes_path(), None).unwrap();
    if model
        .assembly
        .meshes
        .iter()
        .flatten()
        .any(|mesh| mesh.chain.is_some())
    {
        let world = ozton_simulator::PhysicsWorld::new(spec, "empty", (0., 0., 0.), 42).unwrap();
        check_chains(&model, world);
    }
    let parts = crate::workspaces::robot::sim_config::parts::Inventory::build(&model, &bundle);
    eprintln!(
        "{} parts, {} VEX, {} sheets",
        parts.total, parts.vex, parts.sheets
    );
    assert_eq!(parts.total, parts.vex + parts.sheets);
    for row in &parts.rows {
        assert!(
            row.product.is_some() || row.kind == "Clear sheet",
            "{}",
            row.label
        );
    }
    let wheels: usize = parts
        .rows
        .iter()
        .filter(|r| r.kind == "Wheel")
        .map(|r| r.count)
        .sum();
    assert_eq!(wheels, bundle.constraints.wheels.len());
    let mut counts = BTreeMap::new();
    let mut unknown = Vec::new();
    for (instance, fallback) in model.assembly.instances.iter().zip(model.label_kinds) {
        let kind = object::kind_with_fallback(Some(&bundle), &instance.path, fallback);
        *counts.entry(kind).or_default() += 1;
        if kind == "Unidentified" {
            unknown.push(&instance.label);
        }
        if kind == "Chain" {
            let mesh = model.assembly.meshes[instance.mesh].as_ref().unwrap();
            assert_eq!(mesh.gpu.level_triangles(), [35 * 184]);
        }
    }
    eprintln!("{} instances: {counts:?}", model.assembly.instances.len());
    assert!(unknown.is_empty(), "{unknown:?}");
    counts
}

fn check_chains(model: &RobotModel, mut world: ozton_simulator::PhysicsWorld) {
    use super::{rigid_transform, Quat, Vec3};
    let poses: BTreeMap<_, _> = world
        .body_poses()
        .into_iter()
        .map(|(k, v)| (k.to_owned(), v))
        .collect();
    assert_eq!(model.chains.len(), 2);
    // CAD Lab's intake motor is on smart port 5.
    let intake = &mut world.motors[4];
    intake.mode = ozton_simulator::MotorControlMode::Voltage;
    intake.target_voltage_mv = 9000;
    world.step(0.05, false);
    let running: BTreeMap<_, _> = world
        .body_poses()
        .into_iter()
        .map(|(id, pose)| (id.to_owned(), pose))
        .collect();
    for (&i, run) in &model.chains {
        let binding = model.bindings[i].as_ref().unwrap();
        let body = &poses[&binding.body_id];
        let carrier = rigid_transform(body.position_m, body.rotation_xyzw) * binding.local_mesh;
        let pins = |poses| {
            run.links(carrier, poses)
                .unwrap()
                .map(|m| m.w_axis.truncate())
                .collect::<Vec<_>>()
        };
        let rest = pins(&poses);
        assert_eq!(rest.len(), 35);
        let mut turned = poses.clone();
        let turn = Quat::from_axis_angle(
            carrier.transform_vector3(Vec3::Y).normalize(),
            std::f32::consts::TAU / 12.,
        );
        for (id, pose) in &mut turned {
            if *id != binding.body_id {
                pose.rotation_xyzw = (turn * Quat::from_array(pose.rotation_xyzw)).to_array();
            }
        }
        for (index, p) in pins(&turned).iter().enumerate() {
            assert!(p.distance(rest[(index + 1) % rest.len()]) < 1e-6);
        }
        let moving = &running[&binding.body_id];
        let moved = rigid_transform(moving.position_m, moving.rotation_xyzw) * binding.local_mesh;
        let first = run
            .links(moved, &running)
            .unwrap()
            .next()
            .unwrap()
            .w_axis
            .truncate();
        assert!(first.distance(rest[0]) > 0.001);
        // Flip the whole assembly. The shaft phase is unchanged, but
        // slack in the two spans should now hang in the opposite direction.
        let flip = Quat::from_rotation_x(std::f32::consts::PI);
        let mut flipped = poses.clone();
        for pose in flipped.values_mut() {
            pose.rotation_xyzw = (flip * Quat::from_array(pose.rotation_xyzw)).to_array();
        }
        let inverted = run
            .links(super::Mat4::from_quat(flip) * carrier, &flipped)
            .unwrap();
        let sag = inverted
            .zip(&rest)
            .map(|(link, p)| carrier.transform_vector3(link.w_axis.truncate() - *p).z)
            .fold(0.0_f32, f32::max);
        assert!(sag > 0.001);
    }
}

#[test]
fn drivetrain_inventory() {
    let counts = inventory(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/cad/robot.ozcad"),
    );
    assert_eq!(counts["Shaft collar"], 14);
    assert_eq!(counts["Clear sheet"], 2);
}

#[test]
#[ignore = "requires the external CAD Lab assembly in OZTON_CAD_LAB_BUNDLE"]
fn cad_lab_inventory() {
    let counts = inventory(Path::new(
        &std::env::var_os("OZTON_CAD_LAB_BUNDLE").unwrap(),
    ));
    assert_eq!(counts["Shaft collar"], 17);
    assert_eq!(counts["VersaHex adapter"], 14);
    assert_eq!(counts["Clear sheet"], 3);
    assert_eq!(counts["Chain"], 2);
    assert_eq!(counts["Sprocket"], 6);
}
