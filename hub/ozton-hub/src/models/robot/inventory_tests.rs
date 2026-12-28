//! Exercise the same identities and mesh levels as the Robot viewport, without a GPU.
use std::{collections::BTreeMap, path::Path};

use ozton_sim_core::RobotCadBundle;

use super::RobotModel;
use crate::workspaces::robot::object;

fn inventory(directory: &Path) -> BTreeMap<&'static str, usize> {
    let bundle = RobotCadBundle::load_from_dir(directory, None).unwrap();
    let model =
        RobotModel::load_sim(&bundle.compile().unwrap(), &bundle.meshes_path(), None).unwrap();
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
    assert_eq!(counts["VersaHex hub"], 14);
    assert_eq!(counts["Clear sheet"], 3);
    assert_eq!(counts["Chain"], 2);
    assert_eq!(counts["Sprocket"], 6);
}
