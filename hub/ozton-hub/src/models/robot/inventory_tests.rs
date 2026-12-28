//! Exercise the same identities and mesh levels as the Robot viewport, without a GPU.
use std::{collections::BTreeMap, path::Path};

use ozton_sim_core::RobotCadBundle;

use super::RobotModel;
use crate::workspaces::robot::object;

fn inventory(directory: &Path) -> BTreeMap<&'static str, usize> {
    let bundle = RobotCadBundle::load_from_dir(directory, None).unwrap();
    let spec = bundle.compile().unwrap();
    let model = RobotModel::load_sim(&spec, &bundle.meshes_path(), None).unwrap();
    let mut counts = BTreeMap::new();
    let mut unknown = Vec::new();
    for (instance, fallback) in model.assembly.instances.iter().zip(model.label_kinds) {
        let kind = object::kind_with_fallback(Some(&bundle), &instance.path, fallback);
        *counts.entry(kind).or_default() += 1;
        if kind == "Unidentified" {
            unknown.push(&instance.label);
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

