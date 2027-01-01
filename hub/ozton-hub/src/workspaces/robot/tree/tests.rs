use ozton_robot_model::RobotCadBundle;

use super::*;
use crate::models::robot::RobotModel;

#[test]
fn exported_assembly_and_viewport_share_occurrences() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/robot.ozton");
    let bundle = RobotCadBundle::load_file(&dir, None).unwrap();
    let robot =
        RobotModel::load_sim(&bundle.compile().unwrap(), &bundle.meshes_path(), None).unwrap();
    let model = robot.hierarchy();
    let mut state = State::default();
    state.open.extend((0..model.nodes.len()).map(Branch::Cad));
    let rows = state.rows(Some(model), &bundle, &[]);
    assert!(rows.iter().any(|r| matches!(r.item, Item::Feature(..))));
    assert!(rows
        .iter()
        .all(|r| r.depth > 0 || !matches!(r.item, Item::Feature(..))));
    let mut parts = HashSet::new();
    for row in &rows {
        if let Item::Part(index) = row.item {
            let part = model.nodes[index].part.unwrap();
            assert!(parts.insert(part));
            assert!(robot.part_at(part).is_some());
        }
    }
    assert!(!parts.is_empty());
    for (part, (path, _, _)) in robot.cad_parts().enumerate() {
        assert!(parts.remove(&part));
        let index = model.by_occurrence[path];
        assert_eq!(model.nodes[index].part, Some(part));
    }
    assert!(parts.is_empty());

    let leaf = rows
        .iter()
        .filter(|r| matches!(r.item, Item::Part(_)))
        .max_by_key(|r| r.depth)
        .unwrap();
    assert!(leaf.depth > 0);
    state.open.clear();
    state.reveal(&leaf.item, Some(model), &bundle);
    assert!(state
        .rows(Some(model), &bundle, &[])
        .iter()
        .any(|r| r.item == leaf.item));
    state.open.clear();
    state.query = leaf.name.to_uppercase();
    let results = state.rows(Some(model), &bundle, &[]);
    assert!(results
        .iter()
        .any(|r| r.item == leaf.item && r.depth == leaf.depth));
    state.query = "missing assembly XYZ987".into();
    assert!(state.rows(Some(model), &bundle, &[]).is_empty());
}
