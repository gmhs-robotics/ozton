use super::{workflow::reroute, Cable};
use crate::workspaces::robot::sim_config::SimConfigPanel;
#[test]
fn redraw_keeps_the_cut_length_but_replaces_the_route() {
    let old = Cable {
        length_m: 0.28,
        winch: Some(Default::default()),
        start: "A".into(),
        ..Default::default()
    };
    let new = Cable {
        start: "B".into(),
        length_m: 0.4,
        ..Default::default()
    };
    let result = reroute(&old, new);
    assert_eq!(result.start, "B");
    assert_eq!(result.length_m, old.length_m);
    assert!(result.winch.is_none());
}

#[test]
fn replacing_and_cancelling_do_not_duplicate_or_mutate_saved_strings() {
    use ozton_robot_model::{CadConnector, RobotCadBundle};
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/cad/robot.ozcad");
    let mut bundle = RobotCadBundle::load_from_dir(&path, None).unwrap();
    for (name, x) in [("A", 0.), ("B", 0.2), ("C", 0.3)] {
        bundle.constraints.connectors.push(CadConnector {
            id: name.into(),
            name: name.into(),
            owner: "frame".into(),
            body_id: "chassis".into(),
            position_body_m: [x, 0., 0.5],
        });
    }
    let old = Cable {
        selected_only: true,
        start: "A".into(),
        end: "B".into(),
        length_m: 0.2,
        ..Default::default()
    };
    bundle
        .overrides
        .components
        .cables
        .insert("Lift".into(), old.clone());
    let mut panel = SimConfigPanel::default();
    panel.set_bundle(bundle);
    let new = Cable {
        end: "C".into(),
        length_m: 0.3,
        ..old.clone()
    };
    for apply in [false, true] {
        panel.edit_string("Lift");
        assert!(!panel.has_changes());
        panel.finish_string(new.clone(), true).unwrap();
        assert!(panel.has_changes());
        assert_eq!(panel.draft_string().unwrap().0, "Lift");
        assert_eq!(
            panel.bundle().unwrap().overrides.components.cables["Lift"],
            old
        );
        if apply {
            panel
                .cable_editor
                .draft
                .take()
                .unwrap()
                .commit(panel.bundle.as_mut().unwrap(), false);
        } else {
            panel.close_route();
            assert!(!panel.has_changes());
        }
    }
    let spec = panel.bundle().unwrap().compile().unwrap();
    assert_eq!(spec.components.cables.len(), 1);
    assert_eq!(spec.components.cables["Lift"].end, "C");
    assert_eq!(spec.components.cables["Lift"].length_m, 0.2);
}
