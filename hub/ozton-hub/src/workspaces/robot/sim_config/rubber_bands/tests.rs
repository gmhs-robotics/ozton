use super::*;

#[test]
fn unapplied_band_changes_require_a_decision_before_leaving() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/cad/robot.ozcad");
    let mut bundle = RobotCadBundle::load_from_dir(&dir, None).unwrap();
    let spec = RubberBandSpec::new(RubberBandModel::OfficeDepot64Crepe, 1, 1);
    let band = RubberBand::from_spec(["A".into(), "B".into()], spec);
    bundle
        .overrides
        .components
        .rubber_bands
        .insert("test".into(), band.clone());
    let mut panel = super::super::SimConfigPanel {
        bundle: Some(bundle),
        ..Default::default()
    };
    panel.select_rubber_band("test");
    assert!(!panel.has_changes());
    panel.band_editor.draft.as_mut().unwrap().1.anchors[1] = "C".into();
    assert_eq!(panel.modified_band(), Some("test"));
    assert!(panel.has_changes());
    assert!(!panel.import_enabled(super::super::ImportCommand::Reload));
    panel.band_editor.draft = None;
    assert!(!panel.has_changes());
    assert_eq!(panel.selected_band("test"), Some(&band));
}
