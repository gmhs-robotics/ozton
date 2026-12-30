use ozton_simulator::games::ProjectGame;

use super::*;

#[test]
fn placements_never_define_callbacks() {
    let entries = parse("Blue Tower\tmatch\tblue\tright\n").unwrap();
    let names = [
        "Blue Tower",
        "Blue Fit",
        "Blue Carry",
        "Blue Rim",
        "default",
        "Characterize",
    ];
    let mut spec: SimRobotSpec = serde_json::from_value(json!({"name":"fixture"})).unwrap();
    for (index, name) in names.iter().enumerate() {
        spec.start_poses.insert(
            (*name).into(),
            serde_json::from_value(json!({"x_m":index as f64/10., "y_m":0.1,"heading_rad":0.}))
                .unwrap(),
        );
    }
    let mut route = Route {
        label: "Blue Tower".into(),
        field: "override_match".into(),
        placement: None,
        binding: Some(entries[0].binding.clone()),
        pose: None,
    };
    for (index, name) in names.iter().enumerate() {
        route.placement = Some((*name).into());
        route.pose = None;
        route
            .resolve(ProjectGame::default(), &spec, &entries)
            .unwrap();
        assert_eq!(route.pose, Some([index as f64 / 10., 0.1, 0.]));
        let mut settings = Settings::default();
        let mut cmd = Command::new("sim");
        route.configure(&mut settings, &mut cmd);
        assert_eq!(settings.get("OZTON_SIM_PLACEMENT"), Some(*name));
        assert_eq!(settings.get("OZTON_SIM_FIELD"), Some("override_match"));
        assert_eq!(
            cmd.get_args().collect::<Vec<_>>(),
            ["--ozton-route", "Blue Tower", "match\tblue\tright"]
        );
    }
    route.pose = Some([0.9, 0.9, 0.]);
    route
        .resolve(ProjectGame::default(), &spec, &entries)
        .unwrap();
    assert_eq!(route.pose, Some([0.9, 0.9, 0.]));
    route.label = "Blue Fit".into();
    assert!(
        route
            .resolve(ProjectGame::default(), &spec, &entries)
            .is_err()
    );
    route.binding = None;
    route.resolve(ProjectGame::default(), &spec, &[]).unwrap();
}

#[test]
fn invalid_catalog_is_not_a_partial_success() {
    let line = "Blue Tower\tmatch\tblue\tright\n";
    assert!(parse(&line.repeat(2)).is_err());
    assert!(parse(&format!("{line}invalid")).is_err());
}

#[test]
fn omitted_selection_never_picks_between_labels() {
    let bindings = parse("A\tmatch\tblue\tright\nA\tmatch\tblue\tleft\n").unwrap();
    assert_eq!(Routine::sole_label(&bindings), Some("A"));
    let labels = parse("A\tmatch\tblue\tright\nB\tmatch\tblue\tleft\n").unwrap();
    assert_eq!(Routine::sole_label(&labels), None);
    assert_eq!(Routine::sole_label(&[]), None);
}
