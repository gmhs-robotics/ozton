use ozton_simulator::games::ProjectGame;

use super::*;

#[test]
fn placements_never_define_callbacks() {
    let entries = [routine("Blue Tower", "right")];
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
        route.configure(&mut settings);
        assert_eq!(settings.get("OZTON_SIM_PLACEMENT"), Some(*name));
        assert_eq!(settings.get("OZTON_SIM_FIELD"), Some("override_match"));
        assert_eq!(settings.get("OZTON_SIM_WAIT_FOR_ROUTE"), Some("1"));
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

fn routine(label: &str, side: &str) -> Routine {
    let mut frame = Vec::new();
    ozton_log::encode(
        &mut frame,
        "SIM_ROUTE",
        None,
        [
            ("label", FieldValue::Text(label)),
            ("setup", FieldValue::Text("match")),
            ("alliance", FieldValue::Text("blue")),
            ("side", FieldValue::Text(side)),
        ],
    )
    .unwrap();
    Routine::from_packet(&Packet::from_frame(&frame).unwrap()).unwrap()
}

#[test]
fn omitted_selection_never_picks_between_labels() {
    let bindings = [routine("A", "right"), routine("A", "left")];
    assert_eq!(Routine::sole_label(&bindings), Some("A"));
    let labels = [routine("A", "right"), routine("B", "left")];
    assert_eq!(Routine::sole_label(&labels), None);
    assert_eq!(Routine::sole_label(&[]), None);
}

#[test]
#[ignore = "compiles and runs the trusted drivetrain example"]
fn virtual_usb_discovers_and_runs_the_same_build_twice() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a");
    let cancel = CancellationToken::new();
    let build = binary::prepare(&root, &cancel, true, |line| eprintln!("{line}")).unwrap();
    assert_eq!(Routine::sole_label(&build.routes), Some("Drivetrain Test"));
    let route = build
        .routes
        .iter()
        .find(|entry| {
            entry.binding.setup == "match"
                && entry.binding.alliance == "blue"
                && entry.binding.side == "right"
        })
        .unwrap();
    for (seed, duration_s) in [(41, 10.0), (42, 12.0)] {
        let mut plan = Plan::batch(BatchRolloutConfig {
            project_root: root.clone(),
            field_id: "override_match".into(),
            route: route.label.clone(),
            duration_s,
            seeds: vec![seed],
            pose_jitter_m: 0.,
            heading_jitter_rad: 0.,
            workers: 1,
            mode: Some("auton".into()),
            timing: None,
        });
        plan.routes[0].binding = Some(route.binding.clone());
        plan.routes[0].placement = Some("default".into());
        plan.logs = Logs::None;
        let report = plan.wait(None).unwrap();
        assert_eq!(report.inputs["executable_sha256"], build.binary.sha256);
        let outcome = &report.outcomes[0];
        assert_eq!(outcome.seed, seed);
        assert!(outcome.completed, "{:?}", outcome.stop_reason);
        assert!(outcome.completed_event.is_some());
    }
    let env_overrides = BTreeMap::from([("OZTON_SIM_MODE".into(), "auton".into())]);
    let standalone = run_single_rollout(&SingleRolloutRequest {
        binary: &build.binary.path,
        project_root: &root,
        field_id: "override_match",
        route: &route.label,
        duration_s: 10.,
        seed: 43,
        pose_jitter: None,
        physics_params: None,
        params_file: None,
        save_log_path: None,
        env_overrides: &env_overrides,
        robot_spec: None,
    })
    .unwrap();
    assert!(standalone.completed_event.is_some());
    assert!(Arc::ptr_eq(
        &build,
        &binary::prepare(&root, &cancel, false, |_| {}).unwrap()
    ));
}
