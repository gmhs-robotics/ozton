use super::*;

#[test]
fn event_changes_leave_callback_and_placement_alone() {
    let mut sim = Sim::default();
    sim.select_route("Blue Tower");
    sim.practice.placement = Some("Blue Carry".into());
    sim.select_event(MatchMode::DriverSkills);
    assert_eq!(sim.route, "Blue Tower");
    assert_eq!(sim.practice.placement.as_deref(), Some("Blue Carry"));
    assert!(!sim.needs_routine());
    sim.select_event(MatchMode::CodingSkills);
    assert!(sim.needs_routine());
    assert_eq!(sim.route, "Blue Tower");
}

#[test]
fn project_switch_discards_queued_discovery_even_on_invalid_project() {
    let mut sim = Sim::default();
    let (tx, rx) = mpsc::channel();
    let cancel = CancellationToken::new();
    sim.build = Some(SimBuild {
        cancel: cancel.clone().drop_guard(),
        rx,
        progress: BuildProgress::default(),
    });
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("ozton.json"), "{").unwrap();
    sim.refresh_routes(Some(dir.path()));
    assert!(cancel.is_cancelled());
    assert!(tx.send(SimBuildMessage::Line("stale".into())).is_err());
    assert!(sim.catalog.is_none());
}

#[test]
fn explicit_pose_launch_preserves_the_selected_callback_and_start() {
    let mut sim = Sim::default();
    sim.select_event(MatchMode::HeadToHead);
    sim.select_route("Blue Tower");
    sim.practice.placement = Some("Renamed start".into());
    assert!(sim.set_start_pose(0.8, 0.6, 0.));
    let mut route = sim.selection();
    let spec = serde_json::from_value(serde_json::json!({
        "name":"fixture",
        "start_poses":{"Renamed start":{"x_m":1., "y_m":1., "heading_rad":1.}}
    }))
    .unwrap();
    let entry = Routine {
        label: "Blue Tower".into(),
        binding: Choice {
            setup: "match".into(),
            alliance: "blue".into(),
            side: "right".into(),
        },
    };
    route.resolve(sim.game, &spec, &[entry]).unwrap();
    let mut settings = ozton_simulator::launch::Settings::default();
    let mut command = Command::new("robot");
    route.configure(&mut settings, &mut command);
    assert_eq!(
        command.get_args().collect::<Vec<_>>(),
        ["--ozton-route", "Blue Tower", "match\tblue\tright"]
    );
    assert_eq!(settings.get("OZTON_SIM_START_POSE"), Some("0.8,0.6,0"));
    assert_eq!(settings.get("OZTON_SIM_FIELD"), Some("empty"));
    assert_eq!(settings.get("OZTON_SIM_PLACEMENT"), Some("Renamed start"));
}

#[test]
fn automatic_placement_tracks_the_routine_until_the_operator_selects_a_start() {
    let mut sim = Sim::default();
    sim.mode = SimMode::Autonomous;
    sim.practice.starts.insert("default".into(), [0.; 3]);
    sim.practice
        .starts
        .insert("Blue Tower".into(), [1., 0.1, 1.57]);
    sim.select_route("Blue Tower");
    assert_eq!(sim.selection().placement.as_deref(), Some("Blue Tower"));
    assert_eq!(sim.start_pose(), [1., 0.1, 1.57]);
    sim.select_route("Other");
    assert_eq!(sim.selection().placement.as_deref(), Some("default"));
    sim.practice.placement = Some("default".into());
    sim.select_route("Blue Tower");
    assert_eq!(sim.selection().placement.as_deref(), Some("default"));
    assert_eq!(sim.start_pose(), [0.; 3]);
}
