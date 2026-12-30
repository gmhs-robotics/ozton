use super::*;

mod frozen;

pub(super) fn plan(root: &Path) -> Plan {
    Plan::batch(BatchRolloutConfig {
        project_root: root.into(),
        field_id: "empty".into(),
        route: "test".into(),
        duration_s: 1.,
        seeds: vec![1],
        pose_jitter_m: 0.,
        heading_jitter_rad: 0.,
        mode: None,
        timing: None,
        workers: 1,
    })
}

#[test]
fn queue_is_scoped_and_finished_jobs_are_bounded() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path().canonicalize().unwrap();
    let plan = plan(&root);
    let first = Job::register(&plan).unwrap();
    assert!(status(&first.id, Some(Path::new("unrelated"))).is_none());
    assert!(list(Some(&root), false)[0].get("runs").is_none());
    assert_eq!(cancel(&first.id).unwrap()["state"], "cancelled");
    assert!(check(&first.cancel).is_err());
    first.finish(None);
    let pending = Job::register(&plan).unwrap();
    for _ in 0..10 {
        let job = Job::register(&plan).unwrap();
        job.finish(Some("build error".into()));
        assert_eq!(cancel(&job.id).unwrap()["state"], "failed");
    }
    assert!(status(&first.id, None).is_none());
    assert_eq!(list(Some(&root), false).len(), 9);
    assert_eq!(status(&pending.id, None).unwrap()["state"], "queued");
    pending.finish(None);
}

#[test]
fn ranking_preserves_unknown_verdicts_and_stopped_runs() {
    let mut results = results::Results::default();
    let mut plan = plan(Path::new("."));
    plan.routes.push(plan.routes[0].clone());
    plan.routes[1].binding = Some(Choice {
        setup: "match".into(),
        alliance: "red".into(),
        side: "left".into(),
    });
    plan.candidates.push(BTreeMap::new());
    let mut outcome: RolloutOutcome = serde_json::from_value(json!({
        "seed":1,"completed":true,"duration_s":1.,"collision_time_s":0.
    }))
    .unwrap();
    results.record(0, 0, 0, &plan, None, &outcome);
    outcome.success = Some(true);
    outcome.score = Some(ScoreRecord {
        mode: ozton_simulator::MatchMode::HeadToHead,
        blue_score: 10,
        red_score: 2,
        ..Default::default()
    });
    results.record(1, 1, 0, &plan, None, &outcome);
    outcome.success = None;
    outcome.completed = false;
    outcome.stop_reason = Some("deadline".into());
    outcome.log_path = Some("failed.log".into());
    results.record(2, 0, 1, &plan, None, &outcome);
    assert_eq!(results.best()["selection"], 1);
    assert_eq!(results.best()["mean_score"], 2.0);
    let mut detail = json!({});
    results.detail(&mut detail);
    assert_eq!((results.passed, results.failed), (1, 1));
    assert_eq!(detail["leaderboard"][0]["alliance"], "red");
    assert_eq!(detail["leaderboard"].as_array().unwrap().len(), 3);
    assert_eq!(detail["failure_counts"]["deadline"], 1);
    assert_eq!(detail["saved_logs"][0], "failed.log");
    assert!(detail["runs"][0]["success"].is_null());
}

#[test]
fn product_is_bounded_before_launch() {
    let mut plan = plan(Path::new("."));
    plan.cfg.seeds = vec![1; MAX_SEEDS];
    assert!(plan.validate().is_ok());
    plan.routes.push(plan.routes[0].clone());
    assert!(plan.validate().is_err());
}

#[test]
fn project_sd_mount_is_restricted_to_synchronous_single_runs() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    let mut single = plan(root);
    assert_eq!(single.project_card(root), None);

    single.single_log = Some(root.join("runs/sim-1.log"));
    assert_eq!(single.project_card(root), Some(root));
    assert!(single.validate().is_ok());

    let mut multi = plan(root);
    multi.cfg.seeds = vec![1, 2];
    multi.single_log = Some(root.join("runs/sim-1.log"));
    assert!(multi.validate().is_err());

    let err = single.submit().unwrap_err().to_string();
    assert!(err.contains("isolated storage"), "{err}");
}
