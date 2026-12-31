use super::*;

// BATCHES retention is process-global, so serialize unit tests that mutate it.
static TEST_LOCK: Mutex<()> = Mutex::new(());

#[test]
fn results_are_scoped_and_paged_in_finish_order() {
    let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let root = PathBuf::from("batch-project");
    let mut cfg = BatchRolloutConfig {
        project_root: root.clone(),
        route: "demo".into(),
        field_id: "empty".into(),
        duration_s: 3.,
        seeds: (0..512).collect(),
        pose_jitter_m: 0.,
        heading_jitter_rad: 0.,
        mode: None,
        timing: None,
        workers: 4,
    };
    let progress = Progress::start(&cfg, cfg.seeds.len());
    let id = summaries(&root)[0].id.clone();
    let outcome: RolloutOutcome = serde_json::from_value(serde_json::json!({
        "seed":u64::MAX,"completed":true,"duration_s":3.0,"collision_time_s":0.0,
        "success":false,"failed_criteria":["timeout"],"final_pose":[1.0,0.5,90.0]
    }))
    .unwrap();
    for index in (0..512).rev() {
        progress.record(index, &outcome);
    }
    drop(progress);
    let s = &summaries(&root)[0];
    assert_eq!(s.state, "finished");
    assert_eq!((s.finished, s.failed), (512, 512));
    let page = results(&root, &id, 480).unwrap();
    assert_eq!(page.len(), 32);
    assert_eq!(page[0].id, 31);
    assert_eq!(page[31].pose.unwrap()[2], std::f64::consts::FRAC_PI_2);
    assert!(results(&root, &id, usize::MAX).is_none());
    assert!(results(Path::new("another-project"), &id, 0).is_none());
    cfg.seeds.truncate(1);
    drop(Progress::start(&cfg, cfg.seeds.len()));
    assert_eq!(summaries(&root)[0].state, "error");
}

#[test]
fn recent_batch_retention_keeps_running_and_eight_finished_batches() {
    let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let root = PathBuf::from("retention-project");
    let cfg = BatchRolloutConfig {
        project_root: root.clone(),
        route: "demo".into(),
        field_id: "empty".into(),
        duration_s: 3.,
        seeds: vec![1],
        pose_jitter_m: 0.,
        heading_jitter_rad: 0.,
        mode: None,
        timing: None,
        workers: 1,
    };
    let active = Progress::start(&cfg, cfg.seeds.len());
    let active_id = summaries(&root)[0].id.clone();
    let mut finished_ids = Vec::new();
    for _ in 0..(RECENT_BATCHES + 2) {
        let p = Progress::start(&cfg, cfg.seeds.len());
        finished_ids.push(p.0.clone());
        drop(p);
    }
    let current = summaries(&root);
    assert_eq!(current.len(), RECENT_BATCHES + 1);
    assert!(
        current
            .iter()
            .any(|s| s.id == active_id && s.state == "running")
    );
    assert!(results(&root, &finished_ids[0], 0).is_none());
    assert!(results(&root, &finished_ids[1], 0).is_none());
    assert_eq!(results(&root, &finished_ids[2], 0).unwrap().len(), 0);
    drop(active);
}
