use super::*;

#[test]
fn results_are_scoped_and_paged_in_finish_order() {
    let root = PathBuf::from("batch-project");
    let mut cfg = BatchRolloutConfig {
        project_root: root.clone(),
        route: "demo".into(),
        field_id: "empty".into(),
        duration_s: 3.,
        seeds: (0..512).collect(),
        pose_jitter_m: 0.,
        heading_jitter_rad: 0.,
        behavior_stress: false,
        mode: None,
        timing: None,
        workers: 4,
    };
    let progress = Progress::start(&cfg);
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
    drop(Progress::start(&cfg));
    assert_eq!(summaries(&root)[0].state, "error");
}
