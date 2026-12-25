use ozton_sim_core::MatchMode;

use super::*;

fn dummy_outcome(
    seed: u64,
    completed: bool,
    duration_s: f64,
    collision_time_s: f64,
    skills_score: i32,
) -> RolloutOutcome {
    RolloutOutcome {
        success: None,
        behavior: None,
        failed_criteria: vec![],
        seed,
        completed,
        duration_s,
        max_loc_error_mm: Some(5.0),
        mean_loc_error_mm: Some(2.0),
        max_heading_error_deg: Some(1.0),
        max_step_jump_mm: 0.0,
        max_slip_mps: 0.1,
        yaw_reversals: 0,
        collision_time_s,
        dsr_samples: 0,
        dsr_accepted: 0,
        dsr_out_of_field: 0,
        dsr_max_residual_mm: 0.0,
        final_pose: None,
        completed_event: completed.then(|| "Completed route".into()),
        events: Vec::new(),
        score: Some(ScoreRecord {
            field_id: "test_skills".into(),
            mode: MatchMode::CodingSkills,
            skills_score,
            ..ScoreRecord::default()
        }),
        log_path: None,
        stop_reason: (!completed).then(|| "Timed out".into()),
    }
}

#[test]
fn completion_and_physical_goals_are_independent() {
    let g: goal::Goal = serde_json::from_str(
        r#"{"heading":{"deg":179,"tolerance_deg":3},"minimum_score":{"skills":2}}"#,
    )
    .unwrap();
    let mut out = dummy_outcome(1, true, 4., 0., 2);
    g.evaluate(&mut out);
    assert_eq!(out.success, Some(false));
    assert_eq!(out.failed_criteria, ["heading"]);
    out.final_pose = Some([0., 0., -179.]);
    g.evaluate(&mut out);
    assert_eq!(out.success, Some(true));
    out.completed = false;
    g.evaluate(&mut out);
    assert_eq!(out.success, Some(false));
}
#[test]
fn pose_jitter_is_deterministic_and_bounded() {
    let a = pose_jitter_for_seed(12345, 0.025, 0.05);
    let b = pose_jitter_for_seed(12345, 0.025, 0.05);
    let c = pose_jitter_for_seed(99999, 0.025, 0.05);
    assert_eq!(a, b);
    assert_ne!(a, c);
    assert!(a.0.abs() <= 0.025);
    assert!(a.1.abs() <= 0.025);
    assert!(a.2.abs() <= 0.05);
    assert_eq!(pose_jitter_for_seed(12345, 0.0, 0.0), (0.0, 0.0, 0.0));
}

#[test]
fn objective_scoring_and_candidate_ranking() {
    let fast_high = dummy_outcome(1, true, 12.0, 0.0, 24);
    let slow_colliding = dummy_outcome(1, true, 18.0, 1.5, 24);
    let incomplete = dummy_outcome(1, false, 25.0, 0.0, 10);

    let obj_fast = score_rollout_objective(&fast_high, "test_skills", "skills");
    let obj_slow = score_rollout_objective(&slow_colliding, "test_skills", "skills");
    let obj_inc = score_rollout_objective(&incomplete, "test_skills", "skills");

    assert!((obj_fast - (240.0 + 100.0 - 12.0)).abs() < 1e-9);
    assert!((obj_slow - (240.0 + 100.0 - 18.0 - 30.0)).abs() < 1e-9);
    assert!((obj_inc - (100.0 - 25.0)).abs() < 1e-9);
    assert!(obj_fast > obj_slow && obj_slow > obj_inc);

    let candidates = expand_param_candidates(
        &[ParamAxis {
            env_var: "KP".into(),
            min: 1.0,
            max: 2.0,
            steps: 2,
        }],
        &[],
    );
    assert_eq!(candidates.len(), 2);
    let ranked = rank_candidates(
        &candidates,
        vec![vec![incomplete], vec![fast_high]],
        "test_skills",
        "skills",
    );
    assert_eq!(ranked[0].candidate_index, 1);
    assert_eq!(
        ranked[0].params.get("KP").map(String::as_str),
        Some("2.000000")
    );
}
