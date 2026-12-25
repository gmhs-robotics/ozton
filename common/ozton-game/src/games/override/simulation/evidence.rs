use super::*;
use crate::{
    Referee,
    simulation::field::judging::{Contact, Decision, Frame, Phase},
};

#[test]
fn touching_a_toggle_at_the_cutoff_records_the_contact_and_neutral_score()
-> Result<(), Box<dyn std::error::Error>> {
    let field = OverrideCompetitionField.build_spec(MatchMode::HeadToHead);
    let spec = &field.toggles[0];
    let contact = [spec.center_m[0] + 0.01, spec.center_m[1], spec.center_m[2]];
    let toggle = DynamicToggleState {
        id: spec.id.clone(),
        quadrant: spec.quadrant.clone(),
        state: ToggleState::Red,
        angle_rad: ToggleState::Red.angle(),
        angular_speed_radps: 0.,
        axle_offset_m: [0.; 3],
        axle_speed_mps: 0.,
        touched_by_robot: true,
    };
    let robot = RobotScorePose {
        contacts: vec![(Contact::Toggle(0), contact)],
        ..Default::default()
    };
    let mut frame = Frame {
        field: &field,
        pieces: &[],
        toggles: std::slice::from_ref(&toggle),
        robot: &robot,
        time_s: 2.,
        phase: Phase::Driver,
        remaining_ms: None,
        slide_m: &[0.; 2],
    };
    let mut judge = OverrideCompetitionField.new_referee();
    judge.observe(&frame);
    assert!(!judge.findings.iter().any(|f| f.rule == "SC4"));

    frame.phase = Phase::Disabled;
    frame.time_s = 3.;
    judge.observe(&frame);
    let mut score = ScoreBreakdown::default();
    judge.adjudicate(&frame, &mut score);
    assert_eq!(score.toggle_states[&toggle.quadrant], ToggleState::Neutral);
    let mut replay = ScoreBreakdown::default();
    judge.adjudicate(&frame, &mut replay);
    assert_eq!(
        serde_json::to_value(&score)?,
        serde_json::to_value(&replay)?
    );
    let json = serde_json::to_string(&score)?;
    let score: ScoreBreakdown = serde_json::from_str(&json)?;
    assert_eq!(
        score.referee.score_detail.as_deref(),
        Some("0 placed pins · 0 placed cups")
    );
    let notes: Vec<_> = score
        .referee
        .findings
        .iter()
        .filter(|f| f.rule == "SC4")
        .collect();
    assert_eq!(notes.len(), 1);
    assert_eq!(notes[0].decision, Decision::Info);
    assert_eq!(notes[0].time_s, 3.);
    let mark = notes[0].mark.as_ref().ok_or("missing contact mark")?;
    assert_eq!(mark.point_m, contact);
    assert_eq!(mark.label.as_deref(), Some("Neutral · robot contact"));
    Ok(())
}
