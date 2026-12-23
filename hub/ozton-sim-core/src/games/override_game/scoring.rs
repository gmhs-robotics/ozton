//! SC2–SC8 and Skills scoring for a single snapshot.
use super::*;
pub(super) fn score(
    spec: &FieldSpec,
    pieces: &[DynamicPieceState],
    toggles: &[DynamicToggleState],
    robots: &[RobotScorePose],
    auton_phase: bool,
) -> ScoreBreakdown {
    let mut score = ScoreBreakdown {
        field_id: spec.id.clone(),
        mode: spec.mode,
        ..Default::default()
    };
    let skills = is_skills(spec.mode);
    let auton = auton_phase && !skills;
    for toggle in toggles {
        // Seat and rest tolerances account for solver jitter.
        score
            .toggle_angles_rad
            .insert(toggle.quadrant.clone(), toggle.angle_rad);
        score
            .toggle_offsets_m
            .insert(toggle.quadrant.clone(), toggle.axle_offset_m);
        let angle = toggle.state.angle().to_degrees();
        let seated = !toggle.touched_by_robot
            // Allow a single solver clearance at the bottom of the slots.
            && toggle.axle_offset_m.iter().all(|x| x.abs() <= crate::physics::CONTACT_TOLERANCE_M)
            && toggle.axle_speed_mps < 0.001
            && toggle.angular_speed_radps.abs().to_degrees() < 1.
            && (toggle.angle_rad.to_degrees() - angle).abs() <= 1.;
        score.toggle_states.insert(
            toggle.quadrant.clone(),
            if seated {
                toggle.state
            } else {
                ToggleState::Neutral
            },
        );
    }
    if !auton {
        for r in robots.iter().filter(|r| r.in_zone("midfield")) {
            match r.alliance {
                Alliance::Red => score.red_midfield_robots += 1,
                Alliance::Blue => score.blue_midfield_robots += 1,
            }
        }
    }
    let midfield = match score.red_midfield_robots.cmp(&score.blue_midfield_robots) {
        std::cmp::Ordering::Greater => ToggleState::Red,
        std::cmp::Ordering::Less => ToggleState::Blue,
        _ => ToggleState::Neutral,
    };
    let stacks = Stacks::build(spec, pieces);
    let mut eligible = [[0u32; 2]; 2];
    for (goal_idx, goal) in spec.goals.iter().enumerate() {
        let side = goal.quadrant.as_ref().map(|q| {
            if q.starts_with("red") {
                ToggleState::Red
            } else {
                ToggleState::Blue
            }
        });
        let owner = goal.quadrant.as_ref().map_or(midfield, |q| {
            score.toggle_states.get(q).copied().unwrap_or_default()
        });
        let mut counts = [0u32; 2];
        for (i, p) in pieces
            .iter()
            .enumerate()
            .filter(|(i, _)| stacks.goal[*i] == Some(goal_idx))
        {
            if p.kind == GamePieceKind::Cup {
                score.placed_cups += 1;
                continue;
            }
            score.placed_pins += 1;
            let Some(colors) = p.pin_halves else { continue };
            for (half, color) in colors.into_iter().enumerate() {
                if stacks.hidden[i][half] {
                    continue;
                }
                let beneficiary = match color {
                    PinHalfColor::Red => ToggleState::Red,
                    PinHalfColor::Blue => ToggleState::Blue,
                    PinHalfColor::Yellow => owner,
                };
                let yellow = color == PinHalfColor::Yellow;
                if skills {
                    let valid = match side {
                        Some(s) => beneficiary == s,
                        None => {
                            !yellow || score.red_midfield_robots + score.blue_midfield_robots > 0
                        }
                    };
                    if valid {
                        score.skills_score += if yellow { 10 } else { 5 };
                    }
                    continue;
                }
                match beneficiary {
                    ToggleState::Red => {
                        counts[0] += 1;
                        score.red_yellow_halves += u32::from(yellow);
                    }
                    ToggleState::Blue => {
                        counts[1] += 1;
                        score.blue_yellow_halves += u32::from(yellow);
                    }
                    ToggleState::Neutral => {}
                }
            }
        }
        score.red_scored_halves += counts[0];
        score.blue_scored_halves += counts[1];
        // SC8 excludes goals across the autonomous line, even for owned yellow.
        for (i, team) in [ToggleState::Red, ToggleState::Blue]
            .into_iter()
            .enumerate()
        {
            if side.is_none_or(|s| s == team) {
                eligible[i][0] += counts[i];
                eligible[i][1] += u32::from(counts[i] >= 2);
            }
        }
    }
    if skills {
        if score.red_midfield_robots + score.blue_midfield_robots > 0 {
            score.skills_score += 8;
        }
        return score;
    }
    // Yellow is included in the scored-half count, with five additional points.
    score.red_score = (5 * (score.red_scored_halves + score.red_yellow_halves)
        + 8 * score.red_midfield_robots) as i32;
    score.blue_score = (5 * (score.blue_scored_halves + score.blue_yellow_halves)
        + 8 * score.blue_midfield_robots) as i32;
    if auton {
        (score.red_auton_bonus, score.blue_auton_bonus) =
            match score.red_score.cmp(&score.blue_score) {
                std::cmp::Ordering::Greater => (12, 0),
                std::cmp::Ordering::Less => (0, 12),
                _ => (6, 6),
            };
        let awp = |i: usize, team| {
            eligible[i][0] >= 6
                && eligible[i][1] >= 2
                && robots.iter().any(|r| r.alliance == team)
                && !robots
                    .iter()
                    .any(|r| r.alliance == team && r.touching_perimeter)
        };
        score.red_awp = awp(0, Alliance::Red);
        score.blue_awp = awp(1, Alliance::Blue);
    }
    score
}
