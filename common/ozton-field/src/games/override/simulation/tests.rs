use rapier3d_f64::math::Rotation;

use super::*;
use crate::catalog::stack;

#[test]
fn stack_visibility_inversion_and_overcrowding() {
    let spec = OverrideCompetitionField.build_spec(MatchMode::HeadToHead);
    let [x, y] = spec.goals[0].center_m;
    let top = spec.goals[0].top_m;
    let pin = layout::pin(
        0,
        [x, y, top],
        Rotation::IDENTITY,
        stack::PIN_RED_BLUE,
        None,
    )
    .state(0);
    let mut cup = spec.pieces[0].state(1);
    cup.pos_m = [x, y, top + stack::NESTED_PIN_OFFSET_M];
    let mut pieces = vec![pin, cup];
    let score = |p: &[DynamicPieceState]| {
        OverrideCompetitionField.score(Snapshot {
            field: &spec,
            pieces: p,
            toggles: &[],
            robots: &[],
            auton_phase: false,
        })
    };
    let sc = score(&pieces);
    assert_eq!((sc.placed_cups, sc.red_score, sc.blue_score), (1, 0, 5));
    pieces[1].quat_xyzw = Rotation::from_rotation_x(std::f64::consts::PI).to_array();
    assert_eq!(score(&pieces).blue_score, 0);
    let mut second = pieces[0].clone();
    second.pos_m[2] += 0.04;
    pieces.push(second);
    assert_eq!(score(&pieces).placed_pins, 0);
    pieces[2].active = false;
    assert_eq!(score(&pieces).placed_pins, 1);
    pieces[0].pos_m[2] = top + stack::PIN_HALF_LENGTH_M;
    assert_eq!(score(&pieces[..1]).placed_pins, 0);
    pieces[0].pos_m[2] -= 0.0001;
    assert_eq!(score(&pieces[..1]).placed_pins, 1);
}

#[test]
fn both_alliances_and_each_skills_period_can_use_the_entire_supply()
-> Result<(), Box<dyn std::error::Error>> {
    use super::loaders::Stock;
    use crate::simulation::field::judging::{Frame, Phase};
    for (mode, phase, alliance, stock) in [
        (
            MatchMode::HeadToHead,
            Phase::Driver,
            Alliance::Blue,
            [0, 10, 1, 10],
        ),
        (
            MatchMode::HeadToHead,
            Phase::Driver,
            Alliance::Red,
            [10, 0, 1, 10],
        ),
        (
            MatchMode::CodingSkills,
            Phase::Autonomous,
            Alliance::Red,
            [3, 4, 0, 7],
        ),
        (
            MatchMode::DriverSkills,
            Phase::Driver,
            Alliance::Red,
            [3, 4, 0, 7],
        ),
    ] {
        let spec = OverrideCompetitionField.build_spec(mode);
        let robot = RobotScorePose {
            alliance,
            ..Default::default()
        };
        let mut f = Frame {
            field: &spec,
            pieces: &[],
            toggles: &[],
            robot: &robot,
            time_s: 0.,
            phase,
            remaining_ms: None,
            slide_m: &[0.; 4],
        };
        let mut inventory = Stock::default();
        for (piece, n) in ["red", "blue", "yellow", "cup"].into_iter().zip(stock) {
            for i in 0..n {
                let loader = if i % 2 == 0 { "north" } else { "south" };
                let release = inventory
                    .command(&format!("{loader}_{piece}"), &f)?
                    .ok_or("expected loader release")?;
                assert_eq!(release.pieces[0].pos_m[0] < 0., alliance == Alliance::Red);
                inventory.released(release.source, f.time_s, Ok(()));
                f.time_s += 1.;
            }
            assert!(inventory.command(&format!("north_{piece}"), &f).is_err());
        }
        assert!(inventory.actions(&f).is_empty());
    }
    Ok(())
}
