use super::{
    super::loaders::{Pin, Status},
    *,
};

fn fixture(x: f64) -> PhysicsWorld {
    let mut spec = OverrideCompetitionField.build_spec(MatchMode::HeadToHead);
    spec.pieces.clear();
    let mut w = PhysicsWorld::from_parts(
        robot(),
        Box::new(OverrideCompetitionField),
        spec,
        (x, 1.49, 0.),
        1,
    );
    w.set_competition(competition::DRIVER, None);
    w
}
fn status(w: &PhysicsWorld) -> Status {
    w.evaluate_score(false).unwrap().loaders.unwrap()
}
fn advance(w: &mut PhysicsWorld, n: usize) {
    for _ in 0..n {
        w.step(0.01, false)
    }
}

#[test]
fn projection_lifts_only_own_carriage_and_manual_down_closes_it() {
    let mut w = fixture(1.53);
    advance(&mut w, 60);
    let heights = status(&w).heights_m;
    assert!((0.205..=0.211).contains(&heights[3]), "{heights:?}");
    assert!(heights[..3].iter().all(|h| h.abs() < 0.001));
    w.game_action(r#"{"lift":"down"}"#).unwrap();
    advance(&mut w, 60);
    assert!(status(&w).heights_m[3].abs() < 0.005);
}

#[test]
fn back_waits_for_opening_and_reserves_both_parts_until_cancel() {
    let mut w = fixture(0.9);
    w.game_action(r#"{"entry":"back","pin":"blue","cup":true,"quantity":9,"gray_up":true,"color_up":true,"interval_s":2}"#).unwrap();
    assert!(w.pieces.is_empty());
    assert!(
        w.game_action(r#"{"loader":"south","cup":true,"quantity":2}"#)
            .is_err()
    );
    advance(&mut w, 65);
    let s = status(&w);
    assert_eq!(
        w.pieces.len(),
        2,
        "{s:?} {:?}",
        w.evaluate_score(false).unwrap().referee.last_action
    );
    assert_eq!(s.controls.unwrap().pending, [0, 8]);
    assert!(w.pieces[0].cup_top_opaque);
    w.game_action(r#"{"cancel":true}"#).unwrap();
    let c = status(&w).controls.unwrap();
    assert_eq!(c.pending, [0, 0]);
    assert_eq!(c.cups, 9);
    assert!(c.pins.contains(&(Pin::Blue, 9)));
    w.set_competition(competition::DISABLED, None);
    advance(&mut w, 40);
    assert!((status(&w).heights_m[3] - s.heights_m[3]).abs() < 0.002);
}

#[test]
fn tipped_release_and_curve_are_initial_conditions_only() {
    let mut w = fixture(0.9);
    assert!(
        w.game_action(r#"{"cup":true,"curve":{"time_s":0.1,"inward_m":1,"north_m":0,"down_m":0}}"#)
            .is_err()
    );
    w.game_action(r#"{"pin":"blue","tilt_deg":90,"yaw_deg":90,"curve":{"time_s":0.1,"inward_m":0.02,"north_m":0.01,"down_m":0.06}}"#).unwrap();
    let piece = &w.pieces[0];
    assert!((piece.vel_mps[0] + 0.2).abs() < 1e-9);
    assert!((piece.vel_mps[1] - 0.1).abs() < 1e-9);
    let axis = Rotation::from_array(piece.quat_xyzw) * rapier3d_f64::math::Vector::Z;
    assert!((axis.y - 1.).abs() < 1e-9);
    let v = piece.vel_mps[2];
    w.step(0.01, false);
    assert!(w.pieces[0].vel_mps[2] < v);
}

#[test]
fn obstructed_drop_and_phase_end_do_not_spend_reserved_stock() {
    let mut w = fixture(0.9);
    w.game_action(r#"{"cup":true,"quantity":4}"#).unwrap();
    w.set_competition(competition::DISABLED, None);
    assert!(status(&w).controls.is_none());
    w.set_competition(competition::DRIVER, None);
    assert!(w.game_action("north_cup").is_err());
    assert_eq!(status(&w).controls.unwrap().cups, 9);
    w.game_action("south_cup").unwrap();
    assert_eq!(w.pieces.len(), 2);
}

#[test]
fn repeat_waits_for_clearance_instead_of_inserting_overlapping_bodies() {
    let mut w = fixture(0.9);
    w.game_action(r#"{"pin":"blue","quantity":2,"interval_s":0.05}"#)
        .unwrap();
    advance(&mut w, 6);
    assert_eq!(w.pieces.len(), 1);
    assert_eq!(status(&w).controls.unwrap().pending, [0, 1]);
    advance(&mut w, 19);
    assert_eq!(w.pieces.len(), 2);
    let c = status(&w).controls.unwrap();
    assert_eq!(c.pending, [0, 0]);
    assert!(c.pins.contains(&(Pin::Blue, 8)));
    assert!(w.pieces[1].pos_m[2] - w.pieces[0].pos_m[2] > 0.16);
}

#[test]
fn both_alliances_and_each_skills_period_can_use_the_entire_supply() {
    use super::super::loaders::Stock;
    use crate::field::judging::{Frame, Phase};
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
                    .command(&format!("{loader}_{piece}"), &f)
                    .unwrap()
                    .unwrap();
                assert_eq!(release.pieces[0].pos_m[0] < 0., alliance == Alliance::Red);
                inventory.released(release.source, f.time_s, Ok(()));
                f.time_s += 1.;
            }
            assert!(inventory.command(&format!("north_{piece}"), &f).is_err());
        }
        assert!(inventory.actions(&f).is_empty());
    }
}

#[test]
fn angled_side_gap_drop_enters_with_inward_velocity() {
    let mut w = fixture(0.9);
    w.game_action(
        r#"{"entry":"back","pin":"blue","cup":true,"tilt_deg":25,"inward_m":-0.03,
            "pin_offset_m":[0,0.002,0.004],
            "curve":{"time_s":0.1,"inward_m":0.02,"north_m":0,"down_m":0.07}}"#,
    )
    .unwrap();
    assert!(w.pieces.is_empty());
    for _ in 0..100 {
        w.step(0.01, false);
        if !w.pieces.is_empty() {
            break;
        }
    }
    assert_eq!(
        w.pieces.len(),
        2,
        "{:?}",
        w.evaluate_score(false).unwrap().referee.last_action
    );
    assert!(w.pieces.iter().all(|piece| piece.vel_mps[0] < 0.));
}
