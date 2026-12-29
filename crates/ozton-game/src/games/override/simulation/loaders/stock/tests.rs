use super::*;
use crate::simulation::field::{FieldRegistry, judging::RobotScorePose};

fn frame<'a>(field: &'a FieldSpec, robot: &'a RobotScorePose) -> Frame<'a> {
    Frame {
        field,
        robot,
        pieces: &[],
        toggles: &[],
        time_s: 1.,
        phase: Phase::Autonomous,
        remaining_ms: None,
        slide_m: &[0.; 4],
    }
}

#[test]
fn profiles_can_release_during_autonomous_without_using_manual_stock() {
    let (_, field) = FieldRegistry::resolve("override_match").unwrap();
    let robot = RobotScorePose {
        alliance: Alliance::Red,
        ..Default::default()
    };
    let mut frame = frame(&field, &robot);
    let mut stock = Stock::default();
    assert!(stock.command("north_cup", &frame).is_err());

    let blue = serde_json::json!({"pin": "blue"});
    let available = stock.available(&frame);
    for _ in 0..11 {
        let release = stock.behavior(&blue, None, &frame).unwrap();
        stock.released(release.source, frame.time_s, Ok(()));
    }
    assert_eq!(stock.available(&frame), available);

    frame.phase = Phase::Driver;
    assert!(stock.command("north_blue", &frame).is_err());
    let release = stock.command("north_cup", &frame).unwrap().unwrap();
    stock.released(release.source, frame.time_s, Ok(()));
    assert_eq!(stock.available(&frame)[3], available[3] - 1);
}

#[test]
fn profiles_can_raise_the_loader_in_autonomous_without_queuing_a_drop() {
    let (_, field) = FieldRegistry::resolve("override_match").unwrap();
    let robot = RobotScorePose::default();
    let mut frame = frame(&field, &robot);
    let mut stock = Stock::default();
    let drop = serde_json::json!({"cup": true, "entry": "back"});
    let loader = index(&frame, Loader::North as usize);

    assert!(stock.behavior(&drop, None, &frame).is_err());
    stock.observe(&frame);
    assert_eq!(stock.target(loader), STROKE);

    let raised = [STROKE; 4];
    frame.slide_m = &raised;
    assert!(stock.pending(&frame).is_none());
    let release = stock.behavior(&drop, None, &frame).unwrap();
    stock.released(release.source, frame.time_s, Ok(()));
    frame.phase = Phase::Disabled;
    stock.observe(&frame);
    assert!(stock.behavior(&drop, None, &frame).is_err());
}
