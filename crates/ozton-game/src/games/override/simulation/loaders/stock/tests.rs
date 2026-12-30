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

#[test]
fn dispatch_rejects_duplicate_and_stale_actions_across_stations_and_periods() {
    let (_, field) = FieldRegistry::resolve("override_match").unwrap();
    let robot = RobotScorePose::default();
    let mut f = frame(&field, &robot);
    let mut stock = Stock::default();
    assert!(stock.status(&f).controls_for(LoaderId::EastNorth).is_err());
    f.phase = Phase::Driver;
    stock.observe(&f);
    let status = stock.status(&f);
    let controls = status.controls_for(LoaderId::EastNorth).unwrap();
    assert!(status.controls_for(LoaderId::WestNorth).is_err());
    let plan = controls
        .evaluate(DropPlan {
            cup: true,
            ..Default::default()
        })
        .unwrap();
    let payload = serde_json::to_string(&plan).unwrap();
    let release = stock.command(&payload, &f).unwrap().unwrap();
    stock.released(release.source, f.time_s, Ok(()));
    assert!(stock.command(&payload, &f).is_err());
    assert_eq!(stock.available(&f)[3], controls.cups - 1);
    let other = DropPlan {
        loader: Loader::South,
        ..plan
    };
    assert!(
        stock
            .command(&serde_json::to_string(&other).unwrap(), &f)
            .is_err()
    );
    let now = stock.status(&f).controls.unwrap();
    let fresh = now
        .evaluate(DropPlan {
            cup: true,
            ..Default::default()
        })
        .unwrap();
    let fresh = serde_json::to_string(&fresh).unwrap();
    f.phase = Phase::Disabled;
    stock.observe(&f);
    assert!(stock.command(&fresh, &f).is_err());
    f.phase = Phase::Driver;
    stock.observe(&f);
    assert!(stock.command(&fresh, &f).is_err());
}

#[test]
fn pending_back_load_reserves_shared_stock_until_cancelled_or_closed() {
    let (_, field) = FieldRegistry::resolve("override_match").unwrap();
    let robot = RobotScorePose::default();
    let mut f = frame(&field, &robot);
    f.phase = Phase::Driver;
    let mut stock = Stock::default();
    let plan = DropPlan {
        cup: true,
        quantity: supply(&f)[3],
        entry: Entry::Back,
        ..Default::default()
    };
    let payload = serde_json::to_string(&plan).unwrap();
    assert!(stock.command(&payload, &f).unwrap().is_none());
    let c = stock.status(&f).controls.unwrap();
    assert!(c.evaluate(plan).is_err());
    assert!(c.lift(plan.loader, Lift::Down).is_err());
    assert!(stock.command("south_cup", &f).is_err());
    assert!(
        stock
            .actions(&f)
            .iter()
            .all(|a| !a.label.starts_with("north"))
    );
    let cancel = serde_json::to_string(&c.cancel(plan.loader).unwrap()).unwrap();
    stock.command(&cancel, &f).unwrap();
    assert!(stock.command(&cancel, &f).is_err());
    assert_eq!(stock.available(&f), supply(&f));
    stock.command(&payload, &f).unwrap();
    f.phase = Phase::Disabled;
    f.slide_m = &[STROKE; 4];
    stock.observe(&f);
    assert!(stock.pending(&f).is_none());
    assert_eq!(stock.available(&f), supply(&f));
}
