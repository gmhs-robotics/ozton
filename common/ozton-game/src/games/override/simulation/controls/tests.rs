use super::*;
use crate::simulation::games::{Season, override_game::OverrideCompetitionField};

#[test]
fn release_limit_follows_the_smaller_stock_and_selected_lift() {
    let controls = Controls {
        west: true,
        lifts: [Lift::Down, Lift::Auto],
        pending: [0; 2],
        pins: vec![(Pin::Red, 2), (Pin::Yellow, 0)],
        cups: 1,
    };
    let mut plan = DropPlan::default();
    assert!(drop_blocker(&plan, &controls).is_some());
    plan.pin = Some(Pin::Red);
    plan.quantity = 2;
    assert!(drop_blocker(&plan, &controls).is_none());
    plan.cup = true;
    assert!(drop_blocker(&plan, &controls).is_some());
    plan.quantity = 1;
    plan.entry = Entry::Back;
    assert!(drop_blocker(&plan, &controls).is_none());
    plan.loader = Loader::South;
    assert!(drop_blocker(&plan, &controls).is_some());
    plan.entry = Entry::Top;
    plan.pin = Some(Pin::Yellow);
    sync_pin(&mut plan, &controls);
    assert_eq!(plan.pin, Some(Pin::Yellow));
    assert!(drop_blocker(&plan, &controls).is_some());
    plan.pin = Some(Pin::Blue);
    sync_pin(&mut plan, &controls);
    assert_eq!(plan.pin, None);
    assert!(drop_blocker(&plan, &controls).is_none());
}

#[test]
fn direct_field_action_changes_only_the_draft_station() -> Result<(), serde_json::Error> {
    let game = OverrideCompetitionField;
    let status = Status {
        heights_m: [0.; 4],
        controls: Some(Controls {
            west: false,
            lifts: [Lift::Auto; 2],
            pending: [1, 0],
            pins: vec![(Pin::Blue, 2)],
            cups: 2,
        }),
    };
    let draft = DropPlan {
        pin: Some(Pin::Blue),
        cup: true,
        quantity: 2,
        yaw_deg: 30.,
        ..DropPlan::default()
    };
    let mut value = serde_json::json!(draft);
    let controls =
        game.field_controls(&serde_json::json!({"loaders": status}), &Default::default());
    assert_eq!(controls.len(), 2);
    for button in &controls {
        game.select_control(&mut value, button);
        let loader = if button.point_m[1] > 0. {
            Loader::North
        } else {
            Loader::South
        };
        assert_eq!(
            serde_json::from_value::<DropPlan>(value.clone())?,
            DropPlan { loader, ..draft }
        );
    }
    Ok(())
}
