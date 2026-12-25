use super::*;

#[test]
fn discharges_sags_and_shuts_down_when_depleted() {
    let mut bat = BatteryState::new(BatteryModelSpec {
        capacity_wh: 0.05,
        initial_soc: 0.25,
        ..BatteryModelSpec::default()
    });
    assert!(!bat.is_dead);
    let v_idle = bat.terminal_v;
    bat.step(10.0, 0.01);
    assert!(bat.terminal_v < v_idle, "voltage must sag under 10 A load");
    assert!(bat.capacity_pct() < 25.0);

    for _ in 0..5000 {
        bat.step(10.0, 0.01);
        if bat.is_dead {
            break;
        }
    }
    assert!(bat.is_dead, "battery must die when energy is exhausted");
    assert_eq!(bat.terminal_v, 0.0);
    assert_eq!(bat.current_a, 0.0);
}
