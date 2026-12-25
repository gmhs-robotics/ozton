use super::*;
use crate::protocol::{SimHardwareStats, decode_stats, encode_stats};

#[test]
fn band_can_lift_a_taut_line_off_a_pulley_and_report_the_failure() {
    let mut spec = lift(0.63);
    spec.components.rubber_bands.insert(
        "assist".into(),
        serde_json::from_value(json!({
            "anchors":["out","load"],
            "tension_curve":[{"spacing_m":0.1,"tension_n":0.0},{"spacing_m":0.2,"tension_n":20.0}]
        }))
        .unwrap(),
    );
    spec.components.cables.get_mut("lift").unwrap().pulleys[0].release = Some(Release {
        slack_m: 0.01,
        duration_s: 0.02,
    });
    let mut w = world(spec);
    assert!(w.cable_states()["lift"].slack_m < 1e-9);
    w.step(0.05, true);
    let before = &w.cable_states()["lift"];
    assert!(before.slack_m > 0.01 && before.derailed.is_empty());
    w.step(0.03, true);
    let stats = SimHardwareStats {
        cables: w.cable_states(),
        ..Default::default()
    };
    let received = decode_stats(&encode_stats(&stats)).unwrap();
    assert_eq!(received.cables["lift"].derailed, [1]);
    assert_eq!(received.cables["lift"].tension_n, 0.0);
    let legacy = encode_stats(&SimHardwareStats::default());
    assert!(decode_stats(&legacy).unwrap().cables.is_empty());
}

#[test]
fn separated_slack_intervals_do_not_accumulate() {
    let mut spec = lift(0.63);
    spec.components.cables.get_mut("lift").unwrap().pulleys[0].release = Some(Release {
        slack_m: 0.01,
        duration_s: 0.01,
    });
    let mut w = world(spec);
    let stage = w.robot_physics.links["stage"];
    for z in [0.32, 0.30, 0.32] {
        let body = &mut w.engine.sim.bodies[stage];
        body.set_translation([0.0, 0.0, z].into(), true);
        body.set_linvel([0.0; 3].into(), true);
        w.step(0.006, true);
        assert!(w.cable_states()["lift"].derailed.is_empty());
    }
    w.step(0.005, true);
    assert_eq!(w.cable_states()["lift"].derailed, [1]);
}
