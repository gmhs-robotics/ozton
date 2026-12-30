use super::*;

#[test]
fn current_chatter_does_not_rearm_rumble_but_recovery_and_escalation_do() {
    let mut warning = MotorWarning::new("lift");
    let start = Instant::now();
    let overload = MotorHealth {
        over_current: true,
        ..MotorHealth::default()
    };
    let clear = MotorHealth {
        current_a: Some(0.5),
        ..MotorHealth::default()
    };
    assert_eq!(warning.evaluate(start, overload), Some(Severity::Current));
    for tick in 1..=6 {
        let sample = if tick % 2 == 0 { overload } else { clear };
        assert_eq!(warning.evaluate(start + SAMPLE_PERIOD * tick, sample), None);
    }
    assert_eq!(
        warning.evaluate(start + REMINDER_PERIOD, overload),
        Some(Severity::Current)
    );
    let recovery = start + REMINDER_PERIOD + SAMPLE_PERIOD;
    for tick in 0..=5 {
        assert_eq!(
            warning.evaluate(recovery + SAMPLE_PERIOD * tick, clear),
            None
        );
    }
    let next = recovery + CURRENT_HOLD + SAMPLE_PERIOD;
    assert_eq!(warning.evaluate(next, overload), Some(Severity::Current));
    let hot = MotorHealth {
        over_temperature: true,
        ..overload
    };
    assert_eq!(
        warning.evaluate(next + SAMPLE_PERIOD, hot),
        Some(Severity::Hot55)
    );
}
