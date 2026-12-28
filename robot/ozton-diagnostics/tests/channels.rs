//! Run unchanged against an unlogged build, individual groups and the full preset.

use std::{cell::Cell, time::Duration};

use ozton_diagnostics::{
    Event, Journal, channel_enabled, log_event, log_fields, log_row, profile::Span, serial::Frame,
};
use ozton_log::Value;

#[test]
fn groups_are_independent_and_const_evaluable() {
    const PARTICLES: bool = channel_enabled("MCL_PARTICLES");
    assert_eq!(PARTICLES, cfg!(feature = "log-mcl-particles"));
    assert_eq!(
        channel_enabled("ROBOT_POSE"),
        cfg!(feature = "log-robot-pose")
    );
    assert_eq!(
        channel_enabled("LOCALIZATION_REGISTER"),
        cfg!(any(
            feature = "log-robot-pose",
            feature = "log-localization"
        ))
    );
    assert_eq!(channel_enabled("MCL"), cfg!(feature = "log-mcl"));
    assert_eq!(channel_enabled("MCL_OTHER"), cfg!(feature = "log-custom"));
    assert_eq!(channel_enabled("PROFILE"), cfg!(feature = "log-profile"));
    assert_eq!(size_of::<Span>() != 0, cfg!(feature = "log-profile"));
    assert_eq!(
        std::mem::needs_drop::<Span>(),
        cfg!(feature = "log-profile")
    );
    for kind in [
        "BUILD",
        "COMPETITION_STATUS",
        "STREAM_CONTEXT",
        "STREAM_SOURCE",
        "TELEMETRY_GAP",
    ] {
        assert_eq!(channel_enabled(kind), cfg!(feature = "logging"));
    }
}

#[test]
fn macros_only_sample_selected_kinds() {
    #[cfg(feature = "logging")]
    static CLOCK: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
    #[cfg(feature = "logging")]
    ozton_diagnostics::serial::set_clock(|| {
        CLOCK.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        Duration::ZERO
    });

    let samples = Cell::new(0);
    let sample = || {
        samples.set(samples.get() + 1);
        1
    };
    log_row!(Debug, "MCL", "count={}", sample());
    log_fields!(
        Trace,
        "MCL_PARTICLES",
        [("count", Value::Unsigned(sample()))]
    );
    log_event!(Info, "application", "count {}", sample());
    let kinds = Cell::new(0);
    log_row!(
        Trace,
        {
            kinds.set(kinds.get() + 1);
            "MY_SENSOR"
        },
        "count={}",
        sample()
    );
    assert_eq!(kinds.get(), usize::from(cfg!(feature = "logging")));
    let expected = ["MCL", "MCL_PARTICLES", "EVENT", "MY_SENSOR"]
        .into_iter()
        .filter(|kind| channel_enabled(kind))
        .count();
    assert_eq!(samples.get(), expected);
    #[cfg(feature = "logging")]
    assert_eq!(CLOCK.load(std::sync::atomic::Ordering::Relaxed), expected);
}

#[test]
fn explicit_writers_follow_selection() -> std::io::Result<()> {
    let frame = Frame {
        sequence: 1,
        time: Duration::ZERO,
    };
    let mut journal = Journal::new(2);
    for kind in ["MCL", "MY_SENSOR"] {
        let mut bytes = Vec::new();
        frame.write_row(&mut bytes, kind, format_args!("count=1"))?;
        assert_eq!(!bytes.is_empty(), channel_enabled(kind));
        assert_eq!(
            journal.push(Event::new(frame.time, kind, "one", [0.; 5])),
            channel_enabled(kind)
        );
    }
    Ok(())
}
