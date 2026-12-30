//! One periodic hardware sampling task, independent of competition mode.

use std::{
    cell::RefCell,
    rc::{Rc, Weak},
    time::Duration,
};

use ozton_diagnostics::{channel_enabled, serial};
use vexide::{
    competition,
    task::{Task, spawn},
    time::sleep,
};

use super::Frame;

// Full motor, battery, and smart-device snapshots are for health diagnostics.
// Control and localization traces are recorded independently at their own cadence.
const HARDWARE_SAMPLE_INTERVAL: Duration = Duration::from_millis(100);
const INACTIVE_SAMPLE_INTERVAL: Duration = Duration::from_millis(250);
const STATUS_POLL_INTERVAL: Duration = if channel_enabled(ozton_log::shaft::KIND) {
    ozton_log::shaft::PERIOD
} else {
    Duration::from_millis(25)
};

const STATUS: bool = channel_enabled(ozton_log::CompetitionStatus::KIND);
const REPORT: bool = ozton_tracking::hardware::SAMPLING_ENABLED || super::LOCALIZATION_ENABLED;
const SAMPLE: bool = REPORT
    || channel_enabled("BATTERY")
    || channel_enabled("HARDWARE_SKIPPED")
    || channel_enabled("PROFILE");

type Source = dyn Fn(Frame);

std::thread_local! {
    static SOURCES: RefCell<Vec<Weak<Source>>> = RefCell::new(Vec::new());
}

/// The owner retains the returned handle. Registration never holds a robot alive.
pub(crate) fn register(source: impl Fn(Frame) + 'static) -> Rc<Source> {
    let source: Rc<Source> = Rc::new(source);
    SOURCES.with(|sources| sources.borrow_mut().push(Rc::downgrade(&source)));
    source
}

fn sample_sources(frame: Frame) {
    SOURCES.with(|sources| {
        sources.borrow_mut().retain(|source| {
            let Some(source) = source.upgrade() else {
                return false;
            };
            source(frame);
            true
        });
    });
}

/// Sample connected hardware once per frame. No application reporters required.
pub(crate) fn start_diagnostics() -> Task<()> {
    spawn(async move {
        let mut sequence = 0u64;
        let mut shaft_sequence = 0;
        let mut shafts = Vec::new();
        let mut previous_status = None;
        let mut last_poll = None;
        let mut last_sample = None;
        let mut skipped = 0u64;
        loop {
            // Full tracing produces ~800 kB/s on the wire. The Brain
            // accepted ~2 KiB per write cycle, so service it every 2 ms
            // independently of hardware polling. Never wait for USB space.
            #[cfg(target_os = "vexos")]
            sleep(Duration::from_millis(2)).await;
            #[cfg(not(target_os = "vexos"))]
            sleep(STATUS_POLL_INTERVAL).await;
            // Even a single unrelated channel needs the USB transport drained.
            serial::flush_usb();
            if !STATUS && !SAMPLE {
                continue;
            }
            let time = vexide::time::user_uptime();
            if last_poll.is_some_and(|last| time.saturating_sub(last) < STATUS_POLL_INTERVAL) {
                continue;
            }
            last_poll = Some(time);
            let status = competition::status();
            if STATUS && previous_status != Some(status) {
                record_competition_status(status);
                previous_status = Some(status);
            }
            if !SAMPLE {
                continue;
            }
            if !serial::recording_enabled() {
                continue;
            }
            if const { channel_enabled(ozton_log::shaft::KIND) }
                && status.mode() != competition::CompetitionMode::Disabled
            {
                shaft_sequence += 1;
                ozton_tracking::hardware::sample_shafts(
                    serial::Frame {
                        sequence: shaft_sequence,
                        time,
                    },
                    &mut shafts,
                );
            }
            #[cfg(target_os = "vexos")]
            if serial::sd_enabled() && ozton_diagnostics::sd::under_pressure() {
                if const { channel_enabled("HARDWARE_SKIPPED") } {
                    skipped += 1;
                }
                continue;
            }
            let interval = if status.mode() == competition::CompetitionMode::Autonomous {
                HARDWARE_SAMPLE_INTERVAL
            } else {
                INACTIVE_SAMPLE_INTERVAL
            };
            if last_sample.is_some_and(|last| time.saturating_sub(last) < interval) {
                continue;
            }
            last_sample = Some(time);
            sequence += 1;
            let frame = Frame {
                stamp: serial::Frame { sequence, time },
            };
            if const { channel_enabled("HARDWARE_SKIPPED") } && skipped > 0 {
                frame.row("HARDWARE_SKIPPED", format_args!("pressure_polls={skipped}"));
                skipped = 0;
            }
            if const { channel_enabled("BATTERY") } {
                frame.row(
                    "BATTERY",
                    format_args!(
                        "volts={:.3},current_a={:.3},capacity={:.3},temp_c={}",
                        vexide::battery::voltage(),
                        vexide::battery::current(),
                        vexide::battery::capacity(),
                        vexide::battery::temperature(),
                    ),
                );
            }
            if REPORT {
                let _span = crate::profile::Span::new(crate::profile::Stage::HardwareReport);
                if ozton_tracking::hardware::SAMPLING_ENABLED {
                    ozton_tracking::hardware::sample(frame.stamp);
                }
                if super::LOCALIZATION_ENABLED {
                    sample_sources(frame);
                }
            }
            // When a card is active its writer also flushes at mode boundaries.
            if const { channel_enabled("PROFILE") }
                && !serial::sd_enabled()
                && sequence.is_multiple_of(8)
            {
                ozton_diagnostics::profile::flush_summary();
            }
        }
    })
}

fn record_competition_status(status: competition::CompetitionStatus) {
    use ozton_log::{CompetitionMode, CompetitionSource, CompetitionStatus, CompetitionSystem};

    let mode = match status.mode() {
        competition::CompetitionMode::Disabled => CompetitionMode::Disabled,
        competition::CompetitionMode::Autonomous => CompetitionMode::Autonomous,
        competition::CompetitionMode::Driver => CompetitionMode::DriverControl,
    };
    let system = match status.system() {
        None => CompetitionSystem::Disconnected,
        Some(competition::CompetitionSystem::FieldControl) => CompetitionSystem::FieldControl,
        Some(competition::CompetitionSystem::CompetitionSwitch) => {
            CompetitionSystem::CompetitionSwitch
        }
    };
    serial::row_typed(
        serial::Level::Info,
        serial::now(),
        CompetitionStatus::KIND,
        CompetitionStatus { mode, system }.fields(CompetitionSource::Robot),
    );
}
