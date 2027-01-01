//! Startup and periodic flushing for the firmware SD sink.

#[cfg(any(test, target_os = "vexos"))]
use std::time::Duration;

#[cfg(any(test, target_os = "vexos"))]
const WRITE_BYTES: usize = 32 * 1024;

#[cfg(any(test, target_os = "vexos"))]
fn write_delay(elapsed: Duration, autonomous: bool, draining_disabled: bool) -> Duration {
    // Keep synchronous card writes spaced out even on a slow card. At 8 KiB
    // every 100 ms, a 0.6 MB/s motion trace exhausted the queue mid-route.
    let minimum = if draining_disabled { 10 } else { 40 };
    let multiplier = if autonomous { 4 } else { 8 };
    (elapsed * multiplier).clamp(Duration::from_millis(minimum), Duration::from_millis(500))
}

#[test]
fn autonomous_trace_fits_between_bounded_card_writes() {
    let elapsed = Duration::from_millis(8);
    let period = elapsed + write_delay(elapsed, true, false);
    assert!(period.as_secs_f64() * 600_000. < WRITE_BYTES as f64);
    assert_eq!(
        write_delay(Duration::from_millis(30), true, false),
        Duration::from_millis(120)
    );
}

/// Queue startup records immediately; open the card after device startup yields. Keep the task
/// alive for the program. Competition also calls this for applications that
/// leave SD initialization to the runtime.
pub(crate) fn start_sd_logging(
    #[cfg_attr(not(target_os = "vexos"), allow(unused_variables))] commit: Option<&'static str>,
) -> Option<vexide::task::Task<()>> {
    #[cfg(all(feature = "logging", target_os = "vexos"))]
    {
        use std::time::Instant;

        use ozton_diagnostics::{channel_enabled, log_event, sd};

        const QUEUE: bool = channel_enabled("SD_QUEUE");
        const PROFILE: bool = channel_enabled("PROFILE");
        if !sd::prepare_startup() {
            return None;
        }
        Some(vexide::task::spawn(async move {
            // Give the caller's hardware initialization its first poll. The
            // synchronous SD open can then overlap hardware IMU calibration.
            vexide::time::sleep(Duration::from_millis(1)).await;
            let started = const { channel_enabled("EVENT") }.then(Instant::now);
            let path = match sd::enable_at_startup(commit) {
                Some(Ok(path)) => {
                    if let Some(started) = started {
                        log_event!(
                            Info,
                            "SD",
                            "Recording all levels to {path} (open {} ms)",
                            started.elapsed().as_millis()
                        );
                    }
                    path
                }
                Some(Err(error)) => {
                    log_event!(
                        Warn,
                        "SD",
                        "Could not create numbered log ({error}). USB logging active."
                    );
                    return;
                }
                None => return,
            };
            let mut failed = sd::flush_chunk(WRITE_BYTES, true).is_err();
            if failed {
                log_event!(Warn, "SD", "Initial checkpoint failed on {path}; retrying");
            }
            let mut dirty = failed;
            let mut last_sync = Instant::now();
            let mut last_summary = last_sync;
            let mut was_autonomous = false;
            let mut was_driver = false;
            let mut draining = false;
            let mut delay = Duration::from_millis(100);
            let mut bytes_written = 0usize;
            let mut writes = 0u64;
            let mut peak_queue = 0usize;
            let mut max_flush_us = 0u128;
            let mut errors = 0u64;
            loop {
                vexide::time::sleep(delay).await;
                let autonomous = crate::competition::autonomous_active()
                    && crate::competition::activation::route_running();
                let autonomous_ended = was_autonomous && !autonomous;
                was_autonomous = autonomous;
                let driver =
                    vexide::competition::mode() == vexide::competition::CompetitionMode::Driver;
                let driver_ended = was_driver && !driver;
                was_driver = driver;
                let run_ended = autonomous_ended || driver_ended;
                let queued_bytes = sd::queued_bytes();
                // Mode cleanup only enqueues the outcome. During motion
                // use bounded batches and a time-based durability checkpoint,
                // even when the queue is far below its pressure threshold.
                draining |= run_ended && (queued_bytes != 0 || dirty);
                if QUEUE {
                    peak_queue = peak_queue.max(queued_bytes);
                }
                let checkpoint_due = last_sync.elapsed() >= Duration::from_secs(1);
                let threshold = if autonomous { 8 * 1024 } else { WRITE_BYTES };
                if !draining
                    && !failed
                    && (queued_bytes == 0 && !dirty || queued_bytes < threshold && !checkpoint_due)
                {
                    delay = Duration::from_millis(if autonomous { 40 } else { 100 });
                    continue;
                }
                if (QUEUE || PROFILE)
                    && (run_ended || last_summary.elapsed() >= Duration::from_secs(5))
                {
                    if PROFILE {
                        ozton_diagnostics::profile::flush_summary();
                    }
                    if QUEUE {
                        let queued_bytes = sd::queued_bytes();
                        peak_queue = peak_queue.max(queued_bytes);
                        ozton_diagnostics::log_row!(
                            Trace,
                            "SD_QUEUE",
                            "queued_bytes={},peak_queue_bytes={peak_queue},written_bytes={bytes_written},writes={writes},max_flush_us={max_flush_us},errors={errors},window_ms={}",
                            queued_bytes,
                            last_summary.elapsed().as_millis()
                        );
                        bytes_written = 0;
                        writes = 0;
                        peak_queue = 0;
                        max_flush_us = 0;
                        errors = 0;
                    }
                    last_summary = Instant::now();
                }
                let chunk = WRITE_BYTES;
                let sync = checkpoint_due
                    || failed
                    || run_ended
                    || (draining && sd::queued_bytes() <= chunk);
                dirty |= sd::queued_bytes() != 0;
                let started = Instant::now();
                let span = ozton_diagnostics::profile::Span::new(
                    ozton_diagnostics::profile::Stage::SdFlush,
                );
                let result = sd::flush_chunk(chunk, sync);
                drop(span);
                let elapsed = started.elapsed();
                if QUEUE {
                    max_flush_us = max_flush_us.max(elapsed.as_micros());
                    writes += 1;
                    match &result {
                        Ok(bytes) => bytes_written += *bytes,
                        Err(_) => errors += 1,
                    }
                }
                // A slow SDK call cannot be preempted. Reduce I/O duty cycle
                // instead of scheduling back-to-back writes on the executor.
                if result.is_ok() && sync {
                    last_sync = Instant::now();
                    dirty = false;
                    if draining && sd::queued_bytes() == 0 {
                        draining = false;
                        log_event!(Info, "SD", "Competition log drained and synced");
                    }
                }
                delay = write_delay(elapsed, autonomous, draining && !autonomous && !driver);
                match result {
                    Err(error) if !failed => {
                        log_event!(Warn, "SD", "Could not flush {path} ({error}). Retrying.");
                        failed = true;
                    }
                    Ok(_) if failed => {
                        log_event!(Info, "SD", "Recording resumed on {path}");
                        failed = false;
                    }
                    _ => {}
                }
            }
        }))
    }
    #[cfg(not(all(feature = "logging", target_os = "vexos")))]
    None
}

/// Checkpoint startup or shutdown records outside competition mode cleanup.
pub(crate) fn flush_sd_logging() -> bool {
    #[cfg(all(feature = "logging", target_os = "vexos"))]
    {
        if !ozton_diagnostics::serial::sd_enabled() {
            return false;
        }
        if const { ozton_diagnostics::channel_enabled("PROFILE") } {
            ozton_diagnostics::profile::flush_summary();
        }
        if let Err(error) = ozton_diagnostics::sd::flush() {
            ozton_diagnostics::log_event!(Warn, "SD", "Final flush failed ({error})");
            return false;
        }
    }
    true
}
