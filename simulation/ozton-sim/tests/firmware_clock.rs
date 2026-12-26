//! Run in a dedicated test binary because the simulated clock is process-wide.
use std::time::{Duration, Instant};

use vex_sdk_mock::sim::clock::{self, SimSpeed};

#[test]
fn firmware_deadlines_follow_physics_across_speed_changes() {
    clock::init();
    clock::set_speed_mode(SimSpeed::Sprint);
    let start = Instant::now();
    clock::real_sleep_us(2_000);
    assert_eq!(start.elapsed(), Duration::ZERO);
    for _ in 0..250 {
        clock::advance_virtual_ns(1_000_000);
    }
    let elapsed = start.elapsed();
    clock::set_speed_mode(SimSpeed::Realtime);
    // Windows converts between counter ticks and nanoseconds.
    assert!(elapsed.abs_diff(Duration::from_millis(250)) <= Duration::from_micros(1));
    assert!(start.elapsed() >= elapsed);
}
