//! Distinguish separate activations of the same competition mode.
//! Dropping the callback invalidates its work even if a short intermediate
//! mode never gets polled. No motor writes are performed by this guard.

#[cfg(target_os = "vexos")]
use std::sync::atomic::{AtomicU32, Ordering};

use vexide::competition::{self, CompetitionMode};
#[cfg(target_os = "vexos")]
static ACTIVATION: AtomicU32 = AtomicU32::new(0);

#[cfg(not(target_os = "vexos"))]
std::thread_local! {
    static ACTIVATION: std::cell::Cell<u32> = const { std::cell::Cell::new(0) };
}

pub fn current() -> u32 {
    #[cfg(target_os = "vexos")]
    {
        ACTIVATION.load(Ordering::Relaxed)
    }
    #[cfg(not(target_os = "vexos"))]
    {
        ACTIVATION.get()
    }
}

pub fn advance() {
    #[cfg(target_os = "vexos")]
    ACTIVATION.fetch_add(1, Ordering::Relaxed);
    #[cfg(not(target_os = "vexos"))]
    ACTIVATION.set(current().wrapping_add(1));
}

#[derive(Clone, Copy)]
pub struct Token {
    activation: u32,
    mode: CompetitionMode,
    connected: bool,
}

impl Token {
    pub fn capture(mode: CompetitionMode) -> Self {
        Self {
            activation: current(),
            mode,
            connected: competition::is_connected(),
        }
    }

    pub fn active(self) -> bool {
        let status = competition::status();
        current() == self.activation
            && status.mode() == self.mode
            && status.is_connected() == self.connected
    }
}

// Drop cannot return a hardware error. Leave it for the competition owner,
// including when logging is disabled.
#[cfg(target_os = "vexos")]
static STOP_FAILED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
#[cfg(not(target_os = "vexos"))]
std::thread_local! {
    static STOP_FAILED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}
pub(crate) fn record_stop_failure() {
    #[cfg(target_os = "vexos")]
    STOP_FAILED.store(true, Ordering::Release);
    #[cfg(not(target_os = "vexos"))]
    STOP_FAILED.set(true);
}
pub fn take_stop_failure() -> bool {
    #[cfg(target_os = "vexos")]
    {
        STOP_FAILED.swap(false, Ordering::AcqRel)
    }
    #[cfg(not(target_os = "vexos"))]
    STOP_FAILED.replace(false)
}
