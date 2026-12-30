//! Mode lifetimes and SD logging policy.
#[cfg(all(feature = "logging", target_os = "vexos"))]
use std::sync::atomic::Ordering;

pub(crate) use ozton_motion::activation::{Token, advance, current};

// Keep SD I/O out of route execution, not the entire autonomous mode.
#[cfg(all(feature = "logging", target_os = "vexos"))]
static ROUTE_RUNNING: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

#[cfg(all(feature = "logging", target_os = "vexos"))]
pub(crate) fn route_running() -> bool {
    ROUTE_RUNNING.load(Ordering::Relaxed)
}

#[cfg(all(feature = "logging", target_os = "vexos"))]
pub(super) struct RouteScope;

#[cfg(all(feature = "logging", target_os = "vexos"))]
impl RouteScope {
    pub(super) fn enter() -> Self {
        ROUTE_RUNNING.store(true, Ordering::Relaxed);
        Self
    }
}

#[cfg(all(feature = "logging", target_os = "vexos"))]
impl Drop for RouteScope {
    fn drop(&mut self) {
        ROUTE_RUNNING.store(false, Ordering::Relaxed);
    }
}

/// Invalidates work synchronously when vexide drops an active mode future.
pub(super) struct Activation(u32);

impl Activation {
    pub(super) fn enter() -> Self {
        advance();
        Self(current())
    }

    /// Cancel route-owned work, while keeping the idle part of this mode scoped.
    pub(super) fn renew(&mut self) {
        advance();
        self.0 = current();
    }
}

impl Drop for Activation {
    fn drop(&mut self) {
        if current() == self.0 {
            advance();
        }
    }
}

#[cfg(test)]
#[test]
fn stale_mode_exit_cannot_cancel_a_new_activation() {
    let mut first = Activation::enter();
    let start = current();
    first.renew();
    assert_ne!(current(), start);
    let next = Activation::enter();
    let active = current();
    drop(first);
    assert_eq!(current(), active);
    drop(next);
    assert_ne!(current(), active);
}
