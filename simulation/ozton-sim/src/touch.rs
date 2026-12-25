//! Brain Screen Touchscreen -> virtual RouteMenu tap delivery.

pub use vex_sdk::{V5_TouchEvent, V5_TouchStatus};

use crate::sim::world;

#[unsafe(no_mangle)]
pub extern "C" fn vexTouchUserCallbackSet(
    _callback: unsafe extern "C" fn(V5_TouchEvent, i32, i32),
) {
}

/// # Safety
/// Each non-null output must be aligned and writable for one value of its pointee type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexTouchDataGet(status: *mut V5_TouchStatus) {
    if status.is_null() {
        return;
    }
    if let Ok(w) = world().lock() {
        // SAFETY: caller provides a valid pointer when non-null.
        unsafe {
            *status = w.touch_status;
        }
    }
}
